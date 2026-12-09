#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "course_project/cone_detector.h"
#include "course_project/config.h"
#include "course_project/debug_draw.h"
#include "course_project/digit_recognizer.h"
#include "course_project/lane_estimator.h"
#include "course_project/track_controller.h"
#include "course_project/types.h"

namespace {

std::string findConfig(const std::string& explicit_path) {
    if (!explicit_path.empty()) return explicit_path;
    const char* candidates[] = {
        "config/course.yaml",
        "../config/course.yaml",
        "../../src/course_project/config/course.yaml",
        "src/course_project/config/course.yaml",
        "../src/course_project/config/course.yaml",
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        std::ifstream f(candidates[i]);
        if (f.good()) return candidates[i];
    }
    return "config/course.yaml";
}

std::string findTemplates(const std::string& explicit_dir) {
    if (!explicit_dir.empty()) return explicit_dir;
    const char* candidates[] = {
        "data/templates",
        "../data/templates",
        "../../src/course_project/data/templates",
        "src/course_project/data/templates",
        "../src/course_project/data/templates",
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        std::ifstream f(std::string(candidates[i]) + "/0.png");
        if (f.good()) return candidates[i];
    }
    return "data/templates";
}

}  // namespace

int main(int argc, char** argv) {
    std::string video_path;
    std::string out_path = "replay_out.mp4";
    std::string config_path;
    std::string template_dir;
    bool perception = false;
    bool no_digit = false;
    double start_sec = 0.0;
    int max_frames = -1;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--video" && i + 1 < argc) video_path = argv[++i];
        else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
        else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--templates" && i + 1 < argc) template_dir = argv[++i];
        else if (a == "--perception") perception = true;
        else if (a == "--no-digit") no_digit = true;
        else if (a == "--start" && i + 1 < argc) start_sec = std::atof(argv[++i]);
        else if (a == "--frames" && i + 1 < argc) max_frames = std::atoi(argv[++i]);
        else if (a == "--help" || a == "-h") {
            std::cout << "usage: course_replay --video input.mp4 [--out out.mp4] "
                         "[--config course.yaml] [--templates dir] [--perception] "
                         "[--no-digit] [--start sec] [--frames N]\n";
            return 0;
        }
    }
    if (video_path.empty()) {
        std::cerr << "error: --video is required (use --help)\n";
        return 1;
    }

    course::Config cfg;
    std::string err;
    config_path = findConfig(config_path);
    if (!cfg.load(config_path, &err)) {
        std::cerr << "error: " << err << "\n";
        return 1;
    }
    if (template_dir.empty()) template_dir = cfg.digit.template_dir;
    template_dir = findTemplates(template_dir);

    course::ConeDetector cone_detector(cfg.cone);
    course::LaneEstimator lane_estimator(cfg.lane);
    course::DigitRecognizer digit_recognizer(cfg.digit);
    if (!digit_recognizer.loadTemplates(template_dir, &err)) {
        std::cerr << "warning: " << err << " (geometry-only classifier)\n";
    }
    course::TrackController controller(cfg);

    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        std::cerr << "error: cannot open video " << video_path << "\n";
        return 1;
    }
    if (start_sec > 0.0) {
        double fps = cap.get(cv::CAP_PROP_FPS);
        if (fps <= 1.0) fps = 25.0;
        cap.set(cv::CAP_PROP_POS_FRAMES, static_cast<int>(start_sec * fps));
    }

    int w = cfg.process_width;
    int h = cfg.process_height;
    cv::VideoWriter writer;
    int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    if (out_path.size() >= 4 && out_path.substr(out_path.size() - 4) == ".avi") {
        fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
    }
    writer.open(out_path, fourcc, 20.0, cv::Size(w, h));
    if (!writer.isOpened()) {
        std::cerr << "error: cannot open output video " << out_path << "\n";
        return 1;
    }

    std::cout << "config: " << config_path << "\n"
              << "templates: " << template_dir << "\n"
              << cfg.dump();

    cv::Mat frame;
    int frame_count = 0;
    double t = 0.0;
    course::Mode last_mode = course::Mode::INIT;
    double last_print = -1.0;
    double last_wall = static_cast<double>(cv::getTickCount());

    while (cap.read(frame)) {
        if (frame.empty()) break;
        cv::resize(frame, frame, cv::Size(w, h));
        controller.setImageSize(w, h);
        t += 1.0 / 20.0;

        course::ConeDetection detection = cone_detector.detect(frame);
        course::LaneObservation lane =
            lane_estimator.update(detection.mask, detection.cones, frame.size());

        course::DigitObservation digit;
        bool need_digit = perception && !no_digit;
        if (!need_digit) {
            need_digit = (controller.mode() == course::Mode::SEARCH ||
                          controller.mode() == course::Mode::TRACK);
        }
        if (need_digit) digit = digit_recognizer.detect(frame);

        course::ImuState imu;
        course::OdomState odom;
        course::Command cmd = controller.update(detection.cones, lane, digit, imu, odom, t, 0.05);

        course::DebugInfo info;
        info.mode = controller.mode();
        info.cmd = cmd;
        info.locked_digit = controller.lockedDigit();
        info.confidence = controller.lockedConfidence();
        info.detail = controller.detailText();

        cv::Mat overlay;
        course::drawOverlay(frame, detection.cones, lane, digit, info, overlay);
        if (perception && digit.found && !digit.binary.empty()) {
            cv::Mat small;
            cv::resize(digit.binary, small, cv::Size(96, 96));
            cv::Mat roi = overlay(cv::Rect(overlay.cols - 110, overlay.rows - 110, 96, 96));
            cv::cvtColor(small, roi, cv::COLOR_GRAY2BGR);
        }
        writer.write(overlay);

        if (controller.mode() != last_mode || t - last_print > 1.0) {
            std::cout << "t=" << std::fixed << std::setprecision(2) << t
                      << " mode=" << course::modeName(controller.mode())
                      << " v=" << cmd.linear_x << " w=" << cmd.angular_z
                      << " lane=" << lane.center_x << "/" << lane.width
                      << " cones=" << detection.cones.size()
                      << " obs=" << lane.obstacle_id;
            if (digit.found) {
                std::cout << " digit=" << digit.digit << " conf=" << digit.confidence;
            }
            std::cout << "\n";
            last_mode = controller.mode();
            last_print = t;
        }

        ++frame_count;
        if (max_frames > 0 && frame_count >= max_frames) break;
    }

    writer.release();
    cap.release();

    double elapsed = (static_cast<double>(cv::getTickCount()) - last_wall) /
                     cv::getTickFrequency();
    std::cout << "processed " << frame_count << " frames in " << elapsed << " s ("
              << (elapsed > 0 ? frame_count / elapsed : 0) << " fps)\n"
              << "output: " << out_path << "\n";
    return 0;
}
