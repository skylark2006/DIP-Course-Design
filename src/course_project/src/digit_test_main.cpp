#include <algorithm>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "course_project/config.h"
#include "course_project/digit_recognizer.h"

namespace {

std::string findConfig(const std::string& explicit_path) {
    if (!explicit_path.empty()) return explicit_path;
    const char* candidates[] = {
        "config/course.yaml",
        "../config/course.yaml",
        "../../src/course_project/config/course.yaml",
        "src/course_project/config/course.yaml",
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
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        std::ifstream f(std::string(candidates[i]) + "/0.png");
        if (f.good()) return candidates[i];
    }
    return "data/templates";
}

void collectImages(const std::string& path, std::vector<std::string>& out) {
    if (path.empty()) return;
    cv::Mat probe = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (!probe.empty()) {
        out.push_back(path);
        return;
    }
    std::vector<cv::String> files;
    cv::glob(path + "/*.png", files, false);
    std::vector<cv::String> more;
    cv::glob(path + "/*.jpg", more, false);
    files.insert(files.end(), more.begin(), more.end());
    more.clear();
    cv::glob(path + "/*.jpeg", more, false);
    files.insert(files.end(), more.begin(), more.end());
    for (size_t i = 0; i < files.size(); ++i) out.push_back(files[i]);
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path;
    std::string template_dir;
    std::vector<std::string> inputs;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--templates" && i + 1 < argc) template_dir = argv[++i];
        else if (a == "--help" || a == "-h") {
            std::cout << "usage: course_digit_test [--config yaml] [--templates dir] "
                         "image_or_directory [...]\n";
            return 0;
        } else {
            inputs.push_back(a);
        }
    }
    if (inputs.empty()) {
        std::cerr << "error: give at least one image or directory (--help)\n";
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

    course::DigitRecognizer recognizer(cfg.digit);
    if (!recognizer.loadTemplates(template_dir, &err)) {
        std::cerr << "warning: " << err << "\n";
    }

    std::vector<std::string> files;
    for (size_t i = 0; i < inputs.size(); ++i) collectImages(inputs[i], files);
    if (files.empty()) {
        std::cerr << "error: no images found\n";
        return 1;
    }

    for (size_t i = 0; i < files.size(); ++i) {
        cv::Mat img = cv::imread(files[i]);
        if (img.empty()) continue;

        // Keep the long side at most 960 px so the area thresholds are meaningful.
        int max_side = std::max(img.cols, img.rows);
        if (max_side > 960) {
            double s = 960.0 / max_side;
            cv::resize(img, img, cv::Size(), s, s);
        }

        course::DigitObservation obs = recognizer.detect(img);
        std::cout << files[i] << ": found=" << (obs.found ? 1 : 0)
                  << " digit=" << obs.digit << " conf=" << obs.confidence
                  << " box=" << obs.box.x << "," << obs.box.y << ","
                  << obs.box.width << "," << obs.box.height << "\n";

        cv::Mat view = img.clone();
        if (obs.found) {
            cv::rectangle(view, obs.box, cv::Scalar(255, 0, 255), 2);
            std::string text = "digit " + std::to_string(obs.digit) + " (" +
                               cv::format("%.2f", obs.confidence) + ")";
            cv::putText(view, text, cv::Point(static_cast<int>(obs.box.x),
                                              std::max(20, static_cast<int>(obs.box.y) - 6)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 0, 255), 2);
        }
        if (!obs.binary.empty()) {
            cv::Mat big;
            cv::resize(obs.binary, big, cv::Size(160, 160), 0, 0, cv::INTER_NEAREST);
            int canvas_h = std::max(view.rows, 190);
            int canvas_w = view.cols + 190;
            cv::Mat canvas(canvas_h, canvas_w, CV_8UC3, cv::Scalar(30, 30, 30));
            view.copyTo(canvas(cv::Rect(0, 0, view.cols, view.rows)));
            cv::Mat gray_roi = canvas(cv::Rect(view.cols + 10, 10, 160, 160));
            cv::cvtColor(big, gray_roi, cv::COLOR_GRAY2BGR);
            view = canvas;
        }
        cv::imwrite(files[i] + ".result.png", view);
    }
    return 0;
}
