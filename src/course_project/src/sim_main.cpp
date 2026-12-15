// Closed-loop synthetic test for the course-project state machine.
// It renders a pinhole view of an L-shaped cone track, runs the same
// perception/control code as the ROS node, and writes an annotated video.
//
// This is a development tool. Results in the report must come from the real
// robot, not from this simulation.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "course_project/cone_detector.h"
#include "course_project/config.h"
#include "course_project/debug_draw.h"
#include "course_project/digit_recognizer.h"
#include "course_project/lane_estimator.h"
#include "course_project/track_controller.h"
#include "course_project/types.h"
#include "course_project/util.h"

namespace {

const double kPi = 3.14159265358979323846;

struct Vec3 {
    double x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double ax, double ay, double az) : x(ax), y(ay), z(az) {}
};

struct Camera {
    double x = 0.0, y = 0.0, height = 0.45;
    double yaw = kPi * 0.5;   // 0 = +x, pi/2 = +y
    double pitch = 16.0 * kPi / 180.0;
    double f = 500.0;
    int W = 640, H = 480;

    bool project(const Vec3& p, cv::Point2f& uv, double& depth) const {
        double dx = p.x - x;
        double dy = p.y - y;
        double dz = p.z - height;
        double forward = dx * std::cos(yaw) + dy * std::sin(yaw);
        double right = dx * std::sin(yaw) - dy * std::cos(yaw);
        if (forward < 0.15) return false;

        double cz = forward * std::cos(pitch) - dz * std::sin(pitch);
        double cy = forward * std::sin(pitch) + dz * std::cos(pitch);
        if (cz < 0.05) return false;

        uv.x = static_cast<float>(W * 0.5 + f * right / cz);
        uv.y = static_cast<float>(H * 0.5 - f * cy / cz);
        depth = cz;
        return true;
    }
};

struct Cone3 {
    double x, y;
    double h;
    double r;
};

void drawCone(cv::Mat& img, const Camera& cam, const Cone3& c, double distance) {
    cv::Point2f base, top;
    double db = 0, dt = 0;
    if (!cam.project(Vec3(c.x, c.y, 0.0), base, db)) return;
    if (!cam.project(Vec3(c.x, c.y, c.h), top, dt)) return;

    double wb = cam.f * (2.0 * c.r) / std::max(0.1, db);
    double wt = wb * 0.30;
    double v_shadow = base.y;

    cv::ellipse(img, cv::Point(static_cast<int>(base.x), static_cast<int>(v_shadow)),
                cv::Size(static_cast<int>(wb * 0.55), std::max(2, static_cast<int>(wb * 0.16))),
                0, 0, 360, cv::Scalar(70, 70, 70), cv::FILLED);

    std::vector<cv::Point> body;
    body.push_back(cv::Point(static_cast<int>(base.x - wb * 0.5), static_cast<int>(base.y)));
    body.push_back(cv::Point(static_cast<int>(base.x + wb * 0.5), static_cast<int>(base.y)));
    body.push_back(cv::Point(static_cast<int>(top.x + wt * 0.5), static_cast<int>(top.y)));
    body.push_back(cv::Point(static_cast<int>(top.x - wt * 0.5), static_cast<int>(top.y)));
    cv::fillConvexPoly(img, body, cv::Scalar(0, 70, 235), cv::LINE_AA);

    // Two white reflective bands.
    for (int k = 0; k < 2; ++k) {
        double f0 = 0.42 + 0.14 * k;
        double f1 = f0 + 0.10;
        std::vector<cv::Point> band;
        auto at = [&](double f, double side) {
            double x = base.x + (top.x - base.x) * f + (wb * 0.5 + (wt * 0.5 - wb * 0.5) * f) * side;
            double y = base.y + (top.y - base.y) * f;
            return cv::Point(static_cast<int>(x), static_cast<int>(y));
        };
        band.push_back(at(f0, -1));
        band.push_back(at(f0, +1));
        band.push_back(at(f1, +1));
        band.push_back(at(f1, -1));
        cv::fillConvexPoly(img, band, cv::Scalar(245, 245, 245), cv::LINE_AA);
    }

    // Outline makes the rendered cones look like the real ones.
    cv::polylines(img, body, true, cv::Scalar(0, 50, 180), 1, cv::LINE_AA);
    (void)distance;
}

void drawPaper(cv::Mat& img, const Camera& cam, const Vec3& center, double w, double h,
               const cv::Mat& texture) {
    // Billboard: right vector of the camera and world up.
    double right_x = std::sin(cam.yaw);
    double right_y = -std::cos(cam.yaw);
    Vec3 corners[4] = {
        Vec3(center.x - right_x * w * 0.5, center.y - right_y * w * 0.5, center.z - h * 0.5),
        Vec3(center.x + right_x * w * 0.5, center.y + right_y * w * 0.5, center.z - h * 0.5),
        Vec3(center.x + right_x * w * 0.5, center.y + right_y * w * 0.5, center.z + h * 0.5),
        Vec3(center.x - right_x * w * 0.5, center.y - right_y * w * 0.5, center.z + h * 0.5),
    };
    cv::Point2f dst[4];
    for (int i = 0; i < 4; ++i) {
        double d = 0;
        if (!cam.project(corners[i], dst[i], d)) return;
    }
    std::vector<cv::Point2f> src;
    src.push_back(cv::Point2f(0, 0));
    src.push_back(cv::Point2f(static_cast<float>(texture.cols - 1), 0));
    src.push_back(cv::Point2f(static_cast<float>(texture.cols - 1), static_cast<float>(texture.rows - 1)));
    src.push_back(cv::Point2f(0, static_cast<float>(texture.rows - 1)));
    std::vector<cv::Point2f> dstdst(dst, dst + 4);
    cv::Mat H = cv::getPerspectiveTransform(src, dstdst);
    cv::Mat warped(img.size(), img.type(), cv::Scalar(0, 0, 0));
    cv::warpPerspective(texture, warped, H, img.size());
    for (int y = 0; y < img.rows; ++y) {
        for (int x = 0; x < img.cols; ++x) {
            cv::Vec3b p = warped.at<cv::Vec3b>(y, x);
            if (p[0] > 5 || p[1] > 5 || p[2] > 5) img.at<cv::Vec3b>(y, x) = p;
        }
    }
    std::vector<cv::Point> outline;
    for (size_t i = 0; i < dstdst.size(); ++i) {
        outline.push_back(cv::Point(static_cast<int>(dstdst[i].x),
                                    static_cast<int>(dstdst[i].y)));
    }
    cv::polylines(img, outline, true, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);
}

cv::Mat makeDigitTexture(int digit) {
    cv::Mat paper(420, 300, CV_8UC3, cv::Scalar(248, 248, 248));

    // Use the same printed templates as the real recognizer so the simulator
    // tests the actual 0/1/2 templates, not a different font.
    std::string tpl_path = "data/templates/" + std::to_string(digit) + "_printed.png";
    cv::Mat tmpl = cv::imread(tpl_path, cv::IMREAD_GRAYSCALE);
    if (!tmpl.empty()) {
        double s = std::min(220.0 / tmpl.cols, 260.0 / tmpl.rows);
        cv::Mat resized;
        cv::resize(tmpl, resized, cv::Size(), s, s, cv::INTER_AREA);
        cv::Mat bgr;
        cv::cvtColor(resized, bgr, cv::COLOR_GRAY2BGR);
        int x = (paper.cols - bgr.cols) / 2;
        int y = (paper.rows - bgr.rows) / 2;
        bgr.copyTo(paper(cv::Rect(x, y, bgr.cols, bgr.rows)));
        return paper;
    }

    std::string s = std::to_string(digit);
    int font = cv::FONT_HERSHEY_SIMPLEX;
    double scale = 8.0;
    int thick = 22;
    int baseline = 0;
    cv::Size ts = cv::getTextSize(s, font, scale, thick, &baseline);
    int x = (paper.cols - ts.width) / 2;
    int y = (paper.rows + ts.height) / 2;
    cv::putText(paper, s, cv::Point(x, y), font, scale, cv::Scalar(15, 15, 15), thick,
                cv::LINE_AA);
    return paper;
}

void drawMiniMap(cv::Mat& img, double rx, double ry, double yaw,
                 const std::vector<Cone3>& cones, double scale, const cv::Point& origin) {
    cv::Mat roi = img(cv::Rect(origin.x, origin.y, 180, 180));
    cv::Mat shade(roi.size(), roi.type(), cv::Scalar(20, 20, 20));
    cv::addWeighted(roi, 0.25, shade, 0.75, 0, roi);

    auto toPix = [&](double x, double y) {
        return cv::Point(origin.x + 90 + static_cast<int>((x - rx) * scale),
                         origin.y + 170 - static_cast<int>((y - ry) * scale));
    };
    for (size_t i = 0; i < cones.size(); ++i) {
        cv::circle(img, toPix(cones[i].x, cones[i].y), 3, cv::Scalar(0, 100, 255), -1);
    }
    cv::circle(img, toPix(rx, ry), 5, cv::Scalar(0, 255, 0), -1);
    cv::line(img, toPix(rx, ry),
             toPix(rx + std::cos(yaw) * 0.8, ry + std::sin(yaw) * 0.8),
             cv::Scalar(0, 255, 0), 2);
}

}  // namespace

int main(int argc, char** argv) {
    int digit = 1;
    std::string out_path = "sim_out.mp4";
    std::string config_path = "config/course.yaml";
    std::string template_dir = "data/templates";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--digit" && i + 1 < argc) digit = std::atoi(argv[++i]);
        else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
        else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--templates" && i + 1 < argc) template_dir = argv[++i];
    }
    if (digit < 0 || digit > 2) digit = 1;

    course::Config cfg;
    std::string err;
    if (!cfg.load(config_path, &err)) {
        std::fprintf(stderr, "config error: %s\n", err.c_str());
        return 1;
    }
    // The simulator track is a little larger than the lab table; give it a
    // slightly higher speed so a full run fits in the test window.
    cfg.control.cruise_speed = 0.25;
    cfg.control.slow_speed = 0.12;
    cfg.control.turn_speed = 0.06;
    course::ConeDetector detector(cfg.cone);
    course::LaneEstimator lane_est(cfg.lane);
    course::DigitRecognizer digit_rec(cfg.digit);
    if (!digit_rec.loadTemplates(template_dir, &err)) {
        std::fprintf(stderr, "template warning: %s\n", err.c_str());
    }
    course::TrackController controller(cfg);
    controller.setImageSize(640, 480);

    std::vector<Cone3> cones;
    const double lane_half = 0.80;
    const double cone_h = 0.70;
    const double cone_r = 0.18;
    for (int i = 1; i <= 5; ++i) {
        cones.push_back(Cone3{-lane_half, 1.0 * i, cone_h, cone_r});
        cones.push_back(Cone3{+lane_half, 1.0 * i, cone_h, cone_r});
    }
    // first obstacle in the middle of the vertical lane
    cones.push_back(Cone3{0.0, 2.80, cone_h, cone_r});
    // horizontal lane
    for (int i = 1; i <= 5; ++i) {
        cones.push_back(Cone3{-1.0 * i, 5.2, cone_h, cone_r});
        cones.push_back(Cone3{-1.0 * i, 6.8, cone_h, cone_r});
    }
    // corner obstacle
    cones.push_back(Cone3{0.0, 5.60, cone_h, cone_r});

    Camera cam;
    cam.W = 640;
    cam.H = 480;
    cam.f = cam.W / (2.0 * std::tan(34.0 * kPi / 180.0));  // ~69 deg horizontal FOV
    cam.height = 0.45;
    cam.pitch = 16.0 * kPi / 180.0;

    double rx = 0.0, ry = 0.0, ryaw = kPi * 0.5;
    double v = 0.0, w = 0.0, t = 0.0;
    const double dt = 0.05;
    cv::Mat paper_tex = makeDigitTexture(digit);
    bool paper_visible = false;
    double paper_phase = 0.0;

    cv::VideoWriter writer;
    writer.open(out_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 20.0, cv::Size(640, 480));
    if (!writer.isOpened()) {
        std::fprintf(stderr, "cannot open %s\n", out_path.c_str());
        return 1;
    }

    course::Mode last_mode = course::Mode::INIT;
    for (int step = 0; step < 1900 && t < 95.0; ++step, t += dt) {
        cam.x = rx;
        cam.y = ry;
        cam.yaw = ryaw;

        // Render floor and background.
        cv::Mat img(480, 640, CV_8UC3);
        for (int y = 0; y < 480; ++y) {
            double horizon = 240.0 - cam.f * std::tan(cam.pitch);
            uchar val = static_cast<uchar>(std::max(55.0, 150.0 - 0.12 * y));
            cv::Vec3b c(val, val, val);
            img.row(y).setTo(c);
            if (y < horizon) img.row(y).setTo(cv::Vec3b(70, 75, 80));
        }
        cv::Mat noise(img.size(), CV_8UC3);
        cv::randn(noise, cv::Scalar(0, 0, 0), cv::Scalar(4, 4, 4));
        cv::add(img, noise, img);

        // Draw cones far to near.
        std::vector<std::pair<double, size_t> > order;
        for (size_t i = 0; i < cones.size(); ++i) {
            double dx = cones[i].x - rx;
            double dy = cones[i].y - ry;
            order.push_back(std::make_pair(-(dx * dx + dy * dy), i));
        }
        std::sort(order.begin(), order.end());
        for (size_t k = 0; k < order.size(); ++k) {
            drawCone(img, cam, cones[order[k].second], -order[k].first);
        }

        // The paper appears only after the car has passed the last cone and
        // left the track. It lives at a fixed world position beyond the exit;
        // the person moves it left/right and forward/back.
        if (rx < -5.00) paper_visible = true;
        if (paper_visible) {
            paper_phase += dt;
            double px = -6.80 + 0.25 * std::sin(paper_phase * 0.7);
            double py = 6.00 + 0.25 * std::sin(paper_phase * 0.9);
            Vec3 pc(px, py, 0.85);
            drawPaper(img, cam, pc, 0.42, 0.60, paper_tex);
        }

        drawMiniMap(img, rx, ry, ryaw, cones, 22.0, cv::Point(450, 10));

        course::ConeDetection det = detector.detect(img);
        if (std::getenv("SIM_DEBUG") && (step == 20 || step == 60 || step == 120)) {
            cv::imwrite("/tmp/sim_raw_" + std::to_string(step) + ".png", img);
            cv::imwrite("/tmp/sim_mask_" + std::to_string(step) + ".png", det.mask);
        }
        course::LaneObservation lane = lane_est.update(det.mask, det.cones, img.size());
        course::DigitObservation dig;
        if (controller.mode() == course::Mode::SEARCH ||
            controller.mode() == course::Mode::TRACK) {
            dig = digit_rec.detect(img);
        }

        course::ImuState imu;
        imu.valid = true;
        imu.has_orientation = true;
        imu.yaw = course::normalizeAngle(ryaw);
        course::OdomState odom;
        odom.valid = true;
        odom.x = rx;
        odom.y = ry;
        odom.yaw = ryaw;

        course::Command cmd = controller.update(det.cones, lane, dig, imu, odom, t, dt);
        v = cmd.linear_x;
        w = cmd.angular_z;

        if (step % 10 == 0) {
            std::printf("t=%.1f %-12s lane=%.0f/%.0f valid=%d obs=%d cones=%zu pos=(%.2f,%.2f) yaw=%.1f w=%.2f\n",
                        t, course::modeName(controller.mode()), lane.center_x, lane.width,
                        lane.valid ? 1 : 0, lane.obstacle_id, det.cones.size(), rx, ry,
                        ryaw * 180.0 / kPi, cmd.angular_z);
        }

        rx += v * std::cos(ryaw) * dt;
        ry += v * std::sin(ryaw) * dt;
        ryaw = course::normalizeAngle(ryaw + w * dt);

        course::DebugInfo info;
        info.mode = controller.mode();
        info.cmd = cmd;
        info.locked_digit = controller.lockedDigit();
        info.confidence = controller.lockedConfidence();
        info.detail = controller.detailText();
        cv::Mat overlay;
        course::drawOverlay(img, det.cones, lane, dig, info, overlay);

        char simtxt[128];
        std::snprintf(simtxt, sizeof(simtxt), "SIM  digit %d  t=%.1fs  pos=(%.1f,%.1f)",
                      digit, t, rx, ry);
        cv::putText(overlay, simtxt, cv::Point(8, 455), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(255, 255, 255), 1);

        writer.write(overlay);

        if (controller.mode() != last_mode) {
            std::printf("t=%.2f  %s -> %s  pos=(%.2f,%.2f) yaw=%.1f v=%.2f w=%.2f\n", t,
                        course::modeName(last_mode), course::modeName(controller.mode()), rx, ry,
                        ryaw * 180.0 / kPi, cmd.linear_x, cmd.angular_z);
            last_mode = controller.mode();
        }
        if (controller.mode() == course::Mode::TRACK && v < 0.01 && std::fabs(w) < 0.05) {
            // keep going a little so the tracker is visible
        }
    }

    writer.release();
    std::printf("simulation done: %s\n", out_path.c_str());
    return 0;
}
