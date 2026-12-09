#include "course_project/debug_draw.h"

#include <algorithm>
#include <cstdio>
#include <opencv2/imgproc.hpp>

namespace course {

void drawOverlay(const cv::Mat& bgr,
                 const std::vector<Cone>& cones,
                 const LaneObservation& lane,
                 const DigitObservation& digit,
                 const DebugInfo& info,
                 cv::Mat& out) {
    if (bgr.empty()) return;
    out = bgr.clone();
    const int W = out.cols;
    const int H = out.rows;

    // Lane centre and image centre.
    cv::line(out, cv::Point(static_cast<int>(lane.center_x), static_cast<int>(H * 0.35)),
             cv::Point(static_cast<int>(lane.center_x), H), cv::Scalar(255, 200, 0), 2);
    cv::line(out, cv::Point(W / 2, static_cast<int>(H * 0.35)),
             cv::Point(W / 2, H), cv::Scalar(80, 80, 80), 1);

    for (size_t i = 0; i < cones.size(); ++i) {
        const Cone& c = cones[i];
        bool obstacle = (static_cast<int>(i) == lane.obstacle_id);
        bool boundary = (static_cast<int>(i) == lane.left_id ||
                         static_cast<int>(i) == lane.right_id);
        cv::Scalar color = obstacle ? cv::Scalar(0, 0, 255)
                                    : (boundary ? cv::Scalar(0, 255, 0)
                                                : cv::Scalar(0, 200, 255));
        cv::rectangle(out, c.box, color, obstacle ? 3 : 2);
        cv::circle(out, c.base, 4, color, -1);
        if (obstacle) {
            cv::putText(out, "OBS", cv::Point(static_cast<int>(c.box.x),
                                             std::max(12, static_cast<int>(c.box.y) - 4)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 2);
        }
    }

    if (digit.found) {
        cv::rectangle(out, digit.box, cv::Scalar(255, 0, 255), 2);
        char buf[96];
        if (digit.digit >= 0) {
            std::snprintf(buf, sizeof(buf), "digit %d  %.2f", digit.digit, digit.confidence);
        } else {
            std::snprintf(buf, sizeof(buf), "paper (no digit)");
        }
        cv::putText(out, buf,
                    cv::Point(static_cast<int>(digit.box.x),
                              std::max(18, static_cast<int>(digit.box.y) - 6)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 0, 255), 2);
    }

    // Top-left HUD.
    int panel_h = 108;
    cv::Mat roi = out(cv::Rect(0, 0, std::min(W, 440), std::min(H, panel_h)));
    cv::Mat shade(roi.size(), roi.type(), cv::Scalar(0, 0, 0));
    cv::addWeighted(roi, 0.35, shade, 0.65, 0, roi);

    char line1[128];
    std::snprintf(line1, sizeof(line1), "%s   v=%.2f  w=%.2f", modeName(info.mode),
                  info.cmd.linear_x, info.cmd.angular_z);
    cv::putText(out, line1, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 255, 255), 2);

    char line2[160];
    if (info.locked_digit >= 0) {
        std::snprintf(line2, sizeof(line2), "LOCK %d (%.2f)  lane %.0f/%.0f", info.locked_digit,
                      info.confidence, lane.center_x, lane.width);
    } else {
        std::snprintf(line2, sizeof(line2), "lane %.0f/%.0f  cones %d",
                      lane.center_x, lane.width, static_cast<int>(cones.size()));
    }
    cv::putText(out, line2, cv::Point(8, 50), cv::FONT_HERSHEY_SIMPLEX, 0.52,
                cv::Scalar(200, 255, 200), 1);

    cv::putText(out, info.detail, cv::Point(8, 76), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                cv::Scalar(220, 220, 220), 1);

    cv::putText(out, "DIP course project", cv::Point(8, 100),
                cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(180, 180, 180), 1);
}

}  // namespace course
