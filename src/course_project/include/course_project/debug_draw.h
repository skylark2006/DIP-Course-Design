#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <vector>
#include "course_project/types.h"

namespace course {

struct DebugInfo {
    Mode mode = Mode::INIT;
    Command cmd;
    int locked_digit = -1;
    float confidence = 0.f;
    std::string detail;
};

void drawOverlay(const cv::Mat& bgr,
                 const std::vector<Cone>& cones,
                 const LaneObservation& lane,
                 const DigitObservation& digit,
                 const DebugInfo& info,
                 cv::Mat& out);

}  // namespace course
