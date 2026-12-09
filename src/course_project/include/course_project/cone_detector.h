#pragma once

#include <opencv2/core.hpp>
#include "course_project/config.h"
#include "course_project/types.h"

namespace course {

class ConeDetector {
public:
    explicit ConeDetector(const ConeParams& params);

    ConeDetection detect(const cv::Mat& bgr);

private:
    ConeParams p_;
};

}  // namespace course
