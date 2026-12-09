#pragma once

#include <opencv2/core.hpp>
#include <vector>
#include "course_project/config.h"
#include "course_project/types.h"

namespace course {

class LaneEstimator {
public:
    explicit LaneEstimator(const LaneParams& params);

    LaneObservation update(const std::vector<Cone>& cones, const cv::Size& size);
    LaneObservation update(const cv::Mat& mask, const std::vector<Cone>& cones,
                           const cv::Size& size);

    void reset();

    float center() const { return center_x_; }
    float width() const { return width_; }
    bool initialized() const { return init_; }

private:
    LaneParams p_;
    bool init_ = false;
    float center_x_ = 0.f;
    float width_ = 0.f;
};

}  // namespace course
