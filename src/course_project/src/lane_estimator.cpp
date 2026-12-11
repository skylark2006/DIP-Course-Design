#include "course_project/lane_estimator.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include "course_project/util.h"

namespace course {

LaneEstimator::LaneEstimator(const LaneParams& params) : p_(params) {}

void LaneEstimator::reset() {
    init_ = false;
    center_x_ = 0.f;
    width_ = 0.f;
}

LaneObservation LaneEstimator::update(const cv::Mat& mask, const std::vector<Cone>& cones,
                                      const cv::Size& size) {
    if (mask.empty() || mask.type() != CV_8UC1) {
        return update(cones, size);
    }

    // When individual cones are available, their base points give a cleaner
    // centre than the binary mask. Use the mask gap only as a fallback.
    LaneObservation cone_obs = update(cones, size);
    if (cone_obs.valid) return cone_obs;

    LaneObservation obs;
    const int W = size.width;
    const int H = size.height;

    if (!init_) {
        center_x_ = W * static_cast<float>(p_.center_init_ratio);
        width_ = 0.f;
        init_ = true;
    }

    int y0 = static_cast<int>(H * 0.50);
    int y1 = static_cast<int>(H * 0.82);
    if (y1 <= y0) return update(cones, size);

    // The cone-detector mask is deliberately not blurred so that individual
    // cones stay separate. For the corridor gap, merge each side into a solid
    // band: this removes gaps between fragments of the same cone and leaves
    // the lane (and, near an obstacle, the two half-lanes) as the only gaps.
    cv::Mat lane_mask;
    cv::morphologyEx(mask, lane_mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(
                         cv::MORPH_RECT, cv::Size(std::max(1, p_.mask_close_w),
                                                   std::max(1, p_.mask_close_h))));

    std::vector<float> gap_centers;
    std::vector<float> gap_widths;

    for (int y = y0; y <= y1; y += 4) {
        const uchar* row = lane_mask.ptr<uchar>(y);
        std::vector<std::pair<int, int> > runs;
        int x = 0;
        while (x < W) {
            while (x < W && row[x] == 0) ++x;
            if (x >= W) break;
            int s = x;
            while (x < W && row[x] != 0) ++x;
            runs.push_back(std::make_pair(s, x - 1));
        }
        if (runs.size() < 2) continue;

        // The lane is the gap between the outermost (leftmost and rightmost)
        // cone groups. Interior runs are obstacles; ignoring them keeps the
        // corridor centre stable while an obstacle is in the middle.
        int gs = runs.front().second + 1;
        int ge = runs.back().first - 1;
        if (gs <= 1 || ge >= W - 2) continue;
        float gw = static_cast<float>(ge - gs + 1);
        if (gw < W * 0.10f || gw > W * 0.85f) continue;
        gap_centers.push_back(0.5f * static_cast<float>(gs + ge));
        gap_widths.push_back(gw);
    }

    if (!gap_centers.empty()) {
        std::sort(gap_centers.begin(), gap_centers.end());
        std::sort(gap_widths.begin(), gap_widths.end());
        float med_c = gap_centers[gap_centers.size() / 2];
        float med_w = gap_widths[gap_widths.size() / 2];
        float a = static_cast<float>(p_.ema_alpha);
        center_x_ = (1.f - a) * center_x_ + a * med_c;
        if (width_ <= 0.f) {
            width_ = med_w;
        } else {
            float aw = static_cast<float>(p_.width_ema_alpha);
            width_ = (1.f - aw) * width_ + aw * med_w;
        }
    } else if (width_ <= 0.f) {
        width_ = W * 0.40f;
    }

    center_x_ = clampValue(center_x_, W * 0.12f, W * 0.88f);

    float best_obs = -1.f;
    int obstacle_id = -1;
    float center_tol = static_cast<float>(p_.obstacle_center_ratio) *
                       std::max(width_, W * 0.18f);
    for (size_t i = 0; i < cones.size(); ++i) {
        const Cone& c = cones[i];
        if (c.base.y < H * static_cast<float>(p_.obstacle_min_y_ratio)) continue;
        if (std::fabs(c.base.x - center_x_) > center_tol) continue;
        float score = c.base.y + c.area * 1e-4f;
        if (score > best_obs) {
            best_obs = score;
            obstacle_id = static_cast<int>(i);
        }
    }

    obs.valid = !gap_centers.empty();
    obs.center_x = center_x_;
    obs.width = width_;
    obs.obstacle_id = obstacle_id;
    return obs;
}

LaneObservation LaneEstimator::update(const std::vector<Cone>& cones, const cv::Size& size) {
    LaneObservation obs;
    const float W = static_cast<float>(size.width);
    const float H = static_cast<float>(size.height);

    if (!init_) {
        center_x_ = W * static_cast<float>(p_.center_init_ratio);
        width_ = 0.f;
        init_ = true;
    }

    const float ref_y = H * 0.62f;
    const float y_min = H * static_cast<float>(p_.lookahead_min_y);
    const float y_max = H * static_cast<float>(p_.lookahead_max_y);
    const float deadband = W * static_cast<float>(p_.side_deadband_ratio);

    std::vector<int> left_ids;
    std::vector<int> right_ids;
    for (size_t i = 0; i < cones.size(); ++i) {
        const Cone& c = cones[i];
        if (c.base.y < y_min || c.base.y > y_max) continue;
        if (c.height < 10.f || c.area < 150.f) continue;
        if (c.base.x < center_x_ - deadband) left_ids.push_back(static_cast<int>(i));
        else if (c.base.x > center_x_ + deadband) right_ids.push_back(static_cast<int>(i));
    }

    // Data association: choose a left/right pair at a similar depth, whose
    // width and centre are consistent with the previous frame. This avoids
    // using one near cone and one far cone (which biases the centre) and
    // rejects an obstacle paired with a boundary.
    float best_score = 1e18f;
    int best_l = -1, best_r = -1;
    float best_w = 0.f, best_c = 0.f;

    float min_w = W * static_cast<float>(p_.min_width_ratio);
    float max_w = W * static_cast<float>(p_.max_width_ratio);

    for (size_t a = 0; a < left_ids.size(); ++a) {
        for (size_t b = 0; b < right_ids.size(); ++b) {
            const Cone& l = cones[left_ids[a]];
            const Cone& r = cones[right_ids[b]];
            float w = r.base.x - l.base.x;
            if (w < min_w || w > max_w) continue;

            float same_depth = std::fabs(l.base.y - r.base.y);
            float depth = std::fabs(std::max(l.base.y, r.base.y) - ref_y);
            float mid = 0.5f * (l.base.x + r.base.x);
            float center_pen = std::fabs(mid - center_x_);
            float width_pen = (width_ > 0.f) ? std::fabs(w - width_) / width_ : 0.f;

            float score = same_depth + 0.25f * depth + 0.4f * center_pen +
                          260.f * width_pen;
            if (score < best_score) {
                best_score = score;
                best_l = left_ids[a];
                best_r = right_ids[b];
                best_w = w;
                best_c = mid;
            }
        }
    }

    bool valid = best_l >= 0 && best_r >= 0;
    if (valid) {
        float a = static_cast<float>(p_.ema_alpha);
        center_x_ = (1.f - a) * center_x_ + a * best_c;
        if (width_ <= 0.f) {
            width_ = best_w;
        } else {
            float aw = static_cast<float>(p_.width_ema_alpha);
            width_ = (1.f - aw) * width_ + aw * best_w;
        }
    } else if (width_ <= 0.f) {
        width_ = W * 0.40f;
    }

    center_x_ = clampValue(center_x_, W * 0.12f, W * 0.88f);

    // The nearest cone whose base is inside the corridor is the obstacle.
    float best_obs = -1.f;
    int obstacle_id = -1;
    float center_tol = static_cast<float>(p_.obstacle_center_ratio) *
                       std::max(width_, W * 0.18f);
    for (size_t i = 0; i < cones.size(); ++i) {
        const Cone& c = cones[i];
        if (c.base.y < H * static_cast<float>(p_.obstacle_min_y_ratio)) continue;
        if (std::fabs(c.base.x - center_x_) > center_tol) continue;
        float score = c.base.y + c.area * 1e-4f;
        if (score > best_obs) {
            best_obs = score;
            obstacle_id = static_cast<int>(i);
        }
    }

    obs.valid = valid;
    obs.center_x = center_x_;
    obs.width = width_;
    obs.left_id = best_l;
    obs.right_id = best_r;
    obs.obstacle_id = obstacle_id;
    obs.left_x = best_l >= 0 ? cones[best_l].base.x : 0.f;
    obs.right_x = best_r >= 0 ? cones[best_r].base.x : 0.f;
    return obs;
}

}  // namespace course
