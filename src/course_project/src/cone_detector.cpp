#include "course_project/cone_detector.h"

#include <algorithm>
#include <opencv2/imgproc.hpp>
#include "course_project/util.h"

namespace course {

ConeDetector::ConeDetector(const ConeParams& params) : p_(params) {}

ConeDetection ConeDetector::detect(const cv::Mat& bgr) {
    ConeDetection out;
    if (bgr.empty()) return out;

    const int W = bgr.cols;
    const int H = bgr.rows;

    cv::Mat blurred;
    int k = std::max(1, p_.blur_ksize | 1);
    cv::GaussianBlur(bgr, blurred, cv::Size(k, k), 0);

    cv::Mat hsv;
    cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);

    cv::Mat m1, m2, mask;
    cv::inRange(hsv, cv::Scalar(p_.h_min1, p_.s_min, p_.v_min),
                cv::Scalar(p_.h_max1, p_.s_max, p_.v_max), m1);
    cv::inRange(hsv, cv::Scalar(p_.h_min2, p_.s_min, p_.v_min),
                cv::Scalar(p_.h_max2, p_.s_max, p_.v_max), m2);
    cv::bitwise_or(m1, m2, mask);

    int top = static_cast<int>(H * p_.roi_top_ratio);
    if (top > 0) mask.rowRange(0, std::min(top, H)).setTo(0);

    cv::Mat kopen = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(std::max(1, p_.open_ksize), std::max(1, p_.open_ksize)));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kopen);

    // Traffic cones have a white reflective band which splits the orange body.
    // A tall vertical close bridges that band.
    cv::Mat kclose = cv::getStructuringElement(
        cv::MORPH_RECT, cv::Size(std::max(1, p_.close_w), std::max(1, p_.close_h)));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kclose);

    cv::Mat kclose2 = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(std::max(1, p_.close_w), std::max(1, p_.close_w)));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kclose2);

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    const double max_area = p_.max_area_ratio * W * H;
    std::vector<Cone> raw;
    raw.reserve(contours.size());

    // Collect fragments first. A cone split by its white band must be merged
    // before the aspect/extent filters, otherwise the wide bottom fragment is
    // thrown away and the cone is lost.
    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area < p_.min_area * 0.10) continue;

        cv::Rect box = cv::boundingRect(contours[i]);
        if (box.width < 4 || box.height < 4) continue;

        Cone c;
        c.box = cv::Rect2f(static_cast<float>(box.x), static_cast<float>(box.y),
                           static_cast<float>(box.width), static_cast<float>(box.height));
        c.base = cv::Point2f(box.x + box.width * 0.5f,
                             static_cast<float>(box.y + box.height));
        c.area = static_cast<float>(area);
        c.height = static_cast<float>(box.height);
        raw.push_back(c);
    }

    // Merge fragments that belong to the same cone (e.g. body split by a white band).
    std::vector<bool> used(raw.size(), false);
    std::vector<Cone> merged;
    for (size_t i = 0; i < raw.size(); ++i) {
        if (used[i]) continue;
        Cone acc = raw[i];
        used[i] = true;
        bool changed = true;
        while (changed) {
            changed = false;
            for (size_t j = 0; j < raw.size(); ++j) {
                if (used[j]) continue;
                const Cone& b = raw[j];
                float x_overlap = std::max(0.f, std::min(acc.box.x + acc.box.width,
                                                       b.box.x + b.box.width) -
                                                    std::max(acc.box.x, b.box.x));
                float min_w = std::min(acc.box.width, b.box.width);
                float cx_acc = acc.box.x + acc.box.width * 0.5f;
                float cx_b = b.box.x + b.box.width * 0.5f;
                bool center_close = std::fabs(cx_acc - cx_b) <
                                    0.28f * std::max(acc.box.width, b.box.width);
                bool same_column = center_close && x_overlap > 0.45f * min_w;

                float acc_bottom = acc.box.y + acc.box.height;
                float b_bottom = b.box.y + b.box.height;
                float vertical_gap = std::max(acc.box.y, b.box.y) -
                                     std::min(acc_bottom, b_bottom);
                bool stacked = same_column && vertical_gap < 0.55f * std::max(acc.height, b.height) &&
                               vertical_gap > -0.25f * std::min(acc.height, b.height);

                if (iou(acc.box, b.box) > p_.merge_iou || stacked) {
                    float x1 = std::min(acc.box.x, b.box.x);
                    float y1 = std::min(acc.box.y, b.box.y);
                    float x2 = std::max(acc.box.x + acc.box.width, b.box.x + b.box.width);
                    float y2 = std::max(acc.box.y + acc.box.height, b.box.y + b.box.height);
                    acc.box = cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
                    acc.base = cv::Point2f(x1 + (x2 - x1) * 0.5f, y2);
                    acc.area += b.area;
                    acc.height = y2 - y1;
                    used[j] = true;
                    changed = true;
                }
            }
        }
        merged.push_back(acc);
    }

    std::vector<Cone> final_cones;
    for (size_t i = 0; i < merged.size(); ++i) {
        const Cone& c = merged[i];
        if (c.area < p_.min_area || c.area > max_area) continue;
        if (c.box.width < 6.f || c.box.height < 12.f) continue;

        float aspect = c.box.height / c.box.width;
        if (aspect < p_.min_aspect || aspect > p_.max_aspect) continue;

        float extent = c.area / c.box.area();
        if (extent < p_.min_extent || extent > p_.max_extent) continue;

        final_cones.push_back(c);
    }

    std::sort(final_cones.begin(), final_cones.end(), [](const Cone& a, const Cone& b) {
        return a.base.y > b.base.y;
    });

    out.cones = final_cones;
    out.mask = mask;
    return out;
}

}  // namespace course
