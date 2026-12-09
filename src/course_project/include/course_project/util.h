#pragma once

#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>

namespace course {

template <typename T>
inline T clampValue(T v, T lo, T hi) {
    return std::max(lo, std::min(v, hi));
}

inline double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(v, hi));
}

inline double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

inline double angleDiff(double a, double b) {
    return normalizeAngle(a - b);
}

inline float iou(const cv::Rect2f& a, const cv::Rect2f& b) {
    float x1 = std::max(a.x, b.x);
    float y1 = std::max(a.y, b.y);
    float x2 = std::min(a.x + a.width, b.x + b.width);
    float y2 = std::min(a.y + a.height, b.y + b.height);
    float w = std::max(0.f, x2 - x1);
    float h = std::max(0.f, y2 - y1);
    float inter = w * h;
    float uni = a.area() + b.area() - inter;
    return uni > 0.f ? inter / uni : 0.f;
}

// Order four points as top-left, top-right, bottom-right, bottom-left.
inline void orderQuad(const std::vector<cv::Point2f>& in, std::vector<cv::Point2f>& out) {
    out.resize(4);
    std::vector<cv::Point2f> pts = in;
    std::sort(pts.begin(), pts.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
        return (a.x + a.y) < (b.x + b.y);
    });
    out[0] = pts[0];   // top-left
    out[2] = pts[3];   // bottom-right
    float d1 = std::pow(pts[1].x - out[0].x, 2) + std::pow(pts[1].y - out[0].y, 2);
    float d2 = std::pow(pts[2].x - out[0].x, 2) + std::pow(pts[2].y - out[0].y, 2);
    if (d1 < d2) {
        out[1] = pts[1];   // top-right
        out[3] = pts[2];   // bottom-left
    } else {
        out[1] = pts[2];
        out[3] = pts[1];
    }
}

}  // namespace course
