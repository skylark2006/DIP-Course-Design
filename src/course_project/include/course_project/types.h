#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace course {

struct Cone {
    cv::Rect2f box;
    cv::Point2f base;   // bottom-center of the bounding box (ground contact)
    float area = 0.f;
    float height = 0.f;
    bool is_obstacle = false;
};

struct ConeDetection {
    std::vector<Cone> cones;
    cv::Mat mask;
};

struct LaneObservation {
    bool valid = false;
    float center_x = 0.f;
    float width = 0.f;
    float left_x = 0.f;
    float right_x = 0.f;
    int left_id = -1;
    int right_id = -1;
    int obstacle_id = -1;
};

enum class Mode {
    INIT = 0,
    FOLLOW_1,
    PASS_1,
    APPROACH_TURN,
    TURN_LEFT,
    FOLLOW_2,
    SEARCH,
    TRACK,
    STOP,
    TURN_LEFT_2,
    FOLLOW_3
};

const char* modeName(Mode m);

struct Command {
    double linear_x = 0.0;
    double angular_z = 0.0;
};

struct DigitObservation {
    bool found = false;
    int digit = -1;              // 0, 1, 2
    float confidence = 0.f;      // 0..1
    cv::Rect2f box;              // in the processed image
    cv::Point2f center;
    float size_norm = 0.f;       // box.height / image height
    cv::Mat paper;               // warped paper (debug)
    cv::Mat binary;              // normalized digit (debug)
};

struct ImuState {
    bool valid = false;
    bool has_orientation = false;
    double yaw = 0.0;            // rad, normalised to [-pi, pi]
    double yaw_rate = 0.0;       // rad/s
    double stamp = 0.0;
};

struct OdomState {
    bool valid = false;
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    double stamp = 0.0;
};

struct DebugFrame {
    cv::Mat overlay;             // BGR image with drawings
    cv::Mat cone_mask;           // binary cone mask
    cv::Mat digit_binary;        // normalized digit
    std::string state_text;
    std::string detail_text;
};

}  // namespace course
