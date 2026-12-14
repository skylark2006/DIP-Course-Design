#pragma once

#include <string>

namespace course {

struct ConeParams {
    int h_min1 = 0;
    int h_max1 = 20;
    int h_min2 = 165;
    int h_max2 = 180;
    int s_min = 90;
    int s_max = 255;
    int v_min = 55;
    int v_max = 255;

    double min_area = 220.0;
    double max_area_ratio = 0.20;
    double min_aspect = 1.0;       // h / w
    double max_aspect = 5.5;
    double min_extent = 0.30;      // contour area / bbox area
    double max_extent = 0.78;      // reject merged blobs / large flat regions
    int blur_ksize = 5;
    int open_ksize = 3;
    int close_w = 5;
    int close_h = 15;
    double merge_iou = 0.35;
    double roi_top_ratio = 0.18;
};

struct LaneParams {
    double center_init_ratio = 0.5;
    double side_deadband_ratio = 0.02;
    double min_width_ratio = 0.10;
    double max_width_ratio = 0.80;
    double ema_alpha = 0.35;
    double width_ema_alpha = 0.20;
    double obstacle_center_ratio = 0.22;
    double obstacle_min_y_ratio = 0.45;
    double lookahead_min_y = 0.38;
    double lookahead_max_y = 0.96;
    int mask_close_w = 5;
    int mask_close_h = 35;
};

struct ControlParams {
    double cruise_speed = 0.18;
    double slow_speed = 0.10;
    double turn_speed = 0.05;
    double max_angular = 0.55;
    double steer_kp = 1.60;
    double steer_kd = 0.05;

    double obstacle_pass_offset_ratio = 0.30;
    double obstacle_trigger_y_ratio = 0.52;
    double obstacle_passed_y_ratio = 0.90;
    double min_pass_distance = 1.0;
    double max_pass_distance = 3.0;
    double corner_trigger_y_ratio = 0.60;
    double corner_turn_y_ratio = 0.70;
    double max_approach_distance = 3.5;

    double turn_rate = 0.50;
    double turn_angle_deg = 88.0;
    double turn_timeout = 4.5;
    double follow2_min_time = 2.0;
    double exit_min_time = 2.5;
    int exit_no_cone_frames = 18;
    double exit_y_ratio = 0.95;
    double exit_extra_distance = 1.0;
    double stop_hold_time = 0.8;

    double search_rate = 0.35;
    double search_switch_time = 4.0;
    double search_timeout = 30.0;
    // If false, SEARCH holds still and waits for the paper in front.
    bool search_rotate = false;
    int digit_lock_frames = 5;
};

struct TrackParams {
    double target_size = 0.42;     // paper bbox height / image height
    double kp_ang = 1.20;
    double kd_ang = 0.15;
    double max_ang = 0.55;
    double kp_lin = 0.80;
    double max_fwd = 0.22;
    double max_back = 0.12;
    double deadband_x = 0.02;
    // If the paper moves sideways, drive an arc toward it instead of only
    // rotating in place.
    double chase_trigger_x = 0.06;
    double chase_speed = 0.09;
    double lost_stop_time = 0.50;
    double lost_search_time = 3.0;
};

struct DigitParams {
    double paper_min_area_ratio = 0.012;
    double paper_max_area_ratio = 0.60;
    double paper_min_aspect = 0.45;
    double paper_max_aspect = 1.80;
    double digit_min_area_ratio = 0.030;
    double digit_min_height_ratio = 0.22;
    std::string template_dir;
    int classify_every = 10;
    int vote_window = 12;
    int vote_min = 6;
    double min_confidence = 0.45;
};

struct Config {
    int route = 2;                 // 1 = green, 2 = blue

    std::string camera_topic = "/camera/color/image_raw";
    std::string cmd_vel_topic = "/cmd_vel";
    std::string imu_topic = "/imu/data";
    std::string odom_topic = "/odom";
    std::string status_topic = "/course_project/status";

    // Hardware direction mapping. +1 keeps the ROS convention; use -1 when
    // the chassis moves backwards for a positive linear.x, or turns the
    // opposite way for a positive angular.z.
    int cmd_linear_sign = 1;
    int cmd_angular_sign = 1;

    int process_width = 640;
    int process_height = 480;
    bool show_gui = true;
    bool save_debug_video = false;
    std::string debug_video_path = "course_debug.mp4";
    std::string log_path = "course_project_log.csv";

    ConeParams cone;
    LaneParams lane;
    ControlParams control;
    TrackParams track;
    DigitParams digit;

    bool load(const std::string& path, std::string* error);
    std::string dump() const;
};

}  // namespace course
