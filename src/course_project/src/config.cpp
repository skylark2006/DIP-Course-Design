#include "course_project/config.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

namespace course {
namespace {

std::string trim(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string stripComment(const std::string& s) {
    bool in_quote = false;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '"' || s[i] == '\'') in_quote = !in_quote;
        if (!in_quote && s[i] == '#') return s.substr(0, i);
    }
    return s;
}

std::string unquote(const std::string& s) {
    if (s.size() >= 2 &&
        ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

}  // namespace

bool Config::load(const std::string& path, std::string* error) {
    std::ifstream in(path.c_str());
    if (!in.is_open()) {
        if (error) *error = "cannot open config file: " + path;
        return false;
    }

    std::map<std::string, std::string> kv;
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        line = trim(stripComment(line));
        if (line.empty()) continue;
        size_t pos = line.find(':');
        if (pos == std::string::npos) {
            if (error) {
                std::ostringstream oss;
                oss << "config line " << line_no << " has no ':'";
                *error = oss.str();
            }
            return false;
        }
        std::string key = trim(line.substr(0, pos));
        std::string value = unquote(trim(line.substr(pos + 1)));
        if (!key.empty()) kv[key] = value;
    }

    bool ok = true;
    auto fail = [&](const std::string& key, const std::string& value) {
        if (error) *error = "bad value for '" + key + "': " + value;
        ok = false;
    };
    auto geti = [&](const std::string& key, int& dst) {
        auto it = kv.find(key);
        if (it == kv.end()) return;
        try { dst = std::stoi(it->second); } catch (...) { fail(key, it->second); }
    };
    auto getd = [&](const std::string& key, double& dst) {
        auto it = kv.find(key);
        if (it == kv.end()) return;
        try { dst = std::stod(it->second); } catch (...) { fail(key, it->second); }
    };
    auto getb = [&](const std::string& key, bool& dst) {
        auto it = kv.find(key);
        if (it == kv.end()) return;
        std::string v = it->second;
        std::transform(v.begin(), v.end(), v.begin(), ::tolower);
        if (v == "true" || v == "1" || v == "yes" || v == "on") dst = true;
        else if (v == "false" || v == "0" || v == "no" || v == "off") dst = false;
        else fail(key, it->second);
    };
    auto gets = [&](const std::string& key, std::string& dst) {
        auto it = kv.find(key);
        if (it != kv.end()) dst = it->second;
    };

    geti("route", route);
    gets("camera_topic", camera_topic);
    gets("cmd_vel_topic", cmd_vel_topic);
    gets("imu_topic", imu_topic);
    gets("odom_topic", odom_topic);
    gets("status_topic", status_topic);
    geti("cmd_linear_sign", cmd_linear_sign);
    geti("cmd_angular_sign", cmd_angular_sign);
    geti("process_width", process_width);
    geti("process_height", process_height);
    getb("show_gui", show_gui);
    getb("save_debug_video", save_debug_video);
    gets("debug_video_path", debug_video_path);
    gets("log_path", log_path);

    geti("cone.h_min1", cone.h_min1);
    geti("cone.h_max1", cone.h_max1);
    geti("cone.h_min2", cone.h_min2);
    geti("cone.h_max2", cone.h_max2);
    geti("cone.s_min", cone.s_min);
    geti("cone.s_max", cone.s_max);
    geti("cone.v_min", cone.v_min);
    geti("cone.v_max", cone.v_max);
    getd("cone.min_area", cone.min_area);
    getd("cone.max_area_ratio", cone.max_area_ratio);
    getd("cone.min_aspect", cone.min_aspect);
    getd("cone.max_aspect", cone.max_aspect);
    getd("cone.min_extent", cone.min_extent);
    getd("cone.max_extent", cone.max_extent);
    geti("cone.blur_ksize", cone.blur_ksize);
    geti("cone.open_ksize", cone.open_ksize);
    geti("cone.close_w", cone.close_w);
    geti("cone.close_h", cone.close_h);
    getd("cone.merge_iou", cone.merge_iou);
    getd("cone.roi_top_ratio", cone.roi_top_ratio);

    getd("lane.center_init_ratio", lane.center_init_ratio);
    getd("lane.side_deadband_ratio", lane.side_deadband_ratio);
    getd("lane.min_width_ratio", lane.min_width_ratio);
    getd("lane.max_width_ratio", lane.max_width_ratio);
    getd("lane.ema_alpha", lane.ema_alpha);
    getd("lane.width_ema_alpha", lane.width_ema_alpha);
    getd("lane.obstacle_center_ratio", lane.obstacle_center_ratio);
    getd("lane.obstacle_min_y_ratio", lane.obstacle_min_y_ratio);
    getd("lane.lookahead_min_y", lane.lookahead_min_y);
    getd("lane.lookahead_max_y", lane.lookahead_max_y);
    geti("lane.mask_close_w", lane.mask_close_w);
    geti("lane.mask_close_h", lane.mask_close_h);

    getd("control.cruise_speed", control.cruise_speed);
    getd("control.slow_speed", control.slow_speed);
    getd("control.turn_speed", control.turn_speed);
    getd("control.max_angular", control.max_angular);
    getd("control.steer_kp", control.steer_kp);
    getd("control.steer_kd", control.steer_kd);
    getd("control.obstacle_pass_offset_ratio", control.obstacle_pass_offset_ratio);
    getd("control.obstacle_trigger_y_ratio", control.obstacle_trigger_y_ratio);
    getd("control.obstacle_passed_y_ratio", control.obstacle_passed_y_ratio);
    getd("control.min_pass_distance", control.min_pass_distance);
    getd("control.max_pass_distance", control.max_pass_distance);
    getd("control.corner_trigger_y_ratio", control.corner_trigger_y_ratio);
    getd("control.corner_turn_y_ratio", control.corner_turn_y_ratio);
    getd("control.max_approach_distance", control.max_approach_distance);
    getd("control.turn_rate", control.turn_rate);
    getd("control.turn_angle_deg", control.turn_angle_deg);
    getd("control.turn_timeout", control.turn_timeout);
    getd("control.follow2_min_time", control.follow2_min_time);
    getd("control.exit_min_time", control.exit_min_time);
    geti("control.exit_no_cone_frames", control.exit_no_cone_frames);
    getd("control.exit_y_ratio", control.exit_y_ratio);
    getd("control.exit_extra_distance", control.exit_extra_distance);
    getd("control.stop_hold_time", control.stop_hold_time);
    getd("control.search_rate", control.search_rate);
    getd("control.search_switch_time", control.search_switch_time);
    getd("control.search_timeout", control.search_timeout);
    getb("control.search_rotate", control.search_rotate);
    geti("control.digit_lock_frames", control.digit_lock_frames);

    getd("track.target_size", track.target_size);
    getd("track.kp_ang", track.kp_ang);
    getd("track.kd_ang", track.kd_ang);
    getd("track.max_ang", track.max_ang);
    getd("track.kp_lin", track.kp_lin);
    getd("track.max_fwd", track.max_fwd);
    getd("track.max_back", track.max_back);
    getd("track.deadband_x", track.deadband_x);
    getd("track.chase_trigger_x", track.chase_trigger_x);
    getd("track.chase_speed", track.chase_speed);
    getd("track.lost_stop_time", track.lost_stop_time);
    getd("track.lost_search_time", track.lost_search_time);

    getd("digit.paper_min_area_ratio", digit.paper_min_area_ratio);
    getd("digit.paper_max_area_ratio", digit.paper_max_area_ratio);
    getd("digit.paper_min_aspect", digit.paper_min_aspect);
    getd("digit.paper_max_aspect", digit.paper_max_aspect);
    getd("digit.digit_min_area_ratio", digit.digit_min_area_ratio);
    getd("digit.digit_min_height_ratio", digit.digit_min_height_ratio);
    gets("digit.template_dir", digit.template_dir);
    geti("digit.classify_every", digit.classify_every);
    geti("digit.vote_window", digit.vote_window);
    geti("digit.vote_min", digit.vote_min);
    getd("digit.min_confidence", digit.min_confidence);

    if (route != 1 && route != 2) {
        if (error) *error = "route must be 1 or 2";
        ok = false;
    }
    if (cmd_linear_sign != 1 && cmd_linear_sign != -1) {
        if (error) *error = "cmd_linear_sign must be 1 or -1";
        ok = false;
    }
    if (cmd_angular_sign != 1 && cmd_angular_sign != -1) {
        if (error) *error = "cmd_angular_sign must be 1 or -1";
        ok = false;
    }
    if (process_width < 160 || process_height < 120) {
        if (error) *error = "process size too small";
        ok = false;
    }
    return ok;
}

std::string Config::dump() const {
    std::ostringstream oss;
    oss << "route=" << route << "\n"
        << "camera=" << camera_topic << "\n"
        << "cmd_vel=" << cmd_vel_topic << "\n"
        << "imu=" << imu_topic << "\n"
        << "odom=" << odom_topic << "\n"
        << "size=" << process_width << "x" << process_height << "\n"
        << "cone.h=[" << cone.h_min1 << "," << cone.h_max1 << "] U ["
        << cone.h_min2 << "," << cone.h_max2 << "] S>=" << cone.s_min
        << " V>=" << cone.v_min << "\n"
        << "cone.area>=" << cone.min_area << " aspect=[" << cone.min_aspect
        << "," << cone.max_aspect << "]\n"
        << "control.cruise=" << control.cruise_speed << " turn=" << control.turn_rate
        << "\n"
        << "track.target_size=" << track.target_size << "\n";
    return oss.str();
}

}  // namespace course
