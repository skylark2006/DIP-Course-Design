#include "course_project/track_controller.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include "course_project/util.h"

namespace course {

namespace {
const double kPi = 3.14159265358979323846;
constexpr double kRoute2Follow1GuardSec = 3.0;
constexpr int kRoute2PassFrames = 3;
constexpr double kRoute2OpenLoopTurnDeg = 45.0;
constexpr double kRoute2Follow2GuardSec = 5.0;
constexpr double kRoute2Follow2TimeoutSec = 15.0;
constexpr int kRoute2SecondTurnConfirmFrames = 3;
constexpr int kRoute2SecondTurnMinCones = 3;
constexpr double kRoute2SecondTurnMinYRatio = 0.87;
constexpr double kRoute2SecondTurnRowToleranceRatio = 0.05;
constexpr double kRoute2SecondTurnDeg = 90.0;
constexpr double kRoute2FinalStraightSec = 2.0;

int countNearRowCones(const std::vector<Cone>& cones, int height) {
    const double min_y = height * kRoute2SecondTurnMinYRatio;
    const double tolerance = height * kRoute2SecondTurnRowToleranceRatio;
    std::vector<float> bottom_positions;
    for (const Cone& cone : cones) {
        if (cone.base.y >= min_y) bottom_positions.push_back(cone.base.y);
    }
    std::sort(bottom_positions.begin(), bottom_positions.end());

    int max_count = 0;
    size_t first = 0;
    for (size_t last = 0; last < bottom_positions.size(); ++last) {
        while (bottom_positions[last] - bottom_positions[first] > tolerance) ++first;
        max_count = std::max(max_count, static_cast<int>(last - first + 1));
    }
    return max_count;
}

int passSignFirst(int route) {
    // Route 2 (blue): first obstacle on the right, corner obstacle on the left.
    // Route 1 (green): mirror image.
    return (route == 2) ? +1 : -1;
}
}  // namespace

TrackController::TrackController(const Config& config) : cfg_(config) {
    reset();
}

void TrackController::reset() {
    mode_ = Mode::INIT;
    mode_start_t_ = 0.0;
    last_t_ = -1.0;
    last_cmd_ = Command();
    current_odom_ = OdomState();
    mode_entry_odom_x_ = 0.0;
    mode_entry_odom_y_ = 0.0;
    mode_entry_odom_valid_ = false;
    last_error_ = 0.f;
    filtered_error_ = 0.f;
    obstacle_seen_ = false;
    obstacle_miss_count_ = 0;
    obstacle_passed_count_ = 0;
    obstacle_x_ = 0.f;
    obstacle_y_ = 0.f;
    corner_seen_ = false;
    turn_yaw_initialized_ = false;
    turn_start_yaw_ = 0.0;
    turn_start_t_ = 0.0;
    turn_align_count_ = 0;
    turn_entry_odom_x_ = 0.0;
    turn_entry_odom_y_ = 0.0;
    second_turn_row_frames_ = 0;
    no_cone_count_ = 0;
    no_cone_started_ = false;
    no_cone_start_x_ = 0.0;
    no_cone_start_y_ = 0.0;
    no_cone_start_t_ = 0.0;
    search_dir_ = 1;
    last_search_dir_ = 1;
    search_switch_t_ = 0.0;
    vote_digits_.clear();
    vote_conf_.clear();
    locked_digit_ = -1;
    locked_conf_ = 0.f;
    stable_count_ = 0;
    last_digit_t_ = -1.0;
    last_digit_error_ = 0.f;
    stop_is_exit_ = false;
    status_ = "INIT";
    detail_.clear();
    transition_detail_.clear();
    status_counter_ = 0;
}

void TrackController::enter(Mode m, double t, const char* reason,
                            double measured, double threshold) {
    std::ostringstream event;
    event << modeName(mode_) << " -> " << modeName(m)
          << " reason=" << reason << " measured=" << measured << " threshold=" << threshold
          << " elapsed_s=" << t - mode_start_t_
          << " travel_m=" << distanceSinceModeEntry(current_odom_)
          << " travel_valid=" << (current_odom_.valid && mode_entry_odom_valid_);
    transition_detail_ = event.str();
    mode_ = m;
    mode_start_t_ = t;
    mode_entry_odom_x_ = current_odom_.x;
    mode_entry_odom_y_ = current_odom_.y;
    mode_entry_odom_valid_ = current_odom_.valid;
    status_ = modeName(m);
    switch (m) {
        case Mode::PASS_1:
            obstacle_miss_count_ = 0;
            obstacle_passed_count_ = 0;
            break;
        case Mode::TURN_LEFT:
            turn_yaw_initialized_ = false;
            turn_align_count_ = 0;
            break;
        case Mode::APPROACH_TURN:
            no_cone_count_ = 0;
            break;
        case Mode::FOLLOW_2:
            second_turn_row_frames_ = 0;
            no_cone_count_ = 0;
            no_cone_started_ = false;
            break;
        case Mode::SEARCH:
            clearDigitVote();
            search_switch_t_ = t;
            search_dir_ = last_search_dir_;
            break;
        case Mode::TRACK:
            last_error_ = 0.f;
            filtered_error_ = 0.f;
            last_digit_t_ = t;
            break;
        case Mode::STOP:
            last_cmd_ = Command();
            break;
        default:
            break;
    }
}

Command TrackController::stopCommand() {
    last_cmd_ = Command();
    return last_cmd_;
}

Command TrackController::steerTo(float target_x, const LaneObservation& lane, double speed,
                                 double /*t*/, double dt, int image_width) {
    if (image_width <= 0) image_width = image_width_;
    float half = image_width * 0.5f;
    float error = (target_x - half) / static_cast<float>(image_width);
    if (std::fabs(error) < 0.005f) error = 0.f;

    float filtered = 0.7f * filtered_error_ + 0.3f * error;
    float d_error = (filtered - filtered_error_) / std::max(0.01f, static_cast<float>(dt));
    filtered_error_ = filtered;

    double az = -cfg_.control.steer_kp * error - cfg_.control.steer_kd * d_error;
    az = clampd(az, -cfg_.control.max_angular, cfg_.control.max_angular);

    double vx = speed;
    if (std::fabs(error) > 0.20f) vx *= 0.75;
    if (lane.width > 0.f && lane.width < image_width * 0.18f) vx *= 0.75;

    Command c;
    c.linear_x = vx;
    c.angular_z = az;
    last_cmd_ = c;
    return c;
}

Command TrackController::followLane(const LaneObservation& lane, double speed,
                                    double t, double dt) {
    float target = (lane.valid && lane.width > 0.f) ? lane.center_x
                                                    : image_width_ * 0.5f;
    return steerTo(target, lane, speed, t, dt, image_width_);
}

int TrackController::findNearestCone(const std::vector<Cone>& cones, float x, float y_min,
                                     float x_tol, int* index) const {
    int best = -1;
    float best_y = -1.f;
    for (size_t i = 0; i < cones.size(); ++i) {
        const Cone& c = cones[i];
        if (c.base.y < y_min) continue;
        if (std::fabs(c.base.x - x) > x_tol) continue;
        if (c.base.y > best_y) {
            best_y = c.base.y;
            best = static_cast<int>(i);
        }
    }
    if (index) *index = best;
    return best;
}

bool TrackController::conesAhead(const std::vector<Cone>& cones, float y_ratio,
                                 int image_height) const {
    float y_limit = image_height * y_ratio;
    for (size_t i = 0; i < cones.size(); ++i) {
        if (cones[i].base.y < y_limit && cones[i].height > 10.f && cones[i].area > 100.f) {
            return true;
        }
    }
    return false;
}

double TrackController::distanceSinceModeEntry(const OdomState& odom) const {
    if (!odom.valid || !mode_entry_odom_valid_) return 0.0;
    return std::hypot(odom.x - mode_entry_odom_x_, odom.y - mode_entry_odom_y_);
}

void TrackController::clearDigitVote() {
    vote_digits_.clear();
    vote_conf_.clear();
    locked_digit_ = -1;
    locked_conf_ = 0.f;
    stable_count_ = 0;
}

void TrackController::updateDigitVote(const DigitObservation& digit) {
    if (!digit.found || digit.digit < 0) return;
    if (digit.confidence < 0.35f) return;

    vote_digits_.push_back(digit.digit);
    vote_conf_.push_back(digit.confidence);
    while (static_cast<int>(vote_digits_.size()) > cfg_.digit.vote_window) {
        vote_digits_.pop_front();
        vote_conf_.pop_front();
    }

    int counts[3] = {0, 0, 0};
    float sum[3] = {0.f, 0.f, 0.f};
    for (size_t i = 0; i < vote_digits_.size(); ++i) {
        int d = vote_digits_[i];
        if (d >= 0 && d < 3) {
            ++counts[d];
            sum[d] += vote_conf_[i];
        }
    }
    int best = 0;
    for (int d = 1; d < 3; ++d) {
        if (counts[d] > counts[best]) best = d;
    }
    int need = std::max(3, cfg_.digit.vote_min);
    if (counts[best] >= need) {
        float avg = sum[best] / std::max(1, counts[best]);
        if (avg >= cfg_.digit.min_confidence) {
            float n = static_cast<float>(counts[best]) / static_cast<float>(vote_digits_.size());
            if (n >= 0.55f) {
                locked_digit_ = best;
                locked_conf_ = avg;
            }
        }
    }
}

Command TrackController::update(const std::vector<Cone>& cones,
                                const LaneObservation& lane,
                                const DigitObservation& digit,
                                const ImuState& imu,
                                const OdomState& odom,
                                double time_sec,
                                double dt) {
    if (last_t_ < 0.0) {
        last_t_ = time_sec;
        mode_start_t_ = time_sec;
        dt = 0.03;
    }
    if (dt <= 0.0 || dt > 0.5) dt = 0.03;
    last_t_ = time_sec;
    current_odom_ = odom;

    const int W = image_width_;
    const int H = image_height_;
    const bool route2 = cfg_.route == 2;
    const bool heading_valid = imu.valid && imu.has_orientation;
    const float pass1 = static_cast<float>(passSignFirst(cfg_.route));
    const float pass2 = -pass1;
    bool ahead = conesAhead(cones, static_cast<float>(cfg_.control.exit_y_ratio), H);

    ++status_counter_;
    if (status_counter_ % 10 == 0) {
        std::ostringstream oss;
        oss << "lane=" << static_cast<int>(lane.center_x) << "/"
            << static_cast<int>(lane.width) << " cones=" << cones.size()
            << " obs=" << lane.obstacle_id;
        if (digit.found) {
            oss << " digit=" << digit.digit << " conf=" << digit.confidence
                << " size=" << digit.size_norm;
        }
        detail_ = oss.str();
    }

    switch (mode_) {
        case Mode::INIT: {
            if (time_sec - mode_start_t_ < 0.25) return stopCommand();
            enter(Mode::FOLLOW_1, time_sec, "init_elapsed_s", time_sec - mode_start_t_, 0.25);
            return followLane(lane, cfg_.control.slow_speed, time_sec, dt);
        }

        case Mode::FOLLOW_1: {
            const bool can_enter_pass = !route2 || time_sec - mode_start_t_ >= kRoute2Follow1GuardSec;
            if (can_enter_pass && lane.obstacle_id >= 0 &&
                lane.obstacle_id < static_cast<int>(cones.size())) {
                const Cone& ob = cones[lane.obstacle_id];
                if (ob.base.y > H * cfg_.control.obstacle_trigger_y_ratio) {
                    obstacle_seen_ = true;
                    obstacle_x_ = ob.base.x;
                    obstacle_y_ = ob.base.y;
                    enter(Mode::PASS_1, time_sec, "obstacle_y_px", ob.base.y,
                          H * cfg_.control.obstacle_trigger_y_ratio);
                    return steerTo(ob.base.x + pass1 * cfg_.control.obstacle_pass_offset_ratio *
                                                      std::max(lane.width, W * 0.18f),
                                   lane, cfg_.control.slow_speed, time_sec, dt, W);
                }
            }
            return followLane(lane, cfg_.control.cruise_speed, time_sec, dt);
        }

        case Mode::PASS_1: {
            int id = lane.obstacle_id;
            const bool obstacle_detected = id >= 0 && id < static_cast<int>(cones.size());
            if (obstacle_detected) {
                obstacle_x_ = cones[id].base.x;
                obstacle_y_ = cones[id].base.y;
                obstacle_miss_count_ = 0;
            } else {
                ++obstacle_miss_count_;
            }

            const double passed_y_px = H * cfg_.control.obstacle_passed_y_ratio;
            bool passed = obstacle_y_ > passed_y_px;
            if (route2) {
                obstacle_passed_count_ = obstacle_detected && passed ? obstacle_passed_count_ + 1 : 0;
                passed = obstacle_passed_count_ >= kRoute2PassFrames;
            }

            double travel = distanceSinceModeEntry(odom);
            if (passed ||
                (obstacle_miss_count_ > 15 && travel > cfg_.control.min_pass_distance) ||
                travel > cfg_.control.max_pass_distance) {
                if (passed && route2)
                    enter(Mode::APPROACH_TURN, time_sec, "obstacle_passed_frames",
                          obstacle_passed_count_, kRoute2PassFrames);
                else if (passed)
                    enter(Mode::APPROACH_TURN, time_sec, "obstacle_passed_y_px", obstacle_y_,
                          passed_y_px);
                else if (obstacle_miss_count_ > 15 && travel > cfg_.control.min_pass_distance)
                    enter(Mode::APPROACH_TURN, time_sec, "obstacle_missing_frames",
                          obstacle_miss_count_, 15);
                else
                    enter(Mode::APPROACH_TURN, time_sec, "pass_distance_limit_m",
                          travel, cfg_.control.max_pass_distance);
                return followLane(lane, cfg_.control.slow_speed, time_sec, dt);
            }

            // Aim at a point offset from the lane centre, not at the obstacle.
            // The lane centre is stable; the obstacle moves as the car turns.
            float offset = cfg_.control.obstacle_pass_offset_ratio *
                           std::max(lane.width, W * 0.18f);
            float center = lane.valid ? lane.center_x : W * 0.5f;
            float target = center + pass1 * offset;
            target = clampValue(target, W * 0.12f, W * 0.88f);
            return steerTo(target, lane, cfg_.control.slow_speed, time_sec, dt, W);
        }

        case Mode::APPROACH_TURN: {
            float cx = (lane.valid ? lane.center_x : W * 0.5f);
            float tol = std::max(lane.width * 0.30f, W * 0.10f);
            int corner = findNearestCone(cones, cx, H * cfg_.control.corner_trigger_y_ratio,
                                         tol, NULL);
            double elapsed = time_sec - mode_start_t_;
            double travel = distanceSinceModeEntry(odom);
            if (!ahead) ++no_cone_count_;
            else no_cone_count_ = 0;

            if (corner >= 0) {
                corner_seen_ = true;
                const Cone& c = cones[corner];
                obstacle_x_ = c.base.x;
                obstacle_y_ = c.base.y;

                if (c.base.y > H * cfg_.control.corner_turn_y_ratio ||
                    travel > cfg_.control.max_approach_distance) {
                    if (c.base.y > H * cfg_.control.corner_turn_y_ratio)
                        enter(Mode::TURN_LEFT, time_sec, "corner_y_px", c.base.y,
                              H * cfg_.control.corner_turn_y_ratio);
                    else
                        enter(Mode::TURN_LEFT, time_sec, "approach_distance_limit_m",
                              travel, cfg_.control.max_approach_distance);
                    if (route2 && heading_valid) {
                        turn_start_yaw_ = imu.yaw;
                        turn_yaw_initialized_ = true;
                    }
                    turn_entry_odom_x_ = odom.x;
                    turn_entry_odom_y_ = odom.y;
                    Command cmd;
                    cmd.linear_x = cfg_.control.turn_speed;
                    cmd.angular_z = cfg_.control.turn_rate;
                    last_cmd_ = cmd;
                    return cmd;
                }

                float offset = cfg_.control.obstacle_pass_offset_ratio *
                               std::max(lane.width, W * 0.18f);
                float center = lane.valid ? lane.center_x : W * 0.5f;
                float target = center + pass2 * offset;
                target = clampValue(target, W * 0.12f, W * 0.88f);
                return steerTo(target, lane, cfg_.control.slow_speed, time_sec, dt, W);
            }

            if ((elapsed > 3.0 && no_cone_count_ > 20 && travel > 1.5) ||
                travel > cfg_.control.max_approach_distance) {
                if (elapsed > 3.0 && no_cone_count_ > 20 && travel > 1.5)
                    enter(Mode::TURN_LEFT, time_sec, "corner_missing_frames", no_cone_count_, 20);
                else
                    enter(Mode::TURN_LEFT, time_sec, "approach_distance_limit_m",
                          travel, cfg_.control.max_approach_distance);
                if (route2 && heading_valid) {
                    turn_start_yaw_ = imu.yaw;
                    turn_yaw_initialized_ = true;
                }
                turn_entry_odom_x_ = odom.x;
                turn_entry_odom_y_ = odom.y;
                Command cmd;
                cmd.linear_x = cfg_.control.turn_speed;
                cmd.angular_z = cfg_.control.turn_rate;
                last_cmd_ = cmd;
                return cmd;
            }
            return followLane(lane, cfg_.control.slow_speed, time_sec, dt);
        }

        case Mode::TURN_LEFT: {
            if (route2) {
                const double elapsed = time_sec - mode_start_t_;
                if (heading_valid) {
                    if (!turn_yaw_initialized_) {
                        turn_start_yaw_ = imu.yaw;
                        turn_yaw_initialized_ = true;
                    }
                    const double delta_deg = std::fabs(angleDiff(imu.yaw, turn_start_yaw_)) *
                                             180.0 / kPi;
                    if (delta_deg >= cfg_.control.turn_angle_deg) {
                        enter(Mode::FOLLOW_2, time_sec, "turn_angle_deg",
                              delta_deg, cfg_.control.turn_angle_deg);
                    } else if (elapsed > cfg_.control.turn_timeout) {
                        enter(Mode::FOLLOW_2, time_sec, "turn_timeout_s",
                              elapsed, cfg_.control.turn_timeout);
                    }
                } else {
                    // This is the commanded angle, not a measured heading change.
                    const double commanded_deg = elapsed * cfg_.control.turn_rate * 180.0 / kPi;
                    if (commanded_deg >= kRoute2OpenLoopTurnDeg) {
                        enter(Mode::FOLLOW_2, time_sec, "turn_open_loop_command_deg",
                              commanded_deg, kRoute2OpenLoopTurnDeg);
                    }
                }
                if (mode_ == Mode::FOLLOW_2)
                    return followLane(lane, cfg_.control.slow_speed, time_sec, dt);

                Command cmd;
                cmd.linear_x = cfg_.control.turn_speed;
                cmd.angular_z = cfg_.control.turn_rate;
                last_cmd_ = cmd;
                return cmd;
            }

            if (!turn_yaw_initialized_) {
                turn_start_yaw_ = imu.yaw;
                turn_start_t_ = time_sec;
                turn_yaw_initialized_ = true;
                turn_align_count_ = 0;
            }
            double elapsed = time_sec - turn_start_t_;
            double delta_deg = std::fabs(angleDiff(imu.yaw, turn_start_yaw_)) * 180.0 / kPi;

            bool vision_ok = lane.valid && lane.width > 0.f &&
                             std::fabs(lane.center_x - W * 0.5f) < W * 0.12f;
            if (vision_ok) ++turn_align_count_;
            else turn_align_count_ = 0;

            const char* reason = nullptr;
            double measured = turn_align_count_;
            double threshold = 6;
            if (imu.valid && imu.has_orientation) {
                if (delta_deg >= cfg_.control.turn_angle_deg) {
                    reason = "turn_angle_deg";
                    measured = delta_deg;
                    threshold = cfg_.control.turn_angle_deg;
                } else if (elapsed > cfg_.control.turn_timeout) {
                    reason = "turn_timeout_s";
                    measured = elapsed;
                    threshold = cfg_.control.turn_timeout;
                } else if (elapsed > 1.2 && delta_deg > 35.0 &&
                           turn_align_count_ >= 6) reason = "turn_aligned_frames";
            } else {
                if (elapsed > cfg_.control.turn_timeout * 0.72) {
                    reason = "turn_no_orientation_timeout_s";
                    measured = elapsed;
                    threshold = cfg_.control.turn_timeout * 0.72;
                } else if (elapsed > 1.8 && turn_align_count_ >= 6) reason = "turn_aligned_frames";
            }

            if (reason) {
                enter(Mode::FOLLOW_2, time_sec, reason, measured, threshold);
                no_cone_count_ = 0;
                return followLane(lane, cfg_.control.slow_speed, time_sec, dt);
            }

            Command cmd;
            cmd.linear_x = cfg_.control.turn_speed;
            cmd.angular_z = cfg_.control.turn_rate;
            last_cmd_ = cmd;
            return cmd;
        }

        case Mode::FOLLOW_2: {
            const double elapsed = time_sec - mode_start_t_;
            if (route2) {
                if (elapsed < kRoute2Follow2GuardSec)
                    return followLane(lane, cfg_.control.cruise_speed, time_sec, dt);

                const int row_count = countNearRowCones(cones, H);
                if (row_count >= kRoute2SecondTurnMinCones)
                    ++second_turn_row_frames_;
                else
                    second_turn_row_frames_ = 0;
                const bool row_confirmed = second_turn_row_frames_ >= kRoute2SecondTurnConfirmFrames;
                if (row_confirmed || elapsed >= kRoute2Follow2TimeoutSec) {
                    if (row_confirmed) {
                        enter(Mode::TURN_LEFT_2, time_sec, "second_turn_cone_row_frames",
                              second_turn_row_frames_, kRoute2SecondTurnConfirmFrames);
                    } else {
                        enter(Mode::TURN_LEFT_2, time_sec, "follow_2_timeout_s",
                              elapsed, kRoute2Follow2TimeoutSec);
                    }
                    Command cmd;
                    cmd.linear_x = cfg_.control.turn_speed;
                    cmd.angular_z = cfg_.control.turn_rate;
                    last_cmd_ = cmd;
                    return cmd;
                }
            }

            if (!ahead) {
                if (!no_cone_started_) {
                    no_cone_started_ = true;
                    no_cone_start_x_ = odom.x;
                    no_cone_start_y_ = odom.y;
                    no_cone_start_t_ = time_sec;
                }
                ++no_cone_count_;
            } else {
                no_cone_count_ = 0;
                no_cone_started_ = false;
            }

            double travel = distanceSinceModeEntry(odom);
            double clear_dist = 0.0;
            if (no_cone_started_ && odom.valid) {
                clear_dist = std::hypot(odom.x - no_cone_start_x_, odom.y - no_cone_start_y_);
            }
            double clear_time = no_cone_started_ ? (time_sec - no_cone_start_t_) : 0.0;
            bool clear_enough = odom.valid
                                    ? (clear_dist > cfg_.control.exit_extra_distance)
                                    : (clear_time > 1.0);

            if (elapsed > cfg_.control.exit_min_time &&
                no_cone_count_ >= cfg_.control.exit_no_cone_frames &&
                clear_enough && (!odom.valid || travel > 1.20)) {
                stop_is_exit_ = true;
                enter(Mode::STOP, time_sec, odom.valid ? "exit_clear_m" : "exit_clear_s",
                      odom.valid ? clear_dist : clear_time, odom.valid ? cfg_.control.exit_extra_distance : 1.0);
                return stopCommand();
            }
            return followLane(lane, cfg_.control.cruise_speed, time_sec, dt);
        }

        case Mode::TURN_LEFT_2: {
            const double elapsed = time_sec - mode_start_t_;
            const double commanded_deg = elapsed * cfg_.control.turn_rate * 180.0 / kPi;
            Command cmd;
            if (commanded_deg >= kRoute2SecondTurnDeg) {
                enter(Mode::FOLLOW_3, time_sec, "second_turn_open_loop_command_deg",
                      commanded_deg, kRoute2SecondTurnDeg);
                cmd.linear_x = cfg_.control.slow_speed;
            } else {
                cmd.linear_x = cfg_.control.turn_speed;
                cmd.angular_z = cfg_.control.turn_rate;
            }
            last_cmd_ = cmd;
            return cmd;
        }

        case Mode::FOLLOW_3: {
            const double elapsed = time_sec - mode_start_t_;
            if (elapsed >= kRoute2FinalStraightSec) {
                stop_is_exit_ = true;
                enter(Mode::STOP, time_sec, "follow_3_elapsed_s", elapsed, kRoute2FinalStraightSec);
                return stopCommand();
            }
            Command cmd;
            cmd.linear_x = cfg_.control.slow_speed;
            last_cmd_ = cmd;
            return cmd;
        }

        case Mode::STOP: {
            if (stop_is_exit_ && time_sec - mode_start_t_ > cfg_.control.stop_hold_time) {
                enter(Mode::SEARCH, time_sec, "stop_hold_s", time_sec - mode_start_t_,
                      cfg_.control.stop_hold_time);
                return stopCommand();
            }
            return stopCommand();
        }

        case Mode::SEARCH: {
            updateDigitVote(digit);
            if (digitLocked() && digit.found) {
                last_search_dir_ = search_dir_;
                enter(Mode::TRACK, time_sec, "digit_locked_confidence", locked_conf_,
                      cfg_.digit.min_confidence);
                Command cmd;
                cmd.linear_x = 0.0;
                cmd.angular_z = 0.0;
                last_cmd_ = cmd;
                return cmd;
            }

            double elapsed = time_sec - mode_start_t_;
            if (elapsed > cfg_.control.search_timeout) {
                stop_is_exit_ = false;
                enter(Mode::STOP, time_sec, "search_timeout_s", elapsed, cfg_.control.search_timeout);
                return stopCommand();
            }
            if (time_sec - search_switch_t_ > cfg_.control.search_switch_time) {
                search_dir_ = -search_dir_;
                search_switch_t_ = time_sec;
            }

            Command cmd;
            cmd.linear_x = 0.0;
            cmd.angular_z = search_dir_ * cfg_.control.search_rate;
            last_cmd_ = cmd;
            return cmd;
        }

        case Mode::TRACK: {
            if (!digit.found) {
                if (last_digit_t_ < 0.0) last_digit_t_ = time_sec;
                double lost = time_sec - last_digit_t_;
                if (lost < cfg_.track.lost_stop_time) return stopCommand();

                if (lost > cfg_.track.lost_search_time) {
                    last_search_dir_ = (last_digit_error_ >= 0.f) ? -1 : 1;
                    enter(Mode::SEARCH, time_sec, "digit_lost_s", lost, cfg_.track.lost_search_time);
                    return stopCommand();
                }
                // Keep turning toward the side where the target disappeared.
                Command cmd;
                cmd.linear_x = 0.0;
                cmd.angular_z = (last_digit_error_ >= 0.f) ? -cfg_.control.search_rate
                                                           : cfg_.control.search_rate;
                last_cmd_ = cmd;
                return cmd;
            }

            last_digit_t_ = time_sec;
            updateDigitVote(digit);

            float ex = (digit.center.x - W * 0.5f) / static_cast<float>(W);
            last_digit_error_ = ex;
            if (std::fabs(ex) < cfg_.track.deadband_x) ex = 0.f;

            float d_ex = (ex - last_error_) / std::max(0.01f, static_cast<float>(dt));
            last_error_ = ex;

            double az = -cfg_.track.kp_ang * ex - cfg_.track.kd_ang * d_ex;
            az = clampd(az, -cfg_.track.max_ang, cfg_.track.max_ang);

            double size_err = cfg_.track.target_size - digit.size_norm;
            double vx = cfg_.track.kp_lin * size_err;

            // If the paper moved sideways, drive forward while turning so the
            // car actually chases it. Do not drive into a paper that is
            // already too close.
            bool too_close = digit.size_norm > cfg_.track.target_size * 1.10f;
            if (!too_close && std::fabs(ex) > cfg_.track.chase_trigger_x) {
                vx = std::max(vx, cfg_.track.chase_speed);
            }

            if (vx > 0.0) vx = std::min(vx, cfg_.track.max_fwd);
            else vx = std::max(vx, -cfg_.track.max_back);
            if (std::fabs(ex) > 0.25f) vx *= 0.4;
            if (digit.size_norm > cfg_.track.target_size * 1.35f) vx = 0.0;

            Command cmd;
            cmd.linear_x = vx;
            cmd.angular_z = az;
            last_cmd_ = cmd;
            return cmd;
        }
    }

    return stopCommand();
}

}  // namespace course
