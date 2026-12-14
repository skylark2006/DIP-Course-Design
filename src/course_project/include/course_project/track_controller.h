#pragma once

#include <deque>
#include <string>
#include <vector>
#include "course_project/config.h"
#include "course_project/types.h"

namespace course {

class TrackController {
public:
    explicit TrackController(const Config& config);

    Command update(const std::vector<Cone>& cones,
                   const LaneObservation& lane,
                   const DigitObservation& digit,
                   const ImuState& imu,
                   const OdomState& odom,
                   double time_sec,
                   double dt);

    void reset();

    void setImageSize(int width, int height) {
        image_width_ = width;
        image_height_ = height;
    }

    Mode mode() const { return mode_; }
    Command command() const { return last_cmd_; }
    std::string statusText() const { return status_; }
    std::string detailText() const { return detail_; }
    int lockedDigit() const { return locked_digit_; }
    float lockedConfidence() const { return locked_conf_; }
    bool digitLocked() const { return locked_digit_ >= 0; }
    const std::string& transitionDetail() const { return transition_detail_; }

private:
    void enter(Mode m, double t, const char* reason,
               double measured, double threshold);
    Command followLane(const LaneObservation& lane, double speed, double t, double dt);
    Command steerTo(float target_x, const LaneObservation& lane, double speed,
                    double t, double dt, int image_width);
    Command stopCommand();
    int findNearestCone(const std::vector<Cone>& cones, float x, float y_min,
                        float x_tol, int* index) const;
    bool conesAhead(const std::vector<Cone>& cones, float y_ratio,
                    int image_height) const;
    double distanceSinceModeEntry(const OdomState& odom) const;
    void updateDigitVote(const DigitObservation& digit);
    void clearDigitVote();

    Config cfg_;
    Mode mode_ = Mode::INIT;
    double mode_start_t_ = 0.0;
    double last_t_ = -1.0;
    Command last_cmd_;
    OdomState current_odom_;
    double mode_entry_odom_x_ = 0.0;
    double mode_entry_odom_y_ = 0.0;
    bool mode_entry_odom_valid_ = false;

    // lane following state
    float last_error_ = 0.f;
    float filtered_error_ = 0.f;
    int image_width_ = 640;
    int image_height_ = 480;

    // first obstacle
    bool obstacle_seen_ = false;
    int obstacle_miss_count_ = 0;
    int obstacle_passed_count_ = 0;
    float obstacle_x_ = 0.f;
    float obstacle_y_ = 0.f;

    // corner / turn
    bool corner_seen_ = false;
    bool turn_yaw_initialized_ = false;
    double turn_start_yaw_ = 0.0;
    double turn_start_t_ = 0.0;
    int turn_align_count_ = 0;
    double turn_entry_odom_x_ = 0.0;
    double turn_entry_odom_y_ = 0.0;

    // stop reason: true = normal exit, false = fault
    bool stop_is_exit_ = false;

    // follow 2 / exit
    int second_turn_row_frames_ = 0;
    int no_cone_count_ = 0;
    bool no_cone_started_ = false;
    double no_cone_start_x_ = 0.0;
    double no_cone_start_y_ = 0.0;
    double no_cone_start_t_ = 0.0;

    // search
    int search_dir_ = 1;
    double search_switch_t_ = 0.0;
    int last_search_dir_ = 1;

    // digit voting
    std::deque<int> vote_digits_;
    std::deque<float> vote_conf_;
    int locked_digit_ = -1;
    float locked_conf_ = 0.f;
    int stable_count_ = 0;
    double last_digit_t_ = -1.0;
    float last_digit_error_ = 0.f;

    std::string status_;
    std::string detail_;
    std::string transition_detail_;
    int status_counter_ = 0;
};

}  // namespace course
