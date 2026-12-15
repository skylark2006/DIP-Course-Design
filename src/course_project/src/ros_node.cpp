#include <cmath>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>

#include <poll.h>
#include <unistd.h>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <ros/ros.h>
#include <ros/package.h>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Int16.h>
#include <std_msgs/String.h>

#include "course_project/cone_detector.h"
#include "course_project/config.h"
#include "course_project/debug_draw.h"
#include "course_project/digit_recognizer.h"
#include "course_project/lane_estimator.h"
#include "course_project/track_controller.h"
#include "course_project/types.h"
#include "course_project/util.h"

namespace {

struct VelocitySample {
    geometry_msgs::Twist value;
    ros::WallTime received;

    void update(const geometry_msgs::Twist& msg) {
        value = msg;
        received = ros::WallTime::now();
    }

    void append(std::ostream& out, const char* label, const ros::WallTime& now) const {
        out << " " << label << "=";
        if (received.isZero()) out << "unseen";
        else out << value.linear.x << "/" << value.angular.z
                 << " age_s=" << (now - received).toSec();
    }
};

class YawEstimator {
public:
    void onImu(const sensor_msgs::Imu::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        double now = msg->header.stamp.toSec();
        double qx = msg->orientation.x;
        double qy = msg->orientation.y;
        double qz = msg->orientation.z;
        double qw = msg->orientation.w;
        double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (norm > 0.3 && std::isfinite(norm)) {
            double siny = 2.0 * (qw * qz + qx * qy);
            double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
            yaw_ = std::atan2(siny, cosy);
            has_orientation_ = true;
        } else {
            if (last_stamp_ > 0.0 && now > last_stamp_) {
                double dt = std::min(0.2, now - last_stamp_);
                yaw_ = course::normalizeAngle(yaw_ + msg->angular_velocity.z * dt);
            }
            has_orientation_ = false;
        }
        last_stamp_ = now;
        valid_ = true;
    }

    course::ImuState state(double now) const {
        std::lock_guard<std::mutex> lock(mutex_);
        course::ImuState s;
        s.valid = valid_ && (now - last_stamp_ < 1.0);
        s.has_orientation = has_orientation_;
        s.yaw = yaw_;
        s.yaw_rate = 0.0;
        s.stamp = last_stamp_;
        return s;
    }

private:
    mutable std::mutex mutex_;
    bool valid_ = false;
    bool has_orientation_ = false;
    double yaw_ = 0.0;
    double last_stamp_ = 0.0;
};

course::OdomState odomFromMsg(const nav_msgs::Odometry::ConstPtr& msg) {
    course::OdomState s;
    s.valid = true;
    s.x = msg->pose.pose.position.x;
    s.y = msg->pose.pose.position.y;
    double qx = msg->pose.pose.orientation.x;
    double qy = msg->pose.pose.orientation.y;
    double qz = msg->pose.pose.orientation.z;
    double qw = msg->pose.pose.orientation.w;
    double siny = 2.0 * (qw * qz + qx * qy);
    double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
    s.yaw = std::atan2(siny, cosy);
    s.stamp = msg->header.stamp.toSec();
    return s;
}

std::string resolveConfig(const std::string& pkg_dir) {
    std::string path;
    if (ros::param::get("~config", path) && !path.empty()) return path;
    if (!pkg_dir.empty()) return pkg_dir + "/config/course.yaml";
    return "config/course.yaml";
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "course_project_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::string pkg_dir = ros::package::getPath("course_project");
    std::string cfg_path = resolveConfig(pkg_dir);

    course::Config cfg;
    std::string err;
    if (!cfg.load(cfg_path, &err)) {
        ROS_FATAL("Failed to load config %s: %s", cfg_path.c_str(), err.c_str());
        return 1;
    }

    int route = cfg.route;
    pnh.param("route", route, route);
    if (route == 1 || route == 2) cfg.route = route;
    pnh.param("show_gui", cfg.show_gui, cfg.show_gui);
    pnh.param("save_debug_video", cfg.save_debug_video, cfg.save_debug_video);

    ROS_INFO("course_project config: %s", cfg_path.c_str());
    ROS_INFO("route = %d (%s)", cfg.route,
             cfg.route == 2 ? "blue: obstacle right, corner left" : "green: obstacle left, corner right");
    ROS_INFO("camera = %s, cmd_vel = %s", cfg.camera_topic.c_str(), cfg.cmd_vel_topic.c_str());
    ROS_INFO("process size = %dx%d", cfg.process_width, cfg.process_height);

    course::ConeDetector cone_detector(cfg.cone);
    course::LaneEstimator lane_estimator(cfg.lane);
    course::DigitRecognizer digit_recognizer(cfg.digit);

    std::string template_dir = cfg.digit.template_dir;
    if (template_dir.empty()) template_dir = pkg_dir + "/data/templates";
    if (!digit_recognizer.loadTemplates(template_dir, &err)) {
        ROS_WARN("Digit templates: %s (geometry-only classifier will be used)", err.c_str());
    } else {
        ROS_INFO("Digit templates loaded from %s", template_dir.c_str());
    }

    course::TrackController controller(cfg);

    bool started = false;
    const bool terminal_input = ::isatty(STDIN_FILENO);
    std::string start_input;

    ros::Publisher cmd_pub = nh.advertise<geometry_msgs::Twist>(cfg.cmd_vel_topic, 10);
    ros::Publisher status_pub = nh.advertise<std_msgs::String>(cfg.status_topic, 10);

    std::mutex frame_mutex;
    cv::Mat latest_frame;
    bool new_frame = false;
    double last_frame_time = 0.0;
    bool camera_received = false;

    ros::Subscriber camera_sub = nh.subscribe<sensor_msgs::Image>(
        cfg.camera_topic, 1,
        [&](const sensor_msgs::Image::ConstPtr& msg) {
            try {
                cv_bridge::CvImageConstPtr cv_ptr =
                    cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
                std::lock_guard<std::mutex> lock(frame_mutex);
                latest_frame = cv_ptr->image.clone();
                new_frame = true;
                last_frame_time = ros::Time::now().toSec();
                camera_received = !latest_frame.empty() || camera_received;
            } catch (const cv_bridge::Exception& e) {
                ROS_WARN_THROTTLE(2.0, "cv_bridge: %s", e.what());
            }
        });

    YawEstimator yaw_estimator;
    ros::Subscriber imu_sub = nh.subscribe<sensor_msgs::Imu>(
        cfg.imu_topic, 10,
        [&](const sensor_msgs::Imu::ConstPtr& msg) { yaw_estimator.onImu(msg); });

    std::mutex odom_mutex;
    course::OdomState odom_state;
    VelocitySample odom_velocity;
    ros::Subscriber odom_sub = nh.subscribe<nav_msgs::Odometry>(
        cfg.odom_topic, 10,
        [&](const nav_msgs::Odometry::ConstPtr& msg) {
            std::lock_guard<std::mutex> lock(odom_mutex);
            odom_state = odomFromMsg(msg);
            odom_velocity.update(msg->twist.twist);
        });

    std::mutex chassis_mutex;
    VelocitySample smoother_velocity, driver_echo;
    ros::WallTime emergency_received;
    int emergency_status = 0;
    ros::Subscriber smoother_sub = nh.subscribe<geometry_msgs::Twist>(
        "/smoother_cmd_vel", 1, [&](const geometry_msgs::Twist::ConstPtr& msg) {
            std::lock_guard<std::mutex> lock(chassis_mutex);
            smoother_velocity.update(*msg);
        });
    ros::Subscriber driver_sub = nh.subscribe<geometry_msgs::Twist>(
        "/robot_cmd_vel", 1, [&](const geometry_msgs::Twist::ConstPtr& msg) {
            std::lock_guard<std::mutex> lock(chassis_mutex);
            driver_echo.update(*msg);
        });
    ros::Subscriber emergency_sub = nh.subscribe<std_msgs::Int16>(
        "/emergencybt_status", 1, [&](const std_msgs::Int16::ConstPtr& msg) {
            std::lock_guard<std::mutex> lock(chassis_mutex);
            if (emergency_received.isZero() || emergency_status != msg->data) {
                ROS_INFO("chassis emergency_status=%d", static_cast<int>(msg->data));
            }
            emergency_status = msg->data;
            emergency_received = ros::WallTime::now();
        });

    std::ofstream log;
    if (!cfg.log_path.empty()) {
        log.open(cfg.log_path.c_str(), std::ios::out | std::ios::trunc);
        if (log.is_open()) {
            log << "t,mode,v,w,lane_center,lane_width,cones,obstacle,digit,conf,locked\n";
        } else {
            ROS_WARN("Cannot open log file %s", cfg.log_path.c_str());
        }
    }

    cv::VideoWriter debug_writer;
    if (cfg.save_debug_video) {
        debug_writer.open(cfg.debug_video_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
                          20.0, cv::Size(cfg.process_width, cfg.process_height));
        if (!debug_writer.isOpened()) {
            ROS_WARN("Cannot open debug video %s", cfg.debug_video_path.c_str());
        }
    }

    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::Rate rate(30.0);
    double last_t = ros::Time::now().toSec();
    const double camera_wait_start = last_t;
    bool first_frame = true;
    bool camera_timed_out = false;
    ros::WallTime last_diagnostic;

    auto append_chassis = [&](std::ostream& diagnostic) {
        {
            std::lock_guard<std::mutex> lock(chassis_mutex);
            const auto sampled_at = ros::WallTime::now();
            smoother_velocity.append(diagnostic, "smoother", sampled_at);
            driver_echo.append(diagnostic, "driver_echo", sampled_at);
            diagnostic << " emergency=";
            if (emergency_received.isZero()) diagnostic << "unseen";
            else diagnostic << emergency_status
                            << " age_s=" << (sampled_at - emergency_received).toSec();
        }
        {
            std::lock_guard<std::mutex> lock(odom_mutex);
            odom_velocity.append(diagnostic, "odom_twist", ros::WallTime::now());
            if (!odom_velocity.received.isZero())
                diagnostic << " odom_xy_m=" << odom_state.x << "/" << odom_state.y;
        }
    };

    ROS_INFO("course_project_node started. Press q/ESC in the image window to stop.");
    if (terminal_input) {
        ROS_INFO("Enter 1 in this terminal to start.");
    } else {
        ROS_WARN("No terminal input; staying in INIT.");
    }

    while (ros::ok()) {
        if (!started && terminal_input) {
            pollfd input{STDIN_FILENO, POLLIN, 0};
            if (::poll(&input, 1, 0) > 0 && (input.revents & POLLIN)) {
                char keys[256];
                const auto count = ::read(STDIN_FILENO, keys, sizeof(keys));
                for (ssize_t i = 0; i < count; ++i) {
                    if (keys[i] == '\n') {
                        if (start_input == "1") {
                            started = true;
                            ROS_INFO("Start confirmed.");
                            break;
                        }
                        start_input.clear();
                    } else if (start_input.size() < 2) {
                        start_input += keys[i];
                    }
                }
            }
        }
        double now = ros::Time::now().toSec();
        course::Command cmd;

        cv::Mat frame;
        bool have_frame = false;
        bool camera_seen;
        double frame_stamp;
        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            camera_seen = camera_received;
            frame_stamp = last_frame_time;
            if (new_frame && !latest_frame.empty()) {
                frame = latest_frame.clone();
                new_frame = false;
                have_frame = true;
            }
        }
        const double frame_age = now - (camera_seen ? frame_stamp : camera_wait_start);

        if (!have_frame) {
            if (now - frame_stamp > 1.0) {
                geometry_msgs::Twist stop;
                cmd_pub.publish(stop);
                if (frame_age > 1.0) {
                    camera_timed_out = true;
                    ROS_WARN_THROTTLE(2.0,
                        "camera %s age_s=%.2f mode=%s camera_publishers=%u cmd=0/0",
                        first_frame ? "waiting_for_first_frame" : "frame_timeout",
                        frame_age, course::modeName(controller.mode()), camera_sub.getNumPublishers());
                    ROS_INFO_STREAM_THROTTLE(1.0, ([&]() {
                        std::ostringstream diagnostic;
                        diagnostic << "diag mode=" << course::modeName(controller.mode())
                                   << " camera_missing=1 cmd=0/0"
                                   << " cmd_subscribers=" << cmd_pub.getNumSubscribers();
                        append_chassis(diagnostic);
                        return diagnostic.str();
                    })());
                }
            }
            ros::spinOnce();
            rate.sleep();
            continue;
        }

        if (first_frame) {
            ROS_INFO("camera first_frame waited_s=%.2f source_size=%dx%d",
                     now - camera_wait_start, frame.cols, frame.rows);
            first_frame = false;
        } else if (camera_timed_out) {
            ROS_INFO("camera frame_recovered mode=%s processed_gap_s=%.2f",
                     course::modeName(controller.mode()), now - last_t);
        }
        camera_timed_out = false;

        cv::resize(frame, frame, cv::Size(cfg.process_width, cfg.process_height));
        controller.setImageSize(frame.cols, frame.rows);

        course::ConeDetection detection = cone_detector.detect(frame);
        course::LaneObservation lane =
            lane_estimator.update(detection.mask, detection.cones, frame.size());

        course::DigitObservation digit;
        if (controller.mode() == course::Mode::SEARCH ||
            controller.mode() == course::Mode::TRACK ||
            controller.mode() == course::Mode::STOP) {
            digit = digit_recognizer.detect(frame);
        }

        course::ImuState imu = yaw_estimator.state(now);
        course::OdomState odom;
        {
            std::lock_guard<std::mutex> lock(odom_mutex);
            odom = odom_state;
        }

        double dt = now - last_t;
        last_t = now;
        const course::Mode previous_mode = controller.mode();
        if (started) {
            cmd = controller.update(detection.cones, lane, digit, imu, odom, now, dt);
        }

        geometry_msgs::Twist twist;
        twist.linear.x = cmd.linear_x;
        twist.angular.z = cmd.angular_z;
        cmd_pub.publish(twist);

        if (previous_mode != controller.mode()) {
            ROS_INFO("mode %s cmd=%.3f/%.3f lane_valid=%d center=%.1f width=%.1f "
                     "cones=%zu obstacle=%d orientation_valid=%d locked=%d",
                     controller.transitionDetail().c_str(), cmd.linear_x, cmd.angular_z,
                     lane.valid, lane.center_x, lane.width, detection.cones.size(),
                     lane.obstacle_id, imu.valid && imu.has_orientation, controller.lockedDigit());
        }

        const ros::WallTime diagnostic_now = ros::WallTime::now();
        if (last_diagnostic.isZero() || (diagnostic_now - last_diagnostic).toSec() >= 1.0) {
            last_diagnostic = diagnostic_now;
            std::ostringstream diagnostic;
            diagnostic << std::fixed << std::setprecision(3)
                       << "diag mode=" << course::modeName(controller.mode())
                       << " cmd=" << cmd.linear_x << "/" << cmd.angular_z
                       << " cmd_subscribers=" << cmd_pub.getNumSubscribers()
                       << " lane_valid=" << lane.valid << " lane=" << lane.center_x << "/" << lane.width
                       << " cones=" << detection.cones.size() << " obstacle=" << lane.obstacle_id;
            if (lane.obstacle_id >= 0 &&
                static_cast<size_t>(lane.obstacle_id) < detection.cones.size()) {
                const auto& base = detection.cones[lane.obstacle_id].base;
                diagnostic << " obstacle_xy_px=" << base.x << "/" << base.y;
            }
            append_chassis(diagnostic);
            ROS_INFO_STREAM(diagnostic.str());
        }

        std_msgs::String status;
        std::ostringstream ss;
        ss << course::modeName(controller.mode()) << " v=" << std::fixed << std::setprecision(2)
           << cmd.linear_x << " w=" << cmd.angular_z << " lane=" << lane.center_x
           << "/" << lane.width << " cones=" << detection.cones.size()
           << " digit=" << digit.digit << " conf=" << digit.confidence
           << " locked=" << controller.lockedDigit();
        status.data = ss.str();
        status_pub.publish(status);

        if (log.is_open()) {
            static int log_counter = 0;
            if (++log_counter % 3 == 0) {
                log << std::fixed << std::setprecision(3) << now << ","
                    << course::modeName(controller.mode()) << "," << cmd.linear_x << ","
                    << cmd.angular_z << "," << lane.center_x << "," << lane.width << ","
                    << detection.cones.size() << "," << lane.obstacle_id << ","
                    << digit.digit << "," << digit.confidence << ","
                    << controller.lockedDigit() << "\n";
            }
        }

        cv::Mat overlay;
        course::DebugInfo info;
        info.mode = controller.mode();
        info.cmd = cmd;
        info.locked_digit = controller.lockedDigit();
        info.confidence = controller.lockedConfidence();
        info.detail = started ? controller.detailText() : "Enter 1 in the course terminal to start";
        course::drawOverlay(frame, detection.cones, lane, digit, info, overlay);

        if (debug_writer.isOpened()) debug_writer.write(overlay);

        if (cfg.show_gui) {
            cv::imshow("course_project", overlay);
            if (!detection.mask.empty()) cv::imshow("cone_mask", detection.mask);
            if (!digit.binary.empty()) cv::imshow("digit_binary", digit.binary);
            int key = cv::waitKey(1);
            if (key == 'q' || key == 27) {
                ros::shutdown();
                break;
            }
            if (key == 's') {
                cv::imwrite("course_snapshot.png", overlay);
                ROS_INFO("Saved course_snapshot.png");
            }
        }

        ros::spinOnce();
        rate.sleep();
    }

    geometry_msgs::Twist stop;
    cmd_pub.publish(stop);
    if (log.is_open()) log.close();
    if (debug_writer.isOpened()) debug_writer.release();
    spinner.stop();
    ROS_INFO("course_project_node stopped; zero velocity published.");
    return 0;
}
