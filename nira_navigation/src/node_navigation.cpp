/*******************************************************************************
 * Copyright (c) 2026 Christian Stein
 *
 * Simple reactive navigation for a Nira robot.
 *
 * Accepts 2D goal poses from RViz ("2D Nav Goal" → /goal_pose) and drives the
 * robot toward the goal while avoiding obstacles detected by the planar
 * LaserScan. Position and heading come from an external /odom publisher,
 * normally the supporting-foot kinematic estimator.
 *
 * The BNO055 IMU provides orientation for tilt safety.
 *
 * Subscribes:  /goal_pose    (geometry_msgs/PoseStamped)
 *              /scan         (sensor_msgs/LaserScan)
 *              /bno055/imu   (sensor_msgs/Imu)
 *              /map          (nav_msgs/OccupancyGrid)  – optional static map
 *              /odom        (nav_msgs/Odometry)
 * Publishes:   /cmd_vel     (geometry_msgs/Twist)
 ******************************************************************************/

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

// ---------------------------------------------------------------------------
namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

double normalizeAngle(double a) {
    return std::remainder(a, kTwoPi);
}

}  // namespace

// ---------------------------------------------------------------------------
class NodeNavigation : public rclcpp::Node {
   public:
    NodeNavigation() : Node("node_navigation") {
        // --- Parameters ---
        goal_tolerance_ = declare_parameter("goal_tolerance_m", 0.10);
        heading_tolerance_ = declare_parameter("heading_tolerance_rad", 0.15);
        obstacle_distance_ = declare_parameter("obstacle_distance_m", 0.20);
        forward_sector_deg_ = declare_parameter("forward_sector_deg", 15.0);
        max_linear_vel_ = declare_parameter("max_linear_vel", 0.01);
        max_angular_vel_ = declare_parameter("max_angular_vel", 0.01);
        tilt_threshold_deg_ = declare_parameter("tilt_threshold_deg", 30.0);
        goal_timeout_s_ = declare_parameter("goal_timeout_s", 120.0);

        sensor_timeout_s_ = declare_parameter("sensor_timeout_s", 0.5);
        if (!std::isfinite(sensor_timeout_s_) || sensor_timeout_s_ <= 0 ||
            !std::isfinite(tilt_threshold_deg_) || tilt_threshold_deg_ <= 0 || tilt_threshold_deg_ > 90)
            throw std::invalid_argument("Invalid sensor timeout or tilt threshold");

        // --- Publishers ---
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", 1, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                odom_time_.reset();
                const auto& p = msg->pose.pose.position;
                const auto& q = msg->pose.pose.orientation;
                tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
                if (!std::isfinite(orientation.length2()) || orientation.length2() < 1e-12) return;
                orientation.normalize();
                const double yaw = tf2::getYaw(orientation);
                if (msg->header.frame_id != "odom" || msg->child_frame_id != "base_link" ||
                    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw))
                    return;
                odom_x_ = p.x;
                odom_y_ = p.y;
                odom_theta_ = yaw;
                odom_time_ = sampleTime(msg->header.stamp);
            });

        // --- Subscribers ---
        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
                if (msg->header.frame_id != "odom" || !std::isfinite(msg->pose.position.x) ||
                    !std::isfinite(msg->pose.position.y)) {
                    RCLCPP_WARN(get_logger(), "Expected a finite goal in odom");
                    if (goal_) publishStop();
                    goal_.reset();
                    return;
                }
                goal_ = *msg;
                goal_start_time_ = now();
                RCLCPP_INFO(get_logger(), "Goal received: (%.2f, %.2f)", msg->pose.position.x,
                            msg->pose.position.y);
            });

        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
                latest_scan_ = msg;
                scan_time_ = sampleTime(msg->header.stamp);
            });

        imu_sub_ =
            create_subscription<sensor_msgs::msg::Imu>("bno055/imu", rclcpp::SensorDataQoS().keep_last(1),
                                                       [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                                                           latest_imu_ = msg;
                                                           imu_time_ = sampleTime(msg->header.stamp);
                                                       });

        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "map", rclcpp::QoS(1).transient_local(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                const auto& info = msg->info;
                if (!std::isfinite(info.resolution) || info.resolution <= 0 || info.width == 0 ||
                    info.height == 0 || msg->data.size() != static_cast<size_t>(info.width) * info.height) {
                    RCLCPP_WARN(get_logger(), "Ignoring malformed occupancy grid");
                    return;
                }
                latest_map_ = msg;
                RCLCPP_INFO(get_logger(), "Map received (%ux%u, %.3f m/px)", msg->info.width,
                            msg->info.height, msg->info.resolution);
            });

        // 10 Hz control loop
        control_timer_ = create_wall_timer(100ms, std::bind(&NodeNavigation::controlTick, this));

        RCLCPP_INFO(get_logger(), "Navigation ready – publish to /goal_pose to start");
    }

   private:
    struct SampleTime {
        rclcpp::Time stamp;
        std::chrono::steady_clock::time_point received;
    };

    std::optional<SampleTime> sampleTime(const builtin_interfaces::msg::Time& stamp) const {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000 || (stamp.sec == 0 && stamp.nanosec == 0))
            return std::nullopt;
        return SampleTime{rclcpp::Time(stamp), std::chrono::steady_clock::now()};
    }

    bool fresh(const std::optional<SampleTime>& sample, const rclcpp::Time& current) const {
        if (!sample) return false;
        const double age = (current - sample->stamp).seconds();
        return age >= -0.05 && age <= sensor_timeout_s_ &&
               std::chrono::steady_clock::now() - sample->received <=
                   std::chrono::duration<double>(sensor_timeout_s_);
    }

    void controlTick() {
        if (!goal_) return;
        const auto current_time = now();
        // Goal timeout
        if (goal_timeout_s_ > 0.0 && (current_time - goal_start_time_).seconds() > goal_timeout_s_) {
            RCLCPP_WARN(get_logger(), "Goal timed out after %.0f s – aborting", goal_timeout_s_);
            goal_.reset();
            publishStop();
            return;
        }

        if (!fresh(odom_time_, current_time) || !fresh(scan_time_, current_time) ||
            !fresh(imu_time_, current_time) || !upright()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Waiting for fresh odometry, scan and upright IMU");
            publishStop();
            return;
        }
        const auto obstacle = forwardObstacle();
        if (!obstacle) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No usable forward scan");
            publishStop();
            return;
        }
        const double dx = goal_->pose.position.x - odom_x_;
        const double dy = goal_->pose.position.y - odom_y_;
        const double distance = std::hypot(dx, dy);

        // Check arrival
        if (distance < goal_tolerance_) {
            RCLCPP_INFO(get_logger(), "Goal reached!");
            goal_.reset();
            publishStop();
            return;
        }

        // Desired heading toward the goal
        const double angle_to_goal = std::atan2(dy, dx);
        const double heading_error = normalizeAngle(angle_to_goal - odom_theta_);

        geometry_msgs::msg::Twist cmd;

        // Check for forward obstacles
        const bool obstacle_ahead = *obstacle || isMapObstacleAhead();

        if (std::abs(heading_error) > heading_tolerance_) {
            // --- Rotate in place toward goal ---
            cmd.angular.z = std::copysign(max_angular_vel_, heading_error);
        } else if (obstacle_ahead) {
            // --- Obstacle in path: rotate toward clearest direction ---
            const double clear_dir = findClearDirection();
            const double avoid_error = normalizeAngle(clear_dir - odom_theta_);
            cmd.angular.z = std::copysign(max_angular_vel_, avoid_error);
            RCLCPP_DEBUG(get_logger(), "Avoiding obstacle – rotating %.1f°", avoid_error / kDegToRad);
        } else {
            // --- Move toward goal ---
            cmd.linear.x = max_linear_vel_;
            // Proportional angular correction to keep on heading
            cmd.angular.z = std::clamp(heading_error * 2.0, -max_angular_vel_, max_angular_vel_);
        }

        cmd_vel_pub_->publish(cmd);
    }

    // -----------------------------------------------------------------------
    // Obstacle detection
    // -----------------------------------------------------------------------
    std::optional<bool> forwardObstacle() const {
        const auto& scan = *latest_scan_;
        if (scan.header.frame_id != "lidar_link" || !std::isfinite(scan.angle_min) ||
            !std::isfinite(scan.angle_increment) || scan.angle_increment == 0 ||
            !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) || scan.range_min < 0 ||
            scan.range_max <= scan.range_min)
            return std::nullopt;
        bool observed = false;
        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            if (std::abs(angle) > forward_sector_deg_ * kDegToRad) continue;
            const auto range = scan.ranges[i];
            if (!std::isfinite(range) || range <= 0 || range < scan.range_min || range > scan.range_max)
                continue;
            if (range < obstacle_distance_) return true;
            observed = true;
        }
        if (!observed) return std::nullopt;
        return false;
    }

    /// Return the absolute heading (in odom frame) of the scan sector with
    /// the largest range – i.e. the most open direction.
    double findClearDirection() const {
        if (!latest_scan_ || latest_scan_->ranges.empty()) {
            return odom_theta_;  // no data – keep current heading
        }
        const auto& scan = *latest_scan_;
        float best_range = 0.0F;
        double best_angle = 0.0;
        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            const float sample = scan.ranges[i];
            const float r =
                std::isfinite(sample) && sample >= scan.range_min && sample <= scan.range_max ? sample : 0.0F;
            if (r > best_range) {
                best_range = r;
                best_angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            }
        }
        // best_angle is in base_link frame → convert to odom frame
        return normalizeAngle(odom_theta_ + best_angle);
    }

    // -----------------------------------------------------------------------
    // Map-based obstacle detection
    // -----------------------------------------------------------------------
    /// Check if the cell in front of the robot (at obstacle_distance_) is
    /// occupied according to the static map.
    bool isMapObstacleAhead() const {
        if (!latest_map_) return false;

        const auto& info = latest_map_->info;
        // Point one obstacle_distance_ ahead in the robot heading direction
        const double check_x = odom_x_ + std::cos(odom_theta_) * obstacle_distance_;
        const double check_y = odom_y_ + std::sin(odom_theta_) * obstacle_distance_;

        // Convert to grid coordinates
        const double mx = (check_x - info.origin.position.x) / info.resolution;
        const double my = (check_y - info.origin.position.y) / info.resolution;
        if (!(mx >= 0 && mx < info.width && my >= 0 && my < info.height)) return false;
        const auto cell = latest_map_->data[static_cast<size_t>(my) * info.width + static_cast<size_t>(mx)];
        return cell > 50;  // occupied threshold (0 = free, 100 = occupied, -1 = unknown)
    }

    // -----------------------------------------------------------------------
    // IMU tilt safety
    // -----------------------------------------------------------------------
    bool upright() const {
        // The IMU mounting only rotates around Z. Linear acceleration may exclude gravity.
        if (latest_imu_->header.frame_id != "imu_link" || latest_imu_->orientation_covariance[0] == -1)
            return false;
        const auto& q = latest_imu_->orientation;
        tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
        if (!std::isfinite(orientation.length2()) || std::abs(orientation.length2() - 1) > 0.01) return false;
        orientation.normalize();
        return tf2::Matrix3x3(orientation)[2][2] >= std::cos(tilt_threshold_deg_ * kDegToRad);
    }

    void publishStop() {
        geometry_msgs::msg::Twist stop;
        cmd_vel_pub_->publish(stop);
    }

    // Parameters
    double goal_tolerance_{};
    double heading_tolerance_{};
    double obstacle_distance_{};
    double forward_sector_deg_{};
    double max_linear_vel_{};
    double max_angular_vel_{};
    double tilt_threshold_deg_{};
    double goal_timeout_s_{};

    // Odometry state
    double odom_x_{0.0};
    double odom_y_{0.0};
    double odom_theta_{0.0};
    double sensor_timeout_s_{};
    std::optional<SampleTime> odom_time_, scan_time_, imu_time_;

    // Latest sensor data
    std::optional<geometry_msgs::msg::PoseStamped> goal_;
    rclcpp::Time goal_start_time_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
    sensor_msgs::msg::Imu::ConstSharedPtr latest_imu_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_map_;

    // ROS interfaces
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
};

#ifndef NIRA_NAVIGATION_NO_MAIN
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NodeNavigation>());
    rclcpp::shutdown();
    return 0;
}

#endif
