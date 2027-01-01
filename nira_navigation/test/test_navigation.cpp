#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "tf2_ros/static_transform_broadcaster.hpp"

#define NIRA_NAVIGATION_NO_MAIN
#include "../src/node_navigation.cpp"

using namespace std::chrono_literals;

TEST(NavigationOdometry, RequiresFeedbackAndDoesNotIntegrateCommands) {
    rclcpp::init(0, nullptr);
    auto navigation = std::make_shared<NodeNavigation>();
    auto test = std::make_shared<rclcpp::Node>("navigation_odometry_test");
    auto goals = test->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    auto odometry = test->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    geometry_msgs::msg::Twist command;
    size_t samples = 0;
    auto commands = test->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [&](const geometry_msgs::msg::Twist& message) {
            command = message;
            ++samples;
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(navigation);
    executor.add_node(test);
    auto pump = [&](std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        do {
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        } while (std::chrono::steady_clock::now() < end);
        executor.spin_some();
    };
    auto scans = test->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    auto imus = test->create_publisher<sensor_msgs::msg::Imu>("bno055/imu", rclcpp::SensorDataQoS());
    pump(200ms);
    EXPECT_EQ(samples, 0u);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "odom";
    goal.pose.position.x = 0.5;
    goal.pose.orientation.w = 1.0;
    goals->publish(goal);
    pump(150ms);
    EXPECT_GT(samples, 0u);
    EXPECT_DOUBLE_EQ(command.linear.x, 0.0);

    nav_msgs::msg::Odometry pose;
    pose.header.frame_id = "odom";
    pose.child_frame_id = "base_link";
    pose.pose.pose.orientation.w = 1.0;
    pose.twist.twist.linear.x = 10.0;
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "lidar_link";
    scan.angle_min = 0.0F;
    scan.angle_increment = 0.1F;
    scan.range_min = 0.03F;
    scan.range_max = 12.0F;
    scan.ranges = {1.0F};
    sensor_msgs::msg::Imu imu;
    imu.header.frame_id = "imu_link";
    imu.orientation.w = 1.0;
    const auto feedback = [&](bool with_scan = true, bool with_imu = true, bool with_odom = true) {
        pose.header.stamp = scan.header.stamp = imu.header.stamp = test->now();
        if (with_odom) odometry->publish(pose);
        if (with_scan) scans->publish(scan);
        if (with_imu) imus->publish(imu);
        pump(150ms);
    };
    const auto stopped = [&] {
        EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    };
    feedback(false, false);
    stopped();
    feedback(true, false);
    stopped();
    // Stationary odometry must not advance the pose, regardless of reported velocity.
    for (int i = 0; i < 5; ++i) {
        feedback();
        EXPECT_GT(command.linear.x, 0.0);
    }
    scan.ranges = {0.1F};
    feedback();
    EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
    EXPECT_NE(command.angular.z, 0.0);
    scan.ranges = {0.0F};
    feedback();
    stopped();
    scan.ranges = {1.0F};
    imu.orientation.w = 0;
    imu.orientation.x = 1;
    feedback();
    stopped();
    imu.orientation.x = 0;
    imu.orientation.w = 1;
    feedback();
    EXPECT_GT(command.linear.x, 0.0);
    // Replayed old samples must not become fresh at reception.
    scan.header.stamp = test->now() - rclcpp::Duration::from_seconds(2);
    scans->publish(scan);
    feedback(false);
    stopped();
    for (int missing = 0; missing < 3; ++missing) {
        feedback();
        EXPECT_GT(command.linear.x, 0.0);
        pump(550ms);
        feedback(missing != 0, missing != 1, missing != 2);
        stopped();
    }
    feedback();
    EXPECT_GT(command.linear.x, 0.0);
    goal.header.frame_id = "unknown";
    goals->publish(goal);
    feedback();
    stopped();
    // The robot starts at (1, 2) in the map, facing positive map Y.
    goal.header.frame_id = "map";
    goal.pose.position.x = 1.0;
    goal.pose.position.y = 2.5;
    goals->publish(goal);
    feedback();
    stopped();
    tf2_ros::StaticTransformBroadcaster broadcaster{
        tf2_ros::StaticTransformBroadcaster::RequiredInterfaces(*test)};
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "odom";
    transform.header.stamp = test->now();
    transform.transform.translation.x = 1;
    transform.transform.translation.y = 2;
    transform.transform.rotation.w = transform.transform.rotation.z = std::sqrt(0.5);
    broadcaster.sendTransform(transform);
    pump(200ms);
    feedback();
    EXPECT_GT(command.linear.x, 0.0);

    auto maps = test->create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.origin.position.x = 1.05;
    grid.info.origin.position.y = 2.05;
    grid.info.origin.orientation = transform.transform.rotation;
    grid.info.width = 3;
    grid.info.height = 1;
    grid.info.resolution = 0.1F;
    grid.data = {0, 100, 0};
    maps->publish(grid);
    pump(200ms);
    feedback();
    EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
    EXPECT_NE(command.angular.z, 0.0);
    grid.data[1] = 0;
    maps->publish(grid);
    feedback();
    EXPECT_GT(command.linear.x, 0.0);

    // A relative goal is fixed once, even as the base approaches it.
    goal.header.frame_id = "base_link";
    goal.pose.position.x = 0.5;
    goal.pose.position.y = 0;
    goals->publish(goal);
    feedback();
    EXPECT_GT(command.linear.x, 0.0);
    pose.pose.pose.position.x = 0.5;
    feedback();
    stopped();
    pose.pose.pose.position.x = 0;
    feedback();
    stopped();
    goal.header.frame_id = "odom";
    goals->publish(goal);
    feedback();
    EXPECT_GT(command.linear.x, 0.0);
    pose.pose.pose.position.x = 0.5;
    feedback();
    stopped();
    pose.pose.pose.position.x = 0;
    feedback();
    stopped();
    rclcpp::shutdown();
}
