#include "requester/motion_controller.hpp"

#include "nira_utils/body_types.hpp"

namespace brain {
using namespace std::chrono_literals;
using mp_units::angular::unit_symbols::deg;
using nira_geometry::COrientation;
using nira_geometry::CPose;
using nira_interfaces::msg::JoystickRequest;
constexpr auto kInputTimeout = 500ms;

MotionController::MotionController(const rclcpp::Node::SharedPtr& node) {
    const auto required = [&node](const char* name) {
        const double value = node->has_parameter(name) ? node->get_parameter(name).as_double()
                                                       : node->declare_parameter<double>(name);
        if (!std::isfinite(value)) {
            throw std::invalid_argument(std::string(name) + " must be finite");
        }
        return value;
    };
    kMaxVelocityLinear_ = required("max_velocity_linear") * m / s;
    kMaxVelocityRotation_ = required("max_velocity_rotation") * rad / s;
    kBodyFactorHeight_ = required("body_factor_height") * m;
    kJoystickDeadzone_ = required("joystick_deadzone");
    kMinBodyHeight_ = required("min_body_height") * m;
    kMaxBodyHeight_ = required("max_body_height") * m;

    if (kMaxVelocityLinear_ <= 0.0 * m / s)
        throw std::invalid_argument("max_velocity_linear must be positive");
    if (kMaxVelocityRotation_ <= 0.0 * rad / s)
        throw std::invalid_argument("max_velocity_rotation must be positive");
    if (kBodyFactorHeight_ < 0.0 * m) throw std::invalid_argument("body_factor_height must be nonnegative");
    if (kJoystickDeadzone_ < 0.0 || kJoystickDeadzone_ >= 1.0) {
        throw std::invalid_argument("joystick_deadzone must be in [0, 1)");
    }
    if (kMinBodyHeight_ > 0.0 * m) throw std::invalid_argument("min_body_height must be <= 0");
    if (kMaxBodyHeight_ < 0.0 * m) throw std::invalid_argument("max_body_height must be >= 0");
}

MotionController::Decision MotionController::stop(Source source) {
    if (source == Source::None || source_ != source) return {};
    source_ = Source::None;
    last_sticks_ = {};
    return {.stop = true};
}

MotionController::Decision MotionController::navigation(const geometry_msgs::msg::Twist& msg,
                                                        Clock::time_point now) {
    if (source_ == Source::Joystick) return {};
    Velocity limited;
    if (!limitVelocity(msg, kMaxVelocityLinear_, kMaxVelocityRotation_, limited) ||
        limited.toMsg() == geometry_msgs::msg::Twist{})
        return stop(Source::Navigation);
    source_ = Source::Navigation;
    deadline_ = now + kInputTimeout;
    return {.target = MovementCommand{
                .type = MovementRequest::MOVE_COMBINED, .priority = Prio::High, .velocity = limited.toMsg()}};
}

std::optional<MotionController::Clock::time_point> MotionController::validate(const JoystickRequest& msg,
                                                                              rclcpp::Time ros_now,
                                                                              Clock::time_point now) {
    const std::array sticks{msg.left_stick_horizontal, msg.left_stick_vertical, msg.right_stick_horizontal,
                            msg.right_stick_vertical};
    // Button pulses and their releases also carry a complete stick sample.
    if (!std::ranges::all_of(sticks, [](float x) { return std::isfinite(x) && std::abs(x) <= 1; })) {
        return std::nullopt;
    }
    // Unstamped CLI inputs use receipt time. Stamped samples only get the remaining lifetime.
    const auto& stamp = msg.header.stamp;
    auto deadline = now + kInputTimeout;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return std::nullopt;
        const auto age = std::chrono::nanoseconds((ros_now - rclcpp::Time(stamp)).nanoseconds());
        if (age < -50ms || age >= kInputTimeout) return std::nullopt;
        if (age > 0ns) deadline -= age;
    }
    return deadline;
}

MotionController::Decision MotionController::joystick(const JoystickRequest& msg, Clock::time_point deadline,
                                                      bool locked) {
    const auto command =
        gait() == MovementRequest::CONTINUOUS_POSE ? poseFromJoystick(msg) : movementFromJoystick(msg);
    if (command.type == MovementRequest::NO_REQUEST ||
        (command.type == MovementRequest::CONTINUOUS_POSE && !command.body_pose.has_torso_pose &&
         !command.body_pose.has_head_orientation))
        return stop(Source::Joystick);
    if (locked) return {};
    auto decision = stop(Source::Navigation);
    source_ = Source::Joystick;
    deadline_ = deadline;
    const std::array sticks{msg.left_stick_horizontal, msg.left_stick_vertical, msg.right_stick_horizontal,
                            msg.right_stick_vertical};
    if (sticks != last_sticks_) decision.target = command;
    last_sticks_ = sticks;
    return decision;
}

double MotionController::applyDeadzone(double value) const {
    return std::abs(value) > kJoystickDeadzone_ ? value : 0.0;
}

MovementCommand MotionController::poseFromJoystick(const JoystickRequest& msg) const {
    constexpr auto max_translation = 0.05 * m;
    constexpr auto max_rotation = 20.0 * deg;
    CPose body;
    COrientation head;
    // Torso axes: +X forward, +Y left; right stick deflection is negative yaw.
    body.position.x = applyDeadzone(msg.left_stick_vertical) * max_translation;
    body.position.y = -applyDeadzone(msg.left_stick_horizontal) * max_translation;
    head.yaw = -applyDeadzone(msg.right_stick_horizontal) * max_rotation;
    head.pitch = applyDeadzone(msg.right_stick_vertical) * max_rotation;

    MovementCommand command{.type = MovementRequest::CONTINUOUS_POSE};
    // Neutral sticks leave previously supplied pose targets unchanged.
    if (body.position.x != 0.0 * m || body.position.y != 0.0 * m) {
        command.body_pose.has_torso_pose = true;
        command.body_pose.torso_pose = body.toMsg();
    }
    if (head.yaw != 0.0 * deg || head.pitch != 0.0 * deg) {
        command.body_pose.has_head_orientation = true;
        command.body_pose.head_orientation = head.toMsg();
    }
    return command;
}

MovementCommand MotionController::movementFromJoystick(const JoystickRequest& msg) const {
    const double forward = applyDeadzone(msg.left_stick_vertical);
    const double lateral = applyDeadzone(msg.left_stick_horizontal);
    const double yaw = applyDeadzone(msg.right_stick_horizontal);
    const double height = applyDeadzone(msg.right_stick_vertical);
    Velocity velocity;
    velocity.linear.x = forward * kMaxVelocityLinear_;
    velocity.linear.y = -lateral * kMaxVelocityLinear_;
    velocity.angular.z = -yaw * kMaxVelocityRotation_;
    CPose body;
    body.position.z = std::clamp(height * kBodyFactorHeight_, kMinBodyHeight_, kMaxBodyHeight_);
    const bool active = forward != 0.0 || lateral != 0.0 || yaw != 0.0 || height != 0.0;
    nira_interfaces::msg::BodyPose pose;
    pose.has_torso_pose = pose.has_head_orientation = true;
    pose.torso_pose = body.toMsg();
    return {.type = active ? gaitModes_[activeGaitIndex_] : MovementRequest::NO_REQUEST,
            .body_pose = pose,
            .velocity = velocity.toMsg()};
}

}  // namespace brain
