#pragma once

#include <array>
#include <chrono>
#include <optional>

#include "nira_interfaces/msg/joystick_request.hpp"
#include "requester/irequester.hpp"
#include "velocity.hpp"

namespace brain {
struct MovementCommand {
    MovementRequest::Type type = MovementRequest::NO_REQUEST;
    units::Duration duration = 0.0 * s;
    std::string comment{};
    Prio priority = Prio::Normal;
    nira_interfaces::msg::BodyPose body_pose{};
    std::optional<geometry_msgs::msg::Twist> velocity{};
    std::optional<uint8_t> direction{};
};

class MotionController {
   public:
    using Clock = std::chrono::steady_clock;
    enum class Source { None, Navigation, Joystick };
    struct Decision {
        bool stop = false;
        std::optional<MovementCommand> target{};
    };
    explicit MotionController(const rclcpp::Node::SharedPtr& node);
    Decision navigation(const geometry_msgs::msg::Twist& msg, Clock::time_point now = Clock::now());
    static std::optional<Clock::time_point> validate(const nira_interfaces::msg::JoystickRequest& msg,
                                                     rclcpp::Time ros_now,
                                                     Clock::time_point now = Clock::now());
    Decision joystick(const nira_interfaces::msg::JoystickRequest& msg, Clock::time_point deadline,
                      bool locked);
    Decision stop(Source source);
    Decision stop() {
        return stop(source_);
    }
    Decision expire(Clock::time_point now = Clock::now()) {
        return now >= deadline_ ? stop() : Decision{};
    }
    auto rotationLimit() const {
        return kMaxVelocityRotation_;
    }
    auto gait() const {
        return gaitModes_[activeGaitIndex_];
    }
    auto modeIndex() const {
        return activeGaitIndex_;
    }
    static constexpr size_t modeCount() {
        return gaitModes_.size();
    }
    void selectMode(size_t index) {
        if (index >= modeCount()) throw std::out_of_range("Unknown gait mode");
        activeGaitIndex_ = index;
        last_sticks_ = {};
    }

   private:
    Source source_ = Source::None;
    Clock::time_point deadline_{};
    double applyDeadzone(double value) const;
    MovementCommand poseFromJoystick(const nira_interfaces::msg::JoystickRequest& msg) const;
    MovementCommand movementFromJoystick(const nira_interfaces::msg::JoystickRequest& msg) const;
    // Gait cycling: button_start iterates through these modes
    static constexpr std::array gaitModes_ = {
        brain::MovementRequest::MOVE_COMBINED, brain::MovementRequest::CONTINUOUS_POSE,
        brain::MovementRequest::MOVE_TRIPOD,   brain::MovementRequest::MOVE_RIPPLE,
        brain::MovementRequest::MOVE_WAVE,     brain::MovementRequest::MOVE_CRAWL,
    };
    std::array<float, 4> last_sticks_{};
    size_t activeGaitIndex_ = 0;

    units::LinearVelocity kMaxVelocityLinear_ = 0.0 * m / s;
    units::AngularVelocity kMaxVelocityRotation_ = 0.0 * rad / s;
    units::Length kBodyFactorHeight_ = 0.0 * m;
    units::Length kMinBodyHeight_ = 0.0 * m;
    units::Length kMaxBodyHeight_ = 0.0 * m;
    double kJoystickDeadzone_ = 0.0;
};
}  // namespace brain
