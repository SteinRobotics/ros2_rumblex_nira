#include "requester/coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>

namespace brain {
namespace {
using Clock = std::chrono::steady_clock;
using Json = nlohmann::json;
constexpr std::array<std::string_view, 6> modes{"combined", "pose", "tripod", "ripple", "wave", "crawl"};
constexpr std::array<std::string_view, 19> actions{"standup",
                                                   "laydown",
                                                   "look_left",
                                                   "look_right",
                                                   "leg_wave",
                                                   "body_roll",
                                                   "dance_standard",
                                                   "dance_dancing_street",
                                                   "dance_epic",
                                                   "dance_hot_dogs_for_breakfast",
                                                   "dance_metal",
                                                   "dance_rock",
                                                   "dance_excess_party",
                                                   "flying",
                                                   "bite",
                                                   "high_five",
                                                   "bow",
                                                   "clap",
                                                   "stomp"};
}  // namespace

std::string CCoordinator::androidState() const {
    static_assert(modes.size() == gaitModes_.size());
    Json state{{"modes", modes},
               {"mode", modes[activeGaitIndex_]},
               {"face", androidFace_},
               {"level", androidLevel_},
               {"ready", androidDeadline_.has_value()}};
    const auto now = Clock::now();
    const auto fresh = [now](const std::optional<Reading>& reading) {
        return reading && now - reading->received < std::chrono::seconds(10);
    };
    if (fresh(battery_voltage_)) {
        state["battery_v"] = battery_voltage_->value;
        state["battery_low"] =
            battery_voltage_->value < node_->get_parameter("supply_voltage_low").as_double();
    }
    if (fresh(servo_temperature_)) {
        state["servo_max_c"] = servo_temperature_->value;
        state["servo_hot"] =
            servo_temperature_->value > node_->get_parameter("servo_temperature_high").as_double();
    }
    return state.dump();
}

void CCoordinator::stopAndroid() {
    if (!androidDeadline_) return;
    androidDeadline_.reset();
    last_sticks_ = {};
    movement_deadline_.reset();
    actionPlanner_->toggleOverlays(androidFace_, androidLevel_);
    androidFace_ = androidLevel_ = false;
    actionPlanner_->stopTeleopMotion();
    // A canceled stand-up may have been queued but never dispatched.
    if (!isLocomotion(actualMovementType_)) isStanding_ = false;
}

void CCoordinator::androidInput(const std::string& data) {
    // The local Pi bridge timestamps polls before sending them. Both use CLOCK_MONOTONIC.
    const auto now = Clock::now();
    if (androidDeadline_ && now >= *androidDeadline_) stopAndroid();
    if (data == "stop" || data.size() > 4096) return stopAndroid();
    try {
        const auto frame = Json::parse(data);
        const auto ns = frame.at("poll_ns").get<int64_t>();
        const auto poll = Clock::time_point(std::chrono::nanoseconds(ns));
        if (poll <= lastAndroidPoll_ || poll > now || now - poll >= std::chrono::milliseconds(250))
            return stopAndroid();
        lastAndroidPoll_ = poll;
        const auto& axes = frame.at("axes");
        if (!axes.is_array() || axes.size() != 4) return stopAndroid();
        bool centered = true;
        for (const auto& axis : axes) {
            const double value = axis.get<double>();
            if (!std::isfinite(value) || std::abs(value) > 1) return stopAndroid();
            centered &= value == 0;
        }
        const auto command = frame.at("command").get<std::string>();
        if (!androidDeadline_ && (!centered || !command.empty())) return;
        androidDeadline_ = poll + std::chrono::milliseconds(250);
        if (!command.empty() && !centered) return stopAndroid();

        nira_interfaces::msg::JoystickRequest input;
        input.left_stick_horizontal = axes[0].get<float>();
        input.left_stick_vertical = axes[1].get<float>();
        input.right_stick_horizontal = axes[2].get<float>();
        input.right_stick_vertical = axes[3].get<float>();
        const std::array sample{input.left_stick_horizontal, input.left_stick_vertical,
                                input.right_stick_horizontal, input.right_stick_vertical};
        if (sample != last_sticks_) actionPlanner_->discardPendingStickInput();
        joystickRequestReceived(input);
        if (command.empty()) return;
        if (command == "face" || command == "level") {
            if (command == "face") androidFace_ = !androidFace_;
            if (command == "level") androidLevel_ = !androidLevel_;
            actionPlanner_->toggleOverlays(command == "face", command == "level");
        } else if (command.starts_with("mode:")) {
            const auto it = std::ranges::find(modes, command.substr(5));
            if (it == modes.end()) return stopAndroid();
            activeGaitIndex_ = it - modes.begin();
        } else if (command.starts_with("action:") &&
                   std::ranges::find(actions, command.substr(7)) != actions.end()) {
            sequenceRequested(command.substr(7));
        } else {
            stopAndroid();
        }
    } catch (const Json::exception&) {
        stopAndroid();
    }
}
}  // namespace brain
