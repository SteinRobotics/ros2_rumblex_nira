/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#include "requester/coordinator.hpp"

#include <algorithm>
#include <ament_index_cpp/get_package_share_path.hpp>
#include <cmath>
#include <format>
#include <fstream>
#include <magic_enum/magic_enum.hpp>
#include <stdexcept>
#include <string>

using namespace nira_interfaces::msg;
using namespace std::chrono_literals;

namespace brain {

using namespace mp_units;
using namespace mp_units::si::unit_symbols;
using mp_units::angular::unit_symbols::deg;
using mp_units::angular::unit_symbols::rad;

constexpr auto kInputTimeout = 500ms;

CCoordinator::CCoordinator(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<CActionPlanner> actionPlanner)
    : node_(node), actionPlanner_(actionPlanner) {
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

    const auto rules = ament_index_cpp::get_package_share_path("nira_brain") / "config/interpretation.yaml";
    try {
        std::ifstream file(rules);
        if (!file) throw std::runtime_error("unable to open file");
        textInterpreter_.emplace(file);
    } catch (const std::exception& error) {
        RCLCPP_ERROR_STREAM(node_->get_logger(),
                            "Voice commands disabled: " << rules << ": " << error.what());
    }
    cameraCapture_ = node_->create_client<std_srvs::srv::SetBool>("camera/set_capture");
    lidarStart_ = node_->create_client<std_srvs::srv::Empty>("start_scan");
    lidarStop_ = node_->create_client<std_srvs::srv::Empty>("stop_scan");
    errorManagement_ = std::make_shared<CErrorManagement>(node_);
    sequenceParser_ = std::make_shared<CSequenceParser>(node_);

    if (node->declare_parameter<bool>("autostart_listening")) {
        auto request = std::make_shared<RequestListening>();
        request->active = true;
        submitRequest(request, Prio::Background);
    }

    kActivateMovementWaiting_ = node->declare_parameter<bool>("activate_movement_waiting");

    loadSequences();

    timerErrorRequest_ = std::make_shared<utils::CSimpleTimer>();
    timerNoRequest_ = std::make_shared<utils::CSimpleTimer>(kActivateMovementWaiting_);
}

void CCoordinator::loadSequences() {
    const auto package_share_path = ament_index_cpp::get_package_share_path("nira_brain");
    const auto file_path = (package_share_path / "config" / "sequences").string();

    if (!sequenceParser_->parseDirectory(file_path)) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to parse sequences from: %s", file_path.c_str());
        return;
    }
}

void CCoordinator::executeSequence(const Sequence& sequence, Prio prio) {
    RCLCPP_INFO(node_->get_logger(), "Starting sequence from catalog: %s", sequence.name.c_str());

    if (sequence.name == "standup") {
        isStanding_ = true;
    } else if (sequence.name == "laydown") {
        isStanding_ = false;
    }

    const auto invocation = actionPlanner_->nextInvocationId();
    // Submit all action groups from the sequence
    for (const auto& actionGroup : sequence.actionGroups) {
        std::vector<std::shared_ptr<RequestBase>> requests;
        for (const auto& request : actionGroup) {
            requests.push_back(request);
        }
        actionPlanner_->request(requests, prio, invocation);
    }
}

void CCoordinator::sequenceRequested(const std::string& name) {
    const auto sequence = sequenceParser_->getSequence(name);
    if (!sequence) {
        RCLCPP_WARN(node_->get_logger(), "Unknown sequence requested: %s", name.c_str());
        return;
    }
    executeSequence(sequence->get(), name == "standup" ? Prio::High : Prio::Normal);
}

void CCoordinator::cycleGaitMode() {
    last_sticks_ = {};  // Apply a held stick to the newly selected mode on the next sample.
    activeGaitIndex_ = (activeGaitIndex_ + 1) % gaitModes_.size();
    auto request = std::make_shared<RequestTalking>();
    request->text = magic_enum::enum_name(gaitModes_[activeGaitIndex_]);
    RCLCPP_INFO(node_->get_logger(), "Gait mode switched to: %s", request->text.c_str());
    std::replace(request->text.begin(), request->text.end(), '_', ' ');
    submitRequest(request, Prio::High);
}

void CCoordinator::stopInput(Source source) {
    if (source == Source::None || source_ != source) return;
    if (actionPlanner_->stopStream()) isStanding_ = false;
    source_ = Source::None;
    last_sticks_ = {};
}

void CCoordinator::cmdVelReceived(const geometry_msgs::msg::Twist& msg) {
    if (source_ == Source::Joystick) return;
    Velocity limited;
    if (!limitVelocity(msg, kMaxVelocityLinear_, kMaxVelocityRotation_, limited) ||
        limited.toMsg() == geometry_msgs::msg::Twist{}) {
        stopInput(Source::Navigation);
        return;
    }
    source_ = Source::Navigation;
    input_deadline_ = std::chrono::steady_clock::now() + kInputTimeout;
    submitRequestMove(
        {.type = MovementRequest::MOVE_COMBINED, .priority = Prio::High, .velocity = limited.toMsg()},
        CActionPlanner::Input::Stream);
}

void CCoordinator::joystickRequestReceived(const JoystickRequest& msg) {
    const std::array sticks{msg.left_stick_horizontal, msg.left_stick_vertical, msg.right_stick_horizontal,
                            msg.right_stick_vertical};
    // Button pulses and their releases also carry a complete stick sample.
    if (!std::ranges::all_of(sticks, [](float x) { return std::isfinite(x) && std::abs(x) <= 1; })) {
        stopInput(Source::Joystick);
        return;
    }
    // Unstamped CLI inputs use receipt time. Stamped samples only get the remaining lifetime.
    const auto& stamp = msg.header.stamp;
    auto deadline = std::chrono::steady_clock::now() + kInputTimeout;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return stopInput(Source::Joystick);
        const auto age = std::chrono::nanoseconds((node_->now() - rclcpp::Time(stamp)).nanoseconds());
        if (age < -50ms || age >= kInputTimeout) return stopInput(Source::Joystick);
        if (age > 0ns) deadline -= age;
    }
    if (msg.button_long_select) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Shutdown requested by joystick");
        requestShutdown(Prio::High);
        return;
    }

    if (msg.button_a || msg.button_b) actionPlanner_->toggleOverlays(msg.button_a, msg.button_b);

    // Cycle gait mode on button_start
    if (msg.button_start) {
        stopInput(Source::Joystick);
        cycleGaitMode();
        return;
    }

    // Check if joystick request matches a sequence from YAML
    auto sequence = sequenceParser_->getSequenceForJoystickRequest(msg);
    if (sequence) {
        stopInput(Source::Joystick);
        if (sequence->get().name == "standup") {
            executeSequence(sequence->get(), Prio::High);
        } else {
            executeSequence(sequence->get(), Prio::Normal);
        }
        return;
    }

    const auto command = gaitModes_[activeGaitIndex_] == MovementRequest::CONTINUOUS_POSE
                             ? poseFromJoystick(msg)
                             : movementFromJoystick(msg);
    if (command.type == MovementRequest::NO_REQUEST ||
        (command.type == MovementRequest::CONTINUOUS_POSE && !command.body_pose.has_torso_pose &&
         !command.body_pose.has_head_orientation)) {
        stopInput(Source::Joystick);
        return;
    }
    stopInput(Source::Navigation);
    if (movement_deadline_ && actualMovementType_ == command.type) return;
    source_ = Source::Joystick;
    input_deadline_ = deadline;
    if (sticks == last_sticks_) return;
    last_sticks_ = sticks;
    submitRequestMove(command, CActionPlanner::Input::Stream);
}

double CCoordinator::applyDeadzone(double value) const {
    return std::abs(value) > kJoystickDeadzone_ ? value : 0.0;
}

CCoordinator::MovementCommand CCoordinator::poseFromJoystick(const JoystickRequest& msg) const {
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

CCoordinator::MovementCommand CCoordinator::movementFromJoystick(const JoystickRequest& msg) const {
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

namespace {

template <typename Service>
CCoordinator::VoiceDispatch sendSensorRequest(rclcpp::Logger logger,
                                              const std::shared_ptr<rclcpp::Client<Service>>& client,
                                              const std::shared_ptr<typename Service::Request>& request) {
    if (!client->service_is_ready()) {
        RCLCPP_WARN(logger, "Voice command service unavailable: %s", client->get_service_name());
        return CCoordinator::VoiceDispatch::Unavailable;
    }
    // These driver replies do not confirm sensor state. Track dispatch only.
    auto pending = client->async_send_request(request);
    client->remove_pending_request(pending);
    return CCoordinator::VoiceDispatch::Submitted;
}

}  // namespace

CCoordinator::VoiceDispatch CCoordinator::speechRecognized(std::string_view text) {
    if (!textInterpreter_) return VoiceDispatch::Unavailable;
    const auto result = textInterpreter_->interpret(text);
    if (result.status != InterpretationStatus::Matched) return VoiceDispatch::Ignored;
    const auto& command = result.command;
    RCLCPP_INFO_STREAM(node_->get_logger(), "Voice command: " << command);

    // Check if command matches a sequence from YAML
    auto sequence = sequenceParser_->getSequenceForVoiceRequest(command);
    if (sequence) {
        executeSequence(sequence->get(), Prio::High);
        return VoiceDispatch::Submitted;
    }

    if (command == "commandMove" || command == "commandRun" || command == "commandTurn") {
        constexpr auto walking_speed = 0.005 * m / s;
        const bool running = command == "commandRun";
        const bool turning = command == "commandTurn";
        Velocity velocity;
        if (turning) {
            velocity.angular.z = result.left * kMaxVelocityRotation_;
        } else {
            velocity.linear.x = result.forward * walking_speed;
            velocity.linear.y = result.left * walking_speed;
        }
        submitRequestMove(
            {.type = running ? MovementRequest::MOVE_TRIPOD : MovementRequest::MOVE_COMBINED,
             .duration = 0 * s,
             .comment = turning ? "ich drehe mich" : (running ? "ich renne los" : "ich laufe los"),
             .priority = Prio::Normal,
             .velocity = velocity.toMsg()});
    } else if (command == "commandStopMove") {
        auto speech = std::make_shared<RequestTalking>();
        speech->text = "ich halte an";
        actionPlanner_->request({std::make_shared<RequestVelocity>(), speech}, Prio::Normal);
    } else if (command == "tellMeSupplyVoltage") {
        requestTellSupplyVoltage(Prio::Normal);
    } else if (command == "tellMeServoVoltage") {
        requestTellServoVoltage(Prio::Normal);
    } else if (command == "tellMeServoTemperature") {
        requestTellServoTemperature(Prio::Normal);
    } else if (command == "commandHealth") {
        const auto now = std::chrono::steady_clock::now();
        const auto fresh = [now](const std::optional<Reading>& reading) {
            return reading && now - reading->received < 10s;
        };
        auto speech = std::make_shared<RequestTalking>();
        speech->text = fresh(battery_voltage_) ? std::format("Die Batteriespannung beträgt {:.1f} Volt. ",
                                                             battery_voltage_->value)
                                               : "Ich warte auf die Batteriespannung. ";
        speech->text += fresh(servo_temperature_)
                            ? std::format("Der wärmste Servo hat {:.0f} Grad.", servo_temperature_->value)
                            : "Ich warte auf die Servotemperatur.";
        submitRequest(speech, Prio::Normal);
    } else if (command == "talk") {
        auto speech = std::make_shared<RequestTalking>();
        speech->text = "Hallo!";
        submitRequest(speech, Prio::Normal);
    } else if (command == "musicOn") {
        requestMusikOn(Prio::Normal);
    } else if (command == "musicOff") {
        requestMusikOff(Prio::High);
    } else if (command == "commandCameraOn" || command == "commandCameraOff") {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = command == "commandCameraOn";
        return sendSensorRequest(node_->get_logger(), cameraCapture_, request);
    } else if (command == "commandLidarOn" || command == "commandLidarOff") {
        const auto& client = command == "commandLidarOn" ? lidarStart_ : lidarStop_;
        return sendSensorRequest(node_->get_logger(), client,
                                 std::make_shared<std_srvs::srv::Empty::Request>());
    } else {
        RCLCPP_WARN_STREAM(node_->get_logger(), "No handler or sequence for voice command: " << command);
        return VoiceDispatch::Unsupported;
    }
    return VoiceDispatch::Submitted;
}

void CCoordinator::supplyVoltageReceived(float voltage) {
    if (std::isfinite(voltage)) battery_voltage_ = Reading{voltage, std::chrono::steady_clock::now()};
    auto statusSupplyVoltage = errorManagement_->filterSupplyVoltage(static_cast<double>(voltage) * V);
    if (statusSupplyVoltage == EError::VoltageCriticalLow) {
        RCLCPP_ERROR_STREAM(node_->get_logger(), "SupplyVoltage is critical low, shutting down the system");

        std::string text = "Versorgungsspannung extrem niedrig, schalte ab";
        requestReactionOnError(text,
                               {.turn_off_servo_relay = true, .shutdown = true, .priority = Prio::Highest});
        return;
    }

    if (statusSupplyVoltage == EError::VoltageLow) {
        RCLCPP_WARN_STREAM(node_->get_logger(), "SupplyVoltage is low");
        std::string text = "Versorgungsspannung ist zu niedrig";
        requestReactionOnError(text, {.priority = Prio::High});
    }
}

void CCoordinator::servoStatusReceived(const ServoStatus& msg) {
    if (!isServoRelayOn_) {
        return;
    }
    if (!msg.servo_max_temperature.empty() && std::isfinite(msg.max_temperature))
        servo_temperature_ = Reading{msg.max_temperature, std::chrono::steady_clock::now()};
    std::string text = "";
    auto error = errorManagement_->getErrorServo(msg);
    if (error == EError::None) {
        return;
    }
    if (error == EError::VoltageCriticalLow) {
        text = "Servo Spannung ist zu niedrig";
        requestReactionOnError(text, {.turn_off_servo_relay = true, .priority = Prio::Highest});
    } else {
        text = "Servo Fehler " + errorManagement_->getErrorName(error);
        requestReactionOnError(text, {.turn_off_servo_relay = true, .priority = Prio::High});
    }
}

void CCoordinator::movementTypeActualReceived(const MovementRequest& msg) {
    // RCLCPP_INFO_STREAM(node_->get_logger(), "movementTypeActualReceived: " << msg.name);
    actualMovementType_ = msg.type;
    if (actualMovementType_ == MovementRequest::SEQUENCE_STAND_UP) {
        isStanding_ = true;
    } else if (actualMovementType_ == MovementRequest::SEQUENCE_LAYDOWN) {
        isStanding_ = false;
    }
}

// ----------------------------------------------------------------------------
//  Requests
// ---------------------------------------------------------------------------
// Helper to submit a single request
void CCoordinator::submitRequest(std::shared_ptr<RequestBase> request, Prio prio) {
    std::vector<std::shared_ptr<RequestBase>> request_v;
    request_v.push_back(request);
    actionPlanner_->request(request_v, prio);
}

void CCoordinator::requestShutdown(Prio prio) {
    stopInput(source_);
    std::string text = "Ich muss mich jetzt abschalten";
    auto request = std::make_shared<RequestTalking>();
    request->text = text;
    submitRequest(request, prio);

    if (isStanding_) {
        submitRequestMove({.type = MovementRequest::SEQUENCE_LAYDOWN, .duration = 1.5 * s, .priority = prio});
    }
    auto sysRequest = std::make_shared<RequestSystem>();
    sysRequest->turnOffServoRelay = true;
    isServoRelayOn_ = false;
    sysRequest->systemShutdown = true;
    submitRequest(sysRequest, prio);
}

void CCoordinator::requestReactionOnError(std::string text, const ErrorReaction& reaction) {
    const auto prio = reaction.priority;
    if (timerErrorRequest_->isRunning() && !timerErrorRequest_->haveSecondsElapsed(10.0)) {
        return;
    } else {
        timerErrorRequest_->start();
    }

    auto talkRequest = std::make_shared<RequestTalking>();
    talkRequest->text = text;
    submitRequest(talkRequest, prio);

    if (reaction.turn_off_servo_relay || reaction.shutdown) {
        stopInput(source_);
        if (isStanding_) {
            submitRequestMove(
                {.type = MovementRequest::SEQUENCE_LAYDOWN, .duration = 1.5 * s, .priority = prio});
        }
        auto sysRequest = std::make_shared<RequestSystem>();
        sysRequest->turnOffServoRelay = reaction.turn_off_servo_relay;
        isServoRelayOn_ = !reaction.turn_off_servo_relay;
        sysRequest->systemShutdown = reaction.shutdown;
        submitRequest(sysRequest, prio);
    }
}

void CCoordinator::requestMusikOn(Prio prio) {
    std::string song = "musicfox_hot_dogs_for_breakfast.mp3";
    auto request = std::make_shared<RequestMusic>();
    request->song = song;
    actionPlanner_->request({request}, prio);
}

void CCoordinator::requestMusikOff(Prio prio) {
    auto request = std::make_shared<RequestMusic>();
    request->song = "STOP";
    actionPlanner_->request({request}, prio);
}

void CCoordinator::submitRequestMove(const MovementCommand& command, CActionPlanner::Input input) {
    if (!isfinite(command.duration)) {
        throw std::invalid_argument("movement duration must be finite");
    }
    std::vector<std::shared_ptr<RequestBase>> request_v;
    if (!command.comment.empty()) {
        auto talkRequest = std::make_shared<RequestTalking>();
        talkRequest->text = command.comment;
        request_v.push_back(talkRequest);
    }
    // If we are not standing, we need to stand up first
    if (!isStanding_ && isLocomotion(command.type)) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "standup before move request");
        isStanding_ = true;
        // recursive call to first stand up
        submitRequestMove(
            {.type = MovementRequest::SEQUENCE_STAND_UP,
             .duration = 1.5 * s,
             .comment = "ich stehe erst mal auf",
             .priority = command.priority},
            input == CActionPlanner::Input::Stream ? CActionPlanner::Input::StandUpForStream : input);
    }

    auto request = MovementRequest();
    request.type = command.type;
    request.duration_s = command.duration;
    if (command.direction.has_value()) {
        request.direction = command.direction.value();
    }
    request.name = magic_enum::enum_name(request.type);
    request.body_pose = command.body_pose;
    auto moveRequest = std::make_shared<RequestMovementType>();
    moveRequest->movementRequest = request;
    request_v.push_back(moveRequest);
    if (command.velocity.has_value()) {
        auto velocityRequest = std::make_shared<RequestVelocity>();
        velocityRequest->velocity = command.velocity.value();
        request_v.push_back(velocityRequest);
    }
    actionPlanner_->request(request_v, command.priority, 0, input);

    if (isLocomotion(command.type) ||
        (command.type == MovementRequest::CONTINUOUS_POSE && command.duration <= 0.0 * s)) {
        movement_deadline_.reset();
        return;
    }
    movement_deadline_ = MovementDeadline{
        std::chrono::steady_clock::now() +
            std::chrono::duration<double>(std::max(0.0 * s, command.duration).numerical_value_in(s)),
        command.type};
}

void CCoordinator::requestTellSupplyVoltage(Prio prio) {
    auto text = std::format("Die Versorgungsspannung ist aktuell {:.1f} Volt",
                            errorManagement_->getFilteredSupplyVoltage().numerical_value_in(V));
    auto request = std::make_shared<RequestTalking>();
    request->text = text;
    submitRequest(request, prio);
}

void CCoordinator::requestTellServoVoltage(Prio prio) {
    auto text = std::format("Die Servo Spannung ist aktuell {:.1f} Volt",
                            errorManagement_->getFilteredServoVoltage().numerical_value_in(V));
    auto request = std::make_shared<RequestTalking>();
    request->text = text;
    submitRequest(request, prio);
}

void CCoordinator::requestTellServoTemperature(Prio prio) {
    auto text = std::format("Die Servo Temperatur ist aktuell {:.0f} Grad",
                            units::inCelsius(errorManagement_->getFilteredServoTemperature()));
    auto request = std::make_shared<RequestTalking>();
    request->text = text;
    submitRequest(request, prio);
}

// ----------------------------------------------------------------------------
//  update
// ---------------------------------------------------------------------------
void CCoordinator::update() {
    if (source_ != Source::None && std::chrono::steady_clock::now() >= input_deadline_) stopInput(source_);
    if (androidDeadline_ && std::chrono::steady_clock::now() >= *androidDeadline_) stopAndroid();
    if (movement_deadline_ && std::chrono::steady_clock::now() >= movement_deadline_->time) {
        if (actualMovementType_ == movement_deadline_->movement_type) {
            actualMovementType_ = MovementRequest::NO_REQUEST;
        }
        movement_deadline_.reset();
    }
    if (kActivateMovementWaiting_ && actualMovementType_ == MovementRequest::NO_REQUEST) {
        if (!timerNoRequest_->isRunning()) {
            timerNoRequest_->start();
        }

        // If no request is received for 30 seconds, we request a default move
        if (timerNoRequest_->haveSecondsElapsed(30.0)) {
            if (movement_deadline_) {
                RCLCPP_WARN_STREAM(node_->get_logger(),
                                   "No request received for 30 seconds, but movement request is locked");
                return;
            }
            RCLCPP_INFO_STREAM(node_->get_logger(), "No request received for 30 seconds, requesting default");
        }

    } else {
        timerNoRequest_->stop();
    }
}

}  // namespace brain
