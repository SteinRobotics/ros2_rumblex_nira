/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#pragma once

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"
//
#include "movement_request.hpp"
#include "nira_interfaces/msg/joystick_request.hpp"
#include "nira_interfaces/msg/servo_status.hpp"
//
#include <array>
#include <chrono>
#include <nira_utils/simpletimer.hpp>
#include <optional>

#include "action/action_planner.hpp"
#include "parser/sequence_parser.hpp"
#include "requester/error_management.hpp"
#include "requester/motion_controller.hpp"
#include "requester/text_interpreter.hpp"

namespace brain {

using namespace mp_units;
using namespace mp_units::si::unit_symbols;
using mp_units::angular::unit_symbols::rad;

class CCoordinator {
   public:
    CCoordinator(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<CActionPlanner> jobHandler);
    virtual ~CCoordinator() = default;

    void update();
    void androidInput(const std::string& data);
    std::string androidState() const;

    void joystickRequestReceived(const nira_interfaces::msg::JoystickRequest& msg);
    void sequenceRequested(const std::string& name);
    void cmdVelReceived(const geometry_msgs::msg::Twist& msg);
    enum class VoiceDispatch { Ignored, Submitted, Unavailable, Unsupported };
    VoiceDispatch speechRecognized(std::string_view text);
    void supplyVoltageReceived(float voltage);
    void servoStatusReceived(const nira_interfaces::msg::ServoStatus& msg);
    void movementTypeActualReceived(const brain::MovementRequest& msg);

   private:
    friend class CoordinatorTestAccess;

    using Source = MotionController::Source;
    MotionController motion_;
    void applyMotion(const MotionController::Decision& decision);
    void stopAndroid();
    std::optional<std::chrono::steady_clock::time_point> androidDeadline_;
    std::chrono::steady_clock::time_point lastAndroidPoll_{};
    bool androidFace_ = false, androidLevel_ = false;
    void loadSequences();
    void executeSequence(const Sequence& sequence, Prio prio = Prio::High);
    void submitRequest(std::shared_ptr<RequestBase> request, Prio prio);

    struct ErrorReaction {
        bool turn_off_servo_relay = false;
        bool shutdown = false;
        Prio priority = Prio::Normal;
    };

    void submitRequestMove(const MovementCommand& command,
                           CActionPlanner::Input input = CActionPlanner::Input::Action);
    void requestShutdown(Prio prio);
    void requestReactionOnError(std::string text, const ErrorReaction& reaction);

    void requestTellSupplyVoltage(Prio prio = Prio::Normal);
    void requestTellServoVoltage(Prio prio = Prio::Normal);
    void requestTellServoTemperature(Prio prio = Prio::Normal);
    void requestMusikOn(Prio prio = Prio::Normal);
    void requestMusikOff(Prio prio = Prio::Normal);
    void cycleGaitMode();

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<CActionPlanner> actionPlanner_;
    std::shared_ptr<CErrorManagement> errorManagement_;
    std::optional<CTextInterpreter> textInterpreter_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cameraCapture_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr lidarStart_, lidarStop_;
    std::shared_ptr<CSequenceParser> sequenceParser_;
    std::shared_ptr<utils::CSimpleTimer> timerErrorRequest_;
    std::shared_ptr<utils::CSimpleTimer> timerNoRequest_;
    struct MovementDeadline {
        std::chrono::time_point<std::chrono::steady_clock, std::chrono::duration<double>> time;
        MovementRequest::Type movement_type;
    };
    std::optional<MovementDeadline> movement_deadline_;

    MovementRequest::Type actualMovementType_ = brain::MovementRequest::NO_REQUEST;
    struct Reading {
        double value;
        std::chrono::steady_clock::time_point received;
    };
    std::optional<Reading> battery_voltage_, servo_temperature_;
    bool isStanding_ = false;
    bool isServoRelayOn_ = true;

    bool kActivateMovementWaiting_ = false;
};

}  // namespace brain
