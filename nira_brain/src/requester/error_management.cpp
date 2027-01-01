/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#include "requester/error_management.hpp"

#include <cmath>
#include <format>

using namespace nira_interfaces::msg;

namespace brain {

using namespace mp_units;
using namespace mp_units::si::unit_symbols;

CErrorManagement::Parameters CErrorManagement::Parameters::declare(std::shared_ptr<rclcpp::Node> node) {
    Parameters params;
    params.supply.nominal = node->declare_parameter<double>("supply_voltage") * V;
    params.supply.low = node->declare_parameter<double>("supply_voltage_low") * V;
    params.supply.critical_low = node->declare_parameter<double>("supply_voltage_critical_low") * V;
    params.servo.nominal = node->declare_parameter<double>("servo_voltage") * V;
    params.servo.low = node->declare_parameter<double>("servo_voltage_low") * V;
    params.servo.critical_low = node->declare_parameter<double>("servo_voltage_critical_low") * V;

    params.servo_temperature.high = units::celsius(node->declare_parameter<double>("servo_temperature_high"));
    params.servo_temperature.critical_high =
        units::celsius(node->declare_parameter<double>("servo_temperature_critical_high"));

    return params;
}

CErrorManagement::CErrorManagement(std::shared_ptr<rclcpp::Node> node) : node_(node) {
    parameters_ = Parameters::declare(node_);
    supply_voltage_filtered_ = parameters_.supply.nominal;
    servo_voltage_filtered_ = parameters_.servo.nominal;
}

CErrorManagement::Health CErrorManagement::health(Clock::time_point now) const {
    const auto fresh = [now](const std::optional<Reading>& reading) -> std::optional<double> {
        if (!reading || now - reading->received >= std::chrono::seconds(10)) return std::nullopt;
        return reading->value;
    };
    return {fresh(battery_voltage_), fresh(servo_temperature_)};
}

std::optional<CErrorManagement::Reaction> CErrorManagement::observeSupply(float voltage,
                                                                          Clock::time_point now) {
    if (!std::isfinite(voltage)) return std::nullopt;
    battery_voltage_ = Reading{voltage, now};
    const auto status = filterSupplyVoltage(static_cast<double>(voltage) * V);
    // Rate-limit duplicates independently so a warning never masks a shutdown.
    if (status == EError::VoltageCriticalLow && now >= next_shutdown_) {
        next_shutdown_ = now + std::chrono::seconds(10);
        RCLCPP_ERROR(node_->get_logger(), "Critical supply voltage, requesting shutdown");
        return Reaction{Response::Shutdown, "Versorgungsspannung extrem niedrig, schalte ab"};
    }
    if (status == EError::VoltageLow && now >= next_warning_) {
        next_warning_ = now + std::chrono::seconds(10);
        RCLCPP_WARN(node_->get_logger(), "Low supply voltage");
        return Reaction{Response::Warn, "Versorgungsspannung ist zu niedrig"};
    }
    return std::nullopt;
}

std::optional<CErrorManagement::Reaction> CErrorManagement::observeServo(const ServoStatus& msg,
                                                                         Clock::time_point now) {
    if (!msg.servo_max_temperature.empty() && std::isfinite(msg.max_temperature))
        servo_temperature_ = Reading{msg.max_temperature, now};
    const auto error = getErrorServo(msg);
    if (error == EError::None) return std::nullopt;
    if (error == EError::VoltageCriticalLow)
        return Reaction{Response::DisableServosImmediately, "Servo Spannung ist zu niedrig"};
    return Reaction{Response::DisableServos, "Servo Fehler " + getErrorName(error)};
}

EError CErrorManagement::getErrorServo(const ServoStatus& msg) {
    EError error = getStatusServoTemperature(msg);
    if (error != EError::None) {
        return error;
    }
    error = filterServoVoltage(msg);
    if (error != EError::None) {
        return error;
    }
    return EError::None;
}

// private methods:
EError CErrorManagement::getStatusServoTemperature(const ServoStatus& msg) {
    if (!std::isfinite(msg.max_temperature)) return EError::None;
    const auto temperature = units::celsius(msg.max_temperature);
    servo_temperature_filtered_ += 0.2 * (temperature - servo_temperature_filtered_);
    if (temperature > parameters_.servo_temperature.critical_high) {
        RCLCPP_ERROR_STREAM(node_->get_logger(), "Servo temperature of "
                                                     << msg.servo_max_temperature << " is critical: "
                                                     << std::format("{:.0f}", msg.max_temperature) << "°C");

        return EError::TemperatureCriticalHigh;
    }
    if (temperature > parameters_.servo_temperature.high) {
        RCLCPP_WARN_STREAM(node_->get_logger(), "Servo temperature of "
                                                    << msg.servo_max_temperature << " is high: "
                                                    << std::format("{:.0f}", msg.max_temperature) << "°C");
        return EError::TemperatureHigh;
    }
    return EError::None;
}

units::Voltage CErrorManagement::getFilteredSupplyVoltage() {
    return supply_voltage_filtered_;
}

units::Voltage CErrorManagement::getFilteredServoVoltage() {
    return servo_voltage_filtered_;
}

units::Temperature CErrorManagement::getFilteredServoTemperature() {
    return servo_temperature_filtered_;
}

EError CErrorManagement::getStatusVoltage(units::Voltage voltage,
                                          const Parameters::VoltageGroup& thresholds) {
    if (voltage < thresholds.critical_low) {
        return EError::VoltageCriticalLow;
    }
    if (voltage < thresholds.low) {
        return EError::VoltageLow;
    }
    return EError::None;
}

EError CErrorManagement::filterSupplyVoltage(units::Voltage voltage) {
    supply_voltage_filtered_ = utils::lowPassFilter(supply_voltage_filtered_, voltage, 0.2);
    return getStatusVoltage(supply_voltage_filtered_, parameters_.supply);
}

EError CErrorManagement::filterServoVoltage(const ServoStatus& msg) {
    if (!std::isfinite(msg.max_voltage)) return EError::None;
    servo_voltage_filtered_ =
        utils::lowPassFilter(servo_voltage_filtered_, static_cast<double>(msg.max_voltage) * V, 0.2);
    return getStatusVoltage(servo_voltage_filtered_, parameters_.servo);
}

}  // namespace brain
