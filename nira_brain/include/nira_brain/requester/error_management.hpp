/*******************************************************************************
 * Copyright (c) 2023 Christian Stein
 ******************************************************************************/

#pragma once

#include <chrono>
#include <magic_enum/magic_enum.hpp>
#include <optional>

#include "nira_interfaces/msg/servo_status.hpp"
#include "nira_utils/filters.hpp"
#include "nira_utils/units.hpp"
#include "rclcpp/rclcpp.hpp"

namespace brain {

using namespace mp_units;
using namespace mp_units::si::unit_symbols;
namespace units = nira_geometry::units;

enum class EError {
    None = 0,
    VoltageLow = 1,
    VoltageCriticalLow = 2,
    VoltageHigh = 3,
    TemperatureHigh = 4,
    TemperatureCriticalHigh = 5,
};

class CErrorManagement {
   public:
    CErrorManagement(std::shared_ptr<rclcpp::Node> node);
    virtual ~CErrorManagement() = default;

    using Clock = std::chrono::steady_clock;
    enum class Response { Warn, DisableServos, DisableServosImmediately, Shutdown };
    struct Reaction {
        Response response;
        std::string message;
    };
    struct Health {
        std::optional<double> voltage;
        std::optional<double> temperature;
    };
    std::optional<Reaction> observeSupply(float voltage, Clock::time_point now = Clock::now());
    std::optional<Reaction> observeServo(const nira_interfaces::msg::ServoStatus& msg,
                                         Clock::time_point now = Clock::now());
    Health health(Clock::time_point now = Clock::now()) const;

    EError getErrorServo(const nira_interfaces::msg::ServoStatus& msg);
    EError filterSupplyVoltage(units::Voltage voltage);
    std::string getErrorName(EError error) {
        return std::string(magic_enum::enum_name(error));
    }
    units::Voltage getFilteredSupplyVoltage();
    units::Voltage getFilteredServoVoltage();
    units::Temperature getFilteredServoTemperature();

   private:
    friend class CoordinatorTestAccess;
    struct Reading {
        double value;
        Clock::time_point received;
    };
    std::optional<Reading> battery_voltage_, servo_temperature_;
    Clock::time_point next_warning_{}, next_shutdown_{};
    struct Parameters {
        struct VoltageGroup {
            units::Voltage nominal = 0.0 * V;
            units::Voltage low = 0.0 * V;
            units::Voltage critical_low = 0.0 * V;
        };

        struct TemperatureGroup {
            units::Temperature high = units::celsius(0.0);
            units::Temperature critical_high = units::celsius(0.0);
        };

        VoltageGroup supply;
        VoltageGroup servo;
        TemperatureGroup servo_temperature;

        static Parameters declare(std::shared_ptr<rclcpp::Node> node);
    };

    EError filterServoVoltage(const nira_interfaces::msg::ServoStatus& msg);
    EError getStatusServoTemperature(const nira_interfaces::msg::ServoStatus& msg);
    EError getStatusVoltage(units::Voltage voltage, const Parameters::VoltageGroup& thresholds);

    std::shared_ptr<rclcpp::Node> node_;
    Parameters parameters_;
    units::Voltage supply_voltage_filtered_ = 0.0 * V;
    units::Voltage servo_voltage_filtered_ = 0.0 * V;
    units::Temperature servo_temperature_filtered_ = units::celsius(0.0);
};

}  // namespace brain
