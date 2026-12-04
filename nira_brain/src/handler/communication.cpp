/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#include "handler/communication.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>

using namespace std::chrono_literals;
using std::placeholders::_1;

namespace brain {

CCommunication::CCommunication(std::shared_ptr<rclcpp::Node> node) : node_(node) {
    snapshot_client_ = node_->create_client<std_srvs::srv::Trigger>("camera/snapshot");
    scan_subscription_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
            scan_ = std::move(scan);
            scan_received_ = std::chrono::steady_clock::now();
        });
    m_subStatus = node_->create_subscription<nira_interfaces::msg::CommunicationStatus>(
        "communication_status", 10, std::bind(&CCommunication::onCommunicationStatus, this, _1));

    m_pubTalking = node_->create_publisher<std_msgs::msg::String>("request_talking", 10);
    m_pubChat = node_->create_publisher<std_msgs::msg::String>("request_chat", 10);
    m_pubListening = node_->create_publisher<std_msgs::msg::Bool>("request_listening", 10);
    m_pubMusic = node_->create_publisher<std_msgs::msg::String>("request_music", 10);
    pub_background_music_ = node_->create_publisher<std_msgs::msg::String>("request_background_music", 10);
    pub_background_music_fade_ =
        node_->create_publisher<std_msgs::msg::Float32>("request_background_music_fade", 10);
}

void CCommunication::onCommunicationStatus(const nira_interfaces::msg::CommunicationStatus& msg) {
    m_communication.status = msg.status;
    if (snapshot_) return;
    awaiting_status_ = false;
    if (!requestFinished() && msg.status == nira_interfaces::msg::CommunicationStatus::OFF) {
        setRequestFinished(true);
    }
}

void CCommunication::run(std::shared_ptr<RequestListening> request) {
    RCLCPP_INFO_STREAM(node_->get_logger(), "CCommunication::run Listening |" << request->active);
    std_msgs::msg::Bool msg;
    msg.data = request->active;
    m_pubListening->publish(msg);
    setRequestFinished(false);
    request_time_ = std::chrono::steady_clock::now();
    awaiting_status_ = true;
}

void CCommunication::run(std::shared_ptr<RequestTalking> request) {
    RCLCPP_INFO_STREAM(node_->get_logger(), "CCommunication::run Talking |" << request->text.c_str());
    std_msgs::msg::String msg;
    msg.data = request->text;
    m_pubTalking->publish(msg);
    setRequestFinished(false);
    request_time_ = std::chrono::steady_clock::now();
    awaiting_status_ = true;
}

void CCommunication::run(std::shared_ptr<RequestChat> request) {
    RCLCPP_INFO_STREAM(node_->get_logger(), "CCommunication::run Chat |" << request->text.c_str());
    std_msgs::msg::String msg;
    msg.data = request->text;
    m_pubChat->publish(msg);
    setRequestFinished(false);
    request_time_ = std::chrono::steady_clock::now();
    awaiting_status_ = true;
}

void CCommunication::run(std::shared_ptr<RequestMusic> request) {
    RCLCPP_INFO_STREAM(node_->get_logger(), "CCommunication::run Music |" << request->song.c_str());
    if (request->song == "STOP" && request->fade_out_s > 0.0f) {
        std_msgs::msg::Float32 fade;
        fade.data = request->fade_out_s;
        pub_background_music_fade_->publish(fade);
        background_music_ = true;
        // Like playback, fading must not finish pending speech or block motion.
        return;
    }
    std_msgs::msg::String msg;
    msg.data = request->song;
    background_music_ = request->background && request->song != "STOP";
    // Background playback outlives this action and must not block the planner.
    // Leave any speech/listening request in the same group pending.
    if (background_music_) {
        pub_background_music_->publish(msg);
        return;
    }
    m_pubMusic->publish(msg);
    setRequestFinished(false);
    request_time_ = std::chrono::steady_clock::now();
    awaiting_status_ = true;
}

std::string CCommunication::describeLeft() const {
    if (!scan_ || std::chrono::steady_clock::now() - scan_received_ > 1s)
        return "Ich habe keinen aktuellen Laserscan.";
    if (scan_->header.stamp.sec < 0) return "Ich habe keinen aktuellen Laserscan.";
    const auto age =
        (node_->now() - rclcpp::Time(scan_->header.stamp, node_->get_clock()->get_clock_type())).seconds();
    if (age < 0 || age > 1) return "Ich habe keinen aktuellen Laserscan.";
    const std::string unknown = "Links habe ich keine zuverlässige Messung.";
    if (scan_->header.frame_id != "lidar_link" || !std::isfinite(scan_->angle_min) ||
        !std::isfinite(scan_->angle_increment) || scan_->angle_increment == 0 ||
        !(scan_->range_min >= 0 && scan_->range_max > scan_->range_min && std::isfinite(scan_->range_max)))
        return unknown;
    // The mounted lidar has zero yaw in base_link. Check 60..120 degrees to the left.
    std::array<bool, 6> covered{};
    double nearest = std::numeric_limits<double>::infinity();
    constexpr double clearance = 0.6;
    for (size_t i = 0; i < scan_->ranges.size(); ++i) {
        const double degrees =
            std::remainder(scan_->angle_min + static_cast<double>(i) * scan_->angle_increment,
                           2 * std::numbers::pi) *
            180 / std::numbers::pi;
        if (degrees < 60 || degrees >= 120) continue;
        const auto range = scan_->ranges[i];
        // Positive infinity denotes no return within the scanner's range.
        const bool beyondRange =
            range == std::numeric_limits<float>::infinity() && scan_->range_max > clearance;
        if (!beyondRange &&
            (!std::isfinite(range) || range <= 0 || range < scan_->range_min || range > scan_->range_max))
            continue;
        nearest = std::min(nearest, static_cast<double>(range));
        covered[static_cast<size_t>((degrees - 60) / 10)] = true;
    }
    if (nearest <= clearance)
        return std::format("Links ist ein Hindernis in etwa {:.0f} Zentimetern.", nearest * 100);
    if (std::ranges::all_of(covered, [](bool seen) { return seen; }))
        return "Links sind die nächsten sechzig Zentimeter frei.";
    return unknown;
}

void CCommunication::speak(std::string text) {
    auto speech = std::make_shared<RequestTalking>();
    speech->text = std::move(text);
    run(speech);
}

void CCommunication::run(std::shared_ptr<RequestObservation> request) {
    if (request->kind == RequestObservation::Kind::LeftScan) {
        speak(describeLeft());
        return;
    }
    if (!snapshot_client_->service_is_ready()) {
        speak("Die Kamera ist nicht verfügbar.");
        return;
    }
    snapshot_.emplace(
        snapshot_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()));
    request_time_ = std::chrono::steady_clock::now();
    awaiting_status_ = false;
    setRequestFinished(false);
}

void CCommunication::cancel() {
    if (snapshot_) {
        snapshot_client_->remove_pending_request(*snapshot_);
        snapshot_.reset();
        setRequestFinished(true);
    }
    if (m_communication.status == nira_interfaces::msg::CommunicationStatus::STT_OFFLINE_ACTIVE) {
        auto request = std::make_shared<RequestListening>();
        request->active = false;
        run(request);
    }
    if (!background_music_ &&
        m_communication.status == nira_interfaces::msg::CommunicationStatus::PLAYING_MUSIC) {
        auto request = std::make_shared<RequestMusic>();
        request->song = "STOP";
        run(request);
    }
}

void CCommunication::update() {
    if (snapshot_) {
        if (snapshot_->wait_for(0s) == std::future_status::ready) {
            const auto response = snapshot_->get();
            snapshot_.reset();
            RCLCPP_INFO(node_->get_logger(), "Snapshot: %s", response->message.c_str());
            speak(response->success ? "Im Kasten!" : "Ich konnte das Foto nicht speichern.");
        } else if (std::chrono::steady_clock::now() - request_time_ > kTimeout) {
            snapshot_client_->remove_pending_request(*snapshot_);
            snapshot_.reset();
            speak("Die Kamera hat nicht rechtzeitig geantwortet.");
        }
        return;
    }
    if (!requestFinished() && awaiting_status_ &&
        std::chrono::steady_clock::now() - request_time_ > kTimeout) {
        RCLCPP_WARN(node_->get_logger(), "CCommunication: no status received within timeout, marking done");
        setRequestFinished(true);
    }
}

}  // namespace brain
