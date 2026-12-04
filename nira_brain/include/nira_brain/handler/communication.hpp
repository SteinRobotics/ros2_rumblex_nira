/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#pragma once

#include <chrono>
#include <optional>

#include "ihandler.hpp"
#include "nira_interfaces/msg/communication_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "requester/irequester.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace brain {

class CCommunication : public IHandler {
   public:
    CCommunication(std::shared_ptr<rclcpp::Node> node);
    virtual ~CCommunication() = default;

    void onCommunicationStatus(const nira_interfaces::msg::CommunicationStatus& msg);

    void update() override;
    void cancel() override;

    void run(std::shared_ptr<RequestListening> request);
    void run(std::shared_ptr<RequestTalking> request);
    void run(std::shared_ptr<RequestObservation> request);
    void run(std::shared_ptr<RequestChat> request);
    void run(std::shared_ptr<RequestMusic> request);

   private:
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pubTalking;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pubChat;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr m_pubListening;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pubMusic;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_background_music_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_background_music_fade_;
    rclcpp::Subscription<nira_interfaces::msg::CommunicationStatus>::SharedPtr m_subStatus;

    nira_interfaces::msg::CommunicationStatus m_communication = nira_interfaces::msg::CommunicationStatus();

    static constexpr std::chrono::seconds kTimeout{5};
    std::chrono::steady_clock::time_point request_time_{};
    bool awaiting_status_ = false;
    using SnapshotClient = rclcpp::Client<std_srvs::srv::Trigger>;
    SnapshotClient::SharedPtr snapshot_client_;
    std::optional<SnapshotClient::FutureAndRequestId> snapshot_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
    std::chrono::steady_clock::time_point scan_received_{};
    std::string describeLeft() const;
    void speak(std::string text);
    bool background_music_ = false;
};

}  // namespace brain
