/*******************************************************************************
 * Copyright (c) 2021 Christian Stein
 ******************************************************************************/

#include "action/action_planner.hpp"

#include <utility>

namespace brain {
CActionPlanner::CActionPlanner(std::shared_ptr<rclcpp::Node> node) : node_(node) {
    handler_system_ = std::make_shared<CSystem>(node);
    handler_communication_ = std::make_shared<CCommunication>(node);
    handler_movement_ = std::make_shared<CMovement>(node);

    handlers_.push_back(handler_system_);
    handlers_.push_back(handler_communication_);
    handlers_.push_back(handler_movement_);
}

void CActionPlanner::request(std::vector<std::shared_ptr<RequestBase>> input, Prio prio, InvocationId id,
                             Input kind) {
    RequestGroup requests(input, id);
    requests.input = kind;
    if (kind == Input::Stream) {
        if (active_prio_ == Prio::Highest || !requests_highest_prio_.empty()) return;
        // A setpoint may change while a sequence runs. Never append it to the action queues.
        pending_stream_ = StreamTarget{std::move(requests), prio};
        return;
    }
    // Priority handling:
    // - Highest: Interrupts everything, clears all queues, cancels running requests, and executes immediately.
    // - High: If a Highest-priority request is active, ignore. If High is active, queue. If Normal is active, cancel all normal requests and execute High.
    // - Normal: If Highest is active, ignore. Otherwise, queue.
    // - Background: Only queued if nothing else is running.

    switch (prio) {
        case Prio::Highest:
            // Clear all other queues and background, cancel running request, and push to highest-priority queue
            pending_stream_.reset();
            requests_high_prio_.clear();
            requests_normal_prio_.clear();
            request_background_.clear();
            cancelRunningRequest();
            requests_highest_prio_.push_back(requests);
            break;

        case Prio::High:
            // If a Highest-priority request is active, ignore this one
            if (active_prio_ == Prio::Highest) break;
            // If a High-priority request is active, queue this one
            if (active_prio_ == Prio::High) {
                requests_high_prio_.push_back(requests);
                break;
            }
            // If a Normal-priority request is active, cancel all normal requests and execute this High-priority request
            if (active_prio_ == Prio::Normal) {
                requests_normal_prio_.clear();
            }
            cancelRunningRequest();
            requests_high_prio_.push_back(requests);
            break;

        case Prio::Normal:
            // If a Highest-priority request is active, ignore this one
            if (active_prio_ == Prio::Highest) break;
            // Otherwise, queue this normal-priority request
            requests_normal_prio_.push_back(requests);
            break;

        case Prio::Background:
            // If a Highest-priority request is active, ignore this one
            if (active_prio_ == Prio::Highest) break;
            // Set as background request (executed when nothing else is running)
            request_background_ = requests;
            break;

        default:
            RCLCPP_ERROR_STREAM(node_->get_logger(), "unknown prio of the new request");
            break;
    }
}

void CActionPlanner::update() {
    bool request_group_finished = true;
    for (auto handler : handlers_) {
        handler->update();
        if (!handler->requestFinished()) {
            request_group_finished = false;
        }
    }
    if (handler_movement_->takeSequenceAbort()) abortActiveSequence();
    request_group_finished_ = request_group_finished;
    if (!request_group_finished_) {
        return;
    }
    // RCLCPP_INFO_STREAM(node_->get_logger(), "schedule new request");
    if (!requests_highest_prio_.empty()) {
        active_requests_ = requests_highest_prio_.front();
        requests_highest_prio_.pop_front();
        active_prio_ = Prio::Highest;
    } else if (!requests_high_prio_.empty()) {
        active_requests_ = requests_high_prio_.front();
        requests_high_prio_.pop_front();
        active_prio_ = Prio::High;
    } else if (pending_stream_ &&
               (pending_stream_->priority == Prio::High || requests_normal_prio_.empty())) {
        active_requests_ = std::move(pending_stream_->group);
        active_prio_ = pending_stream_->priority;
        pending_stream_.reset();
    } else if (!requests_normal_prio_.empty()) {
        active_requests_ = requests_normal_prio_.front();
        requests_normal_prio_.pop_front();
        active_prio_ = Prio::Normal;
    } else {
        active_requests_ = request_background_;
        active_prio_ = Prio::Background;
    }
    execute(active_requests_);
}

void CActionPlanner::execute(const RequestGroup& group) {
    for (const auto& request : group) {
        if (auto requestSystem = std::dynamic_pointer_cast<RequestSystem>(request)) {
            handler_system_->run(requestSystem);
        } else if (auto requestTalking = std::dynamic_pointer_cast<RequestTalking>(request)) {
            handler_communication_->run(requestTalking);
        } else if (auto observation = std::dynamic_pointer_cast<RequestObservation>(request)) {
            handler_communication_->run(observation);
        } else if (auto requestChat = std::dynamic_pointer_cast<RequestChat>(request)) {
            handler_communication_->run(requestChat);
        } else if (auto requestMusic = std::dynamic_pointer_cast<RequestMusic>(request)) {
            handler_communication_->run(requestMusic);
        } else if (auto requestListening = std::dynamic_pointer_cast<RequestListening>(request)) {
            handler_communication_->run(requestListening);
        } else if (auto requestMovementType = std::dynamic_pointer_cast<RequestMovementType>(request)) {
            // A new action must not inherit the previous stream's velocity.
            if (stream_active_ && group.input != Input::Stream)
                handler_movement_->run(std::make_shared<RequestVelocity>());
            stream_active_ = group.input == Input::Stream;
            handler_movement_->run(requestMovementType);
        } else if (auto requestMoveVelocity = std::dynamic_pointer_cast<RequestVelocity>(request)) {
            stream_active_ = group.input == Input::Stream;
            handler_movement_->run(requestMoveVelocity);
        } else {
            RCLCPP_ERROR_STREAM(node_->get_logger(),
                                "CActionPlanner: RequestType unknown: " << typeid(*request).name());
        }
        if (handler_movement_->takeSequenceAbort()) {
            abortActiveSequence();
            break;
        }
    }
}

void CActionPlanner::abortActiveSequence() {
    const auto id = active_requests_.id;
    if (id != 0) {
        const auto belongs = [id](const auto& group) { return group.id == id; };
        requests_highest_prio_.remove_if(belongs);
        requests_high_prio_.remove_if(belongs);
        requests_normal_prio_.remove_if(belongs);
        if (request_background_.id == id) request_background_.clear();
    }
    handler_system_->cancel();
    handler_communication_->cancel();
}

bool CActionPlanner::stopStream() {
    pending_stream_.reset();
    bool removed_setup = false;
    const auto streamed = [&](const RequestGroup& group) {
        if (group.input == Input::StandUpForStream) removed_setup = true;
        return group.input != Input::Action;
    };
    requests_normal_prio_.remove_if(streamed);
    requests_high_prio_.remove_if(streamed);
    if (stream_active_) {
        handler_movement_->run(std::make_shared<RequestVelocity>());
        handler_movement_->cancel();
        stream_active_ = false;
    }
    return removed_setup;
}

void CActionPlanner::stopTeleopMotion() {
    pending_stream_.reset();
    stream_active_ = false;
    // Android is the exclusive motion source. Preserve system and error requests.
    const auto motion = [](const RequestGroup& group) {
        if (group.id != 0) return true;
        for (const auto& item : group) {
            if (dynamic_cast<RequestMovementType*>(item.get()) || dynamic_cast<RequestVelocity*>(item.get()))
                return true;
        }
        return false;
    };
    requests_normal_prio_.remove_if(motion);
    requests_high_prio_.remove_if(motion);
    handler_movement_->run(std::make_shared<RequestVelocity>());
    handler_movement_->cancel();
}

void CActionPlanner::cancelRunningRequest() {
    RCLCPP_INFO_STREAM(node_->get_logger(), "CActionPlanner::cancelRunningRequest");
    for (auto handler : handlers_) {
        handler->cancel();
    }
}

bool CActionPlanner::requestGroupFinished() {
    return request_group_finished_;
}

}  // namespace brain
