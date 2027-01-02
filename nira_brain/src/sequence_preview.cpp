#include <iostream>

#include "handler/movement.hpp"
#include "parser/sequence_parser.hpp"

// One local child per take. Only movement requests are dispatched. No command
// subscriber, catalog reload, system requests or communication side effects.
int main(int argc, char** argv) {
    if (argc < 3) return 2;
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "cmd_movement:=/sequence_studio/cmd_movement", "-r",
                       "body_pose_actual:=/sequence_studio/body_pose_actual", "-r",
                       "movement_velocity:=/sequence_studio/movement_velocity", "-r",
                       "movement_name:=/sequence_studio/movement_name"});
    auto node = rclcpp::Node::make_shared("node_brain", options);
    brain::CSequenceParser parser(node);
    if (!parser.parseFile(argv[1]) || parser.getSequences().size() != 1) return 2;
    const auto& groups = parser.getSequences().front().actionGroups;
    if (std::to_string(groups.size()) != argv[2]) return 3;
    brain::CMovement movement(node);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    rclcpp::WallRate rate(50);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
    size_t index = 0;
    while (rclcpp::ok()) {
        executor.spin_some();
        movement.update();
        if (movement.takeSequenceAbort()) return 4;
        if (!movement.initializedForPreview() || !node->count_subscribers("/sequence_studio/cmd_movement")) {
            if (index || std::chrono::steady_clock::now() > deadline) return 5;
        } else if (movement.requestFinished()) {
            if (index == groups.size()) break;
            std::cout << "STEP " << index << std::endl;
            for (const auto& request : groups.at(index++)) {
                if (auto gait = std::dynamic_pointer_cast<brain::RequestMovementType>(request))
                    movement.run(gait);
                else if (auto velocity = std::dynamic_pointer_cast<brain::RequestVelocity>(request))
                    movement.run(velocity);
            }
        }
        rate.sleep();
    }
    rclcpp::shutdown();
    return 0;
}
