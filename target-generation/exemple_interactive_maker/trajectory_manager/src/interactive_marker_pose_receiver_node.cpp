#include <chrono>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "interactive_marker_trajectory_receiver.hpp"

namespace {

void logCurrentPose(
    const rclcpp::Node::SharedPtr& node,
    trajectory_management::InteractiveMarkerTrajectoryReceiver& receiver) {
    const auto pose = receiver.getCurrentPose();
    const Eigen::Quaterniond orientation(pose.linear());

    RCLCPP_INFO(
        node->get_logger(),
        "Received pose from %s: position=(%.3f, %.3f, %.3f), "
        "orientation=(x=%.3f, y=%.3f, z=%.3f, w=%.3f)",
        receiver.getFeedbackTopic().c_str(),
        pose.translation().x(),
        pose.translation().y(),
        pose.translation().z(),
        orientation.x(),
        orientation.y(),
        orientation.z(),
        orientation.w());
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<rclcpp::Node>("interactive_marker_pose_receiver_node");

    const auto feedback_topic =
        node->declare_parameter<std::string>(
            "feedback_topic",
            "/interactive_markers/feedback");
    const auto source_name =
        node->declare_parameter<std::string>(
            "source_name",
            "interactive_marker");
    const auto print_period_ms =
        node->declare_parameter<int>("print_period_ms", 500);

    auto receiver =
        std::make_shared<trajectory_management::InteractiveMarkerTrajectoryReceiver>(
            node,
            feedback_topic,
            source_name);

    RCLCPP_INFO(
        node->get_logger(),
        "TrajectoryManager registered '%s' on '%s'",
        source_name.c_str(),
        feedback_topic.c_str());

    auto timer = node->create_wall_timer(
        std::chrono::milliseconds(print_period_ms),
        [node, receiver]() {
            logCurrentPose(node, *receiver);
        });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
