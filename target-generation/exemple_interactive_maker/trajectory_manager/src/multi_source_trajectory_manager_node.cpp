#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "multi_source_trajectory_manager.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("multi_source_trajectory_manager");

    trajectory_management::MultiSourceTrajectoryManagerConfig config;
    config.interactive_marker_feedback_topic =
        node->declare_parameter<std::string>(
            "interactive_marker_feedback_topic",
            config.interactive_marker_feedback_topic);
    config.active_pose_topic =
        node->declare_parameter<std::string>(
            "active_pose_topic",
            config.active_pose_topic);
    config.active_source_topic =
        node->declare_parameter<std::string>(
            "active_source_topic",
            config.active_source_topic);
    config.output_frame_id =
        node->declare_parameter<std::string>(
            "output_frame_id",
            config.output_frame_id);
    const auto publish_period_ms =
        node->declare_parameter<int>("publish_period_ms", 20);
    config.publish_period = std::chrono::milliseconds(publish_period_ms);
    config.start_timer = true;

    auto manager =
        std::make_shared<trajectory_management::MultiSourceTrajectoryManager>(
            node,
            config);

    RCLCPP_INFO(
        node->get_logger(),
        "Use /switch_input_source to choose the active source. Current source: 'interactive_marker'");

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
