#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "trajectory_manager.hpp"

namespace trajectory_management {

struct MultiSourceTrajectoryManagerConfig {
    std::string interactive_marker_source_name = "interactive_marker";
    std::string interactive_marker_feedback_topic = "/interactive_markers/feedback";
    std::string active_pose_topic = "/trajectory_manager/active_pose";
    std::string active_source_topic = "/trajectory_manager/active_source";
    std::string output_frame_id = "map";
    std::chrono::milliseconds publish_period{20};
    bool start_timer = false;
};

class MultiSourceTrajectoryManager {
public:
    MultiSourceTrajectoryManager(
        std::shared_ptr<rclcpp::Node> node,
        const MultiSourceTrajectoryManagerConfig& config);

    void publishActiveState();

    const MultiSourceTrajectoryManagerConfig& getConfig() const;
    std::string getActiveSourceName() const;

private:
    geometry_msgs::msg::PoseStamped makeActivePoseMessage();

    std::shared_ptr<rclcpp::Node> node_;
    MultiSourceTrajectoryManagerConfig config_;
    TrajectoryManager trajectory_manager_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr active_pose_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr active_source_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace trajectory_management
