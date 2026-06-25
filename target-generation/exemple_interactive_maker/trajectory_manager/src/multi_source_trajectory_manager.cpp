#include "multi_source_trajectory_manager.hpp"

#include <stdexcept>

#include <Eigen/Geometry>

namespace trajectory_management {

namespace {

geometry_msgs::msg::Pose eigenToPose(const Eigen::Affine3d& eigen_pose) {
    geometry_msgs::msg::Pose pose;
    const Eigen::Quaterniond orientation(eigen_pose.linear());

    pose.position.x = eigen_pose.translation().x();
    pose.position.y = eigen_pose.translation().y();
    pose.position.z = eigen_pose.translation().z();
    pose.orientation.x = orientation.x();
    pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z();
    pose.orientation.w = orientation.w();

    return pose;
}

}  // namespace

MultiSourceTrajectoryManager::MultiSourceTrajectoryManager(
    std::shared_ptr<rclcpp::Node> node,
    const MultiSourceTrajectoryManagerConfig& config)
    : node_(std::move(node)),
      config_(config),
      trajectory_manager_(node_) {
    if (!node_) {
        throw std::invalid_argument("MultiSourceTrajectoryManager requires a valid ROS node");
    }

    trajectory_manager_.registerInteractiveMarkerSource(
        config_.interactive_marker_source_name,
        config_.interactive_marker_feedback_topic,
        node_);

    // Future standardized PoseStamped sources. Once each adapter node publishes
    // geometry_msgs/msg/PoseStamped, uncomment the matching registration.
    //
    // trajectory_manager_.registerPoseStampedSource(
    //     "optitrack",
    //     "/trajectory_sources/optitrack/pose",
    //     node_);
    // trajectory_manager_.registerPoseStampedSource(
    //     "omega",
    //     "/trajectory_sources/omega/pose",
    //     node_);
    // trajectory_manager_.registerPoseStampedSource(
    //     "zed_camera",
    //     "/trajectory_sources/zed_camera/pose",
    //     node_);
    // trajectory_manager_.registerPoseStampedSource(
    //     "megapose",
    //     "/trajectory_sources/megapose/pose",
    //     node_);
    // trajectory_manager_.registerPoseStampedSource(
    //     "joycon",
    //     "/trajectory_sources/joycon/pose",
    //     node_);

    trajectory_manager_.setActiveSource(config_.interactive_marker_source_name);

    active_pose_publisher_ =
        node_->create_publisher<geometry_msgs::msg::PoseStamped>(
            config_.active_pose_topic,
            10);
    active_source_publisher_ =
        node_->create_publisher<std_msgs::msg::String>(
            config_.active_source_topic,
            10);

    if (config_.start_timer) {
        publish_timer_ = node_->create_wall_timer(
            config_.publish_period,
            [this]() {
                publishActiveState();
            });
    }

    RCLCPP_INFO(
        node_->get_logger(),
        "Registered source: '%s' on '%s'",
        config_.interactive_marker_source_name.c_str(),
        config_.interactive_marker_feedback_topic.c_str());
    RCLCPP_INFO(
        node_->get_logger(),
        "Publishing active source pose on '%s' and active source name on '%s'",
        config_.active_pose_topic.c_str(),
        config_.active_source_topic.c_str());
}

void MultiSourceTrajectoryManager::publishActiveState() {
    active_pose_publisher_->publish(makeActivePoseMessage());

    std_msgs::msg::String source_msg;
    source_msg.data = trajectory_manager_.getActiveSourceName();
    active_source_publisher_->publish(source_msg);
}

const MultiSourceTrajectoryManagerConfig& MultiSourceTrajectoryManager::getConfig() const {
    return config_;
}

std::string MultiSourceTrajectoryManager::getActiveSourceName() const {
    return trajectory_manager_.getActiveSourceName();
}

geometry_msgs::msg::PoseStamped MultiSourceTrajectoryManager::makeActivePoseMessage() {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = config_.output_frame_id;
    msg.pose = eigenToPose(trajectory_manager_.getNextCartesianPose());
    return msg;
}

}  // namespace trajectory_management
