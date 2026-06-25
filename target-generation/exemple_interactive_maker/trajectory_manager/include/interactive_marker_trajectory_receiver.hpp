#pragma once

#include <memory>
#include <string>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include "trajectory_manager.hpp"

namespace trajectory_management {

class InteractiveMarkerTrajectoryReceiver {
public:
    InteractiveMarkerTrajectoryReceiver(
        std::shared_ptr<rclcpp::Node> node,
        const std::string& feedback_topic = "/interactive_markers/feedback",
        const std::string& source_name = "interactive_marker")
        : node_(std::move(node)),
          feedback_topic_(feedback_topic),
          source_name_(source_name),
          trajectory_manager_(node_) {
        trajectory_manager_.registerInteractiveMarkerSource(
            source_name_,
            feedback_topic_,
            node_);
        trajectory_manager_.setActiveSource(source_name_);
    }

    Eigen::Affine3d getCurrentPose() {
        return trajectory_manager_.getNextCartesianPose();
    }

    const std::string& getFeedbackTopic() const {
        return feedback_topic_;
    }

    const std::string& getSourceName() const {
        return source_name_;
    }

private:
    std::shared_ptr<rclcpp::Node> node_;
    std::string feedback_topic_;
    std::string source_name_;
    TrajectoryManager trajectory_manager_;
};

}  // namespace trajectory_management
