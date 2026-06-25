#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>

#include "interactive_marker_trajectory_receiver.hpp"

namespace {

void spinFor(
    const std::shared_ptr<rclcpp::Node>& node,
    std::chrono::milliseconds duration) {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < duration) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

}  // namespace

TEST(InteractiveMarkerTrajectoryReceiver, ReturnsLatestInteractiveMarkerPose) {
    auto node =
        std::make_shared<rclcpp::Node>("interactive_marker_receiver_test");
    trajectory_management::InteractiveMarkerTrajectoryReceiver receiver(
        node,
        "/interactive_markers/feedback");

    auto publisher =
        node->create_publisher<visualization_msgs::msg::InteractiveMarkerFeedback>(
            "/interactive_markers/feedback",
            10);

    visualization_msgs::msg::InteractiveMarkerFeedback feedback;
    feedback.event_type =
        visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE;
    feedback.pose.position.x = 0.4;
    feedback.pose.position.y = -0.2;
    feedback.pose.position.z = 0.7;
    feedback.pose.orientation.w = 1.0;

    for (int i = 0; i < 10; ++i) {
        publisher->publish(feedback);
        spinFor(node, std::chrono::milliseconds(20));
    }

    const auto pose = receiver.getCurrentPose();
    EXPECT_NEAR(pose.translation().x(), 0.4, 1e-9);
    EXPECT_NEAR(pose.translation().y(), -0.2, 1e-9);
    EXPECT_NEAR(pose.translation().z(), 0.7, 1e-9);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
