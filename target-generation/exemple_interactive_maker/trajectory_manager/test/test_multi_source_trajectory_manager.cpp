#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>

#include "multi_source_trajectory_manager.hpp"
#include "trajectory_manager_msgs/srv/switch_input_source.hpp"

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

bool switchSource(
    const std::shared_ptr<rclcpp::Node>& node,
    const std::string& source_name) {
    auto client =
        node->create_client<trajectory_manager_msgs::srv::SwitchInputSource>(
            "/switch_input_source");

    const auto service_ready = client->wait_for_service(std::chrono::seconds(1));
    if (!service_ready) {
        return false;
    }

    auto request =
        std::make_shared<trajectory_manager_msgs::srv::SwitchInputSource::Request>();
    request->source_name = source_name;

    auto future = client->async_send_request(request);
    const auto result =
        rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(1));
    return result == rclcpp::FutureReturnCode::SUCCESS && future.get()->success;
}

}  // namespace

TEST(MultiSourceTrajectoryManager, PublishesInteractiveMarkerPoseAndRejectsRemovedDemoSource) {
    auto node = std::make_shared<rclcpp::Node>("multi_source_manager_test");
    trajectory_management::MultiSourceTrajectoryManager manager(
        node,
        trajectory_management::MultiSourceTrajectoryManagerConfig{});

    geometry_msgs::msg::PoseStamped latest_pose;
    std_msgs::msg::String latest_source;
    auto active_pose_sub =
        node->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/trajectory_manager/active_pose",
            10,
            [&latest_pose](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                latest_pose = *msg;
            });
    auto active_source_sub =
        node->create_subscription<std_msgs::msg::String>(
            "/trajectory_manager/active_source",
            10,
            [&latest_source](const std_msgs::msg::String::SharedPtr msg) {
                latest_source = *msg;
            });

    auto interactive_marker_pub =
        node->create_publisher<visualization_msgs::msg::InteractiveMarkerFeedback>(
            "/interactive_markers/feedback",
            10);

    EXPECT_FALSE(switchSource(node, "pose_stamped_demo"));

    visualization_msgs::msg::InteractiveMarkerFeedback feedback;
    feedback.event_type = visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE;
    feedback.pose.position.x = -1.0;
    feedback.pose.position.y = -2.0;
    feedback.pose.position.z = -3.0;
    feedback.pose.orientation.w = 1.0;

    for (int i = 0; i < 10; ++i) {
        interactive_marker_pub->publish(feedback);
        spinFor(node, std::chrono::milliseconds(20));
    }

    ASSERT_TRUE(switchSource(node, "interactive_marker"));
    manager.publishActiveState();
    spinFor(node, std::chrono::milliseconds(100));

    EXPECT_EQ(latest_source.data, "interactive_marker");
    EXPECT_NEAR(latest_pose.pose.position.x, -1.0, 1e-9);
    EXPECT_NEAR(latest_pose.pose.position.y, -2.0, 1e-9);
    EXPECT_NEAR(latest_pose.pose.position.z, -3.0, 1e-9);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
