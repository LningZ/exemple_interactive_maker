#include <memory>
#include <string>

#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace {

visualization_msgs::msg::Marker makeBoxMarker() {
    visualization_msgs::msg::Marker marker;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.scale.x = 0.35;
    marker.scale.y = 0.35;
    marker.scale.z = 0.35;
    marker.color.r = 0.1F;
    marker.color.g = 0.6F;
    marker.color.b = 1.0F;
    marker.color.a = 0.85F;
    return marker;
}

visualization_msgs::msg::InteractiveMarkerControl makeBoxControl() {
    visualization_msgs::msg::InteractiveMarkerControl control;
    control.name = "move_3d_body";
    control.always_visible = true;
    control.interaction_mode =
        visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D;
    control.markers.push_back(makeBoxMarker());
    return control;
}

visualization_msgs::msg::InteractiveMarkerControl makeAxisControl(
    const std::string& name,
    uint8_t interaction_mode,
    double x,
    double y,
    double z) {
    visualization_msgs::msg::InteractiveMarkerControl control;
    control.name = name;
    control.orientation.w = 1.0;
    control.orientation.x = x;
    control.orientation.y = y;
    control.orientation.z = z;
    control.interaction_mode = interaction_mode;
    return control;
}

visualization_msgs::msg::InteractiveMarker makeInteractiveMarker(
    const std::string& frame_id,
    const std::string& marker_name) {
    visualization_msgs::msg::InteractiveMarker marker;
    marker.header.frame_id = frame_id;
    marker.name = marker_name;
    marker.description = "Drag me";
    marker.scale = 1.0;
    marker.pose.orientation.w = 1.0;
    marker.controls.push_back(makeBoxControl());

    marker.controls.push_back(makeAxisControl(
        "rotate_x",
        visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS,
        1.0,
        0.0,
        0.0));
    marker.controls.push_back(makeAxisControl(
        "move_x",
        visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS,
        1.0,
        0.0,
        0.0));
    marker.controls.push_back(makeAxisControl(
        "rotate_y",
        visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS,
        0.0,
        1.0,
        0.0));
    marker.controls.push_back(makeAxisControl(
        "move_y",
        visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS,
        0.0,
        1.0,
        0.0));
    marker.controls.push_back(makeAxisControl(
        "rotate_z",
        visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS,
        0.0,
        0.0,
        1.0));
    marker.controls.push_back(makeAxisControl(
        "move_z",
        visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS,
        0.0,
        0.0,
        1.0));

    return marker;
}

void logFeedback(
    const rclcpp::Logger& logger,
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback) {
    if (feedback->event_type !=
        visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
        return;
    }

    RCLCPP_INFO(
        logger,
        "Published marker feedback pose: position=(%.3f, %.3f, %.3f), "
        "orientation=(x=%.3f, y=%.3f, z=%.3f, w=%.3f)",
        feedback->pose.position.x,
        feedback->pose.position.y,
        feedback->pose.position.z,
        feedback->pose.orientation.x,
        feedback->pose.orientation.y,
        feedback->pose.orientation.z,
        feedback->pose.orientation.w);
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<rclcpp::Node>("interactive_marker_pose_publisher_node");

    const auto marker_namespace =
        node->declare_parameter<std::string>(
            "marker_namespace",
            "interactive_markers");
    const auto frame_id =
        node->declare_parameter<std::string>("frame_id", "map");
    const auto marker_name =
        node->declare_parameter<std::string>("marker_name", "target_pose");

    auto server =
        std::make_shared<interactive_markers::InteractiveMarkerServer>(
            marker_namespace,
            node);

    server->insert(
        makeInteractiveMarker(frame_id, marker_name),
        [logger = node->get_logger()](
            const visualization_msgs::msg::InteractiveMarkerFeedback::
                ConstSharedPtr& feedback) {
            logFeedback(logger, feedback);
        });
    server->applyChanges();

    RCLCPP_INFO(
        node->get_logger(),
        "Interactive marker '%s' is available on /%s/update with feedback on /%s/feedback",
        marker_name.c_str(),
        marker_namespace.c_str(),
        marker_namespace.c_str());

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
