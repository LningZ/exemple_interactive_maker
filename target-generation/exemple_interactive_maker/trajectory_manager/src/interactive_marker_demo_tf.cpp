#include "interactive_marker_demo_tf.hpp"

namespace trajectory_management {

geometry_msgs::msg::TransformStamped makeIdentityStaticTransform(
    const std::string& parent_frame,
    const std::string& child_frame) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = parent_frame;
    transform.child_frame_id = child_frame;
    transform.transform.rotation.w = 1.0;
    return transform;
}

}  // namespace trajectory_management
