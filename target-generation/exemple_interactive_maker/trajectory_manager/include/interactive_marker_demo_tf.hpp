#pragma once

#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>

namespace trajectory_management {

geometry_msgs::msg::TransformStamped makeIdentityStaticTransform(
    const std::string& parent_frame,
    const std::string& child_frame);

}  // namespace trajectory_management
