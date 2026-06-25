#include "twist_stamped_source_input.hpp"

namespace trajectory_management {

void TwistStampedSourceInput::update() {
    // Update is handled by the subscription callback
    // This method can be used for any additional processing if needed
}

Eigen::Affine3d TwistStampedSourceInput::getNextCartesianPose() {
    RCLCPP_WARN(getLogger(), 
               "Pose requested from TwistStamped source. TwistStamped messages do not contain pose information. "
               "Use a separate pose source or a different message type that includes pose data.");
    throw std::runtime_error("TwistStamped source cannot provide pose information");
}

std::vector<Eigen::Affine3d> TwistStampedSourceInput::getNextCartesianPoses(
    int number_of_poses, 
    double timestep
) {
    RCLCPP_WARN(getLogger(), 
               "Poses requested from TwistStamped source. TwistStamped messages do not contain pose information. "
               "Use a separate pose source or a different message type that includes pose data.");
    throw std::runtime_error("TwistStamped source cannot provide pose information");
}

Eigen::Matrix<double, 6, 1> TwistStampedSourceInput::getNextCartesianVelocity() {
    if (!has_data_) {
        throw std::runtime_error("No TwistStamped data available");
    }
    
    if (interpretation_ == TwistInterpretation::VELOCITY) {
        // Direct return of twist data as velocity
        return twistToEigen(latest_twist_.twist);
    } else {
        // For acceleration interpretation, velocity is not directly available
        RCLCPP_WARN(getLogger(), 
                   "Velocity requested from acceleration-only TwistStamped source. "
                   "Returning zero velocity.");
        return Eigen::Matrix<double, 6, 1>::Zero();
    }
}

std::vector<Eigen::Matrix<double, 6, 1>> TwistStampedSourceInput::getNextCartesianVelocities(
    int number_of_velocities, 
    double timestep
) {
    std::vector<Eigen::Matrix<double, 6, 1>> velocities;
    velocities.reserve(number_of_velocities);
    
    Eigen::Matrix<double, 6, 1> current_velocity;
    
    if (interpretation_ == TwistInterpretation::VELOCITY && has_data_) {
        // Direct return of twist data as velocity, repeated
        current_velocity = twistToEigen(latest_twist_.twist);
    } else {
        // For acceleration interpretation or no data, return zero velocity
        current_velocity = Eigen::Matrix<double, 6, 1>::Zero();
    }
    
    // Return the same velocity repeated (no interpolation)
    for (int i = 0; i < number_of_velocities; ++i) {
        velocities.push_back(current_velocity);
    }
    
    return velocities;
}

Eigen::Matrix<double, 6, 1> TwistStampedSourceInput::getNextCartesianAcceleration() {
    if (!has_data_) {
        throw std::runtime_error("No TwistStamped data available");
    }
    
    if (interpretation_ == TwistInterpretation::ACCELERATION) {
        // Direct return of twist data as acceleration
        return twistToEigen(latest_twist_.twist);
    } else {
        // For velocity interpretation, acceleration is not directly available
        RCLCPP_WARN(getLogger(), 
                   "Acceleration requested from velocity-only TwistStamped source. "
                   "Returning zero acceleration.");
        return Eigen::Matrix<double, 6, 1>::Zero();
    }
}

std::vector<Eigen::Matrix<double, 6, 1>> TwistStampedSourceInput::getNextCartesianAccelerations(
    int number_of_accelerations, 
    double timestep
) {
    std::vector<Eigen::Matrix<double, 6, 1>> accelerations;
    accelerations.reserve(number_of_accelerations);
    
    Eigen::Matrix<double, 6, 1> current_acceleration;
    
    if (interpretation_ == TwistInterpretation::ACCELERATION && has_data_) {
        // Direct return of twist data as acceleration, repeated
        current_acceleration = twistToEigen(latest_twist_.twist);
    } else {
        // For velocity interpretation or no data, return zero acceleration
        current_acceleration = Eigen::Matrix<double, 6, 1>::Zero();
    }
    
    // Return the same acceleration repeated (no interpolation)
    for (int i = 0; i < number_of_accelerations; ++i) {
        accelerations.push_back(current_acceleration);
    }
    
    return accelerations;
}

void TwistStampedSourceInput::setInterpretation(TwistInterpretation interpretation) {
    interpretation_ = interpretation;
    RCLCPP_INFO(getLogger(), 
               "TwistStamped interpretation changed to: %s",
               (interpretation == TwistInterpretation::VELOCITY) ? "VELOCITY" : "ACCELERATION");
}

TwistInterpretation TwistStampedSourceInput::getInterpretation() const {
    return interpretation_;
}

bool TwistStampedSourceInput::hasData() const {
    return has_data_;
}

void TwistStampedSourceInput::twistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    latest_twist_ = *msg;
    has_data_ = true;
}

Eigen::Matrix<double, 6, 1> TwistStampedSourceInput::twistToEigen(
    const geometry_msgs::msg::Twist& twist
) const {
    Eigen::Matrix<double, 6, 1> eigen_twist;
    eigen_twist << twist.linear.x, twist.linear.y, twist.linear.z,
                   twist.angular.x, twist.angular.y, twist.angular.z;
    return eigen_twist;
}

rclcpp::Logger TwistStampedSourceInput::getLogger() const {
    // Create a static logger since we don't store the node handle
    static rclcpp::Logger logger = rclcpp::get_logger("twist_stamped_source_input");
    return logger;
}

} // namespace trajectory_management
