#pragma once
#include "trajectory_input_source.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <Eigen/Dense>

namespace trajectory_management {

/**
 * @brief Enum to specify what the TwistStamped message represents
 */
enum class TwistInterpretation {
    VELOCITY,      // Message represents Cartesian velocity
    ACCELERATION   // Message represents Cartesian acceleration
};

/**
 * @brief Specialized input source for TwistStamped messages
 * 
 * This class provides a specialized input source for geometry_msgs::msg::TwistStamped
 * messages, allowing them to be interpreted as either Cartesian velocity or acceleration.
 */
class TwistStampedSourceInput : public TrajectoryInputSource {
private:
    std::string topic_name_;
    TwistInterpretation interpretation_;
    
    // ROS subscription (stored as void* to handle both Node and LifecycleNode)
    std::shared_ptr<void> subscription_;
    
    // Current data
    geometry_msgs::msg::TwistStamped latest_twist_;
    bool has_data_;
    
    // Timing information
    rclcpp::Time last_update_time_;

public:
    /**
     * @brief Constructor for TwistStampedSourceInput
     * 
     * @param topic_name The name of the topic to subscribe to
     * @param node_handle A shared pointer to the ROS2 node handle (Node or LifecycleNode)
     * @param interpretation Whether the twist represents velocity or acceleration
     */
    template<typename NodeType>
    TwistStampedSourceInput(
        const std::string& topic_name,
        std::shared_ptr<NodeType> node_handle,
        TwistInterpretation interpretation = TwistInterpretation::VELOCITY
    ) : topic_name_(topic_name),
        interpretation_(interpretation),
        has_data_(false) {
        
        initializeSubscription(node_handle);
    }

    ~TwistStampedSourceInput() = default;

    // TrajectoryInputSource interface implementation
    void update() override;
    Eigen::Affine3d getNextCartesianPose() override;
    std::vector<Eigen::Affine3d> getNextCartesianPoses(int number_of_poses, double timestep = 0.001) override;
    Eigen::Matrix<double, 6, 1> getNextCartesianVelocity() override;
    std::vector<Eigen::Matrix<double, 6, 1>> getNextCartesianVelocities(int number_of_velocities, double timestep = 0.001) override;
    Eigen::Matrix<double, 6, 1> getNextCartesianAcceleration() override;
    std::vector<Eigen::Matrix<double, 6, 1>> getNextCartesianAccelerations(int number_of_accelerations, double timestep = 0.001) override;

    // Additional methods
    /**
     * @brief Set the interpretation of the twist message
     * @param interpretation VELOCITY or ACCELERATION
     */
    void setInterpretation(TwistInterpretation interpretation);
    
    /**
     * @brief Get the current interpretation
     * @return Current twist interpretation
     */
    TwistInterpretation getInterpretation() const;
    
    /**
     * @brief Check if twist data is available
     * @return true if data has been received
     */
    bool hasData() const;

private:
    /**
     * @brief Initialize the ROS subscription
     */
    template<typename NodeType>
    void initializeSubscription(std::shared_ptr<NodeType> node_handle) {
        auto callback = [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
            this->twistCallback(msg);
        };
        
        auto sub = node_handle->template create_subscription<geometry_msgs::msg::TwistStamped>(
            topic_name_, 10, callback);
        subscription_ = sub;
    }
    
    /**
     * @brief Callback for TwistStamped messages
     */
    void twistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    
    /**
     * @brief Convert TwistStamped to Eigen vector
     */
    Eigen::Matrix<double, 6, 1> twistToEigen(const geometry_msgs::msg::Twist& twist) const;
    
    /**
     * @brief Get logger from the stored node handle
     */
    rclcpp::Logger getLogger() const;
};

} // namespace trajectory_management
