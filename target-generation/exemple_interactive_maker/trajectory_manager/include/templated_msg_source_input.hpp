#pragma once
#include <trajectory_input_source.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <functional>

// Trait to extract pose from different message types
template<typename MsgType>
struct PoseExtractor;

// Specialization for PoseStamped
template<>
struct PoseExtractor<geometry_msgs::msg::PoseStamped> {
    static geometry_msgs::msg::Pose extractPose(const geometry_msgs::msg::PoseStamped& msg) {
        return msg.pose;
    }
};

// Specialization for Pose
template<>
struct PoseExtractor<geometry_msgs::msg::Pose> {
    static geometry_msgs::msg::Pose extractPose(const geometry_msgs::msg::Pose& msg) {
        return msg;
    }
};

// Specialization for InteractiveMarkerFeedback
template<>
struct PoseExtractor<visualization_msgs::msg::InteractiveMarkerFeedback> {
    static geometry_msgs::msg::Pose extractPose(const visualization_msgs::msg::InteractiveMarkerFeedback& msg) {
        return msg.pose;
    }
};

template<typename MsgType>
class TemplatedMsgSourceInput : public TrajectoryInputSource {
public:
    /**
     * @brief Constructor for TemplatedMsgSourceInput.
     * Initializes the message source with a topic name and a node handle.
     * Template constructor that works with both rclcpp::Node and rclcpp_lifecycle::LifecycleNode
     *
     * @param topic_name The name of the topic to subscribe to.
     * @param node_handle A shared pointer to the ROS2 node handle.
     */
    template<typename NodeType>
    TemplatedMsgSourceInput(const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
        : topic_name_(topic_name) {
        initializeTrajectory();

        // Create subscription using the node handle directly
        subscriber_ = node_handle->template create_subscription<MsgType>(
            topic_name_, 10, std::bind(&TemplatedMsgSourceInput::callback, this, std::placeholders::_1));
    }

    /**
     * @brief Callback function to process incoming messages.
     *
     * @param msg The incoming message.
     */
    void callback(const typename MsgType::SharedPtr msg) {
        // Extract pose from the message using the trait
        current_pose_ = PoseExtractor<MsgType>::extractPose(*msg);
    }

    std::vector<Eigen::Affine3d> getNextCartesianPoses(int num_points, double timestep) override {
        // Convert current pose to Eigen::Affine3d
        Eigen::Affine3d eigen_pose;
        eigen_pose.translation() << current_pose_.position.x,
                                    current_pose_.position.y,
                                    current_pose_.position.z;
        Eigen::Quaterniond quat(current_pose_.orientation.w,
                                 current_pose_.orientation.x,
                                 current_pose_.orientation.y,
                                 current_pose_.orientation.z);
        eigen_pose.linear() = quat.toRotationMatrix();

        std::vector<Eigen::Affine3d> poses;
        for (int i = 0; i < num_points; ++i) {
            poses.push_back(eigen_pose);
        }
        return poses;
    }

    Eigen::Affine3d getNextCartesianPose() override {
        return getNextCartesianPoses(1, 0.001)[0];
    }

    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianVelocities(int num_points, double timestep) override {
        std::vector<Eigen::Matrix<double,6,1>> velocities;
        Eigen::Matrix<double,6,1> next_velocity;
        next_velocity.setZero(); // Initialize to zero
        
        for(int i = 0; i < num_points; ++i) {
            velocities.push_back(next_velocity);
        }
        return velocities;
    }

    Eigen::Matrix<double,6,1> getNextCartesianVelocity() override {
        return getNextCartesianVelocities(1, 0.001)[0];
    }

    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianAccelerations(int num_points, double timestep) override {
        std::vector<Eigen::Matrix<double,6,1>> accelerations;
        Eigen::Matrix<double,6,1> next_acceleration;
        next_acceleration.setZero(); // Initialize to zero
        
        for(int i = 0; i < num_points; ++i) {
            accelerations.push_back(next_acceleration);
        }
        return accelerations;
    }

    Eigen::Matrix<double,6,1> getNextCartesianAcceleration() override {
        return getNextCartesianAccelerations(1, 0.001)[0];
    }

    // Joint methods implementation
    Eigen::VectorXd getNextJointConfiguration() override {
        // Return default joint configuration (7 joints for Franka)
        Eigen::VectorXd joints(7);
        joints.setZero();
        return joints;
    }

    std::vector<Eigen::VectorXd> getNextJointConfigurations(int number_of_configurations, double timestep = 0.001) override {
        std::vector<Eigen::VectorXd> configurations;
        for(int i = 0; i < number_of_configurations; ++i) {
            configurations.push_back(getNextJointConfiguration());
        }
        return configurations;
    }

    Eigen::VectorXd getNextJointVelocity() override {
        Eigen::VectorXd velocities(7);
        velocities.setZero();
        return velocities;
    }

    std::vector<Eigen::VectorXd> getNextJointVelocities(int number_of_velocities, double timestep = 0.001) override {
        std::vector<Eigen::VectorXd> velocities;
        for(int i = 0; i < number_of_velocities; ++i) {
            velocities.push_back(getNextJointVelocity());
        }
        return velocities;
    }

    Eigen::VectorXd getNextJointAcceleration() override {
        Eigen::VectorXd accelerations(7);
        accelerations.setZero();
        return accelerations;
    }

    std::vector<Eigen::VectorXd> getNextJointAccelerations(int number_of_accelerations, double timestep = 0.001) override {
        std::vector<Eigen::VectorXd> accelerations;
        for(int i = 0; i < number_of_accelerations; ++i) {
            accelerations.push_back(getNextJointAcceleration());
        }
        return accelerations;
    }

private:
    void initializeTrajectory() {
        current_pose_.position.x = 0.0;
        current_pose_.position.y = 0.0;
        current_pose_.position.z = 0.0;
        current_pose_.orientation.w = 1.0;
        current_pose_.orientation.x = 0.0;
        current_pose_.orientation.y = 0.0;
        current_pose_.orientation.z = 0.0;
    }

    std::string topic_name_;
    typename rclcpp::Subscription<MsgType>::SharedPtr subscriber_;
    geometry_msgs::msg::Pose current_pose_;
};

// Convenience type aliases
using PoseStampedMsgSource = TemplatedMsgSourceInput<geometry_msgs::msg::PoseStamped>;
using PoseMsgSource = TemplatedMsgSourceInput<geometry_msgs::msg::Pose>;
using InteractiveMarkerMsgSource = TemplatedMsgSourceInput<visualization_msgs::msg::InteractiveMarkerFeedback>;
