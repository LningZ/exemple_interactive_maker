#pragma once

#include <memory>
#include <map>
#include <string>
#include <tuple>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include "trajectory_input_source.hpp"
#include "msg_source_input.hpp"
#include "templated_msg_source_input.hpp"
#include "twist_stamped_source_input.hpp"
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
#include "moveit2_trajectory_adapter.hpp"
#endif
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include "trajectory_manager_msgs/srv/switch_input_source.hpp"
#include "trajectory_manager_msgs/srv/get_input_sources.hpp"

namespace trajectory_management {

/**
 * @brief Main trajectory management class that handles multiple input sources
 * 
 * This class provides a unified interface for managing different types of trajectory
 * input sources, including ROS message-based sources and potentially other types.
 * It supports registration, switching, and querying of trajectory data.
 */
class TrajectoryManager {
private:
    std::map<std::string, std::shared_ptr<TrajectoryInputSource>> input_sources_;
    std::shared_ptr<TrajectoryInputSource> active_source_;
    
    // Service servers (stored as void* to avoid template issues in header)
    std::shared_ptr<void> switch_service_;
    std::shared_ptr<void> get_sources_service_;

public:
    template<typename NodeType>
    TrajectoryManager(std::shared_ptr<NodeType> node_handle) {
        initializeService(node_handle);
    }
    ~TrajectoryManager() = default;

    /**
     * @brief Initialize the service interface for switching input sources
     * @param node_handle ROS node handle (Node or LifecycleNode)
     * @param switch_service_name Name for the switch service (default: "switch_input_source")
     * @param get_sources_service_name Name for the get sources service (default: "get_input_sources")
     */
    template<typename NodeType>
    void initializeService(std::shared_ptr<NodeType> node_handle, 
                          const std::string& switch_service_name = "switch_input_source",
                          const std::string& get_sources_service_name = "get_input_sources") {
        RCLCPP_INFO(node_handle->get_logger(), "TrajectoryManager initializing services:");
        RCLCPP_INFO(node_handle->get_logger(), "  - %s", switch_service_name.c_str());
        RCLCPP_INFO(node_handle->get_logger(), "  - %s", get_sources_service_name.c_str());
        
        // Create switch input source service
        auto switch_srv = node_handle->template create_service<trajectory_manager_msgs::srv::SwitchInputSource>(
            switch_service_name,
            [this, node_handle](const std::shared_ptr<trajectory_manager_msgs::srv::SwitchInputSource::Request> request,
                               std::shared_ptr<trajectory_manager_msgs::srv::SwitchInputSource::Response> response) {
                handleSwitchInputSource(request, response, node_handle);
            });
        switch_service_ = switch_srv;

        // Create get input sources service
        auto get_srv = node_handle->template create_service<trajectory_manager_msgs::srv::GetInputSources>(
            get_sources_service_name,
            [this, node_handle](const std::shared_ptr<trajectory_manager_msgs::srv::GetInputSources::Request> request,
                               std::shared_ptr<trajectory_manager_msgs::srv::GetInputSources::Response> response) {
                handleGetInputSources(request, response, node_handle);
            });
        get_sources_service_ = get_srv;
        
        RCLCPP_INFO(node_handle->get_logger(), "TrajectoryManager services initialized successfully");
    }

    /**
     * @brief Register a generic trajectory input source
     * @param name Unique name for the source
     * @param source Shared pointer to the source (must inherit from TrajectoryInputSource)
     */
    template <typename T>
    void registerSource(const std::string& name, std::shared_ptr<T> source)
    {
        static_assert(std::is_base_of_v<TrajectoryInputSource, T>, 
                      "Source must inherit from TrajectoryInputSource");
        input_sources_[name] = source;
        if (!active_source_) {
            active_source_ = source;
        }
    }

    /**
     * @brief Register a message source using the legacy MsgSourceInput (works with both Node and LifecycleNode)
     * @param topic_name Name of the ROS topic
     * @param node_handle ROS node handle (Node or LifecycleNode)
     */
    template<typename NodeType>
    void registerMsgSource(const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
    {
        auto msg_source = std::make_shared<MsgSourceInput>(topic_name, node_handle);
        input_sources_[topic_name] = msg_source;
        if (!active_source_) {
            active_source_ = msg_source;
        }
    }

    /**
     * @brief Template method to register different message types (works with both Node and LifecycleNode)
     * @param name Unique name for the source
     * @param topic_name Name of the ROS topic
     * @param node_handle ROS node handle (Node or LifecycleNode)
     */
    template<typename MsgType, typename NodeType>
    void registerTemplatedMsgSource(const std::string& name, const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
    {
        auto msg_source = std::make_shared<TemplatedMsgSourceInput<MsgType>>(topic_name, node_handle);
        input_sources_[name] = msg_source;
        if (!active_source_) {
            active_source_ = msg_source;
        }
    }

    /**
     * @brief Convenience method to register a PoseStamped message source (works with both Node and LifecycleNode)
     */
    template<typename NodeType>
    void registerPoseStampedSource(const std::string& name, const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
    {
        registerTemplatedMsgSource<geometry_msgs::msg::PoseStamped>(name, topic_name, node_handle);
    }

    /**
     * @brief Convenience method to register a Pose message source (works with both Node and LifecycleNode)
     */
    template<typename NodeType>
    void registerPoseSource(const std::string& name, const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
    {
        registerTemplatedMsgSource<geometry_msgs::msg::Pose>(name, topic_name, node_handle);
    }

    /**
     * @brief Convenience method to register an InteractiveMarkerFeedback message source (works with both Node and LifecycleNode)
     */
    template<typename NodeType>
    void registerInteractiveMarkerSource(const std::string& name, const std::string& topic_name, std::shared_ptr<NodeType> node_handle)
    {
        registerTemplatedMsgSource<visualization_msgs::msg::InteractiveMarkerFeedback>(name, topic_name, node_handle);
    }

    /**
     * @brief Convenience method to register a TwistStamped message source as velocity (works with both Node and LifecycleNode)
     * @param name Unique name for the source
     * @param topic_name Name of the ROS topic
     * @param node_handle ROS node handle (Node or LifecycleNode)
     */
    template<typename NodeType>
    void registerTwistStampedVelocitySource(
        const std::string& name, 
        const std::string& topic_name, 
        std::shared_ptr<NodeType> node_handle
    )
    {
        auto twist_source = std::make_shared<TwistStampedSourceInput>(
            topic_name, node_handle, TwistInterpretation::VELOCITY);
        input_sources_[name] = twist_source;
        if (!active_source_) {
            active_source_ = twist_source;
        }
    }

    /**
     * @brief Convenience method to register a TwistStamped message source as acceleration (works with both Node and LifecycleNode)
     * @param name Unique name for the source
     * @param topic_name Name of the ROS topic
     * @param node_handle ROS node handle (Node or LifecycleNode)
     */
    template<typename NodeType>
    void registerTwistStampedAccelerationSource(
        const std::string& name, 
        const std::string& topic_name, 
        std::shared_ptr<NodeType> node_handle
    )
    {
        auto twist_source = std::make_shared<TwistStampedSourceInput>(
            topic_name, node_handle, TwistInterpretation::ACCELERATION);
        input_sources_[name] = twist_source;
        if (!active_source_) {
            active_source_ = twist_source;
        }
    }

    /**
     * @brief Convenience method to register a MoveIt2 trajectory source
     * @param name Unique name for the source
     * @param moveit_trajectory Shared pointer to the MoveIt2 trajectory object
     * @param default_timestep Default timestep for trajectory execution (default: 0.001s)
     */
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
    void registerMoveit2Source(const std::string& name, std::shared_ptr<Moveit2Trajectory> moveit_trajectory, double default_timestep = 0.001)
    {
        auto adapter = std::make_shared<Moveit2TrajectoryAdapter>(moveit_trajectory, default_timestep);
        registerSource(name, adapter);
    }
#endif

    /**
     * @brief Set the active trajectory source
     * @param source_name Name of the source to activate
     * @return true if source was found and activated, false otherwise
     */
    bool setActiveSource(const std::string& source_name)
    {
        auto it = input_sources_.find(source_name);
        if (it != input_sources_.end()) {
            active_source_ = it->second;
            return true;
        }
        return false;
    }

    /**
     * @brief Get the name of the currently active source
     * @return Name of active source, or empty string if none
     */
    std::string getActiveSourceName() const
    {
        for (const auto& [name, source] : input_sources_) {
            if (source == active_source_) {
                return name;
            }
        }
        return "";
    }

    /**
     * @brief Check if a source is registered
     * @param source_name Name of the source to check
     * @return true if source exists
     */
    bool hasSource(const std::string& source_name) const
    {
        return input_sources_.find(source_name) != input_sources_.end();
    }

    /**
     * @brief Get a shared pointer to a specific trajectory source
     * @param source_name Name of the source to retrieve
     * @return Shared pointer to the source, or nullptr if not found
     */
    std::shared_ptr<TrajectoryInputSource> getSource(const std::string& source_name) const
    {
        auto it = input_sources_.find(source_name);
        if (it != input_sources_.end()) {
            return it->second;
        }
        return nullptr;
    }

    /**
     * @brief Get list of all registered source names
     * @return Vector of source names
     */
    std::vector<std::string> getSourceNames() const
    {
        std::vector<std::string> names;
        names.reserve(input_sources_.size());
        for (const auto& [name, source] : input_sources_) {
            names.push_back(name);
        }
        return names;
    }

    /**
     * @brief Update the active trajectory source
     * 
     * Calls the update function on the currently active source.
     * Does nothing if no source is active.
     */
    void update()
    {
        if (active_source_) {
            active_source_->update();
        }
    }

    // Trajectory query methods - these require an active source
    
    /**
     * @brief Get the next Cartesian pose from the active source
     * @return Cartesian pose as Eigen::Affine3d
     * @throws std::runtime_error if no active source
     */
    Eigen::Affine3d getNextCartesianPose()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianPose();
    }
    
    /**
     * @brief Get multiple Cartesian poses from the active source
     * @param number_of_poses Number of poses to retrieve
     * @param timestep Time step between poses
     * @return Vector of Cartesian poses
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::Affine3d> getNextCartesianPoses(int number_of_poses, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianPoses(number_of_poses, timestep);
    }

    /**
     * @brief Get the next Cartesian velocity from the active source
     * @return Cartesian velocity as 6D vector
     * @throws std::runtime_error if no active source
     */
    Eigen::Matrix<double,6,1> getNextCartesianVelocity()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianVelocity();
    }

    /**
     * @brief Get multiple Cartesian velocities from the active source
     * @param number_of_velocities Number of velocities to retrieve
     * @param timestep Time step between velocities
     * @return Vector of Cartesian velocities
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianVelocities(int number_of_velocities, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianVelocities(number_of_velocities, timestep);
    }

    /**
     * @brief Get the next Cartesian acceleration from the active source
     * @return Cartesian acceleration as 6D vector
     * @throws std::runtime_error if no active source
     */
    Eigen::Matrix<double,6,1> getNextCartesianAcceleration()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianAcceleration();
    }

    /**
     * @brief Get multiple Cartesian accelerations from the active source
     * @param number_of_accelerations Number of accelerations to retrieve
     * @param timestep Time step between accelerations
     * @return Vector of Cartesian accelerations
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianAccelerations(int number_of_accelerations, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextCartesianAccelerations(number_of_accelerations, timestep);
    }

    /**
     * @brief Get the next joint configuration from the active source
     * @return Joint configuration as VectorXd
     * @throws std::runtime_error if no active source
     */
    Eigen::VectorXd getNextJointConfiguration()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointConfiguration();
    }

    /**
     * @brief Get multiple joint configurations from the active source
     * @param number_of_configurations Number of configurations to retrieve
     * @param timestep Time step between configurations
     * @return Vector of joint configurations
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::VectorXd> getNextJointConfigurations(int number_of_configurations, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointConfigurations(number_of_configurations, timestep);
    }

    /**
     * @brief Get the next joint velocity from the active source
     * @return Joint velocity as VectorXd
     * @throws std::runtime_error if no active source
     */
    Eigen::VectorXd getNextJointVelocity()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointVelocity();
    }

    /**
     * @brief Get multiple joint velocities from the active source
     * @param number_of_velocities Number of velocities to retrieve
     * @param timestep Time step between velocities
     * @return Vector of joint velocities
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::VectorXd> getNextJointVelocities(int number_of_velocities, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointVelocities(number_of_velocities, timestep);
    }

    /**
     * @brief Get the next joint acceleration from the active source
     * @return Joint acceleration as VectorXd
     * @throws std::runtime_error if no active source
     */
    Eigen::VectorXd getNextJointAcceleration()
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointAcceleration();
    }

    /**
     * @brief Get multiple joint accelerations from the active source
     * @param number_of_accelerations Number of accelerations to retrieve
     * @param timestep Time step between accelerations
     * @return Vector of joint accelerations
     * @throws std::runtime_error if no active source
     */
    std::vector<Eigen::VectorXd> getNextJointAccelerations(int number_of_accelerations, double timestep = 0.001)
    {
        if (!active_source_) {
            throw std::runtime_error("No active trajectory source");
        }
        return active_source_->getNextJointAccelerations(number_of_accelerations, timestep);
    }

    // MoveIt2 trajectory specific methods
    
    /**
     * @brief Check if the active source is a MoveIt2 trajectory and if it's finished
     * @return true if trajectory is done, false otherwise or if not a MoveIt2 source
     */
    bool isActiveTrajectoryDone() const
    {
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
        if (!active_source_) {
            return true;
        }
        
        // Try to cast to MoveIt2TrajectoryAdapter
        auto moveit_adapter = std::dynamic_pointer_cast<Moveit2TrajectoryAdapter>(active_source_);
        if (moveit_adapter) {
            return moveit_adapter->isDone();
        }
        
        return false; // Not a MoveIt2 trajectory, so we don't know its state
#else
        return true;
#endif
    }
    
    /**
     * @brief Get the progress of the active MoveIt2 trajectory
     * @return Progress value between 0.0 and 1.0, or 0.0 if not a MoveIt2 source
     */
    double getActiveTrajectoryProgress() const
    {
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
        if (!active_source_) {
            return 1.0;
        }
        
        // Try to cast to MoveIt2TrajectoryAdapter
        auto moveit_adapter = std::dynamic_pointer_cast<Moveit2TrajectoryAdapter>(active_source_);
        if (moveit_adapter) {
            return moveit_adapter->getProgress();
        }
        
        return 0.0; // Not a MoveIt2 trajectory
#else
        return 0.0;
#endif
    }
    
    /**
     * @brief Check if the active MoveIt2 trajectory is ready for execution
     * @return true if trajectory is ready, false otherwise or if not a MoveIt2 source
     */
    bool isActiveTrajectoryReady() const
    {
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
        if (!active_source_) {
            return false;
        }
        
        // Try to cast to MoveIt2TrajectoryAdapter
        auto moveit_adapter = std::dynamic_pointer_cast<Moveit2TrajectoryAdapter>(active_source_);
        if (moveit_adapter) {
            return moveit_adapter->isTrajectoryReady();
        }
        
        return false; // Not a MoveIt2 trajectory
#else
        return false;
#endif
    }
    
    /**
     * @brief Get a typed reference to the active MoveIt2 trajectory adapter
     * @return Shared pointer to MoveIt2TrajectoryAdapter, or nullptr if not active or wrong type
     */
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
    std::shared_ptr<Moveit2TrajectoryAdapter> getActiveMoveit2Adapter() const
    {
        if (!active_source_) {
            return nullptr;
        }
        
        return std::dynamic_pointer_cast<Moveit2TrajectoryAdapter>(active_source_);
    }
#endif
    
    /**
     * @brief Get detailed information about the active MoveIt2 trajectory
     * @return Tuple containing (current_index, total_points, duration, progress)
     */
    std::tuple<size_t, size_t, double, double> getActiveTrajectoryInfo() const
    {
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
        auto moveit_adapter = getActiveMoveit2Adapter();
        if (moveit_adapter) {
            return moveit_adapter->getTrajectoryInfo();
        }
#endif
        return std::make_tuple(0, 0, 0.0, 1.0);
    }
    
    /**
     * @brief Advance the active MoveIt2 trajectory by a specific number of points
     * @param points Number of points to advance
     * @return New trajectory index, or 0 if not a MoveIt2 trajectory
     */
    size_t advanceActiveTrajectory(size_t points)
    {
#ifdef TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
        auto moveit_adapter = getActiveMoveit2Adapter();
        if (moveit_adapter) {
            return moveit_adapter->advanceTrajectory(points);
        }
#else
        (void)points;
#endif
        return 0;
    }
    
    /**
     * @brief Get the remaining trajectory points for the active MoveIt2 trajectory
     * @return Number of remaining points, or 0 if not a MoveIt2 trajectory
     */
    size_t getRemainingTrajectoryPoints() const
    {
        auto [current_index, total_points, duration, progress] = getActiveTrajectoryInfo();
        return (current_index < total_points) ? (total_points - current_index) : 0;
    }
    
    /**
     * @brief Get the estimated remaining time for the active MoveIt2 trajectory
     * @return Remaining time in seconds, or 0.0 if not a MoveIt2 trajectory
     */
    double getRemainingTrajectoryTime() const
    {
        auto [current_index, total_points, duration, progress] = getActiveTrajectoryInfo();
        return duration * (1.0 - progress);
    }
    
    /**
     * @brief Check if the active trajectory has any remaining points
     * @return true if there are points remaining, false otherwise
     */
    bool hasRemainingTrajectoryPoints() const
    {
        return getRemainingTrajectoryPoints() > 0;
    }

private:
    /**
     * @brief Service callback for switching input sources
     */
    template<typename NodeType>
    void handleSwitchInputSource(
        const std::shared_ptr<trajectory_manager_msgs::srv::SwitchInputSource::Request> request,
        std::shared_ptr<trajectory_manager_msgs::srv::SwitchInputSource::Response> response,
        std::shared_ptr<NodeType> node_handle)
    {
        RCLCPP_INFO(node_handle->get_logger(), "Received request to switch to source: %s", request->source_name.c_str());

        // Attempt to switch to the requested source
        bool success = setActiveSource(request->source_name);

        // Fill response
        response->success = success;
        response->available_sources = getSourceNames();
        response->active_source = getActiveSourceName();

        if (success) {
            response->message = "Successfully switched to source: " + request->source_name;
            RCLCPP_INFO(node_handle->get_logger(), "Successfully switched to source: %s", request->source_name.c_str());
        } else {
            response->message = "Failed to switch to source: " + request->source_name + ". Source not found.";
            RCLCPP_WARN(node_handle->get_logger(), "Failed to switch to source: %s. Source not found.", request->source_name.c_str());
        }
    }

    /**
     * @brief Service callback for getting available input sources
     */
    template<typename NodeType>
    void handleGetInputSources(
        const std::shared_ptr<trajectory_manager_msgs::srv::GetInputSources::Request> /*request*/,
        std::shared_ptr<trajectory_manager_msgs::srv::GetInputSources::Response> response,
        std::shared_ptr<NodeType> node_handle)
    {
        RCLCPP_DEBUG(node_handle->get_logger(), "Received request for available input sources");

        // Fill response
        response->available_sources = getSourceNames();
        response->active_source = getActiveSourceName();

        RCLCPP_DEBUG(node_handle->get_logger(), "Returning %zu available sources, active: %s", 
                    response->available_sources.size(), response->active_source.c_str());
    }
};

} // namespace trajectory_management
