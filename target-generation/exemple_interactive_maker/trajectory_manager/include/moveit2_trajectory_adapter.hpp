#include <trajectory_input_source.hpp>
#include "moveit2_trajectory/moveit2_trajectory.h"
#include <tuple>

class Moveit2TrajectoryAdapter : public TrajectoryInputSource {
private:
    std::shared_ptr<Moveit2Trajectory> moveit_trajectory_;
    double default_timestep_;
    size_t last_batch_start_index_;  // Track where the last batch query started

public:
    Moveit2TrajectoryAdapter(std::shared_ptr<Moveit2Trajectory> moveit_trajectory, double default_timestep = 0.001)
        : moveit_trajectory_(moveit_trajectory), default_timestep_(default_timestep), last_batch_start_index_(0) {}

    /**
     * @brief Update the MoveIt2 trajectory
     * 
     * Calls the update function of the underlying MoveIt2 trajectory object.
     * This advances the trajectory to the next pre-computed point.
     */
    void update() override {
        if (moveit_trajectory_ && moveit_trajectory_->canSafelyUpdate()) {
            try {
                moveit_trajectory_->update();
            } catch (const std::exception& e) {
                // Catch any exceptions from trajectory update to prevent crashes
                // This could happen if publishers become invalid during execution
            }
        }
    }
    
    /**
     * @brief Check if the trajectory execution is complete
     * @return true if done, false otherwise
     */
    bool isDone() const {
        return moveit_trajectory_ ? moveit_trajectory_->isDone() : true;
    }
    
    /**
     * @brief Get the current progress of trajectory execution
     * @return Progress as a value between 0.0 and 1.0
     */
    double getProgress() const {
        return moveit_trajectory_ ? moveit_trajectory_->getTimeProgress() : 1.0;
    }
     /**
     * @brief Check if a trajectory is currently loaded and built
     * @return true if trajectory is ready for execution
     */
    bool isTrajectoryReady() const {
        return moveit_trajectory_ ? moveit_trajectory_->isTrajectoryBuild() : false;
    }

    // Cartesian methods
    Eigen::Affine3d getNextCartesianPose() override {
        if (!moveit_trajectory_) {
            return Eigen::Affine3d::Identity();
        }
        return moveit_trajectory_->getCartesianPose();
    }

    std::vector<Eigen::Affine3d> getNextCartesianPoses(int number_of_poses, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::Affine3d> poses;
            poses.resize(number_of_poses, Eigen::Affine3d::Identity());
            return poses;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto poses = moveit_trajectory_->getCartesianPosesBatch(current_index, static_cast<size_t>(number_of_poses));
        
        // If we got fewer poses than requested, fill with the last pose or identity
        if (poses.size() < static_cast<size_t>(number_of_poses)) {
            Eigen::Affine3d last_pose = poses.empty() ? Eigen::Affine3d::Identity() : poses.back();
            poses.resize(number_of_poses, last_pose);
        }
        
        return poses;
    }

    Eigen::Matrix<double,6,1> getNextCartesianVelocity() override {
        if (!moveit_trajectory_) {
            return Eigen::Matrix<double,6,1>::Zero();
        }
        return moveit_trajectory_->getCartesianVelocity();
    }

    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianVelocities(int number_of_velocities, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::Matrix<double,6,1>> velocities;
            velocities.resize(number_of_velocities, Eigen::Matrix<double,6,1>::Zero());
            return velocities;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto velocities = moveit_trajectory_->getCartesianVelocitiesBatch(current_index, static_cast<size_t>(number_of_velocities));
        
        // If we got fewer velocities than requested, fill with zero
        if (velocities.size() < static_cast<size_t>(number_of_velocities)) {
            velocities.resize(number_of_velocities, Eigen::Matrix<double,6,1>::Zero());
        }
        
        return velocities;
    }

    Eigen::Matrix<double,6,1> getNextCartesianAcceleration() override {
        if (!moveit_trajectory_) {
            return Eigen::Matrix<double,6,1>::Zero();
        }
        return moveit_trajectory_->getCartesianAcceleration();
    }

    std::vector<Eigen::Matrix<double,6,1>> getNextCartesianAccelerations(int number_of_accelerations, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::Matrix<double,6,1>> accelerations;
            accelerations.resize(number_of_accelerations, Eigen::Matrix<double,6,1>::Zero());
            return accelerations;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto accelerations = moveit_trajectory_->getCartesianAccelerationsBatch(current_index, static_cast<size_t>(number_of_accelerations));
        
        // If we got fewer accelerations than requested, fill with zero
        if (accelerations.size() < static_cast<size_t>(number_of_accelerations)) {
            accelerations.resize(number_of_accelerations, Eigen::Matrix<double,6,1>::Zero());
        }
        
        return accelerations;
    }

    // Joint methods
    Eigen::VectorXd getNextJointConfiguration() override {
        if (!moveit_trajectory_) {
            return Eigen::VectorXd();
        }
        return moveit_trajectory_->getJointConfiguration();
    }

    std::vector<Eigen::VectorXd> getNextJointConfigurations(int number_of_configurations, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::VectorXd> configurations;
            return configurations;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto configurations = moveit_trajectory_->getJointConfigurationsBatch(current_index, static_cast<size_t>(number_of_configurations));
        
        return configurations;
    }

    Eigen::VectorXd getNextJointVelocity() override {
        if (!moveit_trajectory_) {
            return Eigen::VectorXd();
        }
        return moveit_trajectory_->getJointVelocity();
    }

    std::vector<Eigen::VectorXd> getNextJointVelocities(int number_of_velocities, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::VectorXd> velocities;
            return velocities;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto velocities = moveit_trajectory_->getJointVelocitiesBatch(current_index, static_cast<size_t>(number_of_velocities));
        
        return velocities;
    }

    Eigen::VectorXd getNextJointAcceleration() override {
        if (!moveit_trajectory_) {
            return Eigen::VectorXd();
        }
        return moveit_trajectory_->getJointAcceleration();
    }

    std::vector<Eigen::VectorXd> getNextJointAccelerations(int number_of_accelerations, double timestep = 0.001) override {
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            std::vector<Eigen::VectorXd> accelerations;
            return accelerations;
        }
        
        // Use efficient batch querying for pre-computed trajectories
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        auto accelerations = moveit_trajectory_->getJointAccelerationsBatch(current_index, static_cast<size_t>(number_of_accelerations));
        
        return accelerations;
    }

    
    /**
     * @brief Get next positions, velocities, and accelerations with lookahead
     * @param lookahead_steps Number of steps to look ahead
     * @return Tuple of (joint_positions, joint_velocities, joint_accelerations)
     */
    std::tuple<std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>, std::vector<Eigen::VectorXd>> 
    getJointTrajectoryLookahead(int lookahead_steps) {
        std::vector<Eigen::VectorXd> positions, velocities, accelerations;
        
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            return std::make_tuple(positions, velocities, accelerations);
        }
        
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        positions = moveit_trajectory_->getJointConfigurationsBatch(current_index, static_cast<size_t>(lookahead_steps));
        velocities = moveit_trajectory_->getJointVelocitiesBatch(current_index, static_cast<size_t>(lookahead_steps));
        accelerations = moveit_trajectory_->getJointAccelerationsBatch(current_index, static_cast<size_t>(lookahead_steps));
        
        return std::make_tuple(positions, velocities, accelerations);
    }
    
    /**
     * @brief Get next Cartesian poses, velocities, and accelerations with lookahead
     * @param lookahead_steps Number of steps to look ahead
     * @return Tuple of (cartesian_poses, cartesian_velocities, cartesian_accelerations)
     */
    std::tuple<std::vector<Eigen::Affine3d>, std::vector<Eigen::Matrix<double,6,1>>, std::vector<Eigen::Matrix<double,6,1>>> 
    getCartesianTrajectoryLookahead(int lookahead_steps) {
        std::vector<Eigen::Affine3d> poses;
        std::vector<Eigen::Matrix<double,6,1>> velocities, accelerations;
        
        if (!moveit_trajectory_ || !moveit_trajectory_->isTrajectoryBuild()) {
            return std::make_tuple(poses, velocities, accelerations);
        }
        
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        poses = moveit_trajectory_->getCartesianPosesBatch(current_index, static_cast<size_t>(lookahead_steps));
        velocities = moveit_trajectory_->getCartesianVelocitiesBatch(current_index, static_cast<size_t>(lookahead_steps));
        accelerations = moveit_trajectory_->getCartesianAccelerationsBatch(current_index, static_cast<size_t>(lookahead_steps));
        
        return std::make_tuple(poses, velocities, accelerations);
    }
    
    /**
     * @brief Get detailed trajectory information
     * @return Tuple containing (current_index, total_points, duration, progress)
     */
    std::tuple<size_t, size_t, double, double> getTrajectoryInfo() const {
        if (!moveit_trajectory_) {
            return std::make_tuple(0, 0, 0.0, 1.0);
        }
        
        size_t current_index = moveit_trajectory_->getCurrentPointIndex();
        size_t total_points = moveit_trajectory_->getTotalTrajectoryPoints();
        double duration = moveit_trajectory_->getTrajectoryDuration();
        double progress = moveit_trajectory_->getTimeProgress();
        
        return std::make_tuple(current_index, total_points, duration, progress);
    }
    
    /**
     * @brief Get the underlying MoveIt2 trajectory object
     * @return Shared pointer to the MoveIt2 trajectory
     */
    std::shared_ptr<Moveit2Trajectory> getMoveit2Trajectory() const {
        return moveit_trajectory_;
    }
    
    /**
     * @brief Advance the trajectory by a specific number of points
     * @param points Number of points to advance
     * @return New trajectory index
     */
    size_t advanceTrajectory(size_t points) {
        if (!moveit_trajectory_) {
            return 0;
        }
        return moveit_trajectory_->advanceTrajectoryIndex(points);
    }
};
