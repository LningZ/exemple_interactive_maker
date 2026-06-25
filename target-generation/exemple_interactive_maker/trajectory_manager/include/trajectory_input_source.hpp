#pragma once
#include <Eigen/Dense>
#include <vector>

class TrajectoryInputSource {
public:
    virtual ~TrajectoryInputSource() = default;
    
    /**
     * @brief Update the trajectory source state
     * 
     * This method can be used to update internal state, advance trajectory playback,
     * or perform any necessary computations. Default implementation does nothing.
     * Override in derived classes that need periodic updates.
     */
    virtual void update() {}
    
    // Cartesian methods
    virtual Eigen::Affine3d getNextCartesianPose() = 0;
    virtual std::vector<Eigen::Affine3d> getNextCartesianPoses(int number_of_poses, double timestep = 0.001) = 0;
    virtual Eigen::Matrix<double,6,1> getNextCartesianVelocity() = 0;
    virtual std::vector<Eigen::Matrix<double,6,1>> getNextCartesianVelocities(int number_of_velocities, double timestep = 0.001) = 0;
    virtual Eigen::Matrix<double,6,1> getNextCartesianAcceleration() = 0;
    virtual std::vector<Eigen::Matrix<double,6,1>> getNextCartesianAccelerations(int number_of_accelerations, double timestep = 0.001) = 0;
    
    // Joint methods
    virtual Eigen::VectorXd getNextJointConfiguration() = 0;
    virtual std::vector<Eigen::VectorXd> getNextJointConfigurations(int number_of_configurations, double timestep = 0.001) = 0;
    virtual Eigen::VectorXd getNextJointVelocity() = 0;
    virtual std::vector<Eigen::VectorXd> getNextJointVelocities(int number_of_velocities, double timestep = 0.001) = 0;
    virtual Eigen::VectorXd getNextJointAcceleration() = 0;
    virtual std::vector<Eigen::VectorXd> getNextJointAccelerations(int number_of_accelerations, double timestep = 0.001) = 0;
};