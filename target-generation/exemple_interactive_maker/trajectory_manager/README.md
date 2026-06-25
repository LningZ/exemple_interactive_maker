# Trajectory Manager Package

A ROS 2 package providing a unified trajectory management system for robotic applications. This package enables switching between multiple trajectory input sources at runtime and provides a consistent interface for accessing trajectory data.

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
  - [Core Components](#core-components)
  - [Input Source Interfaces](#input-source-interfaces)
- [Dependencies](#dependencies)
- [Installation](#installation)
- [Basic Usage](#basic-usage)
  - [1. Include and Initialize](#1-include-and-initialize)
  - [2. Register Input Sources](#2-register-input-sources)
  - [3. Switch and Query Trajectory Data](#3-switch-and-query-trajectory-data)
- [ROS Services](#ros-services)
  - [Available Services](#available-services)
  - [Command Line Usage](#command-line-usage)
- [Supported Input Types](#supported-input-types)
  - [Pose Sources](#pose-sources)
  - [Motion Sources](#motion-sources)
  - [MoveIt2 Integration](#moveit2-integration)
- [API Reference](#api-reference)
- [Package Structure](#package-structure)
- [License](#license)

## Overview

The trajectory_manager package implements a flexible system that can:
- Manage multiple trajectory input sources simultaneously
- Switch between sources at runtime via ROS services
- Support various input types (poses, velocities, accelerations)
- Provide a unified API for trajectory data access
- Work with both regular ROS 2 nodes and lifecycle nodes

## Architecture

### Core Components

#### TrajectoryManager (`trajectory_manager.hpp`)
The main class that orchestrates trajectory input sources and provides a unified API.

**Key Features:**
- Multiple input source registration and management
- Runtime source switching via ROS services
- Template-based support for various message types
- Comprehensive trajectory querying API
- Support for both regular ROS 2 nodes and lifecycle nodes

#### Input Source Interfaces

The package supports multiple types of trajectory inputs through a plugin-like architecture:

- **`trajectory_input_source.hpp`**: Base interface for all trajectory sources
- **`msg_source_input.hpp`**: ROS message-based trajectory input (pose sources)
- **`templated_msg_source_input.hpp`**: Template-based message input for type safety
- **`twist_stamped_source_input.hpp`**: Specialized support for TwistStamped messages
- **`moveit2_trajectory_adapter.hpp`**: Adapter for MoveIt2 trajectory integration

## Dependencies

- **ROS 2**: Humble Hawksbill
- **Required packages**:
  - `rclcpp` and `rclcpp_lifecycle`
  - `geometry_msgs`, `visualization_msgs`
  - `trajectory_manager_msgs` (custom service definitions)
  - `moveit2_trajectory` (for MoveIt2 integration)
  - `tf2_eigen`
  - `Eigen3`

## Installation

1. Clone into your ROS 2 workspace:

   ```bash
   cd ~/your_workspace/src
   git clone <repository_url> trajectory_manager
   ```

2. Install dependencies:

   ```bash
   cd ~/your_workspace
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. Build the package:

   ```bash
   colcon build --packages-select trajectory_manager
   ```

4. Source the workspace:

   ```bash
   source ~/your_workspace/install/setup.bash
   ```

## Basic Usage

### Interactive Marker Demo

This package includes a minimal RViz interactive marker flow:

```bash
source install/setup.bash
ros2 launch trajectory_manager interactive_marker_demo.launch.py
```

The launch file starts:

- `tf2_ros/static_transform_publisher`, which provides a zero transform from `world` to `map` so RViz has a valid fixed frame
- `interactive_marker_pose_publisher_node`, which creates the RViz marker on `/interactive_markers/update`
- `multi_source_trajectory_manager_node`, which registers `/interactive_markers/feedback` with `TrajectoryManager` and publishes `/trajectory_manager/active_pose`
- `rviz2`, preconfigured with an `InteractiveMarkers` display

In another terminal, echo the active pose:

```bash
source install/setup.bash
ros2 topic echo /trajectory_manager/active_pose
```

Drag the marker in RViz. The echoed pose changes as `TrajectoryManager` receives marker feedback.

### 1. Include and Initialize

```cpp
#include "trajectory_manager.hpp"

// Create with a ROS 2 node
auto node = rclcpp::Node::make_shared("trajectory_example");
auto trajectory_manager = std::make_unique<trajectory_management::TrajectoryManager>(node);

// Or with a lifecycle node
auto lifecycle_node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("trajectory_lifecycle");
auto trajectory_manager = std::make_unique<trajectory_management::TrajectoryManager>(lifecycle_node);
```

### 2. Register Input Sources

```cpp
// Register pose-based sources
trajectory_manager->registerPoseStampedSource("pose_stamped_source", "/target_pose", node);
trajectory_manager->registerPoseSource("pose_source", "/simple_pose", node);

// Register velocity sources  
trajectory_manager->registerTwistStampedVelocitySource("velocity_source", "/cmd_vel", node);

// Register acceleration sources
trajectory_manager->registerTwistStampedAccelerationSource("acceleration_source", "/cmd_accel", node);

// Register interactive marker sources
trajectory_manager->registerInteractiveMarkerSource("interactive_marker", "/interactive_marker_feedback", node);

// Generic template registration
trajectory_manager->registerTemplatedMsgSource<geometry_msgs::msg::PoseStamped>(
    "another_pose_source", "/another_pose_topic", node);
```

### 3. Switch and Query Trajectory Data

```cpp
// Set active source
trajectory_manager->setActiveSource("pose_stamped_source");

// Query trajectory data (unified interface regardless of source type)
auto pose = trajectory_manager->getNextCartesianPose();
auto poses = trajectory_manager->getNextCartesianPoses(10, 0.001);  // 10 poses, 1ms apart
auto velocity = trajectory_manager->getNextCartesianVelocity();
auto acceleration = trajectory_manager->getNextCartesianAcceleration();
```

## ROS Services

The package automatically provides services for runtime management:

### Available Services

- **`switch_input_source`** (`trajectory_manager_msgs/srv/SwitchInputSource`)
  - Switch the active trajectory source
- **`get_input_sources`** (`trajectory_manager_msgs/srv/GetInputSources`)
  - List all registered sources and show active source

### Command Line Usage

**List all available sources:**

```bash
ros2 service call /get_input_sources trajectory_manager_msgs/srv/GetInputSources
```

**Switch to a different source:**

```bash
ros2 service call /switch_input_source trajectory_manager_msgs/srv/SwitchInputSource "{source_name: 'velocity_source'}"
```

## Supported Input Types

### Pose Sources
- **PoseStamped**: Provides position and orientation data
- **Pose**: Simple pose without timestamp
- **InteractiveMarkerFeedback**: Interactive marker poses

### Motion Sources
- **TwistStamped (Velocity Mode)**: Direct velocity data access
- **TwistStamped (Acceleration Mode)**: Direct acceleration data access

### MoveIt2 Integration
- **MoveIt2TrajectoryAdapter**: Integration with MoveIt2 trajectory planning

## API Reference

### TrajectoryManager Class

**Constructor:**
```cpp
template<typename NodeType>
TrajectoryManager(std::shared_ptr<NodeType> node_handle)
```

**Key Methods:**
- `void setActiveSource(const std::string& source_name)` - Switch active input source
- `Eigen::Isometry3d getNextCartesianPose()` - Get next desired pose
- `std::vector<Eigen::Isometry3d> getNextCartesianPoses(int count, double dt)` - Get multiple poses
- `Eigen::Vector6d getNextCartesianVelocity()` - Get next desired velocity
- `Eigen::Vector6d getNextCartesianAcceleration()` - Get next desired acceleration

## Package Structure

```
trajectory_manager/
├── include/
│   ├── trajectory_manager.hpp          # Main manager class
│   ├── trajectory_input_source.hpp     # Base interface
│   ├── msg_source_input.hpp            # Message-based sources
│   ├── templated_msg_source_input.hpp  # Template message sources
│   ├── twist_stamped_source_input.hpp  # TwistStamped specialization
│   └── moveit2_trajectory_adapter.hpp  # MoveIt2 integration
├── src/
│   ├── trajectory_manager.cpp          # Implementation
│   └── twist_stamped_source_input.cpp  # TwistStamped implementation
└── README.md
```

## License

Apache-2.0
