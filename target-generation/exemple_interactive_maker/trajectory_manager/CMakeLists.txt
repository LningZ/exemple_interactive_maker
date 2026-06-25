cmake_minimum_required(VERSION 3.5)
project(trajectory_manager)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(moveit2_trajectory QUIET)
find_package(trajectory_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(trajectory_manager_msgs REQUIRED)

# Include directories
include_directories(include)

# Create library
add_library(${PROJECT_NAME}_lib SHARED
  src/trajectory_manager.cpp
  src/twist_stamped_source_input.cpp
  src/multi_source_trajectory_manager.cpp
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  std_msgs
  visualization_msgs
  trajectory_msgs
  control_msgs
  tf2_eigen
  Eigen3
  trajectory_manager_msgs
)

if(moveit2_trajectory_FOUND)
  ament_target_dependencies(${PROJECT_NAME}_lib
    moveit2_trajectory
  )
  target_compile_definitions(${PROJECT_NAME}_lib PUBLIC
    TRAJECTORY_MANAGER_HAS_MOVEIT2_TRAJECTORY
  )
endif()

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

target_compile_definitions(${PROJECT_NAME}_lib PUBLIC ${EIGEN3_CFLAGS_OTHER})

add_executable(multi_source_trajectory_manager_node
  src/multi_source_trajectory_manager_node.cpp
)
target_link_libraries(multi_source_trajectory_manager_node
  ${PROJECT_NAME}_lib
)
ament_target_dependencies(multi_source_trajectory_manager_node
  rclcpp
  geometry_msgs
  std_msgs
  visualization_msgs
)

add_executable(interactive_marker_pose_publisher_node
  src/interactive_marker_pose_publisher_node.cpp
)
ament_target_dependencies(interactive_marker_pose_publisher_node
  rclcpp
  visualization_msgs
  interactive_markers
)

add_executable(interactive_marker_pose_receiver_node
  src/interactive_marker_pose_receiver_node.cpp
)
target_link_libraries(interactive_marker_pose_receiver_node
  ${PROJECT_NAME}_lib
)
ament_target_dependencies(interactive_marker_pose_receiver_node
  rclcpp
  visualization_msgs
)

install(
  TARGETS ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}_lib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS
    interactive_marker_pose_publisher_node
    interactive_marker_pose_receiver_node
    multi_source_trajectory_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/ DESTINATION include)

install(
  DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

# Export information
ament_export_targets(export_${PROJECT_NAME}_lib HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2_eigen
  Eigen3
  trajectory_manager_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_multi_source_trajectory_manager
    test/test_multi_source_trajectory_manager.cpp
  )
  target_include_directories(test_multi_source_trajectory_manager PRIVATE
    include
  )
  ament_target_dependencies(test_multi_source_trajectory_manager
    rclcpp
    geometry_msgs
    std_msgs
    visualization_msgs
    trajectory_manager_msgs
  )
  target_link_libraries(test_multi_source_trajectory_manager
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_interactive_marker_trajectory_receiver
    test/test_interactive_marker_trajectory_receiver.cpp
  )
  target_include_directories(test_interactive_marker_trajectory_receiver PRIVATE
    include
  )
  ament_target_dependencies(test_interactive_marker_trajectory_receiver
    rclcpp
    visualization_msgs
  )
  target_link_libraries(test_interactive_marker_trajectory_receiver
    ${PROJECT_NAME}_lib
  )

  add_test(
    NAME test_interactive_marker_demo_contract
    COMMAND python3
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_interactive_marker_demo_contract.py
      ${CMAKE_CURRENT_SOURCE_DIR}
  )
  set_tests_properties(test_interactive_marker_demo_contract PROPERTIES
    TIMEOUT 10
  )
endif()

ament_package()
