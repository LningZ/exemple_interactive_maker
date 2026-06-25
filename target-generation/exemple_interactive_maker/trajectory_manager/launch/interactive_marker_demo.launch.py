from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz_config = PathJoinSubstitution([
        FindPackageShare("trajectory_manager"),
        "rviz",
        "interactive_marker_demo.rviz",
    ])

    return LaunchDescription([
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_to_map_tf",
            arguments=["0", "0", "0", "0", "0", "0", "world", "map"],
            output="screen",
        ),
        Node(
            package="trajectory_manager",
            executable="interactive_marker_pose_publisher_node",
            name="interactive_marker_pose_publisher",
            parameters=[{
                "marker_namespace": "interactive_markers",
                "frame_id": "map",
            }],
            output="screen",
        ),
        Node(
            package="trajectory_manager",
            executable="multi_source_trajectory_manager_node",
            name="multi_source_trajectory_manager",
            parameters=[{
                "interactive_marker_feedback_topic": "/interactive_markers/feedback",
                "active_pose_topic": "/trajectory_manager/active_pose",
                "active_source_topic": "/trajectory_manager/active_source",
                "output_frame_id": "map",
                "publish_period_ms": 20,
            }],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
