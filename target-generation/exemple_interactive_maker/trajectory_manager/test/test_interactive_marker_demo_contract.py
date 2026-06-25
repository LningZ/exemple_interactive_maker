#!/usr/bin/env python3

import pathlib
import sys
import unittest


class InteractiveMarkerDemoContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if len(sys.argv) != 2:
            raise RuntimeError("expected package source directory argument")
        cls.package_dir = pathlib.Path(sys.argv[1])

    def test_launch_publishes_active_pose_topic(self):
        launch_text = (
            self.package_dir / "launch" / "interactive_marker_demo.launch.py"
        ).read_text()

        self.assertIn("interactive_marker_pose_publisher_node", launch_text)
        self.assertIn("multi_source_trajectory_manager_node", launch_text)
        self.assertNotIn("interactive_marker_pose_receiver_node", launch_text)
        self.assertIn("/trajectory_manager/active_pose", launch_text)

    def test_launch_provides_fixed_frame_tf(self):
        launch_text = (
            self.package_dir / "launch" / "interactive_marker_demo.launch.py"
        ).read_text()

        self.assertIn('package="tf2_ros"', launch_text)
        self.assertIn('executable="static_transform_publisher"', launch_text)
        self.assertIn('"world"', launch_text)
        self.assertIn('"map"', launch_text)

    def test_marker_body_can_be_dragged_directly(self):
        publisher_text = (
            self.package_dir / "src" / "interactive_marker_pose_publisher_node.cpp"
        ).read_text()
        compact_publisher_text = "".join(publisher_text.split())

        self.assertIn('control.name = "move_3d_body";', publisher_text)
        self.assertIn(
            "".join(
                (
                    "control.interaction_mode = "
                    "visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D;"
                ).split()
            ),
            compact_publisher_text,
        )


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
