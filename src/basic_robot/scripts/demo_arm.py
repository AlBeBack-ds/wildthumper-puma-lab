#!/usr/bin/env python3
"""Move the arm through the demonstration poses and check Gazebo feedback."""
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from basic_robot.mobile_manipulator import DRIVES, command_topic


POSES = (
    (0.45, 0.30, -0.24, 0.50, -0.32, 0.55),
    (-0.45, 0.12, 0.38, -0.40, 0.34, -0.50),
    (0, 0, 0, 0, 0, 0),
)


class ArmDemo(Node):
    def __init__(self):
        super().__init__('arm_demo')
        self.positions = {}
        self.sample_time = 0.0
        self.command_publishers = {
            joint: self.create_publisher(Float64, command_topic(joint), 10)
            for joint in DRIVES
        }
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.read, qos_profile_sensor_data
        )

    def read(self, message):
        self.positions = dict(zip(message.name, message.position))
        self.sample_time = monotonic()

    def move(self, positions):
        goal = dict(zip(DRIVES, positions))
        deadline = monotonic() + 10
        next_command = 0.0
        settled_since = None
        while rclpy.ok() and monotonic() < deadline:
            now = monotonic()
            if now >= next_command:
                for joint, position in goal.items():
                    self.command_publishers[joint].publish(Float64(data=float(position)))
                next_command = now + 0.20
            rclpy.spin_once(self, timeout_sec=0.05)
            if monotonic() - self.sample_time < 0.5 and all(
                joint in self.positions and abs(self.positions[joint] - position) < 0.08
                for joint, position in goal.items()
            ):
                if settled_since is None:
                    settled_since = monotonic()
                elif monotonic() - settled_since >= 0.50:
                    measured = ', '.join(f'{joint}={self.positions[joint]:+.3f}' for joint in goal)
                    self.get_logger().info(f'Pose reached [rad]: {measured}')
                    return
            else:
                settled_since = None
        raise RuntimeError(f'Joint-state feedback did not reach {goal}; measured {self.positions}')


def main():
    rclpy.init()
    node = ArmDemo()
    try:
        for pose in POSES:
            node.move(pose)
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
