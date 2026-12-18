#!/usr/bin/env python3
import argparse
import json
from math import asin, atan2, cos, hypot, sin
from pathlib import Path
import subprocess
import sys
from time import monotonic
from typing import NamedTuple, Optional

import pexpect
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

from basic_robot.mobile_manipulator import DRIVES


class OdomSample(NamedTuple):
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    j1: Optional[float]
    speed: float


class Monitor(Node):
    def __init__(self):
        super().__init__('lab_monitor')
        self.odom = None
        self.joints = {}
        self.samples = []
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.create_subscription(Odometry, '/odom', self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.receive_joints,
                                 qos_profile_sensor_data)

    def receive_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def receive_odom(self, msg):
        self.odom = msg
        pose = msg.pose.pose
        q = pose.orientation
        roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        velocity = msg.twist.twist.linear
        self.samples.append(OdomSample(
            pose.position.x, pose.position.y, pose.position.z, roll, pitch, yaw,
            self.joints.get('j1'), hypot(velocity.x, velocity.y),
        ))

    def until(self, condition, timeout):
        end = monotonic() + timeout
        while monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def ready(self):
        return (self.odom is not None and DRIVES.keys() <= self.joints.keys()
                and self.transforms.can_transform('odom', 'link7', Time()))


def drive(console, monitor):
    console.expect([r'(?i)online system \d+', r'(?i)\bmanual>'], timeout=55)
    console.expect(r'(?i)EKF3 IMU[01] origin set', timeout=60)
    console.sendline('mode manual')
    console.expect(r'(?i)\bmanual>', timeout=20)
    for command in ('rc 1 1500', 'rc 3 1500', 'arm safetyoff'):
        console.sendline(command)
    for attempt in range(7):
        console.sendline('arm throttle')
        outcome = console.expect([r'(?i)\barmed\b',
                                  r'(?i)COMPONENT_ARM_DISARM: (?:FAILED|DENIED|TEMPORARILY_REJECTED)'],
                                 timeout=8)
        if outcome == 0:
            break
        if attempt == 6:
            raise RuntimeError(f'Rover was still unable to arm: {console.after}')
        monitor.until(lambda: False, 4.0)

    monitor.samples.clear()
    console.sendline('rc 3 1620')
    console.sendline('rc 1 1570')
    with subprocess.Popen(['ros2', 'run', 'basic_robot', 'demo_arm.py']) as arm:
        if not monitor.until(lambda: arm.poll() is not None, 36):
            arm.terminate()
            raise RuntimeError('Arm demonstration timed out')
        if arm.returncode:
            raise RuntimeError(f'Arm demonstration failed with return code {arm.returncode}')
    console.sendline('rc 3 1500')
    console.sendline('rc 1 1500')
    active = list(monitor.samples)
    monitor.until(lambda: False, 2.0)
    return active


def report(samples):
    assert len(samples) >= 20, 'Missing odometry samples'
    start = samples[0]
    distance = max(hypot(sample.x - start.x, sample.y - start.y) for sample in samples)
    heading_changes = (sample.yaw - start.yaw for sample in samples)
    yaw = max(abs(atan2(sin(delta), cos(delta))) for delta in heading_changes)
    max_tilt = max(max(abs(sample.roll), abs(sample.pitch)) for sample in samples)
    min_height = min(sample.z for sample in samples)
    j1_when_driving = [
        sample.j1 for sample in samples if sample.j1 is not None and sample.speed > 0.03
    ]
    assert len(j1_when_driving) >= 5, 'The chassis did not move while joint states were sampled'
    joint_range = max(j1_when_driving) - min(j1_when_driving)
    result = {
        'odom_samples': len(samples),
        'displacement_m': round(distance, 3),
        'yaw_change_rad': round(yaw, 3),
        'max_abs_roll_or_pitch_rad': round(max_tilt, 3),
        'min_base_z_m': round(min_height, 3),
        'j1_range_while_driving_rad': round(joint_range, 3),
        'tf_odom_to_link7': True,
    }
    print(json.dumps(result, indent=2), flush=True)
    assert distance > 0.20, f'Rover displacement {distance:.3f} m is too small'
    assert yaw > 0.10, f'Rover heading change {yaw:.3f} rad is too small'
    assert joint_range > 0.30, f'Only {joint_range:.3f} rad of arm motion during driving'
    assert max_tilt < 0.30 and min_height > 0.05, 'Rover lost stability'


def main():
    parser = argparse.ArgumentParser(description='Check Rover and Puma motion in the same Gazebo run.')
    parser.add_argument('--mavproxy', default='mavproxy.py')
    args = parser.parse_args()
    rclpy.init()
    monitor = Monitor()
    try:
        log_directory = Path('sitl')
        log_directory.mkdir(exist_ok=True)
        with pexpect.spawn(args.mavproxy, ['--master=tcp:127.0.0.1:5760',
                                             '--sitl=127.0.0.1:5501'],
                           cwd=str(log_directory), encoding='utf-8', timeout=20) as console:
            console.logfile_read = sys.stdout
            try:
                if not monitor.until(monitor.ready, 30):
                    raise RuntimeError('No live odometry, six arm joint states and odom → link7 TF')
                samples = drive(console, monitor)
                if not monitor.ready():
                    raise RuntimeError('Lost joint states or TF during the run')
                report(samples)
            finally:
                if console.isalive():
                    for command in ('rc 3 1500', 'rc 1 1500', 'disarm'):
                        console.sendline(command)
                    console.expect([r'(?i)\bdisarmed\b', pexpect.EOF, pexpect.TIMEOUT], timeout=2)
    finally:
        monitor.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
