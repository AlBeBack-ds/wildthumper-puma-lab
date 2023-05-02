#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from functools import partial

from std_msgs.msg import String

from std_srvs.srv import SetBool, Trigger
from my_robot_interfaces.srv import AddPoint


POINT_MIN_POSITION = 0.5
POINT_MAX_POSITION = 10.5


class OperatorNode(Node):
    def __init__(self):
        super().__init__('operator')

        # Topics read
        self.hit_subscriber = self.create_subscription(
            String, 'hit', self.callback_hit, 10)
        # Services take
        self.enable_client = self.create_client(SetBool, 'enable')
        self.start_client = self.create_client(SetBool, 'start')
        self.add_mission_point_client = self.create_client(AddPoint, 'add_mission_point')
        self.new_target_client = self.create_client(Trigger, 'new_target')
        # Services give

        # Topics write

        # TODO: Load points to hunter, start hunter, wait for some time and enable world

        self.get_logger().info('Python version has been started')

    # Topics read
    def callback_hit(self, msg: String):
        self.get_logger().info('Hit {}'.format(msg.data))

    # Services take
    def enable(self):
        if self.enable_client.service_is_ready():
            request = SetBool.Request()
            request.data = True
            future = self.enable_client.call_async(request)
            future.add_done_callback(self.callback_enable)
        else:
            self.get_logger().warn('Server world not ready')

    def callback_enable(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('World enabled')
        except Exception as e:
            self.get_logger().error('Server world call failed %r' % (e, ))

    def start(self):
        if self.start_client.service_is_ready():
            request = SetBool.Request()
            request.data = True
            future = self.start_client.call_async(request)
            future.add_done_callback(self.callback_start)
        else:
            self.get_logger().warn('Server hunter not ready')

    def callback_start(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('Hunter started')
        except Exception as e:
            self.get_logger().error('Server hunter call failed %r' % (e, ))

    def add_mission_point(self, x, y):
        if self.add_mission_point_client.service_is_ready():
            request = AddPoint.Request()
            request.point.x = x
            request.point.y = y
            request.point.z = 0.0
            future = self.add_mission_point_client.call_async(request)
            future.add_done_callback(partial(self.callback_add_mission_point, x=x, y=y))
        else:
            self.get_logger().warn('Server hunter not ready')

    def callback_add_mission_point(self, future, x, y):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('Mission point added')
            else:
                self.get_logger().error('Mission point [{}, {}] out of reach'.format(x, y))
        except Exception as e:
            self.get_logger().error('Server hunter call failed %r' % (e, ))

    def new_target(self):
        if self.new_target_client.service_is_ready():
            request = Trigger.Request()
            future = self.new_target_client.call_async(request)
            future.add_done_callback(self.callback_new_target)
        else:
            self.get_logger().warn('Server world not ready')

    def callback_new_target(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('New target disposed')
            else:
                self.get_logger().error('Target not disposed')
        except Exception as e:
            self.get_logger().error('Server world call failed %r' % (e, ))


def main(args=None):
    rclpy.init(args=args)
    node = OperatorNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
