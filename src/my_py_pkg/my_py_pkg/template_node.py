#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from functools import partial

from rcl_interfaces.msg import ParameterDescriptor, ParameterType

from std_msgs.msg import Bool

from std_srvs.srv import SetBool

DEFAULT_VALUE = 0

DEFAULT_PERIOD = 1

DEFAULT_ARG = True

class TemplateNode(Node):
    def __init__(self):
        super().__init__('name')

        param_desc = ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER,
                                         description='Parameter description')
        self.declare_parameter('parameter', DEFAULT_VALUE,
                               descriptor=param_desc)

        # Topics write
        self.template_publisher = self.create_publisher(
            Bool, 'topic_write', 10)
        # Topics read
        self.template_subscriber = self.create_subscription(
            Bool, 'topic_read', self.callback_topic_read, 10)
        # Services give
        self.server = self.create_service(
            SetBool, 'service_give', self.callback_service_give)
        # Services take
        self.client = self.create_client(SetBool, 'service_take')
        while not self.client.wait_for_service(1):
            self.get_logger().warn('Waiting for server...')

        self.timer = self.create_timer(DEFAULT_PERIOD, partial(self.call, arg=DEFAULT_ARG))

        self.get_logger().info('Python version has been started')

    # Topics write
    def publish(self, arg):
        msg = Bool()
        msg.data = arg
        self.template_publisher.publish(msg)

    # Topics read
    def callback_topic_read(self, msg: Bool):
        pass

    # Services give
    def callback_service_give(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        return response

    # Services take
    def call(self, arg):
        if self.client.service_is_ready():
            request = SetBool.Request()
            future = self.client.call_async(request)
            future.add_done_callback(
                partial(self.callback_call, arg=request.data))
        else:
            self.get_logger().warn('Server not ready')

    def callback_call(self, future, arg):
        try:
            response = future.result()
            self.get_logger().info(response.message)
        except Exception as e:
            self.get_logger().error('Server call failed %r' % (e, ))


def main(args=None):
    rclpy.init(args=args)
    node = TemplateNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
