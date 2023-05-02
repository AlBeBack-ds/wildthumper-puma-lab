#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from scipy import constants

from rcl_interfaces.msg import ParameterDescriptor, ParameterType

from geometry_msgs.msg import Vector3, Twist
from turtlesim.msg import Pose
from my_robot_interfaces.msg import TargetPosition

from std_srvs.srv import SetBool, Empty
from my_robot_interfaces.srv import AddPoint


POINT_MIN_POSITION = 0.5
POINT_MAX_POSITION = 10.5
CONTROL_PERIOD = 0.01
FIRE_DISTANCE_MIN = 0.1

DEFAULT_PATROL_SPEED = 0.5
DEFAULT_LINEAR_V_MIN = 0.1
DEFAULT_LINEAR_V_MAX = 1.0
DEFAULT_LINEAR_A_MAX = 1.0
DEFAULT_ROLL_MAX = math.pi / 4


class HunterNode(Node):
    def __init__(self):
        super().__init__('hunter')

        param_desc_patrol_speed = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                                      description='Average speed when patrolling from point to point')
        self.declare_parameter('patrol_speed', DEFAULT_PATROL_SPEED,
                               descriptor=param_desc_patrol_speed)
        param_desc_linear_v_min = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                                      description='Minimum linear speed')
        self.declare_parameter('linear_v_min', DEFAULT_LINEAR_V_MIN,
                               descriptor=param_desc_linear_v_min)
        param_desc_linear_v_max = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                                      description='Maximum linear speed')
        self.declare_parameter('linear_v_max', DEFAULT_LINEAR_V_MAX,
                               descriptor=param_desc_linear_v_max)
        param_desc_linear_a_max = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                                      description='Maximum linear acceleration')
        self.declare_parameter('linear_a_max', DEFAULT_LINEAR_A_MAX,
                               descriptor=param_desc_linear_a_max)
        param_desc_roll_max = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                                  description='Maximum roll angle (rad)')
        self.declare_parameter('roll_max', DEFAULT_ROLL_MAX,
                               descriptor=param_desc_roll_max)

        self.patrol_speed = self.get_parameter('patrol_speed').value
        self.linear_v_min = self.get_parameter('linear_v_min').value
        self.linear_v_max = self.get_parameter('linear_v_max').value
        self.linear_a_max = self.get_parameter('linear_a_max').value
        self.roll_max = self.get_parameter('roll_max').value

        self.timer_control = None

        self.started = False

        self.tan_roll_max = math.tan(self.roll_max)

        self.pos_obtained = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.linear_v = 0.0
        self.angular_v = 0.0

        self.target_locked = False
        self.target_angle = 0.0
        self.target_distance = 0.0

        self.points = []  # {'x':double, 'y':double}
        self.point_idx = 0

        # Topics read
        self.pose_subscriber = self.create_subscription(
            Pose, 'turtle1/pose', self.callback_pose, 10)
        self.nearest_target_subscriber = self.create_subscription(
            TargetPosition, 'nearest_target', self.callback_nearest_target, 10)
        # Services take
        self.fire_client = self.create_client(Empty, 'fire')
        # Services give
        self.start_server = self.create_service(
            SetBool, 'start', self.callback_start)
        self.add_mission_point_server = self.create_service(
            AddPoint, 'add_mission_point', self.callback_add_mission_point)
        # Topics write
        self.turtle_cmd_publisher = self.create_publisher(
            Twist, 'turtle1/cmd_vel', 10)

        self.get_logger().info('Python version has been started')

    def get_rad_min(self):
        return pow(self.linear_v, 2) / constants.g / self.tan_roll_max

    def control(self):
        if self.pos_obtained:
            if self.target_locked:
                # TODO: Go to target
                # self.fire()
                pass
            else:
                # TODO: Go to next point
                pass
            # self.publish_turtle_cmd(self, linear_x, linear_y, angular_z)

    # Topics read
    def callback_pose(self, msg: Pose):
        self.x = msg.x
        self.y = msg.y
        self.yaw = msg.theta
        self.linear_v = msg.linear_velocity
        self.angular_v = msg.angular_velocity
        self.pos_obtained = True

    def callback_nearest_target(self, msg: TargetPosition):
        self.target_angle = msg.rel_angle
        self.target_distance = msg.rel_distance
        self.target_locked = True

    # Services take
    def fire(self):
        if self.fire_client.service_is_ready():
            request = Empty.Request()
            self.fire_client.call_async(request)
        else:
            self.get_logger().warn('Server world not ready')

    # Services give
    def callback_start(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data and not self.started:
            self.timer_control = self.create_timer(
                CONTROL_PERIOD, self.control)
        if not request.data and self.timer_control is not None:
            self.destroy_timer(self.timer_control)
            self.timer_control = None
        self.started = request.data
        response.success = True
        response.message = 'Hunter started' if self.started else 'Hunter stopped'

    def callback_add_mission_point(self, request: AddPoint.Request, response: AddPoint.Response) -> AddPoint.Response:
        if request.point.x < POINT_MIN_POSITION or request.point.x > POINT_MAX_POSITION or \
                request.point.y < POINT_MIN_POSITION or request.point.y > POINT_MAX_POSITION:
            response.success = False
        else:
            self.points.append({'x': request.point.x, 'y': request.point.y})
            response.success = True
        return response

    # Topics write
    def publish_turtle_cmd(self, linear_x, linear_y, angular_z):
        msg = Twist()
        linear = Vector3()
        linear.x = linear_x
        linear.y = linear_y
        linear.z = 0.0
        msg.linear = linear
        angular = Vector3()
        angular.x = 0.0
        angular.y = 0.0
        angular.z = angular_z
        msg.angular = angular
        self.turtle_cmd_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HunterNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
