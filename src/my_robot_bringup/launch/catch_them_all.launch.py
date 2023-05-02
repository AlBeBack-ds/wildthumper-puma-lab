from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        parameters=[
            {'background_r': 135},
            {'background_g': 206},
            {'background_b': 235}
        ]
    )

    world_node = Node(
        package='catch_them_all_py_pkg',
        executable='world_node',
        parameters=[
            {'auto_generate': True},
            {'period': 3.0},
            {'visible_range': 2.0}
        ],
        arguments= [
            "--ros-args",
            "--log-level",
            ["world_node:=", 'debug'],
        ]
    )

    hunter_node = Node(
        package='catch_them_all_py_pkg',
        executable='hunter_node',
        parameters=[
            {'patrol_speed': 0.5},
            {'linear_v_min': 0.1},
            {'linear_v_max': 1.0},
            {'linear_a_max': 1.0}
        ],
        arguments= [
            "--ros-args",
            "--log-level",
            ["hunter_node:=", 'debug'],
        ]
    )

    detector_node = Node(
        package='catch_them_all_py_pkg',
        executable='detector_node',
        parameters=[
            {'error': 0.1}
        ],
        arguments= [
            "--ros-args",
            "--log-level",
            ["detector_node:=", 'DEBUG'],
        ]
    )

    operator_node = Node(
        package='catch_them_all_py_pkg',
        executable='operator_node',
        arguments= [
            "--ros-args",
            "--log-level",
            ["operator_node:=", 'debug'],
        ]
    )

    ld.add_action(turtlesim_node)
    ld.add_action(world_node)
    ld.add_action(hunter_node)
    ld.add_action(detector_node)
    ld.add_action(operator_node)

    return ld
