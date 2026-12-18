"""Start the integrated rover and arm; use the launch arguments on headless hosts."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess,
    LogInfo, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from basic_robot.mobile_manipulator import (
    DRIVES, JOINT_STATES, ODOM, ODOM_TF, WORLD,
    build_model, command_topic, description_for_rviz, write_world,
)


def start(context):
    share = Path(get_package_share_directory('basic_robot'))
    model = build_model(share)
    description = description_for_rviz(model)
    scratch = TemporaryDirectory(prefix='wildthumper-puma-')
    world_file = Path(scratch.name) / 'lab.sdf'
    write_world(share, model, world_file)

    gz_args = ['gz', 'sim', '-r', '-v', '3']
    if LaunchConfiguration('gz_gui').perform(context) == 'false':
        gz_args.append('-s')
    else:
        render_engine = LaunchConfiguration('gz_gui_engine').perform(context)
        if render_engine:
            gz_args.extend(['--render-engine-gui', render_engine])
    gazebo = ExecuteProcess(cmd=[*gz_args, str(world_file)], name='gazebo', output='screen')

    clock = f'/world/{WORLD}/clock'
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            f'{clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            f'{JOINT_STATES}@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'{ODOM}@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'{ODOM_TF}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            *[f'{command_topic(joint)}@std_msgs/msg/Float64]gz.msgs.Double'
              for joint in DRIVES],
        ],
        remappings=[(clock, '/clock'), (JOINT_STATES, '/joint_states'),
                    (ODOM, '/odom'), (ODOM_TF, '/tf')],
        output='screen',
    )
    robot_state = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': description}],
        output='screen',
    )
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', str(share / 'rviz/mobile_manipulator.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(share / 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(share.parent)),
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=lambda _: scratch.cleanup())]
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo exited'))],
        )),
        gazebo, bridge, robot_state, rviz,
    ]
    script = LaunchConfiguration('sitl_script').perform(context)
    if script:
        sitl = ExecuteProcess(cmd=[script, '--no-mavproxy'], name='rover_sitl', output='screen')
        actions += [
            RegisterEventHandler(OnProcessExit(
                target_action=sitl,
                on_exit=[EmitEvent(event=Shutdown(reason='Rover SITL exited'))],
            )),
            sitl,
        ]
    else:
        actions.append(LogInfo(msg='Start ./sitl-start.sh for the interactive Rover console.'))
    return actions


def generate_launch_description():
    plugin_path = os.environ.get('ARDUPILOT_GAZEBO_PLUGIN_PATH')
    actions = [
        DeclareLaunchArgument('gz_gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gz_gui_engine', default_value='', choices=['', 'ogre', 'ogre2']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('sitl_script', default_value='', description='Path to sitl-start.sh'),
    ]
    if plugin_path:
        actions.append(AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_path))
    return LaunchDescription([*actions, OpaqueFunction(function=start)])
