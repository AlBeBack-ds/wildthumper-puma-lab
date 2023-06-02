import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Set the path to the Gazebo ROS package
    pkg_gazebo_ros = FindPackageShare(package="ros_gz_sim").find("ros_gz_sim")

    # Set the path to this package.
    pkg_share = FindPackageShare(package="basic_mobile_robot").find("basic_mobile_robot")

    # Set the path to the world file
    world_file_name = "smalltown.world"
    world_path = os.path.join(
        pkg_share, "worlds/basic_mobile_bot_world", world_file_name
    )

    # Set the path to the SDF model files.
    pkg_models_path = os.path.join(pkg_share, "models")
    os.environ["IGN_GAZEBO_RESOURCE_PATH"] += os.pathsep + pkg_models_path

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch/gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-v 4 -r " + world_path}.items(),
    )

    ld = LaunchDescription()

    ld.add_action(gazebo_launch)

    return ld
