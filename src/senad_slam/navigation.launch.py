"""Supply map and both TF links, optionally start Nav2 without AMCL."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    params = {key: float(arg(key)) for key in ("laser_x", "laser_y", "laser_yaw")}
    params.update(map_yaml=arg("map_yaml"), laser_frame=arg("laser_frame"))
    actions = [Node(package="senad_slam", executable="senad_node", parameters=[params],
                    remappings=[("senad/odom", "odom")], output="screen")]
    if arg("nav2_params"):
        path = os.path.join(get_package_share_directory("nav2_bringup"),
                            "launch", "navigation_launch.py")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={"params_file": arg("nav2_params"), "autostart": "false",
                              "use_composition": "False"}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_yaml"),
        DeclareLaunchArgument("laser_frame", default_value="laser"),
        DeclareLaunchArgument("laser_x", default_value="0.0"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0"),
        DeclareLaunchArgument("nav2_params", default_value=""),
        OpaqueFunction(function=start),
    ])
