# Copyright 2016 The Cartographer Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Cartographer 2D SLAM 建图 - shunfeng bag (ROS 2 Foxy)

由 ROS 1 的 shunfeng_2d.launch 适配而来。

数据包话题:
  /scan      sensor_msgs/msg/LaserScan   (~30Hz)  主激光 (实际只用这一个)
  /scan_2    sensor_msgs/msg/LaserScan   (~30Hz)  第二激光 (已停用, 见 lua)
  /imu       sensor_msgs/msg/Imu         (~200Hz)
  /odom      nav_msgs/msg/Odometry       (~150Hz) (绝对里程计, use_odometry=false)
  /tf        tf2_msgs/msg/TFMessage
  /tf_static tf2_msgs/msg/TFMessage
  /clock     rosgraph_msgs/msg/Clock     (转换 bag 时注入, 提供仿真时间)

先转换 bag (只需做一次):
  python3 scripts/ros1_bag_to_ros2.py /home/senad/shunfeng.bag \\
      /home/senad/ros2_bags/shunfeng_ros2

用法:
  ros2 launch cartographer_ros shunfeng_2d.launch.py
  ros2 launch cartographer_ros shunfeng_2d.launch.py rate:=5.0
  ros2 launch cartographer_ros shunfeng_2d.launch.py use_rviz:=false
  ros2 launch cartographer_ros shunfeng_2d.launch.py play_bag:=false   # 手动播包

注意 (ROS 1 -> ROS 2 Foxy 差异):
  1. Foxy 的 `ros2 bag play` 没有 --clock 参数, 也不会发布 /clock,
     所以 /clock 在 bag 转换阶段就被写进 bag (见上面的转换命令),
     播放时仿真时间自然推进。
  2. launch 参数不再是全局 ROS 参数, 而是通过 parameters=[{...}] 传给
     具体节点 (cartographer_node 已开启
     automatically_declare_parameters_from_overrides)。
  3. ROS 2 里 `ros2 bag play` 是 CLI 动词而非可执行文件, launch 里用
     `ros2` + `bag play` 参数组合启动。
  4. 长跑时建议设 ROS_DOMAIN_ID 隔离: 建图和重定位测试若同处默认域 0,
     测试脚本的 start_trajectory 可能落到正在建图的节点上, 多出幽灵轨迹,
     导致存出的 pbstream 不完整。例如建图用
     `ROS_DOMAIN_ID=7 ros2 launch ...`, 测试用默认域。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    cartographer_ros_share = get_package_share_directory('cartographer_ros')
    configuration_directory = os.path.join(cartographer_ros_share,
                                           'configuration_files')

    bag_filename = LaunchConfiguration('bag_filename')
    configuration_basename = LaunchConfiguration('configuration_basename')
    rate = LaunchConfiguration('rate')
    use_rviz = LaunchConfiguration('use_rviz')
    play_bag = LaunchConfiguration('play_bag')
    minloglevel = LaunchConfiguration('minloglevel')

    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_filename',
            default_value='/home/senad/ros2_bags/shunfeng_ros2',
            description='要播放的 ROS 2 bag 目录 (由 ros1_bag_to_ros2.py 生成)'),
        DeclareLaunchArgument(
            'configuration_basename', default_value='shunfeng_2d.lua',
            description='cartographer_ros/configuration_files 下的 lua 配置名'),
        DeclareLaunchArgument(
            'rate', default_value='1.0', description='bag 播放倍速'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动 rviz2 (无头环境设为 false)'),
        DeclareLaunchArgument(
            'play_bag', default_value='true',
            description='是否由 launch 自动播放 bag'),
        DeclareLaunchArgument(
            'minloglevel', default_value='0',
            description='glog 日志级别: 0=INFO 1=WARNING 2=ERROR'),

        # Cartographer 节点 (建图配置: num_laser_scans=1 -> 只订阅 scan_1)
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='log',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
                ['--minloglevel=', minloglevel],
            ],
            remappings=[
                # 单激光 remap: cartographer 订阅 scan_1, 重映射到 bag 的 /scan
                ('scan_1', 'scan'),
                ('scan_2', 'scan_2'),
                ('imu', 'imu'),
                ('odom', 'odom'),
            ],
        ),

        # 占用栅格地图发布 (可选, 用于 rviz 显示)
        # 可执行文件名与 ROS 1 一致, 带 cartographer_ 前缀
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='log',
            parameters=[{'use_sim_time': True}],
            arguments=['-resolution', '0.05'],
        ),

        # RViz2 可视化 (use_rviz:=false 时不启动)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='log',
            parameters=[{'use_sim_time': True}],
            arguments=['-d', PathJoinSubstitution([
                configuration_directory, 'demo_2d_ros2.rviz'])],
            condition=IfCondition(use_rviz),
        ),

        # 播放 bag (/clock 已写入 bag)
        #
        # ROS 2 适配 (关键): 必须带 --qos-profile-overrides-path.
        # /tf_static 是 latched 话题, 而 Foxy 的 `ros2 bag play` 默认用
        # volatile QoS 回放, /tf_static 只在回放瞬间发一次就没了;
        # cartographer_node 启动稍晚就永久收不到静态 TF, 于是所有点云都
        # 因查不到 imu_link/laser_link 而失败:
        #   Warning: Invalid frame ID "imu_link" passed to canTransform ...
        # 建图完全无法进行。qos_overrides.yaml 强制 /tf_static 以
        # transient_local 回放, 复现 ROS 1 `rosbag play` 的 latched 语义。
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_filename,
                 '--rate', rate,
                 '--qos-profile-overrides-path',
                 os.path.join(configuration_directory, 'qos_overrides.yaml')],
            output='log',
            condition=IfCondition(play_bag),
        ),
    ])
