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
Cartographer 2D 纯定位 (localization) - shunfeng bag (ROS 2 Foxy)

由 ROS 1 的 shunfeng_2d_localization.launch 适配而来。

两种用法:
  方式A: 直接用 launch:
    ros2 launch cartographer_ros shunfeng_2d_localization.launch.py
    ros2 launch cartographer_ros shunfeng_2d_localization.launch.py rate:=5.0
    ros2 launch cartographer_ros shunfeng_2d_localization.launch.py play_bag:=false

  方式B: 手动播包 (play_bag:=false), 另开终端:
    ros2 bag play /home/senad/ros2_bags/shunfeng_ros2

重定位: 另开终端发布 /initialpose:
  ros2 topic pub --once /initialpose \\
      geometry_msgs/msg/PoseWithCovarianceStamped \\
      '{header: {frame_id: map}, pose: {pose: {position: {x: 1.0, y: 2.0}, \\
        orientation: {z: 0.0, w: 1.0}}}}'

注意 (ROS 1 -> ROS 2 Foxy 差异):
  1. ROS 1 用 <rosparam param="/cartographer_node/rosconsole/logger_level/tf2">
     屏蔽 tf2 警告刷屏。ROS 2 里**没有等价的可用写法**: Foxy 的
     `--ros-args --log-level tf2:=ERROR` 只接受单个严重级别, 传
     `tf2:=ERROR` 会报 RCLInvalidROSArgsError; 而 `-r __log_level:=error`
     在 Foxy 的解析器里也不被接受。实测这些 "TF_OLD_DATA ignoring data
     from the past" 只是 bag 时间戳噪声 (静态 TF 时间戳为 0), 不影响建图,
     所以这里不再屏蔽。
  2. 开机初始位姿 set_inital_pose_* 现在是 cartographer_node 的节点参数
     (launch 里通过 parameters 传入), 不再是全局 ROS 参数。
     lua 里 pure_location_mode=true 时节点自身也会订阅 /initialpose 做
     重定位; 这与独立的 relocalizer 节点功能重叠, 二选一即可, 同时跑会
     对同一个 /initialpose 各触发一次。
  3. 回放默认使用 /clock。实车设置 play_bag:=false use_sim_time:=false。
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
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cartographer_ros_share = get_package_share_directory('cartographer_ros')
    configuration_directory = os.path.join(cartographer_ros_share,
                                           'configuration_files')

    # bag 与配置
    bag_filename = LaunchConfiguration('bag_filename')
    configuration_basename = LaunchConfiguration('configuration_basename')
    # 已保存的全局地图 (pbstream)
    load_state_filename = LaunchConfiguration('load_state_filename')
    # 全局栅格地图 PGM (不含扩展名), 非空时启用全局定位
    global_map_pgm = LaunchConfiguration('global_map_pgm')
    minloglevel = LaunchConfiguration('minloglevel')
    rate = LaunchConfiguration('rate')
    play_bag = LaunchConfiguration('play_bag')

    # 开机初始位姿 (map 系)
    set_inital_pose_x = LaunchConfiguration('set_inital_pose_x')
    set_inital_pose_y = LaunchConfiguration('set_inital_pose_y')
    set_inital_pose_z = LaunchConfiguration('set_inital_pose_z')
    set_inital_pose_ox = LaunchConfiguration('set_inital_pose_ox')
    set_inital_pose_oy = LaunchConfiguration('set_inital_pose_oy')
    set_inital_pose_oz = LaunchConfiguration('set_inital_pose_oz')
    set_inital_pose_ow = LaunchConfiguration('set_inital_pose_ow')

    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_filename',
            default_value='/home/senad/ros2_bags/shunfeng_ros2',
            description='要播放的 ROS 2 bag 目录'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='shunfeng_2d_localization.lua',
            description='纯定位 lua 配置名'),
        DeclareLaunchArgument(
            'load_state_filename',
            default_value='/home/senad/cartographer_detailed_comments_ws/maps/shunfeng_map.pbstream',
            description='已保存的 pbstream 地图路径'),
        DeclareLaunchArgument(
            'global_map_pgm',
            default_value='/home/senad/cartographer_detailed_comments_ws/maps/shunfeng_map',
            description='全局栅格地图 PGM 路径 (不含扩展名), 仓库定位必须提供'),
        DeclareLaunchArgument(
            'minloglevel', default_value='0',
            description='glog 日志级别: 0=INFO 1=WARNING 2=ERROR'),
        DeclareLaunchArgument(
            'rate', default_value='1.0', description='bag 播放倍速'),
        DeclareLaunchArgument(
            'play_bag', default_value='true',
            description='是否由 launch 自动播放 bag (手动播包时设 false)'),

        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='回放使用 /clock，实车设为 false'),

        # 开机初始位姿默认值: 全 0 + ow=1 即 "从地图原点开始"
        DeclareLaunchArgument('set_inital_pose_x', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_y', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_z', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_ox', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_oy', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_oz', default_value='0.0'),
        DeclareLaunchArgument('set_inital_pose_ow', default_value='1.0'),

        DeclareLaunchArgument('guard', default_value='false',
                              description='开启短期局部图、跟踪歧义检查与停车候选搜索'),
        DeclareLaunchArgument('auto_reset', default_value='false',
                              description='允许通过验证的停车候选触发 /initialpose'),
        Node(
            package='carto_guard', executable='guard', output='screen',
            condition=IfCondition(LaunchConfiguration('guard')),
            parameters=[{
                'map_yaml': ParameterValue(global_map_pgm, value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'auto_reset': ParameterValue(LaunchConfiguration('auto_reset'), value_type=bool),
            }],
        ),

        # Cartographer 节点 (纯定位模式)
        # 说明: ROS 1 的 output="log" 在 ROS 2 里用 output='log' 等价;
        #       ROS 1 的 rosconsole 日志级别在 Foxy 没有可用等价写法
        #       (见文件头第 1 条), 故不传日志级别参数。
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='log',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                # 开机初始位姿 (AGV 定制): cartographer_node 启动时读取,
                # 按 map 系绝对位姿传入，节点根据 pbstream 轨迹换算
                'set_inital_pose_x': ParameterValue(set_inital_pose_x, value_type=float),
                'set_inital_pose_y': ParameterValue(set_inital_pose_y, value_type=float),
                'set_inital_pose_z': ParameterValue(set_inital_pose_z, value_type=float),
                'set_inital_pose_ox': ParameterValue(set_inital_pose_ox, value_type=float),
                'set_inital_pose_oy': ParameterValue(set_inital_pose_oy, value_type=float),
                'set_inital_pose_oz': ParameterValue(set_inital_pose_oz, value_type=float),
                'set_inital_pose_ow': ParameterValue(set_inital_pose_ow, value_type=float),
            }],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
                ['--load_state_filename=', load_state_filename],
                '--load_frozen_state=true',
                ['--global_map_pgm=', global_map_pgm],
                ['--minloglevel=', minloglevel],
            ],
            remappings=[
                # 单激光 remap: cartographer 订阅 scan_1, 重映射到 bag 的 /scan
                ('scan_1', 'scan'),
                ('imu', 'imu'),
                ('odom', 'odom'),
            ],
        ),

        # 播放 bag (/clock 已写入 bag; play_bag:=false 时手动播放)
        #
        # ROS 2 适配 (关键): 必须带 --qos-profile-overrides-path。
        # /tf_static 是 latched 话题, 而 Foxy 的 `ros2 bag play` 默认用 volatile
        # QoS 回放, /tf_static 只发一次就没了, cartographer_node 就查不到
        # imu_link/laser_link, 纯定位完全无法启动。qos_overrides.yaml 强制
        # /tf_static 以 transient_local 回放。
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_filename, '--rate', rate,
                 '--qos-profile-overrides-path',
                 os.path.join(configuration_directory, 'qos_overrides.yaml')],
            output='log',
            condition=IfCondition(play_bag),
        ),
    ])
