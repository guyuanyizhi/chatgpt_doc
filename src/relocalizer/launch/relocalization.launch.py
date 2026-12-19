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
重定位演示 launch (ROS 2 Foxy)

由 ROS 1 的 relocalizer/launch/relocalization.launch 适配而来。

流程:
  1. cartographer_node 以纯定位模式启动, 加载已有 pbstream 地图
  2. relocalizer_node 订阅 /initialpose, 收到后:
       结束当前轨迹 -> start_trajectory(use_initial_pose=true)
     即以该位姿为初值在全局地图中重新定位
  3. 发布 /initialpose 触发重定位:
       ros2 topic pub --once /initialpose \\
         geometry_msgs/msg/PoseWithCovarianceStamped \\
         '{header: {frame_id: map}, \\
           pose: {pose: {position: {x: 12.0, y: 3.0, z: 0.0}, \\
                         orientation: {z: 0.0, w: 1.0}}}}'

用法:
  ros2 launch relocalizer relocalization.launch.py
  ros2 launch relocalizer relocalization.launch.py play_bag:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cartographer_ros_share = get_package_share_directory('cartographer_ros')
    configuration_directory = os.path.join(cartographer_ros_share,
                                           'configuration_files')
    qos_overrides = os.path.join(configuration_directory, 'qos_overrides.yaml')

    load_state_filename = LaunchConfiguration('load_state_filename')
    configuration_basename = LaunchConfiguration('configuration_basename')
    bag_filename = LaunchConfiguration('bag_filename')
    play_bag = LaunchConfiguration('play_bag')
    relative_to_trajectory_id = LaunchConfiguration(
        'relative_to_trajectory_id')
    finish_previous_trajectory = LaunchConfiguration(
        'finish_previous_trajectory')
    global_map_pgm = LaunchConfiguration('global_map_pgm')

    return LaunchDescription([
        DeclareLaunchArgument(
            'load_state_filename',
            default_value='/home/senad/cartographer_detailed_comments_ws/maps/shunfeng_map.pbstream',
            description='已建好的 pbstream 地图'),
        # 全局栅格地图 PGM (不含扩展名): 非空时启用全局定位
        # (每帧点云在全局地图上暴力搜索匹配打分, 分数高用全局定位, 低用局部定位)。
        # 由 save_map.sh 从 pbstream 导出, 与 load_state_filename 配套使用。
        # ROS 1 的 shunfeng_2d_localization.launch 就是靠这个参数开全局定位,
        # 纯定位/重定位场景必须加载, 否则退化到只靠局部匹配。
        DeclareLaunchArgument(
            'global_map_pgm',
            default_value='/home/senad/cartographer_detailed_comments_ws/maps/shunfeng_map',
            description='全局栅格地图 PGM 路径 (不含扩展名), 空则关闭全局定位'),
        # 注意: 默认用 shunfeng_2d_relocalization.lua, 而不是
        # shunfeng_2d_localization.lua —— 后者 pure_location_mode=true,
        # cartographer_node 自己也会订阅 /initialpose, 与下面的独立
        # relocalizer 节点形成双消费者竞争 (同一个 /initialpose 各建一条轨迹)。
        # 派生文件只把该开关改为 false, 其余参数完全相同。
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='shunfeng_2d_relocalization.lua',
            description='纯定位 lua 配置 (配合独立 relocalizer, 须 pure_location_mode=false)'),
        DeclareLaunchArgument(
            'bag_filename',
            default_value='/home/senad/ros2_bags/shunfeng_ros2',
            description='要回放的 ROS 2 bag 目录'),
        DeclareLaunchArgument(
            'play_bag', default_value='true',
            description='是否由 launch 自动播放 bag'),
        # 注意: 默认值与 AGV 原始 ROS 1 launch
        # (spaces/cartographer_ws/src/relocalizer/launch/relocalization.launch)
        # 逐字对齐 —— 那里显式写的是 relative_to_trajectory_id=0 /
        # finish_previous_trajectory=false。
        #
        # 不能沿用上游 relocalizer 的 -1/true 默认值: -1 会被原样发给
        # start_trajectory, 服务端直接回
        # "Trajectory -1 doesn't exist." 而拒绝; 设成 0 表示新轨迹相对
        # 轨迹 0 (即已加载的 pbstream 那条) 起始, 这才是纯定位重定位的语义。
        DeclareLaunchArgument(
            'relative_to_trajectory_id', default_value='0',
            description='相对哪条轨迹启动; 纯定位场景固定用 0'),
        DeclareLaunchArgument(
            'finish_previous_trajectory', default_value='false',
            description='收到 /initialpose 时是否先冻结当前轨迹 (纯定位下否)'),

        # Cartographer 纯定位节点 (加载已有地图)
        #
        # 关键: -start_trajectory_with_default_topics=false
        # cartographer_node 默认 (true) 会在启动时就用默认话题建一条轨迹,
        # 从而**占住** scan_1/imu/odom; 之后 relocalizer 再调
        # start_trajectory 就会被服务端拒绝:
        #     "Topics are already used by another trajectory."
        # 本 launch 的重定位完全由 relocalizer 触发, 因此必须关掉这条默认轨迹,
        # 让 relocalizer 成为唯一建轨迹的人。ROS 1 侧由脚本传同样的开关。
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='log',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
                '-load_state_filename', load_state_filename,
                '-global_map_pgm', global_map_pgm,
                # 注意 gflags 布尔标志必须写成 `-flag=false` 单 token 形式!
                # 写成 `-flag`, `false` 两个 token 时, gflags 会把 -flag 当成
                # 独立的布尔开关直接置 true, 后面的 `false` 被当作位置参数,
                # 于是开关**根本没被关掉** (实测默认轨迹照旧创建, relocalizer
                # 随后仍然撞上 "Topics are already used by another trajectory")。
                '-start_trajectory_with_default_topics=false',
            ],
            remappings=[
                ('scan_1', 'scan'),
                ('imu', 'imu'),
                ('odom', 'odom'),
            ],
        ),

        # 占用栅格地图发布 (可执行文件名与 ROS 1 一致, 带 cartographer_ 前缀)
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='log',
            parameters=[{'use_sim_time': True}],
            arguments=['-resolution', '0.05'],
        ),

        # ★ 重定位触发节点: 订阅 /initialpose,
        #   收到后调用 start_trajectory(use_initial_pose=true)
        Node(
            package='relocalizer',
            executable='relocalizer_node',
            name='relocalizer_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'configuration_directory': configuration_directory,
                'configuration_basename': configuration_basename,
                'relative_to_trajectory_id': relative_to_trajectory_id,
                'finish_previous_trajectory': finish_previous_trajectory,
            }],
        ),

        # 播放 bag
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_filename,
                 '--qos-profile-overrides-path', qos_overrides],
            output='log',
            condition=IfCondition(play_bag),
        ),
    ])
