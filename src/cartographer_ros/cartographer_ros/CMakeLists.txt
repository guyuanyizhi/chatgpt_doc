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

add_executable(cartographer_node
  node_main.cc)
target_include_directories(cartographer_node SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_node ${PROJECT_NAME})
ament_target_dependencies(cartographer_node
  rclcpp
)

add_executable(cartographer_occupancy_grid_node
  occupancy_grid_node_main.cc)
target_include_directories(cartographer_occupancy_grid_node SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_occupancy_grid_node ${PROJECT_NAME})
ament_target_dependencies(cartographer_occupancy_grid_node
  cartographer_ros_msgs
  nav_msgs
  rclcpp
)

# ROS 2 适配: AGV 纯定位/重定位时, cartographer_node 只输出定位结果, 不给整张
# 静态底图; rviz 上的 /map 底图由这个节点从 pbstream 里把已建好的子图拼出来
# 一次性发布 (latched)。ROS 1 版本一直有, 移植时不能漏, 否则定位模式没有底图。
add_executable(cartographer_pbstream_map_publisher
  pbstream_map_publisher_main.cc)
target_include_directories(cartographer_pbstream_map_publisher SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_pbstream_map_publisher ${PROJECT_NAME})
ament_target_dependencies(cartographer_pbstream_map_publisher
  cartographer_ros_msgs
  nav_msgs
  rclcpp
)

# ROS 2 适配: pbstream 离线导出 pgm+yaml.
# spaces/sim_ws/src/agv_mapping/scripts/save_map.py 的 export_grid() 会调用
# cartographer_pbstream_to_ros_map 把建好的 pbstream 转成 pgm+yaml, 所以这是
# 真实依赖, 必须构建安装 (ROS 1 版也一直在 install_isolated/bin/ 里)。
# 注意 gflags 参数要在 --ros-args 之前传, 否则会被当成参数结束符。
add_executable(cartographer_pbstream_to_ros_map
  pbstream_to_ros_map_main.cc)
target_include_directories(cartographer_pbstream_to_ros_map SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_pbstream_to_ros_map ${PROJECT_NAME})
ament_target_dependencies(cartographer_pbstream_to_ros_map
  cartographer_ros_msgs
  nav_msgs
  rclcpp
)

install(TARGETS
  cartographer_node
  cartographer_occupancy_grid_node
  cartographer_pbstream_map_publisher
  cartographer_pbstream_to_ros_map
  DESTINATION lib/${PROJECT_NAME})
# ROS 2 适配: ROS 1 原工程 install_isolated/bin/ 里有的其余离线工具。
# 这些不是 AGV 脚本的直接依赖 (只有上游 .launch 示例引用), 但 ROS 1 版一直
# 构建安装, 为保持功能对等一并补齐。实现取自官方 ros2 分支, 已按 Foxy 的
# API 差异做过适配 (urdf/model.h、tf2_eigen.h、rosbag2 两参数 open、
# Reader 显式构造 SequentialReader、SerializedBagMessage.time_stamp)。
add_executable(cartographer_assets_writer
  assets_writer_main.cc)
target_include_directories(cartographer_assets_writer SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_assets_writer ${PROJECT_NAME})
ament_target_dependencies(cartographer_assets_writer
  rclcpp
)

add_executable(cartographer_offline_node
  offline_node_main.cc)
target_include_directories(cartographer_offline_node SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_offline_node ${PROJECT_NAME})
ament_target_dependencies(cartographer_offline_node
  rclcpp
)

add_executable(cartographer_rosbag_validate
  rosbag_validate_main.cc)
target_include_directories(cartographer_rosbag_validate SYSTEM PUBLIC ${LUA_INCLUDE_DIR})
target_link_libraries(cartographer_rosbag_validate ${PROJECT_NAME})
ament_target_dependencies(cartographer_rosbag_validate
  rclcpp
  rosbag2_cpp
  sensor_msgs
)

install(TARGETS
  cartographer_assets_writer
  cartographer_offline_node
  cartographer_rosbag_validate
  DESTINATION lib/${PROJECT_NAME})

# ROS 2 适配: 与 ROS 1 一致地把辅助脚本装到 lib/cartographer_ros/ 下
# (ROS 1 用 install(PROGRAMS ... DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}))。
install(PROGRAMS
  scripts/tf_remove_frames.py
  DESTINATION lib/${PROJECT_NAME})

# 上游 dev/* 与 cartographer_grpc 不在本工程源码内 (ROS 1 版同样没有构建它们,
# 其 install_isolated/ 里的 cartographer_dev_* 来自上游预编译包), 故一并跳过。
