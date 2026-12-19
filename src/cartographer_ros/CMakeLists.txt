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

cmake_minimum_required(VERSION 3.5)

project(cartographer_ros)

find_package(ament_cmake REQUIRED)

# Default to C++14
# ROS 2 跨发行版: **不强制** C++ 标准, 交给工具链/发行版默认值
#   Foxy   (GCC 9)  -> gnu++14
#   Humble (GCC 11) -> gnu++17
# 这里绝对不能硬写 17: 本机系统的 absl 是按 C++14 编的, 一旦开 C++17,
# absl::string_view 会变成 std::string_view, 链接期直接报
#   undefined reference to absl::substitute_internal::SubstituteAndAppendArray
#   undefined reference to absl::strings_internal::CatPieces[abi:cxx11]
# (本机实测)。反之硬写 14 又会让 Humble 的 rclcpp 头编不过。
# 需要覆盖时从命令行传: -DCMAKE_CXX_STANDARD=17

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(cartographer REQUIRED)
include("${CARTOGRAPHER_CMAKE_DIR}/functions.cmake")
set(BUILD_SHARED_LIBS OFF)
option(BUILD_GRPC "build features that require Cartographer gRPC support" false)

google_initialize_cartographer_project()
# google_enable_testing()

find_package(cartographer_ros_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(LuaGoogle REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Eigen3 REQUIRED)
find_package(urdfdom_headers REQUIRED)
# ROS 2 适配: assets_writer / offline_node / urdf_reader 需要 urdf
# (Foxy 自带); playable_bag / rosbag_validate 需要 rosbag2_cpp;
# offline_node 还要发布 /clock, 因此显式依赖 rosgraph_msgs
# (虽然 rclcpp 会传递带入, 但显式声明才不会被上游改动打断)。
find_package(urdf REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

if(DEFINED urdfdom_headers_VERSION)
  if(${urdfdom_headers_VERSION} GREATER 0.4.1)
    add_definitions(-DURDFDOM_HEADERS_HAS_SHARED_PTR_DEFS)
  endif()
endif()

include_directories(
  include
  "."
)

# # Override Catkin's GTest configuration to use GMock.
# set(GTEST_FOUND TRUE)
# set(GTEST_INCLUDE_DIRS ${GMOCK_INCLUDE_DIRS})
# set(GTEST_LIBRARIES ${GMOCK_LIBRARIES})

# file(GLOB_RECURSE ALL_SRCS "*.cc" "*.h")
# file(GLOB_RECURSE ALL_TESTS "*_test.cc")
# file(GLOB_RECURSE ALL_EXECUTABLES "*_main.cc")
# list(REMOVE_ITEM ALL_SRCS ${ALL_TESTS})
# list(REMOVE_ITEM ALL_SRCS ${ALL_EXECUTABLES})

set(ALL_SRCS
  "cartographer_ros/map_builder_bridge.cc"
  "cartographer_ros/msg_conversion.cc"
  "cartographer_ros/node.cc"
  "cartographer_ros/node_constants.cc"
  "cartographer_ros/node_options.cc"
  "cartographer_ros/ros_log_sink.cc"
  "cartographer_ros/sensor_bridge.cc"
  "cartographer_ros/tf_bridge.cc"
  "cartographer_ros/time_conversion.cc"
  "cartographer_ros/trajectory_options.cc"
  "cartographer_ros/submap.cc"
  # ROS 2 适配修复: ros_map.cc / ros_map_writing_points_processor.cc 原先把
  # WritePgm() / WriteYaml() / RosMapWritingPointsProcessor 实现放在这里,
  # 但移植时 ALL_SRCS 漏了这两个 .cc (只列了 .h), 导致 pbstream_to_ros_map
  # 链接时报
  #   undefined reference to cartographer_ros::WritePgm(...)
  #   undefined reference to cartographer_ros::WriteYaml(...)
  # 之前没暴露是因为没有任何目标链接到这两个符号。官方 ros2 分支把它们都编进库
  # (见其 CMakeLists.txt 的 src/ros_map.cpp / src/ros_map_writing_points_processor.cpp)。
  "cartographer_ros/ros_map.cc"
  "cartographer_ros/ros_map_writing_points_processor.cc"
  # ROS 2 适配: 补齐 assets_writer / offline_node / urdf_reader / playable_bag
  # 四个源文件 (取自官方 ros2 分支)。它们属于库而非独立可执行文件, 但各自的
  # _main.cc 需要链接进来。urdf_reader 依赖 Foxy 自带的 urdf::urdf。
  "cartographer_ros/assets_writer.cc"
  "cartographer_ros/offline_node.cc"
  "cartographer_ros/playable_bag.cc"
  "cartographer_ros/urdf_reader.cc"
  # AGV 定制: 全局栅格地图加载 (PGM -> ProbabilityGrid) 与运行时度量
  "cartographer_ros/global_map_loader.cc"
  "cartographer_ros/metrics/family_factory.cc"
  "cartographer_ros/metrics/internal/family.cc"
  "cartographer_ros/metrics/internal/histogram.cc"
)
add_library(${PROJECT_NAME} ${ALL_SRCS})
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  cartographer_ros_msgs
  rosbag2_cpp
  rosgraph_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_eigen
  tf2_msgs
  tf2_ros
  urdf
  visualization_msgs
)
add_subdirectory("cartographer_ros")

target_link_libraries(${PROJECT_NAME} PUBLIC cartographer)

# Lua
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${LUA_INCLUDE_DIR})

# PCL
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC ${PCL_LIBRARIES})
set(BLACKLISTED_PCL_DEFINITIONS " -march=native -msse4.2 -mfpmath=sse ")
foreach(DEFINITION ${PCL_DEFINITIONS})
  list (FIND BLACKLISTED_PCL_DEFINITIONS "${DEFINITION}" DEFINITIONS_INDEX)
  if (${DEFINITIONS_INDEX} GREATER -1)
    continue()
  endif()
  set(TARGET_COMPILE_FLAGS "${TARGET_COMPILE_FLAGS} ${DEFINITION}")
endforeach()

# Eigen
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  "${EIGEN3_INCLUDE_DIR}")

# YAML
target_link_libraries(${PROJECT_NAME} PUBLIC yaml-cpp)

# URDFDOM
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${urdfdom_headers_INCLUDE_DIRS})

# Add the binary directory first, so that port.h is included after it has
# been generated.
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:include>
)

set(TARGET_COMPILE_FLAGS "${TARGET_COMPILE_FLAGS} ${GOOG_CXX_FLAGS}")
set_target_properties(${PROJECT_NAME} PROPERTIES
  COMPILE_FLAGS ${TARGET_COMPILE_FLAGS})

# install(PROGRAMS scripts/tf_remove_frames.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

install(DIRECTORY configuration_files
  DESTINATION share/${PROJECT_NAME}/
)

# ROS 2 适配: 把 launch / urdf 也装进 ament share 目录,
# 这样 `ros2 launch cartographer_ros xxx.launch.py` 与
# $(find-pkg-share cartographer_ros)/urdf/... 都能正常工作
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "*.launch" EXCLUDE   # 旧的 ROS 1 XML launch 不安装
)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}/
)

# ROS 2 适配: 导出 CMake target + 安装公共头文件.
#
# 为什么必须做这件事:
#   cartographer_rviz (Submaps 显示插件) 要复用 cartographer_ros 的
#   msg_conversion.h / submap.h。ROS 1 时代靠 catkin 的 include 目录导出就能
#   拿到, 但 catkin 那套在 colcon 下不存在。如果不导出, 下游包只能靠
#   "去猜源码树路径 + find_library 猜 .a 路径" 来硬链接, 那个写法依赖
#   --merge-install (只有 merge 布局下 lib/ 才在 CMAKE_INSTALL_PREFIX/lib),
#   用 colcon 默认的 isolated 布局就会直接找不到库而构建失败。
#   正确做法与官方 ROS 2 移植一致: install(EXPORT) + ament_export_targets,
#   下游写 find_package(cartographer_ros) 后直接链接 cartographer_ros::cartographer_ros。
install(TARGETS
  ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# 安装公共头文件. 内部互相引用的写法统一是
#   #include "cartographer_ros/node.h"
# 所以头文件装到 <prefix>/include/cartographer_ros/ 下, 再导出 include/ 即可
# (与同工作空间的 cartographer_ros_msgs 布局一致: 装到
#  include/cartographer_ros_msgs/msg/*.hpp, 导出 include/)。
# 只装公共头: assets_writer/offline_node/playable_bag/urdf_reader 仍是 ROS 1
# 形态 (ros::Time / rosbag), 未参与构建, 装出去只会误导下游.
install(FILES
  cartographer_ros/global_map_loader.h
  cartographer_ros/map_builder_bridge.h
  cartographer_ros/msg_conversion.h
  cartographer_ros/node_constants.h
  cartographer_ros/node.h
  cartographer_ros/node_options.h
  cartographer_ros/ros_log_sink.h
  cartographer_ros/ros_map.h
  cartographer_ros/ros_map_writing_points_processor.h
  cartographer_ros/sensor_bridge.h
  cartographer_ros/split_string.h
  cartographer_ros/submap.h
  cartographer_ros/tf_bridge.h
  cartographer_ros/time_conversion.h
  cartographer_ros/trajectory_options.h
  # ROS 2 适配: 跨发行版头文件兼容层 (.h/.hpp), 公开给下游
  cartographer_ros/compat_headers.h
  # ROS 2 适配: 随 assets_writer / offline_node / playable_bag / urdf_reader
  # 一起补齐的公开头文件。
  cartographer_ros/assets_writer.h
  cartographer_ros/offline_node.h
  cartographer_ros/playable_bag.h
  cartographer_ros/urdf_reader.h
  DESTINATION include/cartographer_ros
)
install(FILES
  cartographer_ros/metrics/family_factory.h
  DESTINATION include/cartographer_ros/metrics
)
install(FILES
  cartographer_ros/metrics/internal/counter.h
  cartographer_ros/metrics/internal/family.h
  cartographer_ros/metrics/internal/gauge.h
  cartographer_ros/metrics/internal/histogram.h
  DESTINATION include/cartographer_ros/metrics/internal
)

# 导出 include 目录与 target, 供下游 find_package(cartographer_ros) 使用.
# 导出名 cartographer_ros::cartographer_ros 是 ament 的通用约定.
install(EXPORT ${PROJECT_NAME}
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}/cmake)
ament_export_include_directories(include)
ament_export_targets(${PROJECT_NAME})
# 必须把本库 PUBLIC 依赖的包全部 re-export 出去.
# 原因: ament_export_targets 导出的 target 会把 INTERFACE_LINK_LIBRARIES 里的
# 传递依赖 (如 nav_msgs::nav_msgs__rosidl_typesupport_c) 原样写进
# cartographer_rosExport.cmake。下游 find_package(cartographer_ros) 之后,
# CMake 会去解析这些 IMPORTED target, 如果对应包没被 find_package 过就会报
#   Target "cartographer_rviz" links to target
#   "nav_msgs::nav_msgs__rosidl_generator_c" but the target was not found.
# ament_export_dependencies 就是让这些包在下游被自动 find_package 的机制,
# 因此这里的列表必须与上面 ament_target_dependencies(PUBLIC ...) 一致。
ament_export_dependencies(
  cartographer
  cartographer_ros_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  rosbag2_cpp
  rosgraph_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_eigen
  tf2_msgs
  tf2_ros
  urdf
  visualization_msgs
)
ament_export_libraries(${PROJECT_NAME})

ament_package()
