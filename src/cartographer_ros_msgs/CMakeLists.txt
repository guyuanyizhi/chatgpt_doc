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

# ROS 2 适配：catkin 的 add_message_files/add_service_files/generate_messages
# 三者由 rosidl_generate_interfaces 一次取代。
cmake_minimum_required(VERSION 3.5)

project(cartographer_ros_msgs)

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
  # we don't use add_compile_options with pedantic in message packages
  # because the Python C extensions don't comply with it
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/BagfileProgress.msg"
  "msg/HistogramBucket.msg"
  "msg/LandmarkEntry.msg"
  "msg/LandmarkList.msg"
  "msg/MetricFamily.msg"
  "msg/MetricLabel.msg"
  "msg/Metric.msg"
  "msg/StatusCode.msg"
  "msg/StatusResponse.msg"
  "msg/SubmapEntry.msg"
  "msg/SubmapList.msg"
  "msg/SubmapTexture.msg"
  "msg/TrajectoryStates.msg"
)

set(srv_files
  "srv/FinishTrajectory.srv"
  "srv/GetTrajectoryStates.srv"
  "srv/ReadMetrics.srv"
  "srv/StartTrajectory.srv"
  "srv/SubmapQuery.srv"
  "srv/TrajectoryQuery.srv"
  "srv/WriteState.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
