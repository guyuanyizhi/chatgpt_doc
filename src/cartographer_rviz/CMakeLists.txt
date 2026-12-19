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

# ROS 2 适配: catkin -> ament_cmake
cmake_minimum_required(VERSION 3.5)
project(cartographer_rviz)

# ROS 2 适配: Foxy 的 cartographer 核心要求 C++14
# ROS 2 跨发行版: **不强制** C++ 标准, 交给工具链/发行版默认值
#   Foxy   (GCC 9)  -> gnu++14
#   Humble (GCC 11) -> gnu++17
# 这里绝对不能硬写 17: 本机系统的 absl 是按 C++14 编的, 一旦开 C++17,
# absl::string_view 会变成 std::string_view, 链接期直接报
#   undefined reference to absl::substitute_internal::SubstituteAndAppendArray
#   undefined reference to absl::strings_internal::CatPieces[abi:cxx11]
# (本机实测)。反之硬写 14 又会让 Humble 的 rclcpp 头编不过。
# 需要覆盖时从命令行传: -DCMAKE_CXX_STANDARD=17
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(cartographer REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# ROS 2 适配 (环境规避): Foxy 的 rviz_ogre_vendor-extras.cmake 里有
#     find_library(XAW_LIBRARY NAMES Xaw Xaw7 ...)
#     list(APPEND _extra_interface_link_libraries ${XAW_LIBRARY})
# 如果系统只装了运行时包 libxaw7 (有 libXaw7.so.7 但没有开发用的
# libXaw7.so 软链, 即没装 libxaw7-dev), 这个 find_library 就会失败,
# XAW_LIBRARY 变成 "XAW_LIBRARY-NOTFOUND", 于是链接时报
#     /usr/bin/ld: 找不到 -lXAW_LIBRARY-NOTFOUND
# 这里在 find_package(rviz_common) 之前先把 XAW_LIBRARY 写进 cache,
# 使 rviz_ogre_vendor 里那次 find_library 直接复用 (find_library 见到
# cache 里已有有效值就不再搜索). 装了 libxaw7-dev 的环境会命中 NAMES Xaw,
# 不受影响; 否则回退到运行时库 libXaw7.so.7 (链接 ABI 一致).
if(NOT XAW_LIBRARY)
  find_library(XAW_LIBRARY NAMES Xaw Xaw7)
endif()
if(NOT XAW_LIBRARY)
  find_file(_XAW_SO NAMES libXaw7.so.7 libXaw.so.7
    PATHS /usr/lib/x86_64-linux-gnu /usr/lib /usr/lib64)
  if(_XAW_SO)
    set(XAW_LIBRARY "${_XAW_SO}" CACHE FILEPATH
        "libXaw, 回退到运行时库" FORCE)
    message(STATUS
      "cartographer_rviz: 未找到 libXaw7.so (libxaw7-dev 未安装), 回退到 "
      "${_XAW_SO}; 安装 libxaw7-dev 可消除此回退")
  endif()
endif()

# ROS 2 适配: 只显式 find_package(rviz_common) 即可 —— rviz_common 会把
# rviz_rendering / rviz_ogre_vendor 作为依赖传递进来. 如果这里再单独
# find_package(rviz_rendering), rviz_ogre_vendor-extras.cmake 会被 include 两次,
# 于是报 "add_library cannot create imported target rviz_ogre_vendor::OgreMain
# because another target with the same name already exists".
find_package(rviz_common REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)

# ROS 2 适配: 直接 find_package(cartographer_ros), 用它的导出 target.
# cartographer_ros 现在会 install(EXPORT) + ament_export_targets, 并把公共
# 头文件装到 include/cartographer_ros/ 下 (见 cartographer_ros/CMakeLists.txt).
# 这样就不必"猜源码树路径 + find_library 猜 .a 路径" —— 那种写法依赖
# --merge-install (只有 merge 布局 lib/ 才在 CMAKE_INSTALL_PREFIX/lib),
# colcon 默认的 isolated 布局下会直接失败.
find_package(cartographer_ros REQUIRED)

# ROS 2 适配 (关键): 这里必须链接 find_package(cartographer) 得到的
# `cartographer` 目标, 而**不能**用 find_library 拿到 .a 的裸路径.
# 原因: libcartographer.a 自己依赖 protobuf / ceres / absl / glog / gflags /
# lua / cairo / boost, 这些依赖是靠 cartographer 目标的
# INTERFACE_LINK_LIBRARIES 传递的 (见 install/share/cartographer/cmake/
# CartographerTargets.cmake)。如果只用裸路径链接, 这些传递依赖全部丢失,
# 结果是 libcartographer_rviz.so 里残留未定义符号
#   undefined symbol: _ZTIN6google8protobuf7MessageE
# 编译期不报错, 但 rviz2 运行时 dlopen 失败, 插件"看不见".
# 链接 cartographer 目标即可自动带上全部传递依赖.

set(ALL_SRCS
  cartographer_rviz/drawable_submap.cc
  cartographer_rviz/ogre_slice.cc
  cartographer_rviz/submaps_display.cc
)

# Qt 的 moc: submaps_display.h 与 drawable_submap.h 带 Q_OBJECT, 需要 moc 处理
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

add_library(${PROJECT_NAME} SHARED ${ALL_SRCS})

target_include_directories(${PROJECT_NAME} PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(${PROJECT_NAME}
  cartographer_ros::cartographer_ros
  cartographer
)

ament_target_dependencies(${PROJECT_NAME}
  cartographer_ros_msgs
  pluginlib
  rclcpp
  rviz_common
  tf2_ros
)

# ROS 2 适配: Ogre 的头文件和库都由 rviz_common::rviz_common /
# rviz_rendering::rviz_rendering 这两个 imported target 通过
# INTERFACE_LINK_LIBRARIES (rviz_ogre_vendor::OgreMain) 传递过来,
# 所以这里不需要再 pkg_check_modules(OGRE) —— 那样反而会和
# rviz_ogre_vendor 的 OgreMain 重复/冲突. Qt5 同理, 但显式链接更清晰.
target_link_libraries(${PROJECT_NAME} Qt5::Core Qt5::Gui Qt5::Widgets)

# Lua: cartographer 导出的头文件里有 `#include <lua.hpp>` (cartographer/common/lua.h),
# 而 Ubuntu 把 lua.hpp 放在 /usr/include/lua5.2/ 下, 不在默认搜索路径里.
find_path(LUA_INCLUDE_DIR lua.hpp
  PATHS /usr/include/lua5.2 /usr/include/lua5.3 /usr/include/lua5.4
  REQUIRED)
target_include_directories(${PROJECT_NAME} PRIVATE ${LUA_INCLUDE_DIR})

# PCL: cartographer_ros/msg_conversion.h 直接 include 了 pcl/point_cloud.h
# 与 pcl_conversions/pcl_conversions.h, 而这些头文件不在默认搜索路径里.
# 注意: 不能用 PCL_LIBRARIES —— 它在没装 libxaw7-dev 的机器上会展开成
# "...;-lXAW_LIBRARY-NOTFOUND", 导致 ld 报 "找不到 -lXAW_LIBRARY-NOTFOUND".
# 这里只需要 pcl_common (pcl 类型/转换), 显式链接即可.
find_package(PCL REQUIRED COMPONENTS common)
target_include_directories(${PROJECT_NAME} PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} pcl_common)

# ROS 2 适配: 插件库装到 lib/, rviz2 通过 plugin_description.xml 里的
# lib/libcartographer_rviz 找到它
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

# ROS 2 适配 (关键): Ogre 材质/着色器 .material/.program 必须通过
# rviz_rendering 提供的 rviz_ogre_media_exports 机制注册, 否则 rviz2 启动时
# 找不到脚本, 插件里 clone 材质 cartographer_ros/Submap 会失败, 表现为
#   Can't assign material SubmapMaterial0-0-0 to the ManualObject
#   ManualObjectSubmap0-0-0 because this Material does not exist in group General
# (Submaps 显示会退化成默认材质)。
#
# 机制: 本函数只是把目录记进 OGRE_MEDIA_RESOURCE_DIRS; rviz_rendering 注册了一个
# ament_package 扩展 (register_rviz_ogre_media_exports_hook.cmake), 在
# ament_package() 时负责 (a) 把目录 install 到 share/<pkg>/<dir> 且
# (b) ament_index_register_resource(rviz_ogre_media_exports ...)。
# rviz2 启动时读这个索引, 把路径加进 Ogre 的资源搜索路径。
#
# 注意: 这里**不** find_package(rviz_rendering) —— 本包只 find_package(rviz_common),
# 而 rviz_common 已把 rviz_rendering 作为依赖带进来, 其 cmake extras 也已被加载,
# 所以 register_rviz_ogre_media_exports 这个函数此刻是存在的。若再显式
# find_package(rviz_rendering), rviz_ogre_vendor-extras.cmake 会被 include 两次,
# 报 "imported target rviz_ogre_vendor::OgreMain already exists"。
if(COMMAND register_rviz_ogre_media_exports)
  register_rviz_ogre_media_exports(DIRECTORIES
    "ogre_media/materials/scripts"
    "ogre_media/materials/glsl120")
else()
  # 兜底: 至少把文件装出去, 由插件运行时自行 addResourceLocation
  message(WARNING
    "register_rviz_ogre_media_exports 不可用, Ogre 材质将不会被 rviz2 索引")
  install(DIRECTORY ogre_media DESTINATION share/${PROJECT_NAME})
endif()

ament_export_include_directories(include)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

ament_package()
