/*
 * Copyright 2016 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef CARTOGRAPHER_ROS_COMPAT_HEADERS_H_
#define CARTOGRAPHER_ROS_COMPAT_HEADERS_H_

// ROS 2 跨发行版头文件兼容层
// ============================
//
// 背景: 上游 cartographer_ros 的 ROS 2 分支在多个发行版之间改过若干头文件名
// 后缀 (.h -> .hpp), 直接用其中一种写法就会在另一种发行版上编不过。
// 上游是在 CMakeLists 里读 $ENV{ROS_DISTRO} 拼出宏 (例如 USE_URDF_H_FILES)
// 再在各文件里写 #ifdef 二选一; 那种做法要改 CMake + 每个源文件, 且发版判断
// 字符串一旦写错就整包编不过。
//
// 这里改用编译器自带的 __has_include (C++17), 按"头文件是否真的存在"来决定,
// 不依赖发行版名字, 也不需要在 CMakeLists 里做任何判断:
//   - Foxy   : 只有 .h    -> 走 #else 分支
//   - Humble : 两套都有   -> 走 #if 分支 (取 .hpp, 上游现在的写法)
//   - Jazzy+ : 只有 .hpp  -> 走 #if 分支
//
// 注意: __has_include 需要 C++17, 因此 4 个包的 CMAKE_CXX_STANDARD 都设为 17
// (上游 cartographer_ros / cartographer_rviz 本身就是 17)。
//
// 当前工作区已在 ROS 2 Humble 上完成编译和运行链路验证。

// urdf: <urdf/model.h> -> <urdf/model.hpp> (Jazzy 起新布局)
#if __has_include("urdf/model.hpp")
#include "urdf/model.hpp"
#else
#include "urdf/model.h"
#endif

// tf2_eigen: <tf2_eigen/tf2_eigen.h> -> <tf2_eigen/tf2_eigen.hpp>
#if __has_include("tf2_eigen/tf2_eigen.hpp")
#include "tf2_eigen/tf2_eigen.hpp"
#else
#include "tf2_eigen/tf2_eigen.h"
#endif

// tf2: <tf2/utils.h> -> <tf2/utils.hpp>
#if __has_include("tf2/utils.hpp")
#include "tf2/utils.hpp"
#else
#include <tf2/utils.h>
#endif

#endif  // CARTOGRAPHER_ROS_COMPAT_HEADERS_H_
