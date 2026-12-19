cmake_minimum_required(VERSION 3.5)
project(relocalizer)

# ROS 2 适配: catkin -> ament_cmake
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)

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

add_executable(relocalizer_node src/relocalizer_node.cpp)
ament_target_dependencies(relocalizer_node
  rclcpp
  geometry_msgs
  cartographer_ros_msgs
)

install(TARGETS
  relocalizer_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
