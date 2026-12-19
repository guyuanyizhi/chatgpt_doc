#!/bin/bash
# Enter a clean ROS 2 environment. Override ROS_SETUP for another installation.
set +u

unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset LD_LIBRARY_PATH PYTHONPATH PKG_CONFIG_PATH
unset ROS_MASTER_URI ROS_IP ROS_HOSTNAME ROSLISP_PACKAGE_DIRECTORIES

source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export PATH="$HOME/.local/bin:$PATH"
