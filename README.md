# carto_ros2_2d

[建图保存、优化等待与尾部子图偏移检查](SAVE_MAPPING.md)

[仓库环境诊断、独立评分与动态点过滤](SCENE_MONITOR.md)

**V4.3** · [软硬重定位服务、冻结地图与轨迹编号](RELOCALIZATION.md)

**当前版本** · [局部 SLAM、全局校正、部署与 CPU 对照测试](LOCAL_FIRST.md)。以下旧文档中关于未确认时仅外推的说明已被本版替代。

历史设计 · [环境变化保护](ENVIRONMENT_CHANGES.md) · [写入隔离](SUBMAP_ISOLATION.md)

**AGV V2 候选版** · [部署、模拟结果和自动恢复限制](AGV_V2.md)。首次建议用 guard:=true auto_reset:=false。

定位修复版的运行示例、上游差异、模拟结果与限制见 [LOCALIZATION.md](LOCALIZATION.md)。

这是一个从 AGV ROS 2 Cartographer 工作空间中拆分出的 **2D-only** 版本，
仅保留 2D SLAM、定位、重定位和相关 ROS 2 工具。3D SLAM、3D 轨迹构建器、
3D 位姿图、3D 子图及相关配置均已移除。

原工作区基于 ROS 2 Humble，当前分支尚待整包联调。上游基线为：

- Cartographer 2.0.0
- cartographer_ros 的 ROS 2 分支

AGV 定制功能仍保留，包括长走廊退化检测、匹配来源诊断、纯定位模式、全局
重定位和子图网格索引等。

## 目录结构

```text
carto_ros2_2d/
├── src/
│   ├── cartographer/            # 2D SLAM 核心库
│   ├── cartographer_ros_msgs/   # ROS 2 消息和服务
│   ├── cartographer_ros/        # 建图、定位和离线工具
│   ├── cartographer_rviz/       # rviz2 子图显示插件
│   └── relocalizer/             # 重定位触发节点
└── scripts/
```

## 构建

推荐在内存较小的机器上使用单线程构建：

```bash
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j1
export CMAKE_BUILD_PARALLEL_LEVEL=1

colcon build \
  --merge-install \
  --parallel-workers 1 \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

若内存不足，可先启用 swap，并避免同时运行浏览器、rviz2 或其他大型编译任务。
不要使用 `-j$(nproc)`；该工作空间的 C++ 模板和链接阶段可能占用较多内存。

> **必须使用 `--merge-install`。** 如果 `install/` 已按 isolated 布局创建，
> colcon 会拒绝混用布局。

`cartographer` 是普通 CMake 包，不会注册到 ament index；其命令行工具可通过
完整路径或 `cartographer_pbstream` 等可执行文件名调用。

## 运行

```bash
# 2D 建图；不需要可视化时使用 use_rviz:=false
ros2 launch cartographer_ros shunfeng_2d.launch.py use_rviz:=false

# 2D 纯定位/重定位
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py
```

## 许可

`src/cartographer` 为上游 Cartographer（Apache-2.0，见
[`src/cartographer/LICENSE`](src/cartographer/LICENSE)）。
`cartographer_ros`、`cartographer_ros_msgs` 和 `cartographer_rviz` 源自
Cartographer ROS 上游，同为 Apache-2.0。`relocalizer` 与各包中的 AGV
定制补丁归本项目所有。
