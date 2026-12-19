# 建图结束与保存

建图优化间隔保留 90。重新编译 Cartographer 和 ROS 桥接层并重启建图节点后，原有 /write_state 在打开文件前等待已提交的后端工作、优化和约束计算完成，不会额外发起求解。即使 /finish_trajectory 已返回、状态已显示 FINISHED，仍以 /write_state 成功返回为准。服务可能耗时较长，客户端需要设置足够的超时。运行中写入快照会阻塞回调，请停车后再保存。

## 独立保存脚本

仅用于建图结束时。先确认车辆静止，无其他保存或结束请求。在运行 Cartographer 的主机上加载 ROS 和工作区环境。先查询活动轨迹 ID，以下示例假设 ID 为 0。输出目录必须尚不存在。脚本会结束指定轨迹，不能接着用这条轨迹建图。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates '{}'
python3 scripts/save_mapping.py /home/senad/maps/site_run_01 --trajectory 0 --resolution 0.05
```

脚本要求只有一条活动轨迹且 ID 匹配，顺序如下。

1. 写 before_finish.pbstream（包含未完成子图）。这是排空已提交任务后的快照，可能与点击时的显示略有差别。
2. 调用 /finish_trajectory。保留 Cartographer 原有的结束优化。
3. 写 map.pbstream（包含未完成子图），等待服务返回成功。
4. 在该目录用 cartographer_pbstream_to_ros_map 从 map.pbstream 生成 map.pgm 和 map.yaml。不混用实时 /map。

每次调用默认超时 180 秒，可用 --timeout 调整。超时不会取消服务端正在执行的操作。若已结束轨迹且导出失败，请先检查文件和轨迹状态。若 map.pbstream 已成功写入，在输出目录可执行以下命令重新导出。

```bash
ros2 run cartographer_ros cartographer_pbstream_to_ros_map --pbstream_filename=map.pbstream --map_filestem=map --resolution=0.05
```

## 如何定位尾部变形

在 cartographer_node 日志搜索 SUBMAP_TAIL。每次优化对已结束轨迹的末尾最多三对相邻子图比较优化前后的相对变换，排除共同平移或旋转。delta_m 为相对平移变化（米），delta_deg 为相对角度变化（度）。至少 8 cm 输出 CHECK，至少 15 cm 或 3° 输出 REVIEW_MAP。少于两张子图时没有可比较的相邻对。阈值只用于诊断，不会中止保存、自动回滚或强制锁定末张子图。若出现明显形变，对比两份 pbstream，再检查回环和里程计约束。

仓库不包含外部 /api/map/save 的 map_saver.py。原 API 在使用升级后的节点时可获得写入等待保护。要同时得到备份和同源导出，应将 API 的保存过程替换成上述脚本或等价步骤，避免重复结束轨迹。
