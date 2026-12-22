# V4.3 仓库定位与重定位

启动默认软模式。使用单激光、IMU、轮速里程计的 warehouse_2d_localization.lua。接口及对象布局有变化，重新编译所有依赖，ROS 2 需要 std_srvs。首次测试保持车辆静止，关闭自动重置。

```bash
source /opt/ros/humble/setup.bash
colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py \
  configuration_basename:=warehouse_2d_localization.lua \
  load_state_filename:=/maps/site.pbstream global_map_pgm:=/maps/site \
  play_bag:=false use_sim_time:=false guard:=true auto_reset:=false
```

替换为同一地图导出的 site.pbstream、site.pgm 和 site.yaml。启动先加载并冻结 pbstream，再加载 PGM，最后创建活动轨迹。仓库纯定位缺少任一地图将拒绝启动。建图仍可从轨迹 0 开始。加载地图不等于恢复关机位姿，启动参数 set_inital_pose_x 等默认对应地图原点，位置未知请在 RViz 给出初值。

## 切换

另开终端，先 source install/setup.bash。服务只改变后续重定位的模式，直到再次切换或重启。等待 success 为 true 后使用 RViz 的 2D Pose Estimate 向 /initialpose 发送 map 系位姿。每次收到有效初值都结束旧活动轨迹，保留冻结底图并创建新 ID。旧定位轨迹会清理，不能作为历史轨迹存档。切换服务本身不会新开轨迹或重设当前位置。

```bash
# 硬模式，随后发一次 /initialpose
ros2 service call /set_hard_relocalization std_srvs/srv/SetBool "{data: true}"

# 恢复软模式，随后再发一次 /initialpose
ros2 service call /set_hard_relocalization std_srvs/srv/SetBool "{data: false}"
```

- 硬模式直接采用初值。整条新轨迹只维护私有滚动子图，不向位姿图插入节点，不进行 PGM 匹配或冻结子图匹配。仍输出地图坐标系下的相对推算结果。HARD_INITIALIZING 为初始化，HARD_LOCAL 为局部跟踪，HARD_DEGRADED 为局部匹配失败。无绝对校正，初值错误、漂移不会自动消除。guard 收到硬状态后不再评分、启动全图任务或自动重置，先前已运行的任务结果失效。手动切换前保持 auto_reset:=false，避免其他节点也向 /initialpose 发起重置。
- 软模式以给定位置和局部运动增量为中心在 PGM 上搜索，初始精配准结果限制在 0.35 m 和 0.52 rad 内，连续确认后恢复常规校正。独立 guard 仍可全图核查歧义，不直接替代区域匹配。启动使用软模式。
- 若直接调用 /start_trajectory，服务遵循相对位姿语义，硬模式需给出冻结地图轨迹 ID、初值和定位配置。自行先结束占用话题的活动轨迹。优先使用 /initialpose 自动管理。

## 软重定位距离场

点选后先采用初值。新轨迹在锁定前使用导入 PGM 的只读距离场，正常跟踪仍使用原图。原图分辨率 5 cm 时，粗层为 10 cm，细层为 5 cm。两层高斯标准差分别为 15 cm 和 6.5 cm，截断距离为 45 cm 和 20 cm。单次保留最多三个分离候选，用细层和 Ceres 双三次插值精配准。候选通过原图评分与射线检查后，继续由原图求解器检查几何退化和最终位姿。距离场没有合格候选时退回原始相关匹配。超过 1600 万格或分辨率超出 2 至 10 cm 的地图直接使用原始匹配。

建议先保留定位 Lua 的 `TRAJECTORY_BUILDER_2D.global_max_score = 0.25`。这是原图最低综合分。占用命中比例减去空闲比例的 0.75 倍，再减去未知或越界比例的 0.35 倍。已知比例至少 25%，占用命中至少 20%，空闲比例最多 30%。还需通过射线、歧义和连续 6 次一致性检查。距离场响应不参与最终阈值判定。

查看 `ros2 topic echo /localization/match_scores`。当 `global_searches` 递增时，`field_seed=true` 代表本次选用了距离场初值，此时未运行原始粗搜索，`last_coarse_score=-1` 属正常情况。是否可用要看 `state`，点选后需等到 TRACKING 再恢复自主行驶。若重新生成或替换 PGM，请重启定位节点加载新地图。

## 核查轨迹

```bash
ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates "{}"
ros2 topic echo /localization/frontend_state
```

trajectory_id 与 trajectory_state 按下标配对。状态值 0 活动、1 结束、2 冻结、3 删除。单轨迹地图通常为 ID 0 冻结，ID 1 活动，再次重定位活动 ID 变成 2、3 等。多轨迹地图按加载重映射分配。检查日志 Loaded、reference 和 active。重启进程后 ID 重新分配。

## 运动保护与验证范围

轮速需两条有效样本，跨度不超过 0.5 秒，最新一条不超过 0.25 秒。编码器增量上限为 6 m/s、5 rad/s 各加 0.01 m、0.01 rad 容差。非退化有效局部匹配与轮速持续明显冲突时暂停前端轮速预测，连续五次一致可恢复。IMU 加速度模长范围 1 至 40 m/s²，角速度模长上限 10 rad/s，陀螺仪读数最长保持 0.25 秒。以上为仓库车辆初值，无法识别所有慢速打滑或漂移。传感器断流仍可能造成数据同步等待。

已独立验证 C++ 前端、启动参数组合与 Python 监测逻辑。未完成 ROS 2 全量编译、实际 pbstream 加载和服务联调。现场按软→硬→软顺序核对轨迹 ID、状态和 TF，再低速测试。
