# AGV 2D 定位 V2 候选版

本分支继承 [V1 修复](LOCALIZATION.md)。新增独立地图校验节点 carto_guard 和前端自适应跟踪窗口。尚未完成 ROS 2 Humble 整体构建、实车及真实录包验证。先隔离导航，在停车状态下回放检查。不要把本节点当作安全控制器。

## 部署与回退

按 README 安装原有 Cartographer 依赖。在 Ubuntu 22.04 与 ROS 2 Humble 下，从工作区根目录执行以下命令。新包依赖系统 Python 的 numpy、scipy、Pillow 和 PyYAML。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/carto_guard --ignore-src -y
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py \
  play_bag:=false use_sim_time:=false guard:=true auto_reset:=false \
  load_state_filename:=/maps/site.pbstream global_map_pgm:=/maps/site
```

请替换路径。site.yaml、PGM 与 pbstream 必须使用相同坐标系和地图版本，原点 yaw 为零。按 V1 说明提供已知初值。示例使用 map、imu_link、/scan 和 /odom。其他配置请单独用 ros2 run carto_guard guard 启动，并传入 map_yaml、tracking_frame、map_frame 及必要的重映射。回放改用 use_sim_time:=true，确保有 /clock，避免录包和定位节点同时发布同一 TF。时间跳回时重启节点。

```bash
ros2 topic echo /localization/status
ros2 topic echo /localization/diagnostics
ros2 topic echo /localization/candidate
```

guard 默认关闭。开启后默认只发布诊断和候选。关闭 guard 仍保留 C++ 前端调整。要完整回退，请切回 fix/carto-2d-localization 分支，在干净工作区重新构建。

## 判据和运行行为

- 已锁定且最近搜索成功时，RTCSM 搜索半径 0.15 m、角度 ±0.10 rad。失败后下次恢复 0.35 m、±0.52 rad。Ceres 精修结果也接受相同边界检查。这个改变无需 guard 即生效。
- 独立节点按扫描时间查询 map 到 tracking_frame 和激光外参，在原分辨率距离场上检查最多 240 个端点、已知区域和射线穿墙冲突。score 是启发式一致性分数，不能解释为正确概率。遮挡点贡献受限，未进行目标分类或运动去畸变。
- INITIALIZING 等待数据。连续三次评分 ≥0.60 才报告 TRACKING。低分进入 DEGRADED，连续六次 <0.38 进入 LOST。有效观测超时 0.8 秒会报告 LOST，缺少 TF 或有效扫描时无法搜索。状态仅供上层使用，本节点不发制动指令。导航须自行处理掉线、过期、低置信度和非 TRACKING 状态。
- 停稳一秒后，持续低分才触发 RELOCALIZING。检查新鲜里程计、速度和位姿变化。单后台线程对约 0.2 m 粗地图做全图 FFT 相关，5° 步进覆盖 360°，保留最多 32 个峰，在细距离场上三级精修。无需额外的全图 Ceres 计算。每秒最多启动一次，超过 4 秒的结果丢弃。大图应先测资源占用，上限为 1600 万栅格。
- 候选分 ≥0.68，与空间分离的次优候选分差 ≥0.12，当前帧复核 ≥0.65，连续三次位置差 <0.15 m、角差 <0.10 rad 才发布候选。VERIFYING 表示验证中。运动、超时或手动重置使旧任务失效。
- 在封闭环境确认候选正确、独立停车联锁生效后，设置 guard:=true auto_reset:=true 可通过 /initialpose 重置。只允许除监控器自身外有一个订阅者，需确认该订阅者为 Cartographer，禁止同时运行独立 relocalizer。重置后冷却 10 秒，自动重置须连续十次健康评分才重新允许。没有可靠里程计时不会自动恢复。
- 未知起点仍需 Cartographer 输出初始 TF。若错误位置与真实位置高度相似且持续高分，搜索不会启动。候选截断也可能漏掉重复结构。不能保证任意位置冷启动或消除所有误锁。建议在实际地图记录正常、搬运、遮挡、相似货架、时钟中断、长走廊和长时间运行数据后校准。

## 可复现验证

```bash
cd src/carto_guard
python3 -m pytest -q test
PYTHONPATH=. python3 test/benchmark.py
```

六项测试覆盖地图原点与行方向、旋转地图拒绝、低分迟滞、重置联锁、相同房间歧义和三次恢复确认。固定种子 2026，在 10 m × 8 m 非对称合成房间随机取 40 个起点和朝向。180 条模拟射线叠加 1 cm 坐标噪声，每十条缩短一条模拟遮挡。40 次单帧搜索均在 0.15 m 和 0.10 rad 内。当前云端中位耗时约 42 ms，P95 约 46 ms。重复场景测试使用两个平移复制的相同房间，最佳分约 0.94、分差 0，拒绝重置。这些是独立 Python 算法测试，不含 ROS 调度、实际 TF、底盘、C++ 扫描匹配或导航。
