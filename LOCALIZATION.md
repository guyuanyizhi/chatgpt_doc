# 2D 定位修复与验证

本次检查以上传版本为基线，对照 [Cartographer 2.0.0 的 2D 前端](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/local_trajectory_builder_2d.cc)。检查范围集中在 shunfeng 纯定位与内置 /initialpose 路径。没有对全部上游文件逐行审计。

## 主要差异

| 环节 | 上传版本的行为和风险 | 本次处理 |
| --- | --- | --- |
| 预测回写 | 上游按每帧匹配结果回写一次。定制版重定位后最多 30 帧用初值覆盖预测，同一时刻先后回写初值和结果 | 首个有效扫描仅使用一次初值，保留一次结果回写 |
| 全局匹配 | 定制版在上游局部子图匹配前增加 PGM 搜索，固定在点击位置，按连续六次绝对位姿判断稳定 | 搜索中心随局部运动推进。用首个候选和局部预测增量计算期望位姿，保留 0.30 m、10° 一致性门限 |
| 启动坐标 | 直接写入地图绝对位姿，默认引用轨迹 0 | 使用加载后重映射的地图轨迹，以同一时间查询基准并写入相对位姿，先设置栅格再设置搜索初值 |
| ROS 时间 | 乱序包可降低时间水位，重置时提前写入 TF 外推器可能晚于下一帧扫描 | 每个订阅只接受严格递增的有效时间，TF 外推器由首个 SLAM 结果初始化 |
| 低质量匹配 | 求解失败或分数非有限时可能继续参与计算 | 拒绝无效解。走廊计算遇到无平移信息或雅可比计算失败时不选任意弱轴。保持原配置默认关闭走廊处理 |

## 使用

按 README 构建后，实车可按以下示例替换路径和起点。保留旧参数拼写 set_inital_pose。坐标代表 tracking_frame 在 map 下的位姿。偏航角为 θ 时 oz=sin(θ/2)，ow=cos(θ/2)。

```bash
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py \
  play_bag:=false use_sim_time:=false \
  load_state_filename:=/maps/site.pbstream global_map_pgm:=/maps/site \
  set_inital_pose_x:=1.0 set_inital_pose_y:=2.0
```

- PGM 和 YAML 应与 pbstream 来自同一地图，YAML 原点旋转须为零。检查加载日志，PGM 加载失败会继续运行但缺少栅格匹配。仅使用 pbstream 时设 global_map_pgm:=''。
- 回放时设 use_sim_time:=true，确保有且仅有一个 /clock 发布者。检查 /scan、/imu、/odom 和传感器静态 TF。当前配置发布 map→odom→base_footprint，避免底盘或录包重复发布同一变换。
- 使用内置 /initialpose 时 frame_id 必须等于配置的 map_frame。不要同时运行独立 relocalizer。该旧节点将绝对位姿直接传给要求相对位姿的服务，本次未迁移其接口。
- 栅格粗搜索窗口仍为每轴约 ±0.35 m 和 ±0.52 rad。未知初始位置、相似走廊、被搬运后大偏移可能无法恢复。请在真实位置附近给初值。先在停车状态确认定位和 TF 连续，再进行低速验证。
- 回放跳回开头时重新启动定位进程，避免旧时间水位导致新数据被丢弃。

## 可复现模拟

```bash
g++ -std=c++14 -Wall -Wextra -Werror -fsanitize=undefined -Isrc/cartographer \
  scripts/tests/localization_sim.cpp -o /tmp/carto_loc_sim
/tmp/carto_loc_sim
```

固定随机种子 42。每组 6 帧，6 个已知对应地标，坐标噪声标准差 1 cm，局部运动预测理想。每组平移约 0.51 m、旋转约 13°。旧绝对位姿判据通过 0/1000，运动补偿后通过 1000/1000。另测 0.6 m 跳变、0.4 rad 跳变、跨 ±π、旋转基准、重复和乱序时间戳。

测试调用生产代码中的坐标与时间判据，用独立二维刚体和已知对应点拟合模拟观测。它不运行 Ceres、RTCSM、位姿图、ROS 2 或真实激光驱动。上述数字只描述指定模拟下的判据表现。当前修复版尚无 Humble 全量构建、真实 rosbag 或实车精度结论。
