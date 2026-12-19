# 环境变化时的定位策略

本分支在子图写入隔离版上增加重复结构检查、自由空间校验、走廊方向约束和独立短期栅格。

## 哪些地图还会更新

| 数据 | 全局匹配持续失败时的行为 | 用途 |
|---|---|---|
| 冻结 pbstream 和 PGM | 保持只读 | 全局基准 |
| Cartographer 活动子图 | 停止写入，确认恢复后再写入新帧，不回填失锁期数据 | 定位和位姿图 |
| /localization/short_term_map | 有新激光和对应的 odom 到雷达变换就能刷新，无须 map 到机器人的变换 | 观察周边变化，不参与匹配 |

短期图由 carto_guard 发布 nav_msgs/OccupancyGrid。以激光为中心，32 m × 32 m，分辨率 0.1 m，使用有效的有限量程回波，最远 12 m，最多 240 束。栅格值为未知 -1、观测空闲 0、击中 100。无遮挡的新射线可以清除旧障碍，下一次刷新时超过 5 秒未观测的格子回到未知。激光停发或 TF 不可用时不会生成新图，下游须检查时间戳。里程计漂移也会影响短期图。它未直接接管导航避障、定位或安全制动。

货物移动时保留原图。若整排货架长期移动导致不能定位，应在有稳定参考的位置重新采集变化区域，核对未变化区域的配准和重复场景，再一并发布匹配的 pbstream、PGM 和 YAML。当前版本不会把短期观测自动写回基准地图。若环境变化和定位偏差无法区分，应停止依赖全局坐标导航。

## 启动与观测

按 [V2 部署说明](AGV_V2.md) 安装依赖并重新编译。以下示例使用 shunfeng 单激光配置，替换地图路径。首次用隔离回放或封闭场地停车测试。回放时改用 use_sim_time:=true 并提供 /clock。

```bash
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py \
  play_bag:=false use_sim_time:=false guard:=true auto_reset:=false \
  load_state_filename:=/maps/site.pbstream global_map_pgm:=/maps/site
ros2 topic echo /localization/status
ros2 topic hz /localization/short_term_map
```

在 RViz 的 Fixed Frame 选择 odom，通过 Map 显示 /localization/short_term_map。默认 guard 关闭，需显式开启才能使用短期图和全图复核。内置 C++ 校验不依赖 guard。确保 /odom 来自可靠轮速里程计，TF 链只有一个发布源。

## 三项校验

- **货架歧义**。C++ 锁定前及跟踪中定期检查同向平移、反向重复结构。用 16 个采样点生成候选，再用完整滤波点云评分和射线检查。存在分差不超过 0.10 的有效竞争位置或候选过多时拒绝锁定，暂停写入。Python 监控在高分跟踪期间也会约每 1.5 秒发起一次全角度 FFT 复核。分差小于 0.12 或最佳位置与当时 TF 偏差超出 0.45 m / 0.24 rad 时报告 AMBIGUOUS。缺少有效复核则报告 VERIFYING。两条路径独立，Python 状态不会直接冻结 C++ 或停车。候选截断、任意角度及大地图耗时仍会限制检测能力。
- **自由空间**。沿光束检查穿过的栅格，端点预留 1.5 格，冲突超过 20% 就拒绝。C++ 针对单激光补偿安装平移，多雷达同帧仍以 tracking 原点近似。移动货架和打开的门也会产生冲突。
- **长走廊**。shunfeng 定位默认开启。Ceres 平移信息矩阵条件数超过 1000 时，沿弱方向保留包含轮速增量的预测，垂直方向和航向取激光解。PGM 模式下缺少近期轮速样本时不接受退化全局匹配。速度估算使用至少两个样本，最新样本不超过 0.25 秒，计算跨度不超过 0.5 秒。这无法排除车轮打滑，完全重复的走廊也无法单靠激光确定绝对位置。

## 已做的验证

- [C++ 前端回归](SUBMAP_ISOLATION.md)新增两个相距 10 米的重复场景、5 cm 薄墙、平行墙 Ceres 弱轴、模拟轮速融合和过期判断。直接编译链接 Cartographer 前端运行。
- 在 src/carto_guard 执行 python3 -m pytest -q test 和 PYTHONPATH=. python3 test/benchmark.py。新增高分错误房间、墙体与雷达偏移、滚动栅格与过期清理测试。
- 未在 ROS 2 Humble 中整包构建，未验证真实话题、TF 调度、大仓库持续运行或实车制动。阈值为工程初值。
