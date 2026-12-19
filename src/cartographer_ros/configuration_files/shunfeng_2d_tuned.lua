-- shunfeng_2d.lua
-- Cartographer 2D SLAM 建图配置 - 针对 shunfeng.bag (单激光 + IMU)
--
-- 数据包话题:
--   /scan      LaserScan  主激光 (num_laser_scans=1)
--   /imu       Imu
--   /odom      Odometry   (绝对里程计, use_odometry=false)
--   /tf        TF (bag 自带, 提供 base_link/laser/imu 坐标关系)
--
-- 说明: 本文件写全了 2D 建图涉及的参数 (未写的用官方默认值),
--       每个参数都附注释说明作用与取值理由.

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- ==================== 坐标系 ====================
  -- 与 bag 中的 TF 树一致:
  --   map -> odom -> base_footprint -> base_link -> imu_link / laser_link
  -- tracking_frame 用 imu_link (bag 的 /imu 挂载帧), published_frame 用
  -- base_footprint (bag 的机器人底盘帧), 避免与 bag 自带 TF 冲突
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "base_footprint",
  odom_frame = "odom",
  -- 是否发布 map->odom TF (关闭则要求外部提供, 否则 TF 树断裂)
  provide_odom_frame = true,
  -- 发布的位姿是否投影到 2D (true 只发 xy + yaw, false 发完整 3D)
  publish_frame_projected_to_2d = true,

  -- 随时发布自身位置: 以 pose_publish_period_sec 周期持续发布
  -- tracking_frame 在 map_frame 下的位姿到 topic /tracked_pose (PoseStamped),
  -- 供上层 (导航/避障/监控) 随时读取机器人当前位姿
  publish_tracked_pose = true,

  -- ==================== 传感器使用 ====================
  -- 使用位姿外推器 (预测下一帧位姿, 减少匹配搜索范围)
  use_pose_extrapolator = true,
  -- 关闭 odom: bag 的 /odom 协方差全 0 且精度差, 会污染位姿预测导致点云异常;
  -- 只用 IMU + 激光匹配 (等价于 pose_graph 中 odom 约束权重为 0)
  use_odometry = false,
  use_nav_sat = false,     -- 不使用 GPS 等导航卫星数据
  use_landmarks = false,   -- 不使用路标点 (反光柱等)

  -- 建图模式 (pure_location_mode=false): 正常建图, 不订阅 /initialpose
  pure_location_mode = false,

  -- 建图时也周期保存当前 map 系位姿 (写 last_pose_file):
  -- 只写不读 (建图从零开始), 供建完图关机后, 下次以定位模式启动时
  -- 自动恢复到最后建图位置. 空字符串 = 不保存
  last_pose_file = "/home/senad/.cartographer/last_pose.txt",
  -- 保存间隔 (秒): 越小断电丢的位姿越少, 但写文件越频繁
  last_pose_save_period_sec = 5.,

  -- ==================== 激光雷达 ====================
  -- 只使用一个激光雷达: num_laser_scans=1 只订阅 scan_1 (remap 到 /scan)
  -- (bag 双激光时间戳不同步会导致数据同步困难, 单激光更稳定)
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,  -- 多回波激光数量
  -- 每帧激光被分成几次处理; 实时播放 bag 时, 分段数越大, 数据交错越多,
  -- 越容易触发时间同步队列的乱序, 这里固定为 1, 保证建图稳定
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,            -- 点云话题数量

  -- ==================== 发布周期 ====================
  lookup_transform_timeout_sec = 0.2,       -- TF 查找超时 (s)
  submap_publish_period_sec = 0.3,          -- 子图发布周期 (s)
  pose_publish_period_sec = 5e-3,           -- 位姿发布周期 (s), 5ms 高频
  trajectory_publish_period_sec = 30e-3,    -- 轨迹节点发布周期 (s)

  -- ==================== 采样率 ====================
  rangefinder_sampling_ratio = 1.,          -- 激光采样率 (1=全采)
  odometry_sampling_ratio = 1.,             -- odom 采样率
  fixed_frame_pose_sampling_ratio = 1.,     -- 固定坐标系位姿采样率
  imu_sampling_ratio = 1.,                  -- IMU 采样率
  landmarks_sampling_ratio = 1.,            -- 路标采样率
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4      -- 后端 (回环) 线程数

-- ==================== 2D 前端参数 ====================

-- 激光数据滤波: 保留 [min_range, max_range] 距离内的点
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 30.
-- 关键: 2D LaserScan 点云 z=0, 但 proto 默认 min_z=1 会把 z=0 的点全部滤掉
-- 导致 "Dropped empty horizontal range data"; 必须显式设为包含 0 的范围
TRAJECTORY_BUILDER_2D.min_z = -0.5
TRAJECTORY_BUILDER_2D.max_z = 2.0
-- 超过 max_range 的激光点用该距离代替 (沿射线方向在该距离处标记空闲,
-- 用于更新无返回区域; 官方默认 5m, 大场景激光打不到的地方空白多,
-- 调大到 15m 让远处无返回区也标记空闲, 缩小地图空白)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 15.

-- 是否使用 IMU 数据 (重力对齐 + 位姿外推)
TRAJECTORY_BUILDER_2D.use_imu_data = true
-- 累积几帧点云做一次匹配; 双激光时间戳不同步, 累积多帧会导致大量空数据被
-- 丢弃, 每帧直接处理 (num_accumulated_range_data=1) 可避免双激光同步等待
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- 体素滤波: 建图前下采样, 减小计算量 (0.025m 为官方默认)
TRAJECTORY_BUILDER_2D.voxel_filter_size = 0.025

-- 自适应体素滤波: 根据点数自适应调整体素大小 (匹配用)
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.5     -- 最大体素边长
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 200 -- 目标最少点数
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 50.      -- 有效距离

-- 回环自适应体素滤波: 回环检测匹配用 (体素更大, 更快)
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_length = 0.9
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.min_num_points = 100
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_range = 50.

-- ==================== 扫描匹配 ====================
-- 是否使用实时相关性扫描匹配 (RTCSM) 校准先验位姿 (对精度提升明显)
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- RTCSM 搜索窗口: 先验位姿附近搜索范围
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)
-- RTCSM 打分权重: 候选解偏离先验位姿的惩罚
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Ceres 精匹配: 各残差项权重 (决定匹配时信任激光还是信任运动模型)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.   -- 点云贴合地图的权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.     -- 平移先验约束权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.        -- 旋转先验约束权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = false
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 1

-- ==================== 运动滤波 (关键帧) ====================
-- 运动滤波决定"关键帧" (插入子图的数据) 的最小间隔:
-- 只有位移 > max_distance 或转角 > max_angle 或间隔 > max_time 才插入
-- 提高阈值 -> 关键帧更少 -> 后端优化更快, pbstream 更小
-- 权衡: 阈值过大时 PGM 未知区域增多导致全局匹配分数下降
-- (实测 0.5m 时全局匹配分数 0.63->0.28)
-- 现取 0.1m: 关键帧最密、地图最细, 与仿真配置 agv_sim_carto_2d.lua 的取值一致。
-- 代价是后端优化更重、pbstream 更大。实测 (test_map 60s 片段, 其余参数不变):
--   0.2m -> 68 节点 / 1 子图 / pbstream 204 KB
--   0.1m -> 117 节点 / 2 子图 / pbstream 385 KB
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1  -- 关键帧最小位移
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(30.)  -- 关键帧最小转角
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 2.       -- 关键帧最长时间间隔

-- ==================== 子图 ====================
-- 每子图关键帧数 (2 倍滑窗: 子图实际含 2*num_range_data 帧后完成)
-- 默认 90 (180 帧/子图), 提高到 100 (200 帧/子图) -> 子图更少, pbstream 更小
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.grid_type = "PROBABILITY_GRID"  -- 概率栅格地图
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05  -- 栅格分辨率 (m/格)

-- 栅格插入器: 概率更新参数
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.range_data_inserter_type =
    "PROBABILITY_GRID_INSERTER_2D"
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.insert_free_space = true
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.55
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

-- ==================== 位姿外推器 ====================
-- IMU 重力时间常数: 用于估计重力方向 (越大越平滑)
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.
-- 2D 外推器使用 constant_velocity；IMU 数据仅用于重力估计。
-- 参与重力对齐, 位姿预测用恒速模型
TRAJECTORY_BUILDER_2D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 10.
TRAJECTORY_BUILDER_2D.pose_extrapolator.constant_velocity.pose_queue_duration = 0.001

-- ==================== 新增功能开关 (建图模式默认关闭) ====================
-- 全局定位: 建图模式不需要, 关闭 (定位模式在 shunfeng_2d_localization.lua 开启)
TRAJECTORY_BUILDER_2D.use_global_localization = false
TRAJECTORY_BUILDER_2D.global_max_score = 0.5

-- 动态障碍物剔除: 依赖全局地图, 建图模式无全局地图, 关闭
TRAJECTORY_BUILDER_2D.use_dynamic_object_removal = false
TRAJECTORY_BUILDER_2D.dynamic_object_removal_threshold = 0.5

-- 长走廊退化处理: 通过约束矩阵条件数判断退化, 建图/定位均可开启
-- ==================== 长走廊退化处理 ====================
-- 修复了三个问题才打开：
--   1. 判据只用**平移 2×2 块**的特征值（原来对 3×3 求条件数，把 m² 和
--      rad² 混在一起，单位差异本身就有 ~25 倍，非退化场景也会误判）
--   2. is_long_corridor_ 现在有消费者：沿退化方向不信匹配、保留运动模型
--      外推；垂直方向仍用匹配结果（原来只置位 + 打日志，位姿完全不受影响）
--   3. 每 50 帧打印实际 translation_cond，便于按数据标定阈值
--
-- 阈值 50 尚未在实车数据上标定：观察日志里 translation_cond 的分布
-- （非退化房间通常 < 10，长走廊可达数百），再调整。
TRAJECTORY_BUILDER_2D.use_long_corridor_handling = true
TRAJECTORY_BUILDER_2D.long_corridor_condition_number_threshold = 50.

return options

-- ============================================================================
-- 后端/前端降载实验配置 (由 shunfeng_2d.lua 派生, 仅用于 A/B 对比)
-- 目标: 抑制"后端随时间变慢", 并降低 RT-CSM 的 CPU
-- 用法: ros2 launch ... configuration_basename:=shunfeng_2d_tuned.lua
-- ============================================================================

-- 前端: 实时相关扫描匹配 (RT-CSM) 搜索窗减半
-- 前提: bag 里 /odom + /imu 先验足够好; 若发现跟丢, 把窗口调回 0.1 / 20 度
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.05
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)

-- 后端: 降低全图优化频率 + 减少约束候选
POSE_GRAPH.optimize_every_n_nodes = 180              -- 默认 90; 全图优化频率减半
POSE_GRAPH.constraint_builder.sampling_ratio = 0.15  -- 默认 0.3
POSE_GRAPH.constraint_builder.max_constraint_distance = 8.   -- 默认 15 (m)
POSE_GRAPH.constraint_builder.min_score = 0.62       -- 默认 0.55, 提高门槛少存约束
POSE_GRAPH.constraint_builder.global_sampling_ratio = 0.001  -- 默认 0.003
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 6  -- 默认 7
POSE_GRAPH.max_num_final_iterations = 60             -- 默认 200, 收尾优化上限
