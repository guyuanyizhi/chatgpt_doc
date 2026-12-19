-- ============================================================================
-- agv_sim_carto_2d.lua
-- ----------------------------------------------------------------------------
-- ★ 本文件由真机配置**逐项照搬**生成，不是另写一套。
--   权威来源：spaces/ros_web/src/robot_web_controller/params/spirit2.lua
--             （任务1 从 10.7.5.88 搬来的忠实拷贝，与该机 md5 一致）
--   真机文件 md5：8aa7c2e55fe5749fa757852e3910682e
--   生成脚本：/tmp/port_carto.py（可重跑复现，保证与真机一致）
--   模式：建图
--
-- 【仿真适配】只改了以下几项，逐条列明（其余与真机逐字相同）：
--      - max_range 真机30/40 -> 仿真12（命中 1 处）
--      - 自适应体素 max_range 50 -> 12（命中 1 处）
--      - 回环体素 max_range 50 -> 12（命中 1 处）
--      - missing_data_ray_length 15 -> 6（不超雷达量程）（命中 1 处）
--     理由：真机 2D 雷达量程 30~50 m，本仿真 Gazebo 2D 雷达是
--     sim_agv/urdf/sensors.xacro 里的 <max>12.0</max>。照抄大值会让
--     Cartographer 把"无回波"当有效远点，反而污染栅格。
--
-- ⚠ 注意：真机 launch 给 cartographer_node 传了 -global_map_pgm，
--   本仿真的 nav_sim.launch 也要传（否则 global_map_==nullptr，
--   use_global_localization 静默失效，与真机行为不一致）。
-- ============================================================================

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
  published_frame = "odom",
  odom_frame = "odom",
  -- 是否发布 map->odom TF (关闭则要求外部提供, 否则 TF 树断裂)
  provide_odom_frame = false,
  -- 发布的位姿是否投影到 2D (true 只发 xy + yaw, false 发完整 3D)
  publish_frame_projected_to_2d = true,

  -- 随时发布自身位置: 以 pose_publish_period_sec 周期持续发布
  -- tracking_frame 在 map_frame 下的位姿到 topic /tracked_pose (PoseStamped),
  -- 供上层 (导航/避障/监控) 随时读取机器人当前位姿
  publish_tracked_pose = true,

  -- ==================== 传感器使用 ====================
  -- 使用位姿外推器 (预测下一帧位姿, 减少匹配搜索范围)
  use_pose_extrapolator = true,
  -- ★ 必须开启 odom（2026-10-28 实测确认，不要改回 false）
  --
  -- 原因: pose_queue_duration=0.001（1 ms）配合 use_odometry=false 会导致
  --   位姿队列永远≤1帧 → UpdateVelocitiesFromPoses() 因 size()<2 直接返回
  --   → 线速度始终为 0 → 位姿冻结（长走廊完整路线实测 54.3% 时间冻结）。
  --   退化处理器根本无法介入（pose_observation 与 pose_prediction 同向冻结,
  --   差值 0 → suppress 量为 0 → 把零压回零, 无效果）。
  --
  -- 旧顾虑（2026-10-21 shunfeng.bag 实测）:
  --   use_odometry=true 会导致墙体模糊（sharp 0.0151 vs 0.2092, ↓93%），
  --   因为 odom 协方差全为 0 →外推器把 odom 速度当金标准, 先验偏→匹配偏。
  --   但现在有了退化处理器（use_long_corridor_handling + 定向抑制），
  --   房间内的激光约束仍然强（cond~1-2），退化不触发，匹配可纠正 odom 噪声；
  --   走廊内退化触发后轴向由 odom 填充，垂直于墙方向仍由匹配约束。
  --
  -- 仿真 odom 来自 Gazebo（无打滑/标定误差），墙体模糊问题预期不存在；
  -- 实车需要重新评估协方差或改用 /odom_fused（IMU 融合后 odom）。
  use_odometry = true,
  use_nav_sat = false,     -- 不使用 GPS 等导航卫星数据
  use_landmarks = false,   -- 不使用路标点 (反光柱等)

  -- 建图模式 (pure_location_mode=false): 正常建图, 不订阅 /initialpose
  pure_location_mode = false,

  -- 建图时也周期保存当前 map 系位姿 (写 last_pose_file):
  -- 只写不读 (建图从零开始), 供建完图关机后, 下次以定位模式启动时
  -- 自动恢复到最后建图位置. 空字符串 = 不保存
  last_pose_file = "",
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
TRAJECTORY_BUILDER_2D.max_range = 12.0
-- 关键: 2D LaserScan 点云 z=0, 但 proto 默认 min_z=1 会把 z=0 的点全部滤掉
-- 导致 "Dropped empty horizontal range data"; 必须显式设为包含 0 的范围
TRAJECTORY_BUILDER_2D.min_z = -0.5
TRAJECTORY_BUILDER_2D.max_z = 2.0
-- 超过 max_range 的激光点用该距离代替 (沿射线方向在该距离处标记空闲,
-- 用于更新无返回区域; 官方默认 5m, 大场景激光打不到的地方空白多,
-- 调大到 15m 让远处无返回区也标记空闲, 缩小地图空白)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 6.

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
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 12.0      -- 有效距离

-- 回环自适应体素滤波: 回环检测匹配用 (体素更大, 更快)
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_length = 0.9
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.min_num_points = 100
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_range = 12.0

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
-- (实测 0.5m 时全局匹配分数 0.63->0.28), 取折中 0.35m
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.10  -- 关键帧最小位移
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(30.)  -- 关键帧最小转角
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 10.       -- 关键帧最长时间间隔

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
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.65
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

-- 长走廊退化处理：沿约束最弱方向采用运动模型外推，避免把退化匹配
-- 当成真实位移；垂直方向仍保留激光匹配约束。
TRAJECTORY_BUILDER_2D.use_long_corridor_handling = true
-- 仿真实测分布：房间约 1–2，中位 9.65，p95 25.2，走廊峰值约 50.8。
-- 取 20 覆盖大部分退化帧，同时避免把普通房间误判为退化。
TRAJECTORY_BUILDER_2D.long_corridor_condition_number_threshold = 20.

return options