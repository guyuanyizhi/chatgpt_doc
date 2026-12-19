-- ============================================================================
-- agv_sim_carto_2d_localization.lua
-- ----------------------------------------------------------------------------
-- ★ 本文件由真机配置**逐项照搬**生成，不是另写一套。
--   权威来源：spaces/ros_web/src/robot_web_controller/params/spirit_localization2.lua
--             （任务1 从 10.7.5.88 搬来的忠实拷贝，与该机 md5 一致）
--   真机文件 md5：ec7387f9615724d305f28b71e5b145d6
--   生成脚本：/tmp/port_carto.py（可重跑复现，保证与真机一致）
--   模式：纯定位
--
-- 【仿真适配】只改了以下几项，逐条列明（其余与真机逐字相同）：
--      - max_range 真机30/40 -> 仿真12（命中 1 处）
--      - 自适应体素 max_range 50 -> 12（命中 1 处）
--      - 回环体素 max_range 50 -> 12（命中 1 处）
--      - missing_data_ray_length 15 -> 6（不超雷达量程）（命中 1 处）
--      - last_pose_file 置空（避免写坏真机的 last_pose.txt）（命中 1 处）
--     理由：真机 2D 雷达量程 30~50 m，本仿真 Gazebo 2D 雷达是
--     sim_agv/urdf/sensors.xacro 里的 <max>12.0</max>。照抄大值会让
--     Cartographer 把"无回波"当有效远点，反而污染栅格。
--
-- ⚠ 注意：真机 launch 给 cartographer_node 传了 -global_map_pgm，
--   本仿真的 nav_sim.launch 也要传（否则 global_map_==nullptr，
--   use_global_localization 静默失效，与真机行为不一致）。
-- ============================================================================

-- shunfeng_2d_localization.lua
-- Cartographer 2D 纯定位配置 - 针对 shunfeng.bag (单激光 + IMU)
--
-- 数据包话题:
--   /scan      LaserScan  主激光 (num_laser_scans=1)
--   /imu       Imu
--   /odom      Odometry   (绝对里程计, 见下方 use_odometry 说明)
--   /tf        TF (bag 自带, 提供 base_link/laser/imu 坐标关系)

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- 坐标系 (与 bag 中的 TF 树一致):
  --   map -> odom -> base_footprint -> base_link -> imu_link / laser_link
  -- tracking_frame 用 imu_link (bag 的 /imu 挂载帧), published_frame 用
  -- base_footprint (bag 的机器人底盘帧), 避免与 bag 自带 TF 冲突
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",
  odom_frame = "odom",
  -- 开启 provide_odom_frame=true: bag 的 map->odom 频率低 (801/5000 条),
  -- 关闭后 cartographer 找不到稳定的 map->odom, TF_OLD_DATA 反而暴增;
  -- 开启时与 bag 自带 map->odom 有竞争但频率高, 警告少且功能正常
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,

  -- 随时发布自身位置: 以 pose_publish_period_sec 周期持续发布
  -- tracking_frame 在 map_frame 下的位姿到 topic /tracked_pose (PoseStamped),
  -- 供上层 (导航/避障/监控) 随时读取机器人当前位姿
  publish_tracked_pose = true,

  -- 上次关机位置自动恢复: 纯定位运行中周期把当前 map 系位姿写入该文件,
  -- 下次启动时自动读取作为初始位姿 (实现"开机回到上次位置", 无需手动发
  -- /initialpose). 空字符串 = 关闭该功能
  last_pose_file = "",
  -- 保存间隔 (秒): 越小断电丢的位姿越少, 但写文件越频繁
  last_pose_save_period_sec = 5.,

  use_pose_extrapolator = true,
  -- odom 说明 (对齐 use_odometry=true):
  --   PoseExtrapolator 只用 odom 增量算速度, 位推基线 = 每帧 AddPose 喂的
  --   匹配结果 (local 系), odom 绝对位姿不会直接变成位推.
  --   不开 odom 时位推全靠匹配结果累积, 某帧全局误匹配 (跳到 3m 外) 会
  --   让 linear_velocity_from_poses_ 算出巨大速度, 后续位推爆炸
  --   (实测位推每帧 +2.36m 飞到 (6215, -7525), 全局永远搜不到 -> 钉死).
  --   开 odom 后位推 = local 基线 + odom 增量 (每帧 0.001m 平滑), 稳定.
  --   (pose_graph 的 odom 约束权重已设为 0, 见下方)
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,

  -- 纯定位模式: 订阅 /initialpose, 收到后冻结当前轨迹并以该位姿重新定位
  pure_location_mode = true,

  -- 单激光: num_laser_scans=1 只订阅 scan_1 (remap 到 /scan)
  -- (bag 双激光时间戳不同步会导致数据同步困难, 单激光更稳定)
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  -- 每帧激光被分成几次处理; 实时播放 bag 时, 分段数越大, 数据交错越多,
  -- 越容易触发时间同步队列的乱序, 这里固定为 1, 保证建图稳定
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,

  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4

-- 2D SLAM 参数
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
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- 双激光时间戳不同步, 累积多帧会导致大量空数据被丢弃;
-- 每帧直接处理(num_accumulated_range_data=1)可避免双激光同步等待
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- 体素滤波: 匹配前下采样, 减小计算量 (与建图配置一致)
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
-- RTCSM 搜索窗口与打分权重 (与建图配置一致)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Ceres 精匹配权重 (与建图配置一致)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = false
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 1

-- ==================== 运动滤波 (关键帧) ====================
-- 与建图配置一致: 提高关键帧间距与每子图关键帧数, 减少后端优化节点/约束,
-- 提高运行速度; 定位模式加载的 pbstream 体积由建图配置决定.
-- 权衡: 单子图覆盖范围 = 关键帧间距 x 子图帧数, 过大时回环约束变弱
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(30.)
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 2.
-- 注意: 定位模式的局部子图仅用于局部匹配兜底, 不需要大子图;
-- 保持默认 90 (每子图 180 帧) 保证局部匹配流畅 (建图模式才用 120)
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 20

-- ==================== 子图 ====================
-- 栅格类型与分辨率 (与建图配置一致, 保证与全局地图对齐)
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.grid_type = "PROBABILITY_GRID"
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 栅格插入器: 概率更新参数 (与建图配置一致)
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.range_data_inserter_type =
    "PROBABILITY_GRID_INSERTER_2D"
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.insert_free_space = true
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.75
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

-- ==================== 位姿外推器 ====================
-- IMU 重力时间常数: 用于估计重力方向 (越大越平滑)
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.
-- 2D 外推器使用 constant_velocity；IMU 数据仅用于重力估计。
TRAJECTORY_BUILDER_2D.pose_extrapolator.constant_velocity.imu_gravity_time_constant = 10.
TRAJECTORY_BUILDER_2D.pose_extrapolator.constant_velocity.pose_queue_duration = 0.001

-- 定位模式下关闭回环匹配的逐条日志 (否则每次匹配都打印 score, 刷屏)
POSE_GRAPH.constraint_builder.log_matches = false

-- 纯定位子图裁剪: 活动轨迹只保留最近 3 个子图, 旧的自动 TrimSubmap 清理
-- (否则纯定位长时间运行, 活动轨迹子图无限增长, 内存/计算持续膨胀)
-- 对齐 spirit_localization.lua: pure_localization_trimmer = { max_submaps_to_keep = 3 }
-- 注意: 必须配在 TRAJECTORY_BUILDER 顶层 (PopulatePureLocalizationTrimmerOptions
-- 读顶层 dictionary, 不是 TRAJECTORY_BUILDER_2D!)
-- 说明: trimmer 只裁剪绑定自身轨迹的子图 (GetSubmapIds(trajectory_id)),
-- 不会动 LoadState 加载的冻结地图轨迹 0 (以前注释误以为会破坏地图, 已确认安全).
-- 与重定位删除旧轨迹兼容: DeleteTrajectory 已加 DELETED 幂等 (trimmer 先置
-- DELETED 时不重复删, 避免 CHECK 崩溃)
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}

-- 定位时不需要回环检测的全局优化那么频繁
POSE_GRAPH.optimize_every_n_nodes = 20

-- odom 精度差, pose_graph 中 odom 约束权重必须为 0 (否则位姿被拉歪)
POSE_GRAPH.optimization_problem.odometry_translation_weight = 0.
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 0.

-- 纯定位回环: 提高全局子图匹配采样率 (官方默认 0.003 太保守,
-- 0.2 对计算量过大, 取折中 0.05)
-- 让新轨迹与冻结地图的约束更快建立, 把飘的位姿拉回正确位置
POSE_GRAPH.global_sampling_ratio = 0.05
-- 纯定位: 多少秒执行一次全子图约束计算 (官方默认 10s, 调小加快收敛)
POSE_GRAPH.global_constraint_search_after_n_seconds = 3.
-- 候选子图网格索引: 纯定位冻结地图 (轨迹0) 完成子图数量大,
-- 开启后回环检测只查询节点周围 max_constraint_distance 半径内的完成子图,
-- 替代全量遍历 (O(N)->O(近邻)), 降低纯定位计算量
POSE_GRAPH.use_submap_grid_index = true

-- ==================== 新增功能开关 ====================
-- 全局定位: 开启后加载 PGM 全局栅格地图, 每帧点云在全局地图上
-- 小窗搜索并结构化打分. 单帧达到 global_max_score 只进入稳定候选,
-- 连续多个搜索帧一致后才锁定; 未锁定时仍由局部 submap 匹配定位.
TRAJECTORY_BUILDER_2D.use_global_localization = true
-- 结构化分数 = occupied_ratio - 0.75*free_ratio - 0.35*unknown_ratio
TRAJECTORY_BUILDER_2D.global_max_score = 0.25

-- 局部匹配打分: 开启后 Ceres 局部匹配结果在局部 submap 上打分,
-- 分数 >= local_score_threshold 采用局部匹配位姿, 否则保留位姿外推
-- (局部 RTCSM/Ceres 始终从运动预测起步; 全局候选不会作为局部匹配初值,
--  防止全局误匹配污染局部定位)
TRAJECTORY_BUILDER_2D.use_local_match_scoring = true
-- 局部匹配分数阈值 (0.25 经验值): 实测贴合好的局部匹配分数 0.35~0.58
-- (ceres-pred 均 <0.003m, 匹配质量相同), 分数差来自环境特征/动态点.
-- 原 0.5 会错误拒绝 0.35~0.42 的好匹配 -> 保留位推 -> 位推漂移累积.
-- 0.25 只拒绝真丢失 (ceres-pred >1m 的帧), 漂移时保留位推.
TRAJECTORY_BUILDER_2D.local_score_threshold = 0.25


-- 匹配诊断打印开关: true = 打印逐帧 SRC=GLOBAL/LOCAL/EXTRAPOLATION
-- 与周期打分; false = 关闭 (仅日志安静, 定位行为不变)
TRAJECTORY_BUILDER_2D.log_match_source = false

-- 动态障碍物剔除: 开启后每帧点云与全局地图比对, 占用概率低于阈值的点
-- 判为动态物体 (行人/车辆) 并剔除, 避免把匹配带偏.
-- 注意: 全局地图大部分区域是空闲/未知, 阈值稍高就会把正常点当动态点误删
-- (表现为 "Dynamic point removal too aggressive" 警告 + 全局匹配失效),
-- 所以默认关闭; 仅在静态场景且位姿准确时开启
TRAJECTORY_BUILDER_2D.use_dynamic_object_removal = false
-- 动态剔除阈值: 点在全局地图占用概率低于该值判为动态 (0.5=半占用;
-- 开启时建议降到 0.3 以下, 只删明显空闲区域的点)
TRAJECTORY_BUILDER_2D.dynamic_object_removal_threshold = 0.3

-- 长走廊退化处理: 开启后通过扫描匹配约束矩阵 (雅可比) 的条件数判断
-- 是否处于退化环境 (长走廊), 退化时调整匹配策略
TRAJECTORY_BUILDER_2D.use_long_corridor_handling = false
-- 长走廊判定条件数阈值: 约束矩阵最大/最小特征值比超过该值判定退化
TRAJECTORY_BUILDER_2D.long_corridor_condition_number_threshold = 1000.

return options
