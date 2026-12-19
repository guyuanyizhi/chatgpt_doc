include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,  --如果为true，则已经发布的pose将会被转成成2D的pose, 否则为3D
  use_odometry = true,
  use_nav_sat = false,		--导航数据, 例如GPS等,全局SLAM时候会用到
  use_landmarks = false,	--路标点
  num_laser_scans = 1,		--lidar数量
  num_multi_echo_laser_scans = 0,	--多线lidar数量
  num_subdivisions_per_laser_scan = 1,	--将接收到的激光scan分成的点云数量
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,	--使用tf2查找transform的超时时间
  submap_publish_period_sec = 0.3,	--发布submap的时间间隔
  pose_publish_period_sec = 5e-3,	--发布pose的时间间隔
  trajectory_publish_period_sec = 30e-3,	--发布轨迹节点的时间间隔
  rangefinder_sampling_ratio = 1.,	--固定采样频率
  publish_tracked_pose = true,
  odometry_sampling_ratio = 1.,		--
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
  revert_lidar_time = false,         --- YDlidar和RPLIDAR_ROS串口版 为true， LTME02为false
  pure_location_mode = false,        --- 定位模式还是建图模式
  scan_angle_value = 6.2831853,      --- YDLIDAR为6.28， WJ为4.7
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.min_range = 0.05			--lidar有效范围min
TRAJECTORY_BUILDER_2D.max_range = 40.			  --lidar有效范围max
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 6.	--传感器超过有效范围最大值时, 设置为该值
TRAJECTORY_BUILDER_2D.use_imu_data = true		--是否使用imu数据
TRAJECTORY_BUILDER_2D.voxel_filter_size = 0.01
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true	--是否使用实时回环检测来进行前端的扫描匹配
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.07	--搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)	--搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 20.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 1.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 1.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20

TRAJECTORY_BUILDER_2D.submaps.num_range_data = 400.
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.9
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 5.
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.)

TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.4
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 300
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 40

TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_length = 0.9
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.min_num_points = 100
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_range = 40

POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight = 0.  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 0.     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 4

POSE_GRAPH.optimize_every_n_nodes = 200
POSE_GRAPH.global_sampling_ratio = 0.2
POSE_GRAPH.max_num_final_iterations = 200
POSE_GRAPH.matcher_translation_weight = 5e2
POSE_GRAPH.matcher_rotation_weight = 1.6e3
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 2e4
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e6
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.max_constraint_distance = 5.      -- 搜索的直线距离
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7
POSE_GRAPH.constraint_builder.log_matches = false
POSE_GRAPH.constraint_builder.ceres_scan_matcher.occupied_space_weight = 20.
POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 1.
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight = 1.

POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7

-- 下面三行在本机 cartographer 版本上会报
--   attempt to index field overlapping_submaps_trimmer_2d (a nil value)
-- 因为 map_builder.lua 里没有定义这个字段（该特性是更新版本才有的）。
-- 原工程用的 cartographer 版本支持它，这里注释掉保持可运行。
-- POSE_GRAPH.overlapping_submaps_trimmer_2d.min_covered_area = 2
-- POSE_GRAPH.overlapping_submaps_trimmer_2d.min_added_submaps_count = 6
-- POSE_GRAPH.overlapping_submaps_trimmer_2d.fresh_submaps_count = 2

return options



--#### local
-- 提高 voxel_filter_size
-- 提高 submaps.resolution
-- 降低 min_num_points max_range 提高 max_length
-- 降低 max_range
-- 降低 submap.num_range_data

--#### global
-- 降低 optimize_every_n_nodes
-- 提高 num_background_threads <= CPU 核数
-- 降低 linear_xy_search_window linear_z_search_window angular_search_window
-- 提高 global_constraint_search_after_n_seconds
-- 降低 max_num_iterations
