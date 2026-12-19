include "map_builder.lua"
include "trajectory_builder.lua"
-- 默认值
local robot_type = os.getenv("CARTOGRAPHER_ENVIRONMENT") or "usually"
print("当前 Cartographer 环境变量:", robot_type)
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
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
--   revert_lidar_time = false,         --- YDlidar和RPLIDAR_ROS串口版 为true， LTME02为false
--   pure_location_mode = true,         --- 定位模式还是建图模式
--   scan_angle_value = 6.2831853,      --- YDLIDAR为6.28， WJ为4.7
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- 根据 CARTOGRAPHER_ENVIRONMENT 选择参数
if robot_type == "cluttered_environment" then
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.5--（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.08--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e4  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e4 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差 
    MAP_BUILDER.num_background_threads = 4--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--（修改）
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3--（修改）
    POSE_GRAPH.constraint_builder.min_score = 0.55--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e5
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e5
elseif robot_type == "long_corridor" then
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1--（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.08--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e4  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e4 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差 
    MAP_BUILDER.num_background_threads = 4--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
    POSE_GRAPH.constraint_builder.min_score = 0.7--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e5
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e5
elseif robot_type == "open_area" then
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1--（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 200.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.08--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e4  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e4 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差 
    MAP_BUILDER.num_background_threads = 4--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
    POSE_GRAPH.constraint_builder.min_score = 0.55--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e5
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e5
elseif robot_type == "usually" then
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.07
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1--（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差 
    MAP_BUILDER.num_background_threads = 2--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
    POSE_GRAPH.constraint_builder.min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 2e4
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e6
elseif robot_type == "100_150KG" then
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 30. --（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 1.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 300.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差 
    MAP_BUILDER.num_background_threads = 4--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
    POSE_GRAPH.constraint_builder.min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 2e4
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e6
else
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.07
    TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.5--（地图过差1-2，地图平整5-10）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.--（根据里程计与imu的优劣调整，好就调大）
    TRAJECTORY_BUILDER_2D.submaps.num_range_data = 100.--（修改）
    TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05--（适配1.2m/s速度）
    TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(2.)--（适配1.2m/s速度）
    POSE_GRAPH.optimization_problem.huber_scale = 1e1	--关系到ceres残差
    POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5  --（根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5 -- （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5  -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差  （根据里程计与imu的优劣调整，好就调大）
    POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5     -- 这个一定设置为0，设置其他值，建图会歪，ODOM精度太差
    MAP_BUILDER.num_background_threads = 2--（减少后端对资源的占用，由4改为2）
    POSE_GRAPH.optimize_every_n_nodes = 0.--（修改）
    POSE_GRAPH.global_sampling_ratio = 0.2--（降低全局优化的频率，与上面的num_background_threads一起修改，改高就要把num_background_threads也调高）
    POSE_GRAPH.constraint_builder.sampling_ratio = 0.3--（修改）
    POSE_GRAPH.constraint_builder.min_score = 0.55--（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6--（修改）（地图过差，降低分数，长走廊，提高分数）
    POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 2e4
    POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e6
end

TRAJECTORY_BUILDER_2D.min_range = 0.05			--lidar有效范围min
TRAJECTORY_BUILDER_2D.max_range = 40.			  --lidar有效范围max
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 6.	--传感器超过有效范围最大值时, 设置为该值
TRAJECTORY_BUILDER_2D.use_imu_data = true		--是否使用imu数据
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true	--是否使用实时回环检测来进行前端的扫描匹配

TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1	
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1 --这两个参数相当于最小化误差函数中的权重值，两者的比值，决定了更侧重与平移和旋转中的哪部分
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.9
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 5.
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.4
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 300
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 40
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_length = 0.9
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.min_num_points = 100
TRAJECTORY_BUILDER_2D.loop_closure_adaptive_voxel_filter.max_range = 40

POSE_GRAPH.optimization_problem.log_solver_summary = false
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 4 
POSE_GRAPH.matcher_translation_weight = 5e2
POSE_GRAPH.matcher_rotation_weight = 1.6e3

POSE_GRAPH.constraint_builder.max_constraint_distance = 6.      -- 搜索的直线距离
POSE_GRAPH.constraint_builder.log_matches = false
POSE_GRAPH.constraint_builder.ceres_scan_matcher.occupied_space_weight = 30.
POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 10.
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight = 1.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7
POSE_GRAPH.max_num_final_iterations = 5
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}


-- ===========================================================================
-- 全局定位（重定位兜底）
-- ---------------------------------------------------------------------------
-- 之前这三行**漏了**，导致 local_trajectory_builder_2d.cc:126 的
--   if (options_.use_global_localization() && global_map_ != nullptr)
-- 永远不成立 -> 每帧只走局部匹配，日志恒为 (global_score 0)，从不出现 SRC=GLOBAL。
-- global_map 由 cartographer_node 的 -global_map_pgm 加载（日志: valid）。
-- ===========================================================================
TRAJECTORY_BUILDER_2D.use_global_localization = true
-- 结构化分数 = occupied_ratio - 0.75*free_ratio - 0.35*unknown_ratio
TRAJECTORY_BUILDER_2D.global_max_score = 0.25
-- 与其余定位配置保持一致；结构化评分下 0.30 会让有效但地图不完整的
-- 局部匹配过度退回外推，反而放大定位漂移。
TRAJECTORY_BUILDER_2D.local_score_threshold = 0.25

return options

