# Senad SLAM 2D 0.1 实验分支

这是独立的 C++17 前端、后端和 ROS 2 节点。旧 Cartographer 仍可独立使用。请在隔离 ROS 域或离线回放中测试。旧图仍出现错误锁定。**禁止把 TRACKING 直接接成底盘放行信号。** 本包不提供急停、速度仲裁或安全认证。

## 构建和回归

ROS 2 Jazzy、Eigen3、yaml-cpp。工作空间根目录执行以下命令。首次切换分支前保存自己的改动。

```bash
git fetch origin
git switch senad-slam-v1
git pull --ff-only
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j1 colcon build --packages-select senad_slam --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
ctest --test-dir build/senad_slam --output-on-failure
cmake --build build/senad_slam --target senad_benchmark
build/senad_slam/senad_benchmark 100
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PATH="$(ros2 pkg prefix senad_slam)/lib/senad_slam:$PATH" python3 src/senad_slam/smoke.py
```

没有 ROS 2 时可用 `cmake -S src/senad_slam -B build/senad-core -DWITH_ROS=OFF -DCMAKE_BUILD_TYPE=Release`，再运行 `cmake --build build/senad-core && ctest --test-dir build/senad-core`。

## 输入和输出

- 输入为单个平面 LaserScan /scan、底盘坐标系的角速度 /imu 和前向轮速 /wheel_odom。后两者可缺省。每个话题使用一致的 ROS 时间，扫描时间戳代表首束。回放请启用 use_sim_time 并提供 /clock。时间回退需重启。
- 激光坐标系名默认 laser。用 laser_frame、laser_x、laser_y、laser_yaw 明确指定外参，单位米、弧度。另由机器人发布一致的 base_link 到激光静态 TF。没有自动外参标定。
- 节点独占 map → odom → base_link 和 /map。关闭其他 TF 和地图发布者，轮速驱动只发速度话题。输出 /senad/odom 为局部里程计，协方差仅对应局部滤波器的 x、y、yaw。导航启动文件将其重映射到 /odom。
- /senad/status 是 JSON。global_score 为最近一次全局评分，-1 表示无值。local_score 为最近局部匹配值。blocked 为抽样射线穿墙比例，tracks 和 gap 是重定位期间保留的候选数和前两名证据差，单候选时 gap=1，不代表全图唯一。frontend_ms 是本次处理耗时，未包括后台全图搜索、地图渲染或保存。全局校验与局部更新是不同频率。
- SOFT 点选立刻重设 map → odom，保留局部连续性，清除旧候选。搜索限制 0.35 m / 0.52 rad，至少连续六次确认。相似候选需要新视角。HARD_LOCAL 不搜地图。手动切换只影响后续点选。首次确认和局部跟踪失败时全局位姿均可能不准。
- 没有复用旧版轨迹编号或 Lua 参数。旧版 0.25 评分不能套用。新分数由距离响应、命中率、穿墙惩罚组成。阈值 0.54 尚未现场标定。

## 建图与定位

不同终端使用相同环境。先建图，停车后在另一个终端保存。save_root 目录需要已存在且可写。

```bash
ros2 run senad_slam senad_node --ros-args -p save_root:=/tmp
ros2 service call /senad/save std_srvs/srv/Trigger '{}'
```

每次生成独立版本目录，包含 map.pgm、map.yaml、graph.txt。使用已提交位姿快照，保存不触发优化。图文件是诊断记录，尚不支持从图文件恢复建图。单线程保存会暂时占用回调，勿在运动时保存。停止建图节点后启动定位。

```bash
ros2 launch senad_slam navigation.launch.py map_yaml:=/absolute/path/map.yaml
ros2 topic echo /senad/status
ros2 service call /senad/hard_next std_srvs/srv/SetBool '{data: true}'
ros2 service call /senad/hard_next std_srvs/srv/SetBool '{data: false}'
ros2 service call /senad/global std_srvs/srv/Trigger '{}'
```

每次切换后用 RViz 2D Pose Estimate 向 /initialpose 发送 map 坐标。全图搜索可独立触发。默认不启动 Nav2。安装 nav2_bringup 后可追加 nav2_params:=车辆参数文件的绝对路径，加载 navigation_launch.py 并保持 autostart 关闭。不启动 AMCL。整套 Nav2 和车端安全联锁尚未验证，勿在生产车辆启用自主行驶。

## 旧图诊断

额外依赖本仓库编译安装后的 Cartographer。先 source 对应工作空间。工具只接受单轨迹 2D pbstream，输出目录必须不存在。可选工具直接链接 Cartographer，常规 ROS 节点只依赖 P5 8 位、原点无旋转的 trinary YAML 地图。

```bash
cmake -S src/senad_slam -B build/senad-audit -DWITH_ROS=OFF -DWITH_PBSTREAM=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/senad-audit
build/senad-audit/senad_extract input.pbstream audit
build/senad-audit/senad_test audit/global.yaml audit/scans.txt
build/senad-audit/senad_test audit/local_diagnostic.yaml audit/scans.txt
```

global 使用保存后的位姿，local_diagnostic 只使用子图局部位姿，忽略所有后端修正。仅供查错，不能直接替换导航图。扫描是关键帧过滤点云，验证使用记录的局部位姿增量。若全局地图原点与局部系不同，直接比较会包含该坐标变换，不能当作绝对定位精度。

## 本次验收

| 环节 | 已实现和测试 | 局限 |
|---|---|---|
| 地图 | 栅格射线、两级截断距离场、双线性插值、PGM 往返 | 最多 1600 万格，分辨率 2 至 20 cm，未分块 |
| 重定位 | 区域粗搜、鲁棒精配准、多候选跨帧、全图异步搜索、歧义保护 | 有限候选会漏检。全图逐格粗搜在大仓库可能很慢 |
| 运动 | 五维平面误差状态滤波、扫描内匀速补偿、弱方向信息约束、局部滚动窗口 | 无双雷达、加速度积分、轮径在线标定或完整三维惯导 |
| 变化 | 端点变化计数、多视角判据、临时点过滤、失锁恢复 | 仅过滤部分局部建图点。没有语义分类、长期变化图持久化或自动更新基准图 |
| 后端 | 八位姿活动窗口、候选回环双帧验证、稀疏图求解、残差回滚、快照版本 | 近邻回环，非 iSAM2。大图渲染和回环可能阻塞，尚无长期大图测试 |
| 集成 | ROS 2 Jazzy 编译、CTest、模拟消息、地图保存和加载、硬软切换、全图恢复、断流、TF、启动和监测 | 未做 Nav2 路径闭环、Orin 负载、实车定位、七天连续运行 |

100 条模拟轨迹共 4500 帧，3700 帧为 TRACKING。每条均进入跟踪。跟踪帧中没有超过 10 cm 或 0.05 rad 的样本。跟踪帧平移 P95 约 1.86 mm、角度 P95 约 0.066°。首次跟踪 P95 为 1 s，云端 x86 容器处理时间 P95 为 7.94 ms。扫描来自同一个栅格模型，带确定性扰动和局部遮挡。不能推算实车误定位率或 Orin 耗时。

旧图测试使用 120 个节点，点选扰动 20 cm 和 0.15 rad。全局图单帧得到 68 个候选结果，其中 48 个最高分位置在局部参考的 10 cm、0.05 rad 内。按每六节点分组，20 组确认 6 组，其中 4 组在范围内。局部诊断图分别为 76/76 和 9/9。参考轨迹和诊断图同源，非独立真值。两张子图的 map_from_local 平移相差约 18.9 cm。未上传地图或现场扫描。

在车端独立测试时可用 `python3 src/senad_slam/observe.py --pid 进程号 --hours 168 > endurance.jsonl` 只读记录每分钟状态、RSS、CPU 核数和处理时间。监测程序不控制底盘，不代替独立真值和安全联锁。
