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
- /senad/status 是 JSON。global_score 为最近一次全局评分，-1 表示无值。local_score 为最近局部匹配值。blocked 为抽样射线穿墙比例，tracks 和 gap 是重定位期间保留的候选数和最高权重候选与其余候选中最高平滑评分的差值，单候选时 gap=1，不代表全图唯一。frontend_ms 是本次处理耗时，未包括后台全图搜索、地图渲染或保存。全局校验与局部更新是不同频率。
- SOFT 点选立刻重设 map → odom，保留局部连续性，清除旧候选。搜索限制 0.35 m / 0.52 rad，至少连续六次确认。相似候选需要新视角。HARD_LOCAL 不搜地图。手动切换只影响后续点选。首次确认和局部跟踪失败时全局位姿均可能不准。
- 没有复用旧版轨迹编号或 Lua 参数。旧版 0.25 评分不能套用。新分数由距离响应、命中率、穿墙惩罚组成。阈值 0.54 尚未现场标定。

## 建图与定位

不同终端使用相同环境。先建图，停车后在另一个终端保存。save_root 目录需要已存在且可写。

```bash
ros2 run senad_slam senad_node --ros-args -p save_root:=/tmp
ros2 service call /senad/save std_srvs/srv/Trigger '{}'
```

每次生成独立版本目录，包含 map.pgm、map.yaml、graph.txt、session.txt。使用已提交位姿快照，保存不触发优化。graph.txt 仅供诊断，session.txt 保留续建需要的关键帧、点云、位姿、约束和激光外参。单线程保存会暂时占用回调，勿在运动时保存。停止建图节点后启动定位。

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
build/senad-audit/senad_test audit/global.yaml audit/scans.txt audit/optimized.txt
build/senad-audit/senad_test audit/local_diagnostic.yaml audit/scans.txt
```

global 使用保存后的位姿，local_diagnostic 只使用子图局部位姿，忽略所有后端修正。仅供查错，不能直接替换导航图。扫描是关键帧过滤点云，验证使用记录的局部位姿增量。若全局地图原点与局部系不同，直接比较会包含该坐标变换，不能当作绝对定位精度。

### 如何判断参考轨迹偏差

使用同一次导出生成的 optimized.txt，每行对应 scans.txt 同一节点的后端位姿。第三个输入只用于计算误差，搜索和运动增量仍使用原有输入，以便对照。输出 error 为对局部参考的平移误差，optimized_error_m 为对后端参考的平移误差，reference_delta_m 为两套参考的距离。optimized_close 同时要求距离不超过 10 cm、角度不超过 0.05 rad。两套参考均来自同一份建图记录，不能代替独立真值。

旧图的六组锁定中，按局部参考达标四组，按后端参考达标一组。末节点相对局部参考差 19.3 cm，相对后端参考差 7.9 cm。第 66 个节点分别差 19.6 cm 和 13.8 cm。不能通过选取更有利的参考系认定已修复偏差。该图仍不建议用于导航。

### 全图恢复和退化保护

全图后台搜索的候选只补偿一次运动，返回后由当前观测开始计数。至少六次独立时间戳的有效匹配才可确认。超过 0.5 秒的激光间隔会丢弃旧搜索结果，未确认的软点选仍在原有局部窗口内搜索。无有效轮速且激光几何退化时，或检测到打滑且激光退化时，状态为 DEGENERATE，暂停平移和关键帧写入。此时机器人可能仍在运动，需要外部安全控制器停止车辆。等待传感器恢复并重新验证位置。

栅格写入用每帧触及的单元列表去重，同一帧每格仅更新一次，命中优先。写入地图额外使用每格一字节标志和可复用的索引列表，读取静态地图不分配这两项缓存。

## 初版验收

| 环节 | 已实现和测试 | 局限 |
|---|---|---|
| 地图 | 栅格射线、两级截断距离场、双线性插值、PGM 往返 | 最多 1600 万格，分辨率 2 至 20 cm，未分块 |
| 重定位 | 区域粗搜、鲁棒精配准、多候选跨帧、全图异步搜索、歧义保护 | 有限候选会漏检。全图逐格粗搜在大仓库可能很慢 |
| 运动 | 五维平面误差状态滤波、扫描内匀速补偿、弱方向信息约束、局部滚动窗口 | 无双雷达、加速度积分、轮径在线标定或完整三维惯导 |
| 变化 | 端点变化计数、多视角判据、临时点过滤、失锁恢复 | 仅过滤部分局部建图点。没有语义分类、长期变化图持久化或自动更新基准图 |
| 后端 | 八位姿活动窗口、候选回环双帧验证、稀疏图求解、残差回滚、快照版本 | 近邻回环，默认稀疏滑窗，可选 iSAM2。大图渲染和回环可能阻塞，尚无长期大图测试 |
| 集成 | ROS 2 Jazzy 编译、CTest、模拟消息、地图保存和加载、硬软切换、全图恢复、断流、TF、启动和监测 | 未做 Nav2 路径闭环、Orin 负载、实车定位、七天连续运行 |

100 条模拟轨迹共 4500 帧，3700 帧为 TRACKING。每条均进入跟踪。跟踪帧中没有超过 10 cm 或 0.05 rad 的样本。跟踪帧平移 P95 约 1.86 mm、角度 P95 约 0.066°。首次跟踪 P95 为 1 s，云端 x86 容器处理时间 P95 为 7.94 ms。扫描来自同一个栅格模型，带确定性扰动和局部遮挡。不能推算实车误定位率或 Orin 耗时。

旧图测试使用 120 个节点，点选扰动 20 cm 和 0.15 rad。全局图单帧得到 68 个候选结果，其中 48 个最高分位置在局部参考的 10 cm、0.05 rad 内。按每六节点分组，20 组确认 6 组，其中 4 组在范围内。局部诊断图分别为 76/76 和 9/9。参考轨迹和诊断图同源，非独立真值。两张子图的 map_from_local 平移相差约 18.9 cm。未上传地图或现场扫描。

在车端独立测试时可用 `python3 src/senad_slam/observe.py --pid 进程号 --hours 168 > endurance.jsonl` 只读记录每分钟状态、RSS、CPU 核数和处理时间。监测程序不控制底盘，不代替独立真值和安全联锁。

## 子图冲突检查

重新执行上面的 senad_extract 命令，在新目录里同时生成 global 和 local_diagnostic 两组图。只支持保留独立子图的单轨迹 2D pbstream。只有一张合成 PGM 时无法还原子图间的冲突。

- *_conflict.pgm 与对应的地图共用原点、尺寸和 5 cm 分辨率。黑色表示冲突，白色表示至少两个子图有明确观测且未达到冲突条件，灰色表示重叠证据不足。
- *_regions.csv 用八邻域合并冲突格。每行给出格子数量、格心均值和外接矩形边界，单位米，坐标系与对应 YAML 一致。不要把 local_diagnostic 的坐标当作优化后的全局坐标。
- YAML 的 conflict_image 指向同目录的诊断图。保持这组文件配套使用。加载时会检查尺寸和像素编码，不能识别同尺寸但错配的文件。老地图没有这个字段时继续正常运行。

每张子图单独渲染，按原点对齐格心。一个子图判定为占用，另一个子图在同一位置及周围 3×3 格均判定为空闲，才标记冲突。该检查会忽略一格左右的边界差异，也会漏掉缺少明确空闲观测的双墙。不同时间的障碍物变化也可能产生冲突。

加载新导出的 global.yaml 后，在 RViz 增加 Map 显示项，选择 /senad/map_conflicts，Durability 选 Transient Local，Fixed Frame 选 map。100 代表冲突，0 代表其他重叠，-1 代表证据不足。只用作诊断显示，禁止作为导航地图或代价地图。

查看 /senad/status 中的 overlap_cells 与 conflict_cells。按当前输出位姿投影激光点，统计落点周围 3×3 范围内去重后的重叠格数和冲突格数。无诊断图、硬定位或无扫描时输出 -1。零冲突不代表定位正确。离线 senad_test 使用确认候选位姿，纠偏期间可能与实时输出不同。新版本在匹配时读取冲突层作为权重，不修改原始地图。运行时显示的 3×3 统计只用于诊断。

## 地图加权、候选竞争与回环复查

这三处调整借鉴了下列 GitHub 项目的公开实现。链接固定到核对过的源码版本。本包独立实现二维逻辑，无需额外安装这三个项目。参数是本项目的实验值。

1. [Cartographer 2D 插值残差](https://github.com/cartographer-project/cartographer/blob/877157a0d91788a7700221d87232d412cb3c1ef4/cartographer/mapping/internal/2d/scan_matching/occupied_space_cost_function_2d.cc#L48-L63)。本项目继续使用双线性距离场。先按原图精配准，激光落点命中冲突格时，再以 0.25 权重对该格参与的正规方程做额外精配准。偏移超过 7 cm 或 0.035 rad 时丢弃候选。验证取加权和原始分数中较低者，穿墙检查仍覆盖原有抽样射线。有效权重总和除以激光点数须至少为 0.6。没有冲突层或无冲突命中时不触发第二次精配准。
2. [Nav2 AMCL 激光似然场](https://github.com/ros-navigation/navigation2/blob/b0008676498551f7c02bc8c195349b437e5a0323/nav2_amcl/src/sensors/laser/likelihood_field_model_prob.cpp#L167-L195)。每个候选使用激光距离的平均对数似然、冲突惩罚和穿墙惩罚。平移超过 12 cm 或转角超过 0.18 rad 后累计上一视角证据，历史系数为 0.7。同一视角只替换当前观测。最多保留八个候选，按对数权重的四倍做 softmax。最高相对权重至少 0.70，且平滑评分领先其他所有保留候选至少 0.065，仍须通过六次确认和退化保护。候选是在搜索窗口中生成的有限集合，单候选权重为 1 不代表真实位置一定正确。
3. [RTAB-Map 优化后最大误差检查](https://github.com/introlab/rtabmap/blob/d9af94e189bb6b66ace541aed1c9898f058a6cf1/corelib/src/Rtabmap.cpp#L3470-L3565)。检查全图各边平移与角度残差分别除以各自限值后的联合范数。普通边限值 6 cm 和 0.035 rad，回环边 13 cm 和 0.06 rad。最大联合范数超过 1 则拒绝。自动回环还用 j-2 帧在优化后位姿上直接验证，要求有效且分数至少 0.70。该帧未参与候选搜索，但仍与相邻扫描相关。失败时删除新增边、恢复优化前位姿。

### /senad/status 新增字段

| 字段 | 含义 |
|---|---|
| raw_global_score | 最近一次所选位姿未经冲突降权的原图分，与 global_score 对照，-1 表示无值 |
| map_support | 最近一次所选位姿的平均落点权重，-1 表示无值 |
| candidate_weight | 最近一次重定位中排名第一的相对权重，进入跟踪后保留，-1 表示无候选 |
| rejected_constraints | 当前进程建图时被拒绝的新增图约束次数 |
| max_edge_ratio | 最近一次完成残差检查的最大联合范数，包括已回滚的尝试，默认 0 |

旧图对照时可复制 global.yaml 到同一目录，删除副本中的 conflict_image 一行，使用同一份 scans.txt 和 optimized.txt 分别回放。先前提取的 PGM 不需要改写。保留原始文件，避免混用不同版本的冲突图。

## 原地重启后继续建图

停车后用 /senad/save 保存。关闭原进程，保持车辆在最后一个关键帧附近，使用同一雷达、同一外参和上次保存的目录启动。请将示例目录和雷达配置替换为实车值。

```bash
ros2 run senad_slam senad_node --ros-args -p resume_dir:=/tmp/map-版本号 -p save_root:=/tmp
ros2 topic echo /senad/status
```

- 不同时指定 map_yaml。只有带 SENAD2D 版本 1 的 session.txt 可续建。老 PGM、graph.txt 和 Cartographer pbstream 不能直接续建。只加载可信本机快照。
- 尾部最多 12 个关键帧重建局部图。VERIFY_RESUME 期间暂停写图、保存和位姿 TF 输出。车辆保持静止，等待 resume_hits 达到 6 且状态变为 MAPPING。每次观测要求分数至少 0.75，接近末关键帧（18 cm、0.12 rad），相互一致且几何不退化。传感器缺失时无法仅凭轮速确认停车，重复结构仍可能误匹配。
- 如果停在两帧之间或离开原位置，可能无法确认。请不要据此自动驾驶。该模式不支持任意位置续建。新地图从恢复的关键帧继续追加，另存为新版本。
- 图和数据集分开保留的设计参考 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/4d85ed7d7e3b6675c294914134eafa49f6c072a5/slam_toolbox/include/slam_toolbox/serialization.hpp#L42-L64)。归档采用本项目自己的文本格式。对照过 [GTSAM iSAM2](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/ISAM2.h)，默认仍是滑窗和回环稀疏求解，可选 iSAM2。

## 无轮速时的运动初值

参考 [RF2O 的迭代重加权思想](https://github.com/MAPIRlab/rf2o_laser_odometry/blob/ros2/src/CLaserOdometry2D.cpp#L652-L730)。这里自行实现相邻有序扫描的点到线估计，没有移植 RF2O 的多尺度距离流求解器。无有效轮速、帧间隔不超过 0.25 s 时才尝试。通过几何和运动约束后，局部地图复查的候选分数还需比原始初值提高超过 0.005。scan_motion_used 表示本帧选用这个候选，不代表最终全局定位成功。

```bash
cmake --build build/senad_slam --target senad_benchmark
for mode in normal dropout laser; do
  build/senad_slam/senad_benchmark 100 "$mode"
done
```

dropout 在第 10 至 34 帧（从 0 开始）移除轮速并保留陀螺仪，laser 全程移除两者。模拟器用同一张栅格图生成观测，不能推断实车精度。

## 可选 GTSAM iSAM2 后端

仅影响建图阶段的约束优化。默认 WITH_ISAM2=OFF，保留现有稀疏求解器。ROS 2 Jazzy 使用 ros-jazzy-gtsam，编译时要能找到 GTSAM、Boost 和 TBB。

```bash
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j1 colcon build --packages-select senad_slam --cmake-args -DCMAKE_BUILD_TYPE=Release -DWITH_ISAM2=ON
source install/setup.bash
ctest --test-dir build/senad_slam --output-on-failure
ros2 topic echo /senad/status
```

启动节点后检查 graph_backend，取值 isam2 或 sparse。切回时显式传 -DWITH_ISAM2=OFF 再编译。两种后端共享 session.txt。首次需要优化时根据已提交的节点、边构建贝叶斯树，后续更新只提交新变量和新因子。依然沿用原有的触发时机，仅出现里程计边时延迟到下一次优化。回环后追加四次重线性化更新机会。每次读取全量估计并检查所有边，因此并非恒定耗时。拒绝新增约束时恢复所有受影响位姿、丢弃求解缓存，下次求解从保留下来的图重建。历史会话只存图和激光，不存求解器内部对象。

## 可复现的开源对照

以下命令分别在已安装相应依赖的环境执行。两个程序将结果作为 CSV 写入标准输出。例子假设位于工作空间根目录。

```bash
cmake -S src/senad_slam -B build/graph-eval -DWITH_ROS=OFF -DWITH_ISAM2=ON -DWITH_GRAPH_COMPARE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/graph-eval --target compare_graph
OPENBLAS_NUM_THREADS=1 build/graph-eval/compare_graph

# 单独使用上游 Cartographer 的安装前缀，避免误链接本仓库改造版
cmake -S src/senad_slam -B build/scan-eval -DWITH_ROS=OFF -DWITH_SCAN_COMPARE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/scan-eval --target compare_scan
build/scan-eval/compare_scan audit/global.yaml audit/scans.txt audit/optimized.txt
```

### 后端求解对照

比较现有八位姿滑窗（回环时全图）、[GTSAM](https://github.com/borglab/gtsam) 4.2.0 iSAM2 和 [Ceres](https://github.com/ceres-solver/ceres-solver) 2.2.0 全图批量求解。12 个种子，从 2026 开始。每条模拟轨迹绕圈三周，共 241 个位姿。三种方法接收完全相同的里程计、短程边和回环，位置与角度相对权重一致，回环使用 Cauchy 损失。三种方法的位姿参数化、重线性化和求解范围不同。每 4 帧更新一次，计时包含构建求解问题、取出估计及残差检查。失败检查数不为零时程序返回非零。独立跑三次，取各统计量中位数。

| 后端 | 更新次数 / 轮 | 更新中位 ms | 更新 P95 ms | 回环 P95 ms | 终点时全轨迹位置 RMSE 中位 mm |
|---|---:|---:|---:|---:|---:|
| Senad 稀疏 | 720 | 0.058 | 0.879 | 1.085 | 18.05 |
| GTSAM iSAM2 | 720 | 0.198 | 1.306 | 1.715 | 18.03 |
| Ceres 批量 | 720 | 0.420 | 0.828 | 0.976 | 18.11 |

### 单帧匹配对照

[上游 Cartographer](https://github.com/cartographer-project/cartographer/tree/877157a0d91788a7700221d87232d412cb3c1ef4/cartographer/mapping/internal/2d/scan_matching) 的实时相关搜索、相关搜索辅助代码、Ceres 精配准和占用残差源文件直接编译，链接已有的 Cartographer 基础栅格、传感器、求解选项和消息库。两边使用同一 PGM、120 帧、同一 20 cm 和 0.15 rad 扰动，关闭冲突层。搜索窗参数 0.35 m、0.52 rad。上游按方形窗口采样，Senad 用圆形窗口。两者最后均检查圆形窗口，并通过同一 Senad 验证器。上游使用默认匹配权重和单一峰值，Senad 用多峰候选。耗时包括验证，排除读图和转换点云。只比较单帧匹配，不运行两套完整 SLAM。

| 匹配器 | 接受 / 120 | 局部参考达标 | 后端参考达标 | 单帧 P95 ms |
|---|---:|---:|---:|---:|
| Senad | 68 | 48 | 13 | 3.10 |
| Cartographer RTCSM + Ceres | 59 | 47 | 13 | 44.00 |

达标要求通过验证且与指定参考相差不超过 10 cm 和 0.05 rad。两种参考都不是独立真值。云端 x86 上使用 GCC -O2，不能推断 Orin 上的耗时。现场扫描及地图未公开，复现同一数据集需要原始单轨迹 pbstream。

### 人工重定位的确认流程

1. 加载 map_yaml 后，在 RViz 用 map 坐标系发送 /initialpose。立即更新 map → odom，保留局部里程计连续性。此时 UNVERIFIED 不能作为导航放行条件。
2. 默认软模式跟随局部运动，在点选附近 0.35 m、±0.52 rad 内搜索。候选需通过原始分和加权分均大于 0.54、地图支持度至少 0.60、穿墙比例低于 0.12、已知比例大于 0.42 的检查。
3. 先比较所有去重候选再保留最多 8 条。分差不足 0.065 或领先权重不足 0.70 时进入 AMBIGUOUS。相对最近冲突视角需移动超过约 12 cm 或转动约 10.3°。候选至少跟踪 6 帧，且最近连续 3 帧同一候选明确领先、几何不退化。三帧包含在六帧内。重复静止观测不能解除歧义。
4. ALIGNING 以最多 0.5 m/s、0.8 rad/s 修正坐标变换，收敛后 TRACKING。查看 ros2 topic echo /senad/status。/senad/hard_next 设 true 后后续点选只进行局部定位，设回 false 后再次点选恢复软模式。

回归测试覆盖双候选冲突后单帧胜出、连续确认及第九候选竞争。1219-3 旧图按六帧一组回放，改动前后均为 20 组锁定 6 组，局部参考达标 4 组，优化参考达标 1 组。该回放使用建图局部位姿推算相对运动，不能替代真实传感器闭环测试。

### 多视角联合细化（实验选项，默认关闭）

在已有定位启动参数中加入 `-p joint_refine:=true`，只影响软重定位。通过原有多候选确认后，再利用局部运动把历史激光投影到当前坐标系。缓存最多 4 个视角，至少需要两个与当前位姿有差异的历史视角。每帧最多抽取 160 点用于求解，逐帧以各自的雷达原点和原始点集验证自由空间。修正限制在 6 cm 和 0.035 rad 内，且不得超出手动搜索区。任一视角无效、分数下降超过 0.02 或总对数似然不升时沿用原结果。不会写入全局地图。

`/senad/status` 的 `joint_applied` 表示上一次候选确认是否采用联合修正，保持到下一次候选更新或重置。离线对照在同一数据目录分别运行以下命令，测试程序使用建图局部位姿推算相对运动。

```bash
env -u SENAD_TEST_JOINT senad_test global.yaml scans.txt optimized.txt
SENAD_TEST_JOINT=1 senad_test global.yaml scans.txt optimized.txt
```

`update_p95_ms` 包含区域搜索、候选维护和确认阶段，未包含传感器处理及 ROS 通信。原有 `p95_ms` 只测独立单帧搜索。

1219-3 的 120 帧按每组 6 帧回放，两种模式均锁定 6/20 组。开启后 3 组采用修正，6 组相对后端参考的平均平移偏差由 147.72 mm 降至 144.89 mm，达标均为 1/6。云端 x86 三轮更新 P95 的中位数从 3.39 ms 变为 3.55 ms。参考来自同一建图记录，不能视为独立真值。

### 软重定位自适应搜索（实验，默认关闭）

定位节点启动时加 `-p adaptive_search:=true`。先搜半径 0.35 m，当前无候选、无保留轨迹且无待解除歧义时，同帧追加一次 0.70 m 搜索。之后保持扩大范围到候选状态重置。粗搜步长从 7 cm 变成 14 cm，角度范围仍为 ±0.52 rad。点选重新开始时恢复小窗口。观察 /senad/status 的 soft_radius_m，仅在软搜索期间有意义。硬模式和全图恢复不受影响。扩大范围可能锁到相邻货架，建议仅离线或停车评估。

1219-3 回放使用相同的 120 帧，每 6 帧一组，按建图局部位姿生成相对运动和点选偏差，角偏差 +0.15 rad。联合细化关闭。各列为固定 → 自适应，参考达标需平移不超过 10 cm 且角差不超过 0.05 rad。两套参考均非独立真值。

|偏差 m|锁定组数 / 20|局部参考达标|优化参考达标|更新 P95 ms，x86 三轮中位数|
|---|---|---|---|---|
|0.20|6 → 7|4 → 4|1 → 1|3.40 → 4.64|
|0.40|0 → 6|0 → 3|0 → 1|3.07 → 5.08|
|0.55|0 → 6|0 → 4|0 → 1|3.11 → 5.26|
|0.70|0 → 3|0 → 2|0 → 0|3.31 → 5.62|

在数据目录运行以下对照。查看 six-node groups、optimized_close、update_p95_ms。最后一行 nodes 仍为固定窗口单帧基线。
```bash
unset SENAD_TEST_JOINT SENAD_TEST_ADAPTIVE
for d in 0.2 0.4 0.55 0.7; do
  SENAD_TEST_DISTANCE=$d senad_test global.yaml scans.txt optimized.txt
  SENAD_TEST_DISTANCE=$d SENAD_TEST_ADAPTIVE=1 senad_test global.yaml scans.txt optimized.txt
done
```

### 全图搜索分块剪枝

全图恢复和 /senad/global 默认启用。每次搜索预先枚举自由格上的平移候选，沿同一行最多四个一组，各朝向复用。用覆盖整组双线性插值角点的最小距离累加出代价下界。只有下界严格超过当前前 128 名的最差代价（含浮点余量）才跳过整组。保留原遍历顺序和精匹配。临时内存包括每个粗栅格一个 float 及每组 3 个 int，搜索结束释放。区域软重定位不使用分块剪枝。

复现时在开启 BUILD_TESTING 的构建目录执行 `cmake --build . --target search_ab`，用 `./search_ab global.yaml scans.txt` 运行。输出依次为原逐点搜索和分块搜索。逐帧交替执行顺序，候选数量、顺序、位姿或评分不一致返回 1。1219-3 的 120 帧中，77 帧有候选，43 帧均为空，三轮全部相同。云端 x86，GCC -O2，三轮统计量的中位数如下。包含每次搜索的预处理，不含加载地图、ROS 通信和多帧确认。

|全图搜索|中位耗时 ms|P95 ms|
|---|---:|---:|
|逐点|17.77|24.98|
|分块|10.02|14.43|

只验证相对原搜索的候选一致性和耗时。候选出现不能证明定位正确。
