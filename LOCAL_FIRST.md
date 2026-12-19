# 工业仓库定位候选版

使用 shunfeng 定位配置并成功加载 PGM 时，C++ 前端共享去畸变、过滤后的激光数据。轮速和 IMU 参与预测，走廊弱约束方向依赖新鲜轮速。局部扫描匹配跟踪独立的滚动子图，运动过滤器控制写入。连续匹配失败可重建滚动子图。全局校正只改变局部到输出坐标系的变换，不回灌局部运动预测。

导入的 PGM 只读。只有当帧通过全局验证且校正完成，才允许进入原有子图和位姿图的写入流程。环境变化期间的局部扫描不会事后批量补入。长期变化需另行审核和更新基准地图。

## 使用位姿

订阅 localization/frontend_state（std_msgs/String），同时检查传感器和状态时间。TF 仍在发布并不能证明位置可靠。

- TRACKING 表示近期全局匹配可信。正常行驶约每 0.5 秒检查一次，静止约 1 秒。退化、失败、候选确认和融合阶段自适应调整间隔。
- LOCAL_TRACKING 仍输出地图坐标系下的估计，依赖之前的可信锚点、局部匹配和新鲜轮速。距上次确认最多 10 秒、累计最多 5 米，先到者为准。建议限速，暂停精确对接。
- INITIALIZING、AMBIGUOUS、VERIFYING、LOST 或状态过期时，建议上层暂停自主行驶。相似货架可能产生一致的错误解。局部连续只能说明相对运动合理，无法证明绝对位置正确。
- 已有锚点时，正常恢复的附加校正限速为 0.20 m/s 和 0.15 rad/s。首次对齐、时间断档后重新初始化及外部重置不保证连续。

C++ 窗口匹配仍同步执行。可选 Python guard 独立读取扫描作诊断，共用一个后台工作线程做全图搜索。进入可信跟踪时核查歧义，成功后约 12 秒重新核查，15 秒未获得更新则回到 VERIFYING。大地图需评估周期性全图搜索开销。失定位恢复要求前端和监测结果一致、车辆静止且轮速新鲜，多次确认候选。默认不自动重置。关闭 guard 会停用这部分全图搜索，C++ 局部跟踪仍运行。

## 定位保护更新

- 开启 use_global_localization 必须传入非空 global_map_pgm。纯定位或全局匹配加载 pbstream 时必须冻结轨迹。建图请用 warehouse_2d_mapping.lua。启动检查不验证地图内容或两种地图坐标是否一致。
- 自动重置默认关闭。一次自动重置后，必须连续 10 次综合 TRACKING 才能重新允许自动重置。观察中断、歧义或传感器错误会清空累计次数。可在 localization/diagnostics 查看 healthy_frames。
- 无人订阅短期栅格时仍更新内部数据，跳过 ROS 消息构造。监测节点不直接控制车辆。
- 独立测试启动参数组合可在仓库根目录执行 `g++ -std=c++14 -Isrc/cartographer_ros scripts/tests/localization_startup.cpp -o /tmp/carto_startup_test && /tmp/carto_startup_test`。在 src/carto_guard 执行 `python3 -m pytest -q test`。

## ROS 2 Humble 验证步骤

接口有变动，请在干净工作空间中安装项目依赖并重编所有包。以下示例从仓库根目录执行，地图文件需同坐标系，site 对应 site.yaml 和 site.pgm。先核对激光、IMU、里程计时间和 TF 外参。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/carto_guard --ignore-src -y
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DCARTO_SUBMAP_ISOLATION_TEST=ON
(cd build/cartographer && ctest -R 'submap_isolation|tracking_benchmark' --output-on-failure)
source install/setup.bash
ros2 launch cartographer_ros shunfeng_2d_localization.launch.py play_bag:=false use_sim_time:=false guard:=true auto_reset:=false load_state_filename:=/maps/site.pbstream global_map_pgm:=/maps/site
```

## 合成对照

基线为 45ad8cc。每种场景 240 帧，20 Hz，每帧 180 束，5 cm 栅格，理想重力输入，轮速高估 8%。移动场景直行约 1.2 米。使用测试程序内的参数，五次运行的前端进程 CPU 时间中位数如下。

|场景|基线 ms|本版 ms|本版窗口搜索次数|
|---|---:|---:|---:|
|静止|173.75|128.61|17|
|正常移动|201.82|168.04|23|
|第 60 至 159 帧更换场景|127.07|185.88|25|

变化阶段 100 帧中有 97 帧处于 LOCAL_TRACKING，可信子图写入 0 次，恢复后 80 帧写入 2 次。第 159 帧位置误差由 8.09 cm 降至约 0.33 cm。额外开销来自继续局部匹配。这个单一模拟不能推断实车精度。

已独立编译执行 C++ 隔离测试和前端测试，Python 单测 12 项通过。环境缺少 ROS 2 和 colcon，未验证完整构建与启动。以上数据不含 ROS、后端优化和 Python 全图搜索，无法反映整机峰值。上车前应回放现场数据，分别记录全图搜索期间 CPU 峰值、扫描处理延迟 P99、TF 时效和错误重定位次数。首次实车验证保持自动重置关闭。

## 重复通道回归（V4.1 第一轮）

原生前端在锁定前和跟踪期定期检查同向、反向及左右 90° 的重复结构。相同角度和栅格偏移只验证一次。每个方向最多精验 32 个位置，超出预算时保守报告歧义。相比原来的两个方向，大地图上核查可能耗时更长。可选 guard 全角度搜索保留前 24 个粗匹配峰值，余下 8 个精配准名额优先检查不同位置或朝向，总预算仍为 32。

模拟中，两组相同轮廓相距 10 m，旧版在旋转 90° 的场景中错误通过第六次确认。新版四种方向各 30 帧均未写入可信子图，末帧均为 AMBIGUOUS。独立 guard 左右 90° 重复场景的带噪扫描未通过自动恢复候选确认。Python 单测共 14 项通过。尚未覆盖任意角度、强遮挡、所有地图尺度或实车时延。歧义时应暂停自动行驶并通过现场唯一参照确认位置。

## V4.2 自由空间一致性

C++ 全局候选和 Python guard 评分均保留超过 20% 阻挡的拒绝规则。新增连续表面检查，要求射线首次遇到的占据格两侧沿横、竖或两条对角线之一各连续至少 0.40 m，且回波距该格中心至少 0.30 m。满足上述条件的射线至少 6 束、占比至少 5%、分布在至少 3 个不同栅格时也拒绝候选。检查使用激光原点。参数是本次模拟采用的初值，未开放为 Lua 参数。

回归中，100 束中 10 束穿过连续墙面曾被放行，现两端都拒绝该候选。短障碍物和贴墙回波对照通过。斜墙、重复栅格和阈值边界另有 Python 测试，共 16 项通过。此规则不能判别物体类别，长货架被移走也可能导致拒绝，断裂或非 45° 斜墙可能漏判。没有降低原有大面积冲突保护阈值。现场应先关闭自动重置，回放实测数据检查误拒率和时延。
