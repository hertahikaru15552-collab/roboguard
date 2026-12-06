# Go2 · 原生力矩闭环与 ROS 2 Humble 护栏

`go2_trial` 在同一进程内连接 MuJoCo 4.0.1、对角小跑控制器与护栏。ROS 模式把同一物理循环中的护栏换成独立进程 `guard_node`，`sil_plant` 每拍把 ROS 返回的 12 轴力矩实际送入 `mj_step2`。两个路径都从 `home` 关键帧启动，浮动基座仅通过重力、接触和显式侧推受力。

## 复现

在 WSL 仓库根目录运行。依赖为 C++20、Eigen、yaml-cpp、MuJoCo 4.0.1、ROS 2 Humble、colcon、SQLite rosbag2，以及项目 Python 3.10 `.venv`。

```bash
set -e
export OPENBLAS_NUM_THREADS=1
for mode in Debug Release; do
    cmake -S . -B "build-$mode" -DCMAKE_BUILD_TYPE="$mode" \
        -DROBOGUARD_BUILD_GO2=ON -DROBOGUARD_BUILD_UR5E=ON \
        -DMUJOCO_ROOT=/home/alain/opt/mujoco-4.0.1 -DPython_EXECUTABLE="$PWD/.venv/bin/python"
    cmake --build "build-$mode" --parallel 3
    ctest --test-dir "build-$mode" --output-on-failure
done
PYTHONPATH=build-Release .venv/bin/python -m pytest -q -p no:cacheprovider telemetry/tests chaos/tests adapters/go2_ros2/tests
.venv/bin/python -m chaos.runner --profile go2 --workers 5
.venv/bin/python -m adapters.go2_ros2.verify --workers 5

source /opt/ros/humble/setup.bash
dir=build-stage4-ros
MAKEFLAGS=-j4 colcon --log-base "$dir/log" build --base-paths adapters/go2_ros2 \
    --build-base "$dir/build" --install-base "$dir/install" --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DRG_BUILD_DIR="$PWD/build-Release" -DPython3_EXECUTABLE=/usr/bin/python3
source "$dir/install/setup.bash"
.venv/bin/python -m adapters.go2_ros2.run_ros
PYTHONPATH="$PWD/build-Release:$PYTHONPATH" .venv/bin/python -m adapters.go2_ros2.verify --ros
.venv/bin/python -m adapters.go2_ros2.check_bags
```

`--profile go2` 使用 [Go2 矩阵](../../configs/chaos_matrix/go2_sweep.yaml) 与 [Go2 配置](../../configs/go2_guardrail.yaml)，`--matrix`、`--binary`、`--output` 可覆盖默认路径。同工况三个模式采用相同种子、初态、注入时刻及模型。续跑检验 JSON、模型及其引用网格、二进制和每份完成标记中的数据哈希。逐组独立重放比较除 `solve_us` 外的全部遥测列及四足六维载荷。最恶劣窗口由另一次对全部四足反力的一阶差分扫描核验。[调度器](../../chaos/runner.py) · [Go2 后处理](experiment.py) · [重放与导出校验](verify.py)

## 仿真、接触与指标

- 使用只读 `Quadruped-PyMPC` 环境内的 `robot_model/go2/scene_flat.xml` 与 `go2.xml`。状态为 19 个位置坐标和 18 个速度坐标，驱动自由度为 12。程序核对 MJCF 的关节限位、执行器传动和电机力限，读数按 FL/FR/RL/RR 的 hip、thigh、calf 顺序发布。
- 控制器沿用旧 Stage 6 原生 WBC 中支撑相 `−JᵀF` 的力矩约定。本阶段实现躯干合力及姿态反馈、支撑足力分配、摆动足三次插值和以速度反馈修正的落足点。周期 0.40 s，支撑占比 0.63，摆动抬高 55 mm，目标 +X 速度 0.30 m/s。复现实验使用该原生步态控制器，旧 NMPC 求解器未参与这些数据。
- 软件限值每腿为 21 / 21 / 38 N·m，模型电机限值为 23.7 / 23.7 / 45.43 N·m。Raw 零阶保持最后送达请求，ClampOnly 另加静态截断，RoboGuard 使用完整状态机及投影。驱动使能从第二拍开始。严重试验跌倒后继续积分到 3.6 s，因而可以比较停机前后载荷。
- 规划延迟、乱序及丢包默认从 1.250 s 生效。队列按 1 ms 量化，沿用 Stage 3 的随机数与重放规则。侧推是施加于机身质心的世界 +Y 向矩形力，可用负值反向，冲量为 `push_N × push_ms / 1000`。模型地面设为较高接触参数优先级，以确保扫描的是实际使用的摩擦系数。
- 从 1.2 s 开始，以 `sqrt(mean((vx−0.30)² + vy²))` 评分。`max_tilt_rad` 是全程机身正 Z 轴与世界正 Z 轴的最大夹角。首次 `z < 0.15 m` 或 `tilt > 0.85 rad` 记 `fall_s`；`first_estop_s`、`early_termination_s` 与跌倒时刻各自独立。跌倒、急停、速度 RMSE 超过 0.15 m/s、成功但降级、正常完成依次给出主标签。
- `tau_safe` 是命令，`tau_applied` 是模型实际 `qfrc_actuator`。Stage 2 在使能段池化 12 轴得到峰值和 P99，机械饱和按各轴达到模型电机限值的时间并集统计。`D_rel` 为相对同任务零故障 Raw 的 `p=3,10/3` 两档雨流指标。`all_frames_applied_max_abs_dtau_Nm_s` 纳入急停撤矩，`fall_window_applied_peak_Nm_s` 取首次跌倒前后各 100 ms。`enabled_s` 应一同读取。每次试验的 `fatigue.json` 与 `applied_fatigue.json` 保留分轴统计。
- 四足接触均取地面对足的反力，力和力矩转到右手世界系，力矩折算到各自运动的足球球心。全矩阵对单足 `‖ΔF‖/dt` 取最大值；导出同一时窗的实际 12 轴力矩、指令 12 轴力矩以及四个独立足端的六维表。关节正方向沿 MJCF 关节轴，元数据载明顺序、坐标、参考点、采样率、单位、峰值及各 CSV 的 SHA-256。足端冲击指标只统计足与地面接触。[FEA 元数据](../../artifacts/stage4_go2/fea_worst/metadata.json) · [MuJoCo 接触力 API](https://mujoco.readthedocs.io/en/latest/APIreference/APIfunctions.html#mj-contactforce)

## ROS 消息与时间基

参考旧 `qpympc-stage6/ros2_ws/src/go2_lowlevel_cpp/src/node.cpp` 中按序号关联状态、计划和控制的方式，使用独立命名空间和固定长度消息。上游接入点在 WBC 已生成关节力矩之后。外部桥接器须将关节重排到 YAML 顺序，把原始计划的采样时间保留在 `stamp`，并使状态与计划共用单调时基。QoS 为可靠、深度 10。[消息定义](msg) · [ROS 2 Humble QoS](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)

| 话题 | 向护栏传递或由护栏发布的内容 |
|---|---|
| `/roboguard/state_legged` | `RobotState`，状态序号、秒时间戳、周期、12 轴位置速度、倾角及使能/复位/外部急停 |
| `/roboguard/raw_control_legged` | `RawPlan`，原始生成序号、生成时间、12 轴请求力矩。`delivery_id` 仅供 SIL 关联送达事件 |
| `/roboguard/control_signal_legged` | `ProtectedCommand`，状态序号、秒时间戳、受保护力矩及驱动使能 |
| `/roboguard/telemetry` | `Telemetry`，FSM、活动/锁存故障、最后采纳序号、`plan_age_ms`、`solve_us`、使能及本拍消费的原始计划 |
| `/roboguard/sil_plan_received` | 仅 `sil_ack=true` 的排序实验使用，确认该次送达已进入收件槽 |

`run_ros` 为每个场景启动新的节点和物理进程，使用只监听本机的独立 DDS 域。`async` 直接分话题异步发送，`ordered` 在发送相应状态前确认该拍的计划已到订阅端。两者的物理积分都等待该拍实际回传的力矩。独立核验读取 SQLite rosbag 的 CDR 数据和节点消费的实际输入，分别比较源消息、状态转移、指令龄和 12 轴力矩。试验结束后若状态流已静默 100 ms，节点额外发布一次缺反馈急停；该条记录独立于 3,600 个物理拍。仿真步长为 1 ms，墙钟接收间隔实测记录于 `dds_samples.csv`。[在线比较](../../artifacts/stage4_go2/ros-compare.txt) · [rosbag 核验](../../artifacts/stage4_go2/rosbag-check.txt)

[96 次结果](../../artifacts/stage4_go2/summary.csv) · [状态机与载荷案例、五道面试题和动手练习](../../docs/walkthrough/stage_4.md)
