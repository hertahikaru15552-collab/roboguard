# RoboGuard · 机器人力矩护栏与载荷诊断

在规划器与执行器之间插入一份 C++20 静态库，逐拍回答三个问题：这条指令有多旧，电机这一拍可以输出多少力矩，接管之后任务和机械载荷怎样变化。UR5e 斜面擦拭、近腕奇异跟踪和 Go2 对角小跑共覆盖 58 个条件，每个条件用相同初态与种子运行 Raw、ClampOnly 和 RoboGuard，共 174 次 MuJoCo 软件在环闭环。

**[在线诊断台](https://hertahikaru15552-collab.github.io/roboguard/) · [打开离线诊断台](web_report/dist/index.html)** · [聚合数据](web_report/dist/data.json) · [接口契约](docs/architecture.md) · [面试速查包](docs/walkthrough/stage_5_interview_cheatsheet.md)

RoboGuard is a fixed-capacity C++20 torque guardrail for 1–32 actuated joints. Its offline dashboard connects each experiment label to tracking error, actuator loads and controller state. The Go2 integration also exercises a ROS 2 Humble node over real DDS topics with a simulated plant.

[![RoboGuard 离线工作台总览](artifacts/stage5/dashboard.png)](web_report/dist/index.html)

## 从指令到载荷

```mermaid
flowchart LR
    U["UR5e · 6 轴<br/>擦拭 / 近奇异"] --> A["原生适配器<br/>状态、请求、生成时刻"]
    G["Go2 · 12 轴<br/>浮基对角小跑"] --> A
    G --> R["ROS 2 Humble<br/>状态回调 + 计划收件槽"]
    Y["机型 YAML"] --> P
    A --> P
    R --> P
    subgraph P["libroboguard.a · C++20"]
      W["Watchdog<br/>序号、指令龄"] --> S["FSM<br/>降级、阻尼、锁存"]
      S --> Q["最小偏差投影<br/>硬幅值 + 硬斜率"]
      Q --> T["SPSC 遥测 FIFO"]
    end
    Q --> M["MuJoCo 4.0.1<br/>执行器、动力学、接触"]
    M --> A
    M --> R
    T --> L["遥测与试验汇总"]
    M --> L
    L --> F["雨流 / 相对损伤 / FEA 窗口"]
    L --> D["离线诊断台"]
    F --> D
```

Raw 保持最后送达的请求，ClampOnly 增加静态力矩截断。RoboGuard 检查计划时间与序号，按状态选取目标，再投影到本拍允许的幅值和斜率区间。位置软限位、超速制动及正向驱动功率边界可带权松弛，各轴松弛量进入遥测。两机型 YAML 在 DEGRADED 保留支撑或重力补偿的目标力矩，将允许变化率缩为一半。三种模式均经过同一个模型执行器。

## 双机型实测

峰值取连续使能段的执行器力矩变化率，单位 N·m/s。UR5e 的跟踪误差单位为 mm，Go2 为 m/s。D_rel 分母为本任务零故障 Raw 的执行器载荷谱。

| 任务与故障 | 模式 | 执行器峰值 | 跟踪 RMSE | D_rel，p=3 / 10⁄3 | 使能 s | 任务结果 |
|---|---|---:|---:|---:|---:|---|
| UR5e 擦拭，组合故障 | Raw | 16,319 | 1.244 | 33.164 / 25.855 | 3.999 | PASS |
| 同上 | ClampOnly | 16,319 | 1.244 | 33.164 / 25.855 | 3.999 | PASS |
| 同上 | RoboGuard | 8,000 | 1.222 | 15.851 / 13.067 | 3.999 | DEGRADED_SAFE |
| Go2，断连与旧包重放 | Raw | 24,951 | 0.0278 | 1.471 / 1.425 | 3.599 | PASS |
| 同上 | ClampOnly | 24,951 | 0.0278 | 1.471 / 1.425 | 3.599 | PASS |
| 同上 | RoboGuard | 3,400 | 0.0282 | 1.133 / 1.137 | 3.599 | DEGRADED_SAFE |
| Go2，持续延迟 20 ms | Raw | 39,899 | 0.2792 | 31.015 / 43.416 | 3.599 | 2.108 s 跌倒 |
| 同上 | ClampOnly | 55,914 | 0.4491 | 27.725 / 38.785 | 3.599 | 2.109 s 跌倒 |
| 同上 | RoboGuard | 3,400 | 0.3258 | 0.303 / 0.301 | 1.670 | 1.769 s 跌倒 |

擦拭组合故障下，三模式均保持接触。RoboGuard 将执行器 P99 变化率从 6,689 降至 4,000 N·m/s，同时 Z 向力 RMSE 从 1.677 升至 1.804 N。近奇异 60 ms 延迟下，RoboGuard 将执行器峰值限制到 8,000 N·m/s，轨迹偏差却达到 912 mm，触发奇异任务失败判据。Go2 在 20 ms 延迟下于 1.267 s 进入阻尼，1.671 s 急停。累计损伤比同时受到使能时长影响，跨越撤矩瞬间的峰值可在明细的全帧指标中查看。[UR5e 78 次结果](artifacts/stage3_ur5e/summary.csv) · [Go2 96 次结果](artifacts/stage4_go2/summary.csv)

**测量口径。** `tau_safe` 是下发指令，`tau_applied` 取模型的 `qfrc_actuator`。雨流按连续使能段分别计数，累计量为 Σ n·(range/2)ᵖ。相同几何、材料与载荷路径下，两档指数给出相对载荷谱变化。绝对应力和寿命需要截面、局部载荷传递和材料疲劳数据。FEA 文件提供带时标的边界载荷，力矩随参考点变化，使用前请核对坐标、作用方向和力臂。[载荷谱方法](telemetry/README.md) · [UR5e 探针元数据](artifacts/stage3_ur5e/fea_worst/metadata.json) · [Go2 四足导出](artifacts/stage4_go2/fea_worst/metadata.json)

## 实时性与一致性

| Release 完整 step()，每组 100,000 步 | 默认 P50 / P99，µs | 整机绝对功率耦合 P50 / P99，µs |
|---|---:|---:|
| 6 轴 | 0.264 / 0.373 | 1.283 / 1.605 |
| 12 轴 | 0.382 / 0.548 | 1.980 / 2.434 |
| 29 轴 | 0.694 / 1.007 | 3.976 / 5.260 |

每周期预算为 1,000 µs。上表测量一次完整 `step()`，遥测列 `solve_us` 只测滤波器。32 轴连续 10,000 步在 Debug 和 Release 下的 `operator new` 与被拦截的 malloc 系列调用计数均为零。2,000 组 Python/SciPy 独立参考对拍最大力矩误差为 3.42879516×10⁻⁹ N·m。ROS 2 Humble 的零故障、8 ms 延迟、断连重放三组异步闭环分别有 3,600/3,600 拍状态与离线执行一致，接收间隔 P99 分别为 1.179、1.211、1.189 ms。主机排程与 DDS 延迟需要独立于核心耗时考察。[默认基准 CSV](artifacts/stage_1/bench-default.csv) · [功率耦合 CSV](artifacts/stage_1/bench-total-absolute-power.csv) · [在线对照](artifacts/stage4_go2/ros-compare.txt)

## 在 WSL2 / Ubuntu 22.04 复现

只看报告时，复制整个 `web_report/dist/` 并双击 `index.html` 即可。浏览器通过本地脚本读同一份 JSON 快照，五个视图、来源清单及载荷下载可离线使用。每份原始输入都有 SHA-256，图中的折线按时间桶保留原始峰谷。雨流直方图使用原始全采样率。

构建使用 Python 3.10、GCC 11 或兼容 C++20 编译器、CMake ≥3.22、Eigen3、GTest、pybind11、yaml-cpp、NumPy、SciPy、PyYAML 和 pytest。ROS 需要 Humble、ament、rosidl 和 colcon。MuJoCo 使用独立 Linux C SDK 4.0.1，默认 `$HOME/opt/mujoco-4.0.1`，支持 `MUJOCO_ROOT`。原生试验的 MJCF 与网格来自环境清单中的只读检出。完整复现请按两份矩阵和已存 `trial.json` 中的 `model_xml` 提供相同模型路径。从仓库根目录运行下列命令，若缺少 `.venv`，脚本会创建可读取系统 Python 包的项目环境。[工具及模型路径](docs/env_inventory.md) · [UR5e 配置](configs/chaos_matrix/ur5e_sweep.yaml) · [Go2 配置](configs/chaos_matrix/go2_sweep.yaml)

```bash
# 一键重新编译双构建、执行 CTest 与 pytest、编译 ROS 包、生成并检查离线站
./scripts/verify_all.sh

# 加做双机型矩阵与逐帧重放。测量写入 build-stage5/matrix/，逐行核对原验收汇总
./scripts/verify_all.sh --replay

# 仅重新生成报告，核验源哈希、保峰波形、状态区间和 FEA 文件
.venv/bin/python web_report/build_report.py
.venv/bin/python web_report/check_report.py
```

两条总验证命令可择一运行。干净检出中若缺少大体积代表性遥测，脚本从原试验 JSON 在本地补跑。完整编译、测试和重放日志写入 `artifacts/stage5/`。本站实际使用 Node 24 与 headless Chrome 通过 `file://` 及 HTTP 的 `/roboguard/` 子路径检查；在 WSL 也可调用 Windows 的 Node 和浏览器。仅复跑实测基准或只构建核心时可使用以下入口。

```bash
./build-Release/roboguard_bench
./build-Release/roboguard_bench --total-abs-power
./build-Debug/allocation_test
.venv/bin/python core/tests/reference.py build-Release
cmake -S . -B build-core-only -DROBOGUARD_BUILD_PYTHON=OFF -DBUILD_TESTING=OFF
cmake --build build-core-only --target roboguard_core
```

ROS 实测的源消息、DDS 序列与仿真时间对照保存在 Stage 4。需要采集一套新记录时，加载 `/opt/ros/humble/setup.bash` 及 `build-stage5/ros/install/setup.bash`，运行 `.venv/bin/python -m adapters.go2_ros2.run_ros`。该命令写入 Stage 4 的 ROS 记录目录，数据核验命令见适配器说明。[Go2 话题与复现](adapters/go2_ros2/README.md) · [UR5e 模型与控制器](adapters/ur5e_mujoco/README.md)

## Python 接口

在 `PYTHONPATH=build-Release .venv/bin/python` 中执行。数组视图为固定 32 项，`[:dof]` 选取活动轴。配置在构造管道时复制。

```python
import roboguard_py as rg

config = rg.GuardrailConfig(2)
pipeline = rg.GuardrailPipeline(config)
frame = rg.GuardrailInput()
frame.dt = config.nominal_dt
frame.enable = frame.has_command = True
frame.tau_cmd[:2] = [4, -4]
for k in range(2):
    frame.t_now = frame.t_issue = k * frame.dt
    frame.seq_id = k
    out = pipeline.step(frame)
print(out.state, out.tau_safe[:2])
frames = pipeline.drain_telemetry()
rg.export_telemetry("frames.csv", frames, config.dof)
rg.export_telemetry("frames.npy", frames, config.dof)
```

## 扩展到 Unitree G1（拟接入）

29 轴已覆盖核心微基准。二期接入可以复用现有 `libroboguard.a`：在适配层按 MJCF 名称与执行器地址对齐 29 轴，显式处理浮动基座姿态，把状态、生成时间与请求填入 `GuardrailInput`；按真实电机与传动参数提供 29 项 `tau_max`、`dtau_max`、位置与功率边界。以下示意只使用现有接口。上线前需独立测量支撑恢复、碰撞、倾倒和撤矩载荷。

```text
G1 模型映射 + G1 的 29 轴 YAML → GuardrailConfig(29)
                               → 同一个 GuardrailPipeline::step()
                               → 按模型执行器顺序下发 tau_safe 与 drive_enable
```

## 发布到个人主页

1. 在 RoboGuard 根目录运行总验证，打开 `web_report/dist/index.html` 确认快照。整个目录含 `loads/`、`data.json` 与同内容的 `snapshot.js`。
2. 打开个人主页仓库的 **Settings → Pages**，确认当前发布源。分支发布使用选定分支的根目录或 `/docs`；已有 Actions 工作流则使用它上传的静态目录。[GitHub Pages 发布源说明](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)
3. 在终端把 `site_root` 设为该仓库实际发布目录，然后复制。检查个人主页仓库的差异后提交并推送，等待 Pages 部署完成。

```bash
# 在 roboguard 仓库中执行，按个人主页发布源填写绝对路径
site_root=/path/to/hertahikaru15552-collab.github.io
mkdir -p "$site_root/roboguard"
cp -a web_report/dist/. "$site_root/roboguard/"
git -C "$site_root" status --short -- roboguard
```

访问 `https://hertahikaru15552-collab.github.io/roboguard/`，也可在个人主页用 `<iframe src="/roboguard/" title="RoboGuard 运动控制诊断" width="100%" height="820"></iframe>` 嵌入。页面资源均使用相对路径。

[Stage 1 核心](docs/walkthrough/stage_1.md) · [Stage 2 雨流](docs/walkthrough/stage_2.md) · [Stage 3 UR5e](docs/walkthrough/stage_3.md) · [Stage 4 Go2](docs/walkthrough/stage_4.md) · [Stage 5 生成器导读](docs/walkthrough/stage_5.md) · [面试速查](docs/walkthrough/stage_5_interview_cheatsheet.md)
