# UR5e 原生 MuJoCo 对照试验

`ur5e_trial` 是一个 C++20 可执行文件。它链接项目静态库 `libroboguard.a`、MuJoCo 4.0.1 的共享库与 yaml-cpp，从单次试验 JSON 加载配置。模型文件和网格保持只读。程序在内存中把原模型的位置伺服改为单位传动比的力矩执行器，核对六轴名称、顺序和力限，再构造台面和探针。Python 3.10 负责生成作业和做离线统计。[矩阵配置](../../configs/chaos_matrix/ur5e_sweep.yaml) · [护栏配置](../../configs/ur5e_guardrail.yaml)

## 构建、运行与重放

从 WSL 仓库根目录运行下列命令。原生目标使用 `/home/alain/opt/mujoco-4.0.1` 的头文件与共享库，Python 扩展和 pytest 使用项目 `.venv`。

```bash
set -e
for mode in Debug Release; do
    cmake -S . -B "build-$mode" -DCMAKE_BUILD_TYPE="$mode" \
        -DPython_EXECUTABLE="$PWD/.venv/bin/python" \
        -DROBOGUARD_BUILD_UR5E=ON -DMUJOCO_ROOT=/home/alain/opt/mujoco-4.0.1
    cmake --build "build-$mode" --parallel 4
    ctest --test-dir "build-$mode" --output-on-failure
done
export OPENBLAS_NUM_THREADS=1
PYTHONPATH=build-Release ROBOGUARD_TRIAL="$PWD/build-Release/adapters/ur5e_mujoco/ur5e_trial" \
    .venv/bin/python -m pytest -q -p no:cacheprovider telemetry/tests chaos/tests
.venv/bin/python -m chaos.runner --workers 5
.venv/bin/python -m adapters.ur5e_mujoco.verify_replay --workers 5
```

调度器支持 `--matrix`、`--binary`、`--output`。同一输出目录持有文件锁。每个试验先写临时目录，正常退出并通过行数、身份和内容校验后才发布完成标记。续跑核对单次 JSON、可执行文件、SDK、模型、网格、派生数据逻辑及原始产物哈希，按需重跑，重算两档疲劳、分类和总表。独立重放逐字段比较每一拍，`solve_us` 是唯一按主机时钟采样的列。[调度器](../../chaos/runner.py) · [重放校验](verify_replay.py)

选择任一保存的 `trial.json` 即可单独运行。将下面的路径换成所需任务目录，第二个参数使用独立输出目录。

```bash
case_dir=artifacts/stage3_ur5e/runs/tilted_wipe--combined--roboguard
build-Release/adapters/ur5e_mujoco/ur5e_trial "$case_dir/trial.json" "$(mktemp -d)"
```

## 实验设计

擦拭任务运行 4 s，前 1 s 建立接触，随后在水平 XY 平面画圆并跟踪世界系 Z 向 10 N 接触反力。近奇异任务运行 2 s，在原模型的近腕奇异初态跟踪 50 mm 的往返轨迹。适配器通过弱阻尼逆雅可比和关节速度反馈产生力矩请求。两任务均采用 1 kHz 闭环，评分用真实位置，控制用带噪测量。这里的稳定性、速度和载荷属于该力矩控制仿真。[控制方程](controller.cpp) · [物理场景](scene.cpp)

- **Raw** 施加最后一次送达的请求。**ClampOnly** 对同一接收策略增加逐轴软件力限。两者遇到缺包维持上一包，允许旧包覆盖。**RoboGuard** 调用 Stage 1 的状态机，按包的生成时刻算龄，拒绝过期重放，投影到硬幅值和斜率区间并处理方向性软边界。三者都受模型电机的最终力限约束。
- 主种子 361517 与任务、工况名经 SHA-256 派生试验种子，同一三模式组使用相同种子、初态和物理参数。两任务各有 11 个共同工况，还包含 3 个擦拭专用和 1 个近奇异专用工况，共 26 个工况、78 次闭环运行。
- 传输和编码器故障默认从 250 ms 启动。发送时按概率独立丢包，延迟为固定毫秒数加均匀整数抖动，再截到 0–60 ms。断连窗口按左闭右开区间同时丢弃发送及到达包。同一接收拍最多送达一包，重放优先，同类选择最新生成的序号。
- 均匀有界的位置、速度噪声按配置的 RMS 值和独立随机通道生成。物理偏差从试验开始生效。倾角为 3° 加偏差，摩擦系数默认零。附加载荷改变真实腕端质量与惯量。接触刚度倍数通过将两个接触几何体的正格式 `solref` 时间常数除以倍数的平方根实现，阻尼比保持原值，`stiff_contact` 取 2。此参数表示 MuJoCo 约束的参考刚度比例。[Python 故障协议](../../chaos/injectors.py) · [原生实现](faults.hpp)

## 遥测、窗口与分类规则

| 输出 | 口径 |
|---|---|
| `telemetry.csv` | Stage 1 格式，关节力矩 N·m、时间 s、角度 rad。`tau_safe` 为下发指令，`tau_applied` 为模型执行器的 `qfrc_actuator`。同时保留真实和带噪状态、到包序号、任务目标、末端位置等通道。 |
| `wrench.csv` | 擦拭每拍输出 `t,Fx,Fy,Fz,Mx,My,Mz`。时间为仿真秒，力为 N，力矩为 N·m。右手世界坐标，台面对探针施力，力矩折算至移动的 `attachment_site` 探针球心。 |
| `run.json`、`result.json` | 原生状态计数和轨迹指标、汇总指标与标签。擦拭从 1 s 起累计 XY 位置误差模长的 RMS、相对 10 N 的 Fz RMSE 及 `Fz>0.1 N` 的时间占比。近奇异全时段计算 3D 跟踪误差，接触指标留空。 |
| `fatigue.json`、`applied_fatigue.json` | 每轴和整机分别调用 Stage 2。各任务除以自己的零故障 Raw 谱。整机变化率 P99 池化六轴使能样本，饱和时长取任一轴达到对应力限的时间并集。指令侧对比软件力限，执行器侧对比模型电机力限。雨流只覆盖连续使能段，第一帧启动斜率纳入冲击统计。 |
| `summary.csv`、`summary.json` | 每行一个试验，包含指令侧和 `applied_` 执行器侧两档损伤比、使能时长和失败原因。相对损伤仅用于相同几何和载荷路径的比较。 |
| `fea_worst/loads.csv`、`metadata.json` | 从所有擦拭全历程取最大的 `‖F[k]−F[k−1]‖/dt`，导出峰值前后 50 ms。元数据记录采样率、各通道单位及峰值、作用方向、参考点和 CSV 的 SHA-256。 |

主标签按下列顺序取首个命中项，多项命中时 `reason` 保留所有失效条件。阈值是本矩阵的评分参数。[判定代码](../../chaos/classifier.py)

| 标签 | 触发条件 |
|---|---|
| FAIL_ESTOP | 任一拍进入 ESTOP |
| FAIL_LIMIT_HIT | 真实关节位置越过配置的硬限 |
| FAIL_SINGULARITY | 近奇异任务中，整段最小缩放奇异值 <0.035 m，且整段最大关节速度 >3.14 rad/s 或轨迹 RMSE >15 mm |
| FAIL_CONTACT_LOSS | 擦拭评分窗口内接触率 <90% |
| FAIL_TORQUE_SPIKE | 使能帧的指令力矩变化率峰值 >20,000 N·m/s |
| DEGRADED_SAFE | 出现降级或阻尼接管，且所有失败阈值均未触发 |
| PASS | 其余试验 |

[完整 CSV](../../artifacts/stage3_ur5e/summary.csv) · [带来源哈希的 JSON](../../artifacts/stage3_ur5e/summary.json) · [逐行导读与案例](../../docs/walkthrough/stage_3.md)
