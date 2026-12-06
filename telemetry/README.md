# 机械载荷谱与相对疲劳分析

本模块离线分析 Stage 1 输出的关节侧指令力矩。在同几何、同材料、同载荷路径假设下比较两段载荷谱。MuJoCo 外观网格没有提供从指令力矩到危险截面应力的标定；本模块输出相对指标，不推算绝对应力（MPa）或绝对循环寿命。

## 计算两组遥测

从仓库根目录运行，使用现有 Python 3.10 虚拟环境。分析器接受 Stage 1 的带列名 CSV 和结构化 NPY（禁止 pickle）；两次运行须采用同一关节顺序和单位。

```bash
.venv/bin/python -m telemetry.fatigue_metrics \
  artifacts/stage_2/guarded.npy artifacts/stage_2/raw.npy \
  --tau-max 40 40 --output /tmp/guard_vs_raw.json
```

Python 接口 `compare(case_path, baseline_path, config)` 直接读取已校验的 `GuardrailConfig` 的活动轴、轴名和 `tau_max`，也可传入按轴排列的力矩限值。返回值与 CLI 的 JSON 相同。`case.joints` 和 `case.machine` 包含对照指标和 `D_rel`，`baseline` 保留分母的原始指标。输入仅需 `t_now_s`、`dt_s`、`drive_enable`、`tau_safe_i_Nm` 和 `dtau_dt_i_Nm_s`。

| 指标 | 单轴 | 整机 |
|---|---|---|
| 峰值力矩 | 有效帧上取绝对值最大值 | 全部活动轴的最大值 |
| RMS 力矩 | 先按实际 dt 加权平均平方，再开方 | 时间按 dt 加权、轴等权 |
| 饱和时长 | 对达到或超过配置限幅的帧累加实际 dt，输出 ms。相对浮点容差 1e−12 | 任一轴饱和即计入，该帧只计一次 |
| 冲击峰值与 P99 | 直接使用导出的力矩变化率绝对值，单位 N·m/s | 合并活动轴的有效样本；P99 使用线性插值 |
| 相对损伤指标 | 对同一轴分别求 Σn·amplitudeᵖ，再取工况与基准的比 | 先分别跨轴求和，再取比。不同传动轴的几何系数可能不同，此值表示整机指令谱的等权汇总 |

仅 `drive_enable=True` 的采样进入上述统计。禁能帧和缺采样间隙都会断开雨流时程；每段独立保留首尾半循环。间隙以相邻时间戳差与当前帧 dt 是否一致识别。重新使能帧的冲击量保留 Stage 1 对零起点斜坡的实测值。输出同时记录有效时长和段数；两次运行的暴露时长不同会影响累计比值。分母为零或工况无有效帧时，`D_rel` 输出 JSON `null`。

`rainflow(signal)` 逐条产出 `range`、`amplitude`、`mean`、`count` 和原始样本索引。`mean` 保留供后续分析，本阶段公式只使用幅值和次数。九点例的 7 条期望记录逐一固定在单测中。[参考算例与循环表](https://www.mathworks.com/help/signal/ref/rainflow.html)

## 单向 FEA 表格

以下示例一个读取关节指令，另一个读取独立的六维合成校验载荷。两者均写出 `loads.csv` 和 `metadata.json`。输出时间窗为闭区间，使用源时间戳，不重采样。脚本对力矩历史保留所有采样（含禁能时的已下发零值）。

```bash
.venv/bin/python -m telemetry.export_fea_loads \
  artifacts/stage_2/guarded.npy /tmp/rg_joint --kind joint_command \
  --frame 'model joint axes, positive along increasing q' --reference-point 'joint coordinates' \
  --start .74 --end .80

.venv/bin/python -m telemetry.export_fea_loads \
  telemetry/tests/fixtures/wrench.csv /tmp/rg_wrench --kind wrench \
  --frame 'right-handed flange frame, load acting on flange' --reference-point 'flange origin' \
  --start .1 --end .3
```

- `joint_command` 读取 `tau_safe_i_Nm`；`joint_reaction` 读取明确给出的 `tau_reaction_i_Nm`。
- `wrench` 读取 `t,Fx,Fy,Fz,Mx,My,Mz`，也接受 `t_now_s`。力使用 N，关于所声明参考点的力矩使用 N·m。六维载荷必须来自具备这些通道的独立输入。坐标变换、参考点平移以及作用力／反作用力的符号换算由数据提供方完成。
- 元数据给出通道单位、坐标系、参考点、窗口、有效采样率、每通道绝对峰值对应的带符号值与时刻，另列合力与合力矩峰值。等幅峰值取首次。非均匀采样保留原始时刻，仅报告平均有效采样率；单样本窗的采样率为 null。
- 在 ANSYS 等求解器中，将时间列和相应载荷列映射到已选几何、坐标系与作用点。CSV 与元数据通过 SHA-256 对应。该验证覆盖表格载荷的导出及读回。

## 复现实验

```bash
PYTHONPATH=build-Release .venv/bin/python -m telemetry.synthetic_impact artifacts/stage_2
PYTHONPATH=build-Release .venv/bin/python -m pytest -q telemetry/tests
ctest --test-dir build-Debug --output-on-failure
ctest --test-dir build-Release --output-on-failure
```

实验包含 2 秒、1 kHz 的同一段两轴请求。低频基准只含 2 Hz 与 3 Hz 正弦；Raw 另叠加 100 Hz 突发震荡、阶跃和短脉冲；RoboGuard 收到逐点相同的 Raw 请求。两轴变化率限幅分别为 300 和 240 N·m/s，合成反馈为 q=dq=0，以隔离变化率限幅的作用。两组的使能时间线一致。每 128 帧清空一次遥测队列并核对总帧数。

指标和原始输入见[合成试验 JSON](../artifacts/stage_2/comparison.json)，公式推导与练习见[Stage 2 导读](../docs/walkthrough/stage_2.md)。
