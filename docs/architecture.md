# RoboGuard 接口契约 v0.3

本稿定义 Stage 1 静态库 libroboguard 和 Python 扩展的控制周期边界。配置在管道构造时校验并复制；非法配置抛出 invalid_argument。默认限值供合成测试使用。

```text
适配器 → GuardrailInput → [指令接收 → 故障判定 → FSM → 力矩滤波] → GuardrailOutput → 适配器
                                       ↑
                              GuardrailConfig
```

## 表示与所有权

一个管道实例对应一个机器人、一个有序关节表和一条单写者控制时间线。模型映射、浮动基座换算和单位转换由适配器在边界完成。每轴顺序以配置的关节顺序为准。`N=dof` 满足 `1 ≤ N ≤ kMaxDof=32`，UR5e 取 6，Go2 取 12，预留 29 轴。每轴浮点量为 float64，以固定容量 32 存放。只读写前 N 个活动项，输出尾部置零。状态、上次采纳的指令、上一拍输出和所有工作区归实例所有，在启用前预分配。step() 使用固定容量的局部数组和实例内存。Debug 与 Release 均有 10,000 拍分配测试。

## GuardrailInput（每个伺服周期）

| 字段 | 类型与单位 | 来源与不变量 |
|---|---|---|
| `t_now`，`dt` | float64，s | 本拍单调时钟读数和实际周期；时间必须有限。首拍 dt 取配置的名义周期，此后等于相邻读数差且为正 |
| `has_command` | bool | 本拍是否收到完整新包；为假时忽略包字段，并沿用已采纳的指令时间戳 |
| `seq_id`，`t_issue` | uint64，无量纲；float64，s | 指令包序号、生成时间。与 t_now 使用同一单调时基，适配器负责对时。首包可从 0 开始，其后只接收严格递增序号及非递减生成时间；未来时间戳无效；重启序列须先重新初始化 |
| `tau_cmd[N]` | float64，N·m | 指令包里的关节侧请求力矩，与正关节运动同向为正。仅完整、有限且通过时序检查的包可覆盖缓存 |
| `q[N]`，`dq[N]` | float64，rad、rad/s | 当前关节位置和速度；角度采用模型关节零位、连续展开到配置的限位区间所用坐标 |
| `tau_meas[N]`，`temperature[N]`，`tilt` | float64，N·m、°C、rad | 实测关节力矩、驱动温度与机体竖直轴相对重力反方向的夹角（0 至 π）。分别带 `has_tau_meas`、`has_temperature`、`has_tilt` 布尔位；启用的监测项缺测时触发输入故障 |
| `enable`，`external_estop`，`reset` | bool | 运行许可、独立急停电平、人工复位请求。复位取上升沿，持续保持复位信号无重触发作用 |

`plan_age = t_now − accepted.t_issue`，单位 s，只基于已采纳指令计算，重复/乱序包不能刷新指令龄。序号间隙表示观察到的缺包数；无新包的伺服拍数与缺包数分别计量。上一拍 `tau_prev` 来自管道自身的已发布输出，首次使能前适配器须确认驱动处于零力矩起点。

## GuardrailConfig（启用前校验）

| 字段 | 单位 / 类型 | 配置不变量 |
|---|---|---|
| `dof`，`joint_names[N]` | 轴数、名称 | 名称唯一，适配器按同一表加载输入和输出；运行中固定 |
| `nominal_dt`，`age_soft`，`age_hard` | s | 名义周期 > 0，0 < 软阈值 < 硬阈值 |
| `q_min[N]`，`q_soft_min[N]`，`q_soft_max[N]`，`q_max[N]` | rad | 每轴硬下限 < 软下限 < 软上限 < 硬上限 |
| `dq_max[N]`，`tau_max[N]`，`dtau_max[N]`，`power_max[N]` | rad/s、N·m、N·m/s、W | 每轴均为正幅值；逐轴正向机械功率上限，制动方向保留 |
| `kd[N]`，`weight[N]` | N·m·s/rad，无量纲 | 阻尼系数非负；偏离原始指令的二次代价权重严格为正 |
| `degraded_target_scale`，`degraded_rate_scale` | 无量纲 | 两项均为有限数且取值 (0, 1]。默认 0.5 和 1.0，仅 DEGRADED 使用。分别缩放目标力矩与可用力矩变化率 |
| `monitor_tau`，`monitor_temp`，`monitor_tilt` | bool | 启用相应传感器数据的校验和保护 |
| `tau_trip[N]`，`temp_trip[N]`，`tilt_trip` | N·m、°C、rad | 实测力矩跳闸幅值 > 0；超温值按驱动规格配置；倾角阈值在 (0, π]。仅对启用项生效 |
| `slack_weight`，`coupling_weight` | 数值罚权 | 正且有限，后者在启用耦合时校验。分别乘以逐轴和耦合残差的平方；按下文规定的单位代入 |
| `coupling`，`coupling_row[N]`，`coupling_limit` | 枚举、系数、上界 | 默认 OFF。LINEAR 启用一行线性预算，系数与上界单位相容；TOTAL_ABS_POWER 启用全轴绝对功率和预算，上界为正，单位 W |
| `recovery_ticks`，`max_iterations` | 正整数，拍、次 | 连续健康拍数及单次耦合求解的迭代上限（1–256，默认 80），初始化时固定 |

启用字段中的数值须有限，配置校验失败则保持禁止驱动。UR5e 与 Go2 的适配器按 YAML 的关节表长度构造同一配置类型。UR5e 传 6 轴，Go2 传 12 轴并启用倾角保护。两机型的适配器分别负责模型坐标映射和反馈采集。[UR5e 配置](../configs/ur5e_guardrail.yaml) · [Go2 配置](../configs/go2_guardrail.yaml)

## GuardrailOutput（每拍写满一帧）

| 字段 | 类型与单位 | 不变量与用途 |
|---|---|---|
| `state`，`fault_flags`，`latched_flags` | FsmState，两个 uint32 位掩码 | 本拍最终状态、当拍故障、急停锁存原因 |
| `command_valid`，`accepted_seq`，`plan_age` | bool、uint64、s | 有已采纳指令时，序号和龄对应同一条缓存记录；从未采纳时有效位为假，序号和龄填 0 |
| `tau_raw[N]`，`tau_safe[N]` | N·m | 前者是最近采纳的请求（尚无指令时为零），后者是本拍交给适配器的有限力矩 |
| `dtau_dt[N]` | N·m/s | 正常使能拍取 (tau_safe − tau_prev)/dt。禁止驱动帧和无有效周期帧填 0，分析时依据 drive_enable 筛选 |
| `drive_enable` | bool | 允许驱动执行力矩命令。为假时 tau_safe 填零，适配器请求禁能 |
| `sequence_gap`，`missing_sequences`，`ticks_without_accept` | uint64，包、包、拍 | 新采纳序号直接跳过的包数、历史累计跳号数、连续未采纳新包的控制拍数。时基错误时保留缓存序号、力矩和上次有效指令龄 |
| `position_slack[N]`，`speed_slack[N]`，`power_slack[N]`，`coupling_slack` | N·m、N·m、W、耦合行单位 | 本拍输出力矩代入各软边界的正部残差；无松弛时为零。速度项记录违反制动力矩边界的量 |
| `solve_us` | µs | 单调计时的滤波求解耗时；跳过求解的帧填 0 |

### 滤波器的硬约束、目标与松弛

令 x 为本拍输出，p 为上一拍已发布力矩。每轴硬区间是 [-tau_max, +tau_max] 与 [p − r·dt, p + r·dt] 的交集。r 是当拍有效变化率上限，DEGRADED 取 degraded_rate_scale·dtau_max，其余使能状态取 dtau_max。禁能时输出零，重新使能从零斜升。连续使能时 p 已位于硬幅值区间内，故 p 本身就是可行点。浮点运算若把端点舍入到斜率界外，端点向 p 收回一个 ULP。外部急停等禁能帧直接切断驱动。

ACTIVE 的跟踪目标 u 为采纳的原始力矩，DEGRADED 取 degraded_target_scale 倍请求，同时将每轴变化率上限乘 degraded_rate_scale。UR5e 配置取 1.0、0.5，保留目标中的重力补偿并减缓力矩变化。SAFE_DAMPING 的目标为 −kd·dq。三者均经过同一投影。定义 [z]₊ = max(0,z)，最小化加权跟踪代价 ½Σ weightᵢ(xᵢ−uᵢ)² 加下列平方罚项。等价的 QP 为每行引入非负松弛 s ≥ ax−b，并对 s² 加权。以下变量以表中 SI 单位的数值进入目标函数。改变功率单位时须同时换算罚权。

| 软边界 | 单轴残差或整机残差，罚项为 ½ρs² |
|---|---|
| 位置上软区 | 允许的向外力矩 b = tau_max·clip((q_max−q)/(q_max−q_soft_max),0,1)，s = [x−b]₊。下软区镜像处理，s = [−x−b]₊ |
| 超速制动 | 当 abs(dq) ≥ dq_max，s = [sign(dq)·x]₊；其余速度下 s=0 |
| 正向功率 | s = [x·dq−power_max]₊。负功率制动对此项的贡献为零 |
| 可选耦合行 | LINEAR 取 g(x)=Σ aᵢxᵢ；TOTAL_ABS_POWER 取 g(x)=Σ abs(dqᵢxᵢ)。s=[g(x)−coupling_limit]₊。每次配置可选一种，单轴三项始终独立生效 |

逐轴三项取 ρ=slack_weight，耦合行取 ρ=coupling_weight。有限罚权允许跟踪偏差与软边界违约折中，硬区间优先。小幅松弛也如实输出；位置屏障描述力矩方向，硬位置越界由独立反馈保护跳闸。

固定耦合乘子时，逐轴目标严格凸，最多五段，每段可直接计算导数零点并截入硬区间。启用耦合且零乘子解超预算时，二分求 λ=ρ·[g(x(λ))−limit]₊。默认最多 80 次，乘子区间宽度收敛阈值为 1e−13·max(1,λ)。软边界有残差时置 SOFT_RELAXED。非有限有效输入、非法硬区间或数值求解异常（含迭代上限耗尽）置 FILTER_FAILURE，当拍进入 ESTOP、禁能并清零输出。反馈硬限、外部急停等有各自的锁存位。

## FsmState

枚举底层为 uint8，无物理单位。每拍只发布一个状态。裁决依次检查急停或不可恢复故障、已有急停锁存、运行许可、硬超时、软超时、健康恢复。显式关闭运行许可进入 IDLE 并禁能。下表定义其余主要入口。

| 值 | 状态 | 进入、输出与恢复 |
|---|---|---|
| 0 | INIT | 启动、校验配置及时间基；首个有效周期进入 IDLE，输出禁能 |
| 1 | IDLE | 等待运行许可、健康反馈及新鲜首包，齐备后进入 ACTIVE |
| 2 | ACTIVE | 正常滤波。达到软超时阈值进入 DEGRADED；达到硬阈值可直接进入 SAFE_DAMPING |
| 3 | DEGRADED | 受限运行，保持变化率约束。硬超时转 SAFE_DAMPING；连续健康 recovery_ticks 拍转 ACTIVE |
| 4 | SAFE_DAMPING | 硬超时后以阻尼目标接管。获得新鲜指令且连续健康 recovery_ticks 拍后转 DEGRADED，重新累计恢复拍数 |
| 5 | ESTOP | 外部急停、无效必需反馈/时基、硬限越界、超温/过矩/倾角跳闸或滤波器数值故障触发禁能。所有触发源解除且连续健康 recovery_ticks 拍后，新的显式 reset 上升沿才允许清锁并转 IDLE |

健康拍要求反馈有效、无活动跳闸源、指令新鲜且指标回到配置的运行范围。任一条件中断即清零恢复计数。超速触发 DEGRADED 并施加速度边界，反馈硬限或滤波器数值故障按更高优先级处理。锁存 FILTER_FAILURE 后，具备有效数据的恢复拍会从零力矩起点复查求解；持续数值故障会清空健康拍计数。无有效指令的启动阶段停留 IDLE。

## FaultFlags

uint32 位掩码，无物理单位。0 表示无故障，按位或允许同拍报告多个原因。未分配位写零。进入 ESTOP 时把当拍故障并入 latched_flags，急停期间新增原因继续并入；仅成功显式复位后清除。

| 位 | 名称 | 触发条件 |
|---|---|---|
| 0 | NONFINITE | 必需反馈或收到的新包数值出现 NaN/Inf；坏包拒收；非有限值同时置 FILTER_FAILURE 并触发急停 |
| 1 | OVER_TEMP | 启用温度监测且任一温度 ≥ 跳闸阈值 |
| 2 | OVER_TORQUE | 启用力矩监测且任一实测力矩绝对值 ≥ 跳闸阈值 |
| 3 | OVER_SPEED | 任一关节速度绝对值 > dq_max |
| 4 | OVER_TILT | 启用倾角监测且 tilt ≥ tilt_trip |
| 5、6 | AGE_SOFT、AGE_HARD | 软区间 [age_soft, age_hard) 或硬区间 [age_hard, +∞)；同一拍择一置位 |
| 7 | EXTERNAL_ESTOP | 外部急停信号有效 |
| 8、9 | STALE_PACKET、SEQ_GAP | 拒收重复、倒序、生成时间倒退的包；或新采纳序号跳过中间序号 |
| 10 | INVALID_TIME | 非正周期、时钟倒退或未来指令时间戳；无效本地时基触发急停，未来包拒收 |
| 11、12 | HARD_POSITION、FILTER_FAILURE | 位置越出硬区间；或必需输入含 NaN/Inf、硬区间非法、求解异常 |
| 13 | MISSING_FEEDBACK | 配置要求的监测量缺失 |
| 14 | SOFT_RELAXED | 至少一个逐轴或耦合软约束残差大于零 |
| 15 | INVALID_FEEDBACK | 已启用的倾角读数超出物理定义域 [0,π] |

## 遥测和构建模式

管道内的 256 帧固定容量 FIFO 供一个生产者、一个消费者使用。push/pop 以无锁原子索引和 acquire/release 顺序传递帧。写满丢弃新帧并累计 dropped，控制输出继续更新。每帧包含轴数、时间、q、dq 和完整输出。C++ 用 pop_telemetry 逐帧取出；Python 的 drain_telemetry 在调用方分配快照列表。export_telemetry 可将同一批快照写为 CSV 或结构化 NPY，保留 uint64 序号。Python 包装器和离线导出位于 C++ step() 的实时边界之外。

Debug 保留 Eigen 断言并在测试窗口关闭 Eigen 分配开关；Debug 和 Release 均用进程内全局 new 与静态链接调用点的 malloc 家族计数验证控制线程。性能验收采用 Release -O3，计量整个 step()（含遥测入队），单位 µs。分位数取向上取整的秩。
