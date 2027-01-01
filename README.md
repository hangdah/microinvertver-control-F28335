# Boost + LLC + Inverter 微型逆变器整机闭环控制工程

## 项目链接

- 个人主页：[hangdah.github.io](https://hangdah.github.io/)
- 项目地址：[hangdah/microinvertver-control-F28335](https://github.com/hangdah/microinvertver-control-F28335)

## 工程目的

基于 TI TMS320F28335，在现有三级开环工程上逐步实现 Boost、LLC 和 Inverter 的整机闭环控制。

**闭环方案待确认**：各级控制目标与分工、反馈信号和标定、控制周期及启停保护策略。

## 当前阶段：整机软启动状态机调试

### 系统状态机

Timer1 每 5 ms 调度一次 [Microinverter_StateM()](APP/power_state.c)。三种启动模式都经过 `Rise`。

```text
Init  上电初始化，封锁四路 ePWM，延时 100 ms 后执行 20 ms 零偏自校准（1000 拍）并校验零点窗口
  ↓
Wait  等待 RunEnable = 1 连续保持 1.5 s（停机时置 adc_zero_calib.State.CalibRequest = 1 可手动重校）
  ↓
Rise  按 Config.RiseMode 选择启动方式
  ├─ RISE_OPEN_LOOP    开环 → Boost 1 s → LLC 0.5 s → Inverter 1 s → Run
  ├─ RISE_CLOSED_LOOP  闭环（默认）→ 两级解耦模式按方案一（Boost 限流建 V_75 → LLC 降频建 V_400 → 投入 V_400 外外环 + 放开限流与逆变双闭环幅值斜坡 → Run）；单电流环模式仅解封 Boost 斜坡 IRef（LLC/逆变封锁）
  └─ RISE_DIRECT       直接启动 → 预置目标 → 同步检查通过后解封四路 → Run

Run   三级保持运行目标
Err   故障状态预留，尚未接入
```

在 `Rise` 或 `Run` 中撤销运行许可、检测到已启动级跳闸或逆变器启动同步检查失败时，封锁全部输出并返回 `Wait`。尚未接入完整电气软件保护。详细设计见 [Control.md](md/Control.md)，硬件结构见 [HW.md](md/HW.md)，实验结果见 [Test_Result.md](md/Test_Result.md)。

### 中断调度

| 中断入口 | 触发与周期 | 当前操作 |
| --- | --- | --- |
| `ADC_SEQ1_IRQn()` | ePWM1 零点每 3 周期 SOCA（`SOCAPRD = ET_3RD`）→ SEQ1 → PIE 1.1，50 kHz | 读取 Pair 0/1（`V_in`、`I_in`、`V_75`、`I_L`）原始码、换算引脚电压并计算瞬时实际值；闭环使能时按模式执行两级解耦闭环（5 kHz `V_75` 中环 + 50 kHz `I_L` 内环与占空比前馈）或单 Boost 电感电流环（50 kHz）并更新 ePWM1 占空比；复位 SEQ1、清标志、应答 PIE |
| `ADC_SEQ2_IRQn()` | ePWM3 峰值 SOCB → SEQ2 → PIE 1.2，50 kHz | 读取 Pair 2/3（`V_400`、`V_out`、`I_L_inv`、`I_L_out`）原始码、换算引脚电压并计算瞬时实际值；累加 500 拍整周期 `V_400` 均值供 Timer1 外外环使用；逆变闭环使能时执行 50 kHz QPR 电压外环 + 电流/电压/母线前馈 + P 电流内环并更新 ePWM3/4（默认关闭），未使能时沿用 `Inverter_Step()` 逐点查表更新并检测逆变桥 OST；复位 SEQ2、清标志、应答 PIE |
| `PowerApp_Timer1_IRQn()` | CPU Timer1 → INT13，5 ms | 调度整机状态机、执行 `V_400` 慢速修正外外环微调 `V75Ref`（钳位 70～80 V）、清除 Timer1 标志，检查已启动级的 OST，尚未接入采样保护 |

### ADC 同步采样对与通道映射

ADC 工作在双排序器独立运行（`SEQ_CASC = 0`）、同步采样模式（`SMODE_SEL = 1`），PIE 1.1（`SEQ1INT`）与 PIE 1.2（`SEQ2INT`）独立响应，不使能合用向量 PIE 1.6（`ADCINT`）。

| 同步采样对 | ADCINA (S/H-A) | ADCINB (S/H-B) | 所属区域 | 排序器与结果寄存器 | 配对与优化理由 |
| --- | --- | --- | --- | --- | --- |
| **Pair 0** | `A0 = V_in` | `B0 = I_in` | 输入侧（低压） | SEQ1 · `CONV00` → `ADCRESULT0` / `ADCRESULT1` | 同步算输入功率，供保护及后续 MPPT 使用 |
| **Pair 1** | `A1 = V_75` | `B1 = I_L` | Boost 级（低压） | SEQ1 · `CONV01` → `ADCRESULT2` / `ADCRESULT3` | 同步采 75 V 软启动/过压保护与电感电流内环 |
| **Pair 2** | `A2 = V_400` | `B2 = V_out` | 高压双电压 | SEQ2 · `CONV08` → `ADCRESULT8` / `ADCRESULT9` | **省周期关键**：逆变侧一次转换同时拿到母线前馈与输出电压反馈，零时间差；DC-DC 侧也可共用该对读 `V_400` |
| **Pair 3** | `A3 = I_L_inv` | `B3 = I_L_out` | 逆变 LCL 双电流 | SEQ2 · `CONV09` → `ADCRESULT10` / `ADCRESULT11` | 严格同步锁存，直接做差得电容电流 `i_C = I_L_inv - I_L_out` 做有源阻尼 |

在 CCS 中可查看 `adc_sample` 各物理通道的 `Raw`、`Voltage`、`ZeroVoltage`、`Offset` 和 `ActualValue`，以及 `adc_zero_calib.State`（`Calibrated`、`FaultMask`、`CalibRequest`）。引脚电压按 3.0 V / 4095 换算，各通道直接按 `ActualValue = Gain * Voltage + Offset` 输出瞬时物理量；上电 `Init` 阶段自动对 `I_in`、`I_L`、`I_L_inv`、`I_L_out` 和离网 `V_out` 做 1000 拍（20 ms）零偏自校准并回写 `Offset = -Gain * ZeroVoltage`（`V_in`、`V_75`、`V_400` 保持原标定不自动清零）；默认 `Gain = 1.0f`、`Offset = 0.0f`（传感器标定系数与零点窗口待实测填入）。原模板 `adc_isr()` 与 `Timer1_IRQn()` 已移除。

## 软件架构

```text
main.c                       程序入口
├─ APP/power_app.c           系统初始化、全局调试视图绑定、时基和中断启动
│  ├─ APP/dcdc_drive.c       Boost（ePWM1）与 LLC（ePWM2）解耦驱动
│  ├─ APP/dcdc_control.c     DC-DC 三层解耦闭环（V_400 慢速外外环 + V_75 中环 + I_L 内环与占空比前馈）及单 Boost 电流环，默认关闭
│  ├─ APP/inverter_drive.c   ePWM3/4 初始化、正弦表生成、调制度写入及 50 kHz 查表步进（由 ADC SEQ2 中断调度）
│  ├─ APP/inverter_control.c 逆变双闭环控制（50 Hz 离网 QPR 电压外环 + 多路前馈 + P 电流内环，默认关闭，由 ADC SEQ2 中断调度）
│  ├─ APP/power_state.c      整机五态调度、软启动模式选择和急停/复位联锁
│  ├─ APP/adc.c              SEQ1/SEQ2 双排序器配置和独立采样中断入口
│  │  └─ APP/adc_sample.c    八路原始码读取、引脚电压换算与零偏自校准
│  └─ APP/timer1.c           Timer1 配置和 5 ms 慢速中断入口
└─ APP/power_bg.c            5 ms 后台非实时任务（矩阵键盘扫描与 LED3～LED5 状态指示）
APP/epwm.c                   底层 ePWM 外设配置
APP/APP_Libraries/           模块头文件、集中参数配置（power_config.h）与句柄定义
Libraries/                   TI F28335 芯片支持包（include 头文件、source 驱动/汇编、cmd 链接脚本、lib 静态库）
```

主流程依次调用 `PowerApp_Init()`、`PowerApp_Start()`，随后循环执行 `PowerBg_Task()`（5 ms 后台非实时任务：矩阵键盘扫描与 LED3～LED5 状态指示，不执行闭环控制或直接解除功率封锁）。各模块的对象名、获取接口和中断读写关系见[句柄结构](#句柄结构)。

## ePWM 时基与载波相位同步

各级配置频率保持为 Boost 150 kHz、LLC 300 kHz、逆变器 50 kHz，详见 [Control.md](md/Control.md)。各模块使用同一系统时钟，当前均为不分频、增减计数模式；Boost（ePWM1）比较值和软件强制统一在零点（`CC_CTR_ZERO`、`RLDCSF = 0`）装载。全局时基启动时紧挨着发出一次软件同步，建立 ePWM3/ePWM4 约 180° 的载波相位差。

### 时基启动与一次性同步

`PowerApp_Init()` 在初始化各级 PWM 前调用 `EPWM_TimeBase_Freeze()`，将 `TBCLKSYNC` 置 0。配置期间时基冻结，各级功率输出保持 Trip-Zone 封锁。

`PowerApp_Start()` 按以下顺序执行：

1. 检查四路硬件 OST 锁存标志。任一异常则重新封锁输出并返回。
2. 关中断（`DINT`）并向 ePWM2/3/4 的 `TBSTS.SYNCI` 写 1，在时基仍冻结期间清除旧同步事件锁存标志。
3. 在同一 `EALLOW/EDIS` 块内紧挨着置位 `TBCLKSYNC = 1` 与 `EPwm1Regs.TBCTL.bit.SWFSYNC = 1`，同步启动时基并发出唯一一次软件同步脉冲，将 ePWM1/2 与 ePWM3/4 之间的初始偏移 `Δφ₁` 压至最小且固定。
4. 启动 Timer1 并开放全局中断，保持功率输出封锁。

软件同步仅在启动流程中调用一次，不在 PWM ISR 中周期调用。ePWM1/2 的相位装载均禁用，同步脉冲不重装 Boost、LLC 的计数器；这两个不同频率的功率级继续按各自周期运行。

### 同步路径与相位配置

当前应用使用 `EPWM1_Init()`、`EPWM2_Init()` 以及 `Inverter_EPWM3_Init()`、`Inverter_EPWM4_Init()` 配置同步关系：

| 模块 | 同步路径及作用 | `SYNCOSEL` | `PHSEN` | 相位装载与方向 |
| --- | --- | --- | --- | --- |
| ePWM1 | 发出软件同步，分发至 ePWM2、ePWM4 | `TB_SYNC_IN` | `TB_DISABLE` | 不重装计数器 |
| ePWM2 | 将 ePWM1 同步脉冲转发至 ePWM3 | `TB_SYNC_IN` | `TB_DISABLE` | 不重装计数器 |
| ePWM3 | 经 ePWM2 接收同步，不输出同步脉冲 | `TB_SYNC_DISABLE` | `TB_ENABLE` | `TBPHS = 0`，`PHSDIR = TB_UP` |
| ePWM4 | 直接接收 ePWM1 同步，不输出同步脉冲 | `TB_SYNC_DISABLE` | `TB_ENABLE` | `TBPHS = p->PWM.TBPRD`，`PHSDIR = TB_DOWN` |

ePWM3/ePWM4 使用相同的 `TBPRD` 和 TBCLK 分频。同步后，ePWM3 从零点向上计数，ePWM4 从周期峰值向下计数，建立约半个载波周期的相位差；50 kHz 载波下对应约 10 μs。当前载波相位固定为这一配置，两种调制模式仍分别使用原有的正弦表格式和比较值更新算法。

### 验证状态

板上尚需验证上电封锁、Boost 零给定解封、LLC 倍频启动和降频、逆变桥零幅值和调制度斜坡、三级首脉冲、互补死区、停机及 Trip 行为，并检查 ADC SEQ1 与 SEQ2 中断周期均为 20 μs（且约 10 μs 错峰）、Timer1 周期约 5 ms，测量中断执行时间并确认无漏采。

## 句柄结构

当前主流程使用 **7 个应用层对象，6 种结构体类型**。每个模块静态保存自己的数据，`Get…Handle()` 返回已有对象的地址。函数里的 `p` 是局部指针，读代码时先看它的类型和来源。整机状态机通过接口调度各级，工程中没有额外的整机总句柄。

| 模块 | CCS 中的对象名 | 结构体定义 | 获取接口及实现 |
| --- | --- | --- | --- |
| 整机状态机 | `microinverter_stateM` | [MicroinverterStateMController](APP/APP_Libraries/power_state.h) | [GetMicroinverterStateMHandle()](APP/power_state.c) |
| Boost · ePWM1 | `epwm1_drive_controller` | [EPWMDriveController](APP/APP_Libraries/dcdc_drive.h) | [GetEPWM1DriveHandle()](APP/dcdc_drive.c) |
| LLC · ePWM2 | `epwm2_drive_controller` | [EPWMDriveController](APP/APP_Libraries/dcdc_drive.h) | [GetEPWM2DriveHandle()](APP/dcdc_drive.c) |
| DC-DC 闭环 | `dcdc_control_controller` | [DCDCControlController](APP/APP_Libraries/dcdc_control.h) | [GetDCDCControlHandle()](APP/dcdc_control.c) |
| 逆变桥 · ePWM3/4 | `inverter_controller` | [InverterController](APP/APP_Libraries/inverter_drive.h) | [GetInverterHandle()](APP/inverter_drive.c) |
| 逆变双闭环 | `inverter_control_controller` | [InverterControlController](APP/APP_Libraries/inverter_control.h) | [GetInverterControlHandle()](APP/inverter_control.c) |
| ADC 采样 | `adc_sample` | [ADCSample](APP/APP_Libraries/adc_sample.h) | [GetADCSampleHandle()](APP/adc_sample.c) |
| ADC 零偏自校准 | `adc_zero_calib` | [ADCZeroCalib](APP/APP_Libraries/adc_sample.h) | [GetADCZeroCalibHandle()](APP/adc_sample.c) |

**说明**：原模板旧控制器 `function.c/.h` 及旧中断 `adc_isr()`、`Timer1_IRQn()` 已删除，Boost 驱动统一使用 `GetEPWM1DriveHandle()`。

### 中断与对象的读写关系

[PowerApp_Init()](APP/power_app.c) 先初始化三级驱动和 DC-DC/逆变闭环模块，再初始化整机状态机，随后配置 ADC、触发源和 Timer1。`adc_sample` 静态初始化时各通道增益为 1，偏移和采样数据为 0。下图的箭头表示运行期间的调用或数据访问关系。

```text
PowerApp_Timer1_IRQn()  每 5 ms
├─ Microinverter_StateM()   读写 microinverter_stateM，检查各级运行和跳闸状态
│  ├─ Boost     → epwm1_drive_controller       启停、开环调占空比
│  ├─ LLC       → epwm2_drive_controller       启停、调周期
│  ├─ Inverter  → inverter_controller          启停、调幅值
│  ├─ DC-DC 环  → dcdc_control_controller      方案一两级解耦/单电流环闭环软启动、动态限流与停机联动
│  └─ 逆变环    → inverter_control_controller  闭环软启动使能与停机联动
└─ DCDCControl_SlowCompute()   V_400 整周期均值就绪且外外环使能时微调 V75Ref（钳位 70～80 V）

ADC_SEQ1_IRQn()  50 kHz（ePWM1 零点每 3 周期 SOCA）
├─ adc_sample               更新 Pair 0/1（V_in、I_in、V_75、I_L）：读取原始码 → 换算引脚电压 → 线性换算瞬时实际值
└─ dcdc_control_controller  State.Enable 为 1 时按 Loop.ControlMode 执行 5 kHz V_75 中环 + 50 kHz I_L 内环（含占空比前馈）或单电流环，经 EPWM1_SetDuty() 更新 ePWM1

ADC_SEQ2_IRQn()  50 kHz（ePWM3 峰值 SOCB）
├─ adc_sample                   更新 Pair 2/3（V_400、V_out、I_L_inv、I_L_out）：读取原始码 → 换算引脚电压 → 线性换算瞬时实际值
├─ dcdc_control_controller      经 DCDCControl_AccumV400() 累加 500 拍瞬时 V_400 求均值（滤除 100 Hz 纹波）
├─ inverter_control_controller  State.Enable 为 1 时执行 50 kHz QPR 电压外环 + 输出电流前馈 + P 电流内环 + 输出电压/母线前馈，经 Inverter_SetModulation() 更新 ePWM3/4
└─ inverter_controller          State.Enable 为 0 时逆变器启动后经 Inverter_Step() 读取幅值和正弦表，推进索引，更新 ePWM3/4 并检测逆变桥 OST
```

Timer1 和 ADC SEQ2 中断访问同一个 `inverter_controller`，全工程不启用 ePWM 中断。`inverter_handle` 是指向它的指针。`dcdc_control_controller` 和 `inverter_control_controller` 默认关闭（`State.Enable = 0`），开环软启动与直接启动期间不改写 PWM；`RISE_CLOSED_LOOP` 已实现方案一两级解耦三层闭环软启动与单 Boost 电流环软启动，传感器标定系数与各环路参数整定尚未完成，状态机保护判断也尚未接入 ADC 数据。

### 常用字段与 CCS 观察点

**整机状态机**的 `Config` 保存启动模式、等待时间和三级斜坡参数，`State` 记录运行许可和实际进度。

| CCS 表达式 | 含义 |
| --- | --- |
| `microinverter_stateM.State.RunEnable` | 整机运行许可，初始为 0 |
| `microinverter_stateM.State.StateM` | 整机当前状态，取值见 [Control.md](md/Control.md) |
| `microinverter_stateM.State.RiseStep` | 软启动当前进行到哪一级 |
| `microinverter_stateM.State.Ref[0]` 至 `Ref[2]` | 依次为 Boost、LLC、逆变器的归一化启动进度，范围 0～1 |
| `microinverter_stateM.Config.WaitTicks` / `microinverter_stateM.State.WaitTicks` | 前者是等待目标，后者是已等待拍数，每拍 5 ms |

**三级驱动**都按 `Config`（配置）、`PWM`（初始化换算结果及生效参数）、`State`（在线给定与运行状态）组织。Boost 和 LLC 各有一份数据，`Module` 决定操作 ePWM1 还是 ePWM2。逆变器用一个对象管理两个桥臂。

| 对象 | 常用字段 | 如何理解 |
| --- | --- | --- |
| Boost | `Config.Duty`、`State.Duty`、`PWM.Duty` | 依次为开环目标、在线给定、按比较计数换算的占空比。目标为 0.24、斜坡进度为 50% 时，在线给定为 0.12。`PWM.Duty` 随 `PWM.Compare` 更新，受计数取整影响 |
| LLC | `PWM.TBPRD`、`State.LLCTBPRD` | 前者是初始化换算的目标周期，后者是当前写入的周期计数。软启动时固定占空比，通过改变周期调频 |
| 逆变器 | `Config.ModulationIndex`、`State.AmplitudeScale` | 前者用于生成正弦表，后者由状态机调节，供 SEQ2 中断中的 `Inverter_Step()` 缩放幅值 |
| 逆变器 | `State.Index`、`SineTable` | 当前查表索引和 1000 点正弦表，有效下标为 0～999 |
| 三级共用 | `State.Initialized`、`State.Running` | 分别表示初始化完成和软件运行标志。检查硬件封锁还需查看对应 ePWM 的 `TZFLG.bit.OST` |
| DC-DC 闭环 | `Config.ControlMode`、`Config.IRefTarget`、`State.Enable`、`State.V400LoopEnable` | 闭环模式（`0=DCDC_MODE_DUAL_LOOP` 两级解耦三层闭环，`1=DCDC_MODE_CURRENT_LOOP` 单电流环）、单电流环目标电流、闭环使能与 `V_400` 慢速外外环使能标志 |
| DC-DC 闭环 | `State.V75Ref`、`State.V75`、`State.V400Avg`、`State.IRef`、`State.IRefLimit`、`State.ILimitActive`、`State.DutyFF`、`State.Duty` | `V_75` 中环给定与 5 kHz 均值、SEQ2 500 拍 `V_400` 均值、电流给定与动态限流上限、限流停坡标志、占空比前馈及合成占空比（PI 与限幅为占位值，待整定） |
| 逆变双闭环 | `State.Enable`、`State.AmplitudeScale`、`State.VRef` | 闭环使能标志、参考正弦幅值比例（0～1）、本拍 50 Hz 正弦电压瞬时参考（默认目标峰值 311.127 V，对应 220 Vrms） |
| 逆变双闭环 | `State.QPROut`、`State.IRef`、`State.Modulation` | QPR 电压外环输出、叠加 `I_L_out` 前馈后的电感电流给定、叠加 `V_out` 并除以 `V_400` 限幅后的归一化调制度 `m`（当前增益与限幅均为占位值，待整定） |

**ADC 采样**按物理量保存八份独立的 `ADCSampleChannel`：`V_in`（A0）、`I_in`（B0）、`V_75`（A1）、`I_L`（B1）、`V_400`（A2）、`V_out`（B2）、`I_L_inv`（A3）、`I_L_out`（B3）。以 `V_in` 为例，CCS 中查看 `adc_sample.V_in.Raw`（12 位原始码）、`adc_sample.V_in.Voltage`（引脚电压）和 `adc_sample.V_in.ActualValue`（瞬时实际值）。每路独立计算 `ActualValue = Gain * Voltage + Offset`，采样层不做低通滤波，各控制模块直接读取 `ActualValue` 并按需做滤波或平均。默认输出仍为引脚电压（V），配置传感器标定参数后可通过 `GetADCSampleHandle()->V_400.ActualValue` 等方式读取对应物理量；逆变侧 `I_L_inv` 与 `I_L_out` 严格同步锁存，可直接做差计算 LCL 电容电流 `i_C = I_L_inv - I_L_out`。

### 其他调试与算法对象

| 对象或类型 | 结构和当前用途 |
| --- | --- |
| [MPPT](APP/APP_Libraries/mppt.h) | `uinv_dcdc_mppt_t_I` 和 `uinv_dcdc_mppt_t_V` 是两种算法数据类型，当前主流程未调用 |
| [DAC_Debug_1](APP/dac.c) / [SCIA_Debug_1](APP/sci.c) | DAC 和串口调试对象。当前 `ADC_SEQ1_IRQn()` / `ADC_SEQ2_IRQn()` 未向它们提交采样数据 |
| `CpuTimer1`、`AdcRegs`、`EPwm1Regs` 等 | TI 设备支持库提供的定时器对象和外设寄存器映射，与上面的应用层对象分开管理 |

### 驱动接口约定

LLC 固定占空比调频期间忽略占空比设置请求。其余情况下初始化和占空比设置接口直接应用给定值，不返回成功码。调用方负责提供有效句柄和参数，确保频率为正、周期和死区在寄存器范围内，且占空比取整后满足 `0 < Compare < TBPRD`。`State.Initialized` 只表示初始化流程已执行完成。仅 Boost 在线给定允许取整到零，此时 AQ 强制 A 低。停机仍须通过 OST 关闭两路。
