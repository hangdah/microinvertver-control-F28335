# 启动模式与参数配置指南（Guide）

本文档按 **开环软启动**、**直接开环启动**、**闭环软启动 / 闭环调试** 三种模式，逐一列出需要修改的文件、完整代码名称（句柄与字段名）、当前默认值及物理含义，供编译前改参和 CCS 在线调试对照使用。

> **通用前提**：
> - 上电初始化（`PowerApp_Init()`）后，四路 ePWM（Boost / LLC / 逆变两桥臂）均保持硬件 OST 封锁，状态机停在 `MICRO_STATE_WAIT`，等待手动将 `microinverter_stateM.State.RunEnable` 置 `1` 才开始起机。
> - 修改任意 `Config` 中的频率、死区、调制模式或控制器离散参数后，需在**停机封锁状态下重新初始化**（或修改源码后在 CCS 重新编译烧录）；请勿在 `Rise` / `Run` 过程中在线切换启动模式。
> - 中断节拍基准：`PowerApp_Timer1_IRQn()` 周期为 **5 ms**（`APP/power_app.c` 中 `POWER_APP_TIMER1_PERIOD_US = 5000.0f`）；`ADC_SEQ1_IRQn()` 与 `ADC_SEQ2_IRQn()` 均为 **50 kHz**（20 μs，错峰 10 μs）。

---

## 模式总览

启动模式由 [APP/microinverter_stateM.c](APP/microinverter_stateM.c) 中 `Microinverter_StateM_Init()` 里的 `p->Config.RiseMode` 决定（CCS 中对应表达式 `microinverter_stateM.Config.RiseMode`）：

| 模式枚举值 | 数值 | 对应调度函数 | 行为简介 | 当前工程状态 |
| --- | :-: | --- | --- | --- |
| `RISE_OPEN_LOOP` | `0`（默认） | `StateMRiseOpenLoop()` | 等待 → Boost 占空比斜坡 → LLC 降频斜坡 → 逆变幅值斜坡 → `Run` | 已实现，闭环默认旁路 |
| `RISE_CLOSED_LOOP` | `1` | `StateMRiseClosedLoop()` | 闭环软启动入口 | **单 Boost 电感电流环软启动已实现**（仅启动 Boost，LLC/逆变保持封锁）；双闭环整机软启动仍预留停在 `Rise` |
| `RISE_DIRECT` | `2` | `StateMRiseDirect()` | 等待 → 预置满目标 → 同步校验通过后同拍解封四路 → `Run` | 已实现，闭环默认旁路 |

---

## 一、开环软启动（`RISE_OPEN_LOOP`）

选择开环软启动时，系统依次完成 **Boost 占空比爬升 → LLC 变频（600 kHz → 300 kHz）→ 逆变正弦幅值爬升**，期间两路闭环控制模块（`dcdc_control`、`inverter_control`）默认关闭且不干涉 PWM 输出。

### 1.1 状态机模式与斜坡时间参数

- **所在文件**：[APP/microinverter_stateM.c](APP/microinverter_stateM.c) → `Microinverter_StateM_Init()`
- **句柄对象名**：`microinverter_stateM`

| 源码赋值位置（代码名称） | CCS 观察/修改表达式 | 默认值 | 含义与换算 |
| --- | --- | --- | --- |
| `p->Config.RiseMode` | `microinverter_stateM.Config.RiseMode` | `RISE_OPEN_LOOP`（`0`） | 选择开环软启动模式 |
| `p->Config.WaitTicks` | `microinverter_stateM.Config.WaitTicks` | `300U` | `RunEnable = 1` 连续等待拍数（每拍 5 ms，默认 1.5 s） |
| `p->Config.RampTicks[RISE_BOOST]` | `microinverter_stateM.Config.RampTicks[0]` | `200U` | Boost 占空比从 0 升至目标值的拍数（默认 1.0 s） |
| `p->Config.RampTicks[RISE_LLC]` | `microinverter_stateM.Config.RampTicks[1]` | `100U` | LLC 周期从起始值升至目标值的拍数（默认 0.5 s） |
| `p->Config.RampTicks[RISE_INVERTER]` | `microinverter_stateM.Config.RampTicks[2]` | `200U` | 逆变正弦幅值比例 `AmplitudeScale` 从 0 升至 1 的拍数（默认 1.0 s） |

> 注：`LLCStartTBPRD`（起始倍频周期，默认 `125` 对应 600 kHz）、`LLCDeltaTBPRD`（默认 `125`）和 `RampStep[0..2]` 均由 `Microinverter_StateM_Init()` 根据 `epwm2_drive_controller.PWM.TBPRD` 与 `RampTicks[]` 自动换算，无需手动修改。

### 1.2 Boost（ePWM1）开环目标参数

- **所在文件**：[APP/epwm_drive.c](APP/epwm_drive.c) → `epwm1_drive_controller` 静态初值
- **句柄对象名**：`epwm1_drive_controller`

| 结构体字段（代码名称） | CCS 表达式 | 默认值 | 含义与单位 |
| --- | --- | --- | --- |
| `epwm1_drive_controller.Config.CPUFrequencyHz` | `epwm1_drive_controller.Config.CPUFrequencyHz` | `150000000.0f` | 系统时钟频率，Hz（须与 PLL 实际配置一致） |
| `epwm1_drive_controller.Config.PWMFrequencyHz` | `epwm1_drive_controller.Config.PWMFrequencyHz` | `150000.0f` | Boost 开关频率，Hz（换算 `TBPRD = 500`） |
| `epwm1_drive_controller.Config.Duty` | `epwm1_drive_controller.Config.Duty` | `0.24f` | **Boost 开环软启动目标占空比**（范围 0～1，软启动按 `Config.Duty × Ref[0]` 爬升） |
| `epwm1_drive_controller.Config.DeadTimeUs` | `epwm1_drive_controller.Config.DeadTimeUs` | `0.2f` | ePWM1A/1B 双沿死区时间，μs |

### 1.3 LLC（ePWM2）开环目标参数

- **所在文件**：[APP/epwm_drive.c](APP/epwm_drive.c) → `epwm2_drive_controller` 静态初值
- **句柄对象名**：`epwm2_drive_controller`

| 结构体字段（代码名称） | CCS 表达式 | 默认值 | 含义与单位 |
| --- | --- | --- | --- |
| `epwm2_drive_controller.Config.CPUFrequencyHz` | `epwm2_drive_controller.Config.CPUFrequencyHz` | `150000000.0f` | 系统时钟频率，Hz |
| `epwm2_drive_controller.Config.PWMFrequencyHz` | `epwm2_drive_controller.Config.PWMFrequencyHz` | `300000.0f` | **LLC 稳态目标频率**，Hz（换算目标 `TBPRD = 250`，软启动自动从倍频 `TBPRD = 125` 即 600 kHz 降频至此） |
| `epwm2_drive_controller.Config.Duty` | `epwm2_drive_controller.Config.Duty` | `0.5f` | 固定 50% 占位配置（LLC 底层以零点置高/峰值清低调频，在线调占空比请求会被忽略） |
| `epwm2_drive_controller.Config.DeadTimeUs` | `epwm2_drive_controller.Config.DeadTimeUs` | `0.1f` | ePWM2A/2B 双沿死区时间，μs |

### 1.4 逆变器（ePWM3 / ePWM4）开环目标参数

- **所在文件**：[APP/inverter.c](APP/inverter.c) → `inverter_controller` 静态初值
- **句柄对象名**：`inverter_controller`

| 结构体字段（代码名称） | CCS 表达式 | 默认值 | 含义与单位 |
| --- | --- | --- | --- |
| `inverter_controller.Config.CPUFrequencyHz` | `inverter_controller.Config.CPUFrequencyHz` | `150000000.0f` | 系统时钟频率，Hz |
| `inverter_controller.Config.PWMFrequencyHz` | `inverter_controller.Config.PWMFrequencyHz` | `50000.0f` | 载波及查表更新频率，Hz（换算 `TBPRD = 1500`） |
| `inverter_controller.Config.SineFrequencyHz` | `inverter_controller.Config.SineFrequencyHz` | `50.0f` | 目标正弦频率，Hz（查表点数 `INVERTER_SINE_TABLE_POINTS = 1000`，对应 `PWMFrequencyHz / 1000`） |
| `inverter_controller.Config.ModulationIndex` | `inverter_controller.Config.ModulationIndex` | `0.78f` | **逆变开环目标调制度**（初始化时乘入 `SineTable[]`，软启动由 `AmplitudeScale` 从 0 缩放至 1） |
| `inverter_controller.Config.EPWM3DeadTimeUs` | `inverter_controller.Config.EPWM3DeadTimeUs` | `0.3f` | ePWM3（A 桥臂）双沿死区时间，μs |
| `inverter_controller.Config.EPWM4DeadTimeUs` | `inverter_controller.Config.EPWM4DeadTimeUs` | `0.3f` | ePWM4（B 桥臂）双沿死区时间，μs |
| `inverter_controller.Config.ModulationMax` | `inverter_controller.Config.ModulationMax` | `0.95f` | 普通单极性模式的正负调制限幅 |
| `inverter_controller.Config.DutyMin` | `inverter_controller.Config.DutyMin` | `0.05f` | 倍频单极性模式的占空比下限 |
| `inverter_controller.Config.DutyMax` | `inverter_controller.Config.DutyMax` | `0.95f` | 倍频单极性模式的占空比上限 |
| `inverter_controller.Config.ModulationMode` | `inverter_controller.Config.ModulationMode` | `INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ` | 调制方式：默认单极性倍频（`1`），可选普通单极性 `INVERTER_MODULATION_UNIPOLAR`（`0`） |

> 注：`inverter_controller.Config.StartupDelayMs`（默认 `100.0f`）仅用于旧前台 `Inverter_BackgroundTask()`，当前状态机流程不使用该字段。

### 1.5 闭环旁路确认与起停操作

- 确认 `dcdc_control_controller.State.Enable == 0` 且 `inverter_control_controller.State.Enable == 0`（默认即为 `0`）。
- CCS 中起机：将 `microinverter_stateM.State.RunEnable` 设为 `1`。
- CCS 中停机：将 `microinverter_stateM.State.RunEnable` 设为 `0`（自动封锁四路并回到 `Wait`）。

---

## 二、直接开环启动（`RISE_DIRECT`）

选择直接开环启动时，跳过全部斜坡过程：进入 `Rise` 首拍预置 Boost 满占空比与 LLC 稳态目标周期，次拍在逆变器载波同步标志检查通过后，**同一拍同时解封四路 ePWM** 并直接以满调制度（`AmplitudeScale = 1.0f`）进入 `Run`。

### 2.1 状态机模式与等待时间参数

- **所在文件**：[APP/microinverter_stateM.c](APP/microinverter_stateM.c) → `Microinverter_StateM_Init()`

| 源码赋值位置（代码名称） | CCS 表达式 | 设置值 | 说明 |
| --- | --- | --- | --- |
| `p->Config.RiseMode` | `microinverter_stateM.Config.RiseMode` | **`RISE_DIRECT`**（`2`） | 切换为直接开环启动（也可在 `Wait` 且 `RunEnable = 0` 时于 CCS 中在线修改） |
| `p->Config.WaitTicks` | `microinverter_stateM.Config.WaitTicks` | `300U`（按需调整） | `RunEnable = 1` 连续等待拍数，每拍 5 ms（默认 1.5 s） |

> **不生效的参数**：`RISE_DIRECT` 模式下，`RampTicks[0..2]` 和 `LLCStartTBPRD` **不会参与启动过程**（仅在停机 `StateMDisableAll()` 时将 LLC 周期复位到 `LLCStartTBPRD`）。

### 2.2 三级直接启动目标参数

直接启动复用与开环软启动完全相同的三级目标字段，只需确认以下核心目标值：

| 功率级 | 所在文件 | 目标参数代码名称 | 默认值 | 说明 |
| --- | --- | --- | --- | --- |
| Boost（ePWM1） | [APP/epwm_drive.c](APP/epwm_drive.c) | `epwm1_drive_controller.Config.Duty` | `0.24f` | 直接装载的 Boost 占空比 |
| Boost（ePWM1） | [APP/epwm_drive.c](APP/epwm_drive.c) | `epwm1_drive_controller.Config.PWMFrequencyHz` / `DeadTimeUs` | `150000.0f` / `0.2f` | 频率与死区 |
| LLC（ePWM2） | [APP/epwm_drive.c](APP/epwm_drive.c) | `epwm2_drive_controller.Config.PWMFrequencyHz` / `DeadTimeUs` | `300000.0f` / `0.1f` | 直接装载稳态 `PWM.TBPRD`（`250`）与死区 |
| 逆变（ePWM3/4） | [APP/inverter.c](APP/inverter.c) | `inverter_controller.Config.ModulationIndex` | `0.78f` | 直接以 `AmplitudeScale = 1.0f` 输出完整调制度 |
| 逆变（ePWM3/4） | [APP/inverter.c](APP/inverter.c) | `inverter_controller.Config.ModulationMode` / `EPWM3DeadTimeUs` / `EPWM4DeadTimeUs` | 倍频模式 / `0.3f` / `0.3f` | 调制方式与死区 |

> **安全提醒**：直接开环模式无软启动缓冲，首拍冲击电流大，**仅建议在空载/低压限流或信号级波形验证时使用**。

---

## 三、闭环软启动（`RISE_CLOSED_LOOP`）与闭环控制参数

> [!WARNING]
> **当前工程实现状态与安全提醒**
> 1. **单 Boost 电感电流环软启动（已接入状态机）**：同时设置 `microinverter_stateM.Config.RiseMode = RISE_CLOSED_LOOP`（`1`）和 `dcdc_control_controller.Config.ControlMode = DCDC_MODE_CURRENT_LOOP`（`1`）时，`StateMRiseClosedLoop()` 会**仅解封 Boost（ePWM1）**，无扰切入单电流环并按 `RampTicks[RISE_BOOST]` 将 `dcdc_control_controller.State.IRef` 从切入瞬时电流线性斜坡推升至 `Config.IRefTarget`，随后进入 `MICRO_STATE_RUN`；**LLC（ePWM2）与逆变桥（ePWM3/4）全程保持 OST 封锁**。
> 2. **硬件假负载警告**：单 Boost 电流环模式下电压外环被旁路且后级封锁，**上电实测前必须在 Boost 输出端接好合适阻值的假负载电阻，严禁空载运行**，以免恒流充电导致母线过压。
> 3. **双闭环整机软启动（仍预留）**：若 `dcdc_control_controller.Config.ControlMode` 保持默认 `DCDC_MODE_DUAL_LOOP`（`0`），则 `StateMRiseClosedLoop()` 保持预留停在 `MICRO_STATE_RISE`、四路保持封锁；底层的 DC-DC 双闭环与逆变双闭环模块均已就绪并挂载到 50 kHz 中断。

### 3.1 状态机与单电流环软启动配置

- **所在文件**：[APP/microinverter_stateM.c](../APP/microinverter_stateM.c) → `Microinverter_StateM_Init()`、[APP/dcdc_control.c](../APP/dcdc_control.c) → `dcdc_control_controller`

| 代码名称 | 目标值 | 作用说明 |
| --- | --- | --- |
| `microinverter_stateM.Config.RiseMode` | `RISE_CLOSED_LOOP`（`1`） | 选择闭环软启动分支 |
| `microinverter_stateM.Config.WaitTicks` | `300U`（按需） | `RunEnable = 1` 连续等待拍数（5 ms/拍，默认 1.5 s） |
| `microinverter_stateM.Config.RampTicks[RISE_BOOST]` | `200U`（按需） | 单 Boost 电流环 `State.IRef` 软启动斜坡拍数（5 ms/拍，默认 1.0 s） |
| `dcdc_control_controller.Config.ControlMode` | **`DCDC_MODE_CURRENT_LOOP`**（`1`） | 设为 `1` 启用单 Boost 电流环闭环软启动；设为 `0`（默认 `DCDC_MODE_DUAL_LOOP`）时状态机保持预留停在 `Rise` |
| `dcdc_control_controller.Config.IRefTarget` | `1.0f`（占位，按需修改） | 单电流环软启动目标电感电流，单位 A（进入 `Run` 后仍可在 CCS 中在线修改 `dcdc_control_controller.State.IRef` 调流） |

### 3.2 前置必配：ADC 传感器标定参数

- **所在文件**：[APP/adc_sample.c](APP/adc_sample.c) → `adc_sample` 静态初值
- **句柄对象名**：`adc_sample`
- **换算关系**：闭环中断直接读取当拍同步锁存的**瞬时物理量** `Gain * Voltage + Offset`（不使用 8 Hz 一阶滤波后的 `ActualValue`，避免交流衰减与相位滞后）。

| 通道代码名称 | 对应硬件引脚与排序器 | 标定字段（默认值） | 闭环用途 |
| --- | --- | --- | --- |
| `adc_sample.V_in` | `ADCINA0`（SEQ1 Pair 0） | `.Gain`（`1.0f`）、`.Offset`（`0.0f`） | 输入电压（后续保护/MPPT） |
| `adc_sample.I_in` | `ADCINB0`（SEQ1 Pair 0） | `.Gain`（`1.0f`）、`.Offset`（`0.0f`） | 输入电流（后续保护/MPPT） |
| `adc_sample.V_75` | `ADCINA1`（SEQ1 Pair 1） | `.Gain`（`1.0f`）、`.Offset`（`0.0f`） | Boost 75 V 级母线电压（保护） |
| **`adc_sample.I_L`** | `ADCINB1`（SEQ1 Pair 1） | **`.Gain`（`1.0f`）、`.Offset`（`0.0f`）** | **DC-DC 电流内环反馈**（A） |
| **`adc_sample.V_400`** | `ADCINA2`（SEQ2 Pair 2） | **`.Gain`（`1.0f`）、`.Offset`（`0.0f`）** | **DC-DC 电压外环反馈 & 逆变母线除法前馈**（V） |
| **`adc_sample.V_out`** | `ADCINB2`（SEQ2 Pair 2） | **`.Gain`（`1.0f`）、`.Offset`（`0.0f`）** | **逆变 QPR 电压外环反馈 & 输出电压前馈**（V） |
| **`adc_sample.I_L_inv`** | `ADCINA3`（SEQ2 Pair 3） | **`.Gain`（`1.0f`）、`.Offset`（`0.0f`）** | **逆变 P 电流内环反馈**（A） |
| **`adc_sample.I_L_out`** | `ADCINB3`（SEQ2 Pair 3） | **`.Gain`（`1.0f`）、`.Offset`（`0.0f`）** | **逆变输出电流前馈**（A） |

> **极性核查要求**：标定 `V_out`、`I_L_inv`、`I_L_out` 时，必须确认传感器输出正方向与控制框图符号一致，且交流零点 `Offset` 实测准确。

### 3.3 DC-DC 闭环控制参数（双闭环 / 单 Boost 电感电流环）

- **所在文件**：[APP/dcdc_control.c](../APP/dcdc_control.c) → `dcdc_control_controller` 静态初值
- **句柄对象名**：`dcdc_control_controller`
- **调度位置**：`ADC_SEQ1_IRQn()`（50 kHz）

| 结构体字段（代码名称） | 默认值（占位） | 单位与含义 |
| --- | --- | --- |
| `dcdc_control_controller.Config.ControlMode` | `DCDC_MODE_DUAL_LOOP`（`0`） | 闭环模式：`0` = 400 V 电压外环 + 电流内环双闭环；`1` = `DCDC_MODE_CURRENT_LOOP` 单 Boost 电感电流环 |
| `dcdc_control_controller.Config.ISRFrequencyHz` | `50000.0f` | SEQ1 中断频率，Hz（电流内环频率） |
| `dcdc_control_controller.Config.VLoopDivider` | `10U` | 电压外环分频比（默认 10 分频 → 5 kHz 外环；单电流环模式下旁路不执行） |
| `dcdc_control_controller.Config.VLoopKp` | `0.05f` | 400 V 电压外环比例增益，A/V（待整定；单电流环模式不使用） |
| `dcdc_control_controller.Config.VLoopKi` | `1.0f` | 400 V 电压外环积分增益，A/(V·s)（待整定；单电流环模式不使用） |
| `dcdc_control_controller.Config.ILoopKp` | `0.01f` | Boost 电感电流内环比例增益，1/A（待整定，两种模式共用） |
| `dcdc_control_controller.Config.ILoopKi` | `20.0f` | Boost 电感电流内环积分增益，1/(A·s)（待整定，两种模式共用） |
| `dcdc_control_controller.Config.VRefTarget` | `400.0f` | 双闭环直流母线稳态目标电压，V |
| `dcdc_control_controller.Config.IRefTarget` | `1.0f` | **单电流环稳态电感电流目标**，A（待整定，闭环软启动斜坡终点） |
| `dcdc_control_controller.Config.IRefMax` | `3.0f` | 电流给定上限，A（双闭环外环输出上限 & 单电流环 `State.IRef` 限幅上限） |
| `dcdc_control_controller.Config.IRefMin` | `0.0f` | 电流给定下限，A（双闭环外环输出下限 & 单电流环 `State.IRef` 限幅下限） |
| `dcdc_control_controller.Config.DutyMax` | `0.7f` | Boost 闭环占空比上限 |
| `dcdc_control_controller.Config.DutyMin` | `0.05f` | Boost 闭环占空比下限 |

**在线控制与使能接口**：
- 切入闭环：**调用 `DCDCControl_Enable(GetDCDCControlHandle())`**（自动锁定 `Loop.ControlMode = Config.ControlMode`：双闭环时无扰预置双环积分器与 `State.VRef = vBus`；单电流环时清零外环积分、内环预置当前占空比并将 `State.IRef` 预置为当前电感电流，最后置 `State.Enable = 1`）。
- 在线目标推进：双闭环修改 `dcdc_control_controller.State.VRef`（V）；单电流环修改 `dcdc_control_controller.State.IRef`（A，每拍自动限幅在 `[IRefMin, IRefMax]` 内）。
- 关闭闭环：调用 `DCDCControl_Disable(GetDCDCControlHandle())`（停机 `StateMDisableAll()` 已自动调用）。

### 3.4 逆变双闭环控制参数（QPR + P + 多路前馈）

- **所在文件**：[APP/inverter_control.c](APP/inverter_control.c) → `inverter_control_controller` 静态初值
- **句柄对象名**：`inverter_control_controller`
- **调度位置**：`ADC_SEQ2_IRQn()`（50 kHz）

| 结构体字段（代码名称） | 默认值（占位） | 单位与含义 |
| --- | --- | --- |
| `inverter_control_controller.Config.ISRFrequencyHz` | `50000.0f` | SEQ2 中断频率，Hz |
| `inverter_control_controller.Config.SineFrequencyHz` | `50.0f` | 离网基波正弦频率，Hz（同时用于 QPR 谐振频率 $\omega_0$ 与参考正弦发生器） |
| `inverter_control_controller.Config.VRefPeak` | `311.127f` | 离网输出电压目标峰值，V（220 Vrms $\times \sqrt{2}$） |
| `inverter_control_controller.Config.VLoopKp` | `0.05f` | 电压外环 QPR 比例增益 $K_p$，A/V（待整定） |
| `inverter_control_controller.Config.VLoopKr` | `20.0f` | 电压外环 QPR 谐振增益 $K_r$，A/V（待整定） |
| `inverter_control_controller.Config.VLoopWc` | `6.2831853f` | 电压外环 QPR 截止角频率 $\omega_c$，rad/s（默认对应 1 Hz 带宽，待整定） |
| `inverter_control_controller.Config.QPROutMax` | `10.0f` | QPR 输出对称限幅（$\pm$），A（待整定） |
| `inverter_control_controller.Config.ILOutFeedforwardGain` | `1.0f` | 输出电流 `I_L_out` 前馈增益 `Gain`（待整定） |
| `inverter_control_controller.Config.IRefMax` | `15.0f` | 叠加前馈后的电感电流给定对称限幅（$\pm$），A（待整定） |
| `inverter_control_controller.Config.ILoopKp` | `5.0f` | 电流内环 P 控制器比例增益，V/A（待整定） |
| `inverter_control_controller.Config.VOutFeedforwardGain` | `1.0f` | 输出电压 `V_out` 前馈增益（框图 `+ V_out` 对应 `1.0f`，置 `0.0f` 可关闭前馈） |
| `inverter_control_controller.Config.VBusMin` | `50.0f` | 母线电压 `V_400` 除法前馈防除零下限，V（低于此值按 `VBusMin` 计算） |
| `inverter_control_controller.Config.ModulationMax` | `0.95f` | 调制度 $m$ 对称限幅（$\pm$，与驱动层限幅配合保护最小脉宽） |

**在线控制与使能接口**：
- 切入闭环：**调用 `InverterControl_Enable(GetInverterControlHandle())`**（自动清零 QPR 内部谐振状态 `X1/X2/ErrPrev`、复位参考正弦至 $0^\circ$ 过零点并将 `AmplitudeScale` 清零，最后置 `State.Enable = 1`）。
- 在线幅值软启动：修改 `inverter_control_controller.State.AmplitudeScale`（`0.0f` → `1.0f`；直接全幅值测试时设为 `1.0f`）。
- 关闭闭环：调用 `InverterControl_Disable(GetInverterControlHandle())`（停机 `StateMDisableAll()` 和逆变桥 OST 跳闸保护均会自动调用）。

> **重要提示**：调试闭环时，请优先通过 `DCDCControl_Enable()` / `InverterControl_Enable()` 切入，**不要在未复位内部状态时直接在 CCS 里裸改 `State.Enable = 1`**（否则 DC-DC 积分器未预置当前电流/占空比，逆变 QPR 与正弦相位未归零，切入首拍可能产生冲击）。

### 3.5 闭环模式下仍需确认的底层硬件参数

即使工作在闭环模式，以下底层 PWM 频率、死区与调制方式依然生效，须按实际硬件配置：
- [APP/epwm_drive.c](APP/epwm_drive.c)：`epwm1_drive_controller.Config`（`PWMFrequencyHz`、`DeadTimeUs`）、`epwm2_drive_controller.Config`（`PWMFrequencyHz`、`DeadTimeUs`）。
- [APP/inverter.c](APP/inverter.c)：`inverter_controller.Config`（`PWMFrequencyHz`、`EPWM3DeadTimeUs`、`EPWM4DeadTimeUs`、`ModulationMode`、`ModulationMax`、`DutyMin`、`DutyMax`）。

---

## 四、CCS Expressions 常用观察与调试变量速查

| 分类 | CCS 表达式 | 用途 |
| --- | --- | --- |
| 整机控制 | `microinverter_stateM.State.RunEnable` | 总启停开关：`1` 起机，`0` 停机 |
| 整机状态 | `microinverter_stateM.State.StateM`、`State.RiseStep`、`State.Ref` | 当前状态（0=Init, 1=Wait, 2=Rise, 3=Run）、启动级与归一化进度 |
| Boost / LLC | `epwm1_drive_controller.State.Duty`、`epwm2_drive_controller.State.LLCTBPRD` | Boost 在线占空比、LLC 当前周期计数 |
| 逆变开环 | `inverter_controller.State.AmplitudeScale`、`State.Index`、`State.Running` | 开环幅值缩放、查表索引与运行标志 |
| ADC 采样 | `adc_sample.V_400`、`adc_sample.V_out`、`adc_sample.I_L_inv`、`adc_sample.I_L_out`、`adc_sample.I_L` | 核对 `Raw`、`Voltage`、`FilteredVoltage`、`ActualValue` |
| DC-DC 闭环 | `dcdc_control_controller.Config.ControlMode`、`Config.IRefTarget`、`State`（`Enable`、`VRef`、`VBus`、`IL`、`IRef`、`Duty`） | 切换双闭环/单电流环并观察 DC-DC 环路运行与限幅 |
| 逆变闭环 | `inverter_control_controller.State`（`Enable`、`AmplitudeScale`、`VRef`、`VOut`、`VBus`、`QPROut`、`IRef`、`ILoopOut`、`VInvRef`、`Modulation`） | 逐级核对逆变 QPR、前馈、P 内环与输出调制度 `m` |
| 硬件封锁 | `EPwm1Regs.TZFLG.bit.OST` ～ `EPwm4Regs.TZFLG.bit.OST` | 确认四路硬件实际封锁状态（`1` = 封锁，`0` = 解封） |
