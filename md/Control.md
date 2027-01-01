# 微型逆变器系统架构、控制、中断与软启动设计（Control）

本文档全面整理基于 **TMS320F28335** 的三级微型逆变器（**Boost + LLC + 单相全桥逆变 + LCL**）的 **硬件结构映射**、**软件代码架构**、**ePWM 时基与相位同步**、**ADC 双排序器错峰采样**、**整机中断系统**、**控制算法设计**、**五态机与软启动设计** 以及 **CCS 参数配置与调试指南**。

> **关联文档**：完整硬件拓扑、引脚与待确认硬件参数见 [HW.md](./HW.md)；实测耗时与实验记录见 [Test_Result.md](./Test_Result.md)；仿真规范见 [PLECS.md](./PLECS.md) 与 [SIMULINK.md](./SIMULINK.md)。
> **文档约定**：本文严格区分 **【当前代码已实现】** 与 **【后续演进规划方案】**，所有默认值与行为均与当前源码核对一致。

---

## 一、硬件结构与控制映射概览

整机为三级隔离型功率拓扑，主控芯片为 **TI TMS320F28335**（150 MHz 系统时钟，FPU32 单精度浮点，Flash 启动 + 关键中断搬运 RAM 运行）。各功率级与控制资源映射如下（完整引脚与电路细节见 [HW.md](./HW.md)）：

| 功率级 | 电压等级 | PWM 通道与驱动映射 | 频率 / 周期 / `TBPRD` | 死区 | 调制与控制方式 | 关联 ADC 采样通道 |
| --- | --- | --- | --- | --- | --- | --- |
| **第一级：半桥同步 Boost** | 输入低压 → 75 V | `ePWM1A` (GPIO0, 下管)<br>`ePWM1B` (GPIO1, 上管) | **150 kHz** / 6.667 μs / `500` | `0.2 μs` | 定频调占空比（零点装载；支持零占空比特判） | SEQ1 Pair 0: `V_in`(A0), `I_in`(B0)<br>SEQ1 Pair 1: `V_75`(A1), `I_L`(B1) |
| **第二级：隔离半桥 LLC** | 75 V → 400 V | `ePWM2A` (GPIO2, 下管)<br>`ePWM2B` (GPIO3, 上管) | 软启 600→300 kHz<br>稳态 **300 kHz** / 3.333 μs / `250` | `0.1 μs` | 固定 50% 占空比变频（`ZRO` 置高 / `PRD` 清低） | 副边 `V_400`(A2, 由 SEQ2 采样) |
| **第三级：单相全桥逆变 + LCL** | 400 V DC → 220 Vrms / 50 Hz AC | A 臂：`ePWM3A`(HA) / `ePWM3B`(LA)<br>B 臂：`ePWM4A`(LB) / `ePWM4B`(HB) | 单臂 **50 kHz** / 20 μs / `1500`<br>两臂反相 180°（倍频等效 **100 kHz**） | `0.3 μs` | 默认单极性倍频（兼容普通单极性）；闭环 QPR+P+前馈 / 开环 1000 点查表 | SEQ2 Pair 2: `V_400`(A2), `V_out`(B2)<br>SEQ2 Pair 3: `I_L_inv`(A3), `I_L_out`(B3) |

---

## 二、软件代码架构与句柄设计

### 2.1 分层模块结构

```text
main.c                          程序入口：PowerApp_Init() → PowerApp_Start() → 循环 BackgroundTask()
└─ APP/power_app.c              系统时钟/Flash搬运、时基冻结与一次性同步启动、中断初始化
   ├─ APP/dcdc_drive.c          ePWM1 (Boost) 与 ePWM2 (LLC) 共用驱动，管理参数换算、启停及在线给定
   ├─ APP/dcdc_control.c        DC-DC 三层解耦闭环（V_400 慢速外外环 + V_75 中环 + I_L 内环与前馈）与单电流环
   ├─ APP/inverter_drive.c      ePWM3/4 逆变驱动、正弦表生成、调制度写入及开环 50 kHz 查表步进
   ├─ APP/inverter_control.c    逆变双闭环控制（50 Hz 离网 QPR + P + 多路前馈，由 SEQ2 50 kHz 调度）
   ├─ APP/power_state.c         整机五态机（Init/Wait/Rise/Run/Err）、方案一闭环软启动与停机联锁（Timer1 5 ms 调度）
   ├─ APP/adc.c                 双独立排序器同步采样配置与 SEQ1 / SEQ2 独立中断服务函数
   │  └─ APP/adc_sample.c       8 路瞬时物理量换算与上电静态零偏自校准（1000 拍 = 20 ms）
   └─ APP/timer1.c              CPU Timer1 初始化、启停与 5 ms 慢速调度中断入口
APP/epwm.c                      底层 ePWM 寄存器初始化、全局时基控制与 ADC 触发配置
APP/led.c                       板载 LED1~7 GPIO 初始化（LED1/LED2 用于 ISR 耗时示波器打点）
APP/APP_Libraries/              各模块公开句柄结构体、枚举与函数声明
Libraries/                      TI F28335 器件支持包（include 头文件、source 驱动与启动汇编、cmd 链接脚本、lib 静态库）
```

> **预留未接入主流程模块**：`APP/mppt.c`、`APP/dac.c`、`APP/sci.c`、`APP/exit.c`、`APP/timer0.c`。

### 2.2 静态句柄与三段式状态隔离约定

主流程共维护 **7 个静态应用层对象（6 种结构体类型）**，无动态内存分配，各模块通过 `Get…Handle()` 返回静态对象地址供前台、状态机与中断共享：

| 模块 | 静态对象名（CCS 观察名） | 结构体类型 | 头文件 / 源文件 |
| --- | --- | --- | --- |
| 整机状态机 | `microinverter_stateM` | `MicroinverterStateMController` | [power_state.h](../APP/APP_Libraries/power_state.h) / [power_state.c](../APP/power_state.c) |
| Boost 驱动 (ePWM1) | `epwm1_drive_controller` | `EPWMDriveController` | [dcdc_drive.h](../APP/APP_Libraries/dcdc_drive.h) / [dcdc_drive.c](../APP/dcdc_drive.c) |
| LLC 驱动 (ePWM2) | `epwm2_drive_controller` | `EPWMDriveController` | [dcdc_drive.h](../APP/APP_Libraries/dcdc_drive.h) / [dcdc_drive.c](../APP/dcdc_drive.c) |
| DC-DC 闭环 | `dcdc_control_controller` | `DCDCControlController` | [dcdc_control.h](../APP/APP_Libraries/dcdc_control.h) / [dcdc_control.c](../APP/dcdc_control.c) |
| 逆变驱动 (ePWM3/4) | `inverter_controller` | `InverterController` | [inverter_drive.h](../APP/APP_Libraries/inverter_drive.h) / [inverter_drive.c](../APP/inverter_drive.c) |
| 逆变双闭环 | `inverter_control_controller` | `InverterControlController` | [inverter_control.h](../APP/APP_Libraries/inverter_control.h) / [inverter_control.c](../APP/inverter_control.c) |
| ADC 采样 | `adc_sample` | `ADCSample` | [adc_sample.h](../APP/APP_Libraries/adc_sample.h) / [adc_sample.c](../APP/adc_sample.c) |
| ADC 零偏自校准 | `adc_zero_calib` | `ADCZeroCalib` | [adc_sample.h](../APP/APP_Libraries/adc_sample.h) / [adc_sample.c](../APP/adc_sample.c) |

**三段式结构设计原则**：
- **`Config`**：用户配置输入（频率、死区、目标值、PI/QPR 增益、限幅）。修改硬件相关 `Config` 后须先关闭中断、冻结时基并重新初始化；高频 ISR **不直接读取**待生效的 `Config`。
- **`PWM` / `Loop`**：初始化阶段由 `Config` 换算得到的生效寄存器计数与离散控制器系数（如 `TBPRD`、`InvTBPRD`、`KiTs`、`C1/C2/C3/Ce`），运行期由 ISR 只读使用（以及维护控制器内部积分/谐振状态）。
- **`State`**：`volatile` 修饰的在线给定、运行标志与 CCS 观测变量，用于 Timer1 状态机与高频 ADC ISR 之间的数据协作。

---

## 三、ePWM 时基与一次性相位同步设计

### 3.1 时基计数与整数倍频率锁定

四路 ePWM 均共享 `SYSCLKOUT = 150 MHz`，不分频（`HSPCLKDIV = TB_DIV1`, `CLKDIV = TB_DIV1` → `TBCLK = 150 MHz`），统一采用**增减计数模式（`TB_COUNT_UPDOWN`）**和**零点周期影子装载（`PRDLD = TB_SHADOW`）**：

$$f_{\text{PWM}} = \frac{f_{\text{TBCLK}}}{2 \times \text{TBPRD}}, \qquad \text{LLC }(300\text{ kHz},\ 250) = 2 \times \text{Boost }(150\text{ kHz},\ 500) = 6 \times \text{Inverter }(50\text{ kHz},\ 1500)$$

稳态下三组频率与 150 MHz 时钟全部精确整除，**无取整频率误差，相对相位长期不漂移**。

### 3.2 F28335 硬件同步树与一次性软件同步

F28335 内部硬件同步链从 `ePWM1` 分叉为两条支路：**`ePWM1 → ePWM2 → ePWM3`** 和 **`ePWM1 → ePWM4`**。本工程在 `PowerApp_Start()` 中由 `ePWM1` 发出**唯一一次 `SWFSYNC`**，精准建立逆变两桥臂 180° 反相载波，同时保持 Boost 与 LLC 独立计数不被重装：

```mermaid
flowchart LR
    SW["PowerApp_Start() 关中断紧邻执行\nTBCLKSYNC = 1; EPwm1.SWFSYNC = 1"] --> E1["ePWM1 (Boost, 150 kHz)\nSYNCOSEL = TB_SYNC_IN\nPHSEN = TB_DISABLE (不重装)"]
    E1 -- "EPWM1SYNCO" --> E2["ePWM2 (LLC, 300 kHz)\nSYNCOSEL = TB_SYNC_IN\nPHSEN = TB_DISABLE (仅转发)"]
    E2 -- "EPWM2SYNCO" --> E3["ePWM3 (逆变A臂, 50 kHz)\nSYNCOSEL = TB_SYNC_DISABLE\nPHSEN = TB_ENABLE\nTBPHS = 0, PHSDIR = TB_UP"]
    E1 -- "EPWM1SYNCO" --> E4["ePWM4 (逆变B臂, 50 kHz)\nSYNCOSEL = TB_SYNC_DISABLE\nPHSEN = TB_ENABLE\nTBPHS = 1500, PHSDIR = TB_DOWN"]
```

| 模块 | `SYNCOSEL` | `PHSEN` | `TBPHS` / `PHSDIR` | 比较值装载点 | 同步后的相位行为 |
| --- | --- | --- | --- | --- | --- |
| **ePWM1** | `TB_SYNC_IN` | `TB_DISABLE` | `0` / — | `CC_CTR_ZERO`（`RLDCSF = 0`） | 仅保留 `TBCLKSYNC=1` 到 `SWFSYNC=1` 间约 4～6 个 `TBCLK` 的极小固定偏移 $\Delta\phi_1$，与 ePWM3 零点对齐 |
| **ePWM2** | `TB_SYNC_IN` | `TB_DISABLE` | `0` / — | `ZRO` 置高 / `PRD` 清低（不用 CMPA） | 透传同步脉冲至 ePWM3；软启降频期滑相，进入 300 kHz 稳态后与前后端锁相 |
| **ePWM3** | `TB_SYNC_DISABLE` | `TB_ENABLE` | `0` / `TB_UP` | `CC_CTR_ZERO`（`RLDCSF = 0`） | 同步后从 `0` 向上计数，零点位于 `t = 0, 20, 40 μs...` |
| **ePWM4** | `TB_SYNC_DISABLE` | `TB_ENABLE` | `1500` / `TB_DOWN` | `CC_CTR_ZERO`（`RLDCSF = 0`） | 同步后从 `1500` 向下计数，与 ePWM3 固定反相 **180°（10 μs）**，自身零点位于 `t = 10, 30, 50 μs...` |

> **关键约束**：
> 1. 实际生效的逆变初始化函数为 [APP/inverter_drive.c](../APP/inverter_drive.c) 中的 `Inverter_EPWM3_Init()` / `Inverter_EPWM4_Init()`（[APP/epwm.c](../APP/epwm.c) 中保留的 `EPWM3_Init()` / `EPWM4_Init()` 当前主流程未调用）。
> 2. **硬件同步闭环校验**：`PowerApp_Start()` 先在冻结期写 1 清除 `ePWM2/3/4` 的 `TBSTS.SYNCI`，再发出 `SWFSYNC`。后续 `Inverter_Start()` 解封逆变桥前强制核查三路 `TBSTS.SYNCI == 1`，任一未置位则拒绝解封并触发停机联锁。因此单独调试逆变器时也不得关闭 `ePWM2` 时钟或破坏其 `SYNCOSEL = TB_SYNC_IN` 转发路径。

---

## 四、ADC 双排序器同步采样与触发点设计

### 4.1 ADC 工作模式与硬件参数

由 [APP/adc.c](../APP/adc.c) 的 `ADC_Init()` 在时基冻结期间配置：
- **时钟与采样保持**：`HSPCLK = 75 MHz` → `ADCCLKPS = 3, CPS = 0` → **`ADCCLK = 12.5 MHz`（80 ns）**；`ACQ_PS = 7` → **S/H 窗口 = 640 ns**。
- **核心模式**：双独立排序器（`SEQ_CASC = 0`）、单次触发运行（`CONT_RUN = 0`，ISR 末尾手动 `RST_SEQx = 1`）、同步采样（`SMODE_SEL = 1`）。
- **转换耗时**：每排序器 2 步同步采样（`MAX_CONV1 = MAX_CONV2 = 1`，各 4 路结果），F28335 共享单 12-bit SAR 核，单轮转换从 SOC 到进入 ISR 约需 **2.1～2.3 μs（~2.2 μs）**。

### 4.2 数据处理流水线（统一换算瞬时实际值）

[APP/adc_sample.c](../APP/adc_sample.c) 的 `ADCSample_ProcessSeq1()`（更新 `V_in`, `I_in`, `V_75`, `I_L`）和 `ADCSample_ProcessSeq2()`（更新 `V_400`, `V_out`, `I_L_inv`, `I_L_out`）统一执行三步换算，**不在采样层做滤波**：

```text
ADCRESULTx >> 4 ──→ Raw (0~4095)
  ──→ Voltage = Raw × (3.0 / 4095.0)               [瞬时引脚电压，0~3.0 V]
  ──→ ActualValue = Gain × Voltage + Offset        [瞬时物理量实际值]
```

- **控制侧统一读取 `ActualValue`**：`DCDCControl_Enable()`、`DCDCControl_Compute()`、`DCDCControl_AccumV400()` 与 `InverterControl_Compute()` 均直接读取 `adc->X.ActualValue`，避免重复标定乘加；滤波或平均处理统一放在各自控制模块内部按需实现（其中 `V_75` 中环已做 10 拍算术平均，`V_400` 外外环已做 500 拍整周期算术平均，其余通道已在各控制计算函数中预留滤波处理位置）。
- **上电静态零偏自校准（`adc_zero_calib`）**：
  - 在 `MICRO_STATE_INIT` 封锁四路期间，延时 `CalibDelayTicks`（默认 `20` 拍 = 100 ms，等待预充电流归零）后由 SEQ1 与 SEQ2 同步累加 `1000` 拍（恰好 `20 ms` = 1 个 50 Hz 周期），测得静态零点电压 `ZeroVoltage`；
  - 仅校准上电零输入通道：`I_in`、`I_L`（SEQ1）及 `I_L_inv`、`I_L_out`、离网可选 `V_out`（SEQ2，`CalibVOutEnable = 1U`；并网置 `0U`）；直流带压通道 `V_in`、`V_75`、`V_400` 保持原标定不参与清零；
  - 校验各路 `ZeroVoltage` 落在安全窗 `[ZeroMin, ZeroMax]`（默认 `[0.0, 3.0]` V，标定后按硬件收紧）内后，直接回写 `Offset = -Gain * ZeroVoltage`，不增加 50 kHz 运行期计算量；任一路越界则置 `FaultMask` 并保持封锁停在 `MICRO_STATE_INIT` 禁止起机。

### 4.3 双路触发点设计原理（错峰 10 μs + 低延迟装载）

| 排序器 | 触发源 | 触发配置 | 触发频率与时刻 | 核心设计理由 |
| --- | --- | --- | --- | --- |
| **SEQ1** | `ePWM1`（Boost，150 kHz） | `SOCASEL = ET_CTR_ZERO`<br>`SOCAPRD = ET_3RD` → `SOCA` | **50 kHz**（20 μs）<br>`t = 0, 20, 40 μs...` | 1. 零点位于对称 PWM 中心，远离 MOSFET 开关噪声，天然采得 **Boost 平均电感电流 `I_L`**；<br>2. `150 kHz / 3 = 50 kHz`，与逆变精确同频锁相；<br>3. `-O2` 下约 `5.2 μs` 写完 `CMPA`，赶上 `t = 6.67 μs` 下一个零点装载（1 开关周期极低延迟） |
| **SEQ2** | `ePWM3`（逆变主臂，50 kHz） | `SOCBSEL = ET_CTR_PRD`<br>`SOCBPRD = ET_1ST` → `SOCB` | **50 kHz**（20 μs）<br>`t = 10, 30, 50 μs...` | 1. **与 SEQ1 严格错峰半周期（10 μs）**，彻底消除单 SAR 核硬件排队与 PIE Group 1 互斥碰撞；<br>2. `ePWM3` 峰值处于逆变对称中心（且对齐 `ePWM4` 零点），避开换流噪声；<br>3. **逆变控制延迟压至半拍（10 μs）**：`-O2` 下 `10 + 2.2 + 6 = 18.2 μs < 20.0 μs`，提前 ~1.8 μs 写完 `CMPA`，在紧接着的 `t = 20 μs` 零点立刻生效（若零点采样则会拖延整拍 20 μs） |

```text
时间 (us)  0      2.2   5.2   6.67   10     12.2        18.2  20     22.2   25.2   30
           |-------|-----|------|-----|------|-----------|----|------|------|------|------>
ePWM1      ▲(ZRO)               ▲(ZRO)                        ▲(ZRO)
ePWM3      ▲(ZRO/装载)                ▽(PRD)                  ▲(ZRO/装载)          ▽(PRD)
ePWM4      ▽(PRD)                     ▲(ZRO/装载)             ▽(PRD)               ▲(ZRO/装载)
           │                          │                       │                    │
SEQ1       ├─[ADC 2.2]─[ISR ~3us]─┤   │                       ├─[ADC 2.2]─[ISR ~3]─┤
(LED1低)   0          2.2       5.2   │                       20         22.2    25.2
                                 └─赶上6.67us ePWM1零点装载    │                    │
                                      │                       │                    │
SEQ2                                  ├─[ADC 2.2]─[ISR ~6us]─┤                    ├─...
(LED2低)                              10         12.2      18.2                    30
                                                             └─提前1.8us写完CMPA，
                                                               赶上20us ePWM3零点装载
```

---

## 五、整机中断系统设计

### 5.1 极简三中断分层架构

全工程**不启用任何 ePWM 中断（PIE Group 3 未使用）**、不启用合用 `ADCINT`（PIE 1.6）、不启用 `TZ` 中断（`TZEINT = 0`），将原 ePWM3 逆变更新合并至同频 50 kHz 的 `ADC_SEQ2_IRQn()`，仅保留 3 个活跃中断：

| 中断服务函数 | 中断路径 | 硬件优先级 | 频率 / 周期 | RAM 执行 | 应答方式 | 职责概要 |
| --- | --- | :-: | --- | :-: | --- | --- |
| `ADC_SEQ1_IRQn()` | CPU `INT1` → **PIE 1.1** (`SEQ1INT`) | **1（最高）** | 50 kHz / 20 μs | `.TI.ramfunc` | `RST_SEQ1=1`, `INT_SEQ1_CLR=1`, `PIEACK=GROUP1` | Pair 0/1 采样 → `V_75` 中环（5 kHz）+ `I_L` 内环（50 kHz + 占空比前馈）或单电流环 → 写 ePWM1 占空比 |
| `ADC_SEQ2_IRQn()` | CPU `INT1` → **PIE 1.2** (`SEQ2INT`) | **2（次高）** | 50 kHz / 20 μs | `.TI.ramfunc` | `RST_SEQ2=1`, `INT_SEQ2_CLR=1`, `PIEACK=GROUP1` | Pair 2/3 采样 → 500 拍整周期累加 `V_400` 均值 → 逆变双闭环或开环查表（含逆变 OST 检测）→ 写 ePWM3/4 |
| `PowerApp_Timer1_IRQn()` | CPU **`INT13`** (`XINT13`，直连 CPU) | **3（最低）** | 200 Hz / 5 ms | `.TI.ramfunc` | 仅写 `CpuTimer1Regs.TCR.bit.TIF = 1`（**不操作 PIEACK**） | 5 ms 整机五态机调度与已启动级 OST 巡检 → `V_400` 慢速修正外外环微调 `V75Ref`；预留 MPPT 槽位 |

### 5.2 非嵌套模型、跨中断共享与实时性约束

```mermaid
flowchart LR
    T1["PowerApp_Timer1_IRQn (5 ms)\nMicroinverter_StateM + DCDCControl_SlowCompute"]
    S1["ADC_SEQ1_IRQn (50 kHz, t=0us)"]
    S2["ADC_SEQ2_IRQn (50 kHz, t=10us)"]

    ADC[("adc_sample\n(volatile)")]
    DCDC[("dcdc_control_controller")]
    INVCTRL[("inverter_control_controller")]
    INV[("inverter_controller")]
    DRV12[("epwm1/2_drive_controller")]

    S1 -- "写 Pair0/1\n同拍读 V_in, V_75, I_L" --> ADC
    S2 -- "写 Pair2/3\n同拍读 V_400 累加" --> ADC
    T1 -- "写 Enable / V75Ref / IRefLimit / IRef\n慢速环微调 V75Ref" --> DCDC
    S1 -- "读指令 / 算 V_75中环+I_L内环 / 写 ILimitActive" --> DCDC
    S2 -- "累加 500 拍写 V400Avg & Ready" --> DCDC
    S1 -- "写 ePWM1 CMPA" --> DRV12
    T1 -- "写 Enable / AmplitudeScale" --> INVCTRL
    S2 -- "读指令 / 算 m" --> INVCTRL
    T1 -- "启停 / 开环给定" --> DRV12
    T1 -- "启停 / 开环 Scale" --> INV
    S2 -- "读 Running / 写 ePWM3/4" --> INV
```

1. **全链路 `.TI.ramfunc` 运行**：3 个 ISR 及其调用的采样、控制、驱动与状态机核心函数全部搬运至片内零等待 RAM 运行（详见各源文件 `#pragma CODE_SECTION`），规避 Flash 5 等待周期瓶颈。
2. **正交写入与数据自闭环**：`adc_sample` 前 4 通道仅由 SEQ1 写、后 4 通道仅由 SEQ2 写，无写竞争；Boost 的 `V_75` 电压中环、占空比前馈（`V_in`, `V_75`）与 `I_L` 电流内环均直接使用本拍 SEQ1 同步锁存数据，实现**零跨中断延迟自闭环**；SEQ2 仅通过 `V400Avg` + `V400AvgReady` 标志向 5 ms Timer1 移交整周期母线均值。
3. **非嵌套执行下的关键约束**：全工程 ISR 内均不手动开 `EINT`（单层互斥运行）。因此 `PowerApp_Timer1_IRQn()` 执行时间必须保持极短；若后续加入较重慢速环、MPPT 或软件保护逻辑导致 Timer1 单次耗时超过数微秒，会阻塞 50 kHz 的 SEQ2 使其错过 `t = 20 μs` 零点装载，届时应将耗时非实时任务拆至主循环或在 Timer1 内按 TI 规范屏蔽 `M_INT13` 后谨慎开放嵌套。
4. **实测负载**：`-O2` 编译下 `SEQ1 ≈ 3 μs`、`SEQ2 ≈ 6 μs`，含压栈合计约 `10 μs / 20 μs`（**CPU 占用 ~50%**），实测详表见 [Test_Result.md](./Test_Result.md)。

---

## 六、控制算法设计

### 6.1 DC-DC 三层解耦闭环控制【当前代码已实现】

位于 [APP/dcdc_control.c](../APP/dcdc_control.c)，采用**两级解耦（方案一）三层环路架构**，同时保留单 Boost 电流环模式（由 `Config.ControlMode` 选择，在 `Init()` / `Enable()` 时锁定至 `Loop.ControlMode`）：

```text
ADC_SEQ2_IRQn (50 kHz)：DCDCControl_AccumV400() 累加 500 拍 (10 ms) 瞬时 V_400 ──► V400Avg (滤除 100 Hz 二次纹波)
  ▼
PowerApp_Timer1_IRQn (5 ms)：DCDCControl_SlowCompute() [外外环 100 Hz]
  V400Ref - V400Avg ──► V400Loop PI ──► V75Ref = Clamp(75.0 + V75Delta, 70.0, 80.0)  [安全窗钳位]
  ▼
ADC_SEQ1_IRQn (50 kHz)：DCDCControl_Compute() —— Pair 0/1 同拍采样 V_in, V_75, I_L（零跨中断延迟）
  ├─ [中环 5 kHz, 10 分频] V75Ref - V75_avg10 ──► V75Loop PI (动态上限 State.IRefLimit) ──► IRef & ILimitActive
  └─ [内环 50 kHz, 每拍]   IRef - I_L ──► ILoop PI + 理想前馈 D_ff = 1 - V_in / max(V_75, V75FFMin) ──► ePWM1 Duty
```

| 环路层级 | 采样与执行位置 | 执行频率 | 建议闭环带宽 | 反馈来源与核心机制 |
| --- | --- | :---: | :---: | --- |
| **电流内环** | `ADC_SEQ1_IRQn` (`DCDCControl_Compute`) | **50 kHz**（每拍） | **3 kHz ～ 5 kHz** | Pair 1 瞬时 `I_L`；叠加占空比前馈 $D_{ff} = 1 - V_{in}/\max(V_{75}, V_{75,\min})$（可由 `DutyFFEnable` 开关，限幅 `[0, DutyMax]`）；按**合成总占空比**执行条件积分抗饱和；`IRefMin = 0.0f` 防止同步 Boost 反向倒灌 |
| **`V_75` 电压中环** | `ADC_SEQ1_IRQn` 10 分频 (`DCDCControl_Compute`) | **5 kHz**（`V75LoopDivider = 10`） | **100 Hz ～ 500 Hz** | Pair 1 瞬时 `V_75` 10 拍算术平均；输出上限动态跟随 `State.IRefLimit`（软启动收紧至 `IRefMaxSS`，稳态放开至 `IRefMax`）；触及上限时置位 `State.ILimitActive = 1U` 供状态机暂停斜坡 |
| **`V_400` 慢速外外环** | SEQ2 累加 (`DCDCControl_AccumV400`) + Timer1 计算 (`DCDCControl_SlowCompute`) | **100 Hz**（`V400AvgSamples = 500`，10 ms = 1 个 100 Hz 周期） | **< 5 Hz ～ 10 Hz** | 对单相逆变 100 Hz 脉动做整周期硬件级无失真平均，彻底避免 5 ms 半周期采样混叠震荡；微调 `V75Ref` 并硬性钳位在 `[70.0, 80.0]` V 安全窗内，补偿 LLC 满载压降且杜绝中间母线过压 |

1. **两种工作模式**：
   - **模式 0：`DCDC_MODE_DUAL_LOOP`（默认）**：执行上述 `V_75` 中环 + `I_L` 内环（含前馈），并由状态机在 LLC 建压后通过 `DCDCControl_EnableV400Loop()` 无扰投入 `V_400` 慢速外外环。
   - **模式 1：`DCDC_MODE_CURRENT_LOOP`（单 Boost 电流环）**：旁路 `V_75` 中环与 `V_400` 外外环，直接对在线给定 `State.IRef` 按 `[IRefMin, IRefLimit]` 限幅后送入 50 kHz 电流内环（叠加前馈）控制 `ePWM1` 占空比，适用于单级 Boost 带假负载单独整定电流内环。
2. **无扰切换机制**：
   - `DCDCControl_Enable()` 读取实测瞬时 `V_in`、`V_75`、`I_L` 与当前 `ePWM1` 生效占空比，将电流内环积分器预置为 `currDuty - DutyFF`（确保首拍误差为零时合成占空比无跳变）；两级解耦模式下默认收紧 `IRefLimit = IRefMaxSS`、`V400LoopEnable = 0U`、预置 `V75Loop` 积分为当前电感电流、`V75Ref` 从实测 `V_75` 起步。
   - `DCDCControl_EnableV400Loop()` 将外外环积分预置为 `V75Ref - V75Target` 并清除旧 `V400AvgReady` 标志，等待投入后的下一轮新鲜整周期均值再平滑接入微调。

---

### 6.2 逆变器控制：双闭环 & 开环查表【当前代码已实现】

由 `ADC_SEQ2_IRQn()` 每 `20 μs`（50 kHz）调度：

#### 1) 逆变双闭环（`inverter_control_controller.State.Enable != 0U`，[APP/inverter_control.c](../APP/inverter_control.c)）

采用 **50 Hz 离网 QPR 电压外环 + 输出电流前馈 + P 电流内环 + 输出电压前馈 + 母线电压除法归一化**：

```text
正交正弦参考 V_Ref = VRefPeak × AmplitudeScale × sin(θ)
  ──► (+) ──► [预畸变 Tustin 双梯形 QPR 外环 (Kp, Kr, wc)] ──(限幅 ±QPROutMax)──► (+) ──(限幅 ±IRefMax)──► IRef
        ▲                                                                          ▲
        └─ (-) V_out                                          I_L_out × Gain ──────┘

IRef ──► (+) ──► [P 电流内环 (ILoopKp)] ──► (+) ──► VInvRef ──► [÷ max(V_400, VBusMin)] ──(限幅 ±ModMax)──► m ──► ePWM3/4
           ▲                                  ▲
           └─ (-) I_L_inv     V_out × K_ff ───┘
```

关键数值实现细节：
- **预畸变 Tustin 双梯形 QPR**：使用 $\alpha = \tan(\omega_0 T_s / 2)$ 与 $\beta = \omega_c T_s$ 构造增量状态空间系数 `C1/C2/C3/Ce`（量级 $10^{-4}\sim 10^{-2}$），消除 F28335 32 位单精度浮点直接二阶 IIR 的系数相消误差，确保 50 Hz 处精确零相移，并带条件抗饱和。
- **旋转矩阵正交正弦参考**：采用 `SinNext/CosNext` 递推 + 一步牛顿幅值归一化 `1.5 - 0.5*(sin^2 + cos^2)`，无需大查找表且长期运行零幅值漂移。
- **实时 OST 跳闸联锁**：`InverterControl_Compute()` 每拍入口检测 `EPwm3/4` 的 `TZFLG.OST`，任一桥臂跳闸立即联动调用 `InverterControl_Disable()` 与 `Inverter_Disable()`。
- **调制度写入（`Inverter_SetModulation()`）**：单极性倍频模式下映射为 `duty = 0.5 + 0.5 * m`（限幅 `[DutyMin, DutyMax]`），同时写入 `ePWM3` 与 `ePWM4` 的 `CMPA`；普通单极性模式下由 `ePWM3` 调制、`ePWM4` 按半周极性强制高低电平。

#### 2) 逆变开环查表（`inverter_control_controller.State.Enable == 0U`，[APP/inverter_drive.c](../APP/inverter_drive.c)）

沿用 `Inverter_Step()`：初始化时预生成 1000 点 `SineTable[]`（已含 `Config.ModulationIndex = 0.78f`；倍频模式已含 `0.5` 偏置），每 `20 μs` 按 `State.AmplitudeScale` 缩放交流分量、限幅并写入 `ePWM3/4`，同时检测两桥臂 OST。

---

### 6.3 后续演进规划：分级软件保护与高频 ISR 提速【规划方案，尚未合入代码】

在当前三层解耦闭环架构的基础上，待 8 路 ADC 完成实测标定后，规划补充以下两项系统级增强：
- **分级软件保护下沉**：
  - **20 μs 快保护（SEQ1/SEQ2）**：SEQ1 判 `I_L` 过流与 `V_75` 过压，SEQ2 判 `V_400` 过压，连续 2～3 拍超限直接软件写四路 `TZFRC.OST = 1` 并报故障码进入 `MICRO_STATE_ERR`；
  - **5 ms 慢保护（Timer1）**：处理 `V_in` 欠压/过压窗口、软启动超时及 LLC 变比校验。
- **高频 ISR 耗时与嵌套优化**：
  - 采样层已取消 8 路 8 Hz IIR 滤波并消除控制层重复标定乘加，后续可按需评估在 `PowerApp_Timer1_IRQn()` 入口屏蔽 `M_INT13` 后临时 `EINT` 开放嵌套，确保 5 ms 慢速逻辑绝不阻塞 50 kHz `SEQ2` 的 `t = 20 μs` 零点装载。
- **未来 MPPT 扩展**：并网 MPPT 模式下可将最外层由 `V_400` 修正环切换为 MPPT 给定，`V_75` 中环保留作为中间母线过压钳位保护。

---

## 七、整机五态机设计

整机状态机位于 [APP/power_state.c](../APP/power_state.c)，由 `PowerApp_Timer1_IRQn()` 每 **5 ms** 调度一次 `Microinverter_StateM()`：

```mermaid
stateDiagram-v2
    [*] --> MICRO_STATE_INIT : PowerApp_Init()
    MICRO_STATE_INIT --> MICRO_STATE_WAIT : 封锁四路 → 延时 100 ms → 20 ms 零偏自校准通过
    MICRO_STATE_WAIT --> MICRO_STATE_INIT : 停机状态下置 adc_zero_calib.State.CalibRequest = 1
    MICRO_STATE_WAIT --> MICRO_STATE_RISE : RunEnable == 1 连续保持 WaitTicks (默认 300 拍 = 1.5 s)
    MICRO_STATE_RISE --> MICRO_STATE_RUN : 按 Config.RiseMode 完成软启动/直接启动
    MICRO_STATE_RISE --> MICRO_STATE_WAIT : RunEnable == 0 或跳闸或同步校验失败
    MICRO_STATE_RUN --> MICRO_STATE_WAIT : RunEnable == 0 或已启动级跳闸
    MICRO_STATE_ERR : 故障状态（预留空函数，当前无进入路径）
```

### 7.1 关键状态机规则与停机联锁

1. **跳闸巡检（每拍开头执行）**：检查已启动级的硬件 `TZFLG.OST`（Boost 运行时检 ePWM1、LLC 运行时检 ePWM2；进入 `RISE_INVERTER` 阶段后同时检查逆变 `Running == 0` 或 ePWM3/4 `OST`）。任一异常直接将 `State.RunEnable` 清零，由当拍 `Rise`/`Run` 执行停机联锁。
2. **统一停机顺序（`StateMDisableAll()`）**：
   - 先调用 `DCDCControl_Disable()` 与 `InverterControl_Disable()`（防止 50 kHz 中断在封锁后继续写回占空比或调制度）；
   - 再依次封锁 Boost、LLC、Inverter 四路 OST；
   - 在 OST 封锁期间预置 Boost 零占空比（`EPWM1_SetDuty(0.0f)`）与 LLC 起始倍频周期（`EPWM2_SetPeriod(LLCStartTBPRD)`），清零 `Ref[0..2]` 与起始给定缓存，回到 `MICRO_STATE_WAIT`。
3. **每拍单态推进**：状态函数内修改 `StateM` 后，新状态在下一拍（5 ms 后）生效，避免单拍穿透多个状态。

> [!NOTE]
> **默认上电状态**：[APP/power_state.c](../APP/power_state.c) 中 `Microinverter_StateM_Init()` 默认配置为 `p->Config.RiseMode = RISE_CLOSED_LOOP` 且 **`p->State.RunEnable = 0U`**，上电初始化完成后四路保持硬件 OST 封锁并停在 `MICRO_STATE_WAIT`，需在 CCS 中手动置 `RunEnable = 1` 连续保持 1.5 s 才进入软启动。

---

## 八、软启动设计

### 8.1 当前代码已实现的三种启动模式（`Config.RiseMode`）

| 模式枚举 | 数值 | 执行函数 | 当前实现行为 |
| --- | :-: | --- | --- |
| `RISE_OPEN_LOOP` | `0` | `StateMRiseOpenLoop()` | **三级开环顺序软启动**（两路闭环保持关闭）：<br>1. `RISE_BOOST`（默认 200 拍 = 1.0 s）：首拍零占空比解封 ePWM1，随后按 `Config.Duty × Ref[0]` 爬升至 `0.24`；<br>2. `RISE_LLC`（默认 100 拍 = 0.5 s）：解封 ePWM2，周期从 `125`（600 kHz）线性增至 `250`（300 kHz）；<br>3. `RISE_INVERTER`（默认 200 拍 = 1.0 s）：校验 `ePWM2/3/4` 的 `TBSTS.SYNCI == 1` 后零幅值解封逆变桥，将开环 `AmplitudeScale` 从 `0` 爬升至 `1.0` → 进 `Run`。 |
| `RISE_CLOSED_LOOP` | `1`（默认） | `StateMRiseClosedLoop()` | 按 `dcdc_control_controller.Config.ControlMode` 分支：<br>• **`DCDC_MODE_CURRENT_LOOP`（单 Boost 电流环）**：首拍仅解封 ePWM1 并使能 `DCDCControl_Enable()`，记录起始电流 `BoostIRefStart`，在 `RampTicks[RISE_BOOST]`（1.0 s）内线性推升 `State.IRef` 至 `Config.IRefTarget` 后直接进 `Run`（**LLC 与逆变全程保持 OST 封锁**；实机必须接假负载，严禁空载恒流）；<br>• **`DCDC_MODE_DUAL_LOOP`（方案一：两级解耦闭环软启动）**：<br>  1. `RISE_BOOST`（1.0 s）：首拍解封 ePWM1 并调用 `DCDCControl_Enable()`（限流收紧至 `IRefMaxSS`，`V_400` 外外环关闭），记录实测 `BoostV75Start`，每 5 ms 线性推升 `State.V75Ref` 至 `Config.V75Target`（75 V）；期间若 `ILimitActive == 1` 则**暂停斜坡**防饱和过冲；<br>  2. `RISE_LLC`（0.5 s）：保持 Boost 稳住 `V_75`，解封 ePWM2 从 600 kHz 降频至 300 kHz 给 400 V 副边充电；期间若 `ILimitActive == 1` 则**暂缓降频**；<br>  3. `RISE_INVERTER`（1.0 s）：校验同步并解封逆变桥，使能 `InverterControl_Enable()` 并调用 `DCDCControl_EnableV400Loop()` 无扰投入 `V_400` 慢速修正外外环；随进度将 `State.IRefLimit` 由 `IRefMaxSS` 平滑放开至额定 `IRefMax`，同时将逆变 `AmplitudeScale` 由 `0` 推升至 `1.0` → 进 `Run`。 |
| `RISE_DIRECT` | `2` | `StateMRiseDirect()` | **直接开环启动**（无斜坡）：首拍在封锁下预置 Boost 满占空比与 LLC 目标周期；次拍先经 `Inverter_Start()` 校验同步，通过后**同拍解封四路**并以 `AmplitudeScale = 1.0` 直接进 `Run`（仅限空载/限流信号测试）。 |

---

### 8.2 后续软启动增强项与备选方案【待标定后补齐】

1. **方案一带载保护增强（待 8 路 ADC 实测标定后接入）**：
   - `Wait` 阶段起机自检：`V_in` 窗口检查、`V_75` / `V_400` 无预充过压；
   - `RISE_BOOST` / `RISE_LLC` 阶段增加到位误差判断（`|V_75 - 75 V|` 容差稳定计时）、LLC 降频后 `V_400` 变比建压校验及超时进入 `MICRO_STATE_ERR`。
2. **备选方案二（LLC 先行低压预充 + Boost 直接控 `V_400`）**：
   - 仅当硬件满足 LLC 能在最低 `V_in` 下起振且副边辅助电源独立供电时备选，当前主线已定型为**方案一（两级解耦）**。

---

## 九、参数配置与 CCS 调试速查指南

### 9.1 核心默认参数总表（与当前源码完全一致）

| 所属句柄与源文件 | 关键配置字段 | 当前源码默认值 | 含义与备注 |
| --- | --- | --- | --- |
| `microinverter_stateM`<br>[power_state.c](../APP/power_state.c) | `Config.RiseMode` / `State.RunEnable` | `RISE_CLOSED_LOOP` (`1`) / `0U` | 默认闭环软启动，上电停在 `Wait` 等待手动置 `RunEnable = 1` |
| `microinverter_stateM` | `CalibDelayTicks` / `WaitTicks` / `RampTicks[0..2]` | `20U` (100 ms) / `300U` (1.5 s) / `[200, 100, 200]` (1.0 / 0.5 / 1.0 s) | 以 5 ms Timer1 为一拍 |
| `epwm1_drive_controller`<br>[dcdc_drive.c](../APP/dcdc_drive.c) | `PWMFrequencyHz` / `Duty` / `DeadTimeUs` | `150000.0f` / `0.24f` / `0.2f` | `TBPRD = 500`，开环目标占空比 24% |
| `epwm2_drive_controller`<br>[dcdc_drive.c](../APP/dcdc_drive.c) | `PWMFrequencyHz` / `Duty` / `DeadTimeUs` | `300000.0f` / `0.5f` / `0.1f` | 目标 `TBPRD = 250`，自动计算倍频起点 `LLCStartTBPRD = 125` (600 kHz) |
| `inverter_controller`<br>[inverter_drive.c](../APP/inverter_drive.c) | `PWMFrequencyHz` / `ModulationIndex` / `DeadTimeUs` | `50000.0f` / `0.78f` / `0.3f` (3/4 同) | `TBPRD = 1500`，默认 `INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ`，占空比限幅 `[0.05, 0.95]` |
| `dcdc_control_controller`<br>[dcdc_control.c](../APP/dcdc_control.c) | `ControlMode` / `V75LoopDivider` / `V400AvgSamples` | `DCDC_MODE_DUAL_LOOP` (`0`) / `10U` / `500U` | 5 kHz `V_75` 中环 + 50 kHz `I_L` 内环 + 10 ms (100 Hz) `V_400` 外外环；设 `1` 切单电流环 |
| `dcdc_control_controller` | `V75Target` / `V75RefMin..Max` / `V75FFMin` / `V400Target` | `75.0 V` / `70.0..80.0 V` / `15.0 V` / `400.0 V` | 75 V 标称目标、外外环钳位窗、前馈防除零下限与 400 V 目标 |
| `dcdc_control_controller` | `V75LoopKp, Ki` / `V400LoopKp, Ki` / `ILoopKp, Ki` | `0.2, 20.0` / `0.02, 0.5` / `0.01, 20.0` | **占位值，待按硬件整定** |
| `dcdc_control_controller` | `DutyFFEnable` / `IRefMaxSS` / `IRefMax` / `IRefMin` / `DutyMin..Max` | `1U` / `1.0 A` / `3.0 A` / `0.0 A` / `0.05..0.70` | 理想前馈开关、软启/额定限流与防倒灌下限（占位值，待按额定功率调整） |
| `inverter_control_controller`<br>[inverter_control.c](../APP/inverter_control.c) | `SineFrequencyHz` / `VRefPeak` | `50.0 Hz` / `311.127 V` (220 Vrms) | 离网正弦参考目标 |
| `inverter_control_controller` | `VLoopKp, Kr, Wc` / `QPROutMax` | `0.05, 20.0, 6.2831853` / `10.0 A` | QPR 外环参数（**占位值，待整定**） |
| `inverter_control_controller` | `ILOutFFGain` / `IRefMax` / `ILoopKp` / `VOutFFGain` / `VBusMin` / `ModMax` | `1.0` / `15.0 A` / `5.0` / `1.0` / `50.0 V` / `0.95` | 电流前馈、内环 P、电压前馈与防除零保护（**占位值，待整定**） |
| `adc_sample` / `adc_zero_calib`<br>[adc_sample.c](../APP/adc_sample.c) | 8 路 `Gain`/`Offset` 与 `Samples`/`CalibVOutEnable`/零点窗口 | `1.0f`/`0.0f`；`1000U` (20 ms) / `1U` / `[0.0, 3.0]` V | 标定后按硬件收紧各路零点窗口；上电自校准自动回写电流与离网 `V_out` 的 `Offset` |

### 9.2 CCS Expressions 常用观测表达式与操作注意

| 分类 | CCS 表达式 | 用途 |
| --- | --- | --- |
| 状态机启停与进度 | `microinverter_stateM.State.RunEnable`、`State.StateM`、`State.RiseStep`、`State.Ref` | 起停总开关（置 0 停机回 Wait，须至少经过一个 5 ms 拍再生效）、状态（0=Init, 1=Wait, 2=Rise, 3=Run）与进度 |
| 三级驱动在线值 | `epwm1_drive_controller.State.Duty`、`epwm2_drive_controller.State.LLCTBPRD`、`inverter_controller.State.AmplitudeScale`、`State.Index` | 核对 Boost 占空比、LLC 当前周期（125→250）、逆变开环幅值与查表索引（0～999） |
| ADC 8 路采样 | `adc_sample.V_in`、`I_in`、`V_75`、`I_L`、`V_400`、`V_out`、`I_L_inv`、`I_L_out` | 展开查看 `Raw`、`Voltage`、`ZeroVoltage`、`Offset`、`ActualValue` |
| 零偏自校准 | `adc_zero_calib.State`（`Calibrated`, `FaultMask`, `CalibRequest`, `Started`） | 确认上电零偏校准通过（`Calibrated == 1`, `FaultMask == 0`）；停机时置 `CalibRequest = 1` 可手动重校 |
| DC-DC 闭环观测 | `dcdc_control_controller.State`（`Enable`, `V400LoopEnable`, `ILimitActive`, `V75Ref`, `V75`, `V400Avg`, `V75Delta`, `IL`, `IRef`, `IRefLimit`, `DutyFF`, `Duty`） | 核对三层解耦环给定、反馈、软启限流停坡标志、占空比前馈与合成占空比 |
| 逆变双闭环观测 | `inverter_control_controller.State`（`Enable`, `AmplitudeScale`, `VRef`, `VOut`, `VBus`, `QPROut`, `IRef`, `ILoopOut`, `VInvRef`, `Modulation`） | 逐级核对 QPR、前馈、内环 P 与归一化调制度 `m` |
| 硬件封锁状态 | `EPwm1Regs.TZFLG.bit.OST` ～ `EPwm4Regs.TZFLG.bit.OST` | 确认真实硬件封锁状态（`1` = 封锁，`0` = 解封） |

### 9.3 调试注意事项与常见异常排查

- **禁止裸改 `State.Enable = 1` 切入闭环**：应通过状态机或调用 `DCDCControl_Enable()` / `InverterControl_Enable()` 切入，确保积分器无扰预置和 QPR/正弦相位归零。
- **修改配置须停机冻结**：更改频率、死区、调制模式等底层 `Config` 后须关中断、冻结时基并重新初始化；运行中请勿切换 `RiseMode`。
- **常见异常排查**：
  - **一直停在 `Init`**：检查四路 `TZFLG.OST` 是否在 `PowerApp_Start()` 时未全锁存导致 Timer1 未启动；或查看 `adc_zero_calib.State.FaultMask` 是否非零（某通道静态零点引脚电压超出安全窗口）。
  - **一直停在 `Wait`**：检查 `RunEnable` 是否连续保持 `1` 满 `WaitTicks`（300 拍 = 1.5 s）。
  - **逆变阶段启动失败退回 `Wait`**：检查 `EPwm2/3/4Regs.TBSTS.bit.SYNCI` 是否全为 `1`，确认 `ePWM2` 时钟及 `SYNCOSEL = TB_SYNC_IN` 未被破坏；或检查 `TZ1` 是否意外拉低触发了 OST。
  - **已到 `Run` 无波形**：检查四路 `TZFLG.OST`、驱动 `State.Running` 以及闭环使能标志。
