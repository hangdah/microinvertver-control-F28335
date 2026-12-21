# Boost + LLC + Inverter 微型逆变器整机闭环控制工程

## 项目链接

- 个人主页：[hangdah.github.io](https://hangdah.github.io/)
- 项目地址：[hangdah/microinvertver-control-F28335](https://github.com/hangdah/microinvertver-control-F28335)

## 工程目的

基于 TI TMS320F28335，在现有三级开环工程上逐步实现 Boost、LLC 和 Inverter 的整机闭环控制。

**闭环方案待确认**：各级控制目标与分工、反馈信号和标定、控制周期及启停保护策略。

## 当前阶段：整机软启动状态机调试

### 系统状态机

Timer1 每 5 ms 调度一次 [Microinverter_StateM()](APP/microinverter_stateM.c)。三种启动模式都经过 `Rise`。

```text
Init  上电初始化，封锁四路 ePWM
  ↓
Wait  等待 RunEnable = 1 连续保持 1.5 s
  ↓
Rise  按 Config.RiseMode 选择启动方式
  ├─ RISE_OPEN_LOOP    开环（默认）→ Boost 1 s → LLC 0.5 s → Inverter 1 s → Run
  ├─ RISE_CLOSED_LOOP  闭环（预留）→ 保持封锁，停在 Rise
  └─ RISE_DIRECT       直接启动 → 预置目标 → 同步检查通过后解封四路 → Run

Run   三级保持运行目标
Err   故障状态预留，尚未接入
```

在 `Rise` 或 `Run` 中撤销运行许可、检测到已启动级跳闸或逆变器启动同步检查失败时，封锁全部输出并返回 `Wait`。尚未接入采样闭环和完整电气保护。调试方法见 [StateM.md](StateM.md)。

### 中断调度

| 中断入口 | 触发与周期 | 当前操作 |
| --- | --- | --- |
| `ADC_IRQn()` | ePWM1 零点 SOCA → SEQ1 → PIE 1.6，约 160 kHz | 复位 SEQ1、清标志、应答 PIE |
| `PowerApp_Timer1_IRQn()` | CPU Timer1 → INT13，5 ms | 调度整机状态机、清除 Timer1 标志，检查已启动级的 OST，尚未接入采样保护 |
| `Inverter_EPWM3_ISR()` | ePWM3 零点 → PIE 3.3，50 kHz | 逆变器启动后逐点查表、缩放正弦幅值、更新两桥臂，检测逆变桥 OST |

每次触发先同步采 A0/B0，再同步采 A1/B1，对应 `AdcRegs.ADCRESULT0` 至 `ADCRESULT3`。未绑定物理量。SOCB 和 SEQ2 中断关闭。原 `adc_isr()` 与 `Timer1_IRQn()` 保留但不挂载。

## 软件架构

```text
main.c                       程序入口
└─ APP/power_app.c           系统初始化、时基和中断启动、后台任务
   ├─ APP/epwm_drive.c       ePWM1/2 共用驱动，分别管理 Boost 和 LLC
   ├─ APP/inverter.c         ePWM3/4 初始化、正弦表生成及查表中断
   ├─ APP/microinverter_stateM.c  整机五态调度、软启动模式选择和正常停机，Err 留空
   ├─ APP/adc.c              SEQ1 配置和快速中断入口
   └─ APP/timer1.c           Timer1 配置和慢速中断入口
APP/epwm.c                   底层 ePWM 外设配置
APP/APP_Libraries/           模块头文件与句柄定义
DSP2833x_Librsries/          芯片支持代码、启动代码和链接文件
```

主流程依次调用 `PowerApp_Init()`、`PowerApp_Start()`，随后循环执行 `PowerApp_BackgroundTask()`。
后台任务暂时留空，不轮询占空比或解除输出封锁。

## ePWM 时基与载波相位同步

各级配置频率保持为 Boost 160 kHz、LLC 300 kHz、逆变器 50 kHz。各模块使用同一系统时钟，当前均为不分频、增减计数模式；频率由各自的 `TBPRD` 决定，实际频率受周期计数取整影响。全局时基同步启动后，再通过一次软件同步建立 ePWM3/ePWM4 约 180° 的载波相位差。

### 时基启动与一次性同步

`PowerApp_Init()` 在初始化各级 PWM 前调用 `EPWM_TimeBase_Freeze()`，将 `TBCLKSYNC` 置 0。配置期间时基冻结，各级功率输出保持 Trip-Zone 封锁。

`PowerApp_Start()` 按以下顺序执行：

1. 检查四路硬件 OST 锁存标志。任一异常则重新封锁输出并返回。
2. 调用 `EPWM_TimeBase_Start()`，将 `TBCLKSYNC` 置 1，启动所有 ePWM 时基。
3. 向 ePWM2/3/4 的 `TBSTS.SYNCI` 写 1，清除旧同步事件锁存标志。
4. 调用一次 `EPWM_SoftwareSync()`，通过 `EPwm1Regs.TBCTL.bit.SWFSYNC = 1` 发出软件同步脉冲。
5. 启动 Timer1 并开放全局中断，保持功率输出封锁。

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

板上尚需验证上电封锁、Boost 零给定解封、LLC 倍频启动和降频、逆变桥零幅值和调制度斜坡、三级首脉冲、互补死区、停机及 Trip 行为，并检查 ADC 中断周期约 6.25 μs、Timer1 周期约 5 ms、ePWM3 中断周期约 20 μs，测量中断执行时间并确认无漏采。

## 句柄结构

| 功率级 | 句柄类型 | 获取接口 |
| --- | --- | --- |
| Boost | `EPWMDriveController` | `GetEPWM1DriveHandle()` |
| LLC | `EPWMDriveController` | `GetEPWM2DriveHandle()` |
| Inverter | `InverterController` | `GetInverterHandle()` |

句柄采用静态存储，通过指针传递，不使用动态内存。ePWM1/2 各有独立对象，ePWM3/4 共用一个逆变器对象。

| 成员 | 用途 |
| --- | --- |
| `Module` | ePWM1/2 的硬件归属 |
| `Config` | 频率、初始占空比、死区、调制方式等初始化配置 |
| `PWM` | 周期、比较值、死区计数及当前生效参数 |
| `State` | 初始化和运行状态；ePWM1/2 另含在线给定 `Duty` |
| `SineTable` | 仅逆变器具有，保存 1000 点正弦表 |

LLC 固定占空比调频期间忽略占空比设置请求。其余情况下初始化和占空比设置接口直接应用给定值，不返回成功码。调用方负责提供有效句柄和参数，确保频率为正、周期和死区在寄存器范围内，且占空比取整后满足 `0 < Compare < TBPRD`。`State.Initialized` 只表示初始化流程已执行完成。仅 Boost 在线给定允许取整到零，此时 AQ 强制 A 低。停机仍须通过 OST 关闭两路。
