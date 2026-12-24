# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

默认使用中文交流，遵循 `AGENTS.md` 的开发约束。项目目标、待确认硬件信息和验收顺序以 `README.md` 为统一入口；本文件补充代码导航和实施注意事项。

## 项目概述

TI C2000 (TMS320F28335) **Boost + LLC + Inverter 整机闭环控制工程**（`dah_microinverter_version1`），由原 Boost 模板 `dah_boost_template` 改造。CCS 12.8.0，TI CGT 22.6.1.LTS，COFF 格式，FPU32 硬件浮点。

**当前主流程为初始化与中断框架。** `main.c -> PowerApp_Init() -> PowerApp_Start()` 初始化四路 ePWM 并启动时基。A/B 输出均由 OST 封锁，前台任务留空。仅启用以下两个中断，均未接入控制算法。

- `ADC_SEQ1_IRQn()` 由 ePWM1 零点每 3 周期 SOCA（`SOCAPRD = ET_3RD`）触发 SEQ1 转换完成后进入（PIE 1.1，50 kHz），依次同步采 Pair 0（A0=`V_in`/B0=`I_in`）和 Pair 1（A1=`V_75`/B1=`I_L`），结果位于 `ADCRESULT0`～`3`。
- `ADC_SEQ2_IRQn()` 由 ePWM3 峰值 SOCB 触发 SEQ2 转换完成后进入（PIE 1.2，50 kHz），依次同步采 Pair 2（A2=`V_400`/B2=`V_out`）和 Pair 3（A3=`I_L_inv`/B3=`I_L_out`），结果位于 `ADCRESULT8`～`11`。
- `PowerApp_Timer1_IRQn()` 由 CPU Timer1 每 5 ms 触发（INT13），调度整机状态机。
- 默认配置为 ePWM1 150 kHz、24%、200 ns 双沿死区，ePWM2 300 kHz、50%、100 ns 双沿死区。
- ePWM1/2 默认配置在 `APP/dcdc_drive.c` 的两个静态 `EPWMDriveController` 初值中，获取接口为 `GetEPWM1DriveHandle()` / `GetEPWM2DriveHandle()`；初始占空比使用 `Config.Duty`，在线给定使用 `State.Duty`，也保留两路 `SetDuty()` 包装接口。
- 逆变驱动实现为 `APP/inverter_drive.c` / `inverter_drive.h`。ePWM3/4 为 50 kHz，正弦 50 Hz、1000 点、M=0.78，死区均为 0.3 μs。
- 逆变器统一使用 `InverterController`，通过 `GetInverterHandle()` 获取当前对象。`Config` 为待应用配置，`PWM` 为计算结果及生效参数，`State` 为共享状态，`SineTable` 为查表数据。默认值集中在 `inverter_drive.c` 的静态对象初值中；应用层说明使用中文注释。
- 逆变 50 kHz 正弦查表步进通过 `Inverter_Step()` 在 `ADC_SEQ2_IRQn()` 中执行；已移除 `epwm1_isr()` 和 `Inverter_EPWM3_ISR()`，不启用任何 ePWM 中断，不启用自动启动。
- 普通单极性模式用 ePWM4 的 `AQCSFRC.CSFA` 明确建立固定桥臂电平，零点影子装载；不能将 TBPRD+1 比较值等同于主动置高。倍频模式清除 AQ 强制。
- `Inverter_Init(p)`、`Inverter_Disable(p)` 和 `Inverter_BackgroundTask(p)` 均显式传入句柄；ISR 使用初始化时绑定的同一对象。初始化直接使用给定配置并保持逆变关断，调用方负责保证参数有效。此逻辑不代表外部 TZ1 引脚已验证或完整三级保护已完成。
- `boost_app.c/.h` 已更名为 `power_app.c/.h`；原模板旧控制文件 `function.c/.h` 及旧中断 `adc_isr()`、`Timer1_IRQn()` 已删除。
- 闭环控制与状态机模块：DC-DC 闭环位于 `APP/dcdc_control.c/.h`（支持 400 V 双闭环与单 Boost 电感电流环，默认关闭），逆变双闭环位于 `APP/inverter_control.c/.h`（QPR + P + 多路前馈，默认关闭），5 ms 整机五态机位于 `APP/power_state.c/.h`（`RISE_CLOSED_LOOP` 已接入单 Boost 电感电流环软启动，双闭环软启动预留）。

## 整机闭环实施约束

- ePWM1/2 独立配置，ePWM3/4 使用 `Config.ModulationMode` 选择两种配套 SPWM 模式；不再使用模式选择宏。修改配置后须冻结时基、关闭中断并重新初始化，不能仅改运行中的配置而使载波与表值不一致。
- 当前主流程未接入 PI/SMC/MPPT。实施整机闭环前，先确认各级控制分工、反馈信号、采样时序和控制周期。
- 编写驱动前，先确认 `README.md` 中列出的桥型、资源分配、有效电平、频率、死区、调制方式、启停条件和故障输入，不自行指定新增功率级参数。
- 沿用 `main.c -> APP/power_app.c` 的入口结构，两路参数和使能操作使用 ePWM 命名。
- 现有 `PWM_Enable()` / `PWM_Disable()` 仅控制 ePWM1。新增 LLC/Inverter 时必须覆盖各级输出的初始化关断、正常启停和故障联动关断。
- 按“资源与参数确认 → 各级无功率波形检查 → 分级低压限流实验 → 整机联调”推进，更新文档时分别记录已实现和已验证内容。
- 不擅自删除历史控制算法、升级工具链或修复无关代码；已有源码问题先记录在文档中，后续按任务范围处理。

## 构建与调试

- **IDE**: Code Composer Studio 12.8.0，通过 **File > Import > CCS Projects** 导入仓库
- **CCS 项目名**: `dah_microinverter_version1`（见当前 `.project`）。旧模板名和旧启动配置不代表当前工程名称
- **编译器**: TI C2000 CGT 22.6.1.LTS (`D:/apps/ccstudio/ccs/tools/compiler/ti-cgt-c2000_22.6.1.LTS`)
- **输出**: CCS 重新生成构建文件后应为 `Debug/dah_microinverter_version1.out`（`${ProjName}.out`）；旧产物可能仍使用 `dah_boost_template` 名称
- **调试器**: XDS100v1 USB JTAG (`targetConfigs/TMS320F28335.ccxml`，注意是 v1 不是 v2)
- **构建**: CCS 中执行 **Project > Build Project**，或在 CCS 编译环境中执行 `gmake -C Debug all`（依赖 CCS 生成的 makefile，不手动修改生成文件）

### ⚠️ 链接配置当前不一致（重要）

- `.cproject` / `.ccsproject` 声明 `LINKER_COMMAND_FILE=28335_RAM_lnk.cmd`（RAM 调试），但**该文件不存在于工程中**
- 现有 `Debug/makefile` 使用 `DSP2833x_Librsries/F28335.cmd`（Flash）和 `DSP2833x_Librsries/DSP2833x_Headers_nonBIOS.cmd`；旧产物不代表当前源码构建结果
- 应用 Flash 初始化由 `power_app.h` 中的 `POWER_APP_FLASH_ENABLE` 控制，默认 `1`；ramfunc 复制和 `InitFlash()` 位于 `APP/power_app.c` 的 `MCU_Init()`
- **构建风险**: 重新生成构建文件后，可能因缺失的 `28335_RAM_lnk.cmd` 链接失败。需要修改构建配置时先确认部署方案，本次只记录：
  - **Flash 部署**（与现有产物一致）：把工程链接器设置改为 `DSP2833x_Librsries/F28335.cmd`
  - **RAM 调试**：补齐匹配的 RAM 链接文件，并将 `POWER_APP_FLASH_ENABLE` 设为 `0`
- `DSP2833x_Headers_nonBIOS.cmd`（外设寄存器映射）两种方式都必须留在链接列表内
- 应用文件更名后，在 CCS 中刷新工程并重新生成构建文件，不手改旧 makefile。

## 代码架构

### 原模板句柄架构（当前主流程不使用）

以下原模板控制与中断记录仅供后续参考，当前主流程不调用。原控制状态封装在 `EPWM1Controller` 结构体（`APP/APP_Libraries/function.h`），包含四个子结构：

| 子结构 | 用途 |
|--------|------|
| `Flags` | 状态机状态(`StateM`)、故障标志(`Error`)、控制标志 |
| `PwmValues` | PWM 频率/占空比/TBPRD/死区参数 |
| `AdcValues` | 采样值：`IL`(电感电流)、`Vout`(输出电压)、`Vin`(输入电压)、`Iout`(输出电流) + 标定系数 |
| `ControlValues` | 控制信号：`V_Loop`/`I_Loop` (`PIController`)、`I_SMC_Loop`/`V_SMC_Loop` (`SMController`)、`V_Ref`/`I_Ref`/`u`、占空比限幅 |

`APP/function.c` 中定义静态实例 `epwm1_controller`，通过 `GetEPWM1Handle()` 供旧中断服务函数访问（adc.c, timer0.c, timer1.c）；旧中断函数均未挂载。

### 控制策略

**现有 Boost 控制模式选择**（枚举定义于 `function.h`，当前值在 `APP/function.c` 的 `Control_Init()` 中设置）:

| 模式 | 枚举值 | `CtrlMode` | 说明 |
|------|--------|-----------|------|
| 双闭环 (默认) | `CTRL_MODE_DUAL_LOOP` | 0 | 电压外环 PI → 电流内环 (PI 或 SMC) |
| 电流单环 | `CTRL_MODE_SINGLE_LOOP` | 1 | 仅电流内环，I_Ref 由软启斜坡直接给定 |
| 开环 | `CTRL_MODE_OPEN_LOOP` | 2 | 占空比由软启斜坡直接给定，无反馈 |

电流内环可选两种算法（`InnerLoopMode`）:
- `INNER_LOOP_PI` = 0（当前默认）：增量式 PI
- `INNER_LOOP_SMC` = 1：滑模控制（已实现，未激活）

现有模式选择位于 `Control_Init()` 的 `CtrlMode`、`InnerLoopMode` 和 `OuterLoopMode`。将 Boost 切到 `CTRL_MODE_OPEN_LOOP` 只改变单级 Boost 控制，不能直接获得三级开环功能。

**双闭环 PI 控制**（外环电压，内环电流）:
- `PI_ComputeIncremental_AntiWindup()`: 通用增量式 PI + 抗积分饱和（仅当输出未饱和时才更新积分累加器），电压外环和电流内环共用
- 在 `adc_isr()` 中调用 `Control_Loop_Compute()`: 根据 `CtrlMode` / `InnerLoopMode` 选择计算路径
- 双环模式: `I_Ref = PI_Compute(...V_Loop, V_Ref, Vout)` → `u = PI_Compute(...I_Loop, I_Ref, IL)`
- 每个 PI 环的参数和状态封装在 `PIController` 结构体中（`ctr.V_Loop` / `ctr.I_Loop`）
- `PWM_Update()`: 将 `u` 写入 `EPwm1Regs.CMPA.half.CMPA`（CMPA = TBPRD × duty）

**SMC 滑模控制器**：现有代码包含电流内环和电压外环实现，入口为 `APP/function.c` 中的 `SMC_Init()`、`SMC_Reset()`、`SMC_Compute()` 等函数。尚未进行硬件验证，当前主流程未调用这些算法。

**原模板双点采样（未启用）** (ePWM 触发 ADC):
- 谷值采样: SEQ1, SOCA 在 TBCTR=0 触发 → `Process_Valley_Samples()`（读 RESULT0-3）
- 峰值采样: SEQ2, SOCB 在 TBCTR=PRD 触发 → `Process_Peak_Samples()`（读 RESULT4-7）
- **两个 SEQ 中断都会完整执行 采样 → `Control_Loop_Compute()` → `PWM_Update()`**，即每个 PWM 周期快速环跑 2 次
- ADC 结果经 IIR 低通滤波 (`IIR_ALPHA=0.001f`) 和线性标定转为物理量（物理量 = Gain × ADC电压 + Offset）
- 当前设置 `SMODE_SEL=1`。结果寄存器与物理 ADC 引脚的对应关系需结合 `APP/adc.c` 的通道配置、器件手册和实际接线确认，不沿用旧文档的映射结论。

**采样处理函数的软件解释**（不等同于已确认的硬件通道映射）：

| 谷值路径 | 峰值路径 | 软件物理量 |
| --- | --- | --- |
| RESULT0 | RESULT4 | IL（电感电流） |
| RESULT1 | RESULT5 | Vout（输出电压） |
| RESULT2 | RESULT6 | Vin（输入电压） |
| RESULT3 | RESULT7 | Iout（输出电流） |

`Vin` 和 `Iout` 当前均从 ADC 结果计算，标定系数非零；是否正确对应实际传感器仍需硬件验证。`Process_Peak_Samples()` 的 `Iout` 使用 `Vout_Gain/Vout_Offset`，与谷值路径的电流标定不一致；本次仅记录，未修改源码。

### 原模板中断系统架构（未挂载）

| 中断源 | PIE/CPU | 周期 | 功能 |
|--------|---------|------|------|
| ADC SEQ1/SEQ2 | PIE Group1 INT6 | PWM 同步，每周期 2 次 (20kHz) | **快速环**: ADC 采样 → 双环 PI 计算 → PWM 更新 |
| CPU Timer1 | XINT13 (CPU) | 5ms (150MHz, 5000μs) | **慢速环**: 状态机 `State_M` |
| CPU Timer0 | PIE Group1 INT7 | 10ms 配置（main.c 未调用 `Timer0_Init`） | 备用快速环（未启用；ISR 仅调 `Adc_Sample_Process`=谷值采样，PI/PWM 更新被注释） |

中断优先级: ADC (CPU INT1) > Timer1 (CPU INT13)

**重要**: 旧 Timer1 ISR 中 `SlowP(p)` 被注释，保留 `State_M(p)` 调用，软件保护 OCP/OVP/UVP 未周期检测。后续接入保护前需确认采样、阈值、延时和全级关断路径，不能仅取消注释就视为完成保护。

### 状态机

`StateM` 枚举（`function.h:32-39`）定义五个状态：

```
Init → Wait(1.5s延时) → Rise(参考斜坡) → Run(正常运行) → Err(故障锁死)
```

- **Init**: 清除故障标志，转 Wait
- **Wait**: 延时约 1.5s（300 次 × 5ms Timer1），等待电源稳定，转 Rise
- **Rise**: 按 `CtrlMode` 斜坡——双环 `V_Ref` 12→24V（步长 0.24V/5ms）；单环 `I_Ref` 0.6→2.0A（步长 0.02A/5ms）；开环 `u` 0.1→0.5（步长 0.005/5ms）。首次进入时复位 PI/SMC 并使能 ePWM1，斜坡完成后转 Run
- **Run**: 正常运行，快速 PI 环在 ADC 中断中持续运行（当前 ISR 中无慢速保护）
- **Err**: 关闭 PWM，锁死（需复位恢复）

当前等待结束后会自动进入 `Rise`，约 1.5s 等待不构成人工使能互锁。未来三级启动条件与次序需单独确认。

### 保护功能

| 保护 | 阈值 | 延时计数 | 检测位置 |
|------|------|----------|----------|
| 软件 OCP | IL > 15A (Run态) | 100 次 (500ms) | `SwOCP()` via `SlowP()` |
| 软件 OVP | Vout > 150V | 20 次 (100ms) | `SwOVP()` via `SlowP()` |
| 软件 UVP | Vout < 25V (Run态) | 100 次 (500ms) | `SwUVP()` via `SlowP()` |
| 输出短路 | Iout > 15A && Vout < 7.5V | 立即 | `ShortOff()`（当前未接入调度，采样标定待核对） |
| 硬件 TZ | TZ1 引脚 + 软件 `TZFRC.OST` | 单次触发 | ePWM 硬件关断 (TZ_FORCE_LO) |

⚠️ `SlowP()` 和 `ShortOff()` 当前都**未被任何中断调用** → 软件保护实际不生效，目前仅靠硬件 TZ1。
所有软件保护触发后设置故障标志并转入 Err 状态，调用 `PWM_Disable()`（写 `TZFRC.bit.OST=1`）关闭 PWM；`PWM_Enable()` 清 `TZCLR.bit.OST`。

### 其他模块

- **MPPT** (`APP/mppt.c` + `mppt.h`): 扰动观察法 (P&O) 数据结构和函数，**未集成**到 Boost 控制环路
- **exit** (`APP/exit.c`): XINT1 外部中断/按键初始化（GPIO12），main.c 未调用
- **LED** (`APP/led.c` + `led.h`): GPIO64-68 (LED5-1) 与 GPIO10-11 (LED6-7)；原模板 Timer1 ISR 中 LED1 每 5ms 翻转，SCI 发送完成后翻转 LED6

### 原模板关键参数速查（非当前默认值）

- CPU 频率: 150MHz；PWM 频率: 20kHz（TBPRD = 150e6/(2×20e3) = 3750，增减计数模式）
- 目标电压 V_TARGET: 24V；占空比范围: [0.1, 0.7]
- PI 参数: `V_Ki=113.5965`, `V_Kp=0.4911`；`I_Ki=3155105.4373/TBPRD`, `I_Kp=832.1417/TBPRD`；`Ki_Ts=Ki*Ts` 预乘
- 电压环限幅: OutMax=9.0 (I_Ref 上限 9A), OutMin=0；误差钳位 ±5V
- 死区: `pwm.DeadTime=1`（意图单位为 SYSCLKOUT 周期），但实际写入 `DBRED=DBFED=150` 个 TBCLK → 约 1µs @150MHz（HSPCLKDIV=CLKDIV=1）
- 标定系数: IL_Gain=-3.6458, IL_Offset=6.1978；Vout_Gain=16.311, Vout_Offset=-0.7392

### 文件依赖关系

```
main.c
 └── power_app.h → 应用初始化、时基及中断启动接口

power_app.c
 ├── power_app.h        → 系统与三级功率级调度接口
 ├── dcdc_drive.h       → ePWM1/2 独立句柄的初始化、使能和前台调参
 ├── dcdc_control.h     → DC-DC 双闭环与单 Boost 电感电流环控制接口
 ├── inverter_drive.h   → 逆变初始化、调制度写入与 50 kHz 开环步进接口
 ├── inverter_control.h → 逆变 QPR + P + 多路前馈双闭环控制接口
 ├── power_state.h      → 5 ms 整机五态机调度接口
 └── epwm.h             → 共用时基冻结与启动

dcdc_drive.c       → ePWM1/2 共用驱动，调用 EPWM1_Init() / EPWM2_Init()
inverter_drive.c   → 正弦表、Inverter_EPWM3_Init() / Inverter_EPWM4_Init()
adc.c / timer1.c   → ADC_SEQ1_IRQn() / ADC_SEQ2_IRQn() / PowerApp_Timer1_IRQn()
exit.c             → XINT1/XINT2 外部中断 (未使用)
```

### 编码注意事项

- 时间关键函数使用 `#pragma CODE_SECTION(func, ".TI.ramfunc")` 放置到 RAM 运行（Flash 构建时由 power_app.c 的 memcpy 从 FLASHD 拷贝到 RAML0）
- 寄存器访问需 `EALLOW`/`EDIS` 保护
- ADC 结果低 4 位为无效位，需 `>> 4` 右移获取 12 位值
- COFF 格式（非 ELF），`.cproject` 中 `OUTPUT_FORMAT=COFF`
- 位域操作通过 TI 的位域结构体（如 `EPwm1Regs.CMPA.half.CMPA`），注意 `.half.` 用于 16 位访问
- 头文件 include 路径依赖外部目录 `D:\AAAstudy\DSPF28335_Program\DSP2833x_Libraries\DSP2833x_common\include` 和 `...\headers\include`（`.cproject` 中配置，本工程 `DSP2833x_Librsries/` 仅为板级源文件副本）
- 链接使用 `IQmath.lib` 与 `lrts2800_fpu32.lib`（FPU32）

## Notes

（预留）
