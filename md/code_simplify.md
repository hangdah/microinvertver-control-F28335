# 微型逆变器工程代码精简分析与三档路线图

> **适用工程**：TMS320F28335 Boost + LLC + Inverter 整机闭环控制工程（`microinvertver-control-F28335`）
> **核心原则**：保留现有“驱动 / 控制 / 状态机 / 采样”清晰分层与中断调度框架（50 kHz SEQ1/SEQ2 + 5 ms Timer1 + 主循环非实时任务），以最小风险逐步消除冗余噪音、重复逻辑与分散配置。

---

## 一、复杂度来源诊断

当前工程整体架构方向合理，但因从原模板逐步演进，叠加了以下 5 类复杂度来源：

1. **大量未使用的遗留文件与死代码（噪音占比最高）**
   - `APP/` 目录下存在 6 组未被 `main.c` → `power_app.c` 主链路引用的外设/工具文件（`dac`、`exit`、`mppt`、`sci`、`sfra`、`timer0`），占据应用层源码三分之一以上。
   - 活跃文件中残留大量死代码：`epwm.c` 含未使用的 `EPWM3_Init`～`EPWM6_Init` 与 12 个 `SetCompare` 函数（且与 `inverter_drive.c` 中的 ePWM3/4 初始化并存易混淆）；`inverter_drive.c` 残留废弃的 `Inverter_BackgroundTask()` 及 `AutoStart`/`StartupDelay*` 逻辑；`dcdc_drive.c` 残留未调用的 `EPWMDrive_BackgroundTask()`。
2. **整机可调参数分散在多个 `.c` 文件**
   - 系统时钟（150 MHz）、采样/开关频率（50/150/300 kHz）、死区、8 路 ADC 标定系数与零偏窗口、DC-DC/逆变 PI/QPR 增益与限幅、状态机启动模式与斜坡拍数分别散落在 6 个 `.c` 文件的静态初值中，切换测试工况时需要多文件逐一查找。
3. **同类实现重复与抽象错位**
   - `inverter_drive.c` 中开环 `Inverter_UpdatePWM()` 与闭环 `Inverter_SetModulation()` 存在两份几乎相同的 ePWM3/4 调制写寄存器代码；开环 `SineTable[1000]`（4 KB RAM）与闭环 `InverterSineRef`（16 B）两套正弦生成并存。
   - `dcdc_drive.c` 将调占空比的 Boost 与调频率的 LLC 合并在同一结构体，造成大量 `if (p->Module == EPWM_DRIVE_1)` 分支判断。
   - `Clamp` 限幅函数在多个控制模块内重复实现，`adc_sample.c` 的 5 路零偏校验与回写平铺展开。
4. **状态机过重与跳闸检查分散**
   - `power_state.c` 同时包含 3 种启动模式 × 2 种 DCDC 模式，斜坡步进、LLC 降频公式和同步失败回退多处重复；OST 跳闸检测分散在 `power_state.c`、`inverter_drive.c`、`inverter_control.c` 多处。
5. **三段结构体字段重复拷贝与多句柄样板**
   - 各模块 `Config` → `Loop/PWM` → `State` 三段结构中存在大量纯标量原样复制（例如 `dcdc_control.h` 复制 11 项、`inverter_control.h` 复制 7 项），既增加结构体与 `Init()` 长度，也增加 CCS Watch 调试时挂接多个静态对象的心智负担。

---

## 二、三档精简路线图

### 第一档：零风险清理 + 参数集中化（当前实施基线）

**目标**：不改变任何硬件控制、中断时序和默认参数值，优先消除阅读噪音并实现整机参数集中管理。

- [x] **归档未引用文件**：将未接入主流程的 6 对 `.c`/`.h` 文件（`dac`、`exit`、`mppt`、`sci`、`sfra`、`timer0`）移入根目录 `Archive/`，通过 `.gitignore` 白名单纳入 Git 追踪，并在 `.cproject` 中排除出 CCS 构建。
- [x] **清理活跃模块死代码**：
  - `epwm.c/.h`：删除未调用的 `EPWM3_Init`～`EPWM6_Init`、12 个 `EPwmXA/B_SetCompare`、`EPWM_SoftwareSync()`、`EPWM_TimeBase_Start()` 及无效头文件引用。
  - `inverter_drive.c/.h`：删除废弃的 `Inverter_BackgroundTask()` 及 `AutoStart`/`StartupTicks`/`StartupDelayMs`/`StartupDelayTicks`。
  - `dcdc_drive.c/.h`：删除未调用的 `EPWMDrive_BackgroundTask()`。
- [x] **新增 `APP/APP_Libraries/power_config.h`**：集中定义系统时钟与中断周期、三级 PWM 参数、8 路 ADC 标定与零偏窗口、DC-DC 与逆变闭环控制参数、状态机模式与时序拍数，所有业务 `.c` 仅通过宏装载默认初值。
- [x] **固化开发约束**：在 `AGENTS.md` 中明确规定“需要用户管理的参数必须写入 `power_config.h`”。

---

### 第二档：消除重复实现与局部重构（已完成）

**目标**：保持现有模块边界和外部接口不变，消除明显代码重复并压平冗长函数。

- [x] **合并逆变 PWM 调制写入**：遵循 `AGENTS.md` 保留原 `SineTable` 格式不变，将开环 `Inverter_Step()` 表值换算为有符号调制度后统一复用 `Inverter_SetModulation()`，移除重复的 `Inverter_UpdatePWM()`（`Inverter_Init()` / `Inverter_Disable()` 同样统一调用 `Inverter_SetModulation(p, 0.0f)`）。*注：若后续确认不再需要正弦表，可再单独评估复用 `InverterSineRef` 省去 4 KB RAM。*
- [x] **精简 `power_state.c` 软启动骨架**：抽取 `StateMEnterState()`、`StateMAdvanceRamp()`、`StateMApplyLLCPeriod()` 与 `StateMStartInverterOrAbort()` 四个内部辅助函数（全部置于 `.TI.ramfunc`），消除开环/闭环/直接启动中的重复斜坡计数、LLC 降频公式与同步失败回退路径。
- [x] **表驱动化 ADC 零偏校准**：用 5 项 `adc_zero_calib_items` 通道描述表配合循环替代 `adc_sample.c` 中 5 段重复的窗口校验与 `Offset` 回写；用 `ADCZeroCalib_ResetState()` 合并 `Init`/`Start` 的重复状态清零；用内联 `ADCSample_UpdateChannel()` 合并 8 路采样换算。
- [x] **提取极简 `control_math.h`**：在 `APP/APP_Libraries/control_math.h` 提供内联 `ControlMath_Clamp()` 与 `ControlMath_ClampSym()`，替换 `dcdc_control.c`、`inverter_control.c` 与 `inverter_drive.c` 中重复的限幅逻辑。

---

### 第三档：结构级瘦身（已完成）

**目标**：进一步降低结构体样板厚度、消除伪通用分支并降低 CCS 调试观测门槛。

- [x] **消除 `Config` → `Loop/PWM` 纯标量拷贝**：
  - `dcdc_control.h/.c`：`DCDCControlLoop` 移除 10 个纯标量拷贝字段，仅保留锁存模式 `ControlMode`、三层 `DCDCPI`（含 `KiTs` 与积分器）及两个预计算倒数 `InvV75LoopDivider`/`InvV400AvgSamples`。
  - `inverter_control.h/.c`：`InverterControlLoop` 移除 7 个纯标量拷贝字段，仅保留 `VLoop`（QPR 离散系数与状态）与 `SineRef`（旋转正弦状态），增益与限幅直接读 `Config` 支持在线微调。
  - `inverter_drive.h/.c`：`InverterPwmValues` 移除 3 个限幅冗余拷贝字段，严格保留 `ModulationMode` 生效锁存以保证与正弦表格式及载波相位一致。
- [x] **解耦 Boost 与 LLC 驱动分支**：在 `dcdc_drive.h/.c` 中拆出语义直白的 `BoostDrive_Init/Start/Disable/SetDuty()` 与 `LLCDrive_Init/Start/Disable/SetPeriod()`，彻底消除内部 `if (p->Module == ...)` 伪通用分支，同时按规范保留 `EPWMDriveController` 双句柄与 `EPWM1_SetDuty()`/`EPWM2_SetDuty()`/`EPWM2_SetPeriod()` 包装接口。
- [x] **统一调试观测视图**：在 `power_app.h/.c` 新增全局 `PowerDebugView g_power_debug`（在 `PowerApp_Init()` 中一次性绑定全部 8 个模块指针，运行期零开销），在 CCS Expressions 中添加 `g_power_debug` 即可一键展开整机全部配置与运行状态。
