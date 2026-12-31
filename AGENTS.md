# Repository Guidelines

## 项目目标与当前阶段

- 默认使用中文交流。目标是将本工程改造为 TMS320F28335 的 **Boost + LLC + Inverter 整机闭环控制工程**，目标和待确认信息见 `README.md`。
- 当前主流程为初始化和中断框架。四路 ePWM 时基运行，OST 封锁全部功率输出，不启用任何 ePWM 中断（PIE Group 3 未使用），关闭逆变器自动启动，前台任务留空。
- 当前挂载 `ADC_SEQ1_IRQn()`（ePWM1 零点每 3 周期 SOCA 触发 SEQ1，50 kHz）、`ADC_SEQ2_IRQn()`（ePWM3 峰值 SOCB 触发 SEQ2，50 kHz）和 `PowerApp_Timer1_IRQn()`（5 ms）。SEQ1/SEQ2/Timer1 已挂载 DC-DC 两级解耦三层闭环模块（`dcdc_control.c/.h`，支持 50 kHz `I_L` 内环与占空比前馈 + 5 kHz `V_75` 中环 + 100 Hz 整周期平均 `V_400` 慢速修正外外环，以及单 Boost 电感电流环，默认关闭；`RISE_CLOSED_LOOP` 已接入方案一两级解耦软启动与单电流环软启动）；SEQ2 中断已挂载逆变双闭环模块（`inverter_control.c/.h`，QPR + P + 多路前馈，默认关闭，未使能时沿用原开环查表）；完整三级联调与软件保护尚未接入。整机联调和完整三级保护尚未完成，不能把代码构建描述为硬件验证。
- 当前 `.project` 名称为 `dah_microinverter_version1`。`dah_boost_template` 是原模板名称，旧构建产物和配置中可能仍有残留。

## 整机闭环改造规则

- 修改代码前先阅读现有入口、初始化、控制、PWM、ADC 和中断调用链；优先最小范围修改，保留现有命名和模块结构。
- 硬件拓扑、ePWM/GPIO 分配、驱动有效电平、频率、死区、调制方式及启停顺序未确认时，应先说明缺失信息，不自行作影响硬件的假设。待确认项集中维护在 `README.md`。
- ADC 采用双排序器同步采样：SEQ1 采 Pair 0（A0=`V_in`/B0=`I_in`）、Pair 1（A1=`V_75`/B1=`I_L`），SEQ2 采 Pair 2（A2=`V_400`/B2=`V_out`）、Pair 3（A3=`I_L_inv`/B3=`I_L_out`）；传感器标定系数待实测填入，不沿用旧 Boost 标定。
- 接入闭环前先确认各级控制分工、反馈信号、采样时序和控制周期。原有 PI/SMC/MPPT 按需评估复用，未经明确要求不批量删除或重构。
- `power_app.c/.h` 仅负责系统与三级功率级调度；`dcdc_drive.c/.h` 以两个独立的 `EPWMDriveController` 管理 ePWM1/2，`inverter_drive.c/.h` 以 `InverterController` 管理 ePWM3/4。逆变移植依据为 `inverter.md`，参考 ePWM1/ePWM2 必须映射到本工程 ePWM3/ePWM4。句柄生效模式、正弦表格式、初始比较值和 ePWM4 相位须保持一致；未经明确要求不启用其他 ADC 触发源。
- 逆变参数位于句柄的 `Config` 中，初始化换算到 `PWM`，前台和 ISR 通过同一对象的 `State` 协作。修改配置后须先冻结时基、关闭中断，再重新初始化；不通过宏或分散变量绕开句柄。
- **整机可调参数集中管理**：所有需要用户管理、整定或按工况切换的参数（包括系统时钟与中断周期、三级 PWM 频率/占空比/死区/调制模式、八路 ADC 标定系数与零偏窗口、DC-DC 与逆变闭环控制增益/目标/限幅、状态机启动模式与延时/斜坡拍数，以及后续新增的软件保护阈值与延时等）必须统一集中定义在 `APP/APP_Libraries/power_config.h` 中；各业务 `.c` 文件仅通过引用 `power_config.h` 的宏初始化句柄默认配置，禁止在业务 `.c` 文件中直接硬编码需要用户管理的可调参数。
- ePWM1/2 同样使用 `Config` / `PWM` / `State`；初始占空比位于 `Config.Duty`，在线给定位于 `State.Duty`。保留 `EPWM1_SetDuty()` / `EPWM2_SetDuty()` 包装接口，不恢复分散的 `EPWM1_Duty` / `EPWM2_Duty` 全局变量。原模板旧控制文件 `function.c/.h` 已移除。
- 上电初始化期间保持各级功率输出关断。新增功率级时明确各级使能、启动斜坡、停机及故障联动关断；现有 `PWM_Disable()` 仅关断 ePWM1。
- 修改 PWM、ADC、时钟、同步、Trip-Zone 或中断前确认上下文与用途，记录新增或修改的变量、参数和函数，并评估执行时间。
- 保留原文件的编码和换行格式，应用层代码保持 UTF-8 无 BOM。MATLAB 图中的 title、xlabel、ylabel、legend 和其他文本使用英文。
- 新增的 `.md` 文件统一放置在 `md/` 文件夹中。
- 不擅自更换依赖、工具链或工程配置，不手改生成目录，不覆盖用户已有改动，不自动提交、推送或重置 Git。
- 修改后检查 diff，简要报告涉及文件、行为变化和验证结果；无法编译或进行硬件验证时明确说明。
- 每次修改代码后，在回复末尾给出一条简洁的 Git commit 名称建议（不自动执行提交）。

## Project Structure & Module Organization

This repository is a Code Composer Studio (CCS) project for the TMS320F28335, moving from open-loop operation to system-level closed-loop control of Boost, LLC and Inverter stages. `main.c` calls the application startup and a reserved background task in `APP/power_app.c`. Legacy `APP/function.c` has been removed, and currently unused peripheral/utility modules (`dac`, `exit`, `mppt`, `sci`, `sfra`, `timer0`) are archived in `Archive/` (excluded from CCS builds in `.cproject`, tracked in Git via `.gitignore`). Active peripherals and controllers live in `APP/`, with public declarations and the centralized parameter file `power_config.h` in `APP/APP_Libraries/`. Device-support sources, linker command files, assembly startup code, and `IQmath.lib` are under `DSP2833x_Librsries/`. CCS metadata is stored in `.project`, `.cproject`, and `.ccsproject`; the target connection is defined by `targetConfigs/TMS320F28335.ccxml`. Treat `Debug/` as generated build output.

## Build, Test, and Development Commands

- Import the repository in CCS with **File > Import > CCS Projects**, select the `Debug` or `Release` configuration, then use **Project > Build Project**.
- `gmake -C Debug all` builds from a CCS-enabled command prompt using the generated makefiles.
- `gmake -C Debug clean` removes generated Debug artifacts.

The project expects TI C2000 Compiler `22.6.1.LTS`. Generated makefiles contain machine-specific absolute paths, so prefer rebuilding through CCS after moving the repository; do not hand-edit files under `Debug/`.

Known build caveat: project metadata references the absent `28335_RAM_lnk.cmd`, while existing Debug build records use `DSP2833x_Librsries/F28335.cmd`. Confirm the intended deployment before changing linker settings. The application now uses `#if POWER_APP_FLASH_ENABLE`, defaulting to Flash startup. After the PWM driver rename to `dcdc_drive.c`, regenerate build files through CCS; do not repair stale generated makefiles manually.

## Coding Style & Naming Conventions

Follow the existing embedded-C style: four-space indentation, braces on the next line for functions, and one hardware responsibility per module. Preserve established names and TI types such as `Uint16`. Public peripheral APIs use module-oriented names (`ADC_Init`, `EPWM1_Init`); internal state should remain `static` where possible. Match each new `APP/foo.c` with `APP/APP_Libraries/foo.h` and an uppercase include guard. Keep register writes localized and pair protected-register access with `EALLOW`/`EDIS`. Avoid broad formatting changes.

### C 模块文件结构

- `.h` 文件存放公共结构体、枚举、公共宏和外部函数声明。
- `.c` 文件开头在头文件引用之后集中放置模块内部变量和 `static` 函数声明。
- `.c` 文件后面放具体函数实现，先写对外接口，再写内部函数。
- 仅供模块内部使用的函数统一加 `static`。
- 只有需要其他模块调用的函数才在 `.h` 文件中公开。

### 中文注释

- 新增或修改代码时，同步补充或更新中文注释。保留仍然准确的已有注释，修改范围限于本次涉及的代码。
- 每个新增或修改的函数定义前都要写中文 Doxygen 注释，包括静态函数和中断服务函数。以下格式仅用于函数头。

```c
/**
 * @brief 每 5 ms 调度一次当前状态，各状态自行处理正常切换。
 * @param[in,out] p 整机句柄，状态处理函数按需更新运行进度和下一状态。
 * @return 无。
 */
```

- 按 `@brief`、`@param`、`@return` 的顺序说明功能、参数和返回值。每个参数单独一行，按实际用途标注 `[in]`、`[out]` 或 `[in,out]`。无参数时省略 `@param`，无返回值时写 `@return 无。`。通过句柄、全局变量或寄存器读写数据时，简要说明主要读取和更新的内容。
- 函数内部在关键操作、重要判断和算法步骤处写简短注释。说明操作目的、判断依据或计算含义，必要时注明单位、时序或状态切换条件。
- 简单函数用一两句话说明即可，复杂函数按逻辑分段注释。避免逐行复述代码，也不要只写“处理数据”“判断条件”等空泛描述。

### 简洁的代码结构

- 不做无实际需求的防御性编程。按约定的输入和调用顺序直接实现主流程，减少嵌套和重复分支。
- 调用方或初始化流程已保证的条件，不在各层重复检查。避免多余的空指针判断、范围校验、默认值回退和异常兜底。
- 保留控制算法和硬件安全所需的限幅、启停联锁、故障关断及 Trip-Zone 保护。

## Testing Guidelines

No automated test framework or coverage target is present. At minimum, build without new compiler or linker diagnostics. For control, ADC, PWM, timer, or interrupt changes, load the `.out` file through CCS and document bench checks: target revision, input limits, observed PWM frequency/duty cycle, ADC readings, and trip-zone behavior. Begin testing with PWM output disabled and current-limited power.

For the three-stage conversion, verify each stage's waveform, polarity, dead time, startup and shutdown independently before combined operation; confirm fault shutdown covers every active PWM output. Existing Boost test claims do not establish LLC or Inverter validation. Documentation-only changes require a consistency and diff check, without a firmware build. Software protection calls (`SlowP()` and `ShortOff()`) are currently absent from the active scheduling path; do not describe them as enabled.

## Commit & Pull Request Guidelines

When commits are explicitly requested, use concise imperative messages, for example `Fix EPWM SOCB trigger selection`. Keep commits scoped to one behavior. After every code modification, provide one concise suggested Git commit message at the end of the reply without committing automatically. Pull requests should describe the control or peripheral impact, list changed modules, include build and hardware-test results, and call out modifications to linker, target, register, interrupt, ADC, or PWM configuration. Attach scope captures or CCS screenshots when waveform or timing behavior changes.
