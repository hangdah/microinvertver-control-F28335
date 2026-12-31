# Simulink 仿真建模指导规范（基于 MATLAB Function 1:1 复刻 F28335 控制工程）

本文档面向负责在用户基础 Simulink 主电路模型上进行控制搭建与联调的 Agent。目标是**不使用 Simulink / Simscape 自带的 PID Controller、PWM Generator、Stateflow、Discrete Filter 等现成控制模块**，全部采用**模块化的 MATLAB Function 模块**，通过显式多速率离散采样时间与 `persistent` 内部状态，严格按本仓库 TMS320F28335 实际工程架构复现从 **ADC 双排序器错峰采样 → 中断调度 → 状态机 → 环路/查表计算 → ePWM/SPWM 发波与死区/OST 封锁** 的完整数字控制链路。

> **对应 DSP 源码基准**：[power_app.c](APP/power_app.c)、[adc.c](APP/adc.c)、[adc_sample.c](APP/adc_sample.c)、[power_state.c](APP/power_state.c)、[dcdc_control.c](APP/dcdc_control.c)、[inverter_drive.c](APP/inverter_drive.c)、[dcdc_drive.c](APP/dcdc_drive.c)、[epwm.c](APP/epwm.c)、[epwm_tb.md](epwm_tb.md)。

---

## 1. 给执行 Agent 的硬性约束

1. **先读基础模型，再动手接线**：修改前必须先检查用户提供的 `.slx` 基础电路，确认：
   - 主电路使用的仿真库（Simscape Electrical Specialized Power Systems + `powergui`，或 Simscape Physical Network + `Solver Configuration`）；
   - **Boost 下管/上管、LLC 半桥下管/上管、逆变全桥 `HA/LA/HB/LB`** 对应的栅极输入端口，以及 **8 路传感器的正方向与单位（V、A）**。
   - 不得擅自修改用户主电路拓扑与元器件参数，除非用户明确要求。
2. **禁止大一统单脚本**：必须拆分为与 DSP 工程一一对应的 **8 个独立 MATLAB Function 模块**（可封装进 `Control_System` 子系统内并按功能分区排版），禁止把全部逻辑塞入单个 MATLAB Function。
3. **严禁忽略逆变 B 桥臂交叉引脚映射**：本工程实际硬件引脚为 **`ePWM3A = HA, ePWM3B = LA, ePWM4A = LB, ePWM4B = HB`**。调制器内部逻辑必须与 DSP 源码一致，外部连线必须严格对应主电路开关管。
4. **MATLAB 绘图规范**：若编写 `.m` 脚本对仿真结果绘图分析，图中的 `title`、`xlabel`、`ylabel`、`legend` 及其他图面文本**必须全部使用英文**（遵循仓库 `AGENTS.md` 规范）。
5. **严禁修改本仓库 C 固件**：仿真搭建只在用户的 Simulink 模型和配套 `.m` 脚本中进行，不改动 `APP/` 下的 DSP 源码。

---

## 2. 总体架构与多速率采样设计（8 个 MATLAB Function）

### 2.1 系统架构与模块映射

```mermaid
flowchart LR
    subgraph Plant["基础主电路（用户提供，Discrete Ts_sim）"]
        P_Boost["Boost 级"]
        P_LLC["LLC 级"]
        P_Inv["全桥逆变 + LCL"]
    end

    subgraph ADC["ADC 双排序器采样（50 kHz 错峰 10 us）"]
        S1["1. ADC_SEQ1_Sample\nTs=[20e-6, 0]"]
        S2["2. ADC_SEQ2_Sample\nTs=[20e-6, 10e-6]"]
    end

    subgraph CTRL["中断控制与整机调度"]
        SM["3. System_StateM\nTimer1 Ts=[5e-3, 0]"]
        DC["4. DCDC_Control\nSEQ1 Ts=[20e-6, 2e-6]"]
        INV["5. Inverter_Control\nSEQ2 Ts=[20e-6, 12e-6]"]
    end

    subgraph PWM["高频离散 ePWM 调制器（Ts_pwm = Ts_sim）"]
        E1["6. ePWM1_Boost_Mod\n150kHz / DT=0.2us"]
        E2["7. ePWM2_LLC_Mod\n600->300kHz / DT=0.1us"]
        E34["8. ePWM3_4_Inv_Mod\n50kHz 180deg / DT=0.3us"]
    end

    P_Boost -->|"V_in, I_in, V_75, I_L"| S1
    P_Inv -->|"V_400, V_out, I_L_inv, I_L_out"| S2

    S1 -->|"I_L_Inst"| DC
    S2 -->|"V_400_Inst"| DC

    SM -->|"Boost_OST, Boost_OpenDuty,\nDCDC_Enable, DCDC_VRef"| DC
    SM -->|"Boost_OST"| E1
    SM -->|"LLC_OST, LLC_TBPRD"| E2
    SM -->|"Inv_OST, Inv_AmpScale"| INV
    SM -->|"Inv_OST"| E34

    DC -->|"Boost_DutyCmd"| E1
    INV -->|"CMPA3, CMPA4, AQ_CSFA4, Inv_TripOST"| E34

    E1 -->|"1A(Low), 1B(High)"| P_Boost
    E2 -->|"2A(Low), 2B(High)"| P_LLC
    E34 -->|"3A(HA),3B(LA),4A(LB),4B(HB)"| P_Inv
```

### 2.2 各模块采样时间与偏移对照表

| # | MATLAB Function 模块名 | 对应 DSP 源码 | `UpdateMethod` | `SampleTime` | 时序说明 |
| :-: | :--- | :--- | :--- | :--- | :--- |
| 1 | `ADC_SEQ1_Sample` | `adc.c` + `adc_sample.c` (SEQ1) | `Discrete` | `[20e-6, 0]` | `0, 20, 40... μs`：对齐 ePWM1 波谷 |
| 2 | `ADC_SEQ2_Sample` | `adc.c` + `adc_sample.c` (SEQ2) | `Discrete` | `[20e-6, 10e-6]` | `10, 30, 50... μs`：对齐 ePWM3 峰值，与 SEQ1 错开 10 μs |
| 3 | `System_StateM` | `timer1.c` + `power_state.c` | `Discrete` | `[5e-3, 0]` | `0, 5, 10... ms`：5 ms 节拍整机五态调度 |
| 4 | `DCDC_Control` | `adc.c` (SEQ1 step2~3) + `dcdc_control.c` | `Discrete` | `[20e-6, 2e-6]` | `2, 22, 42... μs`：模拟 ~2 μs ADC+ISR 延迟，消除与 ePWM1 零点的代数环与竞争 |
| 5 | `Inverter_Control` | `adc.c` (SEQ2 step2) + `inverter_drive.c` | `Discrete` | `[20e-6, 12e-6]` | `12, 32, 52... μs`：模拟 ~2 μs ADC+ISR 延迟，写入值在 ePWM3 下个零点（`20 μs`）和 ePWM4 下个零点（`30 μs`）生效 |
| 6 | `ePWM1_Boost_Mod` | `epwm.c` (`EPWM1_Init`) + `dcdc_drive.c` | `Discrete` | `Ts_pwm` | 150 kHz 离散增减计数器 + 零点影子装载 + 零占空比特判 + 0.2 μs 死区 |
| 7 | `ePWM2_LLC_Mod` | `epwm.c` (`EPWM2_Init`) + `dcdc_drive.c` | `Discrete` | `Ts_pwm` | 600→300 kHz 可变周期离散增减计数器 + 零点装载 `TBPRD` + 0.1 μs 死区 |
| 8 | `ePWM3_4_Inv_Mod` | `inverter_drive.c` (`Inverter_EPWM3/4_Init`) | `Discrete` | `Ts_pwm` | 50 kHz 双臂反相 180° 离散增减计数器 + 各自零点影子装载 + 0.3 μs 死区 |

---

## 3. Simulink 求解器、步长选型与防坑要点

### 3.1 为什么推荐 Discrete Fixed-Step 模式（而非 Variable-Step）
与 PLECS C-Script 支持变步长 `NextSampleHit` 不同，Simulink 的 **MATLAB Function 模块不支持变离散采样时间**。若在连续变步长下用 MATLAB Function 输出高频开关波，极易出现漏检过零或步长剧烈震荡。因此推荐：
- **Solver Type**：`Fixed-step`，**Solver**：`discrete (no continuous states)`（若主电路使用 `powergui`，设为 **Discrete**，采样时间 `Ts_sim`；若使用 Simscape Physical Network，在 `Solver Configuration` 中启用 **Use local solver**，选 `Backward Euler` 或 `Trapezoidal`，步长 `Ts_sim`）。
- **步长 `Ts_sim` 与 `Ts_pwm` 选型**（要求 `Ts_pwm = Ts_sim`，且能整除 `2e-6`、死区 `0.1e-6`）：
  - **推荐默认（精度与速度平衡）**：`Ts_sim = Ts_pwm = 50e-9`（50 ns）。此时 `DT_LLC = 0.1 μs = 2 步`，`DT_BOOST = 0.2 μs = 4 步`，`DT_INV = 0.3 μs = 6 步`，`2 μs = 40 步`，`20 μs = 400 步`。
  - **高分辨精调模式**（分析 600 kHz LLC 软启动精确频点或高频死区波形时）：`Ts_sim = Ts_pwm = 20e-9`（20 ns）或 `10e-9`（10 ns）。
  - **仿真提速**：仿真总时长较长时，务必在 `init_params.m` 中开启 `SIM_FAST_STARTUP = 1`（将软启动总时间由 4.0 s 压缩到约 0.15 s），并在 Simulink 中切换为 **Accelerator** 模式。

### 3.2 设置 MATLAB Function 显式采样时间的方法
每个 MATLAB Function 模块都必须配置独立离散采样时间，可用两种方式之一：
1. **GUI（Property Inspector）**：选中 MATLAB Function 模块 → 打开 **Property Inspector** → 将 `Update method` 改为 **`Discrete`** → 在 `Sample time` 中填入 `[20e-6, 10e-6]` 等对应值。
2. **MATLAB 脚本批量配置**（推荐，便于 Agent 自动化搭建）：
   ```matlab
   cfg = get_param([model '/Control_System/ADC_SEQ2_Sample'], 'MATLABFunctionConfiguration');
   cfg.UpdateMethod = 'Discrete';
   cfg.SampleTime   = '[20e-6, 10e-6]';
   ```

### 3.3 多速率连线与代码生成防错规范
1. **多速率数据传递**：在 Simulink Configuration Parameters → **Solver** 中确认允许 **SingleTasking**（`Treat each discrete rate as a separate task` **取消勾选**）。在单任务固定步长模式下，不同周期/偏移的离散 MATLAB Function 模块（如 `5 ms`、`20 μs`、`50 ns`）之间可直接连线，无需手动插入大量 Rate Transition 模块；若模型开启了多任务，则在跨速率边界插入 `Rate Transition`（关闭 Ensure data integrity / deterministic data transfer 产生的额外延迟警告，或统一改为单任务）。
2. **Simulink Bus vs 参数传入**：建议通过 **Model Workspace / Base Workspace 结构体参数**（将每个 MATLAB Function 的参数端口设置为 `Parameter` Scope，对应 `init_params.m` 中的 `P` 结构体或独立标量参数），避免在 8 个函数里复制粘贴常量。
3. **`persistent` 状态初始化**：MATLAB Function 中所有 `persistent` 变量在首次调用时为 `[]`，必须用 `if isempty(x)` 显式赋初值且保持标量/固定尺寸 `double` 类型（符合 Simulink Coder / MATLAB Function 静态类型检查要求）。
4. **避免代数环**：三个 PWM 调制器模块内部先基于上一拍锁存的 `outA/outB` 输出（或在 `ZRO` 处采入新指令、与 `DCDC_Control` / `Inverter_Control` 错开 2 μs），与主电路之间天然存在至少 1 步延迟，不会出现代数环。

---

## 4. 集中参数初始化脚本（`init_params.m`）

在模型 `PreLoadFcn` / `InitFcn` 回调中运行 `init_params.m`：

```matlab
%% init_params.m - TMS320F28335 Boost + LLC + Inverter 仿真参数（与 DSP 源码对齐）
clear P;

% 1. 仿真与时钟步长
P.Ts_sim = 50e-9;                 % 主电路与 PWM 离散步长 (50 ns; 精细核对可改 20e-9)
P.Ts_pwm = P.Ts_sim;
P.F_CPU  = 150e6;

% 2. ePWM1 (Boost)
P.F_BOOST         = 150e3;
P.TBPRD_BOOST     = round(P.F_CPU / (2 * P.F_BOOST));   % 500
P.DT_BOOST        = 0.2e-6;
P.DUTY_BOOST_OPEN = 0.24;

% 3. ePWM2 (LLC)
P.F_LLC            = 300e3;
P.TBPRD_LLC_TARGET = round(P.F_CPU / (2 * P.F_LLC));    % 250
P.TBPRD_LLC_START  = floor(P.TBPRD_LLC_TARGET / 2) + mod(P.TBPRD_LLC_TARGET, 2); % 125
P.DT_LLC           = 0.1e-6;

% 4. ePWM3/4 (Inverter)
P.F_INV        = 50e3;
P.TBPRD_INV    = round(P.F_CPU / (2 * P.F_INV));        % 1500
P.SINE_PTS     = 1000;
P.INV_MOD_IDX  = 0.78;
P.INV_MOD_MODE = 1;               % 0=UNIPOLAR, 1=UNIPOLAR_DOUBLE_FREQ (默认)
P.INV_MOD_MAX  = 0.95;
P.INV_DUTY_MIN = 0.05;
P.INV_DUTY_MAX = 0.95;
P.DT_INV3      = 0.3e-6;
P.DT_INV4      = 0.3e-6;

% 5. ADC 双排序器参数
P.ADC_VREF      = 3.0;
P.ADC_MAX_CODE  = 4095.0;
P.ADC_IIR_ALPHA = 0.001;
P.SIM_IDEAL_ADC = 1;              % 1=物理量直通(保留IIR滤波); 0=12位量化+Gain/Offset
P.ADC_GAIN      = ones(1, 8);
P.ADC_OFFSET    = zeros(1, 8);

% 6. DC-DC 闭环占位参数（与 dcdc_control.c 一致）
P.DCDC_CTRL_MODE   = 0;           % 0=DUAL_LOOP(双闭环, 默认); 1=CURRENT_LOOP(单 Boost 电流环)
P.F_SEQ1           = 50e3;
P.DCDC_VLOOP_DIV   = 10;          % 5 kHz 外环
P.DCDC_V_KP        = 0.05;
P.DCDC_V_KI        = 1.0;
P.DCDC_I_KP        = 0.01;
P.DCDC_I_KI        = 20.0;
P.DCDC_VREF_TARGET = 400.0;
P.DCDC_IREF_TARGET = 1.0;         % 单电流环稳态目标电流 (A)
P.DCDC_IREF_MAX    = 3.0;
P.DCDC_IREF_MIN    = 0.0;
P.DCDC_DUTY_MAX    = 0.70;
P.DCDC_DUTY_MIN    = 0.05;

% 7. 整机状态机参数（每拍 5 ms）
P.SM_RISE_MODE     = 0;           % 0=OPEN_LOOP, 1=CLOSED_LOOP(预留), 2=DIRECT
P.SIM_FAST_STARTUP = 1;           % 1=快速验证(~0.15s); 0=1:1 真实 4.0s 启机
if P.SIM_FAST_STARTUP == 1
    P.SM_WAIT_TICKS = 2;          % 10 ms
    P.SM_RAMP_TICKS = [10, 6, 10];
else
    P.SM_WAIT_TICKS = 300;        % 1.5 s
    P.SM_RAMP_TICKS = [200, 100, 200];
end
```

---

## 5. 各 MATLAB Function 模块接口与参考实现

### 模块 1：`ADC_SEQ1_Sample`（`SampleTime = [20e-6, 0]`）
- **输入**：`V_in, I_in, V_75, I_L`（主电路传感器物理量）+ 参数 `P`
- **输出**：`V_in_Inst, I_in_Inst, V_75_Inst, I_L_Inst, V_in_Filt, I_in_Filt, V_75_Filt, I_L_Filt`
- **核心代码**（对应 `ADCSample_ProcessSeq1()`）：
```matlab
function [V_in_Inst, I_in_Inst, V_75_Inst, I_L_Inst, ...
          V_in_Filt, I_in_Filt, V_75_Filt, I_L_Filt] = ADC_SEQ1_Sample(V_in, I_in, V_75, I_L, P)
persistent filt_state
if isempty(filt_state)
    filt_state = zeros(1, 4);
end

raw_in = [V_in, I_in, V_75, I_L];
inst   = zeros(1, 4);
filt   = zeros(1, 4);

for k = 1:4
    if P.SIM_IDEAL_ADC == 1
        inst(k)       = raw_in(k);
        filt_state(k) = filt_state(k) + P.ADC_IIR_ALPHA * (inst(k) - filt_state(k));
        filt(k)       = filt_state(k);
    else
        g = P.ADC_GAIN(k);
        o = P.ADC_OFFSET(k);
        v_pin = min(max((raw_in(k) - o) / g, 0.0), P.ADC_VREF);
        code  = floor(v_pin / P.ADC_VREF * P.ADC_MAX_CODE + 0.5);
        v_q   = code * (P.ADC_VREF / P.ADC_MAX_CODE);
        inst(k)       = g * v_q + o;
        filt_state(k) = filt_state(k) + P.ADC_IIR_ALPHA * (v_q - filt_state(k));
        filt(k)       = g * filt_state(k) + o;
    end
end

V_in_Inst = inst(1); I_in_Inst = inst(2); V_75_Inst = inst(3); I_L_Inst = inst(4);
V_in_Filt = filt(1); I_in_Filt = filt(2); V_75_Filt = filt(3); I_L_Filt = filt(4);
end
```

---

### 模块 2：`ADC_SEQ2_Sample`（`SampleTime = [20e-6, 10e-6]`）
- **输入**：`V_400, V_out, I_L_inv, I_L_out` + 参数 `P`
- **输出**：`V_400_Inst, V_out_Inst, I_L_inv_Inst, I_L_out_Inst, V_400_Filt, V_out_Filt, I_L_inv_Filt, I_L_out_Filt, i_C_Inst`
- **核心代码**：与模块 1 完全相同，索引 `P.ADC_GAIN(5:8)` / `P.ADC_OFFSET(5:8)`，额外计算 `i_C_Inst = I_L_inv_Inst - I_L_out_Inst`（对应 Pair 3 同步锁存求 LCL 电容电流）。

---

### 模块 3：`System_StateM`（`SampleTime = [5e-3, 0]`）
- **输入**：`RunEnable, Boost_Trip, LLC_Trip, Inv_Trip, V_400_Filt` + 参数 `P`
- **输出**：`StateM, RiseStep, Boost_OST, LLC_OST, Inv_OST, Boost_OpenDuty, LLC_TBPRD, Inv_AmpScale, DCDC_Enable, DCDC_VRef`
- **核心逻辑**（与 [power_state.c](APP/power_state.c) 逐分支一致）：
  - 用 `persistent` 保存 `stateM (0=INIT, 1=WAIT, 2=RISE, 3=RUN, 4=ERR)`、`riseStep (0=BOOST, 1=LLC, 2=INV)`、`waitTicks`、`stepTicks`、`ref (1x3)`、`boostRun/llcRun/invRun`、`boostOpenDuty`、`llcTbprd`、`invAmpScale`、`dcdcEn`、`dcdcVref`。
  - 每拍先检查已启动级的 `Trip` 标志，若任一跳闸则撤销本次运行许可（强制 `RunEnable_eff = 0`）。
  - `StateMDisableAll` 内部子函数顺序：先置 `dcdcEn = 0`，再置 `boostRun = llcRun = invRun = 0`（三路 `OST = 1`），预置 `boostOpenDuty = 0`、`llcTbprd = P.TBPRD_LLC_START`、`invAmpScale = 0`、`ref = [0, 0, 0]`，返回 `WAIT`。
  - `RISE_OPEN_LOOP (0)`：依次执行 Boost 零占空比解封 + 斜坡至 `P.DUTY_BOOST_OPEN` → LLC 倍频解封 + 周期 `TBPRD_LLC_START → TBPRD_LLC_TARGET` → 逆变零幅值解封 + `Inv_AmpScale` 斜坡 `0 → 1` → `RUN`。全程 `dcdcEn = 0`。
  - `RISE_CLOSED_LOOP (1)`：与当前 DSP 一致 —— 当 `P.DCDC_CTRL_MODE == 1`（单 Boost 电流环）时，首拍仅解封 Boost 并置 `dcdcEn = 1`，按 `P.SM_RAMP_TICKS(1)` 线性斜坡 `dcdcIRef` 至 `P.DCDC_IREF_TARGET` 后进入 `RUN`（LLC 与逆变保持封锁）；当 `P.DCDC_CTRL_MODE == 0`（双闭环）时保持预留停在 `RISE`。
  - `RISE_DIRECT (2)`：首拍预置目标值，次拍同时解封三路并设 `invAmpScale = 1` 进入 `RUN`。

---

### 模块 4：`DCDC_Control`（`SampleTime = [20e-6, 2e-6]`）
- **输入**：`I_L_Inst, V_400_Inst, DCDC_Enable, DCDC_VRef, DCDC_IRef_Cmd, Boost_OpenDuty` + 参数 `P`
- **输出**：`Boost_DutyCmd, IRef, VBus_Avg, Duty_Closed`
- **核心代码**（严格对齐 [dcdc_control.c](../APP/dcdc_control.c)，支持双闭环与单 Boost 电感电流环）：
```matlab
function [Boost_DutyCmd, IRef, VBus_Avg, Duty_Closed] = DCDC_Control( ...
    I_L_Inst, V_400_Inst, DCDC_Enable, DCDC_VRef, DCDC_IRef_Cmd, Boost_OpenDuty, P)
persistent prevEn vInt iInt vCnt vSum vBusAvg iRef dutyClosed
if isempty(prevEn)
    prevEn     = 0;
    vInt       = 0.0;
    iInt       = 0.0;
    vCnt       = 0;
    vSum       = 0.0;
    vBusAvg    = 0.0;
    iRef       = 0.0;
    dutyClosed = 0.0;
end

vLoopFs = P.F_SEQ1 / P.DCDC_VLOOP_DIV;
vKiTs   = P.DCDC_V_KI / vLoopFs;
iKiTs   = P.DCDC_I_KI / P.F_SEQ1;

if DCDC_Enable < 0.5
    prevEn        = 0;
    Boost_DutyCmd = Boost_OpenDuty;   % 开环/直接启动期间透传状态机给定
    IRef          = iRef;
    VBus_Avg      = vBusAvg;
    Duty_Closed   = Boost_OpenDuty;
    return;
end

% 上升沿无扰切换：按模式预置积分器与电流给定（对应 DCDCControl_Enable）
if prevEn == 0
    iInt       = min(max(Boost_OpenDuty, P.DCDC_DUTY_MIN), P.DCDC_DUTY_MAX);
    if P.DCDC_CTRL_MODE == 0
        vInt   = min(max(I_L_Inst, P.DCDC_IREF_MIN), P.DCDC_IREF_MAX);
        iRef   = vInt;
    else
        vInt   = 0.0;
        iRef   = min(max(I_L_Inst, P.DCDC_IREF_MIN), P.DCDC_IREF_MAX);
    end
    vCnt       = 0;
    vSum       = 0.0;
    vBusAvg    = V_400_Inst;
    dutyClosed = iInt;
    prevEn     = 1;
end

if P.DCDC_CTRL_MODE == 0
    % 双闭环：外环 10 分频累加平均（5 kHz）
    vSum = vSum + V_400_Inst;
    vCnt = vCnt + 1;
    if vCnt >= P.DCDC_VLOOP_DIV
        vCnt    = 0;
        vBusAvg = vSum / P.DCDC_VLOOP_DIV;
        vSum    = 0.0;
        [iRef, vInt] = dcdc_pi_calculate(vInt, DCDC_VRef - vBusAvg, ...
            P.DCDC_V_KP, vKiTs, P.DCDC_IREF_MIN, P.DCDC_IREF_MAX);
    end
else
    % 单 Boost 电感电流环：旁路电压外环，直接限幅跟踪在线电流给定
    vBusAvg = V_400_Inst;
    iRef    = min(max(DCDC_IRef_Cmd, P.DCDC_IREF_MIN), P.DCDC_IREF_MAX);
end

% 电流内环每拍执行（50 kHz）
[dutyClosed, iInt] = dcdc_pi_calculate(iInt, iRef - I_L_Inst, ...
    P.DCDC_I_KP, iKiTs, P.DCDC_DUTY_MIN, P.DCDC_DUTY_MAX);

Boost_DutyCmd = dutyClosed;
IRef          = iRef;
VBus_Avg      = vBusAvg;
Duty_Closed   = dutyClosed;
end

function [out, nextInt] = dcdc_pi_calculate(currInt, err, kp, kiTs, outMin, outMax)
candInt = currInt + kiTs * err;
out     = kp * err + candInt;
nextInt = currInt;
if out > outMax
    out = outMax;
    if err < 0.0
        nextInt = candInt;
    end
elseif out < outMin
    out = outMin;
    if err > 0.0
        nextInt = candInt;
    end
else
    nextInt = candInt;
end
end
```

---

### 模块 5：`Inverter_Control`（`SampleTime = [20e-6, 12e-6]`）
- **输入**：`Inv_OST, Inv_AmpScale, Inv_HW_Trip` + 参数 `P`
- **输出**：`CMPA3, CMPA4, AQ_CSFA4, Inv_TripOut`
- **核心代码**（严格对齐 [inverter_drive.c](APP/inverter_drive.c#L341-L462)）：
  - `persistent sineTable idx`：首次运行时生成 `1000` 点正弦表（`rad = 2*3.14159*(0:P.SINE_PTS-1)/P.SINE_PTS`；模式 0 为 `M*sin(rad)`，模式 1 为 `0.5 + 0.5*M*sin(rad)`）。
  - 若 `Inv_OST > 0.5 || Inv_HW_Trip > 0.5`：重置 `idx = 0`，输出零幅值比较值（模式 0：`CMPA3=0, CMPA4=P.TBPRD_INV+1, AQ_CSFA4=2`；模式 1：`CMPA3=floor(0.5*P.TBPRD_INV), CMPA4=CMPA3, AQ_CSFA4=0`）。
  - 正常运行时：取 `sineTable(idx + 1)`，按 `P.INV_MOD_MODE` 和 `Inv_AmpScale` 限幅计算 `CMPA3, CMPA4, AQ_CSFA4`（使用 `floor(...)` 匹配 C 语言 `(Uint16)` 截断），最后 `idx = mod(idx + 1, P.SINE_PTS)`。

---

### 模块 6：`ePWM1_Boost_Mod`（`SampleTime = Ts_pwm`）
- **输入**：`Boost_DutyCmd, Boost_OST` + 参数 `P`
- **输出**：`PWM1A_Low, PWM1B_High`
- **离散计数器 + 死区实现原理**（严格对齐 `EPWM1_Init` + `EPWMDrive_ApplyDuty`）：
  - `dt_ticks = P.F_CPU * P.Ts_pwm`（例如 `50 ns` 时每步推进 `7.5` 个 `TBCLK` 计数，用连续浮点相位 `ctr ∈ [0, TBPRD]` 和方向 `dir ∈ {+1, -1}` 精确模拟增减计数，**避免 `TBPRD` 取整带来的频率误差**！）。
  - **零点检测（`ctr` 向下折返穿过 `0`）**：装载影子 `cmp_active = floor(min(max(Boost_DutyCmd, 0), 1) * P.TBPRD_BOOST + 0.5)`，并同步更新零占空比强制标志 `csfa_active = (cmp_active == 0)`。
  - **AQ 生成 `a_raw`**：
    - 若 `csfa_active == 1`：`a_raw = 0`。
    - 否则：`a_raw = double(ctr < cmp_active)`（等价于增减计数下 `CAU = CLEAR, CAD = SET`）。
  - **离散高有效互补死区（`DB_ACTV_HIC`）**：用两个计时器 `dtCntA, dtCntB`（单位：秒，步进 `P.Ts_pwm`）：
    - 当 `a_raw == 1`：`outB = 0; dtCntB = 0;` 若 `dtCntA >= P.DT_BOOST - 1e-12` 则 `outA = 1`，否则 `outA = 0; dtCntA = dtCntA + P.Ts_pwm`。
    - 当 `a_raw == 0`：`outA = 0; dtCntA = 0;` 若 `dtCntB >= P.DT_BOOST - 1e-12` 则 `outB = 1`，否则 `outB = 0; dtCntB = dtCntB + P.Ts_pwm`。
  - **OST 覆盖**：若 `Boost_OST > 0.5`，输出强制 `PWM1A_Low = 0; PWM1B_High = 0;`（计数器 `ctr` 继续运行）。

---

### 模块 7：`ePWM2_LLC_Mod`（`SampleTime = Ts_pwm`）
- **输入**：`LLC_TBPRD, LLC_OST` + 参数 `P`
- **输出**：`PWM2A_Low, PWM2B_High`
- **核心逻辑**（严格对齐 `EPWM2_Init` + `EPWM2_SetPeriod`）：
  - 维护 `persistent ctr dir tbprd_active dtCntA dtCntB`：初始 `ctr = 0, dir = +1, tbprd_active = P.TBPRD_LLC_START`。
  - 每步推进 `ctr = ctr + dir * (P.F_CPU * P.Ts_pwm)`：
    - 触顶 `ctr >= tbprd_active`：折返 `ctr = 2*tbprd_active - ctr`，`dir = -1`（对应 `PRD = CLEAR`）。
    - 触底 `ctr <= 0`：折返 `ctr = -ctr`，`dir = +1`，**仅在此处装载新周期** `tbprd_active = max(floor(LLC_TBPRD + 0.5), 10)`（对应 `PRDLD = TB_SHADOW` 与 `ZRO = SET`）。
  - `a_raw = double(dir > 0)`（上数恒高、下数恒低，死区前严格 50%，不依赖比较器）。
  - 经 `DT_LLC = 0.1 μs` 死区计时器和 `LLC_OST` 覆盖后输出 `PWM2A_Low, PWM2B_High`。

---

### 模块 8：`ePWM3_4_Inv_Mod`（`SampleTime = Ts_pwm`）
- **输入**：`CMPA3, CMPA4, AQ_CSFA4, Inv_OST` + 参数 `P`
- **输出**：`PWM3A_HA, PWM3B_LA, PWM4A_LB, PWM4B_HB`（**务必按名称连到主电路对应管子！**）
- **核心相位与影子装载逻辑**（严格对齐 `Inverter_EPWM3_Init` + `Inverter_EPWM4_Init`）：
  - **两路独立计数器的初始相位**：
    - `ePWM3`：`ctr3 = 0.0, dir3 = +1`（零点位于 `0, 20, 40... μs`）。
    - `ePWM4`：`ctr4 = P.TBPRD_INV, dir4 = -1`（零点位于 `10, 30, 50... μs`，精确 180° 反相！）。
  - **各自零点影子装载**：
    - `ctr3` 触底折返时装载 `cmp3_active = CMPA3`。
    - `ctr4` 触底折返时装载 `cmp4_active = CMPA4` 和 `csfa4_active = AQ_CSFA4`。
  - **AQ 逻辑**：
    - `a_raw3 = double(ctr3 < cmp3_active)`。
    - 对 ePWM4：若 `csfa4_active == 2` 则 `a_raw4 = 1`；若 `csfa4_active == 1` 则 `a_raw4 = 0`；否则 `a_raw4 = double(ctr4 < cmp4_active)`。
  - 各自经 `DT_INV3` / `DT_INV4`（`0.3 μs`）高有效互补死区与 `Inv_OST` 强制全低后输出四路栅极信号。

---

## 6. 仿真验证与验收清单（执行 Agent 交付前必检）

1. **模型静态检查**：执行 `Update Diagram (Ctrl+D)`，确认无代数环警告、无采样时间不兼容报错、所有 MATLAB Function 代码生成编译通过。
2. **时基、死区与相位核对**（建议用英文标签的 MATLAB 绘图脚本导出局部放大波形核对）：
   - `ePWM1`：`150 kHz` 开关周期、`0.2 μs` 双沿互补死区、零占空比时 `1A=0, 1B=1`。
   - `ePWM2`：启机初段 `600 kHz` 平滑降频至 `300 kHz`、`0.1 μs` 死区、50% 占空比且无半波截断。
   - `ePWM3/4`：载波精确反相 180°（10 μs）、`0.3 μs` 死区；倍频模式下全桥差模电压 $v_{AB}$ 等效开关频率为 **`100 kHz`**，经 LCL 输出 `50 Hz` 正弦波；`ePWM4A=LB, ePWM4B=HB` 极性正确。
3. **ADC 双序列错峰核对**：确认 `ADC_SEQ1_Sample` 与 `ADC_SEQ2_Sample` 的采样点精确相差 `10 μs`（分别位于 `ePWM1` 波谷和 `ePWM3` 波峰）。
4. **状态机与停机联锁验证**：
   - `P.SM_RISE_MODE = 0`（开环软启动）和 `2`（直接启动）均能顺利进入 `RUN(3)`，且全程 `DCDC_Enable = 0`。
   - 运行中途撤掉 `RunEnable` 或触发任意 `Trip`：立即清除 `DCDC_Enable`、封锁 8 路栅极输出为 `0` 并退回 `WAIT(1)`。
5. **DC-DC 双闭环验证**：在 LLC 建立 `V_400` 后置 `DCDC_Enable = 1`，验证无扰切入、`VBus_Avg` 每 `200 μs` 更新一次、`Duty_Closed` 每 `20 μs` 更新一次、母线跟踪 `DCDC_VRef`（占位 PI 参数需结合用户主电路实际参数整定）。
