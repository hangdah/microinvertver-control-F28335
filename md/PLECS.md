# PLECS 仿真建模指导规范（基于 C-Script 1:1 复刻 F28335 控制工程）

本文档面向负责在用户基础 PLECS 主电路模型上进行控制搭建与联调的 Agent。目标是**不使用 PLECS 自带的 PWM Generator、PI Controller、State Machine、Discrete Filter 等现成控制模块**，全部采用**模块化的 C-Script 模块**，严格按本仓库 TMS320F28335 实际工程架构复现从 **ADC 双排序器错峰采样 → 中断调度 → 状态机 → 环路/查表计算 → ePWM/SPWM 发波与死区/OST 封锁** 的完整数字控制链路。

> **对应 DSP 源码基准**：[power_app.c](APP/power_app.c)、[adc.c](APP/adc.c)、[adc_sample.c](APP/adc_sample.c)、[power_state.c](APP/power_state.c)、[dcdc_control.c](APP/dcdc_control.c)、[inverter_drive.c](APP/inverter_drive.c)、[dcdc_drive.c](APP/dcdc_drive.c)、[epwm.c](APP/epwm.c)、[epwm_tb.md](epwm_tb.md)。

---

## 1. 给执行 Agent 的硬性约束

1. **先读基础模型，再动手接线**：修改前必须先检查用户提供的 `.plecs` 基础电路，确认主电路中 **Boost 下管/上管、LLC 半桥下管/上管、逆变全桥 `HA/LA/HB/LB`** 对应的开关管驱动端口，以及 **8 路电压/电流传感器的正方向与单位（V、A）**。不得凭空修改主电路元器件参数（电感、电容、变压器变比、负载等），除非用户明确要求。
2. **禁止大一统单脚本**：不得把采样、状态机、控制环和四路 PWM 全部塞进一个 C-Script；必须按第 2 节拆分为 **8 个独立 C-Script 模块**，与实际 DSP 源文件一一对应。
3. **禁止使用固定超小步长硬算 PWM**：在 PLECS 变步长求解器下，**严禁**用 `Sample time = 10e-9` 这类定步长 C-Script 生成 150~600 kHz PWM。3 个 PWM 调制器 C-Script 必须使用 **事件驱动变采样时间（`Sample time = -2` + `NextSampleHit`）**，由解析公式精确预约下一次比较翻转、死区结束或零点/峰值时刻。
4. **严禁忽略逆变 B 桥臂交叉引脚映射**：本工程实际硬件引脚为 **`ePWM3A = HA, ePWM3B = LA, ePWM4A = LB, ePWM4B = HB`**（B 桥臂 A/B 通道对调）。C-Script 内部必须严格保持与 DSP 相同的逻辑，并确保输出连线与主电路开关管严格对应。
5. **严禁修改本仓库 C 固件**：仿真建模只在用户指定的 PLECS 模型及相关仿真脚本中进行，不改动 `APP/` 下的 DSP 源码。

---

## 2. 总体架构与模块划分（8 个 C-Script）

### 2.1 系统信号流与时序架构

```mermaid
flowchart LR
    subgraph Plant["基础主电路（用户提供）"]
        P_Boost["Boost 级"]
        P_LLC["LLC 级"]
        P_Inv["全桥逆变 + LCL"]
    end

    subgraph ADC["ADC 双排序器采样（50 kHz 错峰 10 us）"]
        S1["1. ADC_SEQ1_Sample\nTs=[20us, 0]"]
        S2["2. ADC_SEQ2_Sample\nTs=[20us, 10us]"]
    end

    subgraph CTRL["中断控制与整机调度"]
        SM["3. System_StateM\nTimer1 Ts=[5ms, 0]"]
        DC["4. DCDC_Control\nSEQ1 Ts=[20us, 2us]"]
        INV["5. Inverter_Control\nSEQ2 Ts=[20us, 12us]"]
    end

    subgraph PWM["事件驱动 ePWM 调制器（Sample time = -2）"]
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

### 2.2 精确时序对齐设计（消除代数环并 1:1 复现 DSP 延迟）

实际 F28335 工程中，SEQ1 在 `ePWM1` 每第 3 次零点（`t = 0, 20, 40... μs`）启动转换，约 1.9 μs 后进入 `ADC_SEQ1_IRQn()` 写影子寄存器；SEQ2 在 `ePWM3` 峰值（即 `ePWM4` 零点，`t = 10, 30, 50... μs`）启动转换，约 1.9 μs 后进入 `ADC_SEQ2_IRQn()` 写影子寄存器。

利用 PLECS 离散采样时间的 `[Period, Offset]` 精确复现该机制：

| # | C-Script 模块名 | 对应 DSP 源码 | PLECS `Sample time` | 执行时刻与物理含义 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `ADC_SEQ1_Sample` | `adc.c` + `adc_sample.c` (SEQ1) | `[20e-6, 0]` | `0, 20, 40... μs`：严格对齐 ePWM1 波谷（平均电感电流点） |
| 2 | `ADC_SEQ2_Sample` | `adc.c` + `adc_sample.c` (SEQ2) | `[20e-6, 10e-6]` | `10, 30, 50... μs`：严格对齐 ePWM3 峰值，与 SEQ1 错峰 10 μs |
| 3 | `System_StateM` | `timer1.c` + `power_state.c` | `[5e-3, 0]` | `0, 5, 10... ms`：5 ms 节拍整机五态调度 |
| 4 | `DCDC_Control` | `adc.c` (SEQ1 step2~3) + `dcdc_control.c` | `[20e-6, 2e-6]` | `2, 22, 42... μs`：模拟 ~2 μs ADC+ISR 延迟；写入值在 ePWM1 下个零点（`6.67, 26.67... μs`）生效，零代数环 |
| 5 | `Inverter_Control` | `adc.c` (SEQ2 step2) + `inverter_drive.c` | `[20e-6, 12e-6]` | `12, 32, 52... μs`：模拟 ~2 μs ADC+ISR 延迟；写入值在 ePWM3 下个零点（`20 μs`）和 ePWM4 下个零点（`30 μs`）生效，精确复现半周期错相装载 |
| 6 | `ePWM1_Boost_Mod` | `epwm.c` (`EPWM1_Init`) + `dcdc_drive.c` | `-2`（变步长事件） | 150 kHz 三角载波，`TBPRD=500`，`DT=0.2 μs`，零点装载影子与零占空比强制 |
| 7 | `ePWM2_LLC_Mod` | `epwm.c` (`EPWM2_Init`) + `dcdc_drive.c` | `-2`（变步长事件） | 600→300 kHz 变频三角载波，`TBPRD=125→250`，`DT=0.1 μs`，零点装载新周期，恒 50% |
| 8 | `ePWM3_4_Inv_Mod` | `inverter_drive.c` (`Inverter_EPWM3/4_Init`) | `-2`（变步长事件） | 50 kHz 反相 180° 双三角载波，`TBPRD=1500`，`DT=0.3 μs`，两臂各自在自身零点装载 |

> **关键数学性质**：`5 ms`（状态机周期）恰好是 `ePWM1`（`20/3 μs × 750`）、稳态 `ePWM2`（`10/3 μs × 1500`）和 `ePWM3/4`（`20 μs × 250`）的精确整数倍，因此状态机发出的 OST 封锁或解封在 `Sample time = -2` 调制器上能于当拍零点无延迟响应。

---

## 3. PLECS 全局参数与求解器配置

### 3.1 Simulation Parameters → Solver 推荐配置
- **Solver**：`DOPRI`（或刚性开关电路选 `RADAU` / `BDF`）
- **Max step size**：`1e-6`（1 μs，供连续电路波形光滑，开关边沿由 C-Script `NextSampleHit` 精确强制命中，无需设极小步长）
- **Relative tolerance**：`1e-4`
- **Refine factor**：`1`

### 3.2 Simulation Parameters → Initialization Commands（集中参数脚本）
在 PLECS 模型的 Initialization Commands 中集中定义所有参数，各 C-Script 通过 `Parameters` 框引用，禁止在多个 C-Script 里硬编码魔数：

```matlab
% ===== 1. DSP 时钟与功率级参数 =====
F_CPU       = 150e6;
F_BOOST     = 150e3;   TBPRD_BOOST = round(F_CPU / (2 * F_BOOST));  % 500
DT_BOOST    = 0.2e-6;  DUTY_BOOST_OPEN = 0.24;

F_LLC       = 300e3;   TBPRD_LLC_TARGET = round(F_CPU / (2 * F_LLC)); % 250
TBPRD_LLC_START = floor(TBPRD_LLC_TARGET / 2) + mod(TBPRD_LLC_TARGET, 2); % 125 (600 kHz)
DT_LLC      = 0.1e-6;

F_INV       = 50e3;    TBPRD_INV = round(F_CPU / (2 * F_INV));      % 1500
F_SINE      = 50.0;    SINE_PTS  = 1000;
INV_MOD_IDX = 0.78;    DT_INV3   = 0.3e-6;  DT_INV4 = 0.3e-6;
INV_MOD_MODE = 1;      % 0=UNIPOLAR, 1=UNIPOLAR_DOUBLE_FREQ (默认)
INV_MOD_MAX = 0.95;    INV_DUTY_MIN = 0.05; INV_DUTY_MAX = 0.95;

% ===== 2. ADC 参数 =====
ADC_VREF    = 3.0;     ADC_MAX_CODE = 4095.0;  ADC_IIR_ALPHA = 0.001;
SIM_IDEAL_ADC = 1;     % 1=直通物理量(仅仿真IIR滤波); 0=开启12位量化+Gain/Offset
% 若 SIM_IDEAL_ADC=0，需按传感器电路填入每路 Gain/Offset（物理量 = Gain*Vpin + Offset）
ADC_GAIN   = [1, 1, 1, 1, 1, 1, 1, 1];
ADC_OFFSET = [0, 0, 0, 0, 0, 0, 0, 0];

% ===== 3. DC-DC 闭环占位参数（与 dcdc_control.c 一致）=====
DCDC_CTRL_MODE   = 0;   % 0=DCDC_MODE_DUAL_LOOP(双闭环, 默认), 1=DCDC_MODE_CURRENT_LOOP(单 Boost 电流环)
F_SEQ1           = 50e3;    DCDC_VLOOP_DIV = 10;
DCDC_V_KP        = 0.05;    DCDC_V_KI      = 1.0;
DCDC_I_KP        = 0.01;    DCDC_I_KI      = 20.0;
DCDC_VREF_TARGET = 400.0;   DCDC_IREF_TARGET = 1.0;
DCDC_IREF_MAX    = 3.0;     DCDC_IREF_MIN  = 0.0;
DCDC_DUTY_MAX    = 0.70;    DCDC_DUTY_MIN  = 0.05;

% ===== 4. 状态机参数（支持快速仿真缩放）=====
SM_RISE_MODE = 0;      % 0=RISE_OPEN_LOOP, 1=RISE_CLOSED_LOOP, 2=RISE_DIRECT
SIM_FAST_STARTUP = 1;  % 1=快速仿真模式(总启机约0.15s); 0=1:1真实DSP拍数(总启机4.0s)
if SIM_FAST_STARTUP == 1
    SM_WAIT_TICKS = 2;             % 10 ms
    SM_RAMP_TICKS = [10, 6, 10];   % Boost 50ms, LLC 30ms, Inv 50ms
else
    SM_WAIT_TICKS = 300;           % 1.5 s (与 power_state.c 一致)
    SM_RAMP_TICKS = [200, 100, 200]; % Boost 1.0s, LLC 0.5s, Inv 1.0s
end
```

---

## 4. PLECS C-Script 编写通用铁律

1. **禁止跨实例共享 `static` 可变状态**：除只读查表数组（如 `Inverter_Control` 的 1000 点正弦表）外，所有状态必须存放在 `DiscState(i)` 中，并在 Setup 页正确填写 `Number of discrete states`。
2. **`Sample time = -2` 的铁律**（针对 3 个 PWM 调制器）：
   - 必须在 **Start function** 中显式初始化 `NextSampleHit = CurrentTime;`（否则模块永不触发！）。
   - 在 **Output/Update** 结束前，必须确保 `NextSampleHit > CurrentTime`（严格大于，可用 `1e-12` 浮点容差避免因舍入导致 `NextSampleHit <= CurrentTime` 而中止仿真）。
   - 所有状态推进与 `NextSampleHit` 计算必须包裹在 `if (IsMajorStep)`（或 `Update` 回调）中，防止连续求解器次步（minor step）误触发状态翻转。
3. **多信号端口组织**：建议在 C-Script 的 `Number of inputs` / `Number of outputs` 使用向量端口（如 `4` 表示 4 维向量，经 Mux/Demux 连接）或独立标量端口（如 `[1, 1, 1, 1]`），并在端口标签上注明信号名。下文代码以单向量索引 `Input(k)` / `Output(k)`（0 基）表述，最简洁且不易错位。
4. **Direct feedthrough 设置**：
   - `ADC_SEQ1_Sample` / `ADC_SEQ2_Sample` / `DCDC_Control` / `Inverter_Control` / `System_StateM`：`Direct feedthrough = 1`（在各自采样点读取当前输入立即计算输出，因为彼此采样偏移已错开，不会产生代数环）。
   - `ePWM1_Boost_Mod` / `ePWM2_LLC_Mod` / `ePWM3_4_Inv_Mod`：`Direct feedthrough = 0`（输出仅依赖内部离散状态 `outA/outB`，在 `Update` 阶段读取最新输入命令并计算下一跳事件，彻底杜绝与主电路之间的代数环）。

---

## 5. 各 C-Script 模块详细接口与实现规格

### 模块 1：`ADC_SEQ1_Sample`（低压 DC-DC 侧同步采样）
- **Setup**：`Inputs = 4`（`[V_in, I_in, V_75, I_L]`），`Outputs = 8`（`[V_in_Inst, I_in_Inst, V_75_Inst, I_L_Inst, V_in_Filt, I_in_Filt, V_75_Filt, I_L_Filt]`），`Discrete states = 4`（4 路滤波历史 `FilteredVoltage`），`Sample time = [20e-6, 0]`，`Direct feedthrough = 1`。
- **Parameters**：`SIM_IDEAL_ADC, ADC_VREF, ADC_MAX_CODE, ADC_IIR_ALPHA, ADC_GAIN(1:4), ADC_OFFSET(1:4)`。
- **核心逻辑**（与 [adc_sample.c](APP/adc_sample.c#L46-L78) 一致）：
  - **Start**：`for (int i = 0; i < 4; i++) DiscState(i) = 0.0;`
  - **Output / Update**：对 `i = 0..3`：
    - 若 `ideal == 1`：`inst = Input(i)`；`filt_next = DiscState(i) + alpha * (inst - DiscState(i))`；输出 `Output(i) = inst`，`Output(4+i) = filt_next`。
    - 若 `ideal == 0`：先按逆标定求引脚电压 `v_pin = clamp((Input(i) - offset[i]) / gain[i], 0.0, vref)`，做 12 位量化 `raw = floor(v_pin / vref * max_code + 0.5)`，再按 DSP 公式重建 `v_q = raw * (vref / max_code)`，得 `inst = gain[i] * v_q + offset[i]`，`filt_v = DiscState(i) + alpha * (v_q - DiscState(i))`，`actual = gain[i] * filt_v + offset[i]`。
    - 在 **Update** 中写回 `DiscState(i) = filt_next`（或 `filt_v`）。

---

### 模块 2：`ADC_SEQ2_Sample`（高压与逆变侧同步采样）
- **Setup**：`Inputs = 4`（`[V_400, V_out, I_L_inv, I_L_out]`），`Outputs = 9`（前 4 路 `Inst`，中 4 路 `Filt`，第 9 路 `i_C = I_L_inv_Inst - I_L_out_Inst` 供后续有源阻尼观测），`Discrete states = 4`，`Sample time = [20e-6, 10e-6]`（**偏移 10 μs，严格错峰**），`Direct feedthrough = 1`。
- **Parameters**：`SIM_IDEAL_ADC, ADC_VREF, ADC_MAX_CODE, ADC_IIR_ALPHA, ADC_GAIN(5:8), ADC_OFFSET(5:8)`。
- **核心逻辑**：与模块 1 完全对称，对应 `ADCSample_ProcessSeq2()`（[adc_sample.c](APP/adc_sample.c#L85-L113)）。

---

### 模块 3：`System_StateM`（5 ms 整机五态机）
- **Setup**：
  - `Inputs = 5`：`[RunEnable, Boost_TripFlag, LLC_TripFlag, Inv_TripFlag, V_400_Filt]`（`RunEnable` 由阶跃源给定，如 `t=0.005 s` 置 `1`；三个 `TripFlag` 为硬件故障/跳闸反馈，正常仿真接 `0`；`V_400_Filt` 预留给后续闭环软启动与保护）。
  - `Outputs = 11`：`[StateM, RiseStep, Boost_OST, LLC_OST, Inv_OST, Boost_OpenDuty, LLC_TBPRD, Inv_AmpScale, DCDC_Enable, DCDC_VRef, Ref_Max]`（`OST=1` 表示封锁关断，`OST=0` 表示解封允许发波）。
  - `Discrete states = 16`：依次存放 `StateM, RiseStep, WaitTicks, StepTicks, Ref0, Ref1, Ref2, Boost_Running, LLC_Running, Inv_Running, Boost_OpenDuty, LLC_TBPRD, Inv_AmpScale, DCDC_Enable, DCDC_VRef, LatchedRunEn`。
  - `Sample time = [5e-3, 0]`，`Direct feedthrough = 1`。
- **Parameters**：`SM_RISE_MODE, SM_WAIT_TICKS, SM_RAMP_TICKS, DUTY_BOOST_OPEN, TBPRD_LLC_START, TBPRD_LLC_TARGET, DCDC_VREF_TARGET`。
- **核心逻辑**（严格对齐 [power_state.c](APP/power_state.c)）：
  - **Start**：`StateM = 0 (INIT)`，`Boost_OST = LLC_OST = Inv_OST = 1`，`Boost_OpenDuty = 0`，`LLC_TBPRD = TBPRD_LLC_START`，`Inv_AmpScale = 0`，`DCDC_Enable = 0`，`DCDC_VRef = DCDC_VREF_TARGET`。
  - **跳闸联动检查**（每拍开头）：若已启动级的 `TripFlag != 0`，立即撤销运行许可（调用 `StateMDisableAll` 逻辑：先置 `DCDC_Enable = 0`，再将三路 `OST = 1`、清零给定与 `Ref[0..2]`，返回 `WAIT`）。
  - **五态切换**：
    - `INIT (0)`：执行 `StateMDisableAll` 并切入 `WAIT (1)`。
    - `WAIT (1)`：`RunEnable == 0` 时清 `WaitTicks`；连续有效满 `SM_WAIT_TICKS` 拍后切入 `RISE (2)`。
    - `RISE (2)`：
      - `SM_RISE_MODE == 0 (RISE_OPEN_LOOP)`：完全照搬 `StateMRiseOpenLoop()` —— 首拍解封 Boost（`Boost_OST=0, Duty=0`）→ 爬升 `DUTY_BOOST_OPEN * Ref0` → 满量程后解封 LLC（`LLC_OST=0, TBPRD=125`）→ 爬升 `TBPRD = 125 + round(125 * Ref1)` → 满量程后解封 Inverter（`Inv_OST=0, AmpScale=0`）→ 爬升 `AmpScale = Ref2` → 进入 `RUN (3)`。整个过程 `DCDC_Enable` 恒为 `0`。
      - `SM_RISE_MODE == 1 (RISE_CLOSED_LOOP)`：与当前 DSP 一致 —— 当 `DCDC_CTRL_MODE == 1`（单 Boost 电流环）时，首拍仅解封 Boost（`Boost_OST=0`）并置 `DCDC_Enable=1`，随后在 `SM_RAMP_TICKS(1)` 拍内将 `DCDC_IRef` 从切入瞬时电流线性斜坡推升至 `DCDC_IREF_TARGET` 后直接进入 `RUN (3)`（LLC 与逆变全程保持封锁）；当 `DCDC_CTRL_MODE == 0`（双闭环）时保持预留停在 `RISE`。
      - `SM_RISE_MODE == 2 (RISE_DIRECT)`：首拍预置 `Boost_OpenDuty = 0.24`、`LLC_TBPRD = 250`，次拍同时解封三路并设 `Inv_AmpScale = 1.0` 进入 `RUN (3)`，`DCDC_Enable` 恒为 `0`。
    - `RUN (3)`：`RunEnable == 0` 时执行 `StateMDisableAll` 返回 `WAIT (1)`。
    - `ERR (4)`：预留空状态。

---

### 模块 4：`DCDC_Control`（SEQ1 中断双闭环 / 单电流环控制器）
- **Setup**：
  - `Inputs = 6`：`[I_L_Inst, V_400_Inst, DCDC_Enable, DCDC_VRef, DCDC_IRef_Cmd, Boost_OpenDuty]`
  - `Outputs = 4`：`[Boost_DutyCmd, IRef, VBus_Avg, Duty_Closed]`
  - `Discrete states = 8`：`[PrevEnable, VLoop_Int, ILoop_Int, VLoopCount, VBusSum, VBus_Avg, IRef, Duty_Closed]`
  - `Sample time = [20e-6, 2e-6]`，`Direct feedthrough = 1`。
- **Parameters**：`DCDC_CTRL_MODE, F_SEQ1, DCDC_VLOOP_DIV, DCDC_V_KP, DCDC_V_KI, DCDC_I_KP, DCDC_I_KI, DCDC_IREF_MAX, DCDC_IREF_MIN, DCDC_DUTY_MAX, DCDC_DUTY_MIN`。
- **核心逻辑**（与 [dcdc_control.c](../APP/dcdc_control.c) 完全一致，支持 `DCDC_CTRL_MODE = 0` 双闭环与 `1` 单 Boost 电流环）：
  ```c
  // 伪代码（在 Output/Update 中运行，系数在 Code declarations / Start 中预计算）
  double iL       = Input(0);
  double v400     = Input(1);
  int    enable   = (Input(2) > 0.5) ? 1 : 0;
  double vRef     = Input(3);
  double iRefCmd  = Input(4);
  double openD    = Input(5);

  if (!enable) {
      // 未使能闭环：直接透传状态机开环占空比，不干涉开环/直接启动
      Output(0) = openD;
      Output(1) = DiscState(6);
      Output(2) = DiscState(5);
      Output(3) = openD;
      // Update 中清 PrevEnable = 0
  } else {
      // 上升沿检测（PrevEnable == 0 -> 1）：无扰切换预置积分器（对应 DCDCControl_Enable）
      // ILoop_Int = clamp(openD, DutyMin, DutyMax);
      // if (DCDC_CTRL_MODE == 0) { VLoop_Int = clamp(iL, IRefMin, IRefMax); IRef = VLoop_Int; }
      // else                     { VLoop_Int = 0.0; IRef = clamp(iL, IRefMin, IRefMax); }
      // VLoopCount = 0; VBusSum = 0; VBus_Avg = v400; Duty_Closed = ILoop_Int;

      // if (DCDC_CTRL_MODE == 0): 双闭环，每 VLoopDivider(10) 拍执行 5 kHz 电压外环
      //     VBusSum += v400;
      //     if (++VLoopCount >= div) {
      //         VLoopCount = 0; VBus_Avg = VBusSum / div; VBusSum = 0.0;
      //         IRef = DCDCPI_Calculate(&VLoop_Int, vRef - VBus_Avg, V_Kp, V_KiTs, IRefMin, IRefMax);
      //     }
      // else: 单电流环，旁路电压外环，更新 VBus_Avg = v400，并对 iRefCmd 限幅
      //     VBus_Avg = v400;
      //     IRef = clamp(iRefCmd, IRefMin, IRefMax);
      //
      // 每拍 50 kHz 执行电流内环
      // Duty_Closed = DCDCPI_Calculate(&ILoop_Int, IRef - iL, I_Kp, I_KiTs, DutyMin, DutyMax);
      // Output(0) = Duty_Closed;
  }
  ```
  - **`DCDCPI_Calculate`（位置式 PI + 条件积分抗饱和）**：
    ```c
    static double DCDCPI_Calculate(double *integral, double err, double kp, double kiTs, double outMin, double outMax) {
        double nextInt = (*integral) + kiTs * err;
        double out = kp * err + nextInt;
        if (out > outMax) {
            out = outMax;
            if (err < 0.0) { *integral = nextInt; }
        } else if (out < outMin) {
            out = outMin;
            if (err > 0.0) { *integral = nextInt; }
        } else {
            *integral = nextInt;
        }
        return out;
    }
    ```

---

### 模块 5：`Inverter_Control`（SEQ2 中断 50 kHz 查表步进）
- **Setup**：
  - `Inputs = 3`：`[Inv_OST, Inv_AmpScale, Inv_HW_Trip]`（`Inv_OST=0` 表示允许运行；`Inv_HW_Trip` 模拟桥臂故障，正常接 `0`）
  - `Outputs = 4`：`[CMPA3, CMPA4, AQ_CSFA4, Inv_TripOut]`
  - `Discrete states = 2`：`[Index, Running]`
  - `Sample time = [20e-6, 12e-6]`，`Direct feedthrough = 1`。
- **Parameters**：`TBPRD_INV, SINE_PTS, INV_MOD_IDX, INV_MOD_MODE, INV_MOD_MAX, INV_DUTY_MIN, INV_DUTY_MAX`。
- **核心逻辑**（严格对齐 [inverter_drive.c](APP/inverter_drive.c#L341-L462)）：
  - **Start**：生成 1000 点 `sine_table[1000]`（注意 `rad = 2.0 * 3.14159 * i / 1000.0`；模式 0 存 `M * sin(rad)`，模式 1 存 `0.5 + 0.5 * M * sin(rad)`），`Index = 0`。
  - **运行判断**：当 `Inv_OST > 0.5 || Inv_HW_Trip > 0.5` 时，复位 `Index = 0`，输出零幅值初值（模式 0 输出 `CMPA3=0, CMPA4=1501, AQ_CSFA4=2`；模式 1 输出 `CMPA3=750, CMPA4=750, AQ_CSFA4=0`）。
  - **正常运行**：读取 `sine_table[Index]`，执行 `Inverter_UpdatePWM` 逻辑（整数截断 `(int)(TBPRD * val)` 与 DSP `(Uint16)` 强制转换一致），输出 `CMPA3, CMPA4, AQ_CSFA4`，并在 **Update** 中推进 `Index = (Index + 1) % 1000`。

---

### 模块 6：`ePWM1_Boost_Mod`（150 kHz 事件驱动 PWM + 零占空比特判 + 死区）
- **Setup**：`Inputs = 2`（`[Boost_DutyCmd, Boost_OST]`），`Outputs = 2`（`[PWM1A_Low, PWM1B_High]`），`Discrete states = 9`（`[t_zro, t_cau, t_cad, t_riseA, t_riseB, a_raw, outA, outB, active_cmp]`），`Sample time = -2`，`Direct feedthrough = 0`。
- **Parameters**：`F_CPU, TBPRD_BOOST, DT_BOOST`。
- **核心事件调度逻辑**（精确复现 `EPWM1_Init` + `EPWMDrive_ApplyDuty`）：
  ```c
  #define INF_TIME 1e30
  #define T_EPS    1e-12
  ```
  - **Start**：`T = 2.0 * tbprd / f_cpu`，初始化 `t_zro = 0.0`，`t_cau = t_cad = t_riseA = t_riseB = INF_TIME`，`a_raw = 0`，`outA = 0`，`outB = 0`，`NextSampleHit = CurrentTime;`。
  - **Output**：直接输出 `Output(0) = DiscState(6); Output(1) = DiscState(7);`（纯状态输出，`Direct feedthrough = 0`）。
  - **Update**（仅在 `IsMajorStep` 下按当前时刻 `t = CurrentTime` 处理到期事件）：
    1. **处理 `t >= t_zro - T_EPS`（零点影子装载）**：
       - 计算新周期 `t_zro += T`，`cmp = floor(clamp(duty, 0.0, 1.0) * tbprd + 0.5)`（若 `cmp >= tbprd`，限幅至 `tbprd - 1`）。
       - 若 `cmp == 0`（零占空比 `CSFA = 1` 强制低）：`t_cau = t_cad = INF_TIME`；若此前 `a_raw == 1`，则触发 `a_raw: 1 -> 0`（`outA = 0, t_riseA = INF_TIME, t_riseB = t + DT`）。
       - 若 `cmp > 0`：设 `t_cmp = (cmp / tbprd) * (T * 0.5)`，`t_cau = t + t_cmp`，`t_cad = t + T - t_cmp`；若此前 `a_raw == 0`（退出零占空比或首拍），在零点触发 `a_raw: 0 -> 1`（`outB = 0, t_riseB = INF_TIME, t_riseA = t + DT`）。
    2. **处理 `t >= t_cau - T_EPS`**：`t_cau = INF_TIME`，触发 `a_raw: 1 -> 0`（`outA = 0, t_riseA = INF_TIME, t_riseB = t + DT`）。
    3. **处理 `t >= t_cad - T_EPS`**：`t_cad = INF_TIME`，触发 `a_raw: 0 -> 1`（`outB = 0, t_riseB = INF_TIME, t_riseA = t + DT`）。
    4. **处理死区到期**：若 `t >= t_riseA - T_EPS` 则 `outA = 1, t_riseA = INF_TIME`；若 `t >= t_riseB - T_EPS` 则 `outB = 1, t_riseB = INF_TIME`。
    5. **OST 硬件覆盖（Trip-Zone 位于死区之后）**：若 `Input(1) > 0.5`，强制 `outA = 0; outB = 0;`（但保留 `t_zro` 和 `a_raw` 继续运行，与 DSP 保持时基运转、仅封锁引脚输出一致！）。
    6. **预约下一次采样点**：取 `t_next = min(t_zro, t_cau, t_cad, t_riseA, t_riseB)`，保证 `NextSampleHit = (t_next > t + T_EPS) ? t_next : (t + T_EPS);`。

---

### 模块 7：`ePWM2_LLC_Mod`（600→300 kHz 变频 50% 事件驱动 PWM + 死区）
- **Setup**：`Inputs = 2`（`[LLC_TBPRD, LLC_OST]`），`Outputs = 2`（`[PWM2A_Low, PWM2B_High]`），`Discrete states = 7`（`[t_zro, t_prd, t_riseA, t_riseB, a_raw, outA, outB]`），`Sample time = -2`，`Direct feedthrough = 0`。
- **Parameters**：`F_CPU, DT_LLC`。
- **核心事件调度逻辑**（精确复现 `EPWM2_Init` + `EPWM2_SetPeriod`）：
  - **在 `t >= t_zro - T_EPS`（零点影子装载新周期 + `ZRO = SET`）**：
    - `tbprd = floor(Input(0) + 0.5)`（保护下限 `>= 10`）。
    - `T = 2.0 * tbprd / F_CPU`，`Th = tbprd / F_CPU`。
    - `t_prd = t + Th`，`t_zro = t + T`。
    - 执行 `a_raw = 1`：`outB = 0, t_riseB = INF_TIME, t_riseA = t + DT_LLC`。
  - **在 `t >= t_prd - T_EPS`（峰值 `PRD = CLEAR`）**：
    - `t_prd = INF_TIME`。
    - 执行 `a_raw = 0`：`outA = 0, t_riseA = INF_TIME, t_riseB = t + DT_LLC`。
  - **死区到期与 OST 覆盖**：与模块 6 相同；`NextSampleHit = min(t_zro, t_prd, t_riseA, t_riseB)`。
  - **效果**：即使 `LLC_TBPRD` 在 5 ms 时刻改变，当前 LLC 周期绝不被截断，且奇偶周期死区前恒为精确 50%。

---

### 模块 8：`ePWM3_4_Inv_Mod`（50 kHz 反相 180° 双桥臂事件驱动调制器）
- **Setup**：
  - `Inputs = 4`：`[CMPA3, CMPA4, AQ_CSFA4, Inv_OST]`
  - `Outputs = 4`：`[PWM3A_HA, PWM3B_LA, PWM4A_LB, PWM4B_HB]`（**务必按名称连到主电路对应管子！**）
  - `Discrete states = 16`：ePWM3 和 ePWM4 各自维护一套 `[t_zro, t_cau, t_cad, t_riseA, t_riseB, a_raw, outA, outB]`。
  - `Sample time = -2`，`Direct feedthrough = 0`。
- **Parameters**：`F_CPU, TBPRD_INV, DT_INV3, DT_INV4`。
- **核心相位与强制逻辑**（精确复现 `Inverter_EPWM3_Init` + `Inverter_EPWM4_Init`）：
  - **Start**：
    - `T = 2.0 * TBPRD_INV / F_CPU`（`20 μs`）。
    - **`ePWM3` 初态**：`t_zro3 = 0.0`（从 0 向上起步）。
    - **`ePWM4` 初态**：`t_zro4 = 0.5 * T`（`10 μs`，模拟 `TBPHS = 1500, PHSDIR = TB_DOWN` 同步后的精确 180° 反相！）。
    - `NextSampleHit = CurrentTime;`。
  - **ePWM3 零点（`0, 20, 40... μs`）**：装载 `Input(0)`（`CMPA3`），与模块 6 相同生成 `t_cau3 / t_cad3` 与死区 `DT_INV3`。
  - **ePWM4 零点（`10, 30, 50... μs`）**：装载 `Input(1)`（`CMPA4`）和 `Input(2)`（`AQ_CSFA4`）：
    - 若 `AQ_CSFA4 == 2`（普通单极性正半周强制高）：取消 `t_cau4/t_cad4`，强制 `a_raw4 = 1`（→ `4A=LB` 导通，`4B=HB` 关断）。
    - 若 `AQ_CSFA4 == 1`（普通单极性负半周强制低）：取消 `t_cau4/t_cad4`，强制 `a_raw4 = 0`（→ `4A=LB` 关断，`4B=HB` 导通）。
    - 若 `AQ_CSFA4 == 0`（倍频单极性模式）：按 `CMPA4` 生成 `t_cau4 / t_cad4` 与死区 `DT_INV4`。
  - **OST 覆盖**：`Input(3) > 0.5` 时四路全强制输出 `0`。
  - **`NextSampleHit`**：取两臂全部 10 个事件时间戳的最小值，确保严格 `> CurrentTime`。

---

## 6. 仿真验证与验收清单（执行 Agent 交付前必检）

1. **封锁与零毛刺验证**：`t = 0 ~ Wait` 期间，8 路栅极信号必须全为 `0`，无首拍毛刺。
2. **时基与死区核对**（在 Scope 局部放大检验）：
   - `ePWM1`：`150 kHz`（`6.667 μs`），`1A/1B` 互补且双沿死区精确为 `0.2 μs`，零占空比时 `1A=0, 1B=1`。
   - `ePWM2`：启机初段精确为 `600 kHz`（`1.667 μs`）并逐阶平滑降至 `300 kHz`（`3.333 μs`），双沿死区精确为 `0.1 μs`，无半波截断。
   - `ePWM3/4`：单管开关频率 `50 kHz`（`20 μs`），死区 `0.3 μs`；倍频模式下全桥差模电压 $v_{AB}$ 等效开关频率为 **`100 kHz`**，零幅值时 $v_{AB} \approx 0$，满幅值时经 LCL 滤波输出 `50 Hz` 正弦波。
3. **ADC 错峰核对**：对比 `ADC_SEQ1_Sample` 与 `ADC_SEQ2_Sample` 的阶梯更新时刻，确认前者在 `0, 20, 40... μs` 更新，后者在 `10, 30, 50... μs` 更新，严格错开 `10 μs`。
4. **状态机模式验证**：
   - `SM_RISE_MODE = 0`：依次经历 `INIT(0) → WAIT(1) → RISE(2: Boost→LLC→Inv) → RUN(3)`，全程 `DCDC_Enable = 0`。
   - `SM_RISE_MODE = 2`：等待结束后直接同步解封三级进入 `RUN(3)`。
   - 中途将 `RunEnable` 置 `0`：确认 `DCDC_Enable` 归 `0`、四路 ePWM 立即全封锁、状态返回 `WAIT(1)`。
5. **DC-DC 双闭环功能验证**：在 LLC 建立母线电压后置 `DCDC_Enable = 1`，验证积分器无扰切入、外环每 `200 μs`（5 kHz）更新一次 `IRef`、内环每 `20 μs`（50 kHz）更新一次 `Duty`，母线稳定跟踪 `DCDC_VRef`（注意占位 PI 参数需结合用户主电路实际电感/电容/负载微调）。
