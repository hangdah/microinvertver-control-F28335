# ADC 双中断计算时间实测与触发时序分析

> 记录 TMS320F28335 微型逆变器（Boost + LLC + Inverter）在双闭环使能状态下，`ADC_SEQ1_IRQn()` 与 `ADC_SEQ2_IRQn()` 的执行时间实测数据、双中断触发点设计原理、`ET_2ND` / `ET_1ST` 改频崩溃原因及后续优化方向。

---

## 1. 测试方法与前提条件

### 1.1 测量方式

- **硬件状态**：纯 DSP 控制板空跑，**未外接主功率电路**（本次实测仅反映软件中断计算时间，不代表功率级带载硬件验证）。
- **打点位置**：在 [APP/adc.c](APP/adc.c) 两个 50 kHz 中断的入口和出口翻转板载 LED GPIO，示波器测量对应引脚的**低电平脉宽**（`LEDx_ON` 对应 `GPCCLEAR` 拉低，`LEDx_OFF` 对应 `GPCSET` 拉高）：
  - **LED1（GPIO68）**：测量 `ADC_SEQ1_IRQn()`（Pair 0/1 采样 + DC-DC 双闭环 + `EPWM1_SetDuty`）。
  - **LED2（GPIO67）**：测量 `ADC_SEQ2_IRQn()`（Pair 2/3 采样 + 逆变 QPR+P+多路前馈双闭环 + `Inverter_SetModulation`）。
- **测量范围说明**：LED 低电平脉宽覆盖 ISR 主体计算时间，**不含** C28x/FPU 进出中断压栈出栈与 PIE 响应开销（每次约 `0.5~0.6 us`）。

### 1.2 无外接电路进入完整双闭环计算的条件

为确保两个中断均走完完整闭环计算路径（而非在门控处提前返回或走开环查表），需同时满足以下条件：

1. **GPIO 初始化**：在 [APP/power_app.c](APP/power_app.c) 的 `PowerApp_Init()` 中调用 `LED_Init()`，将 GPIO68/67 配置为输出。
2. **SEQ1（DC-DC 双闭环）门控**：`dcdc_control_controller.State.Enable == 1U`，且生效模式为 `DCDC_MODE_DUAL_LOOP`（5 kHz 电压外环 10 分频 + 50 kHz 电流内环；每 10 拍有 1 拍同时执行外环+内环，测最坏耗时看较宽脉冲）。
3. **SEQ2（逆变双闭环）三道门控**：
   - `inverter_control_controller.State.Enable == 1U`（调用 `InverterControl_Enable()`）；
   - `inverter_controller.State.Running == 1U`（调用 `Inverter_Start()`）；
   - `EPwm3Regs.TZFLG.bit.OST == 0U && EPwm4Regs.TZFLG.bit.OST == 0U`（解封逆变桥 OST，否则 `InverterControl_Step()` 入口会直接关停闭环并返回）。
4. **状态机软启动配合**：在 [APP/power_state.c](APP/power_state.c) 的 `StateMRiseClosedLoop()` 中补充了最简双闭环软启动（`RISE_BOOST` 首拍使能 DC-DC 双闭环 → `RISE_LLC` 降频 → 末拍解封逆变桥并使能逆变双闭环 → `RISE_INVERTER` 斜坡 `AmplitudeScale` 至 `1.0f` → `MICRO_STATE_RUN`）。
5. **ADC 悬空保护**：逆变双闭环在母线归一化前自带防除零下限 `VBusMin = 50.0f`，无外接母线电压时不会除零或产生 `NaN`。

---

## 2. 双 ADC 中断触发点设计原理（核心架构）

### 2.1 硬件时基、同步与 ADC 约束

本工程三级功率级与 ADC 触发关系如下：

| 模块 | PWM 频率 / 周期 | 计数模式与装载点 | ADC 触发源与目标 | 中断频率 / 周期 |
| --- | --- | --- | --- | --- |
| **Boost（ePWM1）** | 150 kHz / 6.67 us | 增减计数，`CC_CTR_ZERO` 装载 | `ET_CTR_ZERO` + `ET_3RD` → SOCA → **SEQ1**（PIE 1.1） | **50 kHz / 20.00 us** |
| **LLC（ePWM2）** | 300 kHz / 3.33 us | 增减计数，固定 50% 调频 | 无 ADC 触发 | — |
| **Inverter（ePWM3/4）** | 50 kHz / 20.00 us | 增减计数，`CC_CTR_ZERO` 装载，ePWM4 反相 180° | ePWM3 `ET_CTR_PRD` + `ET_1ST` → SOCB → **SEQ2**（PIE 1.2） | **50 kHz / 20.00 us** |

设计触发点时必须同时受以下 **4 个硬件约束** 制约：

1. **一次性相位锁定（`SWFSYNC`）**：`PowerApp_Start()` 在关中断下清除旧 `SYNCI`，紧挨着置 `TBCLKSYNC = 1` 与 `EPwm1Regs.TBCTL.bit.SWFSYNC = 1`。同步后 ePWM1 与 ePWM3 均从 0 向上计数，因此 **ePWM1 与 ePWM3 的零点严格对齐在 `t = 0, 20, 40 us...`**，而 **ePWM3 的峰值严格固定在 `t = 10, 30, 50 us...`**。
2. **F28335 共享单 ADC 转换核**：虽然使用双独立排序器（`SEQ_CASC = 0`）+ 同步采样（`SMODE_SEL = 1`），但芯片底层**只有一个 12-bit SAR 转换核**。当前 `ADCCLK = 12.5 MHz`（80 ns）、`ACQ_PS = 7`（640 ns）、每排序器 2 步同步采样（4 通道），单次硬件转换需约 **2.1~2.3 us**。若两路同时触发，第二路必须在硬件上排队等待第一路转换完成。
3. **PIE Group 1 不开启中断嵌套**：`SEQ1INT`（PIE 1.1）与 `SEQ2INT`（PIE 1.2）互斥运行；若两路同时到达，低优先级一方必须等待另一方执行完毕。
4. **采样与装载的半拍/整拍延迟**：比较值影子寄存器统一在计数零点（`CC_CTR_ZERO`）装载，ISR 写入 `CMPA` 必须在目标零点之前完成，否则新占空比/调制度会被推迟整整一个载波周期（20 us）才生效。

### 2.2 为什么 SEQ1 选在 `ePWM1` 零点 + 每 3 周期（`ET_CTR_ZERO` / `ET_3RD`）？

1. **物理采样最干净（平均电流采样）**：在增减计数对称 PWM 下，ePWM1 零点（波谷）位于开关管导通/关断区间中点，远离开关动作瞬间的 `dv/dt`、`di/dt` 尖峰，采到的 `I_L` 天然对应 **Boost 平均电感电流**，无需复杂滤波即可直接送入电流内环。
2. **整倍频严格对齐 50 kHz**：Boost 150 kHz 是逆变 50 kHz 的 **3 倍频**，`ET_3RD` 分频后正好是 **50 kHz（20 us）**，与逆变载波同频锁相，不会产生拍频滑移。
3. **带宽充裕**：Boost 电流内环跑 50 kHz 足以支持 3~5 kHz 带宽，电压外环（10 分频 = 5 kHz）完全满足 400 V 母线调压需求。

### 2.3 为什么 SEQ2 选在 `ePWM3` 峰值 + 每周期（`ET_CTR_PRD` / `ET_1ST`）？

1. **与 SEQ1 严格错峰 10 us（核心目的）**：
   - SEQ1 触发在 `0, 20, 40 us...`；
   - SEQ2 触发在 `10, 30, 50 us...`；
   - 两路恰好相隔 **半个控制周期（10 us）**，ADC 硬件单核与 CPU 中断服务程序永不撞车，采样时刻零抖动。
2. **避开开关噪声**：ePWM3 增减计数峰值（中点）同样位于逆变桥 PWM 波形的对称中心，能准确采到无开关纹波干扰的 `V_400`、`V_out` 及同步锁存的 `I_L_inv` / `I_L_out`。
3. **把逆变控制延迟压缩为半拍（10 us）而非整拍（20 us）**：
   - ePWM3/4 的 `CMPA` 影子寄存器在**零点（`t = 20 us`）装载**；
   - 在**峰值（`t = 10 us`）**触发采样并计算，只要 `ADC 转换 (~2.2 us) + SEQ2 ISR 计算 < 10 us`（即在 `t = 20 us` 之前写完 `CMPA`），本拍算出的调制度在紧接着的 `t = 20 us` 零点立刻生效，采样到 PWM 生效的延迟只有 **10 us（半拍）**；
   - 若改在零点采样，算完后必然错过当前零点，必须等 20 us 后的下一次零点才生效，相位滞后翻倍，直接恶化逆变双闭环相位裕度。

### 2.4 双 50 kHz 错峰时序图（以 `-O2` 实测数据为例）

```text
时间 (us)  0      2.2   5.2        10     12.2        18.2  20     22.2   25.2
           |-------|-----|----------|------|-----------|----|------|------|------>
ePWM1/3    ▲(零点)                  ▽(峰值)                 ▲(零点/装载)
           │                        │                       │
SEQ1 触发  ├─[ADC 2.2us]─[ISR 3us]─┤                       ├─[ADC 2.2us]─[ISR 3us]
(LED1低)   0          2.2       5.2                         20         22.2      25.2
                                    │                       │
SEQ2 触发                           ├─[ADC 2.2us]─[ISR 6us]─┤(提前1.8us写完CMPA，
(LED2低)                           10          12.2      18.2 赶上20us零点立即装载！)
```

---

## 3. 实验测试数据记录与对比

在双 50 kHz（`ET_3RD` + `ET_1ST`）、双闭环全部使能、无外接电路的条件下，示波器实测结果如下：

| 测试工况 | 编译器选项 | LED1 (`ADC_SEQ1_IRQn`) | LED2 (`ADC_SEQ2_IRQn`) | 两路 ISR 合计（含 ~1 us 压栈） | 50 kHz CPU 占用率 | SEQ2 退出时刻（`10 + 2.2 + T_SEQ2`） | 是否赶上 `20 us` 零点装载 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **基线（未优化）** | Debug 默认 `-Ooff`，`--fp_mode=strict` | **~5 us** | **~9 us** | ~15.2 us / 20 us | **~76%**（偏高） | **21.2 us**（距下拍 SEQ1 入口仅剩 ~1 us） | **否**（已跨过 20 us 零点，多拖一整拍 20 us 延迟） |
| **开启 `-O2`** | `--opt_level=2`，`--fp_mode=strict` | **~3 us** | **~6 us** | ~10.0 us / 20 us | **~50%**（健康） | **18.2 us**（距下拍 SEQ1 入口裕量 ~4 us） | **是**（提前 ~1.8 us 写完 `CMPA`，半拍生效） |
| **开启 `-O2` + `relaxed`** | `--opt_level=2` + `--fp_mode=relaxed` | **~3 us** | **~6 us**（无明显变化） | ~10.0 us / 20 us | **~50%**（健康） | **18.2 us**（距下拍 SEQ1 入口裕量 ~4 us） | **是**（提前 ~1.8 us 写完 `CMPA`，半拍生效） |

> **关键发现**：
> 1. 在 `-Ooff` 测得 `LED2 = 9 us` 时，不仅总 CPU 占用高达 ~76%、离下一次 SEQ1 中断（`22.2 us`）只剩 1 us 裕量，而且 `10 + 2.2 + 9 = 21.2 us > 20.0 us`，**实际上已经错过了 `20 us` 的 ePWM3 零点影子装载**，导致逆变控制悄悄多了一整拍（20 us）延迟。开启 `-O2` 将 SEQ2 压到 **6 us** 后，`18.2 us < 20.0 us`，立刻恢复了原本设计的半拍（10 us）低延迟特性。
> 2. 进一步开启 `--fp_mode=relaxed` 后，实测仍为 **~3 us / ~6 us**、区别不大。核对重编译后的 `Debug/dah_microinverter_version1.map` 确认：F28335 仅有 FPU32 而**无 TMU 硬件除法单元**，默认链接库 `rts2800_fpu32.lib` 中的变量除法 `fs_div28.asm.obj`（`FS$$DIV`）依然保留并位于 `FLASHA`（`0x338de6`），`--fp_mode=relaxed` 未把 `vInvRef / vBusEff` 替换为硬件单周期除法指令，因此未能带来明显加速。

---

## 4. 为什么只改 `SOCAPRD` 为 `ET_2ND` 或 `ET_1ST` 会跑崩？

此前在基线工况（SEQ1 ≈ 5 us，SEQ2 ≈ 9 us）下，仅修改 [APP/epwm.c](APP/epwm.c) 中 `EPWM1_ADCTrigger_Init()` 的 `EPwm1Regs.ETPS.bit.SOCAPRD` 后系统均崩溃。原因如下：

首先，`ePWM1` 载波为 **150 kHz（周期 6.67 us）**，改变 `SOCAPRD` 得到的实际频率并非 100 kHz：

- `ET_3RD` → `150 / 3 = 50 kHz`（周期 **20.00 us**）
- `ET_2ND` → `150 / 2 = 75 kHz`（周期 **13.33 us**）
- `ET_1ST` → `150 / 1 = 150 kHz`（周期 **6.67 us**）

### 4.1 `ET_1ST`（150 kHz，周期 6.67 us）崩溃原因

- 仅 SEQ1 自身单拍完整耗时 = `ADC 转换 (~2.2 us) + ISR 主体 (~5 us) + 进出中断 (~0.6 us) ≈ 7.8 us > 6.67 us`。
- 单路即已超过 100% 负载，叠加每 20 us 插入的 SEQ2（9 us），PIE Group 1（CPU INT1，最高优先级）持续挂起，直接饿死低优先级的 **CPU INT13（5 ms Timer1 状态机）** 与主循环，排序器未复位即撞上下一次 SOCA，系统立即崩溃。

### 4.2 `ET_2ND`（75 kHz，周期 13.33 us）崩溃原因

- `75 kHz`（13.33 us）与 `50 kHz`（20.00 us）破坏了整倍错峰关系（最小公倍数 40 us），触发点变为：
  - **SEQ1（75 kHz）**：`0.00 us`、`13.33 us`、`26.67 us`、`40.00 us`
  - **SEQ2（50 kHz）**：`10.00 us`、`30.00 us`、`50.00 us`
- 两路触发间隔从 **10.00 us** 骤缩至 **3.33 us**（`10.00 → 13.33 us` 与 `26.67 → 30.00 us`）：
  1. `t = 10.00 us` 触发 SEQ2 → `12.2 us` 进 ISR → 跑 9 us 至 **`21.2 us`** 才退出；
  2. `t = 13.33 us` 触发的 SEQ1 一直干等到 `21.2 us` 才开始跑 5 us → **`26.2 us`** 才退出；
  3. 刚退出 `0.47 us` 后 `t = 26.67 us` 下一次 SEQ1 又到来，紧接着 `t = 30.00 us` SEQ2 又撞上来背靠背排队，直接冲破 `t = 40.00 us` 窗口；
  4. 叠加每 5 ms 执行一次且不嵌套的 Timer1 状态机中断，必然发生丢触发、漏中断和排序器错位。

---

## 5. 架构结论与后续优化建议

### 5.1 为什么当前双 50 kHz 错峰方案已接近工程最优解

1. **硬件零冲突**：150 kHz / 3 = 50 kHz 与逆变 50 kHz 严格同步且错峰 10 us，充分利用单核 ADC 转换资源并保证逆变半拍（10 us）最小延迟。
2. **控制带宽充裕**：50 kHz 是 50 Hz 逆变基波的 1000 倍，Boost 电流内环 50 kHz + 电压外环 5 kHz 亦完全满足微逆动态要求；极端短路保护应交给硬件 TZ，而非盲目提高软件中断频率。
3. **预留整机算力**：后续需接入过压/过流/短路软件保护、MPPT、通信及（可能的）并网锁相环，保持高频 ISR 总占用率在 **35%~50%** 最为稳妥。

### 5.2 进一步压低 SEQ2（6 us 以下）的具体方向

当前 `-O2` 下 **3 us / 6 us** 已能稳定赶上 `20 us` 零点装载且总负载约 50%；若后续仍需进一步压低耗时，真正有效的方向在代码与链接层（而非仅依赖 `--fp_mode=relaxed`）：

1. **精简 50 kHz 采样中的慢速冗余滤波与 `volatile` 访存（收益最高）**：
   - [APP/adc_sample.c](APP/adc_sample.c) 的 `ADCSample_ProcessSeq1/2` 当前通过 `volatile` 指针在每拍 50 kHz 中断内计算了 8 路 8 Hz 低通滤波（`FilteredVoltage`）与 `ActualValue`，而两路闭环实际均使用瞬时 `Voltage`（并在闭环函数内重新乘加 `Gain * Voltage + Offset`）。将慢速 IIR 滤波降频至 5 ms Timer1，并在高频采样中改用局部非 `volatile` 变量减少内存重复访存，可直接同时缩短 SEQ1 和 SEQ2 耗时。
2. **消除 `vInvRef / vBusEff` 跨区调用 Flash 中的 `FS$$DIV`**：
   - 核对 `.map` 可知，F28335 无 TMU，`--fp_mode=relaxed` 下 `rts2800_fpu32.lib : fs_div28.asm.obj` 仍位于 `FLASHA`（`0x338de6`）。如需提速该处除法，可在代码中使用 TI FPU32 快速倒数估算（`__einvf32` + 一步牛顿迭代，纯 RAM 内联执行）或链接 `rts2800_fpu32_fast_supplement.lib` 并将除法例程搬运至 `.TI.ramfunc`。
