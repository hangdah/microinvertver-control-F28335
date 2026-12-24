# ePWM 时基（TB）时钟与相位同步关系

本文基于当前工程代码整理 TMS320F28335 四路功率级（`ePWM1`～`ePWM4`）的时基时钟树、计数参数、硬件同步链路、载波相位关系以及与 ADC/中断的时序配合。

对应源码位置：

- 时钟与全局时基控制：[DSP2833x_SysCtrl.c](DSP2833x_Librsries/DSP2833x_SysCtrl.c)、[power_app.c](APP/power_app.c)、[epwm.c](APP/epwm.c)
- Boost / LLC 驱动配置：[dcdc_drive.c](APP/dcdc_drive.c)、[epwm.c](APP/epwm.c)、[power_state.c](APP/power_state.c)
- 逆变器 ePWM3/4 配置：[inverter_drive.c](APP/inverter_drive.c)

---

## 1. 系统时钟与 TBCLK 时钟树

四路 ePWM 共享同一系统时钟 `SYSCLKOUT = 150 MHz`，均不进行时基分频，统一工作在增减计数模式：

```text
SYSCLKOUT (150 MHz, InitSysCtrl)
  ├─ PCLKCR1.EPWM1ENCLK~EPWM6ENCLK = 1    使能外设时钟
  └─ PCLKCR0.TBCLKSYNC                    全局时基总开关（初始化冻结为 0，启动后置 1）
        ├─ ePWM1 (HSPCLKDIV=1, CLKDIV=1) → TBCLK = 150 MHz (6.667 ns/tick)
        ├─ ePWM2 (HSPCLKDIV=1, CLKDIV=1) → TBCLK = 150 MHz (6.667 ns/tick)
        ├─ ePWM3 (HSPCLKDIV=1, CLKDIV=1) → TBCLK = 150 MHz (6.667 ns/tick)
        └─ ePWM4 (HSPCLKDIV=1, CLKDIV=1) → TBCLK = 150 MHz (6.667 ns/tick)
```

- **分频配置**：四路均为 `TBCTL.HSPCLKDIV = TB_DIV1`、`TBCTL.CLKDIV = TB_DIV1`，因此 `TBCLK = 150 MHz`，单计数步进 `T_TBCLK ≈ 6.667 ns`。
- **计数与周期公式**：四路均为 `CTRMODE = TB_COUNT_UPDOWN`（三角载波）且 `PRDLD = TB_SHADOW`（周期影子寄存器在 `TBCTR = 0` 装载）：

$$f_{\text{PWM}} = \frac{f_{\text{TBCLK}}}{2 \times \text{TBPRD}}, \qquad T_{\text{PWM}} = \frac{2 \times \text{TBPRD}}{f_{\text{TBCLK}}}$$

- **注**：`ePWM5`、`ePWM6` 在 `InitPeripheralClocks()` 中使能了外设时钟，底层保留 `EPWM5_Init()` / `EPWM6_Init()`，当前主流程未初始化也不参与同步链。

---

## 2. 各路 ePWM 时基参数总览

| 模块 | 功率级与通道 | 目标频率 | 载波周期 | `TBPRD` | `CTRMODE` / `PRDLD` | 占空比 / 周期调节方式 |
| --- | --- | --- | --- | --- | --- | --- |
| **ePWM1** | Boost（1A 低侧 / 1B 高侧） | **150 kHz**（精确） | **6.667 μs** | **500** | 增减计数 / 影子装载 | 定频调占空比（初始 24%，`CMPA = 120`），`CMPA/CMPB` 与 `AQCSFRC` 均在 `ZRO` 装载 |
| **ePWM2** | LLC（2A 低侧 / 2B 高侧） | **300 kHz**（目标）<br>软启动 600→300 kHz | **3.333 μs**（目标）<br>软启动 1.667→3.333 μs | **250**（目标）<br>软启动 **125→250** | 增减计数 / 影子装载 | 固定 50% 调频（`ZRO` 置高、`PRD` 清低），每 5 ms 更新 `TBPRD` |
| **ePWM3** | 逆变主桥臂（3A HA / 3B LA） | **50 kHz**（精确） | **20 μs** | **1500** | 增减计数 / 影子装载 | 50 Hz 查表调制（1000 点），`ZRO` 装载比较值 |
| **ePWM4** | 逆变从桥臂（4A LB / 4B HB） | **50 kHz**（精确） | **20 μs** | **1500** | 增减计数 / 影子装载 | 与 ePWM3 同周期反相载波，在 **ePWM4 自身 `ZRO`** 装载比较值 |

### 频率整数倍关系

稳态下三组载波频率基于同一 150 MHz 时钟且全部整除，无取整频率误差：

$$\text{LLC } (300\text{ kHz},\ \text{TBPRD}=250) \;=\; 2 \times \text{Boost } (150\text{ kHz},\ \text{TBPRD}=500) \;=\; 6 \times \text{Inverter } (50\text{ kHz},\ \text{TBPRD}=1500)$$

---

## 3. 硬件同步链路与相位关系

### 3.1 F28335 同步树与寄存器配置

TMS320F28335 的硬件同步链从 `ePWM1` 出发分叉为两条支路：**`ePWM1 → ePWM2 → ePWM3`** 与 **`ePWM1 → ePWM4`**。本工程利用这一硬件拓扑，在启动时由 `ePWM1` 发出**唯一一次软件同步脉冲 `SWFSYNC`**，仅重装逆变两桥臂（`ePWM3` / `ePWM4`）的相位，不干扰 Boost 和 LLC 的计数。

```mermaid
flowchart LR
    SW["PowerApp_Start() 关中断紧邻触发\nEPwm1Regs.TBCTL.SWFSYNC = 1"] --> E1["ePWM1 (Boost, 150 kHz)\nSYNCOSEL = TB_SYNC_IN\nPHSEN = TB_DISABLE (不重装)"]
    E1 -- "EPWM1SYNCO" --> E2["ePWM2 (LLC, 300 kHz)\nSYNCOSEL = TB_SYNC_IN\nPHSEN = TB_DISABLE (仅转发)"]
    E2 -- "EPWM2SYNCO" --> E3["ePWM3 (逆变主, 50 kHz)\nSYNCOSEL = TB_SYNC_DISABLE\nPHSEN = TB_ENABLE\nTBPHS = 0, PHSDIR = TB_UP"]
    E1 -- "EPWM1SYNCO" --> E4["ePWM4 (逆变从, 50 kHz)\nSYNCOSEL = TB_SYNC_DISABLE\nPHSEN = TB_ENABLE\nTBPHS = 1500, PHSDIR = TB_DOWN"]
```

各模块同步寄存器汇总（由 `EPWM1_Init()`、`EPWM2_Init()`、`Inverter_EPWM3_Init()`、`Inverter_EPWM4_Init()` 配置）：

| 模块 | `SYNCOSEL` | `PHSEN` | `TBPHS` | `PHSDIR` | 在同步链中的作用 |
| --- | --- | --- | --- | --- | --- |
| **ePWM1** | `TB_SYNC_IN` | `TB_DISABLE` | `0` | 默认 | 产生 `SWFSYNC` 并透传输出至 `ePWM2`、`ePWM4`；自身不重装 `TBCTR` |
| **ePWM2** | `TB_SYNC_IN` | `TB_DISABLE` | `0` | 默认 | 将 `EPWM2SYNCI` 转发至 `ePWM3`；自身不重装 `TBCTR`，避免打断 LLC 变频 |
| **ePWM3** | `TB_SYNC_DISABLE` | `TB_ENABLE` | `0` | `TB_UP` | 经 `ePWM2` 接收同步脉冲，立即将 `TBCTR` 装载为 `0` 并向上计数 |
| **ePWM4** | `TB_SYNC_DISABLE` | `TB_ENABLE` | `1500` (`TBPRD`) | `TB_DOWN` | 直接接收 `ePWM1` 同步脉冲，立即将 `TBCTR` 装载为 `1500` 并向下计数 |

> 注意：[epwm.c](APP/epwm.c) 中保留的 `EPWM3_Init()` / `EPWM4_Init()`（ePWM3 周期零点输出同步给 ePWM4 的旧配置）当前主流程**未调用**；实际生效的是 [inverter_drive.c](APP/inverter_drive.c) 中的 `Inverter_EPWM3_Init()` 与 `Inverter_EPWM4_Init()`。

### 3.2 各模块之间的实际相位关系

#### 1) ePWM3 与 ePWM4（逆变双桥臂）：固定约 180° 反相载波

软件同步脉冲到达后，`ePWM3` 从波谷（`0`）向上计数，`ePWM4` 从波峰（`1500`）向下计数，建立稳定的半载波周期（约 **10 μs**，即 **180°**）相位差：

```text
TBCTR
1500 |      /\            /\            /\        ePWM3 (TBPHS=0, UP)
     |     /  \          /  \          /  \
   0 |____/____\________/____\________/____\____
     0   10us  20us   30us  40us   50us  60us

1500 |\            /\            /\            /  ePWM4 (TBPHS=1500, DOWN)
     | \          /  \          /  \          /
   0 |__\________/____\________/____\________/__
     0   10us  20us   30us  40us   50us  60us
```

- **硬件传播延迟说明**：同步脉冲到达 `ePWM3` 经过 2 级转发（`ePWM1 → ePWM2 → ePWM3`），到达 `ePWM4` 经过 1 级转发（`ePWM1 → ePWM4`），两条路径存在 1～2 个 `TBCLK`（约 6.7～13.3 ns）的固定硬件延迟，相对 20 μs 载波周期（0.03%～0.07%）可忽略，且同步后不再重新装载，不会累积漂移。
- **与调制模式的配合**：无论选择 `INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ`（默认，倍频单极性）还是 `INVERTER_MODULATION_UNIPOLAR`（普通单极性），载波相位固定为上述约 180° 配置，仅正弦表格式与比较值更新算法不同。

#### 2) ePWM1（Boost）与 ePWM3/4（逆变器）：同源整倍频、固定极小偏移 `Δφ₁`

- `PowerApp_Start()` 在 `DINT` 关中断且 `TBCLKSYNC = 0` 期间先清除 `ePWM2/3/4` 的 `TBSTS.SYNCI`，随后在同一 `EALLOW/EDIS` 块内紧挨着执行 `SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1` 和 `EPwm1Regs.TBCTL.bit.SWFSYNC = 1`：
  - `ePWM3` / `ePWM4` 被立即重置为 `0 (UP)` 和 `1500 (DOWN)`；
  - `ePWM1` 因 `PHSEN = TB_DISABLE` 不会被重置，仅保留 `TBCLKSYNC = 1` 到 `SWFSYNC = 1` 之间数条指令的固定偏移 `Δφ₁`（约 4～6 个 `TBCLK`，几十纳秒量级且不受中断抖动影响）。
- 同步完成后，由于 `150 kHz = 3 × 50 kHz` 且共享同一 `TBCLK`，每 1 个逆变周期（20 μs）内精确包含 3 个 Boost 周期（6.667 μs），相对相位恒定无漂移；配合 `ePWM1` 的 `SOCAPRD = ET_3RD`，SEQ1（ePWM1 第 3 次零点，约 20 μs/40 μs…）与 SEQ2（ePWM3 峰值，约 10 μs/30 μs…）稳定错开约 **10 μs**。

#### 3) ePWM2（LLC）与其他模块：软启动变频期间滑相，稳态锁定

- `ePWM2` 同样设置 `PHSEN = TB_DISABLE`，不受 `SWFSYNC` 重装影响。
- 开环软启动 `RISE_LLC` 阶段（0.5 s，100 拍），`Microinverter_StateM()` 每 5 ms 通过 `EPWM2_SetPeriod()` 将 `TBPRD` 从 `125`（600 kHz）逐步增大至 `250`（300 kHz），该阶段 `ePWM2` 相对其他模块的相位连续滑动。
- 进入目标周期 `TBPRD = 250`（300 kHz）后，与 `ePWM1`（150 kHz，2:1）及 `ePWM3/4`（50 kHz，6:1）均为精确整数倍，相位锁定且不再漂移。

---

## 4. 启动、冻结、一次性同步与校验流程

完整的时基生命周期由 [PowerApp_Init()](APP/power_app.c) 和 [PowerApp_Start()](APP/power_app.c) 严格按顺序控制：

```mermaid
sequenceDiagram
    participant Main as main / PowerApp
    participant Sys as SysCtrl (TBCLKSYNC)
    participant PWM as ePWM1~ePWM4
    participant StateM as Microinverter_StateM

    Main->>Sys: 1. InitSysCtrl() 使能外设时钟
    Main->>Sys: 2. EPWM_TimeBase_Freeze() → TBCLKSYNC = 0
    Main->>PWM: 3. 初始化 Boost / LLC / Inverter（四路均锁存 OST，TBCTR = 0）
    Main->>PWM: 4. ADC_Init() → EPWM1_ADCTrigger_Init() → EPWM3_ADCTrigger_Init()
    Main->>PWM: 5. PowerApp_Start() 检查四路 TZFLG.OST == 1
    Main->>PWM: 6. DINT 关中断，向 ePWM2/3/4 的 TBSTS.SYNCI 写 1 清除旧同步标志
    Main->>Sys: 7. 同一 EALLOW 块内紧挨着置 TBCLKSYNC = 1 与 EPwm1.SWFSYNC = 1
    Note over PWM: ePWM3→0(UP), ePWM4→1500(DOWN)，Δφ₁ 压缩至固定数个 TBCLK；ePWM2/3/4 的 SYNCI 置 1
    Main->>Main: 8. 启动 Timer1 并开放全局中断（四路仍保持 OST 封锁）
    StateM->>PWM: 9. Inverter_Start() 校验 ePWM2/3/4 的 TBSTS.SYNCI == 1 后才解封逆变桥
```

关键设计点：

1. **只同步一次且紧邻启动**：`PowerApp_Start()` 先在冻结期清 `TBSTS.SYNCI`，再关中断紧挨着执行 `TBCLKSYNC = 1` 与 `SWFSYNC = 1`，既保证 `Δφ₁` 极小且固定，又不在中断中周期调用 `SWFSYNC`，避免周期抖动或异常重装。
2. **同步硬件闭环校验**：清零 `TBSTS.SYNCI` 后发出 `SWFSYNC`，后续 `Inverter_Start()` 解封逆变桥前必须确认 `ePWM2/3/4` 的 `TBSTS.SYNCI` 全部重新置 1，验证整条 `ePWM1 → ePWM2 → ePWM3` 与 `ePWM1 → ePWM4` 同步链确实送达，未通过则撤销运行许可并封锁全部输出。

---

## 5. 时基事件、影子装载与 ADC / 中断触发时序

各功率级的比较值装载、动作限定、ADC 触发及中断全部锚定在对应模块的时基特征点（`ZRO` / `PRD`）上：

| 模块 | 时基事件点 | 触发动作与影子装载 | 频率 / 周期 |
| --- | --- | --- | --- |
| **ePWM1** | `TBCTR = 0` (`ZRO`) | 装载 `TBPRD`、`CMPA/CMPB`（`CC_CTR_ZERO`）及 `AQCSFRC`（`RLDCSF = 0`）；每 3 次零点触发一次 `SOCA`（`SOCAPRD = ET_3RD`）→ ADC **SEQ1** → `ADC_SEQ1_IRQn()`（PIE 1.1） | PWM 150 kHz / 6.667 μs<br>SEQ1 50 kHz / 20 μs |
| **ePWM1** | `TBCTR = 500` (`PRD`) | 无影子装载与触发事件（装载点统一锚定 `ZRO`） | 150 kHz / 6.667 μs |
| **ePWM2** | `TBCTR = 0` (`ZRO`) | 装载变频后的 `TBPRD` 影子值；AQ 动作 `ZRO → SET`（高电平起） | 300 kHz（软启动 600→300 kHz） |
| **ePWM2** | `TBCTR = PRD` (`PRD`) | AQ 动作 `PRD → CLEAR`（低电平起），保证奇偶周期下死区前恒为 50% | 同上 |
| **ePWM3** | `TBCTR = 0` (`ZRO`) | 装载 `TBPRD`、ePWM3 `CMPA/CMPB` 及 `AQCSFRC`（`RLDCSF = 0`）；不启用 ePWM3 中断 | 50 kHz / 20 μs |
| **ePWM3** | `TBCTR = 1500` (`PRD`) | 触发 `SOCB` → ADC **SEQ2**（Pair 2 `V_400/V_out` + Pair 3 `I_L_inv/I_L_out`）→ `ADC_SEQ2_IRQn()`（PIE 1.2，内含 `Inverter_Step()` 查表更新 ePWM3/4） | 50 kHz / 20 μs |
| **ePWM4** | `TBCTR = 0` (`ZRO`)<br>（位于 ePWM3 `PRD` 处） | 装载 ePWM4 `CMPA/CMPB` 及 `AQCSFRC`（`RLDCSF = 0`），相对 ePWM3 零点延后半个载波周期（约 10 μs） | 50 kHz / 20 μs |

### 双序列错峰采样（SEQ1 / SEQ2）与逆变单周期时序示意

全工程不启用任何 ePWM 中断（PIE Group 3 未使用），SEQ1 与 SEQ2 均为 50 kHz（周期 20 μs）且稳定错开半周期（约 10 μs），避免 ADC 仲裁排队与中断碰撞：

```text
t ≈ 0 us        ePWM3 = 0 (ZRO) | ePWM4 = 1500 (PRD) | ePWM1 = 0 (第 3n 次 ZRO)
                ├─ ePWM3 装载上一周期 SEQ2 中断写入的 CMPA
                └─ ePWM1 发出 SOCA（SOCAPRD = ET_3RD）→ 启动 ADC SEQ1（转换约 1.9 us 后进 ADC_SEQ1_IRQn）
                   └─ ADCSample_ProcessSeq1()：更新 Pair 0/1（V_in、I_in、V_75、I_L）

t ≈ 10 us       ePWM3 = 1500 (PRD) | ePWM4 = 0 (ZRO)
                ├─ ePWM4 装载上一周期 SEQ2 中断写入的 CMPA（相对 ePWM3 半周期错相生效）
                └─ ePWM3 发出 SOCB（SOCBPRD = ET_1ST）→ 启动 ADC SEQ2（转换约 1.9 us 后进 ADC_SEQ2_IRQn）
                   ├─ ADCSample_ProcessSeq2()：更新 Pair 2/3（V_400、V_out、I_L_inv、I_L_out）
                   └─ Inverter_Step()：查正弦表、检测 OST，写入下一拍 ePWM3/ePWM4 的 CMPA 影子寄存器

t ≈ 20 us       ePWM3 = 0 (ZRO) | ePWM4 = 1500 (PRD) | ePWM1 = 0 (第 3(n+1) 次 ZRO)
                ├─ ePWM3 装载 t ≈ 13 us 写入的新 CMPA
                └─ 下一 50 kHz 采样周期开始（SEQ1 再次触发）
```

---

## 6. 调试与修改约束

1. **修改配置须重新冻结时基**：修改任一路 `Config` 中的频率、死区或调制模式后，须先关闭中断并调用 `EPWM_TimeBase_Freeze()` 冻结 `TBCLKSYNC`，再重新执行模块初始化与 `PowerApp_Start()` 的一次性同步流程。
2. **禁止破坏同步转发链**：`ePWM2` 即使在单独调试逆变器时，也必须保持 `EPWM2ENCLK = 1` 且 `EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN`，否则同步脉冲无法送达 `ePWM3`，`Inverter_Start()` 会因 `TBSTS.SYNCI == 0` 拒绝启动。
3. **验证关注点**：上板实测时建议用示波器核对 `ePWM1` 频率（150 kHz）、`ePWM2` 软启动频率变化（600→300 kHz）、`ePWM3/ePWM4` 载波约 10 μs（180°）相位差，以及 `ADC_SEQ1_IRQn`（20 μs）与 `ADC_SEQ2_IRQn`（20 μs）约 10 μs 错峰触发时刻和各自执行耗时。
