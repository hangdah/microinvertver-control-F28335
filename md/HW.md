# 系统硬件结构与外设引脚说明

本文档基于当前工程源码与底层外设配置，整理 TMS320F28335 微型逆变器（**Boost + LLC + 单相全桥逆变 + LCL 滤波**）的主控资源、三级功率拓扑、PWM/ADC/保护引脚映射及待实测确认的硬件参数。

> **关联文档**：软件架构、ADC 采样触发、中断、控制与软启动设计见 [Control.md](./Control.md)；实验测试记录见 [Test_Result.md](./Test_Result.md)。
> **对应源码**：[main.c](../main.c)、[APP/power_app.c](../APP/power_app.c)、[APP/epwm.c](../APP/epwm.c)、[APP/dcdc_drive.c](../APP/dcdc_drive.c)、[APP/inverter_drive.c](../APP/inverter_drive.c)、[APP/adc.c](../APP/adc.c)、[APP/adc_sample.c](../APP/adc_sample.c)、[APP/led.c](../APP/led.c)、[APP/key.c](../APP/key.c)、[DSP2833x_Libraries/DSP2833x_SysCtrl.c](../DSP2833x_Libraries/DSP2833x_SysCtrl.c)、[DSP2833x_Libraries/DSP2833x_EPwm.c](../DSP2833x_Libraries/DSP2833x_EPwm.c)。

---

## 一、主控芯片与系统时钟树

### 1.1 主控芯片特性

- **芯片型号**：TI **TMS320F28335**（32 位 C28x DSP 内核 + 单精度硬件浮点单元 FPU32）。
- **算力与数学核特性**：主频 **150 MHz**（指令周期 `6.667 ns`），支持硬件单精度乘加（FPU32），**片内无 TMU 硬件除法加速单元**（浮点变量除法由运行时库 `FS$$DIV` 软件迭代实现）。
- **启动与存储布局**：默认采用 **Flash 启动**（`POWER_APP_FLASH_ENABLE = 1`，Flash 存在 5 个等待周期），上电由 `MCU_Init()` 将关键高频中断及控制函数（`.TI.ramfunc` / `ramfuncs`）搬运至片内零等待 RAM 运行。
- **片内模拟内核**：12 位分辨率、0～3.0 V 输入量程、**单 SAR 转换核 + 双采样保持器（S/H-A / S/H-B）**，支持双独立排序器与同步采样模式。

### 1.2 系统时钟树配置

底层时钟由 `InitSysCtrl()`（[DSP2833x_SysCtrl.c](../DSP2833x_Libraries/DSP2833x_SysCtrl.c)）和 [DSP2833x_Examples.h](../Libraries/DSP2833x_common/include/DSP2833x_Examples.h) 定义：

```text
外部晶振 OSCCLK (30 MHz)
  └─ PLL (DSP28_PLLCR = 10, DSP28_DIVSEL = 2 → ×10 / 2) ─→ SYSCLKOUT = 150 MHz (6.667 ns)
        ├─ ePWM1 ~ ePWM4 (HSPCLKDIV = 1, CLKDIV = 1) ────→ TBCLK   = 150 MHz (6.667 ns/tick)
        ├─ CPU Timer1 ───────────────────────────────────→ 150 MHz (5 ms 周期)
        ├─ HISPCP = 0x0001 (÷2) ─────────────────────────→ HSPCLK  = 75 MHz
        │     └─ ADCCLKPS = 3 (÷6), CPS = 0 ─────────────→ ADCCLK  = 12.5 MHz (80 ns/tick)
        └─ LOSPCP = 0x0002 (÷4) ─────────────────────────→ LSPCLK  = 37.5 MHz (SCI-A / SPI-A)
```

---

## 二、三级功率主电路拓扑架构

整机采用 **低压直流输入 → 半桥同步 Boost（75 V 中间母线）→ 隔离型半桥 LLC（400 V 高压母线）→ 单相全桥逆变 + LCL 滤波器（220 Vrms / 50 Hz 交流输出）** 的三级隔离拓扑：

```mermaid
flowchart LR
    VIN["低压直流输入\nV_in, I_in"] --> BOOST["第一级：半桥同步 Boost\nePWM1A(下管) / ePWM1B(上管)\n150 kHz, DT=0.2us\n升压电感电流 I_L"]
    BOOST -- "中间直流母线\nV_75 (~75 V)" --> LLC["第二级：隔离型半桥 LLC\nePWM2A(下管) / ePWM2B(上管)\n600→300 kHz, 固定50%, DT=0.1us\n高频隔离变压器 + 整流滤波"]
    LLC -- "高压直流母线\nV_400 (~400 V)" --> INV["第三级：单相全桥逆变\nePWM3A(HA) / ePWM3B(LA)\nePWM4A(LB) / ePWM4B(HB)\n50 kHz 180°反相(倍频100 kHz), DT=0.3us"]
    INV -- "桥侧电感电流\nI_L_inv" --> LCL["LCL 滤波器\n桥侧电感 + 滤波电容(i_C) + 网侧电感\n输出电流 I_L_out"]
    LCL --> VOUT["单相交流输出\nV_out (离网目标 220 Vrms / 50 Hz)"]
```

### 2.1 第一级：半桥同步 Boost 升压级（低压输入 → 75 V 中间母线）

- **驱动引脚**：`ePWM1A`（`GPIO0`）驱动 **Boost 下管**（Low Side Drive），`ePWM1B`（`GPIO1`）驱动 **Boost 上管**（High Side Drive）。
- **PWM 与死区参数**：定频 **150 kHz**（增减计数，`TBPRD = 500`，周期 `6.667 μs`），高有效互补输出（`DB_ACTV_HIC`），双沿死区 **0.2 μs**（`DBRED = DBFED = 30`）。
- **零占空比电气特性**：当 Boost 占空比给定取整为 `0` 时，通过 `AQCSFRC.CSFA = 1` 在零点强制下管 `ePWM1A` 为低电平（互补上管 `ePWM1B` 可保持高电平）；完全关断上下两管必须依赖 Trip-Zone OST 封锁。
- **采集信号**：输入电压 `V_in`、输入电流 `I_in`、中间母线电压 `V_75`、升压电感电流 `I_L`。

### 2.2 第二级：隔离型半桥 LLC 谐振变换级（75 V → 400 V 高压母线）

- **驱动引脚**：`ePWM2A`（`GPIO2`）驱动 **LLC 半桥下管**（Low Side Drive），`ePWM2B`（`GPIO3`）驱动 **LLC 半桥上管**（High Side Drive）。
- **PWM 与死区参数**：固定 **50% 占空比变频（PFM）**控制（零点置高 `ZRO = SET`、峰值清低 `PRD = CLEAR`，奇偶 `TBPRD` 下死区前占空比恒为 50%），高有效互补输出，双沿死区 **0.1 μs**（`DBRED = DBFED = 15`）。
- **工作频段**：倍频软启动起始于 **600 kHz**（`TBPRD = 125`，周期 `1.667 μs`），平滑降频至稳态谐振目标 **300 kHz**（`TBPRD = 250`，周期 `3.333 μs`），实现原副边电气隔离并将 75 V 升压至 400 V 高压母线。

### 2.3 第三级：单相全桥逆变器 + LCL 滤波器（400 V DC → 220 Vrms / 50 Hz AC）

- **驱动引脚（重点注意 B 桥臂交叉映射）**：
  - **A 桥臂**：`ePWM3A`（`GPIO4`）= **`HA`**（A 桥臂上管），`ePWM3B`（`GPIO5`）= **`LA`**（A 桥臂下管）；
  - **B 桥臂**：`ePWM4A`（`GPIO6`）= **`LB`**（B 桥臂下管），`ePWM4B`（`GPIO7`）= **`HB`**（B 桥臂上管）。
- **PWM 与死区参数**：单桥臂载波 **50 kHz**（增减计数，`TBPRD = 1500`，周期 `20 μs`），双沿死区 **0.3 μs**（`DBRED = DBFED = 45`）；两桥臂载波固定反相 **180°（10 μs）**。
- **调制架构**：默认采用**单极性倍频调制**（`INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ`，全桥差模输出等效开关频率达 **100 kHz**），软件同时兼容普通单极性调制（`INVERTER_MODULATION_UNIPOLAR`）。
- **LCL 滤波器与采样信号**：逆变桥输出接 LCL 滤波器，采样 400 V 母线电压 `V_400`、逆变交流输出电压 `V_out`（离网闭环目标峰值 `311.127 V` = 220 Vrms）、桥侧电感电流 `I_L_inv` 及输出/网侧电感电流 `I_L_out`；两电流严格同步采样，直接做差 `i_C = I_L_inv - I_L_out` 即为滤波电容电流。

---

## 三、ADC 模拟输入分区与 8 路同步采样对

8 路模拟采样信号按**原边低压区**与**副边高压/逆变区**物理隔离划分，并按同步算法需求配成 4 组同步采样对（输入引脚电压范围 0～3.0 V）：

| 同步采样对 | S/H-A (`ADCINA`) | S/H-B (`ADCINB`) | 电气分区 | 硬件排序器与结果寄存器 | 配对目的 |
| --- | --- | --- | --- | --- | --- |
| **Pair 0** | `ADCINA0` = `V_in` | `ADCINB0` = `I_in` | 输入侧（原边低压） | SEQ1 · `ADCRESULT0` / `1` | 同拍锁存输入电压与电流，计算输入功率（保护 / MPPT） |
| **Pair 1** | `ADCINA1` = `V_75` | `ADCINB1` = `I_L` | Boost 级（原边低压） | SEQ1 · `ADCRESULT2` / `3` | 同拍锁存 75 V 中间母线与 Boost 电感电流 |
| **Pair 2** | `ADCINA2` = `V_400` | `ADCINB2` = `V_out` | 高压双电压（副边） | SEQ2 · `ADCRESULT8` / `9` | 同拍拿到母线除法前馈与输出电压；DC-DC 侧复用 `V_400` |
| **Pair 3** | `ADCINA3` = `I_L_inv` | `ADCINB3` = `I_L_out` | 逆变 LCL 双电流（副边） | SEQ2 · `ADCRESULT10` / `11` | 严格同步锁存，直接做差得电容电流 `i_C = I_L_inv - I_L_out` |

---

## 四、F28335 引脚与外设硬件资源总表

| 外设模块 | 物理引脚 | 功能定义 | 主流程启用状态 |
| --- | --- | --- | --- |
| **ePWM1** | `GPIO0` (`EPWM1A`) / `GPIO1` (`EPWM1B`) | Boost 下管 / 上管驱动（150 kHz，死区 0.2 μs） | **已启用**（上电 OST 封锁） |
| **ePWM2** | `GPIO2` (`EPWM2A`) / `GPIO3` (`EPWM2B`) | LLC 半桥下管 / 上管驱动（600→300 kHz，死区 0.1 μs） | **已启用**（上电 OST 封锁） |
| **ePWM3** | `GPIO4` (`EPWM3A`) / `GPIO5` (`EPWM3B`) | 逆变 A 桥臂 `HA`（上管） / `LA`（下管）（50 kHz，死区 0.3 μs） | **已启用**（上电 OST 封锁） |
| **ePWM4** | `GPIO6` (`EPWM4A`) / `GPIO7` (`EPWM4B`) | 逆变 B 桥臂 `LB`（下管） / `HB`（上管）（50 kHz 反相 180°，死区 0.3 μs） | **已启用**（上电 OST 封锁） |
| **ADC** | `ADCINA0`～`A3`、`ADCINB0`～`B3` | 8 路模拟采样通道（0～3.0 V，双排序器同步采样） | **已启用**（双 50 kHz 错峰） |
| **Trip-Zone** | 软件 OST（未使用外部 `TZ1` 引脚） | 四路 ePWM 均配置 `TZCTL.TZA/TZB = TZ_FORCE_LO`，通过软件写 `TZFRC.OST` / `TZCLR.OST` 封锁与解封全部 8 路 PWM | **软件 OST 已启用**；未调用 `InitTzGpio()`，`GPIO12` 保持通用输入用作键盘 `KEY_H1` |
| **CPU Timer1** | 片内定时器 | 5 ms 周期中断（CPU `INT13`），驱动整机状态机并向后台发布 5 ms 节拍 | **已启用**（200 Hz） |
| **3×3 矩阵键盘** | 扫描输出 `GPIO48`～`50`（`L1`～`L3`）；上拉输入 `GPIO12`～`14`（`H1`～`H3`） | 后台 5 ms 非阻塞扫描与消抖（[APP/key.c](../APP/key.c)）：`KEY1` 启动、`KEY2` 硬件急停并锁定在 `ERR`、`KEY3` 复位回 `INIT` 重校零偏 | **已启用**（`Key_Init()`） |
| **板载 LED** | `GPIO68` (`LED1`)、`GPIO67` (`LED2`)、`GPIO66`～`64` (`LED3`～`5`)、`GPIO10`～`11` (`LED6`～`7`) | 低电平点亮；`LED1`/`LED2` 测 SEQ1/SEQ2 中断耗时；`LED3` 指示待机/校准、`LED4` 指示软启动/运行、`LED5` 指示急停锁定/故障 | **已启用**（`LED_Init()`） |
| **预留 ePWM5/6** | `GPIO8`～`11` | 底层保留 `EPWM5_Init()` / `EPWM6_Init()`；注意 `GPIO10/11` 当前已配置为 `LED6/LED7` | 主流程未启用 |
| **预留外部 DAC** | `SPI-A` + `GPIO26` (LOAD) | 驱动片外 8 位 4 通道 DAC 芯片 `TLV5620`（[APP/dac.c](../APP/dac.c)） | 主流程未启用 |
| **预留串口 SCI-A** | `GPIO35` (TX) / `GPIO36` (RX) | 轮询串口调试输出（[APP/sci.c](../APP/sci.c)） | 主流程未启用 |
| **预留外部中断** | `GPIO12` (`XINT1`) / `GPIO13` (`XINT2`)、`GPIO48` | 旧模板按键外部中断（[APP/exit.c](../APP/exit.c)）；与已启用的矩阵键盘共用引脚 | 主流程未启用 |
| **预留 Timer0** | 片内定时器 | `Timer0_Init()` / `Timer0_IRQn()`（[APP/timer0.c](../APP/timer0.c)） | 主流程未启用 |

---

## 五、硬件保护与上电安全机制

1. **先锁存封锁、再切 GPIO 复用**：`EPWM1_Init()`、`EPWM2_Init()`、`Inverter_EPWM3_Init()`、`Inverter_EPWM4_Init()` 均先写入 `TZFRC.bit.OST = 1` 锁存全低封锁，再调用 `InitEPwmXGpio()` 将引脚交给 ePWM 外设，杜绝上电初始化瞬间毛刺。
2. **启动前硬件封锁校验**：`PowerApp_Start()` 在启动全局时基 `TBCLKSYNC = 1` 前，强制检查四路 `TZFLG.bit.OST` 是否全部为 `1`，任一路未锁存则重新封锁并提前返回。
3. **硬件 TZ1 与软件 OST 通路现状**：四路 ePWM 内部配置了 `TZCTL.TZA/TZB = TZ_FORCE_LO`（不使能 TZ 中断 `TZEINT = 0`），当前通过软件写入 `TZFRC.bit.OST` / `TZCLR.bit.OST` 实现封锁与解封；主流程未调用 `InitTzGpio()`，`GPAMUX1.bit.GPIO12 = 0` 时芯片内部未映射的 `TZ1` 默认保持高电平无效态，因此 `GPIO12` 可安全作为矩阵键盘读取线 `KEY_H1` 使用。未来若需接入外部硬件比较器 `TZ1` 封锁，再释放 `GPIO12` 或调整按键引脚。

---

## 六、待确认与待实测硬件清单

以下硬件参数尚未在代码中固化，上高压带载联调前须逐项确认并补充记录：

1. **主功率电路关键参数**：输入直流电压范围与额定功率、Boost 升压电感值与 75 V 中间母线电容容值、LLC 谐振电感/励磁电感/谐振电容与高频变压器匝比、400 V 直流母线电容容值、逆变 LCL 滤波器电感/电容参数。
2. **8 路传感器调理电路标定**：各路模拟前端分压比、霍尔/采样电阻变比、交流偏置电压（如 1.5 V 抬升零点）及信号极性尚未填入 [APP/adc_sample.c](../APP/adc_sample.c)（当前全部为 `Gain = 1.0f, Offset = 0.0f`）。
3. **驱动电路与电平极性**：各级隔离驱动芯片的输入有效电平、米勒钳位/死区需求与 F28335 `DB_ACTV_HIC`、`TZ_FORCE_LO` 配置的一致性。
4. **辅助电源供电依赖**：确认副边采样电路、隔离驱动及 DSP 控制板辅助电源是否独立供电（不依赖 400 V 母线建立），这直接决定闭环软启动方案的可行性。
