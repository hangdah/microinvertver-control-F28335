# Boost 开环 SFRA 实测指南（$G_{id}$ 与 $G_{vi}$ 极简手动插拔方案）

本文档提供一份**最简、直接粘代码即可上板试验**的操作手册：在 Boost 单级开环稳态下，先粘贴 3 行代码测出电感电流对象 $G_{id}(s)$，再替换其中 1 行测出电压-电流对象 $G_{vi}(s)$，测完直接删除还原。

> **关联文档**：完整 SFRA 架构、串口协议与全环路测法见 [sfra.md](./sfra.md)；控制架构见 [Control.md](./Control.md)；硬件引脚见 [HW.md](./HW.md)。
> **对应上位机**：HTML 网页版 [sfra/html/launch_sfra_web.bat](../sfra/html/launch_sfra_web.bat) 或 MATLAB GUI 版 [sfra/matlab/launch_sfra_gui.bat](../sfra/matlab/launch_sfra_gui.bat)（均支持双击直接打开、手动按钮保存）。

---

## 一、原理简述：为什么 Boost 开环也能直接测 $G_{vi}$？

在 Boost 开环稳态占空比 $D_0$ 上叠加小信号正弦扰动 $\hat{d}$ 时，电感电流响应为 $\hat{i}_L = G_{id}\hat{d}$，中间母线电压响应为 $\hat{v}_{75} = G_{vd}\hat{d}$。本工程 ADC Pair 1 硬件同步锁存 `A1 = V_75` 与 `B1 = I_L`，零采样时间差：

| 测量目标 | 注入位置 | `SFRA_COLLECT(x, y)` 传参 | MATLAB 算得的 $H = \tilde{Y}/\tilde{X}$ | 说明 |
| --- | --- | --- | --- | --- |
| **$G_{id}(s) = \hat{i}_L / \hat{d}$** | Boost 占空比 | `x = d`（限幅后占空比）<br>`y = p->I_L.ActualValue` | $\hat{i}_L / \hat{d} = G_{id}(j\omega)$ | 自动包含 1 拍数字 PWM 装载延时，可直接用于电流内环整定 |
| **$G_{vi}(s) = \hat{v}_{75} / \hat{i}_L$** | Boost 占空比 | `x = p->I_L.ActualValue`<br>`y = p->V_75.ActualValue` | $\frac{G_{vd}\hat{d}}{G_{id}\hat{d}} = G_{vi}(j\omega)$ | 无需先闭电流环，同步锁存无额外延时，可直接观察极点与 RHPZ |

---

## 二、上电前硬件与安全检查清单

- [ ] **仅接 Boost 级**：后级 LLC（`ePWM2`）与逆变桥（`ePWM3/4`）全程保持 OST 硬件封锁不发波。
- [ ] **75 V 假负载选型**：在 75 V 中间母线端接**纯阻性负载**或电子负载 **CR（恒阻）模式**。
  > **严禁使用电子负载 CV（恒压）模式**：CV 会钳死 `V_75`，导致 $\hat{v}_{75} \approx 0$ 无法测出 $G_{vi}$。
- [ ] **低压限流输入**：输入直流源先设低压（如 `20 ~ 36 V`）并开启电流限制，确保按开环占空比升压后母线电压与电流在安全范围内。
- [ ] **电气隔离串口**：F28335 `GPIO35 (TX)` / `GPIO36 (RX)` / `GND` 通过**隔离 USB-TTL 模块**连接电脑。
- [ ] **传感器标定提示**：当前 [power_config.h](../APP/APP_Libraries/power_config.h) 中 `POWER_CFG_ADC_V75_GAIN` 与 `POWER_CFG_ADC_IL_GAIN` 默认为 `1.0f`。
  - 仅验证“能不能跑通出 Bode 图”时可不填标定：**相位曲线完全准确**，幅值（dB）仅差一个固定常数平移；
  - 若用于正式整定 PI 参数，请先填入实测的 `V_75` 与 `I_L` 标定增益。

---

## 三、一次性基础准备（测 $G_{id}$ 和 $G_{vi}$ 共用）

### 3.1 开启编译开关并核对幅值上限

[APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h) 第 7 节已集中管理 SCI/SFRA 参数，且 `PowerApp_Init()`（初始化）、`power_bg.c`（`PowerBg_SFRATask()` 全速后台轮询）和 `power_state.c`（停机/急停联锁）已预挂载完毕：

1. 将 `POWER_CFG_SFRA_ENABLE` 从 `0U` 改为 **`1U`**（平时为 `0U` 零开销）。
2. 核对 `POWER_CFG_SFRA_MAX_AMP` 默认已是 **`0.03f`**（强制限制占空比扰动不超过 ±3%）。

### 3.2 配置为“仅 Boost 开环运行”（不启 LLC 与逆变）

1. [APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h)：将 `POWER_CFG_STATE_RISE_MODE` 改为 `RISE_OPEN_LOOP`（并确认 `POWER_CFG_BOOST_OPENLOOP_DUTY` 为安全占空比，例如 `0.24f`）。
2. [APP/power_state.c](../APP/power_state.c) → `StateMRiseOpenLoop()` 末尾，在 `if (step == RISE_BOOST)` 分支中**暂时跳过 `LLCDrive_Start()`**，改为直接进入 `RUN`：
   ```c
   if (step == RISE_BOOST)
   {
       p->State.StateM = MICRO_STATE_RUN;  // 临时仅跑 Boost 开环，LLC 与逆变保持 OST 封锁
   }
   ```

---

## 四、第一步：测 $G_{id}(s) = \hat{i}_L / \hat{d}$

### 4.1 粘贴代码

在 [APP/adc.c](../APP/adc.c) 开头补充头文件：

```c
#include "sfra.h"
#include "dcdc_drive.h"
#include "control_math.h"
```

在 `ADC_SEQ1_IRQn()` 中 `DCDCControl_UpdatePWM(GetDCDCControlHandle());` 之后粘贴：

```c
// 仅在上位机启动扫频后才改写占空比，不扫频时完全不干扰上电软启动斜坡
if (GetSFRAHandle()->State.Running != 0U)
{
    float d = ControlMath_Clamp(SFRA_INJECT(GetEPWM1DriveHandle()->Config.Duty), 0.05f, 0.70f);
    EPWM1_SetDuty(d);
    SFRA_COLLECT(d, p->I_L.ActualValue);
}
```

### 4.2 上板操作

1. 在 CCS 中编译并烧录程序。
2. **先不通功率电验证串口**：仅给控制板上电，双击 [sfra/html/launch_sfra_web.bat](../sfra/html/launch_sfra_web.bat)（或 [sfra/matlab/launch_sfra_gui.bat](../sfra/matlab/launch_sfra_gui.bat)）打开上位机，连接对应 COM 口点 **`Test Connect`**，确认收到 `OK,SFRA`。
3. **起机进开环稳态**：给 Boost 加上低压限流直流电，按 `KEY1`（或在 CCS 置 `microinverter_stateM.State.RunEnable = 1`），确认状态机进入 `MICRO_STATE_RUN` 且 `V_75`、`I_L` 稳定。
4. **设置上位机参数并开始扫频**：

| 参数项 | 推荐填值 | 说明 |
| --- | --- | --- |
| `Name` | `boost_gid`（自由命名） | 自动用于图标题与导出文件名，可按需点 `Save` 存成预设 |
| `Mode` | `plant` | 对象测量模式 |
| `fs (Hz)` | **`50000`** | SEQ1 控制中断频率（**不是** 150 kHz 开关频率） |
| `fStart (Hz)` | `50` | 起始频率 |
| `fStop (Hz)` | `10000` | 截止频率（须 `< 0.49 * fs`） |
| `Pts / Dec` | `20` | 每十倍频 20 点 |
| `Amp` | **`0.005`**（首次） | 占空比 ±0.5%，先小幅试探；若曲线毛刺偏大可提到 `0.01 ~ 0.015` |

5. 点击 **`Start Sweep`**，观察示波器电感电流轻微正弦波动和右侧实时 Bode 曲线；异常随时点 **`Stop (S)`** 或按板载 **`KEY2`** 急停。
6. 扫频完成后，点击 **`Save Data (.mat/.csv)`** 和 **`Save PNG`** 手动保存结果。

---

## 五、第二步：改 1 行测 $G_{vi}(s) = \hat{v}_{75} / \hat{i}_L$

### 5.1 修改代码

将 [APP/adc.c](../APP/adc.c) 中刚才粘贴代码的**最后一行删掉**，改为：

```c
// 仅在上位机启动扫频后才改写占空比，不扫频时完全不干扰上电软启动斜坡
if (GetSFRAHandle()->State.Running != 0U)
{
    float d = ControlMath_Clamp(SFRA_INJECT(GetEPWM1DriveHandle()->Config.Duty), 0.05f, 0.70f);
    EPWM1_SetDuty(d);
    SFRA_COLLECT(p->I_L.ActualValue, p->V_75.ActualValue);
}
```

### 5.2 上板操作

1. 重新编译并烧录程序，上电起机进入 Boost 开环稳态 `MICRO_STATE_RUN`。
2. 上位机参数设置：

| 参数项 | 推荐填值 | 说明 |
| --- | --- | --- |
| `Name` | `boost_gvi`（自由命名） | 自动用于图标题与导出文件名 |
| `Mode` | `plant` | 对象测量模式 |
| `fs (Hz)` | **`50000`** | 探针仍在 50 kHz SEQ1 中断内 |
| `fStart (Hz)` | `10` 或 `20` | 向下延展以看清 Boost 低频主极点 |
| `fStop (Hz)` | `5000` 或 `10000` | 足以覆盖右半平面零点（RHPZ）频段 |
| `Pts / Dec` | `20` | 每十倍频 20 点 |
| `Amp` | **`0.005 ~ 0.01`** | 仍为占空比扰动幅值 |

3. 点击 **`Start Sweep`** 扫频，完成后手动点击按钮保存 `.mat/.csv` 与 `.png`。
   > **提示**：测 $G_{vi}$ 时传入的 `x` 是电流 `I_L` 而非占空比本身，左下角若出现 `WARN: clipped` 属于按占空比幅值判定的正常误报，无需理会，直接观察 Bode 曲线光滑度即可。

---

## 六、测完还原清单

试验完成后，按以下 4 步恢复工程原状：

- [ ] 删除 [APP/adc.c](../APP/adc.c) 中 `ADC_SEQ1_IRQn()` 临时粘贴的 `if (GetSFRAHandle()->State.Running != 0U) { ... }` 代码块与新增头文件。
- [ ] 将 [APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h) 改回 `#define POWER_CFG_SFRA_ENABLE 0U`（初始化/后台/急停宏自动零开销展开）。
- [ ] 将 [APP/power_state.c](../APP/power_state.c) 的 `StateMRiseOpenLoop()` 恢复原 `LLCDrive_Start()` 逻辑。
- [ ] 将 [APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h) 的 `POWER_CFG_STATE_RISE_MODE` 恢复为 `RISE_CLOSED_LOOP`。

---

## 七、现场快速排错表

| 现象 | 常见原因 | 处理办法 |
| --- | --- | --- |
| 点 `Test Connect` 无响应 | TX/RX 接反；`POWER_CFG_SFRA_ENABLE` 为 0；未重新烧录 | 对调 GPIO35/36 接线；确认已重新编译烧录 |
| 开始扫频后频繁超时或报格式错 | `SFRA_BACKGROUND()` 误放在 5 ms 节拍内导致 16 字节 RX FIFO 溢出 | 确保 `SFRA_BACKGROUND()` 在 `main.c` 的 `for(;;)` 顶层无节拍门控调用 |
| Bode 曲线毛刺多、相位乱跳 | `Amp` 太小被开关噪声淹没，或负载过轻信噪比不足 | 逐步增大 `Amp`（如 `0.005 → 0.01 → 0.015`），观察示波器纹波达稳态值 2%~5% |
| 测 $G_{vi}$ 时幅值极低且全频段乱跳 | 电子负载误用了 CV 恒压模式钳死了 `V_75` | 切换为纯阻性负载或电子负载 CR 恒阻模式 |
| 测出的谐振频率/穿越频率整体偏了 3 倍 | 上位机 `fs` 误填成了 Boost 开关频率 `150000` | 将 `fs` 改回探针实际执行频率 `50000` |
