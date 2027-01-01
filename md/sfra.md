# 轻量软件频率响应分析（SFRA）开发规划与 Bode 测量指南

本文档规划基于 **TMS320F28335** 微型逆变器工程的 **最简 SFRA（Software Frequency Response Analyzer）** 实现方案，涵盖 **整体架构与 DSP 少计算原则**、**正交解调数学原理**、**DSP 端模块设计**、**SCI-A 串口通信协议**、**MATLAB 上位机架构蓝图** 以及 **Bode 图实战测量步骤（如何挂载、如何插入探针、如何获取与校验数据）**。

> **关联文档**：控制架构与中断调度见 [Control.md](./Control.md)；硬件外设与引脚映射见 [HW.md](./HW.md)；实测记录见 [Test_Result.md](./Test_Result.md)。
> **对应源码**：[APP/sfra.c](../APP/sfra.c)、[APP/APP_Libraries/sfra.h](../APP/APP_Libraries/sfra.h)、[APP/sci.c](../APP/sci.c)、[APP/APP_Libraries/sci.h](../APP/APP_Libraries/sci.h)、[APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h)、[sfra/matlab/](../sfra/matlab/)、[sfra/html/](../sfra/html/)。
> **当前状态**：SCI/SFRA 配置已集中至 `power_config.h` 第 7 节（默认 `POWER_CFG_SFRA_ENABLE = 0U` 零开销），基础初始化（`power_app.c`）、后台全速任务（`power_bg.c` → `PowerBg_SFRATask()`）与停机/急停联锁（`power_state.c`）均已接入，未接入任何闭环探针；实操手册见 [sfra_boost_openloop_guide.md](./sfra_boost_openloop_guide.md)。

---

## 一、设计目标与最简架构原则

### 1.1 为什么不把完整扫频逻辑放进 DSP

本工程采用 F28335（150 MHz FPU32，无 TMU 硬件除法/三角加速），两个 50 kHz ADC 中断（`ADC_SEQ1_IRQn`、`ADC_SEQ2_IRQn`）合计已占用约 50% CPU（`-O2` 下约 `10 μs / 20 μs`）。因此 SFRA 必须遵循 **“DSP 极简实时、MATLAB 集中计算”** 原则：

| 职责项 | DSP 端（F28335） | 上位机端（MATLAB） |
| --- | --- | --- |
| 对数频率表与谐波避让 | 不做 | **承担**（按对象带宽生成频点，避开 50/100 Hz 谐波） |
| 三角步进系数 `k1, k2` | **零三角函数**（不链接 `<math.h>`） | **承担**（双精度计算 `k1 = 2*sin(dTheta/2)^2`, `k2 = sin(dTheta)`） |
| 稳定拍数 `settleN` / 积分拍数 `measN` | 仅做 32 位整数倒计数 | **承担**（按频点与 50/100 Hz 周期自适应计算） |
| 正弦扰动注入 + 正交相关累加 | **承担**（放 `.TI.ramfunc`，约 `0.4 μs/拍`） | 不做 |
| 复数除法、幅值（dB）、相位（unwrap）、PM/GM | 不做（无 `atan2`/`log10`/`sqrt`） | **承担**（双精度计算、削波自检、Bode 绘图与落盘） |
| 串口收发 | 轮询 SCI-A FIFO（**不启 SCI 中断**） | `serialport` 同步收发、超时重试与 `onCleanup` 急停 |

### 1.2 中断耗时与资源预算

- **零侵入开关**：`APP/APP_Libraries/sfra.h` 中默认 `SFRA_ENABLE = 0U`。关闭时 5 个调用宏全部展开为空/透传，**零 Flash、零 RAM、零中断周期开销**。
- **开启后高频 ISR 增量开销**（全部放入 `.TI.ramfunc` 零等待 RAM）：
  - `SFRA_Inject()`：1 次浮点乘加（`value + Amp * SinVal`）。
  - `SFRA_Collect()`：积分阶段 4 次乘加（`SumXI/SumXQ/SumYI/SumYQ`）+ 增量旋转 4 乘 4 加 + 一步牛顿幅值归一 3 乘 1 加 ≈ **15 条 FPU 指令（约 `0.35~0.55 μs` @ 150 MHz）**。
  - 对 50 kHz SEQ1（当前约 `3 μs`）或 SEQ2（当前约 `6 μs`，距 `t = 20 μs` 装载尚有 `~1.8 μs` 裕量）均可安全容纳。
- **不启用 SCI 中断**：SCI-A 全程由主循环后台轮询，绝不抢占 50 kHz 控制中断。

### 1.3 分阶段开发路线图

```mermaid
flowchart LR
    P1["阶段 1（已完成）\n迁入 sfra/sci 至 APP\n精简零三角函数内核\n不改动现有主代码"] --> P2["阶段 2（下一步）\n按本指南编写 MATLAB\n上位机与串口协议层"]
    P2 --> P3["阶段 3（无功率验证）\n开启 SFRA_ENABLE=1\n串口 Ping + 软件一阶\n低通自环 Bode 校验"]
    P3 --> P4["阶段 4（低压实测）\n逐级插入单点探针\n测 Boost G_id/T_i/T_v75\n与逆变 T_i/T_v Bode"]
    P4 --> P5["阶段 5（参数整定）\n对比 PLECS 模型\n整定 PI/QPR 参数\n关闭 SFRA_ENABLE=0"]
```

---

## 二、数学原理与数值精度保障

### 2.1 单频正交解调（Single-Frequency DFT）

设在采样率 $f_s$（周期 $T_s = 1/f_s$）下，向系统注入频率为 $f$（数字角步进 $\Delta\theta = 2\pi f / f_s$）的单频小信号正弦扰动。渡过暂态（`settleN` 拍）进入稳态后，待测两点信号 $x[n]$（激励/误差）与 $y[n]$（响应/反馈）在测量频率 $f$ 处的基波分量可写为：

$$x[n] = A_x \cos(\theta_n + \phi_x) + d_x + \text{harmonics/noise}, \qquad \theta_n = n\Delta\theta$$

展开为同相（$\cos$）与正交（$\sin$）分量：

$$x[n] = (A_x \cos\phi_x)\cos\theta_n - (A_x \sin\phi_x)\sin\theta_n + \cdots$$

DSP 在连续 $N = \text{measN}$ 拍内做四路正交相关累加，完成后后台除以 $N$ 得到归一化均值：

$$X_I = \frac{1}{N}\sum_{n=0}^{N-1} x[n]\cos\theta_n \approx \frac{1}{2}A_x\cos\phi_x, \qquad X_Q = \frac{1}{N}\sum_{n=0}^{N-1} x[n]\sin\theta_n \approx -\frac{1}{2}A_x\sin\phi_x$$

同理可得响应端的 $Y_I, Y_Q$。由此还原对应复相量（$e^{+j\theta_n}$ 约定）：

$$\tilde{X} = A_x e^{j\phi_x} = 2(X_I - j X_Q), \qquad \tilde{Y} = A_y e^{j\phi_y} = 2(Y_I - j Y_Q)$$

因此 MATLAB 端只需一次复数除法即可求得该频点的精确频率响应 $H(j\omega)$（常数因子 `2` 消去）：

$$H(j\omega) = \frac{\tilde{Y}}{\tilde{X}} = \frac{Y_I - j Y_Q}{X_I - j X_Q}$$

- **幅频（dB）**：$|H|_{\text{dB}} = 20\log_{10}|H(j\omega)|$
- **相频（deg）**：$\angle H = \text{unwrap}(\arg H(j\omega)) \cdot \frac{180^\circ}{\pi}$

> **正交抑制特性**：当积分时长 $N T_s$ 覆盖注入频率 $f$ 的整数个周期时，直流偏置（$d_x, d_y$）与 $f$ 的高次谐波积分严格为零；若 $N T_s$ 同时是 **20 ms（50 Hz 整周期）** 或 **10 ms（100 Hz 整周期）** 的整数倍，则逆变 50 Hz 强基波和 100 Hz 母线纹波也会被正交完全抵消。

### 2.2 增量旋转振荡器与低频单精度防退化

常规旋转公式 $s_{n+1} = s_n \cos\Delta\theta + c_n \sin\Delta\theta$ 在高采样率测低频时存在严重的单精度浮点（24 位尾数，$\text{ulp}(1.0) \approx 1.19 \times 10^{-7}$）精度退化：

| 测试频率（$f_s = 50\text{ kHz}$） | $\Delta\theta$ (rad) | $1 - \cos\Delta\theta$ 精确值 | 直接存 `float cos(dTheta)` 相对误差 | 改存 `float k1 = 2*sin^2(dTheta/2)` 相对误差 |
| --- | --- | --- | --- | --- |
| $100\text{ Hz}$ | $1.2566 \times 10^{-2}$ | $7.8955 \times 10^{-5}$ | $0.08\%$ | $< 6 \times 10^{-8}$ |
| $10\text{ Hz}$ | $1.2566 \times 10^{-3}$ | $7.8957 \times 10^{-7}$ | **$\sim 15\%$（严重频偏）** | $< 6 \times 10^{-8}$ |
| $1\text{ Hz}$ | $1.2566 \times 10^{-4}$ | $7.8957 \times 10^{-9}$ | **直接舍入为 `1.0f`（完全失效）** | $< 6 \times 10^{-8}$ |

因此本工程采用 **MATLAB 双精度预计算增量系数 + DSP 增量旋转 + 一步牛顿幅值归一**：

1. MATLAB 计算并下发：
   $$k_1 = 2\sin^2\left(\frac{\Delta\theta}{2}\right) = 1 - \cos\Delta\theta, \qquad k_2 = \sin\Delta\theta$$
2. DSP 在 `SFRA_Collect()` 中迭代（零三角函数、全单精度 FPU）：
   ```c
   sNext = s - k1 * s + k2 * c;
   cNext = c - k1 * c - k2 * s;
   norm  = 1.5f - 0.5f * (sNext * sNext + cNext * cNext);
   s = sNext * norm;
   c = cNext * norm;
   ```
   其中 $1.5 - 0.5 r^2$ 为 $1/\sqrt{r^2}$ 在 $r \approx 1$ 处的一阶牛顿迭代近似，仅用 3 乘 1 加即可将长积分下的模长漂移钳制在 $10^{-7}$ 量级。

---

## 三、DSP 端模块架构与硬件资源说明

### 3.1 模块文件清单

| 文件路径 | 职责 | 关键特性 |
| --- | --- | --- |
| [APP/APP_Libraries/sfra.h](../APP/APP_Libraries/sfra.h) | 句柄结构体、编译开关 `SFRA_ENABLE`（默认 `0U`）与 5 个零侵入宏 | 平时关闭零开销；开启时强制检查 `SCI_COMM_ENABLE == 1U` |
| [APP/sfra.c](../APP/sfra.c) | 增量旋转正弦注入、I/Q 累加、ASCII 指令解析与科学计数法回传 | **不依赖 `<math.h>` 和 `<stdio.h>`**；高频函数位于 `.TI.ramfunc` |
| [APP/APP_Libraries/sci.h](../APP/APP_Libraries/sci.h) | SCI-A 配置常量与轮询收发接口声明 | 默认 `SCIA_LSPCLK_HZ = 37.5 MHz`、`115200 bps` |
| [APP/sci.c](../APP/sci.c) | SCI-A 轮询 FIFO 驱动（`GPIO35` TX / `GPIO36` RX） | 无 SCI 中断；含 `RXERROR` / `RXFFOVF` 自动软复位防锁死 |

### 3.2 硬件引脚与外设兼容性

- **SCI-A 引脚**：`GPIO35`（`SCITXDA` 发送）、`GPIO36`（`SCIRXDA` 接收），与当前已启用的 ePWM1~4、ADC 8 通道、3×3 矩阵键盘、LED1~7 均**无任何引脚冲突**（见 [HW.md](./HW.md)）。
- **时钟核对**：系统 `SYSCLKOUT = 150 MHz`、`LOSPCP = 2`（4 分频）→ `LSPCLK = 37.5 MHz`，与 `sci.h` 中 `SCIA_LSPCLK_HZ` 完全一致。
- **与 `SCIA_Debug` 互斥约定**：开展 SFRA 时**不得**同时调用 `SCIA_Debug_Service()`，避免调试 CSV 帧与 SFRA 协议帧共用同一串口发生混杂。

### 3.3 无锁状态流转与并发安全

```mermaid
stateDiagram-v2
    [*] --> Idle : SFRA_Init() [Running=0, Done=0]
    Idle --> Settling : 后台解析 M 指令通过\n最后置 Running=1 (settleN > 0)
    Idle --> Measuring : 后台解析 M 指令通过\n最后置 Running=1 (settleN == 0)
    Settling --> Measuring : ISR 计满 settleN 拍\nSampleCount=0, Measuring=1
    Measuring --> DonePending : ISR 计满 measN 拍\nRunning=0, Done=1
    DonePending --> Idle : 后台发送 R 帧后\nDone=0
    Settling --> Idle : 收到 S 指令或停机联锁\nSFRA_Stop()
    Measuring --> Idle : 收到 S 指令或停机联锁\nSFRA_Stop()
```

- **单向无锁交接**：后台先置 `Running = 0`，完成 `FreqId / Amp / OneMinusCos / SinStep / SettleSamples / MeasureSamples` 与累加器清零后，最后一条指令才置 `Running = 1`；ISR 计满 `measN` 后先清 `Running = 0` 再置 `Done = 1`，后台见到 `Done == 1` 时 ISR 已彻底停止读写累加器，无需关中断即可保证数据一致性。
- **参数集中管理**：SCI 与 SFRA 的开关、波特率、`LSPCLK` 与 `MaxAmp` 均已统一归口至 [APP/APP_Libraries/power_config.h](../APP/APP_Libraries/power_config.h) 第 7 节（`POWER_CFG_SCI_*` / `POWER_CFG_SFRA_*`）。

---

## 四、SCI-A 串口通信协议规范

### 4.1 物理层与帧格式

- **串口参数**：`115200 bps`、`8` 数据位、无校验（`N`）、`1` 停止位（`1`），无硬件流控。
- **帧封装**：纯 ASCII 文本行，字段间用英文逗号 `,` 分隔；下行以 `\n`（兼容 `\r\n`）结束，上行统一以 `\r\n` 结束。单行指令上限 `95` 字节。

### 4.2 命令集定义（MATLAB → DSP）

| 命令 | 格式示例 | 字段含义 | DSP 行为与即时回复 |
| --- | --- | --- | --- |
| **握手检测** (`P`) | `P\n` | 无参数 | 检测串口链路与后台轮询存活；立即回复 `OK,SFRA\r\n` |
| **立即停止** (`S`) | `S\n` 或 `STOP\n` | 无参数 | 立即调用 `SFRA_Stop()` 停止注入（`Amp=0, Running=0`）；立即回复 `OK,STOP\r\n` |
| **单频点测量** (`M`) | `M,12,7.89568e-07,1.25664e-03,0.02,5000,50000\n` | `<id>`: 频点序号 `0~65535`<br>`<k1>`: $2\sin^2(\Delta\theta/2)\in(0,2)$<br>`<k2>`: $\sin(\Delta\theta)\in(0,1]$<br>`<amp>`: 注入幅值（DSP 硬限幅至 `[0, MaxAmp]`）<br>`<settleN>`: 稳定等待拍数（可为 `0`）<br>`<measN>`: 积分拍数（须 `> 0`） | 参数合法则静默启动测量，计满后回复 `R` 帧；参数非法则立即回复 `E` 帧不盲等 |

### 4.3 响应帧定义（DSP → MATLAB）

| 响应类型 | 格式示例 | 含义 |
| --- | --- | --- |
| **握手确认** | `OK,SFRA\r\n` | 响应 `P`，表示串口与 SFRA 后台就绪 |
| **停机确认** | `OK,STOP\r\n` | 响应 `S`，表示扰动已清零停止 |
| **单频点结果** | `R,12,-1.23456e-03,9.87654e-03,4.56789e-02,-2.34567e-02\r\n` | 序号 `12` 测量完成，依次为归一化后的 `XI, XQ, YI, YQ`（6 位有效数字科学计数法） |
| **错误回复** | `E,12,2\r\n` | 序号 `12` 指令被拒：`code=1` 格式错误、`code=2` 步进 `k1/k2` 超界、`code=3` `measN==0` |

### 4.4 通信交互时序图

```mermaid
sequenceDiagram
    participant ML as MATLAB 上位机
    participant DSP as F28335 (主循环 + 50kHz ISR)

    ML->>DSP: P\n
    DSP-->>ML: OK,SFRA\r\n

    loop 对每个频点 id = 1 .. N_freq
        ML->>ML: 计算 dTheta, k1, k2, settleN, measN
        ML->>DSP: M,id,k1,k2,amp,settleN,measN\n
        Note over DSP: 校验参数 -> 置 Running=1<br/>ISR 注入 settleN 拍 + 累加 measN 拍
        alt 测量正常完成
            DSP-->>ML: R,id,XI,XQ,YI,YQ\r\n
            ML->>ML: 校验 id 一致 -> 算 H(jw) 与激励有效幅值
        else 参数错误
            DSP-->>ML: E,id,code\r\n
            ML->>ML: 记录错误并终止或调整参数
        else 等待超时 (串口丢包/噪声干扰)
            ML->>DSP: S\n
            DSP-->>ML: OK,STOP\r\n
            ML->>ML: 最多重试 2 次，仍失败则安全中止
        end
    end

    ML->>DSP: S\n
    DSP-->>ML: OK,STOP\r\n
```

### 4.5 串口通信关键避坑指南

1. **严防 16 字节 RX FIFO 溢出（极重要）**：
   - `115200 bps` 下每字节约 `86.8 μs`，F28335 16 级接收 FIFO 仅能缓存 **`1.39 ms`**。
   - 一条 `M,...\n` 指令约 `45~65` 字节（传输时长 `~4~5.5 ms`）。
   - **因此 `SFRA_BACKGROUND()` 绝对不能放在 `PowerBg_Task()` 的 `Timer1_ConsumeTick()`（5 ms 节拍）判断之后**，必须放在 `main.c` 的 `for(;;)` 主循环无节拍门控处（或在 `PowerBg_Task()` 开头 `Timer1_ConsumeTick()` 之前）全速非阻塞轮询。
2. **功率噪声下的串口自恢复**：
   - `APP/sci.c` 的 `SCIA_TryReceiveByte()` 已加入 `RXERROR` / `RXFFOVF` 硬件错误检测与自动 `SWRESET` 复位；若干扰导致半条指令残缺，DSP 收到换行后返回 `E,0,1\r\n`，MATLAB 收到 `E` 帧或超时后发 `S\n` 并重发该频点即可平滑恢复。
3. **幅值双重安全保护**：
   - MATLAB 端配置默认小幅值，DSP 端 `sfra_controller.Config.MaxAmp` 做最终硬限幅，同时急停与停机路径调用 `SFRA_STOP()`，确保任何故障都不会持续向功率级注入正弦。

---

## 五、上位机架构与使用说明（MATLAB + HTML 双上位机，已实现）

上位机统一存放在根目录 `sfra/` 下，提供 **HTML（Web Serial 零安装秒开版）** 与 **MATLAB（无缝对接离线分析版）** 两套上位机，共用完全相同的 DSP 串口协议，均支持 **`Test Connect` 直观握手**、**自由命名 + 可选保存自定义预设（也可不保存直接开扫）** 以及**手动按钮保存、绝不自动写盘**：

### 5.1 目录与模块划分

```text
sfra/
├─ html/                     HTML Web Serial 独立上位机（零 CDN、零 Python/MATLAB 依赖）
│  ├─ index.html             单文件上位机：Web Serial 串口 + Test Connect、自由命名与 localStorage 自定义预设、英文高清 Canvas Bode（悬停读数）、手动 Save CSV/PNG、Load Ref CSV 叠图、中文 Help (?)、Offline Demo
│  └─ launch_sfra_web.bat    Windows 双击启动器：调用自带 PowerShell 起本地 127.0.0.1:18335 并自动拉起浏览器启用 Web Serial
└─ matlab/                   MATLAB 纯基础版上位机（R2019b+ serialport，零 Control System Toolbox 依赖）
   ├─ sfra_gui.m             独立上位机 GUI：串口选择/Test Connect/自由命名与自定义预设/启停/Offline Demo/中文 Help (?)/手动按钮保存
   ├─ launch_sfra_gui.bat    Windows 双击/命令行启动脚本：不打开 MATLAB 桌面直接拉起上位机，关闭窗口自动退出
   ├─ sfra_run.m             脚本方式主入口：默认关闭自动保存，扫频后通过 Bode 图窗按钮手动保存
   ├─ sfra_presets.m         默认起步配置与 user_presets.json 自定义预设读写管理（支持 save / list / delete）
   ├─ sfra_plan_freqs.m      扫频计划生成器：对数布点、50/100 Hz 谐波避让、20 ms 整周期对齐、双精度 k1/k2、自适应拍数
   ├─ sfra_comm.m            SCI-A 串口通信封装：打开/握手/单频点下发/id 校验/E 错误码/重试/onCleanup 安全急停
   ├─ sfra_postprocess.m     复数响应 H(jw)、dB/unwrap 相位、对数插值 PM/GM/fc 计算与分类型削波自检
   ├─ sfra_plot_bode.m       英文标注 Bode 绘图（含右上角手动 Save Data / Save PNG 按钮，支持叠加理论模型）
   └─ sfra_selftest.m        无硬件离线自检脚本：单精度仿真 F28335 旋转内核与 50 Hz 强基波抵消，上板前一键验证
```

**快速运行**：
1. **HTML 网页上位机（秒开，推荐日常调板）**：使用 Chrome 或 Edge，双击 [sfra/html/launch_sfra_web.bat](../sfra/html/launch_sfra_web.bat)（或将 [sfra/html/index.html](../sfra/html/index.html) 部署至 HTTPS / GitHub Pages），点击 **Connect** → **Test Connect** 测试连接，填好 **Name** 和参数（可按需点 **Save** 存为预设，也可不存直接扫），点击 **Save CSV** 导出的文件可直接用 MATLAB `readtable()` 读取分析。
2. **MATLAB 图形上位机（不打开 MATLAB 桌面）**：确保 MATLAB `bin` 目录已加入 Windows `PATH`，直接双击 [sfra/matlab/launch_sfra_gui.bat](../sfra/matlab/launch_sfra_gui.bat)（或在终端执行 `.\sfra\matlab\launch_sfra_gui.bat`），支持自定义预设保存至 `sfra/matlab/user_presets.json`（已被 `.gitignore` 忽略）及手动导出 `.mat/.csv/.png`，关闭窗口自动退出后台 MATLAB。
3. **MATLAB 无硬件离线自检与脚本模式**：在 MATLAB 中切换至 `sfra/matlab/` 执行 `sfra_selftest`（或终端执行 `matlab -batch "cd('sfra/matlab'); sfra_selftest"`）；也可修改 [sfra_run.m](../sfra/matlab/sfra_run.m) 顶部配置运行。默认推荐保存目录 `sfra/matlab/results/` 已被 `.gitignore` 忽略。

### 5.2 核心模块详细设计逻辑

#### 1. 扫频计划生成器（`sfra_plan_freqs.m`）

输入：`fs`、`f_start`、`f_stop`、`pts_per_dec`（推荐 `15~25` 点/十倍频）、`amp`（支持分段幅值，例如高频衰减大时略增幅值）、`avoid_line_freq`（是否避开 50/100 Hz 谐波）。

- **步进系数（双精度）**：
  $$\Delta\theta = \frac{2\pi f}{f_s}, \qquad k_1 = 2\sin^2\left(\frac{\Delta\theta}{2}\right), \qquad k_2 = \sin(\Delta\theta)$$
- **工频谐波避让策略**：
  - 测 Boost $V_{75}$ 环（带逆变负载时含 100 Hz 纹波）：若某频点落入 $100m \pm 3\text{ Hz}$（$m=1,2,3$），将其微偏移避开。
  - 测逆变环（离网 50 Hz 基波）：避开 $50m \pm 2\text{ Hz}$（$m=1,3,5,7$）。
- **自适应 `settleN` 与 `measN` 规划原则**：
  - 通用整周期规则：设单频点期望稳定周期数 $K_{\text{settle}}$（建议 `5~10` 周期，且总时长不低于 `20 ms`）和积分周期数 $K_{\text{meas}}$（建议 `10~50` 周期，且总时长不低于 `50~100 ms` 以压制开关噪声，低频上限可限 `1~2 s`）：
    $$\text{settleN} = \max\left(\text{round}\left(K_{\text{settle}}\frac{f_s}{f}\right),\ \text{round}(0.02 f_s)\right)$$
    $$\text{measN} = \text{round}\left(K_{\text{meas}}\frac{f_s}{f}\right) \quad \text{（至少满足整周期且 }\text{measN} \ge 0.05 f_s\text{）}$$
  - **逆变带 50 Hz 基波时的强抗干扰技巧（关键）**：
    - 令每个测试频点 $f$ 对齐到 **50 Hz 基波分辨率的整数倍，或者直接强制 `measN` 为 `1000` 拍（`20 ms`）的整数倍**，同时将频率微调到 $f_{\text{actual}} = \frac{M}{\text{measN}} f_s$（$M$ 为非 `50 Hz` 谐波整数）。
    - 这样在 `measN` 拍内，注入频率 $f_{\text{actual}}$ 与 50 Hz 及其全部谐波同时满足**严格整数周期**，正交积分对 50 Hz 强基波（311 V 峰值！）实现理论无穷大抑制，只需很小的扰动幅值即可测出干净 Bode 图！

#### 2. 串口会话与异常安全层（`sfra_comm.m`）

- 使用 MATLAB `serialport(port, 115200)`，`configureTerminator(s, "CR/LF")`，`flush(s)` 清空残余缓冲。
- **强制注册 `onCleanup`**：在入口函数开头绑定清理回调——无论用户按 `Ctrl+C` 还是中途报错，自动向 DSP 发送 `S\n` 停止注入并释放串口对象，防止扰动残留。
- **动态超时计算**：每个频点单独设置读取超时：
  $$T_{\text{timeout}} = 2.0 \times \frac{\text{settleN} + \text{measN}}{f_s} + 1.0\text{ s}$$
- **逐点校验与重试**：解析返回的 `R,<id>,<XI>,<XQ>,<YI>,<YQ>`，严格核对返回的 `<id>` 等于当前发送的 `id`；收到 `E` 帧则立即解析错误码并中止；超时则发 `S\n` 清态后最多重试 2 次。
- **在线进度与实时预览**：每测完 1 个频点即在命令行打印 `f, |H|(dB), phase(deg), X_amp/amp` 并在实时图中追加 1 个点，方便在异常时立刻按 `Ctrl+C` 叫停。

#### 3. 后处理、裕度提取与数据可信度自检（`sfra_postprocess.m`）

- **复数频率响应**：`H = (YI - 1i * YQ) ./ (XI - 1i * XQ);`
- **幅频与相频**：
  - `mag_dB = 20 * log10(abs(H));`
  - `phase_deg = unwrap(angle(H)) * (180 / pi);`（按环路先对齐低频初相至合理区间，如 `(-360, 0]` 或 `[-180, 180]`）
- **稳定裕度自动计算**（对开环增益 $T(j\omega)$）：
  - 穿越频率 $f_c$：对 `mag_dB` 过 `0 dB` 处做对数频率线性插值，读取相位裕度 $\text{PM} = 180^\circ + \angle T(j2\pi f_c)$。
  - 相位穿越频率 $f_{180}$：对 `phase_deg` 过 `-180°` 处插值，读取增益裕度 $\text{GM} = -|T(j2\pi f_{180})|_{\text{dB}}$。
- **有效激励幅值与削波自检（重要）**：
  - 当测试开环对象（直接采集占空比 `x`）或检查参考端注入时，激励基波实测幅值为 $A_{x,\text{meas}} = 2\sqrt{X_I^2 + X_Q^2}$。
  - 若 $A_{x,\text{meas}}$ 明显小于设定的 `amp`（例如 `< 0.8 * amp`），说明控制量触及了限幅器发生削波非线性，该频点需标记为警告并调小 `amp` 重测；若 $A_{x,\text{meas}}$ 或 $A_{y,\text{meas}}$ 接近 ADC 量化底噪，说明激励过小需适当加大 `amp`。

#### 4. 绘图与归档规范（`sfra_plot_bode.m`）

- **英文标注规范**（遵循仓库约定）：所有 MATLAB 图中的 `title`、`xlabel`（`Frequency (Hz)`）、`ylabel`（`Magnitude (dB)` / `Phase (deg)`）、`legend`（如 `Measured SFRA`、`PLECS Model`、`Analytical Model`）一律使用英文。
- **双格式保存**：每次扫频自动以时间戳保存 `.mat`（完整结构体：工况、参数、原始 `XI/XQ/YI/YQ`、`H`、裕度）与 `.csv`（`freq_Hz, mag_dB, phase_deg, XI, XQ, YI, YQ`），便于后续复现分析与导入 `md/Test_Result.md`。

---

## 六、Bode 图实测全流程：如何挂载、如何插入、如何获取值

> **安全红线**：
> 1. 同一时刻全工程**只能挂载 1 对** `SFRA_INJECT` / `SFRA_COLLECT` 探针，严禁在多个 ISR 或多个环路同时调用！
> 2. 每次切换测试环路前，务必按新注入点的物理量纲修改 [APP/sfra.c](../APP/sfra.c) 中的 `sfra_controller.Config.MaxAmp`！
> 3. 首次测试须遵循：**无功率软件自环验证 → 低压限流单频点试探 → 全频段扫频**，切勿直接满压满载扫频。

### 6.1 第一步：启用开关与基础挂载（3 处，各 1 行）

> 当前阶段主代码未修改；当你准备上板做扫频实验时，只需临时加入以下 3 处挂载点，实验结束后把 `SFRA_ENABLE` 改回 `0U`（或回退临时改动）即可恢复零开销。

1. **开启编译开关**：在 CCS 工程预定义宏中添加 `SFRA_ENABLE=1`（或在 `APP/APP_Libraries/sfra.h` 中将 `SFRA_ENABLE` 改为 `1U`）。
2. **初始化挂载**（`APP/power_app.c` 的 `PowerApp_Init()` 末尾）：
   ```c
   #include "sfra.h"
   // 在 PowerApp_Init() 中 Timer1_Init() 之后：
   SFRA_INIT();
   ```
3. **主循环全速轮询挂载**（`main.c` 主循环中，或 `APP/power_bg.c` 的 `PowerBg_Task()` 中 `if (Timer1_ConsumeTick() == 0U)` **之前**）：
   ```c
   // 推荐放在 main.c 主循环，与 PowerBg_Task() 并列，确保 16 字节 RX FIFO 不被 5 ms 节拍拖溢：
   for (;;)
   {
       SFRA_BACKGROUND();
       PowerBg_Task();
   }
   ```
4. **停机与急停联锁挂载**（`APP/power_state.c` 的 `StateMDisableAll()` 与 `Microinverter_StateM_EmergencyStop()`）：
   ```c
   SFRA_STOP();   // 功率级封锁或急停时立刻终止正弦扰动注入
   ```

### 6.2 第二步：小信号注入原理与如何选择 `(x, y)`

在任意负反馈闭环系统中，于参考端注入小信号扰动 $r_{\text{inj}} = r_0 + \hat{r}$：

```mermaid
flowchart LR
    R0["稳态给定 r0"] --> SUM_INJ(("+"))
    PERT["SFRA_INJECT\n+ A·sin(θ)"] --> SUM_INJ
    SUM_INJ -- "r_inj" --> SUM_ERR(("+ / -"))
    SUM_ERR -- "误差 x = r_inj - y" --> CTRL["控制器 C(s)"]
    CTRL -- "控制量 u" --> PLANT["被控对象 G(s)"]
    PLANT -- "反馈 y" --> OUT["输出 y"]
    OUT --> SUM_ERR
```

由小信号线性关系直接得到两种经典测法（**完全无需断开闭环**）：

| 测量目标 | 注入位置 | 传给 `SFRA_COLLECT(x, y)` 的参数 | MATLAB 算得的 $H = \tilde{Y}/\tilde{X}$ |
| --- | --- | --- | --- |
| **开环环路增益 $T(s) = C(s)G(s)$**（看 PM/GM/$f_c$） | 参考端 `r` | `x = r_inj - y`（环路误差），`y = y`（反馈） | $H = \frac{\hat{y}}{\hat{r}_{\text{inj}} - \hat{y}} = C(s)G(s) = T(s)$ |
| **闭环频率响应 $T_{cl}(s)$**（看闭环带宽/谐振峰） | 参考端 `r` | `x = r_inj`（注入后参考），`y = y`（反馈） | $H = \frac{\hat{y}}{\hat{r}_{\text{inj}}} = \frac{T(s)}{1 + T(s)}$ |
| **被控对象特性 $G(s)$**（辨识物理对象模型） | 控制器输出端 `u` | `x = u_clamped`（限幅后实际控制量），`y = y`（对象输出） | $H = \frac{\hat{y}}{\hat{u}} = G(s)$（闭环下依然精确成立！） |

> **关键细节**：
> - `SFRA_INJECT` 与 `SFRA_COLLECT` 必须**在同一拍内配对调用**，且 `SFRA_INJECT` 在前、`SFRA_COLLECT` 在后（`SFRA_Collect` 在末尾推进相位到下一拍）。
> - 在**被控对象 $G(s)$ 测量**中，若在当前拍注入新占空比 $u[n]$ 并同时采集本拍 ADC 电流 $y[n]$，由于 PWM 影子寄存器在下一周期才生效，实测结果天然包含该数字控制环路的 1 拍控制延迟（这正好与离散控制器实际看到的被控对象一致！）。

### 6.3 第三步：本工程五大典型环路精确探针插入位置

以下所有代码片段均严格对齐当前源码函数与变量名：

#### 场景 1：Boost 开环被控对象 $G_{id}(s) = \hat{i}_L / \hat{d}$（最推荐首测）

- **所在文件**：[APP/dcdc_control.c](../APP/dcdc_control.c) → `DCDCControl_Compute()` 末尾（单电流环或两级闭环稳态下均可，无需断环）。
- **采样频率**：`fs = 50000 Hz`（SEQ1）。
- **推荐配置**：`MaxAmp = 0.03f`（占空比 ±3%），扫频范围 `50 Hz ~ 10 kHz`，测试幅值先从 `0.005 ~ 0.01` 起步。
- **探针插入方式**（替换原 `p->State.Duty = DCDCPI_ComputeWithFF(...)` 一行）：
  ```c
  float dutyRaw = DCDCPI_ComputeWithFF(&p->Loop.ILoop, iRef - iL, dff);
  float dutyInj = SFRA_INJECT(dutyRaw);
  p->State.Duty = ControlMath_Clamp(dutyInj, p->Loop.ILoop.OutMin, p->Loop.ILoop.OutMax);
  SFRA_COLLECT(p->State.Duty, iL);   // x = 限幅后真实占空比，y = 电感电流 I_L
  ```
- **开环模式备选**：若尚未投入电流闭环，处于 `RISE_OPEN_LOOP` 的 `RUN` 态，可在 `APP/adc.c` 的 `ADC_SEQ1_IRQn()` 中读取固定开环占空比 `d0 = GetEPWM1DriveHandle()->Config.Duty`，执行 `dInj = ControlMath_Clamp(SFRA_INJECT(d0), 0.05f, 0.70f); EPWM1_SetDuty(dInj); SFRA_COLLECT(dInj, p->I_L.ActualValue);`。

#### 场景 2：Boost 电感电流内环开环增益 $T_i(s)$

- **所在文件**：[APP/dcdc_control.c](../APP/dcdc_control.c) → `DCDCControl_Compute()` 电流内环处（单电流环 `DCDC_MODE_CURRENT_LOOP` 稳态下实测最佳）。
- **采样频率**：`fs = 50000 Hz`（SEQ1）。
- **推荐配置**：`MaxAmp = 0.3f`（单位 A，约额定电流 5%~10%），扫频范围 `50 Hz ~ 10 kHz`。
- **探针插入方式**：
  ```c
  float iRefInj = SFRA_INJECT(iRef);
  float iErr = iRefInj - iL;
  dff = DCDCControl_CalcDutyFF(p, vIn, v75);
  p->State.DutyFF = dff;
  p->State.Duty = DCDCPI_ComputeWithFF(&p->Loop.ILoop, iErr, dff);
  SFRA_COLLECT(iErr, iL);            // 开环增益 T_i(s) = I_L / (iRefInj - I_L)
  // 若改测闭环响应 T_cl,i(s)，将上一行改为：SFRA_COLLECT(iRefInj, iL);
  ```

#### 场景 3：Boost $V_{75}$ 电压中环开环增益 $T_{v75}(s)$

- **所在文件**：[APP/dcdc_control.c](../APP/dcdc_control.c) → `DCDCControl_Compute()` 的 `V75LoopDivider` 分频块内部（`DCDC_MODE_DUAL_LOOP` 稳态，**测试期间建议保持 `V400LoopEnable = 0` 以避免外外环拉偏 `V75Ref`**）。
- **采样频率**：**`fs = 5000 Hz`**（SEQ1 10 分频！MATLAB 必须填 `fs = 5000`）。
- **推荐配置**：`MaxAmp = 2.0f`（单位 V，75 V 的 ~2.5%），扫频范围 `5 Hz ~ 1 kHz`（带逆变负载时避开 100 Hz 谐波）。
- **探针插入方式**（位于 `if (++p->State.V75LoopCount >= p->Config.V75LoopDivider)` 块内）：
  ```c
  float v75RefInj = SFRA_INJECT(p->State.V75Ref);
  float v75Err = v75RefInj - p->State.V75;
  p->Loop.V75Loop.OutMax = p->State.IRefLimit;
  p->State.IRef = DCDCPI_Compute(&p->Loop.V75Loop, v75Err);
  p->State.ILimitActive = (p->State.IRef >= p->Loop.V75Loop.OutMax) ? 1U : 0U;
  SFRA_COLLECT(v75Err, p->State.V75); // 开环增益 T_v75(s) = V_75 / (v75RefInj - V_75)
  ```

#### 场景 4：逆变器电流内环开环增益 $T_{i,\text{inv}}(s)$

- **所在文件**：[APP/inverter_control.c](../APP/inverter_control.c) → `InverterControl_Compute()` 第 6 步电流内环处。
- **采样频率**：`fs = 50000 Hz`（SEQ2）。
- **推荐配置**：`MaxAmp = 0.5f`（单位 A），扫频范围 `100 Hz ~ 8 kHz`（避开 50 Hz 奇次谐波，且 `measN` 取 `1000` 拍整数倍）。
- **探针插入方式**：
  ```c
  float iRefInj = SFRA_INJECT(iRef);
  float iErr = iRefInj - iLInv;
  iLoopOut = p->Config.ILoopKp * iErr;
  SFRA_COLLECT(iErr, iLInv);         // 逆变电流内环开环增益 T_i_inv(s)
  ```

#### 场景 5：逆变器电压外环开环增益 $T_{v,\text{inv}}(s)$

- **所在文件**：[APP/inverter_control.c](../APP/inverter_control.c) → `InverterControl_Compute()` 第 4 步 QPR 电压外环处。
- **采样频率**：`fs = 50000 Hz`（SEQ2）。
- **推荐配置**：`MaxAmp = 10.0f`（单位 V，311 V 峰值的 ~3%），扫频范围 `20 Hz ~ 3 kHz`；**强烈建议 MATLAB 启用 50 Hz 整周期对齐（`measN` 为 `1000` 的整数倍）**并避开 `50 Hz`、`150 Hz`、`250 Hz` 等基波/奇次谐波。
- **探针插入方式**：
  ```c
  float vRefInj = SFRA_INJECT(vRef);
  float vErr = vRefInj - vOut;
  qprOut = InverterQPR_Compute(&p->Loop.VLoop, vErr);
  SFRA_COLLECT(vErr, vOut);          // 逆变电压外环开环增益 T_v_inv(s)
  ```

### 6.4 第四步：如何获取值与验证数据可信度

#### 方式 A：通过 SCI-A 由 MATLAB 自动获取（推荐主路径）

1. 连接 F28335 `GPIO35 (TX)` / `GPIO36 (RX)` / `GND` 至 USB-TTL 隔离串口模块（**高压实测务必使用电气隔离 USB-TTL 模块，严禁计算机地直接挂高压副边地！**）。
2. 打开 MATLAB 运行扫频主脚本：
   - 先发 `P\n` 确认收到 `OK,SFRA\r\n`；
   - 逐频点下发 `M,<id>,<k1>,<k2>,<amp>,<settleN>,<measN>\n`；
   - 接收 `R,<id>,<XI>,<XQ>,<YI>,<YQ>\r\n` 并实时计算 `H`、绘制 Bode 图、保存 `.mat` / `.csv`。

#### 方式 B：通过 CCS Expressions 窗口离线辅助观测

在 CCS 调试界面添加观察表达式 `sfra_controller`（或在其 `SFRA_Init` 处绑定到全局调试视图），可实时核查：
- `sfra_controller.State.Running`：单频点运行中为 `1`，满拍停止为 `0`。
- `sfra_controller.State.SampleCount` / `MeasureSamples`：实时观察当前测量进度。
- `sfra_controller.State.SumXI` / `SumXQ` / `SumYI` / `SumYQ`：单频点刚结束且串口尚未发出前（或暂停观察时）可核对原始累加值。

#### 上功率电前的“无功率一阶低通软件自环”校验（强烈推荐）

在首次联调串口与 MATLAB 绘图时，**不要通功率电**。可临时在 50 kHz ISR 中放入一个已知离散一阶低通滤波器测试 `SFRA_INJECT` / `SFRA_COLLECT`：

```c
// 示例：离散一阶低通 y[n] = (1 - a)*y[n-1] + a*x[n]，a = 0.0609 对应 fc ≈ 500 Hz @ 50 kHz
static float ySim = 0.0f;
float xSim = SFRA_INJECT(0.0f);
ySim += 0.0609f * (xSim - ySim);
SFRA_COLLECT(xSim, ySim);
```

用 MATLAB 从 `10 Hz` 扫到 `10 kHz`，检查：
1. 低频增益 `0.00 dB`、相位 `0.0°`；
2. `500 Hz` 处增益约 `-3.01 dB`、相位约 `-45.0°`；
3. 与 MATLAB `freqz(0.0609, [1, -(1-0.0609)], f, 50000)` 理论曲线完全重合（误差 `< 0.1 dB / < 0.5°`）。

通过后再切入真实功率环路，即可 100% 排除符号错误、串口错位、频率换算错误等软件问题。

### 6.5 常见实测异常排查表

| 现象 | 常见原因 | 排查与修正 |
| --- | --- | --- |
| 发 `P\n` 无回复 | 波特率/线序反接；`SFRA_BACKGROUND()` 未放入主循环；`SFRA_ENABLE` 为 0 | 交叉 TX/RX 核查 GPIO35/36；确认 `SFRA_Init()` 已执行 |
| 长指令 `M,...` 频繁回 `E,0,1` 或超时 | `SFRA_BACKGROUND()` 被放在 `PowerBg_Task()` 的 5 ms 门控之后导致 16 字节 RX FIFO 溢出 | 将 `SFRA_BACKGROUND()` 移至 `main.c` 主循环或 `Timer1_ConsumeTick()` 之前 |
| 实测幅值整体偏低、波形发毛 | `amp` 过大导致 PWM/积分限幅削波，或 `amp` 过小被开关噪声淹没 | 查看 MATLAB 自检比值 $2\sqrt{X_I^2+X_Q^2}/\text{amp}$；用示波器观察被测信号叠加纹波控制在稳态值的 2%~5% |
| 相位比理论多滞后 $360^\circ f T_s$ | `SFRA_INJECT` 与 `SFRA_COLLECT` 顺序反了，或测开环对象时包含了正常的数字控制 1 拍 PWM 装载延迟 | 确认 `INJECT` 在 `COLLECT` 之前；若测 $G(s)$，理论模型需补上 $e^{-j\omega T_d}$ 数字延时期望 |
| `V_75` 或逆变环在 50/100 Hz 附近剧烈跳点 | 工频基波或 100 Hz 二倍频母线纹波泄漏进相关积分 | 避开 50/100 Hz 及其谐波频点；将 `measN` 对齐 `20 ms`（1000 拍 @ 50 kHz）整数倍 |
| 扫频过程中功率级异常抖动 | 单点幅值过大或临近相位裕度不足的谐振峰 | 立即按 `Ctrl+C`（触发 `onCleanup` 发 `S\n`）或按板载 `KEY2` 硬件急停封锁全部 PWM |

---

## 七、当前主代码未修改声明与后续演进建议

1. **本次未触动任何现有主业务源码**：`main.c`、`APP/power_app.c`、`APP/power_bg.c`、`APP/power_state.c`、`APP/adc.c`、`APP/dcdc_control.c`、`APP/inverter_control.c`、`APP/APP_Libraries/power_config.h` 以及 `.cproject` 均未改动。
2. **CCS 重新构建提醒**：因新增了 `APP/sfra.c` 和 `APP/sci.c`，需在 CCS 中刷新工程并执行 **Project > Build Project** 自动重新生成 `Debug/` 下的 makefile（不要手改 `Debug/` 目录）。
3. **后续正式并入主流程建议**：
   - 待 MATLAB 上位机完成并通过无功率自环校验后，可在 `APP/APP_Libraries/power_config.h` 中增加 `POWER_CFG_SFRA_ENABLE`、`POWER_CFG_SFRA_BAUD`、`POWER_CFG_SFRA_MAX_AMP` 统一集中管理；
   - 按本文第六章 3 处基础挂载点长期保留零开销宏调用（平时 `SFRA_ENABLE = 0U`），需要测 Bode 图时仅临时插入 1 对探针并开启编译宏即可。
