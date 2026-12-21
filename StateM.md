# 整机状态机使用指南

**第一次调试只需运行程序，观察 `microinverter_stateM.State.StateM`。** 默认按时间开环软启动，无需设置采样信号。从进入 `Wait` 算起，约 4 秒后应看到 `MICRO_STATE_RUN`。

> 当前只验证软件流程。即使进入 `Run`，ePWM1～4 也应保持 OST 封锁。调试时保持功率级断电，不要手动清除 OST、使能驱动或修改 PWM 比较值。

## 1. 在 CCS 里跑一遍

1. 在 CCS 中构建当前工程，确认编译了 [microinverter_stateM.c](APP/microinverter_stateM.c)，加载本次生成的 `.out`。
2. 在 [main.c](main.c) 的 `PowerApp_Start();` 这一行设置断点并运行到这里。此时 `PowerApp_Init()` 已完成，Timer1 尚未启动，适合查看或修改初值。
3. 在 **Expressions** 中添加 `microinverter_stateM`，展开 `Config` 和 `State`。若当前作用域找不到这个静态变量，在 `Microinverter_StateM()` 内暂停，展开 `*p` 查看同一对象。
4. 保持默认值，继续运行。若已进入 `Run`，可以按第 2 节先停机再起机，重新观察全过程。

下文的字段名都相对于 `microinverter_stateM`。例如，单独添加运行许可时使用完整表达式 `microinverter_stateM.State.RunEnable`。

### 选择软启动模式

在上述断点处设置 `microinverter_stateM.Config.RiseMode`。要修改默认模式，改 [Microinverter_StateM_Init()](APP/microinverter_stateM.c) 中的 `p->Config.RiseMode` 并重新构建。

| 模式 | 执行函数 | 行为 |
| --- | --- | --- |
| `RISE_OPEN_LOOP`（0，默认） | `StateMRiseOpenLoop()` | 依次推进 Boost、LLC、逆变器的给定，完成后进入 `Run` |
| `RISE_CLOSED_LOOP`（1） | `StateMRiseClosedLoop()` | 函数留空。等待结束后停在 `Rise`，三级给定保持为 0，仍可停机 |

每拍按当前配置选择函数。切换模式前先停机，回到 `Wait` 后再修改，避免沿用上一模式的进度。

### 开环起机时会看到什么

| 从进入 Wait 起算 | `State.StateM` | `State.RiseStep` | 观察 `State.Ref` |
| --- | --- | --- | --- |
| Timer1 首次调用前 | `MICRO_STATE_INIT`（0） | — | 三级均为 0 |
| 0～1.5 s | `MICRO_STATE_WAIT`（1） | — | 三级保持 0，`State.WaitTicks` 累计到 300 |
| 1.5～2.5 s | `MICRO_STATE_RISE`（2） | `RISE_BOOST`（0） | 下标 0 从 0 升至 1，后两级为 0 |
| 2.5～3.0 s | `MICRO_STATE_RISE`（2） | `RISE_LLC`（1） | 下标 1 从 0 升至 1，Boost 保持 1 |
| 3.0～4.0 s | `MICRO_STATE_RISE`（2） | `RISE_INVERTER`（2） | 下标 2 从 0 升至 1，前两级保持 1 |
| 4.0 s 以后 | `MICRO_STATE_RUN`（3） | — | `State.Ref` 为 `[1, 1, 1]` |

`State.Ref` 中的 0～1 只表示斜坡进度，不写入 PWM。每级达到 1 后，下一拍开始下一级。只在 `Rise` 时用 `RiseStep` 判断当前启动级。进入 `Run` 后该字段仍保留最后一级。

## 2. 手动停机、起机和重新起机

在 Expressions 中修改下表的字段。**每次修改后让程序继续运行，至少经过一次 5 ms 中断，再观察结果。** 如果在同一次暂停中把 0 改回 1，状态机就看不到停机请求。

| 想做什么 | 操作 | 预期结果 |
| --- | --- | --- |
| 上电后先不起机 | 在第 1 节的断点处将 `State.RunEnable` 改为 0，再继续运行 | 停在 `Wait`，等待计数为 0 |
| 开始起机 | 将 `State.RunEnable` 改为 1 | 先等待 1.5 s，再从 Boost 开始 |
| 正常停机 | 在 `Rise` 或 `Run` 中将 `State.RunEnable` 改为 0 | 回到 `Wait`，三级给定和计数清零 |
| 重新起机 | 确认已回到 `Wait`，再将 `State.RunEnable` 改为 1 | 从头等待并依次启动三级 |

## 3. 状态没有按预期变化时

当前整机状态机不执行软件保护检测。`PowerApp_Start()` 仍在启动时基前检查四路 OST。运行中若输出意外解封，Timer1 不会再检测并自动重新封锁。

| 现象 | 优先检查 |
| --- | --- |
| 一直停在 `Init` | 确认已继续运行并进入 `PowerApp_Timer1_IRQn()`。如果启动时四路 OST 未全部锁存，`PowerApp_Start()` 会重新封锁并提前返回，Timer1 不会启动。 |
| 一直停在 `Wait` | 检查 `State.RunEnable` 是否连续为 1，观察 `State.WaitTicks` 是否递增。 |
| 一直停在 `Rise` | 检查 `Config.RiseMode`。闭环函数尚未实现。开环时观察 `State.RiseStep` 和 `State.StepTicks`。 |
| 已到 `Run`，没有 PWM 波形 | 符合当前设计。确认 `EPwm1Regs.TZFLG.bit.OST` 至 `EPwm4Regs.TZFLG.bit.OST` 均为 1，三级驱动的 `State.Running` 和逆变器的 `State.AutoStart` 均为 0。 |

## 4. 在程序里使用状态机

工程已经接好以下两处调用，无需在主循环或 ADC 中断中再次调用。

| 调用位置 | 已有调用 |
| --- | --- |
| [PowerApp_Init()](APP/power_app.c)，三级驱动初始化后 | `Microinverter_StateM_Init(GetMicroinverterStateMHandle());` |
| [PowerApp_Timer1_IRQn()](APP/timer1.c)，每 5 ms 一次 | `Microinverter_StateM(GetMicroinverterStateMHandle());` |

`Microinverter_StateM()` 只分派五个状态。软启动模式由 `StateMRise()` 选择，正常停机由 `StateMRise()` 和 `StateMRun()` 各自处理。`StateMErr()` 保留为空函数，目前没有自动进入 `Err` 的路径。

其他模块需要发出命令时，包含 [microinverter_stateM.h](APP/APP_Libraries/microinverter_stateM.h)，通过同一个句柄操作。例如，下面的函数可用于处理一次正常停机请求。

```c
#include "microinverter_stateM.h"

void RequestStop(void)
{
    MicroinverterStateMController *p = GetMicroinverterStateMHandle();
    p->State.RunEnable = 0U;    // 下一拍由状态机处理停机
}
```

恢复运行时写 `p->State.RunEnable = 1U`。

如需调整开环软启动时间，在 `Microinverter_StateM_Init()` 中修改 `Config` 的默认拍数并重新构建。每拍为 5 ms。例如，将 `Config.RampTicks[RISE_BOOST]` 从 200 改为 400，Boost 斜坡就从 1 s 延长到 2 s。
