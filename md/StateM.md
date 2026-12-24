# 整机状态机使用指南

默认停在 `Wait`。开环模式下，从手动给出运行许可算起约 4 秒后进入 `MICRO_STATE_RUN`。

> 开环软启动逐级解封，直接启动在同一拍解封四路。Boost 零给定时 A 低、B 可持续为高。逆变器零参考幅值时仍有载波开关动作。调试时保持功率级断电，不要手动清除 OST、使能驱动或修改 PWM 比较值。

## 1. 在 CCS 里跑一遍

1. 在 CCS 中构建当前工程，确认编译了 [microinverter_stateM.c](APP/microinverter_stateM.c)，加载本次生成的 `.out`。
2. 在 [main.c](main.c) 的 `PowerApp_Start();` 这一行设置断点并运行到这里。此时 `PowerApp_Init()` 已完成，Timer1 尚未启动，适合查看或修改初值。
3. 在 **Expressions** 中添加 `microinverter_stateM`，展开 `Config` 和 `State`。若当前作用域找不到这个静态变量，在 `Microinverter_StateM()` 内暂停，展开 `*p` 查看同一对象。
4. 继续运行并确认停在 `Wait`。确认功率级断电后按第 2 节手动起机。

下文的字段名都相对于 `microinverter_stateM`。例如，单独添加运行许可时使用完整表达式 `microinverter_stateM.State.RunEnable`。

### 选择启动模式

在上述断点处设置 `microinverter_stateM.Config.RiseMode`。要修改默认模式，改 [Microinverter_StateM_Init()](APP/microinverter_stateM.c) 中的 `p->Config.RiseMode` 并重新构建。

| 模式 | 执行函数 | 行为 |
| --- | --- | --- |
| `RISE_OPEN_LOOP`（0，默认） | `StateMRiseOpenLoop()` | 依次推进 Boost、LLC、逆变器的给定，完成后进入 `Run` |
| `RISE_CLOSED_LOOP`（1） | `StateMRiseClosedLoop()` | 当 `dcdc_control_controller.Config.ControlMode == DCDC_MODE_CURRENT_LOOP` 时，仅解封 Boost 并按 `RampTicks[RISE_BOOST]` 将 `dcdc_control_controller.State.IRef` 线性推升至 `Config.IRefTarget` 后进入 `Run`（LLC 和逆变保持封锁）；双闭环模式仍预留，等待结束后停在 `Rise` 保持封锁 |
| `RISE_DIRECT`（2） | `StateMRiseDirect()` | 进入 `Rise` 后直接按目标启动，不执行斜坡 |

在 `Wait` 且 `State.RunEnable = 0` 时选择模式。`StateMRise()` 每拍读取 `Config.RiseMode`，启动过程中请勿切换模式。

直接启动在 `Rise` 首拍预置 Boost 和 LLC 目标。下一拍同步检查通过后解封四路，逆变器从正弦零点按完整调制度启动，三级 `State.Ref` 均为 1。当前目标为 24% 占空比、300 kHz 和 0.78 调制度。同步失败时撤销许可并保持封锁。

### 开环起机时会看到什么

| 从运行许可生效起算 | `State.StateM` | `State.RiseStep` | 观察 `State.Ref` |
| --- | --- | --- | --- |
| Timer1 首次调用前 | `MICRO_STATE_INIT`（0） | — | 三级均为 0 |
| 0～1.5 s | `MICRO_STATE_WAIT`（1） | — | 三级保持 0，`State.WaitTicks` 累计到 300 |
| 1.5～2.5 s | `MICRO_STATE_RISE`（2） | `RISE_BOOST`（0） | 下标 0 从 0 升至 1，后两级为 0 |
| 2.5～3.0 s | `MICRO_STATE_RISE`（2） | `RISE_LLC`（1） | 下标 1 从 0 升至 1，Boost 保持 1 |
| 3.0～4.0 s | `MICRO_STATE_RISE`（2） | `RISE_INVERTER`（2） | 下标 2 从 0 升至 1，前两级保持 1 |
| 4.0 s 以后 | `MICRO_STATE_RUN`（3） | — | `State.Ref` 为 `[1, 1, 1]` |

Boost 以 `epwm1_drive_controller.Config.Duty × State.Ref[0]` 为在线给定。解封后先保持零给定一拍，再每 5 ms 更新一次。LLC 在 Boost 完成时解封，保持起始周期一拍。LLC 完成时检查 ePWM2/3/4 的 SYNCI 标志。未全部置位则撤销许可并停机。同步就绪后，逆变器从零幅值启动。每级达到 1 后，下一拍开始下一级。只在 `Rise` 时用 `RiseStep` 判断当前启动级。进入 `Run` 后该字段仍保留最后一级。

观察 `epwm2_drive_controller.State.LLCTBPRD`，这是最近提交的周期，默认从 125 增至 250。驱动的 `PWM.TBPRD` 和 `PWM.FrequencyHz` 保留目标值。ePWM2 在零点置高、峰值清低，死区前占空比为 50%。调频时比较值不参与输出。周期线性增加，频率按倒数关系下降。

观察 `inverter_controller.State.AmplitudeScale`，默认每 5 ms 增加 0.005，1 s 到达 1。正弦表已含调制度 0.78，倍频模式保留 0.5 偏置。`ADC_SEQ2_IRQn()` 每 20 μs 调用一次 `Inverter_Step()` 查表，1000 点对应 50 Hz。进入 Run 后继续按完整幅值更新。

### 单 Boost 电流环闭环软启动时会看到什么

将 `microinverter_stateM.Config.RiseMode` 设为 `RISE_CLOSED_LOOP`（1）且将 `dcdc_control_controller.Config.ControlMode` 设为 `DCDC_MODE_CURRENT_LOOP`（1）后，置位 `RunEnable = 1`：

1. 等待 1.5 s（`WaitTicks = 300`）后进入 `MICRO_STATE_RISE`（`RiseStep = RISE_BOOST`）。
2. 首拍仅解封 Boost（`ePWM1`），调用 `DCDCControl_Enable()` 将内环积分器预置为当前占空比、将 `State.IRef` 预置为当前电感电流并记录 `BoostIRefStart`；**LLC（`ePWM2`）和逆变桥（`ePWM3/4`）全程保持 OST 封锁**。
3. 随后 1.0 s（`RampTicks[RISE_BOOST] = 200`）内，`State.Ref[0]` 从 0 升至 1，`dcdc_control_controller.State.IRef` 从 `BoostIRefStart` 线性爬升至 `Config.IRefTarget`，50 kHz `ADC_SEQ1_IRQn()` 仅运行 Boost 电感电流内环控制 `ePWM1` 占空比。
4. 斜坡完成后直接进入 `MICRO_STATE_RUN`（`State.Ref` 为 `[1, 0, 0]`，`RiseStep` 保持 `RISE_BOOST`）。运行中可在 CCS 在线微调 `dcdc_control_controller.State.IRef`（自动限幅在 `[IRefMin, IRefMax]` 内）；Boost 上电实测前必须在输出端接入合适假负载，严禁空载恒流运行。

## 2. 手动停机、起机和重新起机

在 Expressions 中修改下表的字段。**每次修改后让程序继续运行，至少经过一次 5 ms 中断，再观察结果。** 如果在同一次暂停中把 0 改回 1，状态机就看不到停机请求。

| 想做什么 | 操作 | 预期结果 |
| --- | --- | --- |
| 上电后先不起机 | 保持默认值 `State.RunEnable = 0` | 停在 `Wait`，等待计数为 0 |
| 开始起机 | 将 `State.RunEnable` 改为 1 | 等待 1.5 s 后按选定模式启动 |
| 正常停机 | 在 `Rise` 或 `Run` 中将 `State.RunEnable` 改为 0 | 回到 `Wait`，三级给定和计数清零 |
| 重新起机 | 确认已回到 `Wait`，再将 `State.RunEnable` 改为 1 | 重新等待并进入 `Rise` |

## 3. 状态没有按预期变化时

逆变桥任一路 OST 触发后，`ADC_SEQ2_IRQn()` 中的 `Inverter_Step()` 检测到时封锁两桥臂并停止查表更新。任一已启动级跳闸时，状态机在检测到的当拍撤销许可、封锁输出并返回 Wait。每 5 ms 轮询一次，不能代替硬件保护。`PowerApp_Start()` 仍在启动时基前检查四路 OST。运行中若输出意外解封，Timer1 不会再检测并自动重新封锁。

| 现象 | 优先检查 |
| --- | --- |
| 一直停在 `Init` | 确认已继续运行并进入 `PowerApp_Timer1_IRQn()`。如果启动时四路 OST 未全部锁存，`PowerApp_Start()` 会重新封锁并提前返回，Timer1 不会启动。 |
| 一直停在 `Wait` | 检查 `State.RunEnable` 是否连续为 1，观察 `State.WaitTicks` 是否递增。 |
| 一直停在 `Rise` | 检查 `Config.RiseMode` 与 `dcdc_control_controller.Config.ControlMode`。双闭环软启动仍预留未实现；单电流环或开环时观察 `State.RiseStep` 和 `State.StepTicks`。 |
| 已到 `Run`，没有 PWM 波形 | 检查四路 OST、驱动给定和逆变器的 `State.Index` 是否推进。若发生 Trip，先停机并排查故障，状态机不会在斜坡中重复清除 OST。 |

## 4. 在程序里使用状态机

工程已经接好以下两处调用，无需在主循环或 ADC 中断中再次调用。

| 调用位置 | 已有调用 |
| --- | --- |
| [PowerApp_Init()](APP/power_app.c)，三级驱动初始化后 | `Microinverter_StateM_Init(GetMicroinverterStateMHandle());` |
| [PowerApp_Timer1_IRQn()](APP/timer1.c)，每 5 ms 一次 | `Microinverter_StateM(GetMicroinverterStateMHandle());` |

`Microinverter_StateM()` 只分派五个状态。`StateMWait()` 只负责等待，三种启动模式统一由 `StateMRise()` 分派，正常停机由 `StateMRise()` 和 `StateMRun()` 各自处理。`StateMErr()` 保留为空函数，目前没有自动进入 `Err` 的路径。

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
