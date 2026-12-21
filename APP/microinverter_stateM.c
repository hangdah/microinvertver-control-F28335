/*
 * microinverter_stateM.c
 * Timer1 每 5 ms 推进一次整机状态机。开环起机顺序为 Boost、LLC、逆变器。
 * 软启动进度只保存在本模块中，初始化和正常停机时封锁四路 ePWM。
 *
 * 每拍由 Microinverter_StateM() 调度当前状态，暂不执行软件保护检测。
 * 正常起机：Init 上电初始化 → Wait 等待许可 → Rise 逐级软启动 → Run 运行。
 * 中途退出：撤销运行许可回到 Wait；Err 仅保留空函数。
 * 下文的“一拍”指一次 Timer1 中断，所有计数器都以 5 ms 为单位。
 */

#include "microinverter_stateM.h"
#include "epwm_drive.h"
#include "inverter.h"
#include <string.h>

// 三级共用一份整机状态。Config 保存软启动模式和时间参数，State 记录运行进度。
static MicroinverterStateMController microinverter_stateM;

/**
 * @brief 获取初始化和 Timer1 中断共用的整机状态机句柄。
 * @return 指向静态对象 microinverter_stateM 的指针，可在 CCS 中直接观察该对象。
 */
MicroinverterStateMController *GetMicroinverterStateMHandle(void)
{
    return &microinverter_stateM;
}

/**
 * @brief 上电或正常停机后进入 Wait，保留运行许可。
 * @param[in,out] p 整机句柄，清零等待和软启动计数，将起始级设为 Boost。
 * @return 无。
 */
static void StateMEnterWait(MicroinverterStateMController *p)
{
    p->State.WaitTicks = 0U;                       // Wait 中起机条件连续满足的拍数
    p->State.StepTicks = 0U;                       // Rise 中当前级已用的总拍数
    p->State.RiseStep = RISE_BOOST;
    p->State.StateM = MICRO_STATE_WAIT;
}

/**
 * @brief 封锁四路 ePWM 输出，保留时基和 ADC 触发。
 * @param[in,out] p 整机句柄，清零 Boost、LLC 和逆变器的软启动给定。
 * @return 无。
 */
static void StateMDisableAll(MicroinverterStateMController *p)
{
    Uint16 i;

    // Boost 和 LLC 各占一路 ePWM，逆变桥的 ePWM3 和 ePWM4 由同一接口封锁。
    EPWMDrive_Disable(GetEPWM1DriveHandle());
    EPWMDrive_Disable(GetEPWM2DriveHandle());
    Inverter_Disable(GetInverterHandle());

    // 停机后各级均从零重新爬升。
    for (i = 0U; i < RISE_STEP_COUNT; i++)
    {
        p->State.Ref[i] = 0.0f;
    }
}

/**
 * @brief 由 PowerApp_Init() 在三级驱动初始化后调用一次，默认开环自动起机。
 * @param[out] p 整机句柄，写入软启动参数，计算各级每拍增量并设置为 Init。
 * @return 无。
 */
void Microinverter_StateM_Init(MicroinverterStateMController *p)
{
    Uint16 i;

    // 此时中断尚未开放，清除上次调试留下的给定和计数。
    memset(p, 0, sizeof(*p));
    p->Config.RiseMode = RISE_OPEN_LOOP;           // 改为 RISE_CLOSED_LOOP 选择闭环软启动
    p->Config.WaitTicks = 300U;                     // 连续等待 1.5 s
    p->Config.RampTicks[RISE_BOOST] = 200U;         // Boost 软启动 1 s
    p->Config.RampTicks[RISE_LLC] = 100U;           // LLC 软启动 0.5 s
    p->Config.RampTicks[RISE_INVERTER] = 200U;      // 逆变幅值软启动 1 s

    // 在开放中断前计算各级拍数的倒数，Timer1 中断内只需乘法即可得到进度。
    for (i = 0U; i < RISE_STEP_COUNT; i++)
    {
        p->Config.RampStep[i] = 1.0f / (float)p->Config.RampTicks[i];
    }

    p->State.RunEnable = 1U;                       // 置 1 允许自动起机，置 0 可保持停机
    p->State.StateM = MICRO_STATE_INIT;
}

/**
 * @brief 执行 Init 状态，封锁各级输出并进入 Wait。
 * @param[in,out] p 整机句柄，清零三级给定并重置启动进度。
 * @return 无。
 */
static void StateMInit(MicroinverterStateMController *p)
{
    StateMDisableAll(p);
    StateMEnterWait(p);
}

/**
 * @brief 执行 Wait 状态，运行许可连续有效达到设定时间后进入 Rise。
 * @param[in,out] p 整机句柄，读取运行许可和等待拍数，更新等待计数及状态。
 * @return 无。
 */
static void StateMWait(MicroinverterStateMController *p)
{
    // 运行许可撤销后重新计时，默认等待 1.5 s。
    if (p->State.RunEnable == 0U)
    {
        p->State.WaitTicks = 0U;
        return;
    }

    // 默认配置下，第 300 拍只切换状态，下一拍才计算 Boost 的第一个给定值。
    if (++p->State.WaitTicks >= p->Config.WaitTicks)
    {
        p->State.StateM = MICRO_STATE_RISE;
    }
}

/**
 * @brief 每 5 ms 更新当前级的软启动进度，执行对应的开环控制分支后再判断是否切级。
 * @param[in,out] p 整机句柄，读取当前级拍数和每拍增量，更新进度和启动步骤，三级完成后进入 Run。
 * @return 无。
 */
#pragma CODE_SECTION(StateMRiseOpenLoop, ".TI.ramfunc")
static void StateMRiseOpenLoop(MicroinverterStateMController *p)
{
    MicroinverterRiseStep step = p->State.RiseStep;
    Uint16 rampTicks = p->Config.RampTicks[step];

    Uint16 ticks = ++p->State.StepTicks;

    if (ticks < rampTicks)
    {
        // 用已用拍数乘以每拍增量，避免逐拍累加浮点误差。
        // 进度条归一化
        p->State.Ref[step] = (float)ticks * p->Config.RampStep[step];
    }
    else
    {
        // 最后一拍直接写入 1.0，消除舍入误差，下一拍再开始下一级。
        p->State.Ref[step] = 1.0f;  // 这个Ref，是每一级软启动的进度条，1 = 100%
    }

    // 每拍只执行当前级的控制。首拍 ticks == 1U，末拍 ticks == rampTicks。
    switch (step)
    {
        case RISE_BOOST:
        {
            // TODO: 根据 p->State.Ref[RISE_BOOST] 计算并下发 Boost 开环给定。
            break;
        }
        case RISE_LLC:
        {
            // TODO: 根据 p->State.Ref[RISE_LLC] 计算并下发 LLC 开环给定。
            break;
        }
        case RISE_INVERTER:
        {
            // TODO: 根据 p->State.Ref[RISE_INVERTER] 计算并下发逆变器幅值给定。
            break;
        }
    }

    // 当前级处理完最后一拍的满量程给定后，才清零计数并切换步骤。
    if (ticks < rampTicks)
    {
        return;
    }

    p->State.StepTicks = 0U;
    if (step == RISE_INVERTER)
    {
        p->State.StateM = MICRO_STATE_RUN;
    }
    else
    {
        p->State.RiseStep = (MicroinverterRiseStep)(step + 1U);
    }
}

/**
 * @brief 预留闭环软启动入口，当前保持在 Rise。
 * @param[in] p 整机句柄，暂未使用。
 * @return 无。
 */
static void StateMRiseClosedLoop(MicroinverterStateMController *p)
{
    // 闭环软启动待实现，暂时停留在 Rise。
    (void)p;
}

/**
 * @brief 执行 Rise 状态，按配置选择开环或闭环软启动，撤销运行许可时停机。
 * @param[in,out] p 整机句柄，读取运行许可和软启动模式，更新启动进度及状态。
 * @return 无。
 */
#pragma CODE_SECTION(StateMRise, ".TI.ramfunc")
static void StateMRise(MicroinverterStateMController *p)
{
    // 软启动中途停机，撤销三级给定，下次从 Boost 重新开始。
    if (p->State.RunEnable == 0U)
    {
        StateMDisableAll(p);
        StateMEnterWait(p);
        return;
    }

    if (p->Config.RiseMode == RISE_OPEN_LOOP)
    {
        StateMRiseOpenLoop(p);
    }
    else
    {
        StateMRiseClosedLoop(p);
    }
}

/**
 * @brief 执行 Run 状态，撤销运行许可时封锁输出并回到 Wait。
 * @param[in,out] p 整机句柄，读取运行许可，停机时清零三级给定并重置启动进度。
 * @return 无。
 */
static void StateMRun(MicroinverterStateMController *p)
{
    // 运行期间维持三级给定，此处不启动实际控制环。
    if (p->State.RunEnable == 0U)
    {
        StateMDisableAll(p);
        StateMEnterWait(p);
    }
}

/**
 * @brief 预留 Err 状态处理入口，当前不执行任何操作。
 * @param[in] p 整机句柄，暂未使用。
 * @return 无。
 */
static void StateMErr(MicroinverterStateMController *p)
{
    (void)p;
}

/**
 * @brief 每 5 ms 调度一次当前状态，各状态自行处理正常切换。
 * @param[in,out] p 整机句柄，状态处理函数按需更新运行进度和下一状态。
 * @return 无。
 */
#pragma CODE_SECTION(Microinverter_StateM, ".TI.ramfunc")
void Microinverter_StateM(MicroinverterStateMController *p)
{
    // 每拍只执行一个状态。状态处理函数即使修改了 StateM，新状态也要等下一拍才执行。
    switch (p->State.StateM)
    {
        case MICRO_STATE_INIT:
            StateMInit(p);
            break;
        case MICRO_STATE_WAIT:
            StateMWait(p);
            break;
        case MICRO_STATE_RISE:
            StateMRise(p);
            break;
        case MICRO_STATE_RUN:
            StateMRun(p);
            break;
        case MICRO_STATE_ERR:
            StateMErr(p);
            break;
    }
}
