/**
 * @file    power_state.c
 * @brief   5 ms 整机五态调度状态机（开环软启动、方案一两级解耦/单电流环闭环软启动、直接启动与停机联锁）。
 * @author  dah
 */

#include "power_state.h"
#include "power_config.h"
#include "adc_sample.h"
#include "dcdc_control.h"
#include "dcdc_drive.h"
#include "inverter_drive.h"
#include "inverter_control.h"
#include <string.h>

// 三级共用一份整机状态。Config 保存软启动模式和时间参数，State 记录运行进度。
static MicroinverterStateMController microinverter_stateM;

// 内部函数声明
static void StateMEnterState(MicroinverterStateMController *p, MicroinverterState nextState);
static void StateMDisableAll(MicroinverterStateMController *p);
static Uint16 StateMAdvanceRamp(MicroinverterStateMController *p, MicroinverterRiseStep step);
static void StateMApplyLLCPeriod(const MicroinverterStateMController *p);
static Uint16 StateMStartInverterOrAbort(MicroinverterStateMController *p);

static void StateMInit(MicroinverterStateMController *p);
static void StateMWait(MicroinverterStateMController *p);
static void StateMRise(MicroinverterStateMController *p);
static void StateMRun(MicroinverterStateMController *p);
static void StateMErr(MicroinverterStateMController *p);

static void StateMRiseOpenLoop(MicroinverterStateMController *p);
static void StateMRiseClosedLoop(MicroinverterStateMController *p);
static void StateMRiseDirect(MicroinverterStateMController *p);

// 5 ms 调度与软启动路径调用的函数放入片内 RAM 运行。
#pragma CODE_SECTION(Microinverter_StateM, ".TI.ramfunc")
#pragma CODE_SECTION(StateMEnterState, ".TI.ramfunc")
#pragma CODE_SECTION(StateMDisableAll, ".TI.ramfunc")
#pragma CODE_SECTION(StateMAdvanceRamp, ".TI.ramfunc")
#pragma CODE_SECTION(StateMApplyLLCPeriod, ".TI.ramfunc")
#pragma CODE_SECTION(StateMStartInverterOrAbort, ".TI.ramfunc")
#pragma CODE_SECTION(StateMRise, ".TI.ramfunc")
#pragma CODE_SECTION(StateMRiseOpenLoop, ".TI.ramfunc")
#pragma CODE_SECTION(StateMRiseClosedLoop, ".TI.ramfunc")

// 对外接口
/**
 * @brief 获取初始化和 Timer1 中断共用的整机状态机句柄。
 * @return 指向静态对象 microinverter_stateM 的指针，可在 CCS 中直接观察该对象。
 */
MicroinverterStateMController *GetMicroinverterStateMHandle(void)
{
    return &microinverter_stateM;
}

/**
 * @brief 初始化三级启动参数，默认配置为闭环软启动并等待手动运行许可。
 * @param[out] p 整机句柄，计算各级每拍增量，根据 ePWM2 目标周期确定 LLC 斜坡范围并设置为 Init。
 * @return 无。
 */
void Microinverter_StateM_Init(MicroinverterStateMController *p)
{
    Uint16 i;
    Uint16 target = GetEPWM2DriveHandle()->PWM.TBPRD;

    // 此时中断尚未开放，清除上次调试留下的给定和计数；默认配置统一来自 power_config.h。
    memset(p, 0, sizeof(*p));
    p->Config.RiseMode = POWER_CFG_STATE_RISE_MODE;
    p->Config.CalibDelayTicks = POWER_CFG_STATE_CALIB_DELAY_TICKS;
    p->Config.WaitTicks = POWER_CFG_STATE_WAIT_TICKS;
    p->Config.RampTicks[RISE_BOOST] = POWER_CFG_STATE_RAMP_BOOST_TICKS;
    p->Config.RampTicks[RISE_LLC] = POWER_CFG_STATE_RAMP_LLC_TICKS;
    p->Config.RampTicks[RISE_INVERTER] = POWER_CFG_STATE_RAMP_INV_TICKS;

    // LLC 倍频启动对应目标周期的一半，奇数向上取整，避免起始频率超过两倍。
    p->Config.LLCStartTBPRD = (target >> 1) + (target & 1U);
    p->Config.LLCDeltaTBPRD = target - p->Config.LLCStartTBPRD;

    // 在开放中断前计算各级拍数的倒数，Timer1 中断内只需乘法即可得到进度。
    for (i = 0U; i < RISE_STEP_COUNT; i++)
    {
        p->Config.RampStep[i] = 1.0f / (float)p->Config.RampTicks[i];
    }

    p->State.RunEnable = 0U;                        // 手动置 1 后才开始等待计时
    p->State.StateM = MICRO_STATE_INIT;
}

/**
 * @brief 每 5 ms 处理急停/复位请求、检查已启动级的 OST 和逆变桥运行标志，并调度当前状态。
 * @param[in,out] p 整机句柄，状态处理函数按需更新运行进度和下一状态。
 * @return 无。
 */
void Microinverter_StateM(MicroinverterStateMController *p)
{
    // 1. 最高优先级响应急停请求：关闭全部闭环、封锁四路 PWM 并锁定在 ERR 态，禁止直接重开。
    if (p->State.StopRequest != 0U)
    {
        p->State.StopRequest = 0U;
        p->State.ResetRequest = 0U;
        p->State.RunEnable = 0U;
        StateMDisableAll(p);
        StateMEnterState(p, MICRO_STATE_ERR);
        return;
    }

    // 2. 响应复位请求：先全封锁停机，清除急停锁定与零偏故障，回到 INIT 重新零偏校准后停在 WAIT。
    if (p->State.ResetRequest != 0U)
    {
        p->State.ResetRequest = 0U;
        p->State.RunEnable = 0U;
        StateMDisableAll(p);
        ADCSample_ZeroCalib_Init();
        StateMEnterState(p, MICRO_STATE_INIT);
        return;
    }

    // 未启动级的 OST 为正常封锁。已启动级跳闸时由 Rise 或 Run 联动停机，禁止继续解封。
    // 进入逆变阶段后，桥臂跳闸可能已由 SEQ2 中断中的逆变步进函数处理并清除 Running。
    if (((GetEPWM1DriveHandle()->State.Running != 0U) && (EPwm1Regs.TZFLG.bit.OST != 0U)) ||
        ((GetEPWM2DriveHandle()->State.Running != 0U) && (EPwm2Regs.TZFLG.bit.OST != 0U)) ||
        ((p->State.RiseStep == RISE_INVERTER) &&
         ((GetInverterHandle()->State.Running == 0U) ||
          (EPwm3Regs.TZFLG.bit.OST != 0U) || (EPwm4Regs.TZFLG.bit.OST != 0U))))
    {
        p->State.RunEnable = 0U;
    }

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

/**
 * @brief 启动请求（KEY1）：仅在就绪待机态（WAIT）下置位 RunEnable，避免运行或急停锁定态误触发。
 * @param[in,out] p 整机句柄，读取当前状态与急停标志，满足条件时置位 RunEnable。
 * @return 无。
 */
void Microinverter_StateM_RequestStart(MicroinverterStateMController *p)
{
    if ((p->State.StateM == MICRO_STATE_WAIT) &&
        (p->State.StopRequest == 0U) &&
        (p->State.ResetRequest == 0U))
    {
        p->State.RunEnable = 1U;
    }
}

/**
 * @brief 急停请求（KEY2）：立即在硬件层锁存四路 ePWM OST 封锁，并置位 StopRequest 交由状态机锁定在 ERR 态。
 * @param[in,out] p 整机句柄，清零 RunEnable、ResetRequest 并置位 StopRequest。
 * @return 无。
 */
void Microinverter_StateM_EmergencyStop(MicroinverterStateMController *p)
{
    // 先直接写四路硬件单次封锁寄存器，不等下一个 5 ms 节拍即刻拉低全部 8 路 PWM。
    EALLOW;
    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EPwm4Regs.TZFRC.bit.OST = 1;
    EDIS;

    p->State.RunEnable = 0U;
    p->State.ResetRequest = 0U;
    p->State.StopRequest = 1U;
}

/**
 * @brief 复位请求（KEY3）：撤销运行许可并置位 ResetRequest，由状态机全封锁后回到 INIT 重校零偏并等待启动。
 * @param[in,out] p 整机句柄，清零 RunEnable 并置位 ResetRequest。
 * @return 无。
 */
void Microinverter_StateM_RequestReset(MicroinverterStateMController *p)
{
    p->State.RunEnable = 0U;
    p->State.ResetRequest = 1U;
}

// 内部函数实现
/**
 * @brief 清零等待和软启动计数、重置起始级为 Boost 并切换到目标状态。
 * @param[in,out] p 整机句柄，清零进度计数并更新 StateM。
 * @param[in] nextState 要切换进入的目标状态。
 * @return 无。
 */
static void StateMEnterState(MicroinverterStateMController *p, MicroinverterState nextState)
{
    p->State.WaitTicks = 0U;                       // Wait 中起机条件连续满足的拍数
    p->State.StepTicks = 0U;                       // Rise 中当前级已用的总拍数
    p->State.RiseStep = RISE_BOOST;
    p->State.StateM = nextState;
}

/**
 * @brief 关闭 DC-DC 与逆变闭环并封锁四路 ePWM 输出，预置 Boost 零占空比和 LLC 起始周期，保留时基和 ADC 触发。
 * @param[in,out] p 整机句柄，清零 Boost、LLC 和逆变器的软启动给定。
 * @return 无。
 */
static void StateMDisableAll(MicroinverterStateMController *p)
{
    Uint16 i;

    // 先关闭闭环，防止 SEQ1/SEQ2 中断在封锁后把占空比或调制度写回。
    DCDCControl_Disable(GetDCDCControlHandle());
    InverterControl_Disable(GetInverterControlHandle());
    // Boost 和 LLC 各占一路 ePWM，逆变桥的 ePWM3 和 ePWM4 由同一接口封锁。
    EPWMDrive_Disable(GetEPWM1DriveHandle());
    EPWMDrive_Disable(GetEPWM2DriveHandle());
    Inverter_Disable(GetInverterHandle());
    // 在 OST 封锁期间装载零给定，避免下次解封时沿用停机前的占空比。
    EPWM1_SetDuty(0.0f);
    EPWM2_SetPeriod(p->Config.LLCStartTBPRD);

    // 停机后各级均从零重新爬升。
    for (i = 0U; i < RISE_STEP_COUNT; i++)
    {
        p->State.Ref[i] = 0.0f;
    }
    p->State.BoostIRefStart = 0.0f;
    p->State.BoostV75Start = 0.0f;
}

/**
 * @brief 推进指定功率级软启动一拍并更新归一化进度 Ref[step]（0～1）；满拍时清零 StepTicks。
 * @param[in,out] p 整机句柄，递增 StepTicks 并刷新 Ref[step]。
 * @param[in] step 当前推进的功率级编号。
 * @return 1 表示当前级已到达最后一拍（Ref 已置 1.0f），0 表示仍在爬升中。
 */
static Uint16 StateMAdvanceRamp(MicroinverterStateMController *p, MicroinverterRiseStep step)
{
    Uint16 ticks = ++p->State.StepTicks;

    if (ticks < p->Config.RampTicks[step])
    {
        // 用已用拍数乘以每拍增量，避免逐拍累加浮点误差。
        p->State.Ref[step] = (float)ticks * p->Config.RampStep[step];
        return 0U;
    }

    // 最后一拍直接写入 1.0 消除舍入误差，并清零计数准备切换下一级。
    p->State.Ref[step] = 1.0f;
    p->State.StepTicks = 0U;
    return 1U;
}

/**
 * @brief 按当前 LLC 软启动进度将周期从倍频起始值线性增加至目标谐振周期。
 * @param[in] p 整机句柄，读取 LLC 起始周期、差值与 Ref[RISE_LLC]。
 * @return 无。
 */
static void StateMApplyLLCPeriod(const MicroinverterStateMController *p)
{
    Uint16 period = p->Config.LLCStartTBPRD
                  + (Uint16)(p->Config.LLCDeltaTBPRD * p->State.Ref[RISE_LLC] + 0.5f);
    EPWM2_SetPeriod(period);
}

/**
 * @brief 校验载波同步并解封逆变桥；若同步未就绪则立即撤销许可、全封锁并回到 Wait。
 * @param[in,out] p 整机句柄，同步失败时清零 RunEnable、全封锁并复位至 Wait。
 * @return 1 表示逆变桥已解封，0 表示同步未就绪并已完成停机回退。
 */
static Uint16 StateMStartInverterOrAbort(MicroinverterStateMController *p)
{
    if (Inverter_Start(GetInverterHandle()) == 0U)
    {
        p->State.RunEnable = 0U;
        StateMDisableAll(p);
        StateMEnterState(p, MICRO_STATE_WAIT);
        return 0U;
    }
    return 1U;
}

/**
 * @brief 执行 Init 状态：保持四路封锁，上电延时后完成 20 ms 零偏自校准并校验窗口，通过后进入 Wait。
 * @param[in,out] p 整机句柄，推进上电等待计数、更新零偏校准流程及状态切换。
 * @return 无。
 */
static void StateMInit(MicroinverterStateMController *p)
{
    ADCZeroCalib *calib = GetADCZeroCalibHandle();
    ADCZeroCalibResult res;

    // 零偏自校准越界故障时撤销许可并保持四路封锁停在 Init；置 CalibRequest 可重新校准。
    if (calib->State.FaultMask != 0U)
    {
        p->State.RunEnable = 0U;
        if (calib->State.CalibRequest != 0U)
        {
            ADCSample_ZeroCalib_Start();
        }
        return;
    }

    // 上电首拍执行全封锁并延时 CalibDelayTicks 等待预充电流归零，随后启动 20 ms 同步采集。
    if (calib->State.Started == 0U)
    {
        if (p->State.WaitTicks == 0U)
        {
            StateMDisableAll(p);
        }
        if (++p->State.WaitTicks >= p->Config.CalibDelayTicks)
        {
            ADCSample_ZeroCalib_Start();
        }
        return;
    }

    res = ADCSample_ZeroCalib_CheckDone();
    if (res == ADC_CALIB_PASS)
    {
        StateMEnterState(p, MICRO_STATE_WAIT);
    }
    else if (res == ADC_CALIB_FAIL)
    {
        p->State.RunEnable = 0U;
    }
}

/**
 * @brief 运行许可连续有效达到设定时间后进入 Rise；停机等待期间置 CalibRequest 可手动重校零偏。
 * @param[in,out] p 整机句柄，读取运行许可和等待拍数，更新等待计数及状态。
 * @return 无。
 */
static void StateMWait(MicroinverterStateMController *p)
{
    ADCZeroCalib *calib = GetADCZeroCalibHandle();

    // 停机封锁状态下收到手动重校请求，立即启动一轮 20 ms 零偏自校准并切回 Init 等待完成。
    if ((p->State.RunEnable == 0U) && (calib->State.CalibRequest != 0U))
    {
        p->State.WaitTicks = 0U;
        ADCSample_ZeroCalib_Start();
        p->State.StateM = MICRO_STATE_INIT;
        return;
    }

    // 运行许可撤销后重新计时，默认等待 1.5 s。
    if (p->State.RunEnable == 0U)
    {
        p->State.WaitTicks = 0U;
        return;
    }

    if (++p->State.WaitTicks >= p->Config.WaitTicks)
    {
        p->State.StateM = MICRO_STATE_RISE;
    }
}

/**
 * @brief 首拍解封 Boost，随后每 5 ms 按顺序提升 Boost 占空比、增加 LLC 周期、提升逆变器正弦幅值。
 * @param[in,out] p 整机句柄，读取当前级拍数和每拍增量，更新进度和启动步骤，三级完成后进入 Run。
 * @return 无。
 */
static void StateMRiseOpenLoop(MicroinverterStateMController *p)
{
    MicroinverterRiseStep step = p->State.RiseStep;
    Uint16 stepDone;

    // 先以零占空比启动 Boost，下一拍开始爬升。
    if ((step == RISE_BOOST) && (GetEPWM1DriveHandle()->State.Running == 0U))
    {
        EPWMDrive_Start(GetEPWM1DriveHandle());
        return;
    }

    stepDone = StateMAdvanceRamp(p, step);

    // 每拍只执行当前级的控制。
    switch (step)
    {
        case RISE_BOOST:
        {
            EPWMDriveController *boost = GetEPWM1DriveHandle();
            // Config.Duty 保留开环目标，最后一拍 Ref 为 1，后续级不再改写 Boost。
            EPWMDrive_SetDuty(boost, boost->Config.Duty * p->State.Ref[RISE_BOOST]);
            break;
        }
        case RISE_LLC:
            StateMApplyLLCPeriod(p);
            break;
        case RISE_INVERTER:
            // 正弦表已包含目标调制度，按进度从零恢复到完整幅值。
            GetInverterHandle()->State.AmplitudeScale = p->State.Ref[RISE_INVERTER];
            break;
    }

    // 当前级处理完最后一拍的满量程给定后，再切换步骤。
    if (stepDone == 0U)
    {
        return;
    }

    if (step == RISE_BOOST)
    {
        // 起始周期已在封锁期间装载，切入 LLC 时解封一次，下一拍开始降频。
        EPWMDrive_Start(GetEPWM2DriveHandle());
        p->State.RiseStep = RISE_LLC;
    }
    else if (step == RISE_LLC)
    {
        // LLC 到达目标后先校验同步并解封逆变桥，下一拍再增加正弦幅值。
        if (StateMStartInverterOrAbort(p) != 0U)
        {
            p->State.RiseStep = RISE_INVERTER;
        }
    }
    else
    {
        p->State.StateM = MICRO_STATE_RUN;
    }
}

/**
 * @brief 闭环软启动：单电流环模式下仅解封 Boost 并斜坡推升 State.IRef；两级解耦闭环模式下按方案一依次完成 Boost 限流建 V_75（限流停坡）、LLC 降频建 V_400（限流停坡）、投入 V_400 外外环并平滑放开限流与逆变幅值斜坡后进 Run。
 * @param[in,out] p 整机句柄，按当前闭环模式推进各级启动进度、起始给定和运行状态。
 * @return 无。
 */
static void StateMRiseClosedLoop(MicroinverterStateMController *p)
{
    DCDCControlController *dcdc = GetDCDCControlHandle();
    MicroinverterRiseStep step = p->State.RiseStep;
    Uint16 stepDone;

    // 单 Boost 电感电流环：仅解封 Boost 并斜坡推升 IRef，LLC 与逆变桥保持 OST 封锁。
    if (dcdc->Config.ControlMode == DCDC_MODE_CURRENT_LOOP)
    {
        if (GetEPWM1DriveHandle()->State.Running == 0U)
        {
            EPWMDrive_Start(GetEPWM1DriveHandle());
            DCDCControl_Enable(dcdc);
            p->State.BoostIRefStart = dcdc->State.IRef;
            return;
        }

        stepDone = StateMAdvanceRamp(p, RISE_BOOST);
        // 从切入瞬时电流线性斜坡推升至 Config.IRefTarget（内环步进内执行 [IRefMin, IRefLimit] 限幅）。
        dcdc->State.IRef = p->State.BoostIRefStart
                         + (dcdc->Config.IRefTarget - p->State.BoostIRefStart) * p->State.Ref[RISE_BOOST];
        if (stepDone != 0U)
        {
            p->State.StateM = MICRO_STATE_RUN;
        }
        return;
    }

    // 方案一（两级解耦）闭环软启动：首拍以收紧限流 IRefMaxSS 解封 Boost 并切入 V_75 + I_L 闭环。
    if ((step == RISE_BOOST) && (GetEPWM1DriveHandle()->State.Running == 0U))
    {
        EPWMDrive_Start(GetEPWM1DriveHandle());
        DCDCControl_Enable(dcdc);
        p->State.BoostV75Start = dcdc->State.V75Ref;
        return;
    }

    // Boost 建 V_75 与 LLC 降频建 V_400 阶段若触及软启动限流，暂停推进斜坡/降频以防积分饱和过冲。
    if (((step == RISE_BOOST) || (step == RISE_LLC)) && (dcdc->State.ILimitActive != 0U))
    {
        return;
    }

    stepDone = StateMAdvanceRamp(p, step);

    switch (step)
    {
        case RISE_BOOST:
            // 从切入瞬时 V_75 线性斜坡推升至 Config.V75Target（75 V），期间 V_400 外外环保持关闭。
            dcdc->State.V75Ref = p->State.BoostV75Start
                               + (dcdc->Config.V75Target - p->State.BoostV75Start) * p->State.Ref[RISE_BOOST];
            break;

        case RISE_LLC:
            // 保持 Boost 稳住 V_75，LLC 从倍频 600 kHz 平滑降频至目标 300 kHz 给 400 V 副边充电。
            StateMApplyLLCPeriod(p);
            break;

        case RISE_INVERTER:
            // 逆变幅值从 0 线性升至 1.0，同时将 Boost 限流上限由 IRefMaxSS 平滑放开至额定 IRefMax。
            dcdc->State.IRefLimit = dcdc->Loop.IRefMaxSS
                                  + (dcdc->Loop.IRefMax - dcdc->Loop.IRefMaxSS) * p->State.Ref[RISE_INVERTER];
            GetInverterControlHandle()->State.AmplitudeScale = p->State.Ref[RISE_INVERTER];
            break;
    }

    if (stepDone == 0U)
    {
        return;
    }

    if (step == RISE_BOOST)
    {
        // V_75 斜坡到位后解封 LLC，下一拍开始倍频降频充电。
        EPWMDrive_Start(GetEPWM2DriveHandle());
        p->State.RiseStep = RISE_LLC;
    }
    else if (step == RISE_LLC)
    {
        // LLC 到达谐振目标后校验同步并解封逆变桥，使能逆变双闭环并无扰投入 V_400 慢速修正外外环。
        if (StateMStartInverterOrAbort(p) != 0U)
        {
            InverterControl_Enable(GetInverterControlHandle());
            DCDCControl_EnableV400Loop(dcdc);
            p->State.RiseStep = RISE_INVERTER;
        }
    }
    else
    {
        p->State.StateM = MICRO_STATE_RUN;
    }
}

/**
 * @brief 在 Rise 首拍预置目标，下一拍同步检查通过后解封四路 ePWM 并进入 Run。
 * @param[in,out] p 整机句柄，更新三级给定和运行状态，同步失败时撤销许可并停机。
 * @return 无。
 */
static void StateMRiseDirect(MicroinverterStateMController *p)
{
    Uint16 i;

    // 先在封锁下提交目标，留一拍让比较值、AQ 和周期影子寄存器生效。
    if (p->State.StepTicks == 0U)
    {
        EPWM1_SetDuty(GetEPWM1DriveHandle()->Config.Duty);
        EPWM2_SetPeriod(GetEPWM2DriveHandle()->PWM.TBPRD);
        p->State.StepTicks = 1U;
        return;
    }

    // 先由逆变驱动检查同步，失败时不解封任何一级。
    if (StateMStartInverterOrAbort(p) == 0U)
    {
        return;
    }

    // 从正弦零点按完整调制度查表，Boost 和 LLC 已在上一拍装载目标值。
    GetInverterHandle()->State.AmplitudeScale = 1.0f;
    EPWMDrive_Start(GetEPWM1DriveHandle());
    EPWMDrive_Start(GetEPWM2DriveHandle());
    for (i = 0U; i < RISE_STEP_COUNT; i++)
    {
        p->State.Ref[i] = 1.0f;
    }
    p->State.StepTicks = 0U;
    p->State.RiseStep = RISE_INVERTER;  // 与逐级启动完成时一致，保留逆变桥跳闸联动。
    p->State.StateM = MICRO_STATE_RUN;
}

/**
 * @brief 按配置分派开环、闭环或直接启动，撤销运行许可时停机。
 * @param[in,out] p 整机句柄，读取运行许可和软启动模式，更新启动进度及状态。
 * @return 无。
 */
static void StateMRise(MicroinverterStateMController *p)
{
    // 软启动中途停机，撤销三级给定，下次从 Boost 重新开始。
    if (p->State.RunEnable == 0U)
    {
        StateMDisableAll(p);
        StateMEnterState(p, MICRO_STATE_WAIT);
        return;
    }

    switch (p->Config.RiseMode)
    {
        case RISE_OPEN_LOOP:
            StateMRiseOpenLoop(p);
            break;
        case RISE_CLOSED_LOOP:
            StateMRiseClosedLoop(p);
            break;
        case RISE_DIRECT:
            StateMRiseDirect(p);
            break;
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
        StateMEnterState(p, MICRO_STATE_WAIT);
    }
}

/**
 * @brief 急停/故障锁定态处理：始终保持 RunEnable 为 0 与四路封锁，仅响应 KEY3/ResetRequest 退出。
 * @param[in,out] p 整机句柄，强制保持 RunEnable 为 0。
 * @return 无。
 */
static void StateMErr(MicroinverterStateMController *p)
{
    p->State.RunEnable = 0U;
}
