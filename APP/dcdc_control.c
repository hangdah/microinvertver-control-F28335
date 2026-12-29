/**
 * @file    dcdc_control.c
 * @brief   DC-DC 三层解耦闭环（V_400 慢速外外环 + V_75 电压中环 + I_L 电流内环与前馈）及单电流环实现。
 * @author  dah
 */

#include "dcdc_control.h"
#include "dcdc_drive.h"

// 默认值在程序装载时建立；PI 参数、电流目标与限幅均为占位值，须按硬件参数整定。
static DCDCControlController dcdc_control_controller =
{
    // DCDCControlConfig Config
    {
        DCDC_MODE_DUAL_LOOP, // 默认两级解耦三层闭环，可切为 DCDC_MODE_CURRENT_LOOP 单电流环
        50000.0f,            // SEQ1 / SEQ2 中断频率，Hz
        10U,                 // V_75 电压中环 10 分频，5 kHz
        0.2f,                // V_75 电压中环 Kp，A/V（待整定）
        20.0f,               // V_75 电压中环 Ki，A/(V·s)（待整定）
        75.0f,               // 75 V 中间母线标称目标电压，V
        70.0f,               // V_75 在线参考安全钳位下限，V
        80.0f,               // V_75 在线参考安全钳位上限，V
        15.0f,               // 占空比前馈 V_75 防除零下限，V
        500U,                // V_400 整周期累加拍数（500 拍 = 10 ms，精确滤除 100 Hz 二次纹波）
        0.02f,               // V_400 慢速修正外外环 Kp，V/V（待整定）
        0.5f,                // V_400 慢速修正外外环 Ki，V/(V·s)（待整定）
        400.0f,              // 400 V 直流母线稳态目标，V
        0.01f,               // I_L 电流内环 Kp，1/A（待整定）
        20.0f,               // I_L 电流内环 Ki，1/(A·s)（待整定）
        1U,                  // 使能理想占空比前馈 D_ff = 1 - V_in / V_75
        1.0f,                // 单电流环稳态电感电流目标，A（待整定）
        1.0f,                // 软启动阶段限流上限，A（待按额定电流 20%～30% 修改）
        3.0f,                // 额定电感电流给定上限，A（待按额定功率修改）
        0.0f,                // 电感电流给定下限，A（>= 0 防止同步 Boost 反向倒灌）
        0.7f,                // Boost 占空比上限
        0.05f                // Boost 占空比下限
    },
    {DCDC_MODE_DUAL_LOOP, {0}, {0}, {0}, 0U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0.0f, 0U, 0.0f, 0.0f, 0.0f},
    {0}
};

static float DCDCPI_Step(DCDCPI *pi, float error);
static float DCDCPI_StepWithFF(DCDCPI *pi, float error, float ff);
static float DCDCControl_CalcDutyFF(const DCDCControlController *p, float vIn, float v75);
static float DCDCControl_Clamp(float value, float minVal, float maxVal);

// 50 kHz（SEQ1/SEQ2）与 5 ms（Timer1）中断路径调用的函数均放入片内 RAM 运行。
#pragma CODE_SECTION(GetDCDCControlHandle, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Enable, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_EnableV400Loop, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_DisableV400Loop, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Step, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_UpdatePWM, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_AccumV400, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_SlowStep, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCPI_Step, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCPI_StepWithFF, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_CalcDutyFF, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Clamp, ".TI.ramfunc")

/**
 * @brief 获取 DC-DC 闭环的静态句柄。
 * @return 静态对象 dcdc_control_controller 的地址，初始化、Timer1、SEQ1 和 SEQ2 中断共用。
 */
DCDCControlController *GetDCDCControlHandle(void)
{
    return &dcdc_control_controller;
}

/**
 * @brief 在开放中断前根据 Config 换算三层 PI 参数、平均系数与安全限幅，闭环保持关闭。
 * @param[in,out] p DC-DC 闭环句柄，读取 Config，写入 Loop 并设置 State.Initialized。
 * @return 无。
 */
void DCDCControl_Init(DCDCControlController *p)
{
    // 中环按 V75LoopDivider 分频执行，外外环按 V400AvgSamples 整周期采样间隔执行。
    float v75LoopFs = p->Config.ISRFrequencyHz / (float)p->Config.V75LoopDivider;
    float v400LoopTs = (float)p->Config.V400AvgSamples / p->Config.ISRFrequencyHz;

    p->State.Enable = 0U;
    p->State.V400LoopEnable = 0U;
    p->State.ILimitActive = 0U;
    p->State.Initialized = 0U;

    p->Loop.ControlMode = p->Config.ControlMode;

    // V_400 慢速外外环：误差单位 V，输出 V_75 微调量（严格限制在安全窗相对偏移内）。
    p->Loop.V400Loop.Kp = p->Config.V400LoopKp;
    p->Loop.V400Loop.KiTs = p->Config.V400LoopKi * v400LoopTs;
    p->Loop.V400Loop.OutMax = p->Config.V75RefMax - p->Config.V75Target;
    p->Loop.V400Loop.OutMin = p->Config.V75RefMin - p->Config.V75Target;
    p->Loop.V400Loop.Integral = 0.0f;

    // V_75 电压中环：误差单位 V，输出电感电流给定 A（上限运行期跟随 State.IRefLimit）。
    p->Loop.V75Loop.Kp = p->Config.V75LoopKp;
    p->Loop.V75Loop.KiTs = p->Config.V75LoopKi / v75LoopFs;
    p->Loop.V75Loop.OutMax = p->Config.IRefMaxSS;
    p->Loop.V75Loop.OutMin = p->Config.IRefMin;
    p->Loop.V75Loop.Integral = 0.0f;

    // I_L 电流内环：误差单位 A，叠加前馈后输出总占空比。
    p->Loop.ILoop.Kp = p->Config.ILoopKp;
    p->Loop.ILoop.KiTs = p->Config.ILoopKi / p->Config.ISRFrequencyHz;
    p->Loop.ILoop.OutMax = p->Config.DutyMax;
    p->Loop.ILoop.OutMin = p->Config.DutyMin;
    p->Loop.ILoop.Integral = 0.0f;

    p->Loop.V75LoopDivider = p->Config.V75LoopDivider;
    p->Loop.InvV75LoopDivider = 1.0f / (float)p->Config.V75LoopDivider;
    p->Loop.V75Target = p->Config.V75Target;
    p->Loop.V75RefMin = p->Config.V75RefMin;
    p->Loop.V75RefMax = p->Config.V75RefMax;
    p->Loop.V75FFMin = p->Config.V75FFMin;
    p->Loop.V400AvgSamples = p->Config.V400AvgSamples;
    p->Loop.InvV400AvgSamples = 1.0f / (float)p->Config.V400AvgSamples;
    p->Loop.DutyFFEnable = p->Config.DutyFFEnable;
    p->Loop.IRefMaxSS = p->Config.IRefMaxSS;
    p->Loop.IRefMax = p->Config.IRefMax;
    p->Loop.IRefMin = p->Config.IRefMin;

    p->State.V75Ref = p->Config.V75Target;
    p->State.V400Ref = p->Config.V400Target;
    p->State.V75Delta = 0.0f;
    p->State.IRef = 0.0f;
    p->State.IRefLimit = p->Config.IRefMaxSS;
    p->State.V75LoopCount = 0U;
    p->State.V75Sum = 0.0f;
    p->State.V400Count = 0U;
    p->State.V400Sum = 0.0f;
    p->State.V400AvgReady = 0U;
    p->State.Initialized = 1U;
}

/**
 * @brief 按当前 Config.ControlMode 锁定生效模式，以瞬时电压电流与前馈无扰预置积分器后使能闭环。
 * @param[in,out] p DC-DC 闭环句柄，预置各环积分器、动态限流上限、在线给定初值，最后置 State.Enable。
 * @return 无。
 */
void DCDCControl_Enable(DCDCControlController *p)
{
    volatile ADCSample *adc = GetADCSampleHandle();
    float vIn = adc->V_in.Gain * adc->V_in.Voltage + adc->V_in.Offset;
    float v75 = adc->V_75.Gain * adc->V_75.Voltage + adc->V_75.Offset;
    float iL = adc->I_L.Gain * adc->I_L.Voltage + adc->I_L.Offset;
    float dff = DCDCControl_CalcDutyFF(p, vIn, v75);
    float currDuty = DCDCControl_Clamp(GetEPWM1DriveHandle()->PWM.Duty,
                                       p->Loop.ILoop.OutMin, p->Loop.ILoop.OutMax);

    p->State.Enable = 0U;                                       // 预置期间禁止 SEQ1 进入闭环。
    p->State.V400LoopEnable = 0U;                               // 切入初期保持 V_400 外外环关闭，待 LLC 建压后投入。
    p->Loop.ControlMode = p->Config.ControlMode;

    // 内环积分器预置为“当前占空比 - 当前前馈”，使首拍误差为零时合成占空比无跳变。
    p->Loop.ILoop.Integral = currDuty - dff;
    p->Loop.V400Loop.Integral = 0.0f;

    if (p->Loop.ControlMode == DCDC_MODE_DUAL_LOOP)
    {
        // 两级解耦闭环：收紧软启动限流上限，中环积分预置为当前电感电流，V75Ref 从实测 V_75 起步。
        p->State.IRefLimit = p->Loop.IRefMaxSS;
        p->Loop.V75Loop.OutMax = p->State.IRefLimit;
        p->Loop.V75Loop.Integral = DCDCControl_Clamp(iL, p->Loop.IRefMin, p->State.IRefLimit);
        p->State.V75Ref = v75;
        p->State.IRef = p->Loop.V75Loop.Integral;
    }
    else
    {
        // 单电流环：清零中环积分，开放额定电流限幅，在线电流给定从当前电感电流无扰起步。
        p->Loop.V75Loop.Integral = 0.0f;
        p->State.IRefLimit = p->Loop.IRefMax;
        p->State.IRef = DCDCControl_Clamp(iL, p->Loop.IRefMin, p->Loop.IRefMax);
    }

    p->State.VIn = vIn;
    p->State.V75 = v75;
    p->State.V75Delta = 0.0f;
    p->State.IL = iL;
    p->State.DutyFF = dff;
    p->State.Duty = currDuty;
    p->State.ILimitActive = 0U;
    p->State.V75LoopCount = 0U;
    p->State.V75Sum = 0.0f;
    p->State.Enable = 1U;                                       // 预置完成后使能，下一拍 SEQ1 生效。
}

/**
 * @brief 停止闭环计算、关闭 V_400 外外环并停止 PWM 写入，输出封锁与占空比清零由调用方负责。
 * @param[in,out] p DC-DC 闭环句柄，清除闭环使能与限流标志。
 * @return 无。
 */
void DCDCControl_Disable(DCDCControlController *p)
{
    p->State.Enable = 0U;
    p->State.V400LoopEnable = 0U;
    p->State.ILimitActive = 0U;
}

/**
 * @brief 无扰投入 V_400 慢速修正外外环，使 Timer1 在后续整周期均值就绪时微调 V75Ref。
 * @param[in,out] p DC-DC 闭环句柄，按当前 V75Ref 与标称值之差预置外外环积分并清除旧均值标志。
 * @return 无。
 */
void DCDCControl_EnableV400Loop(DCDCControlController *p)
{
    p->State.V400LoopEnable = 0U;
    p->Loop.V400Loop.Integral = DCDCControl_Clamp(p->State.V75Ref - p->Loop.V75Target,
                                                  p->Loop.V400Loop.OutMin, p->Loop.V400Loop.OutMax);
    p->State.V75Delta = p->Loop.V400Loop.Integral;
    p->State.V400AvgReady = 0U;                                 // 等待投入后的下一轮新鲜整周期 V_400 均值。
    p->State.V400LoopEnable = 1U;
}

/**
 * @brief 关闭 V_400 慢速修正外外环，保持当前 V75Ref 不变。
 * @param[in,out] p DC-DC 闭环句柄，清除 V400LoopEnable。
 * @return 无。
 */
void DCDCControl_DisableV400Loop(DCDCControlController *p)
{
    p->State.V400LoopEnable = 0U;
}

/**
 * @brief 每 20 us 在 SEQ1 中断内执行 V_75 中环（5 kHz）+ I_L 内环（50 kHz + 占空比前馈）或单电流环。
 * @param[in,out] p DC-DC 闭环句柄，更新反馈、中环/内环状态、限流标志与合成占空比。
 * @param[in] adc 采样句柄，读取本拍 SEQ1 Pair 0/1 同步锁存的 V_in、V_75 与 I_L。
 * @return 无。
 */
void DCDCControl_Step(DCDCControlController *p, volatile ADCSample *adc)
{
    float vIn;
    float v75;
    float iL;
    float iRef;
    float dff;

    if (p->State.Enable == 0U)
    {
        return;
    }

    // 直接使用本拍 SEQ1 Pair 0/1 同步锁存的瞬时值，零跨中断延迟且规避 8 Hz 滤波滞后。
    vIn = adc->V_in.Gain * adc->V_in.Voltage + adc->V_in.Offset;
    v75 = adc->V_75.Gain * adc->V_75.Voltage + adc->V_75.Offset;
    iL = adc->I_L.Gain * adc->I_L.Voltage + adc->I_L.Offset;

    p->State.VIn = vIn;
    p->State.IL = iL;

    if (p->Loop.ControlMode == DCDC_MODE_DUAL_LOOP)
    {
        // V_75 电压中环：每 10 拍累加平均后以 5 kHz 更新电感电流给定。
        p->State.V75Sum += v75;
        if (++p->State.V75LoopCount >= p->Loop.V75LoopDivider)
        {
            p->State.V75LoopCount = 0U;
            p->State.V75 = p->State.V75Sum * p->Loop.InvV75LoopDivider;
            p->State.V75Sum = 0.0f;

            // 跟随状态机动态限流上限（软启收紧至 IRefMaxSS，稳态放开至 IRefMax）。
            p->Loop.V75Loop.OutMax = p->State.IRefLimit;
            p->State.IRef = DCDCPI_Step(&p->Loop.V75Loop, p->State.V75Ref - p->State.V75);
            p->State.ILimitActive = (p->State.IRef >= p->Loop.V75Loop.OutMax) ? 1U : 0U;
        }
        iRef = p->State.IRef;
    }
    else
    {
        // 单电流环：旁路 V_75 电压中环，刷新瞬时观测值并对在线电流给定限幅。
        p->State.V75 = v75;
        p->State.ILimitActive = 0U;
        iRef = DCDCControl_Clamp(p->State.IRef, p->Loop.IRefMin, p->State.IRefLimit);
        p->State.IRef = iRef;
    }

    // 电流内环（50 kHz）：叠加理想占空比前馈 D_ff = 1 - V_in / V_75 并按总占空比抗饱和。
    dff = DCDCControl_CalcDutyFF(p, vIn, v75);
    p->State.DutyFF = dff;
    p->State.Duty = DCDCPI_StepWithFF(&p->Loop.ILoop, iRef - iL, dff);
}

/**
 * @brief 闭环使能时将本拍合成占空比写入 ePWM1 影子寄存器（下一零点装载），未使能时不改写。
 * @param[in] p DC-DC 闭环句柄，读取 State.Enable 与 State.Duty。
 * @return 无。
 */
void DCDCControl_UpdatePWM(DCDCControlController *p)
{
    if (p->State.Enable != 0U)
    {
        EPWM1_SetDuty(p->State.Duty);
    }
}

/**
 * @brief 每 20 us 在 SEQ2 中断内累加瞬时 V_400，满整周期拍数后计算无 100 Hz 纹波均值并置位就绪标志。
 * @param[in,out] p DC-DC 闭环句柄，累加 V400Sum 并在计满 V400AvgSamples 后刷新 V400Avg 与 V400AvgReady。
 * @param[in] adc 采样句柄，读取本拍 SEQ2 Pair 2 同步锁存的 V_400。
 * @return 无。
 */
void DCDCControl_AccumV400(DCDCControlController *p, volatile ADCSample *adc)
{
    p->State.V400Sum += adc->V_400.Gain * adc->V_400.Voltage + adc->V_400.Offset;
    if (++p->State.V400Count >= p->Loop.V400AvgSamples)
    {
        p->State.V400Count = 0U;
        p->State.V400Avg = p->State.V400Sum * p->Loop.InvV400AvgSamples;
        p->State.V400Sum = 0.0f;
        p->State.V400AvgReady = 1U;
    }
}

/**
 * @brief 在 5 ms Timer1 中断内执行 V_400 慢速修正外外环，微调 V75Ref 并严格钳位在 [V75RefMin, V75RefMax]。
 * @param[in,out] p DC-DC 闭环句柄，消费 V400AvgReady，更新外外环 PI、V75Delta 与 V75Ref。
 * @return 无。
 */
void DCDCControl_SlowStep(DCDCControlController *p)
{
    if ((p->State.Enable == 0U) || (p->State.V400LoopEnable == 0U) || (p->State.V400AvgReady == 0U))
    {
        return;
    }

    p->State.V400AvgReady = 0U;
    p->State.V75Delta = DCDCPI_Step(&p->Loop.V400Loop, p->State.V400Ref - p->State.V400Avg);
    p->State.V75Ref = DCDCControl_Clamp(p->Loop.V75Target + p->State.V75Delta,
                                        p->Loop.V75RefMin, p->Loop.V75RefMax);
}

/**
 * @brief 执行一次位置式 PI，带条件积分抗饱和。
 * @param[in,out] pi PI 对象，读取增益和限幅，按饱和情况更新积分状态。
 * @param[in] error 本拍误差（给定 - 反馈）。
 * @return 限幅后的 PI 输出。
 */
static float DCDCPI_Step(DCDCPI *pi, float error)
{
    return DCDCPI_StepWithFF(pi, error, 0.0f);
}

/**
 * @brief 执行一次带前馈叠加的位置式 PI，以合成总输出是否饱和为依据执行条件积分抗饱和。
 * @param[in,out] pi PI 对象，读取增益和总输出限幅，按总输出饱和情况更新积分状态。
 * @param[in] error 本拍误差（给定 - 反馈）。
 * @param[in] ff 叠加到输出端的前馈量。
 * @return 限幅后的合成总输出。
 */
static float DCDCPI_StepWithFF(DCDCPI *pi, float error, float ff)
{
    float integral = pi->Integral + pi->KiTs * error;
    float out = ff + pi->Kp * error + integral;

    // 合成总输出饱和时，仅当误差使输出退出饱和才保留本拍积分，防止积分饱和累积。
    if (out > pi->OutMax)
    {
        out = pi->OutMax;
        if (error < 0.0f)
        {
            pi->Integral = integral;
        }
    }
    else if (out < pi->OutMin)
    {
        out = pi->OutMin;
        if (error > 0.0f)
        {
            pi->Integral = integral;
        }
    }
    else
    {
        pi->Integral = integral;
    }
    return out;
}

/**
 * @brief 计算 Boost 理想稳态占空比前馈 D_ff = 1 - V_in / max(V_75, V75FFMin)，限幅在 [0, DutyMax]。
 * @param[in] p DC-DC 闭环句柄，读取前馈使能、V_75 防除零下限与占空比上限。
 * @param[in] vIn 本拍输入电压瞬时值，V。
 * @param[in] v75 本拍 75 V 母线电压瞬时值，V。
 * @return 限幅后的占空比前馈量；前馈关闭时返回 0。
 */
static float DCDCControl_CalcDutyFF(const DCDCControlController *p, float vIn, float v75)
{
    float v75Eff;

    if (p->Loop.DutyFFEnable == 0U)
    {
        return 0.0f;
    }

    v75Eff = (v75 > p->Loop.V75FFMin) ? v75 : p->Loop.V75FFMin;
    return DCDCControl_Clamp(1.0f - (vIn / v75Eff), 0.0f, p->Loop.ILoop.OutMax);
}

/**
 * @brief 将浮点量限幅到 [minVal, maxVal]。
 * @param[in] value 待限幅值。
 * @param[in] minVal 下限。
 * @param[in] maxVal 上限。
 * @return 限幅后的结果。
 */
static float DCDCControl_Clamp(float value, float minVal, float maxVal)
{
    if (value > maxVal)
    {
        return maxVal;
    }
    if (value < minVal)
    {
        return minVal;
    }
    return value;
}
