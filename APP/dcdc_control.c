/*
 * dcdc_control.c
 * DC-DC 双闭环控制：400 V 母线电压外环（分频执行）输出 Boost 电感电流给定，
 * 电感电流内环（50 kHz）输出 ePWM1 占空比。默认关闭，开环和直接启动期间不起作用。
 */

#include "dcdc_control.h"
#include "epwm_drive.h"

// 默认值在程序装载时建立；PI 参数和限幅均为占位值，须按硬件参数整定。
static DCDCControlController dcdc_control_controller =
{
    // DCDCControlConfig Config
    {
        50000.0f, // SEQ1 中断频率，Hz
        10U,      // 外环 10 分频，5 kHz
        0.05f,    // 电压外环 Kp，A/V（待整定）
        1.0f,     // 电压外环 Ki，A/(V·s)（待整定）
        0.01f,    // 电流内环 Kp，1/A（待整定）
        20.0f,    // 电流内环 Ki，1/(A·s)（待整定）
        400.0f,   // 母线电压目标，V
        3.0f,     // 电流给定上限，A（待按额定功率修改）
        0.0f,     // 电流给定下限，A
        0.7f,     // 占空比上限
        0.05f     // 占空比下限
    },
    {{0}},  // DCDCControlLoop Loop：初始化时换算
    {0}     // DCDCControlRunState State：闭环关闭
};

static float DCDCPI_Step(DCDCPI *pi, float error);
static void DCDCPI_Preset(DCDCPI *pi, float out);

// 50 kHz 中断与停机路径调用的函数放入 RAM 运行，Flash 构建由系统入口完成搬运。
#pragma CODE_SECTION(GetDCDCControlHandle, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_Step, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCControl_UpdatePWM, ".TI.ramfunc")
#pragma CODE_SECTION(DCDCPI_Step, ".TI.ramfunc")

/**
 * @brief 获取 DC-DC 闭环的静态句柄。
 * @return 静态对象 dcdc_control_controller 的地址，初始化、Timer1 和 SEQ1 中断共用。
 */
DCDCControlController *GetDCDCControlHandle(void)
{
    return &dcdc_control_controller;
}

/**
 * @brief 在开放中断前根据 Config 换算两环 PI 参数和外环平均系数，闭环保持关闭。
 * @param[in,out] p DC-DC 闭环句柄，读取 Config，写入 Loop 并设置 State.Initialized。
 * @return 无。
 */
void DCDCControl_Init(DCDCControlController *p)
{
    // 外环每 VLoopDivider 次中断执行一次，积分参数按外环实际频率换算。
    float vLoopFs = p->Config.ISRFrequencyHz / (float)p->Config.VLoopDivider;

    p->State.Enable = 0U;
    p->State.Initialized = 0U;

    // 电压外环：误差单位 V，输出电感电流给定 A。
    p->Loop.VLoop.Kp = p->Config.VLoopKp;
    p->Loop.VLoop.KiTs = p->Config.VLoopKi / vLoopFs;
    p->Loop.VLoop.OutMax = p->Config.IRefMax;
    p->Loop.VLoop.OutMin = p->Config.IRefMin;
    p->Loop.VLoop.Integral = 0.0f;

    // 电流内环：误差单位 A，输出 ePWM1 占空比。
    p->Loop.ILoop.Kp = p->Config.ILoopKp;
    p->Loop.ILoop.KiTs = p->Config.ILoopKi / p->Config.ISRFrequencyHz;
    p->Loop.ILoop.OutMax = p->Config.DutyMax;
    p->Loop.ILoop.OutMin = p->Config.DutyMin;
    p->Loop.ILoop.Integral = 0.0f;

    p->Loop.InvVLoopDivider = 1.0f / (float)p->Config.VLoopDivider;
    p->State.VRef = p->Config.VRefTarget;
    p->State.Initialized = 1U;
}

/**
 * @brief 在标定完成、LLC 已运行且 Boost 已解封后，以当前电流、占空比和母线电压预置初值，无扰切入闭环（后续软启动进度由状态机更新 State.VRef）。
 * @param[in,out] p DC-DC 闭环句柄，预置两环积分器、在线电压给定初值和分频计数，最后置 State.Enable。
 * @return 无。
 */
void DCDCControl_Enable(DCDCControlController *p)
{
    volatile ADCSample *adc = GetADCSampleHandle();
    // 用瞬时值预置，避免 8 Hz 滤波值滞后导致切换首拍偏差。
    float vBus = adc->V_400.Gain * adc->V_400.Voltage + adc->V_400.Offset;
    float iL = adc->I_L.Gain * adc->I_L.Voltage + adc->I_L.Offset;

    // 外环积分器预置为当前电流，内环积分器预置为当前占空比，首拍误差约为零时输出不跳变。
    DCDCPI_Preset(&p->Loop.VLoop, iL);
    DCDCPI_Preset(&p->Loop.ILoop, GetEPWM1DriveHandle()->PWM.Duty);
    p->State.VRef = vBus;
    p->State.VBus = vBus;
    p->State.IL = iL;
    p->State.IRef = p->Loop.VLoop.Integral;
    p->State.Duty = p->Loop.ILoop.Integral;
    p->State.VLoopCount = 0U;
    p->State.VBusSum = 0.0f;
    p->State.Enable = 1U;                                       // 预置完成后再使能，SEQ1 中断下一拍开始计算。
}

/**
 * @brief 停止闭环计算和 PWM 写入，输出封锁与占空比清零由调用方负责。
 * @param[in,out] p DC-DC 闭环句柄，清除 State.Enable。
 * @return 无。
 */
void DCDCControl_Disable(DCDCControlController *p)
{
    p->State.Enable = 0U;
}

/**
 * @brief 每 20 us 在 SEQ1 中断中执行一次电流内环，并按分频执行电压外环；闭环未使能时直接返回。
 * @param[in,out] p DC-DC 闭环句柄，读取在线给定 State.VRef，更新反馈、积分状态和输出占空比。
 * @param[in] adc 采样句柄，读取 I_L（本拍 SEQ1）和 V_400（SEQ2 最近一次）的引脚电压与标定参数。
 * @return 无。
 */
void DCDCControl_Step(DCDCControlController *p, volatile ADCSample *adc)
{
    if (p->State.Enable == 0U)
    {
        return;
    }

    // 内环反馈使用本拍瞬时值（ePWM1 零点采样，对应平均电感电流）；
    // 外环在一个分频周期内累加 V_400 瞬时值，取平均作为简单的抗混叠滤波。
    p->State.IL = adc->I_L.Gain * adc->I_L.Voltage + adc->I_L.Offset;
    p->State.VBusSum += adc->V_400.Gain * adc->V_400.Voltage + adc->V_400.Offset;

    if (++p->State.VLoopCount >= p->Config.VLoopDivider)
    {
        p->State.VLoopCount = 0U;
        p->State.VBus = p->State.VBusSum * p->Loop.InvVLoopDivider;
        p->State.VBusSum = 0.0f;

        // 电压外环：母线电压误差（State.VRef 由状态机在线给定）→ 电感电流给定。
        p->State.IRef = DCDCPI_Step(&p->Loop.VLoop, p->State.VRef - p->State.VBus);
    }

    // 电流内环：电感电流误差 → ePWM1 占空比。
    p->State.Duty = DCDCPI_Step(&p->Loop.ILoop, p->State.IRef - p->State.IL);
}

/**
 * @brief 闭环使能时将内环占空比写入 ePWM1 比较影子寄存器（下一零点装载），未使能时不改写。
 * @param[in] p DC-DC 闭环句柄，读取 State.Enable 和 State.Duty。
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
 * @brief 执行一次位置式 PI，带条件积分抗饱和。
 * @param[in,out] pi PI 对象，读取增益和限幅，按饱和情况更新积分状态。
 * @param[in] error 本拍误差（给定 - 反馈）。
 * @return 限幅后的 PI 输出。
 */
static float DCDCPI_Step(DCDCPI *pi, float error)
{
    float integral = pi->Integral + pi->KiTs * error;
    float out = pi->Kp * error + integral;

    // 输出饱和时，仅当误差使输出退出饱和才保留本拍积分，否则冻结积分防止饱和累积。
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
 * @brief 将积分状态预置为限幅后的给定输出，用于无扰切换。
 * @param[in,out] pi PI 对象，读取限幅并写入积分状态。
 * @param[in] out 期望的切换首拍输出。
 * @return 无。
 */
static void DCDCPI_Preset(DCDCPI *pi, float out)
{
    if (out > pi->OutMax)
    {
        out = pi->OutMax;
    }
    else if (out < pi->OutMin)
    {
        out = pi->OutMin;
    }
    pi->Integral = out;
}
