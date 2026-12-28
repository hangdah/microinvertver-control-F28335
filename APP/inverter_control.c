/**
 * @file    inverter_control.c
 * @brief   逆变双闭环控制（50 Hz 离网 QPR 外环 + 多路前馈 + P 电流内环，50 kHz 调度）。
 * @author  dah
 */

#include "inverter_control.h"
#include "inverter_drive.h"
#include <math.h>

#define INVERTER_CONTROL_TWO_PI  6.2831853f

// 默认值在程序装载时建立；QPR、P 增益、前馈增益与限幅均为占位值，须按仿真与硬件实测整定。
static InverterControlController inverter_control_controller =
{
    // InverterControlConfig Config
    {
        50000.0f,       // SEQ2 中断频率，Hz
        50.0f,          // 离网输出基波频率，Hz
        311.127f,       // 离网输出电压目标峰值，V（220 Vrms * sqrt(2)）
        0.05f,          // 电压外环 QPR 比例增益 Kp，A/V（待整定）
        20.0f,          // 电压外环 QPR 谐振增益 Kr，A/V（待整定）
        6.2831853f,     // 电压外环 QPR 截止角频率 wc，rad/s（对应 1 Hz，待整定）
        10.0f,          // 电压外环 QPR 输出对称限幅，A（待整定）
        1.0f,           // 输出电流 I_L_out 前馈增益 Gain（待整定）
        15.0f,          // 合成内环电感电流参考对称限幅，A（待整定）
        5.0f,           // 电流内环 P 控制器比例增益，V/A（待整定）
        1.0f,           // 输出电压 V_out 前馈增益
        50.0f,          // 母线电压除法防除零下限，V（待按工作母线调整）
        0.95f           // 调制度 m 对称限幅
    },
    {{0}},              // InverterControlLoop Loop：初始化时换算
    {0}                 // InverterControlRunState State：闭环默认关闭
};

static float InverterQPR_Step(InverterQPR *qpr, float error);
static void InverterSineRef_Advance(InverterSineRef *s);
static float InverterControl_Clamp(float value, float minVal, float maxVal);

// 50 kHz 中断与停机路径调用的函数放入 RAM 运行，Flash 构建由系统入口完成函数搬运。
#pragma CODE_SECTION(GetInverterControlHandle, ".TI.ramfunc")
#pragma CODE_SECTION(InverterControl_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(InverterControl_Step, ".TI.ramfunc")
#pragma CODE_SECTION(InverterControl_UpdatePWM, ".TI.ramfunc")
#pragma CODE_SECTION(InverterQPR_Step, ".TI.ramfunc")
#pragma CODE_SECTION(InverterSineRef_Advance, ".TI.ramfunc")
#pragma CODE_SECTION(InverterControl_Clamp, ".TI.ramfunc")

/**
 * @brief 获取逆变闭环控制的静态句柄。
 * @return 静态对象 inverter_control_controller 的地址，初始化、Timer1 和 SEQ2 中断共用。
 */
InverterControlController *GetInverterControlHandle(void)
{
    return &inverter_control_controller;
}

/**
 * @brief 在开放中断前根据 Config 换算 QPR 预畸变 Tustin 双梯形系数、正交正弦步进与生效限幅，闭环保持关闭。
 * @param[in,out] p 逆变闭环句柄，读取 Config，写入 Loop 并设置 State.Initialized。
 * @return 无。
 */
void InverterControl_Init(InverterControlController *p)
{
    float ts = 1.0f / p->Config.ISRFrequencyHz;
    float w0 = INVERTER_CONTROL_TWO_PI * p->Config.SineFrequencyHz;
    float dTheta = w0 * ts;
    // 预畸变双线性系数 alpha = tan(w0 * Ts / 2)，确保 50 Hz 处谐振频点精确零相移。
    float alpha = (float)tan(0.5f * dTheta);
    float beta = p->Config.VLoopWc * ts;
    float alpha2 = alpha * alpha;
    float invDenom = 1.0f / (1.0f + beta + alpha2);

    p->State.Enable = 0U;
    p->State.Initialized = 0U;

    // 电压外环 QPR 双梯形增量状态空间系数（各系数在 1e-4～1e-2 量级，避免 32 位 float 系数相消）。
    p->Loop.VLoop.Kp = p->Config.VLoopKp;
    p->Loop.VLoop.C1 = 2.0f * (beta + alpha2) * invDenom;
    p->Loop.VLoop.C2 = 2.0f * alpha * invDenom;
    p->Loop.VLoop.Ce = beta * p->Config.VLoopKr * invDenom;
    p->Loop.VLoop.C3 = alpha;
    p->Loop.VLoop.OutMax = p->Config.QPROutMax;
    p->Loop.VLoop.OutMin = -p->Config.QPROutMax;
    p->Loop.VLoop.X1 = 0.0f;
    p->Loop.VLoop.X2 = 0.0f;
    p->Loop.VLoop.ErrPrev = 0.0f;

    // 旋转矩阵正交正弦发生器步进系数，初相位于正弦过零点（sin = 0, cos = 1）。
    p->Loop.SineRef.CosStep = (float)cos(dTheta);
    p->Loop.SineRef.SinStep = (float)sin(dTheta);
    p->Loop.SineRef.SinVal = 0.0f;
    p->Loop.SineRef.CosVal = 1.0f;

    // 复制其余生效参数，运行中 ISR 不读取待应用的 Config。
    p->Loop.VRefPeak = p->Config.VRefPeak;
    p->Loop.ILOutFeedforwardGain = p->Config.ILOutFeedforwardGain;
    p->Loop.IRefMax = p->Config.IRefMax;
    p->Loop.ILoopKp = p->Config.ILoopKp;
    p->Loop.VOutFeedforwardGain = p->Config.VOutFeedforwardGain;
    p->Loop.VBusMin = p->Config.VBusMin;
    p->Loop.ModulationMax = p->Config.ModulationMax;

    p->State.AmplitudeScale = 0.0f;
    p->State.VRef = 0.0f;
    p->State.VOut = 0.0f;
    p->State.VBus = 0.0f;
    p->State.ILInv = 0.0f;
    p->State.ILOut = 0.0f;
    p->State.QPROut = 0.0f;
    p->State.IRef = 0.0f;
    p->State.ILoopOut = 0.0f;
    p->State.VInvRef = 0.0f;
    p->State.Modulation = 0.0f;
    p->State.Initialized = 1U;
}

/**
 * @brief 在标定完成且逆变桥就绪后，清零 QPR 内部状态并将参考正弦复位至过零起点，随后使能闭环。
 * @param[in,out] p 逆变闭环句柄，清零谐振状态、正弦相位和输出观测值，最后置 State.Enable。
 * @return 无。
 */
void InverterControl_Enable(InverterControlController *p)
{
    p->State.Enable = 0U;                                       // 预置期间先禁止 SEQ2 中断进入闭环。

    p->Loop.VLoop.X1 = 0.0f;
    p->Loop.VLoop.X2 = 0.0f;
    p->Loop.VLoop.ErrPrev = 0.0f;
    p->Loop.SineRef.SinVal = 0.0f;
    p->Loop.SineRef.CosVal = 1.0f;

    p->State.AmplitudeScale = 0.0f;                             // 默认从零幅值起步，由软启动或外部调试置 0～1。
    p->State.VRef = 0.0f;
    p->State.QPROut = 0.0f;
    p->State.IRef = 0.0f;
    p->State.ILoopOut = 0.0f;
    p->State.VInvRef = 0.0f;
    p->State.Modulation = 0.0f;

    p->State.Enable = 1U;                                       // 复位完成后再使能，下一拍 SEQ2 中断生效。
}

/**
 * @brief 停止逆变闭环计算与 PWM 写入，清零参考幅值比例；硬件 OST 封锁由调用方负责。
 * @param[in,out] p 逆变闭环句柄，清除 State.Enable 和 State.AmplitudeScale。
 * @return 无。
 */
void InverterControl_Disable(InverterControlController *p)
{
    p->State.Enable = 0U;
    p->State.AmplitudeScale = 0.0f;
}

/**
 * @brief 每 20 us 在 SEQ2 中断中执行一次逆变双闭环计算（QPR 外环 + 电流前馈 + P 内环 + 电压/母线前馈）并检测逆变桥 OST。
 * @param[in,out] p 逆变闭环句柄，读取参考缩放与生效参数，更新反馈、控制状态与调制度。
 * @param[in] adc 采样句柄，读取本拍同步锁存的 V_400、V_out、I_L_inv 和 I_L_out 瞬时引脚电压与标定参数。
 * @return 无。
 */
void InverterControl_Step(InverterControlController *p, volatile ADCSample *adc)
{
    InverterController *inv;
    float vBus;
    float vOut;
    float iLInv;
    float iLOut;
    float vRef;
    float qprOut;
    float iRef;
    float iLoopOut;
    float vInvRef;
    float vBusEff;
    float modulation;

    if (p->State.Enable == 0U)
    {
        return;
    }

    inv = GetInverterHandle();
    if (inv->State.Running == 0U)
    {
        return;
    }

    // 任一逆变桥臂硬件跳闸时立即关闭闭环并封锁整桥，同时清除 Running 供状态机联动停机。
    if ((EPwm3Regs.TZFLG.bit.OST != 0U) || (EPwm4Regs.TZFLG.bit.OST != 0U))
    {
        InverterControl_Disable(p);
        Inverter_Disable(inv);
        return;
    }

    // 1. 直接由本拍同步采样的瞬时引脚电压换算四路物理量，避免 8 Hz 低通滤波带来的衰减与相移。
    vBus = adc->V_400.Gain * adc->V_400.Voltage + adc->V_400.Offset;
    vOut = adc->V_out.Gain * adc->V_out.Voltage + adc->V_out.Offset;
    iLInv = adc->I_L_inv.Gain * adc->I_L_inv.Voltage + adc->I_L_inv.Offset;
    iLOut = adc->I_L_out.Gain * adc->I_L_out.Voltage + adc->I_L_out.Offset;

    // 2. 生成当前拍 50 Hz 正弦参考电压 V_Ref，随后推进正交相位至下一拍。
    vRef = p->Loop.VRefPeak * p->State.AmplitudeScale * p->Loop.SineRef.SinVal;
    InverterSineRef_Advance(&p->Loop.SineRef);

    // 3. 电压外环：QPR 控制器根据电压误差 (V_Ref - V_out) 输出电容电流参考。
    qprOut = InverterQPR_Step(&p->Loop.VLoop, vRef - vOut);

    // 4. 叠加输出电流前馈 (Gain * I_L_out) 并做内环电感电流参考对称限幅。
    iRef = InverterControl_Clamp(qprOut + p->Loop.ILOutFeedforwardGain * iLOut,
                                 -p->Loop.IRefMax, p->Loop.IRefMax);

    // 5. 电流内环：P 控制器根据电感电流误差 (I_ref - I_L_inv) 输出桥臂补偿电压。
    iLoopOut = p->Loop.ILoopKp * (iRef - iLInv);

    // 6. 叠加输出电压前馈 (+ V_out * K_ff_v)。
    vInvRef = iLoopOut + p->Loop.VOutFeedforwardGain * vOut;

    // 7. 除以母线电压 V_400 归一化得到调制度 m，带母线下限防除零并对称限幅。
    vBusEff = (vBus > p->Loop.VBusMin) ? vBus : p->Loop.VBusMin;
    modulation = InverterControl_Clamp(vInvRef / vBusEff,
                                       -p->Loop.ModulationMax, p->Loop.ModulationMax);

    // 8. 刷新 CCS 观测状态。
    p->State.VBus = vBus;
    p->State.VOut = vOut;
    p->State.ILInv = iLInv;
    p->State.ILOut = iLOut;
    p->State.VRef = vRef;
    p->State.QPROut = qprOut;
    p->State.IRef = iRef;
    p->State.ILoopOut = iLoopOut;
    p->State.VInvRef = vInvRef;
    p->State.Modulation = modulation;
}

/**
 * @brief 闭环使能且逆变桥运行时，将本拍计算出的调制度写入 ePWM3/4 影子寄存器。
 * @param[in] p 逆变闭环句柄，读取 State.Enable 和 State.Modulation。
 * @return 无。
 */
void InverterControl_UpdatePWM(InverterControlController *p)
{
    InverterController *inv = GetInverterHandle();

    if ((p->State.Enable != 0U) && (inv->State.Running != 0U))
    {
        Inverter_SetModulation(inv, p->State.Modulation);
    }
}

/**
 * @brief 执行一次预畸变 Tustin 双梯形 QPR 计算，带条件抗饱和保护。
 * @param[in,out] qpr QPR 对象，读取离散系数与限幅，按饱和情况更新谐振状态 X1/X2 及上次误差。
 * @param[in] error 本拍电压误差（V_Ref - V_out），单位 V。
 * @return 限幅后的 QPR 输出，单位 A。
 */
static float InverterQPR_Step(InverterQPR *qpr, float error)
{
    // 增量式更新同相谐振分量 X1，等价于预畸变双线性变换后的准谐振传递函数。
    float dx1 = qpr->Ce * (error + qpr->ErrPrev) - qpr->C1 * qpr->X1 - qpr->C2 * qpr->X2;
    float x1 = qpr->X1 + dx1;
    float out = qpr->Kp * error + x1;

    // 输出饱和时仅当误差推动退出饱和才更新谐振状态，防止饱和期间状态发散。
    if (out > qpr->OutMax)
    {
        out = qpr->OutMax;
        if (error < 0.0f)
        {
            qpr->X2 += qpr->C3 * (x1 + qpr->X1);
            qpr->X1 = x1;
        }
    }
    else if (out < qpr->OutMin)
    {
        out = qpr->OutMin;
        if (error > 0.0f)
        {
            qpr->X2 += qpr->C3 * (x1 + qpr->X1);
            qpr->X1 = x1;
        }
    }
    else
    {
        qpr->X2 += qpr->C3 * (x1 + qpr->X1);
        qpr->X1 = x1;
    }

    qpr->ErrPrev = error;
    return out;
}

/**
 * @brief 推进旋转矩阵正交正弦发生器一拍，并用一步牛顿近似维持单位幅值。
 * @param[in,out] s 正交正弦发生器对象，读取步进系数并更新 SinVal 与 CosVal。
 * @return 无。
 */
static void InverterSineRef_Advance(InverterSineRef *s)
{
    float sinNext = s->SinVal * s->CosStep + s->CosVal * s->SinStep;
    float cosNext = s->CosVal * s->CosStep - s->SinVal * s->SinStep;
    // 一步牛顿幅值归一化：1.5 - 0.5 * (sin^2 + cos^2)，消除单精度浮点长期运行幅值漂移。
    float norm = 1.5f - 0.5f * (sinNext * sinNext + cosNext * cosNext);

    s->SinVal = sinNext * norm;
    s->CosVal = cosNext * norm;
}

/**
 * @brief 将输入浮点量限幅到 [minVal, maxVal]。
 * @param[in] value 待限幅值。
 * @param[in] minVal 下限。
 * @param[in] maxVal 上限。
 * @return 限幅后的结果。
 */
static float InverterControl_Clamp(float value, float minVal, float maxVal)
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
