/**
 * @file    adc_sample.c
 * @brief   八路 ADC 同步采样原始码读取、引脚电压换算与瞬时物理量标定换算。
 * @author  dah
 */

#include "adc_sample.h"

static const float ADC_VOLTS_PER_COUNT = 3.0f / 4095.0f;  // 编译期计算每个采样码对应的电压（V）。

// 实际值 = Gain × 引脚电压 + Offset。
// Gain 为增益，1.0f 表示不缩放；Offset 为零点偏移，0.0f 表示不偏移。
// 各通道独立标定，未标定时实际值仍为引脚电压（V）。其余成员初始为零。
static volatile ADCSample adc_sample =
{
    /* Pair 0：输入侧（低压） */
    .V_in    = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINA0 -> SEQ1 ADCRESULT0，输入电压
    .I_in    = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINB0 -> SEQ1 ADCRESULT1，输入电流
    /* Pair 1：Boost 级（低压） */
    .V_75    = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINA1 -> SEQ1 ADCRESULT2，Boost 级 75 V 母线电压
    .I_L     = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINB1 -> SEQ1 ADCRESULT3，Boost 电感电流
    /* Pair 2：高压双电压 */
    .V_400   = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINA2 -> SEQ2 ADCRESULT8，400 V 母线电压
    .V_out   = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINB2 -> SEQ2 ADCRESULT9，逆变输出电压
    /* Pair 3：逆变 LCL 双电流 */
    .I_L_inv = {.Gain = 1.0f, .Offset = 0.0f},  // ADCINA3 -> SEQ2 ADCRESULT10，逆变桥侧电感电流
    .I_L_out = {.Gain = 1.0f, .Offset = 0.0f}   // ADCINB3 -> SEQ2 ADCRESULT11，逆变输出/网侧电感电流
};

/**
 * @brief 获取八路共用的采样句柄，由 SEQ1 和 SEQ2 中断分别更新。
 * @return 当前采样数据的地址。
 */
#pragma CODE_SECTION(GetADCSampleHandle, ".TI.ramfunc")
volatile ADCSample *GetADCSampleHandle(void)
{
    return &adc_sample;
}

/**
 * @brief 处理 SEQ1（低压 DC-DC 侧）两对同步采样结果，更新 V_in、I_in、V_75 和 I_L 的原始码、引脚电压与瞬时实际值。
 * @param[in,out] p 读取四路标定参数，更新对应通道的 Raw、Voltage 和 ActualValue。
 * @return 无。
 */
#pragma CODE_SECTION(ADCSample_ProcessSeq1, ".TI.ramfunc")
void ADCSample_ProcessSeq1(volatile ADCSample *p)
{
    Uint16 rawVIn;
    Uint16 rawIIn;
    Uint16 rawV75;
    Uint16 rawIL;
    float vInVolt;
    float iInVolt;
    float v75Volt;
    float iLVolt;

    // 1. 读取 SEQ1 原始码（结果寄存器左对齐，右移 4 位取出有效的 12 位）。
    //    Pair 0: A0 = V_in (ADCRESULT0), B0 = I_in (ADCRESULT1)，同步计算输入功率。
    //    Pair 1: A1 = V_75 (ADCRESULT2), B1 = I_L  (ADCRESULT3)，同步采 75 V 与电感电流内环。
    rawVIn = AdcRegs.ADCRESULT0 >> 4;
    rawIIn = AdcRegs.ADCRESULT1 >> 4;
    rawV75 = AdcRegs.ADCRESULT2 >> 4;
    rawIL  = AdcRegs.ADCRESULT3 >> 4;

    p->V_in.Raw = rawVIn;
    p->I_in.Raw = rawIIn;
    p->V_75.Raw = rawV75;
    p->I_L.Raw  = rawIL;

    // 2. 将 0～4095 的原始码换算为 0～3.0 V 的引脚电压。
    vInVolt = (float)rawVIn * ADC_VOLTS_PER_COUNT;
    iInVolt = (float)rawIIn * ADC_VOLTS_PER_COUNT;
    v75Volt = (float)rawV75 * ADC_VOLTS_PER_COUNT;
    iLVolt  = (float)rawIL  * ADC_VOLTS_PER_COUNT;

    p->V_in.Voltage = vInVolt;
    p->I_in.Voltage = iInVolt;
    p->V_75.Voltage = v75Volt;
    p->I_L.Voltage  = iLVolt;

    // 3. 按各通道增益和零点偏移换算瞬时实际值，供各控制模块按需做滤波或平均处理。
    p->V_in.ActualValue = p->V_in.Gain * vInVolt + p->V_in.Offset;
    p->I_in.ActualValue = p->I_in.Gain * iInVolt + p->I_in.Offset;
    p->V_75.ActualValue = p->V_75.Gain * v75Volt + p->V_75.Offset;
    p->I_L.ActualValue  = p->I_L.Gain  * iLVolt  + p->I_L.Offset;
}

/**
 * @brief 处理 SEQ2（逆变侧）两对同步采样结果，更新 V_400、V_out、I_L_inv 和 I_L_out 的原始码、引脚电压与瞬时实际值。
 * @param[in,out] p 读取四路标定参数，更新对应通道的 Raw、Voltage 和 ActualValue。
 * @return 无。
 */
#pragma CODE_SECTION(ADCSample_ProcessSeq2, ".TI.ramfunc")
void ADCSample_ProcessSeq2(volatile ADCSample *p)
{
    Uint16 rawV400;
    Uint16 rawVOut;
    Uint16 rawILInv;
    Uint16 rawILOut;
    float v400Volt;
    float vOutVolt;
    float iLInvVolt;
    float iLOutVolt;

    // 1. 读取 SEQ2 原始码（独立排序器模式下 SEQ2 结果位于 ADCRESULT8～ADCRESULT11，右移 4 位取 12 位）。
    //    Pair 2: A2 = V_400   (ADCRESULT8),  B2 = V_out   (ADCRESULT9)，零时间差获取母线前馈与输出电压。
    //    Pair 3: A3 = I_L_inv (ADCRESULT10), B3 = I_L_out (ADCRESULT11)，同步锁存以便直接做差求电容电流 i_C。
    rawV400  = AdcRegs.ADCRESULT8  >> 4;
    rawVOut  = AdcRegs.ADCRESULT9  >> 4;
    rawILInv = AdcRegs.ADCRESULT10 >> 4;
    rawILOut = AdcRegs.ADCRESULT11 >> 4;

    p->V_400.Raw   = rawV400;
    p->V_out.Raw   = rawVOut;
    p->I_L_inv.Raw = rawILInv;
    p->I_L_out.Raw = rawILOut;

    // 2. 将 0～4095 的原始码换算为 0～3.0 V 的引脚电压。
    v400Volt  = (float)rawV400  * ADC_VOLTS_PER_COUNT;
    vOutVolt  = (float)rawVOut  * ADC_VOLTS_PER_COUNT;
    iLInvVolt = (float)rawILInv * ADC_VOLTS_PER_COUNT;
    iLOutVolt = (float)rawILOut * ADC_VOLTS_PER_COUNT;

    p->V_400.Voltage   = v400Volt;
    p->V_out.Voltage   = vOutVolt;
    p->I_L_inv.Voltage = iLInvVolt;
    p->I_L_out.Voltage = iLOutVolt;

    // 3. 按各通道增益和零点偏移换算瞬时实际值，供各控制模块按需做滤波或平均处理。
    p->V_400.ActualValue   = p->V_400.Gain   * v400Volt  + p->V_400.Offset;
    p->V_out.ActualValue   = p->V_out.Gain   * vOutVolt  + p->V_out.Offset;
    p->I_L_inv.ActualValue = p->I_L_inv.Gain * iLInvVolt + p->I_L_inv.Offset;
    p->I_L_out.ActualValue = p->I_L_out.Gain * iLOutVolt + p->I_L_out.Offset;
}
