/*
 * adc_sample.c
 *
 * 八路同步采样数据处理模块（按双排序器 SEQ1 / SEQ2 分别更新）：
 *   Pair 0（输入侧，低压）  ：A0 = V_in，   B0 = I_in    -> SEQ1 ADCRESULT0 / ADCRESULT1
 *   Pair 1（Boost 级，低压）：A1 = V_75，   B1 = I_L     -> SEQ1 ADCRESULT2 / ADCRESULT3
 *   Pair 2（高压双电压）    ：A2 = V_400，  B2 = V_out   -> SEQ2 ADCRESULT8 / ADCRESULT9（DC-DC 侧共用读 V_400）
 *   Pair 3（逆变 LCL 双电流）：A3 = I_L_inv，B3 = I_L_out -> SEQ2 ADCRESULT10 / ADCRESULT11
 */

#include "adc_sample.h"

static const float ADC_VOLTS_PER_COUNT = 3.0f / 4095.0f;  // 编译期计算每个采样码对应的电压（V）。
#define ADC_IIR_ALPHA          0.001f  // 一阶低通滤波系数，越小越平滑，响应越慢。

// 实际值 = Gain × 滤波后的引脚电压 + Offset。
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
 * @brief 处理 SEQ1（低压 DC-DC 侧）两对同步采样结果，更新 V_in、I_in、V_75 和 I_L。
 * @param[in,out] p 读取四路滤波历史和标定参数，更新对应通道的原始码、电压、滤波值和实际值。
 * @return 无。
 */
#pragma CODE_SECTION(ADCSample_ProcessSeq1, ".TI.ramfunc")
void ADCSample_ProcessSeq1(volatile ADCSample *p)
{
    // 1. 读取 SEQ1 原始码（结果寄存器左对齐，右移 4 位取出有效的 12 位）。
    //    Pair 0: A0 = V_in (ADCRESULT0), B0 = I_in (ADCRESULT1)，同步计算输入功率。
    //    Pair 1: A1 = V_75 (ADCRESULT2), B1 = I_L  (ADCRESULT3)，同步采 75 V 与电感电流内环。
    p->V_in.Raw = AdcRegs.ADCRESULT0 >> 4;
    p->I_in.Raw = AdcRegs.ADCRESULT1 >> 4;
    p->V_75.Raw = AdcRegs.ADCRESULT2 >> 4;
    p->I_L.Raw  = AdcRegs.ADCRESULT3 >> 4;

    // 2. 将 0～4095 的原始码换算为 0～3.0 V 的引脚电压。
    p->V_in.Voltage = (float)p->V_in.Raw * ADC_VOLTS_PER_COUNT;
    p->I_in.Voltage = (float)p->I_in.Raw * ADC_VOLTS_PER_COUNT;
    p->V_75.Voltage = (float)p->V_75.Raw * ADC_VOLTS_PER_COUNT;
    p->I_L.Voltage  = (float)p->I_L.Raw  * ADC_VOLTS_PER_COUNT;

    // 3. 一阶低通滤波，每次用当前电压与上次滤波值之差的 0.1% 修正滤波值。
    p->V_in.FilteredVoltage += ADC_IIR_ALPHA * (p->V_in.Voltage - p->V_in.FilteredVoltage);
    p->I_in.FilteredVoltage += ADC_IIR_ALPHA * (p->I_in.Voltage - p->I_in.FilteredVoltage);
    p->V_75.FilteredVoltage += ADC_IIR_ALPHA * (p->V_75.Voltage - p->V_75.FilteredVoltage);
    p->I_L.FilteredVoltage  += ADC_IIR_ALPHA * (p->I_L.Voltage  - p->I_L.FilteredVoltage);

    // 4. 按各通道增益和零点偏移换算实际值，保留滤波历史的电压单位。
    p->V_in.ActualValue = p->V_in.Gain * p->V_in.FilteredVoltage + p->V_in.Offset;
    p->I_in.ActualValue = p->I_in.Gain * p->I_in.FilteredVoltage + p->I_in.Offset;
    p->V_75.ActualValue = p->V_75.Gain * p->V_75.FilteredVoltage + p->V_75.Offset;
    p->I_L.ActualValue  = p->I_L.Gain  * p->I_L.FilteredVoltage  + p->I_L.Offset;
}

/**
 * @brief 处理 SEQ2（逆变侧）两对同步采样结果，更新 V_400、V_out、I_L_inv 和 I_L_out。
 * @param[in,out] p 读取四路滤波历史和标定参数，更新对应通道的原始码、电压、滤波值和实际值。
 * @return 无。
 */
#pragma CODE_SECTION(ADCSample_ProcessSeq2, ".TI.ramfunc")
void ADCSample_ProcessSeq2(volatile ADCSample *p)
{
    // 1. 读取 SEQ2 原始码（独立排序器模式下 SEQ2 结果位于 ADCRESULT8～ADCRESULT11，右移 4 位取 12 位）。
    //    Pair 2: A2 = V_400   (ADCRESULT8),  B2 = V_out   (ADCRESULT9)，零时间差获取母线前馈与输出电压。
    //    Pair 3: A3 = I_L_inv (ADCRESULT10), B3 = I_L_out (ADCRESULT11)，同步锁存以便直接做差求电容电流 i_C。
    p->V_400.Raw   = AdcRegs.ADCRESULT8  >> 4;
    p->V_out.Raw   = AdcRegs.ADCRESULT9  >> 4;
    p->I_L_inv.Raw = AdcRegs.ADCRESULT10 >> 4;
    p->I_L_out.Raw = AdcRegs.ADCRESULT11 >> 4;

    // 2. 将 0～4095 的原始码换算为 0～3.0 V 的引脚电压。
    p->V_400.Voltage   = (float)p->V_400.Raw   * ADC_VOLTS_PER_COUNT;
    p->V_out.Voltage   = (float)p->V_out.Raw   * ADC_VOLTS_PER_COUNT;
    p->I_L_inv.Voltage = (float)p->I_L_inv.Raw * ADC_VOLTS_PER_COUNT;
    p->I_L_out.Voltage = (float)p->I_L_out.Raw * ADC_VOLTS_PER_COUNT;

    // 3. 一阶低通滤波，每次用当前电压与上次滤波值之差的 0.1% 修正滤波值。
    p->V_400.FilteredVoltage   += ADC_IIR_ALPHA * (p->V_400.Voltage   - p->V_400.FilteredVoltage);
    p->V_out.FilteredVoltage   += ADC_IIR_ALPHA * (p->V_out.Voltage   - p->V_out.FilteredVoltage);
    p->I_L_inv.FilteredVoltage += ADC_IIR_ALPHA * (p->I_L_inv.Voltage - p->I_L_inv.FilteredVoltage);
    p->I_L_out.FilteredVoltage += ADC_IIR_ALPHA * (p->I_L_out.Voltage - p->I_L_out.FilteredVoltage);

    // 4. 按各通道增益和零点偏移换算实际值，保留滤波历史的电压单位。
    p->V_400.ActualValue   = p->V_400.Gain   * p->V_400.FilteredVoltage   + p->V_400.Offset;
    p->V_out.ActualValue   = p->V_out.Gain   * p->V_out.FilteredVoltage   + p->V_out.Offset;
    p->I_L_inv.ActualValue = p->I_L_inv.Gain * p->I_L_inv.FilteredVoltage + p->I_L_inv.Offset;
    p->I_L_out.ActualValue = p->I_L_out.Gain * p->I_L_out.FilteredVoltage + p->I_L_out.Offset;
}
