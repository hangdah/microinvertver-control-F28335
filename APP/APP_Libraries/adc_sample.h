/**
 * @file    adc_sample.h
 * @brief   八路 ADC 同步采样通道映射、采样句柄结构体与处理接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_ADC_SAMPLE_H_
#define APP_APP_LIBRARIES_ADC_SAMPLE_H_

#include "DSP2833x_Device.h"

/*
 * ADC 同步采样对与物理量映射关系（双排序器独立运行，SMODE_SEL = 1）：
 *
 *   采样对  | ADCINA (S/H-A) | ADCINB (S/H-B) | 所属区域        | 配对与优化理由
 *   --------|----------------|----------------|-----------------|---------------------------------------------------
 *   Pair 0  | A0 = V_in      | B0 = I_in      | 输入侧（低压）  | 同步算输入功率，供保护及后续 MPPT 使用
 *   Pair 1  | A1 = V_75      | B1 = I_L       | Boost 级（低压）| 同步采 75 V 软启动/过压保护与电感电流内环
 *   Pair 2  | A2 = V_400     | B2 = V_out     | 高压双电压      | 逆变侧同拍拿母线前馈与输出电压；DC-DC 侧可共用读 V_400
 *   Pair 3  | A3 = I_L_inv   | B3 = I_L_out   | 逆变 LCL 双电流 | 严格同步锁存，做差得电容电流 i_C = I_L_inv - I_L_out
 *
 * 排序器与结果寄存器分配：
 *   SEQ1（ePWM1 零点每 3 周期 SOCA，50 kHz，低压 DC-DC 侧，MAX_CONV1 = 1）：
 *     CONV00 = 0 (Pair 0) -> ADCRESULT0 = V_in (A0),  ADCRESULT1 = I_in (B0)
 *     CONV01 = 1 (Pair 1) -> ADCRESULT2 = V_75 (A1),  ADCRESULT3 = I_L  (B1)
 *
 *   SEQ2（ePWM3 峰值 SOCB，50 kHz，高压与逆变侧，MAX_CONV2 = 1）：
 *     CONV08 = 2 (Pair 2) -> ADCRESULT8  = V_400   (A2), ADCRESULT9  = V_out   (B2)
 *     CONV09 = 3 (Pair 3) -> ADCRESULT10 = I_L_inv (A3), ADCRESULT11 = I_L_out (B3)
 */

typedef struct
{
    float Gain;                 // 每伏引脚电压对应的物理量变化量
    float Offset;               // 零点偏移，单位与实际值相同
    Uint16 Raw;                 // 右对齐的 12 位采样码
    float Voltage;              // 本次 ADC 引脚电压，单位 V
    float FilteredVoltage;      // 一阶低通滤波后的引脚电压，单位 V
    float ActualValue;          // 采样实际值，单位由通道标定决定
} ADCSampleChannel;

typedef struct
{
    /* Pair 0：输入侧（低压），由 SEQ1 同步采样 */
    ADCSampleChannel V_in;      // ADCINA0 -> SEQ1 ADCRESULT0，输入电压
    ADCSampleChannel I_in;      // ADCINB0 -> SEQ1 ADCRESULT1，输入电流

    /* Pair 1：Boost 级（低压），由 SEQ1 同步采样 */
    ADCSampleChannel V_75;      // ADCINA1 -> SEQ1 ADCRESULT2，Boost 级 75 V 母线电压
    ADCSampleChannel I_L;       // ADCINB1 -> SEQ1 ADCRESULT3，Boost 电感电流

    /* Pair 2：高压双电压，由 SEQ2 同步采样（DC-DC 侧可直接读取 V_400） */
    ADCSampleChannel V_400;     // ADCINA2 -> SEQ2 ADCRESULT8，400 V 直流母线电压
    ADCSampleChannel V_out;     // ADCINB2 -> SEQ2 ADCRESULT9，逆变输出交流电压

    /* Pair 3：逆变 LCL 双电流，由 SEQ2 严格同步采样 */
    ADCSampleChannel I_L_inv;   // ADCINA3 -> SEQ2 ADCRESULT10，逆变桥侧电感电流
    ADCSampleChannel I_L_out;   // ADCINB3 -> SEQ2 ADCRESULT11，逆变输出/网侧电感电流
} ADCSample;

volatile ADCSample *GetADCSampleHandle(void);
void ADCSample_ProcessSeq1(volatile ADCSample *p);
void ADCSample_ProcessSeq2(volatile ADCSample *p);

#endif /* APP_APP_LIBRARIES_ADC_SAMPLE_H_ */
