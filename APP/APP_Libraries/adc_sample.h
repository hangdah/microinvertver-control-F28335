/**
 * @file    adc_sample.h
 * @brief   八路 ADC 同步采样通道映射、采样句柄、上电零偏自校准与处理接口声明。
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

// 零偏自校准检查结果枚举。
typedef enum
{
    ADC_CALIB_BUSY = 0,         // 仍在采集累加中
    ADC_CALIB_PASS = 1,         // 校准通过并已回写各路 Offset
    ADC_CALIB_FAIL = 2          // 存在通道静态零点电压越界，详见 FaultMask
} ADCZeroCalibResult;

// 零偏自校准越界通道位掩码。
#define ADC_CALIB_FAULT_I_IN    (1U << 0)
#define ADC_CALIB_FAULT_I_L     (1U << 1)
#define ADC_CALIB_FAULT_V_OUT   (1U << 2)
#define ADC_CALIB_FAULT_I_L_INV (1U << 3)
#define ADC_CALIB_FAULT_I_L_OUT (1U << 4)

typedef struct
{
    float Gain;                 // 每伏引脚电压对应的物理量变化量
    float Offset;               // 零点偏移，单位与实际值相同
    Uint16 Raw;                 // 右对齐的 12 位采样码
    float Voltage;              // 本次 ADC 引脚电压，单位 V
    float ZeroVoltage;          // 上电自校准测得的静态零点引脚电压，单位 V
    float ActualValue;          // 本次采样换算后的瞬时实际值，单位由通道标定决定
} ADCSampleChannel;

typedef struct
{
    /* Pair 0：输入侧（低压），由 SEQ1 同步采样 */
    ADCSampleChannel V_in;      // ADCINA0 -> SEQ1 ADCRESULT0，输入电压（直流带压，不参与自动清零）
    ADCSampleChannel I_in;      // ADCINB0 -> SEQ1 ADCRESULT1，输入电流

    /* Pair 1：Boost 级（低压），由 SEQ1 同步采样 */
    ADCSampleChannel V_75;      // ADCINA1 -> SEQ1 ADCRESULT2，Boost 级 75 V 母线电压（不参与自动清零）
    ADCSampleChannel I_L;       // ADCINB1 -> SEQ1 ADCRESULT3，Boost 电感电流

    /* Pair 2：高压双电压，由 SEQ2 同步采样 */
    ADCSampleChannel V_400;     // ADCINA2 -> SEQ2 ADCRESULT8，400 V 直流母线电压（不参与自动清零）
    ADCSampleChannel V_out;     // ADCINB2 -> SEQ2 ADCRESULT9，逆变输出交流电压（离网模式可自动清零）

    /* Pair 3：逆变 LCL 双电流，由 SEQ2 严格同步采样 */
    ADCSampleChannel I_L_inv;   // ADCINA3 -> SEQ2 ADCRESULT10，逆变桥侧电感电流
    ADCSampleChannel I_L_out;   // ADCINB3 -> SEQ2 ADCRESULT11，逆变输出/网侧电感电流
} ADCSample;

// 零偏自校准配置：包含 SEQ1/SEQ2 独立平均拍数、V_out 校准开关及各通道静态零点电压安全窗口（V）。
typedef struct
{
    Uint16 Seq1Samples;         // SEQ1 累加拍数（50 kHz 下 1000 拍 = 20 ms = 1 个 50 Hz 周期）
    Uint16 Seq2Samples;         // SEQ2 累加拍数（50 kHz 下 1000 拍 = 20 ms = 1 个 50 Hz 周期）
    Uint16 CalibVOutEnable;     // 1：离网校准 V_out 零偏；0：并网模式跳过 V_out 校准
    float IInZeroMin;           // I_in 静态零点引脚电压下限，V
    float IInZeroMax;           // I_in 静态零点引脚电压上限，V
    float ILZeroMin;            // I_L 静态零点引脚电压下限，V
    float ILZeroMax;            // I_L 静态零点引脚电压上限，V
    float VOutZeroMin;          // V_out 静态零点引脚电压下限，V
    float VOutZeroMax;          // V_out 静态零点引脚电压上限，V
    float ILInvZeroMin;         // I_L_inv 静态零点引脚电压下限，V
    float ILInvZeroMax;         // I_L_inv 静态零点引脚电压上限，V
    float ILOutZeroMin;         // I_L_out 静态零点引脚电压下限，V
    float ILOutZeroMax;         // I_L_out 静态零点引脚电压上限，V
} ADCZeroCalibConfig;

// 零偏自校准运行状态：SEQ1/SEQ2 各自正交写入所属累加器，Timer1 负责启停与校验。
typedef struct
{
    volatile Uint16 Started;        // 1：本轮零偏校准进行中
    volatile Uint16 Calibrated;     // 1：零偏校准已通过并写入 Offset
    volatile Uint16 FaultMask;      // 越界通道位掩码，0 表示全部正常
    volatile Uint16 CalibRequest;   // 调试接口：在停机封锁状态下置 1 触发重新校准
    volatile Uint16 Seq1Active;     // 1：SEQ1 正在累加 I_in 与 I_L
    volatile Uint16 Seq1Done;       // 1：SEQ1 已完成 Seq1Samples 拍平均
    volatile Uint16 Seq2Active;     // 1：SEQ2 正在累加 V_out、I_L_inv 与 I_L_out
    volatile Uint16 Seq2Done;       // 1：SEQ2 已完成 Seq2Samples 拍平均
    Uint16 Seq1Count;               // SEQ1 已累加拍数
    Uint16 Seq2Count;               // SEQ2 已累加拍数
    float InvSeq1Samples;           // 1.0f / Seq1Samples，初始化时预计算
    float InvSeq2Samples;           // 1.0f / Seq2Samples，初始化时预计算
    float SumIIn;                   // I_in 引脚电压累加和，V
    float SumIL;                    // I_L 引脚电压累加和，V
    float SumVOut;                  // V_out 引脚电压累加和，V
    float SumILInv;                 // I_L_inv 引脚电压累加和，V
    float SumILOut;                 // I_L_out 引脚电压累加和，V
} ADCZeroCalibState;

// 零偏自校准静态句柄，CCS 中可直接观察 adc_zero_calib。
typedef struct
{
    ADCZeroCalibConfig Config;
    ADCZeroCalibState State;
} ADCZeroCalib;

/**
 * @brief 获取八路共用的采样句柄。
 * @return 静态对象 adc_sample 的地址。
 */
volatile ADCSample *GetADCSampleHandle(void);

/**
 * @brief 获取零偏自校准句柄。
 * @return 静态对象 adc_zero_calib 的地址。
 */
ADCZeroCalib *GetADCZeroCalibHandle(void);

/**
 * @brief 初始化零偏自校准状态并预计算平均倒数系数，在开放中断前调用。
 * @return 无。
 */
void ADCSample_ZeroCalib_Init(void);

/**
 * @brief 启动一轮 20 ms（1000 拍）双排序器零偏自校准，调用时四路 ePWM 须保持 OST 封锁。
 * @return 无。
 */
void ADCSample_ZeroCalib_Start(void);

/**
 * @brief 轮询零偏校准进度，完成后校验各通道静态零点窗口并回写 Offset = -Gain * ZeroVoltage。
 * @return ADC_CALIB_BUSY 进行中；ADC_CALIB_PASS 校验通过；ADC_CALIB_FAIL 存在通道越界。
 */
ADCZeroCalibResult ADCSample_ZeroCalib_CheckDone(void);

/**
 * @brief 处理 SEQ1（低压 DC-DC 侧）两对同步采样结果，校准激活时同步累加 I_in 与 I_L 引脚电压。
 * @param[in,out] p 采样句柄。
 * @return 无。
 */
void ADCSample_ProcessSeq1(volatile ADCSample *p);

/**
 * @brief 处理 SEQ2（逆变侧）两对同步采样结果，校准激活时同步累加 V_out、I_L_inv 与 I_L_out 引脚电压。
 * @param[in,out] p 采样句柄。
 * @return 无。
 */
void ADCSample_ProcessSeq2(volatile ADCSample *p);

#endif /* APP_APP_LIBRARIES_ADC_SAMPLE_H_ */
