/**
 * @file    adc_sample.c
 * @brief   八路 ADC 同步采样换算及上电静态零偏自校准（1000 拍 = 20 ms 整工频周期平均）。
 * @author  dah
 */

/*
 * =============================================================================
 * 八路 ADC 传感器 Gain / Offset 整定速查（ActualValue = Gain * Voltage + Offset）
 * 通用前提：保持四路 PWM 封锁（RunEnable = 0）；记录数据一律看 Voltage / ZeroVoltage。
 *
 * 一、参与上电零偏自校准的 5 路（只需整定 Gain，Offset 填 0 由自校准自动回写）：
 *     公式：Gain = X1 / (V1 - V0)
 *           V0 = 无输入时上电自校准测得的 ZeroVoltage；V1 = 施加正向标准值 X1 时的 Voltage。
 *           （反相运放使 V1 < V0 时 Gain 直接填负值，自校准会自动算出对应 Offset。）
 *     - I_in    (B0)：恒流源沿输入正向通 I1（如 1~2 A），算 Gain 并收紧 IInZeroMin/Max。
 *     - I_L     (B1)：恒流源沿电感流向 75 V 侧正向通 I1，算 Gain 并收紧 ILZeroMin/Max。
 *     - I_L_inv (A3)：恒流源沿逆变正半周输出正向通 I1，算 Gain 并收紧 ILInvZeroMin/Max。
 *     - I_L_out (B3)：与 I_L_inv 同方向通 I1（确保阻性载两路同相），算 Gain 并收紧窗口。
 *     - V_out   (B2)：离网端加正向直流 V1（如 +30~50 V）算 Gain，低压开环逆变核对正半周同相
 *                     （反相将 Gain 取负），并收紧 VOutZeroMin/Max；未来并网须置 CalibVOutEnable = 0。
 *     提示：CCS 在线修改上述任一路 Gain 后，置 adc_zero_calib.State.CalibRequest = 1 重校 Offset。
 *
 * 二、不参与自校准的 3 路直流电压（两点法同时整定 Gain 与 Offset，避开 0 V 非线性死区）：
 *     公式：Gain   = (X2 - X1) / (V2 - V1)
 *           Offset = X1 - Gain * V1
 *           (X1, V1) 与 (X2, V2) 为万用表实测低/高档标准电压及其对应引脚 Voltage。
 *     - V_in    (A0)：输入端加低/高档直流电压（如 10 V 与 40 V），两点拟合 Gain 与 Offset。
 *     - V_75    (A1)：75 V 母线加低/高档直流电压（如 15 V 与 75 V），两点拟合 Gain 与 Offset。
 *     - V_400   (A2)：400 V 母线加低/高档直流电压（如 30 V 与 100~300 V），两点拟合；
 *                     高压开环建至 400 V 后再以高压表复核微调 Gain。
 * =============================================================================
 */

#include "adc_sample.h"
#include "power_config.h"
#include <string.h>

static const float ADC_VOLTS_PER_COUNT = 3.0f / 4095.0f;  // 编译期计算每个采样码对应的电压（V）。

// 零偏自校准通道描述表项，用于统一执行零点窗口校验与 Offset 自动回写。
typedef struct
{
    volatile ADCSampleChannel *Channel;         // 对应的采样通道对象
    const float *ZeroMin;                       // 静态零点引脚电压下限指针，支持 CCS 在线修改 Config
    const float *ZeroMax;                       // 静态零点引脚电压上限指针
    Uint16 FaultBit;                            // 越界时置位的故障掩码位
    Uint16 OptionalVOut;                        // 1 表示受 CalibVOutEnable 开关控制的离网 V_out 通道
} ADCZeroCalibItem;

// 实际值 = Gain × 引脚电压 + Offset；默认标定系数集中维护在 power_config.h。
// 参与自校准的通道由上电自校准自动回写 Offset = -Gain * ZeroVoltage。
static volatile ADCSample adc_sample =
{
    /* Pair 0：输入侧（低压） */
    .V_in    = {.Gain = POWER_CFG_ADC_VIN_GAIN,    .Offset = POWER_CFG_ADC_VIN_OFFSET},    // ADCINA0 -> SEQ1 ADCRESULT0，输入电压
    .I_in    = {.Gain = POWER_CFG_ADC_IIN_GAIN,    .Offset = POWER_CFG_ADC_IIN_OFFSET},    // ADCINB0 -> SEQ1 ADCRESULT1，输入电流
    /* Pair 1：Boost 级（低压） */
    .V_75    = {.Gain = POWER_CFG_ADC_V75_GAIN,    .Offset = POWER_CFG_ADC_V75_OFFSET},    // ADCINA1 -> SEQ1 ADCRESULT2，Boost 级 75 V 母线电压
    .I_L     = {.Gain = POWER_CFG_ADC_IL_GAIN,     .Offset = POWER_CFG_ADC_IL_OFFSET},     // ADCINB1 -> SEQ1 ADCRESULT3，Boost 电感电流
    /* Pair 2：高压双电压 */
    .V_400   = {.Gain = POWER_CFG_ADC_V400_GAIN,   .Offset = POWER_CFG_ADC_V400_OFFSET},   // ADCINA2 -> SEQ2 ADCRESULT8，400 V 母线电压
    .V_out   = {.Gain = POWER_CFG_ADC_VOUT_GAIN,   .Offset = POWER_CFG_ADC_VOUT_OFFSET},   // ADCINB2 -> SEQ2 ADCRESULT9，逆变输出电压
    /* Pair 3：逆变 LCL 双电流 */
    .I_L_inv = {.Gain = POWER_CFG_ADC_IL_INV_GAIN, .Offset = POWER_CFG_ADC_IL_INV_OFFSET}, // ADCINA3 -> SEQ2 ADCRESULT10，逆变桥侧电感电流
    .I_L_out = {.Gain = POWER_CFG_ADC_IL_OUT_GAIN, .Offset = POWER_CFG_ADC_IL_OUT_OFFSET}  // ADCINB3 -> SEQ2 ADCRESULT11，逆变输出/网侧电感电流
};

// 零偏自校准拍数与静态零点电压安全窗集中维护在 power_config.h。
static ADCZeroCalib adc_zero_calib =
{
    {
        POWER_CFG_ADC_CALIB_SEQ1_SAMPLES,
        POWER_CFG_ADC_CALIB_SEQ2_SAMPLES,
        POWER_CFG_ADC_CALIB_VOUT_ENABLE,
        POWER_CFG_ADC_IIN_ZERO_MIN,    POWER_CFG_ADC_IIN_ZERO_MAX,
        POWER_CFG_ADC_IL_ZERO_MIN,     POWER_CFG_ADC_IL_ZERO_MAX,
        POWER_CFG_ADC_VOUT_ZERO_MIN,   POWER_CFG_ADC_VOUT_ZERO_MAX,
        POWER_CFG_ADC_IL_INV_ZERO_MIN, POWER_CFG_ADC_IL_INV_ZERO_MAX,
        POWER_CFG_ADC_IL_OUT_ZERO_MIN, POWER_CFG_ADC_IL_OUT_ZERO_MAX
    },
    {0}
};

// 参与上电静态零偏自校准的 5 路通道配置表（V_in / V_75 / V_400 带直流压不自动清零）。
static const ADCZeroCalibItem adc_zero_calib_items[] =
{
    {&adc_sample.I_in,    &adc_zero_calib.Config.IInZeroMin,   &adc_zero_calib.Config.IInZeroMax,   ADC_CALIB_FAULT_I_IN,    0U},
    {&adc_sample.I_L,     &adc_zero_calib.Config.ILZeroMin,    &adc_zero_calib.Config.ILZeroMax,    ADC_CALIB_FAULT_I_L,     0U},
    {&adc_sample.V_out,   &adc_zero_calib.Config.VOutZeroMin,  &adc_zero_calib.Config.VOutZeroMax,  ADC_CALIB_FAULT_V_OUT,   1U},
    {&adc_sample.I_L_inv, &adc_zero_calib.Config.ILInvZeroMin, &adc_zero_calib.Config.ILInvZeroMax, ADC_CALIB_FAULT_I_L_INV, 0U},
    {&adc_sample.I_L_out, &adc_zero_calib.Config.ILOutZeroMin, &adc_zero_calib.Config.ILOutZeroMax, ADC_CALIB_FAULT_I_L_OUT, 0U}
};

#define ADC_ZERO_CALIB_ITEM_COUNT  (sizeof(adc_zero_calib_items) / sizeof(adc_zero_calib_items[0]))

static void ADCZeroCalib_ResetState(void);
static inline float ADCSample_UpdateChannel(volatile ADCSampleChannel *ch, Uint16 regVal);

// 50 kHz（SEQ1/SEQ2）与 5 ms（Timer1 状态机）调用的函数均放入片内 RAM 运行。
#pragma CODE_SECTION(GetADCSampleHandle, ".TI.ramfunc")
#pragma CODE_SECTION(GetADCZeroCalibHandle, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ZeroCalib_Start, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ZeroCalib_CheckDone, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ProcessSeq1, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ProcessSeq2, ".TI.ramfunc")
#pragma CODE_SECTION(ADCZeroCalib_ResetState, ".TI.ramfunc")

/**
 * @brief 获取八路共用的采样句柄，由 SEQ1 和 SEQ2 中断分别更新。
 * @return 当前采样数据的地址。
 */
volatile ADCSample *GetADCSampleHandle(void)
{
    return &adc_sample;
}

/**
 * @brief 获取零偏自校准静态句柄，供初始化、状态机和 CCS 观测共用。
 * @return 静态对象 adc_zero_calib 的地址。
 */
ADCZeroCalib *GetADCZeroCalibHandle(void)
{
    return &adc_zero_calib;
}

/**
 * @brief 初始化零偏自校准运行状态并预计算平均倒数，须在开放中断前调用。
 * @return 无。
 */
void ADCSample_ZeroCalib_Init(void)
{
    ADCZeroCalib_ResetState();
}

/**
 * @brief 启动一轮双排序器静态零偏采集（仅校准电流通道及可选离网 V_out，直流电压通道保持原标定）。
 * @return 无。
 */
void ADCSample_ZeroCalib_Start(void)
{
    ADCZeroCalib_ResetState();
    adc_zero_calib.State.Started = 1U;
    adc_zero_calib.State.Seq1Active = 1U;
    adc_zero_calib.State.Seq2Active = 1U;
}

/**
 * @brief 轮询两路排序器零偏采集是否全部完成；完成后按表核对各路零点窗口并回写 Offset = -Gain * ZeroVoltage。
 * @return ADC_CALIB_BUSY 采集未满；ADC_CALIB_PASS 校验通过并已生效；ADC_CALIB_FAIL 存在越界通道。
 */
ADCZeroCalibResult ADCSample_ZeroCalib_CheckDone(void)
{
    Uint16 i;
    Uint16 faultMask = 0U;

    if ((adc_zero_calib.State.Seq1Done == 0U) || (adc_zero_calib.State.Seq2Done == 0U))
    {
        return ADC_CALIB_BUSY;
    }

    // 1. 按通道描述表校验各参与校准通道的静态零点引脚电压是否落在安全窗口内。
    for (i = 0U; i < ADC_ZERO_CALIB_ITEM_COUNT; i++)
    {
        const ADCZeroCalibItem *item = &adc_zero_calib_items[i];
        float zeroVolt;

        if ((item->OptionalVOut != 0U) && (adc_zero_calib.Config.CalibVOutEnable == 0U))
        {
            continue;
        }
        zeroVolt = item->Channel->ZeroVoltage;
        if ((zeroVolt < *item->ZeroMin) || (zeroVolt > *item->ZeroMax))
        {
            faultMask |= item->FaultBit;
        }
    }

    adc_zero_calib.State.Started = 0U;
    adc_zero_calib.State.FaultMask = faultMask;

    if (faultMask != 0U)
    {
        adc_zero_calib.State.Calibrated = 0U;
        return ADC_CALIB_FAIL;
    }

    // 2. 全部通道通过窗口校验，回写 Offset = -Gain * ZeroVoltage，不增加 50 kHz 运行期计算量。
    for (i = 0U; i < ADC_ZERO_CALIB_ITEM_COUNT; i++)
    {
        const ADCZeroCalibItem *item = &adc_zero_calib_items[i];

        if ((item->OptionalVOut != 0U) && (adc_zero_calib.Config.CalibVOutEnable == 0U))
        {
            continue;
        }
        item->Channel->Offset = -item->Channel->Gain * item->Channel->ZeroVoltage;
    }

    adc_zero_calib.State.Calibrated = 1U;
    return ADC_CALIB_PASS;
}

/**
 * @brief 处理 SEQ1（低压 DC-DC 侧）两对同步采样结果，更新 Raw、Voltage 与瞬时 ActualValue。
 * @param[in,out] p 读取四路标定参数，更新对应通道的 Raw、Voltage 和 ActualValue；校准期间累加 I_in 与 I_L。
 * @return 无。
 */
void ADCSample_ProcessSeq1(volatile ADCSample *p)
{
    float iInVolt;
    float iLVolt;

    // Pair 0: A0 = V_in (ADCRESULT0), B0 = I_in (ADCRESULT1)
    // Pair 1: A1 = V_75 (ADCRESULT2), B1 = I_L  (ADCRESULT3)
    ADCSample_UpdateChannel(&p->V_in, AdcRegs.ADCRESULT0);
    iInVolt = ADCSample_UpdateChannel(&p->I_in, AdcRegs.ADCRESULT1);
    ADCSample_UpdateChannel(&p->V_75, AdcRegs.ADCRESULT2);
    iLVolt  = ADCSample_UpdateChannel(&p->I_L,  AdcRegs.ADCRESULT3);

    // 仅在零偏自校准激活期间累加 I_in 与 I_L 引脚电压，稳态运行单次判断跳过。
    if (adc_zero_calib.State.Seq1Active != 0U)
    {
        adc_zero_calib.State.SumIIn += iInVolt;
        adc_zero_calib.State.SumIL  += iLVolt;
        if (++adc_zero_calib.State.Seq1Count >= adc_zero_calib.Config.Seq1Samples)
        {
            p->I_in.ZeroVoltage = adc_zero_calib.State.SumIIn * adc_zero_calib.State.InvSeq1Samples;
            p->I_L.ZeroVoltage  = adc_zero_calib.State.SumIL  * adc_zero_calib.State.InvSeq1Samples;
            adc_zero_calib.State.Seq1Active = 0U;
            adc_zero_calib.State.Seq1Done   = 1U;
        }
    }
}

/**
 * @brief 处理 SEQ2（逆变侧）两对同步采样结果，更新 Raw、Voltage 与瞬时 ActualValue。
 * @param[in,out] p 读取四路标定参数，更新对应通道的 Raw、Voltage 和 ActualValue；校准期间累加 V_out、I_L_inv 与 I_L_out。
 * @return 无。
 */
void ADCSample_ProcessSeq2(volatile ADCSample *p)
{
    float vOutVolt;
    float iLInvVolt;
    float iLOutVolt;

    // Pair 2: A2 = V_400   (ADCRESULT8),  B2 = V_out   (ADCRESULT9)
    // Pair 3: A3 = I_L_inv (ADCRESULT10), B3 = I_L_out (ADCRESULT11)
    ADCSample_UpdateChannel(&p->V_400, AdcRegs.ADCRESULT8);
    vOutVolt  = ADCSample_UpdateChannel(&p->V_out,   AdcRegs.ADCRESULT9);
    iLInvVolt = ADCSample_UpdateChannel(&p->I_L_inv, AdcRegs.ADCRESULT10);
    iLOutVolt = ADCSample_UpdateChannel(&p->I_L_out, AdcRegs.ADCRESULT11);

    // 仅在零偏自校准激活期间累加 V_out、I_L_inv 与 I_L_out 引脚电压，稳态运行单次判断跳过。
    if (adc_zero_calib.State.Seq2Active != 0U)
    {
        adc_zero_calib.State.SumVOut  += vOutVolt;
        adc_zero_calib.State.SumILInv += iLInvVolt;
        adc_zero_calib.State.SumILOut += iLOutVolt;
        if (++adc_zero_calib.State.Seq2Count >= adc_zero_calib.Config.Seq2Samples)
        {
            p->V_out.ZeroVoltage   = adc_zero_calib.State.SumVOut  * adc_zero_calib.State.InvSeq2Samples;
            p->I_L_inv.ZeroVoltage = adc_zero_calib.State.SumILInv * adc_zero_calib.State.InvSeq2Samples;
            p->I_L_out.ZeroVoltage = adc_zero_calib.State.SumILOut * adc_zero_calib.State.InvSeq2Samples;
            adc_zero_calib.State.Seq2Active = 0U;
            adc_zero_calib.State.Seq2Done   = 1U;
        }
    }
}

/**
 * @brief 先停用两路采集激活标志再清零零偏自校准运行态，并重算 SEQ1/SEQ2 平均拍数倒数。
 * @return 无。
 */
static void ADCZeroCalib_ResetState(void)
{
    adc_zero_calib.State.Seq1Active = 0U;
    adc_zero_calib.State.Seq2Active = 0U;
    memset(&adc_zero_calib.State, 0, sizeof(adc_zero_calib.State));
    adc_zero_calib.State.InvSeq1Samples = 1.0f / (float)adc_zero_calib.Config.Seq1Samples;
    adc_zero_calib.State.InvSeq2Samples = 1.0f / (float)adc_zero_calib.Config.Seq2Samples;
}

/**
 * @brief 将单路左对齐结果寄存器值换算为 12 位原始码、引脚电压（V）和物理实际值。
 * @param[in,out] ch 目标采样通道，读取 Gain/Offset 并更新 Raw、Voltage 与 ActualValue。
 * @param[in] regVal ADC 结果寄存器原始值（高 12 位有效）。
 * @return 换算后的引脚电压（V），供零偏自校准累加使用。
 */
static inline float ADCSample_UpdateChannel(volatile ADCSampleChannel *ch, Uint16 regVal)
{
    Uint16 raw = regVal >> 4;
    float voltage = (float)raw * ADC_VOLTS_PER_COUNT;

    ch->Raw = raw;
    ch->Voltage = voltage;
    ch->ActualValue = ch->Gain * voltage + ch->Offset;
    return voltage;
}
