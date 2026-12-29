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

static const float ADC_VOLTS_PER_COUNT = 3.0f / 4095.0f;  // 编译期计算每个采样码对应的电压（V）。

// 实际值 = Gain × 引脚电压 + Offset。
// Gain 为增益，1.0f 表示不缩放；Offset 为零点偏移，参与自校准的通道由上电自校准自动回写为 -Gain * ZeroVoltage。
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

// 默认零点电压安全窗为 [0.0 V, 3.0 V]；完成传感器实测后按单极性/1.5 V 双极性调理电路收紧。
static ADCZeroCalib adc_zero_calib =
{
    {
        1000U,          // 50 kHz 下 1000 拍 = 20 ms（精确 1 个 50 Hz 周期，抵消工频干扰）
        1U,             // 离网默认校准 V_out 零偏；并网接入电网时须设为 0U
        0.0f, 3.0f,     // I_in 静态零点引脚电压窗口，V
        0.0f, 3.0f,     // I_L 静态零点引脚电压窗口，V
        0.0f, 3.0f,     // V_out 静态零点引脚电压窗口，V
        0.0f, 3.0f,     // I_L_inv 静态零点引脚电压窗口，V
        0.0f, 3.0f      // I_L_out 静态零点引脚电压窗口，V
    },
    {0}
};

static Uint16 ADCZeroCalib_InRange(float voltage, float minVal, float maxVal);

// 50 kHz（SEQ1/SEQ2）与 5 ms（Timer1 状态机）调用的函数均放入片内 RAM 运行。
#pragma CODE_SECTION(GetADCSampleHandle, ".TI.ramfunc")
#pragma CODE_SECTION(GetADCZeroCalibHandle, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ZeroCalib_Start, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ZeroCalib_CheckDone, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ProcessSeq1, ".TI.ramfunc")
#pragma CODE_SECTION(ADCSample_ProcessSeq2, ".TI.ramfunc")
#pragma CODE_SECTION(ADCZeroCalib_InRange, ".TI.ramfunc")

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
    adc_zero_calib.State.Started = 0U;
    adc_zero_calib.State.Calibrated = 0U;
    adc_zero_calib.State.FaultMask = 0U;
    adc_zero_calib.State.CalibRequest = 0U;
    adc_zero_calib.State.Seq1Active = 0U;
    adc_zero_calib.State.Seq1Done = 0U;
    adc_zero_calib.State.Seq2Active = 0U;
    adc_zero_calib.State.Seq2Done = 0U;
    adc_zero_calib.State.Seq1Count = 0U;
    adc_zero_calib.State.Seq2Count = 0U;
    adc_zero_calib.State.InvSamples = 1.0f / (float)adc_zero_calib.Config.Samples;
    adc_zero_calib.State.SumIIn = 0.0f;
    adc_zero_calib.State.SumIL = 0.0f;
    adc_zero_calib.State.SumVOut = 0.0f;
    adc_zero_calib.State.SumILInv = 0.0f;
    adc_zero_calib.State.SumILOut = 0.0f;
}

/**
 * @brief 启动一轮双排序器静态零偏采集（仅校准电流通道及可选离网 V_out，直流电压通道保持原标定）。
 * @return 无。
 */
void ADCSample_ZeroCalib_Start(void)
{
    // 先停用两路采集标志，安全清零累加器后再同时使能。
    adc_zero_calib.State.Seq1Active = 0U;
    adc_zero_calib.State.Seq2Active = 0U;
    adc_zero_calib.State.Seq1Done = 0U;
    adc_zero_calib.State.Seq2Done = 0U;
    adc_zero_calib.State.Seq1Count = 0U;
    adc_zero_calib.State.Seq2Count = 0U;
    adc_zero_calib.State.SumIIn = 0.0f;
    adc_zero_calib.State.SumIL = 0.0f;
    adc_zero_calib.State.SumVOut = 0.0f;
    adc_zero_calib.State.SumILInv = 0.0f;
    adc_zero_calib.State.SumILOut = 0.0f;
    adc_zero_calib.State.FaultMask = 0U;
    adc_zero_calib.State.Calibrated = 0U;
    adc_zero_calib.State.CalibRequest = 0U;
    adc_zero_calib.State.InvSamples = 1.0f / (float)adc_zero_calib.Config.Samples;
    adc_zero_calib.State.Started = 1U;

    adc_zero_calib.State.Seq1Active = 1U;
    adc_zero_calib.State.Seq2Active = 1U;
}

/**
 * @brief 轮询两路排序器零偏采集是否全部完成；完成后核对各路零点窗口并回写 Offset = -Gain * ZeroVoltage。
 * @return ADC_CALIB_BUSY 采集未满；ADC_CALIB_PASS 校验通过并已生效；ADC_CALIB_FAIL 存在越界通道。
 */
ADCZeroCalibResult ADCSample_ZeroCalib_CheckDone(void)
{
    Uint16 faultMask = 0U;

    if ((adc_zero_calib.State.Seq1Done == 0U) || (adc_zero_calib.State.Seq2Done == 0U))
    {
        return ADC_CALIB_BUSY;
    }

    // 1. 校验各参与校准通道的静态零点引脚电压是否位于合理硬件窗口内。
    if (ADCZeroCalib_InRange(adc_sample.I_in.ZeroVoltage,
                             adc_zero_calib.Config.IInZeroMin,
                             adc_zero_calib.Config.IInZeroMax) == 0U)
    {
        faultMask |= ADC_CALIB_FAULT_I_IN;
    }
    if (ADCZeroCalib_InRange(adc_sample.I_L.ZeroVoltage,
                             adc_zero_calib.Config.ILZeroMin,
                             adc_zero_calib.Config.ILZeroMax) == 0U)
    {
        faultMask |= ADC_CALIB_FAULT_I_L;
    }
    if ((adc_zero_calib.Config.CalibVOutEnable != 0U) &&
        (ADCZeroCalib_InRange(adc_sample.V_out.ZeroVoltage,
                              adc_zero_calib.Config.VOutZeroMin,
                              adc_zero_calib.Config.VOutZeroMax) == 0U))
    {
        faultMask |= ADC_CALIB_FAULT_V_OUT;
    }
    if (ADCZeroCalib_InRange(adc_sample.I_L_inv.ZeroVoltage,
                             adc_zero_calib.Config.ILInvZeroMin,
                             adc_zero_calib.Config.ILInvZeroMax) == 0U)
    {
        faultMask |= ADC_CALIB_FAULT_I_L_INV;
    }
    if (ADCZeroCalib_InRange(adc_sample.I_L_out.ZeroVoltage,
                             adc_zero_calib.Config.ILOutZeroMin,
                             adc_zero_calib.Config.ILOutZeroMax) == 0U)
    {
        faultMask |= ADC_CALIB_FAULT_I_L_OUT;
    }

    adc_zero_calib.State.Started = 0U;
    adc_zero_calib.State.FaultMask = faultMask;

    if (faultMask != 0U)
    {
        adc_zero_calib.State.Calibrated = 0U;
        return ADC_CALIB_FAIL;
    }

    // 2. 全部通道通过窗口校验，回写 Offset = -Gain * ZeroVoltage，不增加 50 kHz 运行期计算量。
    adc_sample.I_in.Offset    = -adc_sample.I_in.Gain    * adc_sample.I_in.ZeroVoltage;
    adc_sample.I_L.Offset     = -adc_sample.I_L.Gain     * adc_sample.I_L.ZeroVoltage;
    adc_sample.I_L_inv.Offset = -adc_sample.I_L_inv.Gain * adc_sample.I_L_inv.ZeroVoltage;
    adc_sample.I_L_out.Offset = -adc_sample.I_L_out.Gain * adc_sample.I_L_out.ZeroVoltage;
    if (adc_zero_calib.Config.CalibVOutEnable != 0U)
    {
        adc_sample.V_out.Offset = -adc_sample.V_out.Gain * adc_sample.V_out.ZeroVoltage;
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

    // 4. 仅在零偏自校准激活期间累加 I_in 与 I_L 引脚电压，稳态运行单次判断跳过。
    if (adc_zero_calib.State.Seq1Active != 0U)
    {
        adc_zero_calib.State.SumIIn += iInVolt;
        adc_zero_calib.State.SumIL  += iLVolt;
        if (++adc_zero_calib.State.Seq1Count >= adc_zero_calib.Config.Samples)
        {
            p->I_in.ZeroVoltage = adc_zero_calib.State.SumIIn * adc_zero_calib.State.InvSamples;
            p->I_L.ZeroVoltage  = adc_zero_calib.State.SumIL  * adc_zero_calib.State.InvSamples;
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

    // 4. 仅在零偏自校准激活期间累加 V_out、I_L_inv 与 I_L_out 引脚电压，稳态运行单次判断跳过。
    if (adc_zero_calib.State.Seq2Active != 0U)
    {
        adc_zero_calib.State.SumVOut  += vOutVolt;
        adc_zero_calib.State.SumILInv += iLInvVolt;
        adc_zero_calib.State.SumILOut += iLOutVolt;
        if (++adc_zero_calib.State.Seq2Count >= adc_zero_calib.Config.Samples)
        {
            p->V_out.ZeroVoltage   = adc_zero_calib.State.SumVOut  * adc_zero_calib.State.InvSamples;
            p->I_L_inv.ZeroVoltage = adc_zero_calib.State.SumILInv * adc_zero_calib.State.InvSamples;
            p->I_L_out.ZeroVoltage = adc_zero_calib.State.SumILOut * adc_zero_calib.State.InvSamples;
            adc_zero_calib.State.Seq2Active = 0U;
            adc_zero_calib.State.Seq2Done   = 1U;
        }
    }
}

/**
 * @brief 判断静态零点电压是否落在允许窗口 [minVal, maxVal] 内。
 * @param[in] voltage 实测静态零点引脚电压，V。
 * @param[in] minVal 窗口下限，V。
 * @param[in] maxVal 窗口上限，V。
 * @return 1 表示在窗口内，0 表示越界。
 */
static Uint16 ADCZeroCalib_InRange(float voltage, float minVal, float maxVal)
{
    return ((voltage >= minVal) && (voltage <= maxVal)) ? 1U : 0U;
}
