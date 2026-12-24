/*
 * adc.c
 *
 *  Created on: 2025年8月5日
 *      Author: da
 */

#include "adc.h"
#include "adc_sample.h"
#include "dcdc_control.h"
#include "inverter.h"
#include "inverter_control.h"
#include "led.h"
#include "function.h" // 包含模块化后的头文件
#include "dac.h"
#include "sci.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

// --- 模块化重构核心 ---
// 旧 Boost 中断使用此句柄，当前 ADC 中断不访问它。
// 这使得本文件可以安全地访问到主控制器句柄
extern EPWM1Controller* GetEPWM1Handle(void);
// ----------------------


/**
 * @brief 配置双排序器同步采样及 SEQ1/SEQ2 独立完成中断，调用时 ePWM 时基须冻结。
 * @return 无。
 * @note  SEQ1 由 ePWM1 零点 SOCA 触发，采 Pair 0（A0=V_in, B0=I_in）和 Pair 1（A1=V_75, B1=I_L）；
 *        SEQ2 由 ePWM3 峰值 SOCB 触发，采 Pair 2（A2=V_400, B2=V_out）和 Pair 3（A3=I_L_inv, B3=I_L_out）。
 */
void ADC_Init(void)
{
    InitAdc();                                                  // 初始化 ADC，执行校准，并等待内部基准电压和模拟电路稳定。

    EALLOW;                                                     // 允许访问受保护的 ADC 寄存器。
    AdcRegs.ADCTRL2.all = 0;                                    // 清零 ADCTRL2，关闭 ADC 触发源和中断使能，初始化 SEQ1/SEQ2。
    AdcRegs.ADCTRL3.bit.ADCCLKPS = ADC_MODCLK;                  // 设置 ADC 时钟预分频系数。
    AdcRegs.ADCTRL1.bit.CPS = 0;                                // ADC 时钟不再进行额外二分频，HSPCLK 为 75 MHz，六分频后 ADCCLK 为 12.5 MHz。
    AdcRegs.ADCTRL1.bit.ACQ_PS = 7;                             // 设置采样保持窗口，采样时间为 (7+1) 个 ADCCLK 周期（640 ns）。
    AdcRegs.ADCTRL1.bit.SEQ_CASC = 0;                           // 设置 SEQ1、SEQ2 为独立排序器模式，不级联两个排序器。
    AdcRegs.ADCTRL1.bit.CONT_RUN = 0;                           // 设置为单次运行模式，每次触发只执行一轮转换序列。
    AdcRegs.ADCTRL3.bit.SMODE_SEL = 1;                          // 开启同步采样模式，每一步同时采样 ADCINAx 和 ADCINBx 两路信号。

    // SEQ1：低压 DC-DC 侧，由 ePWM1 零点 SOCA 触发，2 步同步采样共 4 个结果（ADCRESULT0～ADCRESULT3）。
    AdcRegs.ADCMAXCONV.bit.MAX_CONV1 = 1;                       // SEQ1 转换步数为 2 步（MAX_CONV1 + 1）。
    AdcRegs.ADCCHSELSEQ1.bit.CONV00 = 0;                        // Pair 0：A0 = V_in (ADCRESULT0)，B0 = I_in (ADCRESULT1)。
    AdcRegs.ADCCHSELSEQ1.bit.CONV01 = 1;                        // Pair 1：A1 = V_75 (ADCRESULT2)，B1 = I_L  (ADCRESULT3)。

    // SEQ2：高压与逆变侧，由 ePWM3 峰值 SOCB 触发，2 步同步采样共 4 个结果（ADCRESULT8～ADCRESULT11）。
    AdcRegs.ADCMAXCONV.bit.MAX_CONV2 = 1;                       // SEQ2 转换步数为 2 步（MAX_CONV2 + 1）。
    AdcRegs.ADCCHSELSEQ3.bit.CONV08 = 2;                        // Pair 2：A2 = V_400   (ADCRESULT8)， B2 = V_out   (ADCRESULT9)。
    AdcRegs.ADCCHSELSEQ3.bit.CONV09 = 3;                        // Pair 3：A3 = I_L_inv (ADCRESULT10)，B3 = I_L_out (ADCRESULT11)。

    // 复位两个排序器并清除残留中断标志。
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;                           // 复位 SEQ1 指针至 CONV00 / ADCRESULT0。
    AdcRegs.ADCTRL2.bit.RST_SEQ2 = 1;                           // 复位 SEQ2 指针至 CONV08 / ADCRESULT8。
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;                         // 清除 SEQ1 转换完成中断标志。
    AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;                         // 清除 SEQ2 转换完成中断标志。

    // 绑定 PIE 1.1 (SEQ1INT) 与 PIE 1.2 (SEQ2INT) 独立向量，不使能合用向量 PIE 1.6 (ADCINT)。
    PieVectTable.SEQ1INT = &ADC_SEQ1_IRQn;
    PieVectTable.SEQ2INT = &ADC_SEQ2_IRQn;

    // 使能 SEQ1 每轮完成中断及 ePWM SOCA 触发。
    AdcRegs.ADCTRL2.bit.INT_MOD_SEQ1 = 0;
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ1 = 1;
    AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;

    // 使能 SEQ2 每轮完成中断及 ePWM SOCB 触发。
    AdcRegs.ADCTRL2.bit.INT_MOD_SEQ2 = 0;
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ2 = 1;
    AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 1;
    EDIS;                                                       // 关闭受保护寄存器写入权限。

    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;                          // 使能 PIE 1.1（SEQ1INT）。
    PieCtrlRegs.PIEIER1.bit.INTx2 = 1;                          // 使能 PIE 1.2（SEQ2INT）。
    IER |= M_INT1;                                              // 使能 CPU 第 1 组中断。
}

/**
 * @brief SEQ1 中断（ePWM1 零点 SOCA，SOCAPRD = ET_3RD，50 kHz），更新 Pair 0/1 采样数据，按闭环使能与生效模式执行 DC-DC 双闭环或单电流环并更新 ePWM1 比较值。
 * @return 无。
 */
#pragma CODE_SECTION(ADC_SEQ1_IRQn, ".TI.ramfunc")
interrupt void ADC_SEQ1_IRQn(void)
{
    volatile ADCSample *p = GetADCSampleHandle();

    // 1. 读取 SEQ1 四路结果（V_in、I_in、V_75、I_L），换算引脚电压、滤波并计算实际值。
    ADCSample_ProcessSeq1(p);

    // 2. DC-DC 快速控制环计算：双闭环时外环分频、内环每拍执行；单电流环时旁路外环；未使能时直接返回。
    DCDCControl_Step(GetDCDCControlHandle(), p);

    // 3. 更新 DC-DC PWM 比较值：仅闭环使能时写 ePWM1，开环/直接启动期间由状态机管理占空比。
    DCDCControl_UpdatePWM(GetDCDCControlHandle());

    // 4. 复位 SEQ1，确保下次从 CONV00 和 ADCRESULT0 开始。
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;

    // 5. 应答 PIE 第 1 组中断。
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

/**
 * @brief SEQ2 中断（ePWM3 峰值 SOCB，50 kHz），更新 Pair 2/3 采样数据，按闭环使能执行逆变双闭环或原开环查表步进。
 * @return 无。
 */
#pragma CODE_SECTION(ADC_SEQ2_IRQn, ".TI.ramfunc")
interrupt void ADC_SEQ2_IRQn(void)
{
    volatile ADCSample *p = GetADCSampleHandle();
    InverterControlController *invCtrl = GetInverterControlHandle();

    // 1. 读取 SEQ2 四路结果（V_400、V_out、I_L_inv、I_L_out），换算引脚电压、滤波并计算实际值。
    ADCSample_ProcessSeq2(p);

    // 2. 逆变侧 50 kHz 控制：闭环使能时执行 QPR+P 双环并更新 ePWM3/4，未使能时保持原开环查表步进。
    if (invCtrl->State.Enable != 0U)
    {
        InverterControl_Step(invCtrl, p);
        InverterControl_UpdatePWM(invCtrl);
    }
    else
    {
        Inverter_Step(GetInverterHandle());
    }

    // 3. 复位 SEQ2，确保下次从 CONV08 和 ADCRESULT8 开始。
    AdcRegs.ADCTRL2.bit.RST_SEQ2 = 1;
    AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;

    // 4. 应答 PIE 第 1 组中断。
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// 保留原 Boost 双点采样中断，当前不挂载。
#pragma CODE_SECTION(adc_isr, ".TI.ramfunc")
interrupt void adc_isr(void)
{
    EPWM1Controller *p = GetEPWM1Handle();

    if (AdcRegs.ADCST.bit.INT_SEQ1 == 1)
    {
        // 1. ADC采样
        Process_Valley_Samples(p);
        // 2. 环路计算
        Control_Loop_Compute(p);
        // 3. PWM更新
        PWM_Update(p);
        // 4. DAC数据Get
#if DAC_DEBUG_ENABLE
        DacDebug_DataGet(&DAC_Debug_1, p->pwm.Duty);
#endif

        AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    }
    else if (AdcRegs.ADCST.bit.INT_SEQ2 == 1)
    {
        // 1. ADC采样
        Process_Peak_Samples(p);
        // 2. 环路计算
        Control_Loop_Compute(p);
        // 3. PWM更新
        PWM_Update(p);
        // 4. DAC数据Get
#if DAC_DEBUG_ENABLE
        DacDebug_DataGet(&DAC_Debug_1, p->pwm.Duty);
#endif

        AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;
    }

#if SCI_COMM_ENABLE
    // data_1~data_4当前依次映射IL、I_Ref、Duty和Vout
    SCIA_Debug_Capture(&SCIA_Debug_1,
                       p->adc.Vin,
                       p->adc.Vout,
                       p->adc.IL,
                       p->adc.Iout);
#endif

    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
