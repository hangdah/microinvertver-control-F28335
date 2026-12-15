/*
 * adc.c
 *
 *  Created on: 2025年8月5日
 *      Author: da
 */

#include "adc.h"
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
 * @brief 配置同步采样和 SEQ1 完成中断，调用时 ePWM 时基须冻结。
 * @note  每次 ePWM1 零点依次采两对输入，暂不绑定电压、电流等物理量。
 */
void ADC_Init(void)
{
    InitAdc();                                                  // 初始化 ADC，执行校准，并等待内部基准电压和模拟电路稳定。

    EALLOW;                                                     // 允许访问受保护的 ADC 寄存器。
    AdcRegs.ADCTRL2.all = 0;                                    // 清零 ADCTRL2，关闭 ADC 触发源和中断使能，初始化 SEQ1/SEQ2。
    AdcRegs.ADCTRL3.bit.ADCCLKPS = ADC_MODCLK;                  // 设置 ADC 时钟预分频系数。
    AdcRegs.ADCTRL1.bit.CPS = 0;                                // ADC 时钟不再进行额外二分频，HSPCLK 为 75 MHz，六分频后 ADCCLK 为 12.5 MHz。
    AdcRegs.ADCTRL1.bit.ACQ_PS = 7;                             // 设置采样保持窗口，采样时间为 (7+1) 个 ADCCLK 周期。
    AdcRegs.ADCTRL1.bit.SEQ_CASC = 0;                           // 设置 SEQ1、SEQ2 为独立排序器模式，不级联两个排序器。
    AdcRegs.ADCTRL1.bit.CONT_RUN = 0;                           // 设置为单次运行模式，每次触发只执行一轮转换序列。
    AdcRegs.ADCTRL3.bit.SMODE_SEL = 1;                          // 开启同步采样模式，每一步同时采样 ADCINAx 和 ADCINBx 两路信号。

    AdcRegs.ADCMAXCONV.bit.MAX_CONV1 = 1;                       // 设置 SEQ1 转换步数为 2 步（MAX_CONV1 + 1），同步采样模式下共得到 4 个转换结果。
    AdcRegs.ADCCHSELSEQ1.bit.CONV00 = 0;                        // 设置第 1 步转换通道为 ADCINA0、ADCINB0，结果存入 ADCRESULT0、ADCRESULT1。
    AdcRegs.ADCCHSELSEQ1.bit.CONV01 = 1;                        // 设置第 2 步转换通道为 ADCINA1、ADCINB1，结果存入 ADCRESULT2、ADCRESULT3。

    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;                           // 复位 SEQ1 排序器，清除排序器当前状态，准备开始新的转换序列。
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;                         // 清除 SEQ1 转换完成中断标志，避免残留标志触发中断。
    AdcRegs.ADCST.bit.INT_SEQ2_CLR = 1;                         // 清除 SEQ2 转换完成中断标志。
    PieVectTable.ADCINT = &ADC_IRQn;                            // 将 ADC 中断向量映射到 ADC_IRQn 中断服务函数。
    AdcRegs.ADCTRL2.bit.INT_MOD_SEQ1 = 0;                       // 设置 SEQ1 每完成一轮转换序列均产生一次中断请求。
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ1 = 1;                       // 使能 SEQ1 转换完成中断。
    AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;                     // 使能 ePWM SOCA 触发源，由 ePWM SOCA 信号启动 SEQ1 转换。
    EDIS;                                                       // 关闭受保护寄存器写入权限。

    PieCtrlRegs.PIEIER1.bit.INTx6 = 1;                          // 使能 PIE 第 1 组第 6 路中断，即 ADCINT 中断。
    IER |= M_INT1;                                              // 使能 CPU 第 1 组中断，使 ADCINT 中断能够传递至 CPU。
}

/**
 * @brief ADC 快速中断，当前仅复位排序器并应答中断。
 */
#pragma CODE_SECTION(ADC_IRQn, ".TI.ramfunc")
interrupt void ADC_IRQn(void)
{
    // 1. 读取 ADCRESULT0 至 ADCRESULT3

    // 2. 采样数据处理

    // 3. 快速控制环计算

    // 4. 更新 PWM 比较值

    // 5. 复位排序器，确保下次从 CONV00 和 ADCRESULT0 开始。
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;

    // 6. 应答 PIE 第 1 组中断。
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
