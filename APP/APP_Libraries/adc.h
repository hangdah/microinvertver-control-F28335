/**
 * @file    adc.h
 * @brief   ADC 双排序器初始化及 SEQ1/SEQ2 中断接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_ADC_H_
#define APP_APP_LIBRARIES_ADC_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#define ADC_MODCLK 3

void ADC_Init(void);
interrupt void ADC_SEQ1_IRQn(void);
interrupt void ADC_SEQ2_IRQn(void);

#endif /* APP_APP_LIBRARIES_ADC_H_ */
