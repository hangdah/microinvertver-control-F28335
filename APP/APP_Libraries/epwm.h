/**
 * @file    epwm.h
 * @brief   底层 ePWM1/2 初始化、时基冻结与 ePWM1/3 ADC 触发配置接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_EPWM_H_
#define APP_APP_LIBRARIES_EPWM_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

void EPWM1_Init(Uint16 tbprd);
void EPWM1_ADCTrigger_Init(void);
void EPWM2_Init(Uint16 tbprd);
void EPWM3_ADCTrigger_Init(void);
void EPWM_TimeBase_Freeze(void);                            // 冻结所有 ePWM 时基计数器

#endif /* APP_APP_LIBRARIES_EPWM_H_ */
