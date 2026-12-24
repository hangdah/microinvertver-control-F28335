/**
 * @file    epwm.h
 * @brief   底层 ePWM 外设初始化、时基同步冻结与 ADC 触发接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_EPWM_H_
#define APP_APP_LIBRARIES_EPWM_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

void EPWM1_Init(Uint16 tbprd);
void EPWM1_ADCTrigger_Init(void);
void EPWM2_Init(Uint16 tbprd);
// Initialize EPWM3 and EPWM4 with the same tbprd while their time bases are frozen.
void EPWM3_Init(Uint16 tbprd);
void EPWM3_ADCTrigger_Init(void);
void EPWM4_Init(Uint16 tbprd);
void EPWM5_Init(Uint16 tbprd);
void EPWM6_Init(Uint16 tbprd);
void EPWM_SoftwareSync(void);                              // 启动时由 ePWM1 发出一次软件同步脉冲
void EPWM_TimeBase_Freeze(void);                           // 冻结所有ePWM时基计数器
void EPWM_TimeBase_Start(void);                            // 解除冻结并启动所有ePWM时基计数器

void EPwm1A_SetCompare(Uint16 val);
void EPwm1B_SetCompare(Uint16 val);

void EPwm2A_SetCompare(Uint16 val);
void EPwm2B_SetCompare(Uint16 val);

void EPwm3A_SetCompare(Uint16 val);
void EPwm3B_SetCompare(Uint16 val);

void EPwm4A_SetCompare(Uint16 val);
void EPwm4B_SetCompare(Uint16 val);

void EPwm5A_SetCompare(Uint16 val);
void EPwm5B_SetCompare(Uint16 val);

void EPwm6A_SetCompare(Uint16 val);
void EPwm6B_SetCompare(Uint16 val);



#endif /* APP_APP_LIBRARIES_EPWM_H_ */
