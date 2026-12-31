/**
 * @file    timer0.h
 * @brief   CPU Timer0 初始化与中断服务函数声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_TIMER0_H_
#define APP_APP_LIBRARIES_TIMER0_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

void Timer0_Init(float Freq, float Period);
interrupt void Timer0_IRQn(void);



#endif /* APP_APP_LIBRARIES_TIMER0_H_ */
