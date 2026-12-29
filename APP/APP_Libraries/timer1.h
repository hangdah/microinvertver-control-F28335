/**
 * @file    timer1.h
 * @brief   CPU Timer1 初始化、启停与 5 ms 中断服务函数声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_TIMER1_H_
#define APP_APP_LIBRARIES_TIMER1_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"


void Timer1_Init(float Freq, float Period);
void Timer1_Start(void);
void Timer1_Freeze(void);
Uint16 Timer1_ConsumeTick(void);
interrupt void PowerApp_Timer1_IRQn(void);

#endif /* APP_APP_LIBRARIES_TIMER1_H_ */
