/**
 * @file    key.h
 * @brief   3x3 矩阵键盘引脚宏、键值常量与非阻塞扫描接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_KEY_H_
#define APP_APP_LIBRARIES_KEY_H_

#include "DSP2833x_Device.h"

/* 矩阵键盘扫描线（输出，低电平有效）：GPIO48～GPIO50 */
#define KEY_L1_SETL     (GpioDataRegs.GPBCLEAR.bit.GPIO48 = 1)
#define KEY_L2_SETL     (GpioDataRegs.GPBCLEAR.bit.GPIO49 = 1)
#define KEY_L3_SETL     (GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1)

#define KEY_L1_SETH     (GpioDataRegs.GPBSET.bit.GPIO48 = 1)
#define KEY_L2_SETH     (GpioDataRegs.GPBSET.bit.GPIO49 = 1)
#define KEY_L3_SETH     (GpioDataRegs.GPBSET.bit.GPIO50 = 1)

/* 矩阵键盘读取线（上拉输入，按下为低电平）：GPIO12～GPIO14 */
#define KEY_H1          (GpioDataRegs.GPADAT.bit.GPIO12)
#define KEY_H2          (GpioDataRegs.GPADAT.bit.GPIO13)
#define KEY_H3          (GpioDataRegs.GPADAT.bit.GPIO14)

/* 按键事件返回值：0 表示无新按下事件，1～9 对应 3x3 矩阵按键 */
#define KEY_UNPRESS     0U
#define KEY1_PRESS      1U
#define KEY2_PRESS      2U
#define KEY3_PRESS      3U
#define KEY4_PRESS      4U
#define KEY5_PRESS      5U
#define KEY6_PRESS      6U
#define KEY7_PRESS      7U
#define KEY8_PRESS      8U
#define KEY9_PRESS      9U

/**
 * @brief 初始化 3x3 矩阵键盘 GPIO 及内部消抖状态。
 * @return 无。
 */
void Key_Init(void);

/**
 * @brief 每 5 ms 在后台任务调用一次的非阻塞矩阵键盘扫描与消抖函数。
 * @return 检测到一次新的有效按下事件时返回 KEY1_PRESS～KEY9_PRESS，其余时刻返回 KEY_UNPRESS。
 */
Uint16 Key_ScanTick(void);

#endif /* APP_APP_LIBRARIES_KEY_H_ */
