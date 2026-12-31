/**
 * @file    power_bg.h
 * @brief   整机 5 ms 后台非实时任务模块接口声明（矩阵键盘扫描与 LED3～LED5 状态指示）。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_POWER_BG_H_
#define APP_APP_LIBRARIES_POWER_BG_H_

/**
 * @brief 初始化后台人机交互外设（3x3 矩阵键盘）并复位状态灯闪烁节拍计数。
 * @return 无。
 * @note  由 PowerApp_Init() 在 LED_Init() 之后调用。
 */
void PowerBg_Init(void);

/**
 * @brief 执行 5 ms 后台非实时任务：扫描 3x3 矩阵键盘并刷新 LED3～LED5 状态指示。
 * @return 无。
 * @note  在主循环中持续调用，仅在消费 Timer1 5 ms 节拍后执行，不阻塞高频中断。
 */
void PowerBg_Task(void);

#endif /* APP_APP_LIBRARIES_POWER_BG_H_ */
