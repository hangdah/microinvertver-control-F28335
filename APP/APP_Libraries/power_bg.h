/**
 * @file    power_bg.h
 * @brief   整机后台非实时任务统一调度模块接口声明（全速 SFRA 轮询 + 5 ms 按键扫描与 LED 状态指示）。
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
 * @brief 后台非实时任务统一调度入口：先执行全速任务（SFRA 串口服务），再按 5 ms 节拍执行按键与状态灯任务。
 * @return 无。
 * @note  在 main() 主循环中持续调用，不阻塞高频中断。
 */
void PowerBg_Task(void);

#endif /* APP_APP_LIBRARIES_POWER_BG_H_ */
