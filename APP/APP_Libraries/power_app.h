/**
 * @file    power_app.h
 * @brief   三级功率级应用入口接口及 Flash/RAM 启动配置宏。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_POWER_APP_H_
#define APP_APP_LIBRARIES_POWER_APP_H_

// 同时提供 ePWM1/2 句柄、按通道设置占空比的接口以及整机集中配置宏。
#include "dcdc_drive.h"
#include "power_config.h"

/* 1：Flash 启动，复制 RAM 函数并调用 InitFlash；0：RAM 启动。
 * 此选择必须与工程的实际链接布局一致，默认值统一维护在 power_config.h。 */
#ifndef POWER_APP_FLASH_ENABLE
#define POWER_APP_FLASH_ENABLE POWER_CFG_FLASH_ENABLE
#endif

/**
 * @brief                    初始化系统、三个功率级、ADC 和 Timer1，并保持输出封锁。
 * @return                   无。
 * @note                     冻结时基后初始化各级；参数和状态由各自的独立句柄管理。
 * @note                     初始 Config 须在调用前设置，本函数不恢复默认参数；结果见各级 State.Initialized。
 */
void PowerApp_Init(void);

/**
 * @brief                    启动全局时基、ADC 采样和 Timer1 中断。
 * @return                   无。
 * @note                     初始化后调用，四路 OST 均已锁存时才启动，不解除输出封锁。
 * @note                     保留现有 TZ1 配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void);

/**
 * @brief                    执行 5 ms 后台非实时任务（矩阵键盘扫描与 LED3～LED5 状态指示）。
 * @return                   无。
 * @note                     在主循环中持续调用，不执行闭环控制或逐点生成 SPWM。
 */
void PowerApp_BackgroundTask(void);

#endif /* APP_APP_LIBRARIES_POWER_APP_H_ */
