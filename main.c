/**
 * @file    main.c
 * @brief   整机初始化与中断入口，上电封锁输出，等待手动许可。
 * @author  dah
 */

 /** 
    epwm1A: Boost Low Side Drive
    epwm1B: Boost Gigh Side Drive
    epwm2A: LLC Half Bridge Low Side Drive
    epwm2B: LLC Half Bridge High Side Drive
    epwm3A: HA
    epwm3B: LA
    epwm4A: LB
    epwm4B: HB
 */
#include "power_app.h"

void main(void)
{
    PowerApp_Init();                 // 初始化系统、功率级、ADC 和定时器。
    PowerApp_Start();                // 启动时基、采样和定时器中断。

    for (;;)
    {
        PowerApp_BackgroundTask();   // 预留后台任务。
    }
}
