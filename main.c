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
#include "power_bg.h"

void main(void)
{
    PowerApp_Init();                 // 初始化系统、功率级、ADC、定时器与后台模块。
    PowerApp_Start();                // 启动时基、采样和定时器中断。

    for (;;)
    {
        PowerBg_Task();              // 5 ms 后台非实时任务（矩阵键盘扫描与 LED3～LED5 状态指示）。
    }
}
