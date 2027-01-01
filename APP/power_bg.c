/**
 * @file    power_bg.c
 * @brief   整机后台非实时任务统一调度实现：全速 SFRA 串口任务 + 5 ms 周期按键与状态灯任务。
 * @author  dah
 */

#include "power_bg.h"
#include "timer1.h"
#include "key.h"
#include "led.h"
#include "sfra.h"
#include "power_state.h"
#include "adc_sample.h"

// LED 闪烁周期节拍（5 ms/拍）：600 拍为 40/60/200 的公倍数，回绕不跳相。
#define POWER_BG_LED_TICK_WRAP          600U
#define POWER_BG_LED_FAST_HALF_TICKS    20U         // 100 ms 半周期（INIT 校准 / WAIT 起机倒计时）
#define POWER_BG_LED_RISE_HALF_TICKS    30U         // 150 ms 半周期（RISE 软启动中）
#define POWER_BG_LED_WAIT_HALF_TICKS    100U        // 500 ms 半周期（WAIT 待机等待 KEY1）

static Uint16 power_bg_led_ticks = 0U;              // 5 ms 后台状态灯闪烁计数。

static void PowerBg_SFRATask(void);
static void PowerBg_KeyTask(void);
static void PowerBg_LedTask(void);

/**
 * @brief 初始化 3x3 矩阵键盘 GPIO 并清零状态灯闪烁节拍计数。
 * @return 无。
 */
void PowerBg_Init(void)
{
    Key_Init();                                     // 初始化 3x3 矩阵键盘（GPIO48~50 / GPIO12~14）。
    power_bg_led_ticks = 0U;
}

/**
 * @brief 后台非实时任务统一调度入口：先全速调度无门控任务，再按 5 ms 节拍调度周期任务。
 * @return 无。
 */
void PowerBg_Task(void)
{
    // 1. 全速非阻塞任务（不受 5 ms 节拍限制，防止 SCI-A 16 字节接收 FIFO 溢出）。
    PowerBg_SFRATask();

    // 2. 5 ms 周期任务（等待 Timer1 发布节拍）。
    if (Timer1_ConsumeTick() == 0U)
    {
        return;
    }

    PowerBg_KeyTask();
    PowerBg_LedTask();
}

/**
 * @brief 全速 SFRA 串口后台任务：非阻塞解析上位机指令并回传单频点结果（关闭时零开销）。
 * @return 无。
 */
static void PowerBg_SFRATask(void)
{
    SFRA_BACKGROUND();
}

/**
 * @brief 5 ms 矩阵键盘任务：非阻塞扫描消抖并分发启动（KEY1）、急停锁定（KEY2）和复位重校（KEY3）。
 * @return 无。
 */
static void PowerBg_KeyTask(void)
{
    Uint16 key = Key_ScanTick();
    MicroinverterStateMController *stateM;

    if (key == KEY_UNPRESS)
    {
        return;
    }

    stateM = GetMicroinverterStateMHandle();
    switch (key)
    {
        case KEY1_PRESS:
            Microinverter_StateM_RequestStart(stateM);
            break;
        case KEY2_PRESS:
            Microinverter_StateM_EmergencyStop(stateM);
            break;
        case KEY3_PRESS:
            Microinverter_StateM_RequestReset(stateM);
            break;
        default:
            break;
    }
}

/**
 * @brief 5 ms 状态灯任务：按整机状态与校准故障刷新 LED3～LED5，不占用测中断耗时用的 LED1/LED2。
 * @return 无。
 */
static void PowerBg_LedTask(void)
{
    const MicroinverterStateMController *p = GetMicroinverterStateMHandle();
    MicroinverterState state = p->State.StateM;
    Uint16 calibFault = GetADCZeroCalibHandle()->State.FaultMask;

    if (++power_bg_led_ticks >= POWER_BG_LED_TICK_WRAP)
    {
        power_bg_led_ticks = 0U;
    }

    // LED3：待机/校准提示（WAIT 未按 KEY1 时 500 ms 慢闪；INIT 校准或 WAIT 起机倒计时时 100 ms 快闪）。
    if ((state == MICRO_STATE_INIT) && (calibFault == 0U))
    {
        if (((power_bg_led_ticks / POWER_BG_LED_FAST_HALF_TICKS) & 1U) != 0U)
        {
            LED3_ON;
        }
        else
        {
            LED3_OFF;
        }
    }
    else if (state == MICRO_STATE_WAIT)
    {
        Uint16 halfPeriod = (p->State.RunEnable != 0U)
                          ? POWER_BG_LED_FAST_HALF_TICKS
                          : POWER_BG_LED_WAIT_HALF_TICKS;
        if (((power_bg_led_ticks / halfPeriod) & 1U) != 0U)
        {
            LED3_ON;
        }
        else
        {
            LED3_OFF;
        }
    }
    else
    {
        LED3_OFF;
    }

    // LED4：功率运行提示（RISE 软启动 150 ms 快闪，RUN 稳态运行常亮）。
    if (state == MICRO_STATE_RISE)
    {
        if (((power_bg_led_ticks / POWER_BG_LED_RISE_HALF_TICKS) & 1U) != 0U)
        {
            LED4_ON;
        }
        else
        {
            LED4_OFF;
        }
    }
    else if (state == MICRO_STATE_RUN)
    {
        LED4_ON;
    }
    else
    {
        LED4_OFF;
    }

    // LED5：急停锁定（ERR）或上电零偏校准越界故障常亮，提示须按 KEY3 复位。
    if ((state == MICRO_STATE_ERR) || (calibFault != 0U))
    {
        LED5_ON;
    }
    else
    {
        LED5_OFF;
    }
}
