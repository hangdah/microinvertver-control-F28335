/**
 * @file    power_bg.c
 * @brief   整机 5 ms 后台非实时任务实现：3x3 矩阵键盘事件分发与 LED3～LED5 状态指示。
 * @author  dah
 */

#include "power_bg.h"
#include "timer1.h"
#include "key.h"
#include "led.h"
#include "power_state.h"
#include "adc_sample.h"

// LED 闪烁周期节拍（5 ms/拍）：600 拍为 40/60/200 的公倍数，回绕不跳相。
#define POWER_BG_LED_TICK_WRAP          600U
#define POWER_BG_LED_FAST_HALF_TICKS    20U         // 100 ms 半周期（INIT 校准 / WAIT 起机倒计时）
#define POWER_BG_LED_RISE_HALF_TICKS    30U         // 150 ms 半周期（RISE 软启动中）
#define POWER_BG_LED_WAIT_HALF_TICKS    100U        // 500 ms 半周期（WAIT 待机等待 KEY1）

static Uint16 power_bg_led_ticks = 0U;              // 5 ms 后台状态灯闪烁计数。

static void PowerBg_HandleKey(Uint16 key);
static void PowerBg_UpdateStatusLed(const MicroinverterStateMController *p);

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
 * @brief 执行 5 ms 后台非实时任务：消费 Timer1 节拍，扫描矩阵键盘并刷新 LED3～LED5 状态指示。
 * @return 无。
 */
void PowerBg_Task(void)
{
    if (Timer1_ConsumeTick() == 0U)
    {
        return;
    }

    PowerBg_HandleKey(Key_ScanTick());
    PowerBg_UpdateStatusLed(GetMicroinverterStateMHandle());
}

/**
 * @brief 处理矩阵键盘单次按下事件（KEY1 启动、KEY2 急停锁定、KEY3 复位重校准）。
 * @param[in] key Key_ScanTick() 上报的单次按下键值。
 * @return 无。
 */
static void PowerBg_HandleKey(Uint16 key)
{
    MicroinverterStateMController *stateM = GetMicroinverterStateMHandle();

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
 * @brief 按整机状态刷新 LED3～LED5 指示灯，不占用测中断耗时用的 LED1/LED2。
 * @param[in] p 整机状态机句柄，读取当前状态与运行许可。
 * @return 无。
 */
static void PowerBg_UpdateStatusLed(const MicroinverterStateMController *p)
{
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
