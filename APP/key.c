/**
 * @file    key.c
 * @brief   3x3 矩阵键盘非阻塞扫描与多拍消抖驱动（GPIO48～50 扫描输出，GPIO12～14 上拉输入）。
 * @author  dah
 */

#include "key.h"
#include "DSP2833x_Examples.h"

// 5 ms 节拍下的消抖确认拍数：急停键 KEY2 取 2 拍（10 ms）快速响应，其余按键取 4 拍（20 ms）。
#define KEY_DEBOUNCE_TICKS          4U
#define KEY_ESTOP_DEBOUNCE_TICKS    2U
// 扫描线拉低后的电平建立等待（微秒），仅在后台主循环执行，不影响高频中断。
#define KEY_ROW_SETTLE_US           2U

static Uint16 key_last_raw = KEY_UNPRESS;       // 上一拍读取到的原始键值。
static Uint16 key_stable = KEY_UNPRESS;         // 当前已确认稳定的按键状态。
static Uint16 key_stable_ticks = 0U;            // 当前原始键值连续一致的拍数。

static Uint16 Key_ReadRaw(void);

/**
 * @brief 初始化 3x3 矩阵键盘扫描线与读取线 GPIO，并清零内部消抖状态。
 * @return 无。
 */
void Key_Init(void)
{
    EALLOW;
    SysCtrlRegs.PCLKCR3.bit.GPIOINENCLK = 1;    // 使能 GPIO 输入采样时钟。

    // 读取线 GPIO12～GPIO14 配置为通用输入并使能内部上拉；未启用硬件 TZ1 复用，GPIO12 安全作为 KEY_H1。
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO12 = 0;
    GpioCtrlRegs.GPAPUD.bit.GPIO12 = 0;

    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO13 = 0;
    GpioCtrlRegs.GPAPUD.bit.GPIO13 = 0;

    GpioCtrlRegs.GPAMUX1.bit.GPIO14 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO14 = 0;
    GpioCtrlRegs.GPAPUD.bit.GPIO14 = 0;

    // 扫描线 GPIO48～GPIO50 配置为通用输出。
    GpioCtrlRegs.GPBMUX2.bit.GPIO48 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO48 = 1;
    GpioCtrlRegs.GPBPUD.bit.GPIO48 = 0;

    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO49 = 1;
    GpioCtrlRegs.GPBPUD.bit.GPIO49 = 0;

    GpioCtrlRegs.GPBMUX2.bit.GPIO50 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO50 = 1;
    GpioCtrlRegs.GPBPUD.bit.GPIO50 = 0;
    EDIS;

    // 扫描线默认拉高，空闲时不导通按键回路。
    KEY_L1_SETH;
    KEY_L2_SETH;
    KEY_L3_SETH;

    key_last_raw = KEY_UNPRESS;
    key_stable = KEY_UNPRESS;
    key_stable_ticks = 0U;
}

/**
 * @brief 每 5 ms 扫描一次 3x3 矩阵键盘并执行非阻塞消抖，按压上升沿仅返回一次键值。
 * @return 新确认的按键编号（KEY1_PRESS～KEY9_PRESS），长按或无按键时返回 KEY_UNPRESS。
 */
Uint16 Key_ScanTick(void)
{
    Uint16 raw = Key_ReadRaw();
    Uint16 threshold = (raw == KEY2_PRESS) ? KEY_ESTOP_DEBOUNCE_TICKS : KEY_DEBOUNCE_TICKS;

    if (raw == key_last_raw)
    {
        if (key_stable_ticks < threshold)
        {
            key_stable_ticks++;
        }
    }
    else
    {
        key_last_raw = raw;
        key_stable_ticks = 1U;
    }

    if ((key_stable_ticks >= threshold) && (raw != key_stable))
    {
        Uint16 prev = key_stable;
        key_stable = raw;

        // 仅在从释放态进入按下态时上报单次按键事件，杜绝长按重复触发。
        if ((prev == KEY_UNPRESS) && (raw != KEY_UNPRESS))
        {
            return raw;
        }
    }

    return KEY_UNPRESS;
}

/**
 * @brief 逐行拉低扫描 3x3 矩阵键盘，读取当前瞬时按下的原始键值。
 * @return 当前瞬时键值（KEY1_PRESS～KEY9_PRESS），无按键按下返回 KEY_UNPRESS。
 */
static Uint16 Key_ReadRaw(void)
{
    Uint16 raw = KEY_UNPRESS;

    // 优先扫描第 2 行（含急停键 KEY2），确保多键同按时急停最高优先级。
    KEY_L1_SETH;
    KEY_L2_SETL;
    KEY_L3_SETH;
    DELAY_US(KEY_ROW_SETTLE_US);
    if (KEY_H1 == 0U)
    {
        raw = KEY2_PRESS;
    }
    else if (KEY_H2 == 0U)
    {
        raw = KEY5_PRESS;
    }
    else if (KEY_H3 == 0U)
    {
        raw = KEY8_PRESS;
    }

    // 扫描第 1 行（含启动键 KEY1）。
    if (raw == KEY_UNPRESS)
    {
        KEY_L1_SETL;
        KEY_L2_SETH;
        KEY_L3_SETH;
        DELAY_US(KEY_ROW_SETTLE_US);
        if (KEY_H1 == 0U)
        {
            raw = KEY1_PRESS;
        }
        else if (KEY_H2 == 0U)
        {
            raw = KEY4_PRESS;
        }
        else if (KEY_H3 == 0U)
        {
            raw = KEY7_PRESS;
        }
    }

    // 扫描第 3 行（含复位键 KEY3）。
    if (raw == KEY_UNPRESS)
    {
        KEY_L1_SETH;
        KEY_L2_SETH;
        KEY_L3_SETL;
        DELAY_US(KEY_ROW_SETTLE_US);
        if (KEY_H1 == 0U)
        {
            raw = KEY3_PRESS;
        }
        else if (KEY_H2 == 0U)
        {
            raw = KEY6_PRESS;
        }
        else if (KEY_H3 == 0U)
        {
            raw = KEY9_PRESS;
        }
    }

    // 扫描结束后恢复全部扫描线为高电平。
    KEY_L1_SETH;
    KEY_L2_SETH;
    KEY_L3_SETH;

    return raw;
}
