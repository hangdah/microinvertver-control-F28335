/**
 * @file    power_app.c
 * @brief   三级功率级应用入口：系统初始化、全局调试视图绑定与时基同步启动。
 * @author  dah
 */

#include "power_app.h"
#include "power_bg.h"
#include "epwm.h"
#include "adc.h"
#include "timer1.h"
#include "led.h"
#include "sci.h"
#include "sfra.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include <stdint.h>
#include <string.h>

extern Uint16 RamfuncsLoadStart;                                // 链接文件提供的 Flash 装载起始地址。
extern Uint16 RamfuncsLoadSize;                                 // 链接文件提供的 RAM 函数搬运长度。
extern Uint16 RamfuncsRunStart;                                 // 链接文件提供的 RAM 运行起始地址。

PowerDebugView g_power_debug;                                   // CCS 统一调试观测聚合视图（初始化时绑定各模块句柄）。

static void MCU_Init(void);
static void Interrupt_Init(void);

/**
 * @brief 初始化系统、三个功率级、DC-DC/逆变闭环控制模块、ADC、Timer1 及 SCI/SFRA，并保持输出封锁。
 * @return 无。
 */
void PowerApp_Init(void)
{
    MCU_Init();                                                 // 准备系统时钟和 RAM 运行函数。
    EPWM_TimeBase_Freeze();                                     // 冻结时基，避免配置过程中发波。
    Interrupt_Init();                                           // 重置中断，随后绑定 ADC 和 Timer1 入口。

    BoostDrive_Init();                                          // 初始化 Boost（ePWM1），保持输出封锁。
    LLCDrive_Init();                                            // 初始化 LLC（ePWM2），保持输出封锁。
    Inverter_Init(GetInverterHandle());                         // 保留正弦表，禁止逆变器自动启动。
    DCDCControl_Init(GetDCDCControlHandle());                   // 换算 DC-DC 双环参数，闭环保持关闭。
    InverterControl_Init(GetInverterControlHandle());           // 换算逆变 QPR/正弦参数，闭环保持关闭。
    Microinverter_StateM_Init(GetMicroinverterStateMHandle());  // 初始化整机状态机，不解除输出封锁。

    // 绑定全局调试观测视图指针，运行期零额外 CPU 开销，方便 CCS 单入口展开全部状态。
    g_power_debug.StateM          = GetMicroinverterStateMHandle();
    g_power_debug.BoostDrive      = GetEPWM1DriveHandle();
    g_power_debug.LLCDrive        = GetEPWM2DriveHandle();
    g_power_debug.DCDCControl     = GetDCDCControlHandle();
    g_power_debug.InverterDrive   = GetInverterHandle();
    g_power_debug.InverterControl = GetInverterControlHandle();
    g_power_debug.ADCSample       = GetADCSampleHandle();
    g_power_debug.ADCZeroCalib    = GetADCZeroCalibHandle();

    LED_Init();
    PowerBg_Init();                                             // 初始化后台交互（矩阵键盘与状态灯闪烁计数）。
    ADCSample_ZeroCalib_Init();                                 // 复位零偏自校准状态并预计算平均系数。
    ADC_Init();                                                 // 先准备 SEQ1/SEQ2 和中断入口，再配置触发源。
    EPWM1_ADCTrigger_Init();                                    // 配置 ePWM1 零点 SOCA 触发 SEQ1，时基仍冻结。
    EPWM3_ADCTrigger_Init();                                    // 配置 ePWM3 峰值 SOCB 触发 SEQ2，时基仍冻结。
    Timer1_Init(POWER_CFG_CPU_FREQ_MHZ, POWER_CFG_TIMER1_PERIOD_US);

#if SFRA_ENABLE
    SFRA_INIT();                                                // 清零 SFRA 状态并按 POWER_CFG_SFRA_BAUDRATE 初始化 SCI-A。
#elif SCI_COMM_ENABLE
    SCIA_Init(SCIA_DEFAULT_BAUD);                               // SFRA 关闭时独立初始化 SCI-A（GPIO35/36）与波形调试对象。
    SCIA_Debug_Init(&SCIA_Debug_1, SCIA_DEBUG_UPDATE_DIV);
#endif
}

/**
 * @brief                    启动全局时基、ADC 采样和 Timer1 中断。
 * @return                   无。
 * @note                     初始化后调用，四路 OST 均已锁存时才启动，不解除输出封锁。
 * @note                     保留现有 TZ1 配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void)
{
    // 启动时基前确认四路硬件输出均处于关断状态。
    if ((EPwm1Regs.TZFLG.bit.OST == 0U) || (EPwm2Regs.TZFLG.bit.OST == 0U) ||
        (EPwm3Regs.TZFLG.bit.OST == 0U) || (EPwm4Regs.TZFLG.bit.OST == 0U))
    {
        BoostDrive_Disable();
        LLCDrive_Disable();
        Inverter_Disable(GetInverterHandle());
        return;
    }

    // 关中断状态下先清除旧同步事件锁存，再紧挨着启动全局时基并发出一次性软件同步，
    // 将 ePWM1/2 与 ePWM3/4 之间的初始相位偏移 Δφ1 压缩到最小且固定。
    DINT;
    EALLOW;
    EPwm2Regs.TBSTS.bit.SYNCI = 1;
    EPwm3Regs.TBSTS.bit.SYNCI = 1;
    EPwm4Regs.TBSTS.bit.SYNCI = 1;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;                      // 启动全部 ePWM 时基，保持四路 OST。
    EPwm1Regs.TBCTL.bit.SWFSYNC = 1;                            // 一次性同步 ePWM3/4 载波相位，不启动逆变器。
    EDIS;
    Timer1_Start();                                             // 清除定时器旧标志，重新装载并开始计时。

    EINT;                                                       // 开放已配置的中断。
    ERTM;                                                       // 允许实时调试。
}

/**
 * @brief                    初始化系统时钟，并按 Flash 配置搬运 RAM 运行函数。
 * @return                   无。
 */
static void MCU_Init(void)
{
    DINT;           // 禁止 CPU 中断，等待外设和中断入口准备完成。
    InitSysCtrl();  // 配置系统时钟，并开启epwm外设时钟

#if POWER_APP_FLASH_ENABLE
    // Flash 构建先复制 RAM 运行函数，再由 InitFlash 配置 Flash 等待周期。
    memcpy((uint16_t *)&RamfuncsRunStart,
           (uint16_t *)&RamfuncsLoadStart,
           (unsigned long)&RamfuncsLoadSize);
    InitFlash();
#endif
}

/**
 * @brief                    初始化 PIE 和 CPU 中断基础设施。
 * @return                   无。
 * @note                     各模块随后注册 ADC（SEQ1/SEQ2）和 Timer1 中断，不启用 ePWM 中断。
 */
static void Interrupt_Init(void)
{
    InitPieCtrl();                                              // 初始化 PIE，清理旧使能和待处理请求。
    IER = 0x0000;                                               // 清除 CPU 中断使能。
    IFR = 0x0000;                                               // 清除 CPU 中断标志。
    InitPieVectTable();                                         // 装载默认 ISR，随后由各外设绑定入口。

    // 应答所有 PIE 分组，此处不开放 CPU 全局中断。
    EALLOW;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EDIS;
}

