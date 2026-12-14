/*
 * power_app.c
 *
 * 三级功率级应用入口：初始化功率级、ADC 和定时器，保持输出封锁。
 */

#include "power_app.h"
#include "epwm.h"
#include "inverter.h"
#include "adc.h"
#include "timer1.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include <stdint.h>
#include <string.h>

// Timer1 的配置单位分别为 MHz 和微秒，时钟参数应与系统实际配置一致。
#define POWER_APP_CPU_FREQ_MHZ      150.0f
#define POWER_APP_TIMER1_PERIOD_US  5000.0f

extern Uint16 RamfuncsLoadStart;                                // 链接文件提供的 Flash 装载起始地址。
extern Uint16 RamfuncsLoadSize;                                 // 链接文件提供的 RAM 函数搬运长度。
extern Uint16 RamfuncsRunStart;                                 // 链接文件提供的 RAM 运行起始地址。

static void MCU_Init(void);
static void Interrupt_Init(void);

/**
 * @brief                    初始化系统、三个功率级、ADC 和 Timer1，并保持输出封锁。
 * @return                   无。
 * @note                     冻结时基后初始化各级；参数和状态由各自的独立句柄管理。
 * @note                     初始 Config 须在调用前设置，本函数不恢复默认参数；结果见各级 State.Initialized。
 */
void PowerApp_Init(void)
{
    MCU_Init();                                                 // 准备系统时钟和 RAM 运行函数。
    EPWM_TimeBase_Freeze();                                     // 冻结时基，避免配置过程中发波。
    Interrupt_Init();                                           // 重置中断，随后绑定 ADC 和 Timer1 入口。

    EPWMDrive_Init(GetEPWM1DriveHandle());                      // Boost 和 LLC 仅初始化，不解除输出封锁。
    EPWMDrive_Init(GetEPWM2DriveHandle());
    Inverter_Init(GetInverterHandle());                         // 保留正弦表，禁止逆变器自动启动。

    ADC_Init();                                                 // 先准备 SEQ1 和中断入口，再配置触发源。
    EPWM1_ADCTrigger_Init();                                    // 时基仍冻结，此时不会开始转换。
    Timer1_Init(POWER_APP_CPU_FREQ_MHZ, POWER_APP_TIMER1_PERIOD_US);
}

/**
 * @brief                    启动全局时基、ADC 采样和 Timer1 中断。
 * @return                   无。
 * @note                     各级初始化成功且四路 OST 均已锁存时才启动，不解除输出封锁。
 * @note                     保留现有 TZ1 配置，外部故障输入通路仍需实测。
 */
void PowerApp_Start(void)
{
    // 各级配置或输出封锁异常时，不启动时基、采样和定时器。
    if ((GetEPWM1DriveHandle()->State.Initialized == 0U) ||
        (GetEPWM2DriveHandle()->State.Initialized == 0U) ||
        (GetInverterHandle()->State.Initialized == 0U) ||
        (EPwm1Regs.TZFLG.bit.OST == 0U) || (EPwm2Regs.TZFLG.bit.OST == 0U) ||
        (EPwm3Regs.TZFLG.bit.OST == 0U) || (EPwm4Regs.TZFLG.bit.OST == 0U))
    {
        EPWMDrive_Disable(GetEPWM1DriveHandle());
        EPWMDrive_Disable(GetEPWM2DriveHandle());
        Inverter_Disable(GetInverterHandle());
        return;
    }

    EPWM_TimeBase_Start();                                      // 允许 ePWM1 在零点触发采样，保持四路 OST。

    // 清除旧同步事件锁存，再由 ePWM1 发出一次同步脉冲。
    EALLOW;
    EPwm2Regs.TBSTS.bit.SYNCI = 1;
    EPwm3Regs.TBSTS.bit.SYNCI = 1;
    EPwm4Regs.TBSTS.bit.SYNCI = 1;
    EDIS;
    EPWM_SoftwareSync();                                        // 仅同步载波，不启动逆变器。
    Timer1_Start();                                             // 清除定时器旧标志，重新装载并开始计时。

    EINT;                                                       // 开放已配置的中断。
    ERTM;                                                       // 允许实时调试。
}

/**
 * @brief                    预留整机后台任务。
 * @return                   无。
 * @note                     在主循环中持续调用，不执行闭环控制或逐点生成 SPWM。
 */
void PowerApp_BackgroundTask(void)
{
    // 预留非实时任务，当前不更新占空比或启动功率输出。
}

/**
 * @brief                    初始化系统时钟，并按 Flash 配置搬运 RAM 运行函数。
 * @return                   无。
 */
static void MCU_Init(void)
{
    DINT;                                                       // 禁止 CPU 中断，等待外设和中断入口准备完成。
    InitSysCtrl();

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
 * @note                     仅由 ADC 和 Timer1 注册应用中断。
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

