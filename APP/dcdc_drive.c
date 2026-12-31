/**
 * @file    dcdc_drive.c
 * @brief   Boost（ePWM1 调占空比）与 LLC（ePWM2 固定 50% 调频）解耦驱动实现。
 * @author  dah
 */

#include "dcdc_drive.h"
#include "epwm.h"
#include "power_config.h"

// 默认值统一来自 power_config.h；重新初始化会使用当前 Config，不会恢复这些初值。
static EPWMDriveController epwm1_drive_controller =
{
    EPWM_DRIVE_1,
    {
        POWER_CFG_CPU_FREQ_HZ,
        POWER_CFG_BOOST_PWM_FREQ_HZ,
        POWER_CFG_BOOST_OPENLOOP_DUTY,
        POWER_CFG_BOOST_DEADTIME_US
    },
    {0},
    {0.0f, 0U, 0U, 0U}
};

static EPWMDriveController epwm2_drive_controller =
{
    EPWM_DRIVE_2,
    {
        POWER_CFG_CPU_FREQ_HZ,
        POWER_CFG_LLC_PWM_FREQ_HZ,
        POWER_CFG_LLC_DUTY,
        POWER_CFG_LLC_DEADTIME_US
    },
    {0},
    {0.0f, 0U, 0U, 0U}
};

static void EPWMDrive_PWMValues_Init(EPWMDriveController *p);
static void EPWMDrive_LoadCommonRegs(volatile struct EPWM_REGS *regs, const EPWMDrivePwmValues *pwm);
static void EPWMDrive_ReleaseOST(EPWMDriveController *p, volatile struct EPWM_REGS *regs);
static void EPWMDrive_ForceOST(EPWMDriveController *p, volatile struct EPWM_REGS *regs);
static Uint16 DutyToCompare(float duty, Uint16 tbprd);

// 50 kHz SEQ1 与 5 ms Timer1 中断路径调用的函数均放入片内 RAM 运行。
#pragma CODE_SECTION(GetEPWM1DriveHandle, ".TI.ramfunc")
#pragma CODE_SECTION(GetEPWM2DriveHandle, ".TI.ramfunc")
#pragma CODE_SECTION(BoostDrive_Start, ".TI.ramfunc")
#pragma CODE_SECTION(BoostDrive_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(BoostDrive_SetDuty, ".TI.ramfunc")
#pragma CODE_SECTION(LLCDrive_Start, ".TI.ramfunc")
#pragma CODE_SECTION(LLCDrive_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(LLCDrive_SetPeriod, ".TI.ramfunc")
#pragma CODE_SECTION(EPWM1_SetDuty, ".TI.ramfunc")
#pragma CODE_SECTION(EPWM2_SetPeriod, ".TI.ramfunc")
#pragma CODE_SECTION(EPWMDrive_ReleaseOST, ".TI.ramfunc")
#pragma CODE_SECTION(EPWMDrive_ForceOST, ".TI.ramfunc")
#pragma CODE_SECTION(DutyToCompare, ".TI.ramfunc")

/**
 * @brief 获取 Boost（ePWM1）的静态驱动句柄。
 * @return Boost 的静态驱动句柄。
 */
EPWMDriveController *GetEPWM1DriveHandle(void)
{
    return &epwm1_drive_controller;
}

/**
 * @brief 获取 LLC（ePWM2）的静态驱动句柄。
 * @return LLC 的静态驱动句柄。
 */
EPWMDriveController *GetEPWM2DriveHandle(void)
{
    return &epwm2_drive_controller;
}

/**
 * @brief 读取 Boost 句柄 Config，初始化 ePWM1 周期、比较值与死区并保持 OST 封锁。
 * @return 无。
 */
void BoostDrive_Init(void)
{
    EPWMDriveController *p = &epwm1_drive_controller;

    BoostDrive_Disable();
    p->State.Initialized = 0U;
    EPWMDrive_PWMValues_Init(p);

    EPWM1_Init(p->PWM.TBPRD);
    EPWMDrive_LoadCommonRegs(&EPwm1Regs, &p->PWM);

    p->State.Duty = p->Config.Duty;
    p->State.Initialized = 1U;
}

/**
 * @brief 解除 Boost（ePWM1）的 OST 封锁。
 * @return 无。
 */
void BoostDrive_Start(void)
{
    EPWMDrive_ReleaseOST(&epwm1_drive_controller, &EPwm1Regs);
}

/**
 * @brief 强制锁存 Boost（ePWM1）的 OST 封锁。
 * @return 无。
 */
void BoostDrive_Disable(void)
{
    EPWMDrive_ForceOST(&epwm1_drive_controller, &EPwm1Regs);
}

/**
 * @brief 设置 Boost（ePWM1）在线占空比；进出零占空比时在零点同步切换 AQ 强制状态。
 * @param[in] duty 占空比比例值，例如 0.5f 表示 50%。
 * @return 无。
 */
void BoostDrive_SetDuty(float duty)
{
    EPWMDriveController *p = &epwm1_drive_controller;
    Uint16 compare = DutyToCompare(duty, p->PWM.TBPRD);

    // 给定落在同一计数档位时不重复写寄存器。
    if (compare != p->PWM.Compare)
    {
        EPwm1Regs.CMPA.half.CMPA = compare;
        EPwm1Regs.CMPB = compare;
        if ((compare == 0U) || (p->PWM.Compare == 0U))
        {
            // 统一在计数零点（ZRO）装载强制状态，与 CMPA/CMPB 装载点对齐。
            EPwm1Regs.AQSFRC.bit.RLDCSF = 0U;
            EPwm1Regs.AQCSFRC.bit.CSFA = (compare == 0U) ? 1U : 0U;
        }
        p->PWM.Compare = compare;
        p->PWM.Duty = (float)compare * p->PWM.InvTBPRD;
    }
    p->State.Duty = duty;
}

/**
 * @brief 读取 LLC 句柄 Config，初始化 ePWM2 固定 50% 调频驱动与死区并保持 OST 封锁。
 * @return 无。
 */
void LLCDrive_Init(void)
{
    EPWMDriveController *p = &epwm2_drive_controller;

    LLCDrive_Disable();
    p->State.Initialized = 0U;
    EPWMDrive_PWMValues_Init(p);

    EPWM2_Init(p->PWM.TBPRD);
    p->State.LLCTBPRD = p->PWM.TBPRD;
    p->PWM.Duty = 0.5f;                                         // 零点置高、峰值清低，比较值不参与调制。
    EPWMDrive_LoadCommonRegs(&EPwm2Regs, &p->PWM);

    p->State.Duty = 0.5f;
    p->State.Initialized = 1U;
}

/**
 * @brief 解除 LLC（ePWM2）的 OST 封锁。
 * @return 无。
 */
void LLCDrive_Start(void)
{
    EPWMDrive_ReleaseOST(&epwm2_drive_controller, &EPwm2Regs);
}

/**
 * @brief 强制锁存 LLC（ePWM2）的 OST 封锁。
 * @return 无。
 */
void LLCDrive_Disable(void)
{
    EPWMDrive_ForceOST(&epwm2_drive_controller, &EPwm2Regs);
}

/**
 * @brief 提交 LLC（ePWM2）在线周期计数，保留配置频率对应的目标周期 PWM.TBPRD。
 * @param[in] period 已由控制层或状态机限幅的 TBPRD 计数值。
 * @return 无。
 */
void LLCDrive_SetPeriod(Uint16 period)
{
    // 影子寄存器在下一个计数零点装载。
    EPwm2Regs.TBPRD = period;
    epwm2_drive_controller.State.LLCTBPRD = period;
}

/**
 * @brief 按通道包装接口：设置 Boost（ePWM1）在线占空比。
 * @param[in] duty 占空比比例值，例如 0.5f 表示 50%。
 * @return 无。
 */
void EPWM1_SetDuty(float duty)
{
    BoostDrive_SetDuty(duty);
}

/**
 * @brief 按通道包装接口：LLC 固定 50% 调频模式下忽略占空比设置请求。
 * @param[in] duty 占空比比例值（保留接口兼容，内部忽略）。
 * @return 无。
 */
void EPWM2_SetDuty(float duty)
{
    (void)duty;
}

/**
 * @brief 按通道包装接口：提交 LLC（ePWM2）在线周期计数。
 * @param[in] period 已限幅的 TBPRD 计数值。
 * @return 无。
 */
void EPWM2_SetPeriod(Uint16 period)
{
    LLCDrive_SetPeriod(period);
}

/**
 * @brief 根据 Config 换算周期、比较值和死区，预计算周期倒数以避免在线除法。
 * @param[in,out] p 功率级句柄，读取 Config，写入 PWM 换算结果。
 * @return 无。
 */
static void EPWMDrive_PWMValues_Init(EPWMDriveController *p)
{
    float period = p->Config.CPUFrequencyHz / (2.0f * p->Config.PWMFrequencyHz);
    float deadTime = p->Config.DeadTimeUs * (p->Config.CPUFrequencyHz / 1000000.0f);

    p->PWM.TBPRD = (Uint16)(period + 0.5f);
    p->PWM.InvTBPRD = 1.0f / (float)p->PWM.TBPRD;
    p->PWM.Compare = DutyToCompare(p->Config.Duty, p->PWM.TBPRD);
    p->PWM.DeadTime = (Uint16)(deadTime + 0.5f);
    p->PWM.FrequencyHz = p->Config.CPUFrequencyHz / (2.0f * (float)p->PWM.TBPRD);
    p->PWM.Duty = (float)p->PWM.Compare * p->PWM.InvTBPRD;
}

/**
 * @brief 装载 ePWM 公共比较值、死区计数，保持 OST 封锁并关闭未授权的触发与中断。
 * @param[out] regs 目标 ePWM 外设寄存器基址。
 * @param[in] pwm 已换算的比较值与死区计数。
 * @return 无。
 */
static void EPWMDrive_LoadCommonRegs(volatile struct EPWM_REGS *regs, const EPWMDrivePwmValues *pwm)
{
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    regs->CMPA.half.CMPA = pwm->Compare;
    regs->CMPB = pwm->Compare;
    regs->DBRED = pwm->DeadTime;
    regs->DBFED = pwm->DeadTime;
    regs->ETSEL.bit.SOCAEN = 0;                                 // 待 ADC 初始化完成后再单独启用 ePWM1 SOCA。
    regs->ETSEL.bit.SOCBEN = 0;
    regs->ETSEL.bit.INTEN = 0;
    EDIS;
}

/**
 * @brief 清除指定通道的单次 Trip 锁存并置位软件运行标志。
 * @param[in,out] p 对应通道的驱动句柄。
 * @param[out] regs 对应通道的 ePWM 寄存器基址。
 * @return 无。
 */
static void EPWMDrive_ReleaseOST(EPWMDriveController *p, volatile struct EPWM_REGS *regs)
{
    EALLOW;
    regs->TZCLR.bit.OST = 1;
    EDIS;
    p->State.Running = 1U;
}

/**
 * @brief 强制触发指定通道的单次 Trip 锁存并清除软件运行标志。
 * @param[in,out] p 对应通道的驱动句柄。
 * @param[out] regs 对应通道的 ePWM 寄存器基址。
 * @return 无。
 */
static void EPWMDrive_ForceOST(EPWMDriveController *p, volatile struct EPWM_REGS *regs)
{
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    EDIS;
    p->State.Running = 0U;
}

/**
 * @brief 将占空比比例值换算为四舍五入后的增减计数比较值。
 * @param[in] duty 占空比比例值，例如 0.5f 表示 50%。
 * @param[in] tbprd 增减计数模式的周期计数。
 * @return 四舍五入后的比较计数。
 */
static Uint16 DutyToCompare(float duty, Uint16 tbprd)
{
    return (Uint16)((float)tbprd * duty + 0.5f);
}
