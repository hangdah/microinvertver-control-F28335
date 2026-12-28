/**
 * @file    dcdc_drive.c
 * @brief   ePWM1（Boost）与 ePWM2（LLC）共用驱动的参数换算、启停及在线给定更新。
 * @author  dah
 */

#include "dcdc_drive.h"
#include "epwm.h"

// 默认值在程序装载时建立；重新初始化会使用当前 Config，不会恢复这些初值。
static EPWMDriveController epwm1_drive_controller =
{
    EPWM_DRIVE_1,
    {150000000.0f, 150000.0f, 0.24f, 0.2f},                      // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U, 0U}
};

static EPWMDriveController epwm2_drive_controller =
{
    EPWM_DRIVE_2,
    {150000000.0f, 300000.0f, 0.5f, 0.1f},                      // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U, 0U}
};

static volatile struct EPWM_REGS *EPWMDrive_GetRegs(EPWMDriveController *p);
static void EPWMDrive_PWMValues_Init(EPWMDriveController *p);
static Uint16 DutyToCompare(float duty, Uint16 tbprd);
static void EPWMDrive_ApplyDuty(EPWMDriveController *p, float duty);

// 闭环控制在 50 kHz SEQ1 中断中调用 Boost 占空比更新链，放入 RAM 运行。
#pragma CODE_SECTION(GetEPWM1DriveHandle, ".TI.ramfunc")
#pragma CODE_SECTION(EPWM1_SetDuty, ".TI.ramfunc")
#pragma CODE_SECTION(EPWMDrive_SetDuty, ".TI.ramfunc")
#pragma CODE_SECTION(EPWMDrive_ApplyDuty, ".TI.ramfunc")
#pragma CODE_SECTION(EPWMDrive_GetRegs, ".TI.ramfunc")
#pragma CODE_SECTION(DutyToCompare, ".TI.ramfunc")

/**
 * @brief                    获取 Boost 的静态驱动句柄。
 * @return                   Boost 的静态驱动句柄。
 * @note                     两个静态对象分别管理 ePWM1/ePWM2，无动态内存分配；本函数不执行初始化。
 */
EPWMDriveController *GetEPWM1DriveHandle(void)
{
    return &epwm1_drive_controller;                             // 返回同一个静态对象，供配置、初始化和前台任务共享。
}

/**
 * @brief                    获取 LLC 的静态驱动句柄。
 * @return                   LLC 的静态驱动句柄。
 * @note                     不执行硬件初始化。
 */
EPWMDriveController *GetEPWM2DriveHandle(void)
{
    return &epwm2_drive_controller;                             // ePWM2 拥有独立配置和状态，不与 ePWM1 共用对象。
}

/**
 * @brief                    根据句柄选择 ePWM1/ePWM2 寄存器地址。
 * @param[in] p              功率级句柄，包含配置、生效参数和运行状态。
 * @return                   对应的寄存器地址。
 */
static volatile struct EPWM_REGS *EPWMDrive_GetRegs(EPWMDriveController *p)
{
    return (p->Module == EPWM_DRIVE_1) ? &EPwm1Regs : &EPwm2Regs;
}

/**
 * @brief                    读取 Config 并初始化驱动，Boost 通过比较值调占空比，LLC 固定 50% 调频。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     调用前须关闭中断并冻结时基；初始化后仍保持输出封锁，不开始发波。
 * @note                     使用固定的 ePWM1/2 句柄，调用前配置好频率、占空比和死区。
 */
void EPWMDrive_Init(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    EPWMDrive_Disable(p);                                       // 封锁当前通道的功率输出。
    p->State.Initialized = 0U;                                  // 标记正在初始化。
    EPWMDrive_PWMValues_Init(p);                                // 换算周期、比较值和死区计数。

    // 按硬件归属配置 GPIO、计数模式、AQ、死区模式和 TZ 动作。
    if (p->Module == EPWM_DRIVE_1)
    {
        EPWM1_Init(p->PWM.TBPRD);                              // 配置 Boost 的 ePWM1。
    }
    else
    {
        EPWM2_Init(p->PWM.TBPRD);                              // 配置 LLC 的 ePWM2。
        p->State.LLCTBPRD = p->PWM.TBPRD;
        p->PWM.Duty = 0.5f;                                    // 零点置高、峰值清低，比较值不参与调制。
    }

    // 保持输出封锁，装载比较值和死区。
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    regs->CMPA.half.CMPA = p->PWM.Compare;
    regs->CMPB = p->PWM.Compare;
    regs->DBRED = p->PWM.DeadTime;
    regs->DBFED = p->PWM.DeadTime;
    regs->ETSEL.bit.SOCAEN = 0;                                 // 先关闭触发，待 ADC 初始化完成后再单独启用 ePWM1 SOCA。
    regs->ETSEL.bit.SOCBEN = 0;
    regs->ETSEL.bit.INTEN = 0;
    EDIS;

    p->State.Duty = (p->Module == EPWM_DRIVE_1) ? p->Config.Duty : 0.5f;
    p->State.Initialized = 1U;                                  // 标记初始化完成，保持输出封锁。
}

/**
 * @brief                    根据 Config 换算周期、比较值和死区，预计算周期倒数以避免在线除法。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     Config 为输入，PWM 为输出；本函数不写硬件。
 * @note                     周期和死区仅初始化时换算，在线占空比使用已生效的 TBPRD。
 */
static void EPWMDrive_PWMValues_Init(EPWMDriveController *p)
{
    float period;
    float deadTime;

    // 底层为不分频的增减计数模式：TBPRD = CPU频率 / (2 × PWM频率)。
    period = p->Config.CPUFrequencyHz / (2.0f * p->Config.PWMFrequencyHz);
    // 将 us 换算成 TBCLK 计数，写整数寄存器前再四舍五入。
    deadTime = p->Config.DeadTimeUs * (p->Config.CPUFrequencyHz / 1000000.0f);

    p->PWM.TBPRD = (Uint16)(period + 0.5f);                     // 将周期四舍五入为整数计数。
    p->PWM.InvTBPRD = 1.0f / (float)p->PWM.TBPRD;
    p->PWM.Compare = DutyToCompare(p->Config.Duty, p->PWM.TBPRD);  // 计算初始比较值。
    p->PWM.DeadTime = (Uint16)(deadTime + 0.5f);                // 将双沿死区换算为整数计数。
    p->PWM.FrequencyHz = p->Config.CPUFrequencyHz / (2.0f * (float)p->PWM.TBPRD);
    p->PWM.Duty = (float)p->PWM.Compare * p->PWM.InvTBPRD;      // 按实际比较值计算占空比。
}

/**
 * @brief                    解除已初始化通道的 OST 封锁。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     仅提交使能请求，不启动全局时基。
 */
void EPWMDrive_Start(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    // 只清除单次 Trip 锁存；若外部故障仍有效，硬件可能再次关断。
    EALLOW;
    regs->TZCLR.bit.OST = 1;
    EDIS;
    p->State.Running = 1U;
}

/**
 * @brief                    封锁句柄对应的输出。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留参数和时基；恢复输出须显式调用 EPWMDrive_Start。
 */
void EPWMDrive_Disable(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    // 软件触发 OST，输出电平由底层 TZCTL 中配置的动作决定。
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    EDIS;
    p->State.Running = 0U;
}

/**
 * @brief                    同步 Trip 停机状态，仅 Boost 应用在线占空比给定。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     在主循环中调用，不会自动解除输出封锁。
 */
void EPWMDrive_BackgroundTask(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    // 发现运行中 Trip 后清除软件使能标志，保留停机状态。
    if ((p->State.Running != 0U) && (regs->TZFLG.bit.OST != 0U))
    {
        EPWMDrive_Disable(p);
        return;
    }
    if (p->Module == EPWM_DRIVE_1)
    {
        EPWMDrive_ApplyDuty(p, p->State.Duty);                  // 只读取调试给定，避免轮询回写覆盖调试器刚提交的新值。
    }
}

/**
 * @brief                    设置 Boost 在线占空比，LLC 固定 50% 并忽略调占空比请求。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   无。
 * @note                     比较值须小于周期。仅 Boost 允许零比较值，此时 A 强制低，互补 B 可为高。
 * @note                     更新硬件和在线给定，不覆盖 Config.Duty，也不解除输出封锁。
 */
void EPWMDrive_SetDuty(EPWMDriveController *p, float duty)
{
    if (p->Module == EPWM_DRIVE_2)
    {
        return;
    }
    EPWMDrive_ApplyDuty(p, duty);                               // 将占空比换算为比较值并写入硬件。
    p->State.Duty = duty;                                       // 保存在线给定供前台使用；Config.Duty 仍保留为下次初始化的初值。
}

/**
 * @brief                    设置 Boost 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   无。
 * @note                     保留按通道调用的接口，内部使用同一份句柄和 EPWMDrive_SetDuty 流程。
 */
void EPWM1_SetDuty(float duty)
{
    // 自动取得 Boost 句柄，调用方不必自行传入对象。
    EPWMDrive_SetDuty(GetEPWM1DriveHandle(), duty);
}

/**
 * @brief                    设置 LLC 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   无。
 * @note                     内部调用 EPWMDrive_SetDuty，LLC 固定 50% 调频模式下忽略此请求。
 */
void EPWM2_SetDuty(float duty)
{
    // 使用同一套更新流程，只作用于 LLC 通道。
    EPWMDrive_SetDuty(GetEPWM2DriveHandle(), duty);
}

/**
 * @brief 提交 ePWM2 周期并更新驱动的在线记录，保留配置频率对应的目标周期。
 * @param[in] period 已由控制层计算并限幅的 TBPRD 计数值。
 * @return 无。
 */
#pragma CODE_SECTION(EPWM2_SetPeriod, ".TI.ramfunc")
void EPWM2_SetPeriod(Uint16 period)
{
    // 影子寄存器在下一个计数零点装载。
    EPwm2Regs.TBPRD = period;
    epwm2_drive_controller.State.LLCTBPRD = period;
}

/**
 * @brief                    提交比较值并更新 PWM 结果，Boost 进出零占空比时同步切换 AQ 强制状态。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   无。
 * @note                     不回写 State.Duty。
 */
static void EPWMDrive_ApplyDuty(EPWMDriveController *p, float duty)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);
    Uint16 compare = DutyToCompare(duty, p->PWM.TBPRD);          // 按已生效的周期计算比较值。

    // 给定落在同一计数档位时不重复写寄存器。
    if (compare != p->PWM.Compare)
    {
        regs->CMPA.half.CMPA = compare;                         // 写入比较影子寄存器，在底层设定的零点或周期点装载生效。
        regs->CMPB = compare;
        if ((p->Module == EPWM_DRIVE_1) && ((compare == 0U) || (p->PWM.Compare == 0U)))
        {
            // 统一在计数零点（ZRO）装载强制状态，与 CMPA/CMPB 的 CC_CTR_ZERO 装载点对齐。
            // 零给定时强制死区输入 A 为低（互补 B 可为高）；退出零给定时与非零比较值同拍释放强制。
            regs->AQSFRC.bit.RLDCSF = 0U;
            regs->AQCSFRC.bit.CSFA = (compare == 0U) ? 1U : 0U;
        }
        p->PWM.Compare = compare;
        p->PWM.Duty = (float)compare * p->PWM.InvTBPRD;
    }
}

/**
 * @brief                    将占空比换算为比较计数。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @param[in] tbprd          增减计数模式的周期计数。
 * @return                   四舍五入后的比较计数。
 */
static Uint16 DutyToCompare(float duty, Uint16 tbprd)
{
    return (Uint16)((float)tbprd * duty + 0.5f);
}
