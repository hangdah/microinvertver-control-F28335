/*
 * epwm_drive.c
 * ePWM1/ePWM2 的共用驱动实现：参数换算、发波使能与在线占空比更新。
 */

#include "epwm_drive.h"
#include "epwm.h"

// 默认值在程序装载时建立；重新初始化会使用当前 Config，不会恢复这些初值。
static EPWMDriveController epwm1_drive_controller =
{
    EPWM_DRIVE_1,
    {150000000.0f, 160000.0f, 0.24f, 0.2f},                      // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U}
};

static EPWMDriveController epwm2_drive_controller =
{
    EPWM_DRIVE_2,
    {150000000.0f, 300000.0f, 0.5f, 0.1f},                      // CPU Hz、PWM Hz、占空比、死区 us
    {0},
    {0.0f, 0U, 0U}
};

static volatile struct EPWM_REGS *EPWMDrive_GetRegs(EPWMDriveController *p);
static Uint16 EPWMDrive_PWMValues_Init(EPWMDriveController *p);
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare);
static Uint16 EPWMDrive_ApplyDuty(EPWMDriveController *p, float duty);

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
 * @return                   对应的寄存器地址；空句柄或不支持的模块返回空指针。
 * @note                     仅允许访问 ePWM1/ePWM2，避免误写逆变器使用的 ePWM3/ePWM4。
 */
static volatile struct EPWM_REGS *EPWMDrive_GetRegs(EPWMDriveController *p)
{
    // 空句柄或不支持的 Module 均返回空地址，调用方据此拒绝操作。
    if (p == 0)
    {
        return 0;
    }
    // 这里只选择寄存器地址，不修改外设配置。
    switch (p->Module)
    {
        case EPWM_DRIVE_1: return &EPwm1Regs;
        case EPWM_DRIVE_2: return &EPwm2Regs;
        default: return 0;
    }
}

/**
 * @brief                    读取 Config，换算并装载该路 ePWM 参数。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   1：初始化成功；0：句柄、模块或配置无效。
 * @note                     调用前须关闭中断并冻结时基；初始化后仍保持输出封锁，不开始发波。
 * @note                     初始化失败时不允许启动该路输出。
 */
Uint16 EPWMDrive_Init(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    if (regs == 0)
    {
        return 0U;
    }
    EPWMDrive_Disable(p);                                       // 先封锁输出并清除旧成功标志，配置校验失败时不会继续启动。
    p->State.Initialized = 0U;
    // 换算函数在此处实际执行，周期、比较值和死区结果保存在 PWM 中。
    if (EPWMDrive_PWMValues_Init(p) == 0U)
    {
        return 0U;
    }

    // 按硬件归属配置 GPIO、计数模式、AQ、死区模式和 TZ 动作。
    if (p->Module == EPWM_DRIVE_1)
    {
        EPWM1_Init(p->PWM.TBPRD);
    }
    else
    {
        EPWM2_Init(p->PWM.TBPRD);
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

    p->State.Duty = p->Config.Duty;                             // 初始占空比转为在线给定；只标记初始化成功，不在这里解除封锁。
    p->State.Initialized = 1U;
    return 1U;
}

/**
 * @brief                    校验 Config 并换算周期、比较值和死区。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   1：换算成功；0：配置无效。
 * @note                     Config 为输入，PWM 为输出；本函数不写硬件。
 * @note                     周期和死区仅初始化时换算，在线占空比使用已生效的 TBPRD。
 */
static Uint16 EPWMDrive_PWMValues_Init(EPWMDriveController *p)
{
    float period;
    float deadTime;
    Uint16 tbprd;
    Uint16 compare;

    // 先检查频率和死区，避免除零及无效参数参与换算。
    if (!(p->Config.CPUFrequencyHz > 0.0f && p->Config.CPUFrequencyHz <= 150000000.0f) ||
        !(p->Config.PWMFrequencyHz > 0.0f &&
          p->Config.PWMFrequencyHz <= p->Config.CPUFrequencyHz / 4.0f) ||
        !(p->Config.DeadTimeUs >= 0.0f))
    {
        return 0U;
    }
    // 底层为不分频的增减计数模式：TBPRD = CPU频率 / (2 × PWM频率)。
    period = p->Config.CPUFrequencyHz / (2.0f * p->Config.PWMFrequencyHz);
    // 将 us 换算成 TBCLK 计数，写整数寄存器前再四舍五入。
    deadTime = p->Config.DeadTimeUs * (p->Config.CPUFrequencyHz / 1000000.0f);
    // 检查周期和死区是否处于本实现支持的硬件计数范围内。
    if (!(period >= 2.0f && period <= 65535.0f) || !(deadTime <= 1023.0f))
    {
        return 0U;
    }
    tbprd = (Uint16)(period + 0.5f);                            // 占空比还需检查取整结果，避免比较值落到 0 或 TBPRD 的特殊端点。
    if (DutyToCompare(p->Config.Duty, tbprd, &compare) == 0U)
    {
        return 0U;
    }

    p->PWM.TBPRD = tbprd;                                       // 全部校验通过后保存换算结果，实际频率和占空比包含取整影响。
    p->PWM.Compare = compare;
    p->PWM.DeadTime = (Uint16)(deadTime + 0.5f);
    p->PWM.FrequencyHz = p->Config.CPUFrequencyHz / (2.0f * (float)tbprd);
    p->PWM.Duty = (float)compare / (float)tbprd;
    return 1U;
}

/**
 * @brief                    解除已初始化通道的 OST 封锁。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   1：已提交使能请求；0：句柄无效或未初始化。
 * @note                     仅提交使能请求，不启动全局时基。
 */
Uint16 EPWMDrive_Start(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return 0U;
    }
    // 只清除单次 Trip 锁存；若外部故障仍有效，硬件可能再次关断。
    EALLOW;
    regs->TZCLR.bit.OST = 1;
    EDIS;
    p->State.Running = 1U;
    return 1U;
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

    if (regs == 0)
    {
        return;
    }
    // 软件触发 OST，输出电平由底层 TZCTL 中配置的动作决定。
    EALLOW;
    regs->TZFRC.bit.OST = 1;
    EDIS;
    p->State.Running = 0U;
}

/**
 * @brief                    应用 State.Duty 并同步 Trip 停机状态。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     在主循环中调用，不会自动解除输出封锁。
 */
void EPWMDrive_BackgroundTask(EPWMDriveController *p)
{
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    if ((regs == 0) || (p->State.Initialized == 0U))
    {
        return;
    }
    // 发现运行中 Trip 后清除软件使能标志，保留停机状态。
    if ((p->State.Running != 0U) && (regs->TZFLG.bit.OST != 0U))
    {
        EPWMDrive_Disable(p);
        return;
    }
    EPWMDrive_ApplyDuty(p, p->State.Duty);                      // 只读取调试给定，避免轮询回写覆盖调试器刚提交的新值。
}

/**
 * @brief                    设置该功率级的在线占空比。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败，保留原输出和给定。
 * @note                     须满足 0 < duty < 1，且取整后的比较值位于周期内部。
 * @note                     更新硬件和在线给定，不覆盖 Config.Duty，也不解除输出封锁。
 */
Uint16 EPWMDrive_SetDuty(EPWMDriveController *p, float duty)
{
    // 先校验并提交比较值，无效输入不会覆盖最近一次有效给定。
    if (EPWMDrive_ApplyDuty(p, duty) == 0U)
    {
        return 0U;
    }
    p->State.Duty = duty;                                       // 保存在线给定供前台使用；Config.Duty 仍保留为下次初始化的初值。
    return 1U;
}

/**
 * @brief                    设置 Boost 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败。
 * @note                     保留按通道调用的接口，内部使用同一份句柄和 EPWMDrive_SetDuty 流程。
 */
Uint16 EPWM1_SetDuty(float duty)
{
    // 自动取得 Boost 句柄，调用方不必自行传入对象。
    return EPWMDrive_SetDuty(GetEPWM1DriveHandle(), duty);
}

/**
 * @brief                    设置 LLC 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败。
 * @note                     内部调用 EPWMDrive_SetDuty，返回值含义相同。
 */
Uint16 EPWM2_SetDuty(float duty)
{
    // 使用同一套校验和更新流程，只作用于 LLC 通道。
    return EPWMDrive_SetDuty(GetEPWM2DriveHandle(), duty);
}

/**
 * @brief                    提交比较值并更新 PWM 结果。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：提交成功；0：句柄、初始化状态或给定无效。
 * @note                     不回写 State.Duty。
 */
static Uint16 EPWMDrive_ApplyDuty(EPWMDriveController *p, float duty)
{
    Uint16 compare;
    volatile struct EPWM_REGS *regs = EPWMDrive_GetRegs(p);

    // 使用已生效的周期；仅修改 Config 不会在这里改变当前频率。
    if ((regs == 0) || (p->State.Initialized == 0U) ||
        (DutyToCompare(duty, p->PWM.TBPRD, &compare) == 0U))
    {
        return 0U;
    }
    // 给定落在同一计数档位时不重复写寄存器。
    if (compare != p->PWM.Compare)
    {
        regs->CMPA.half.CMPA = compare;                         // 写入比较影子寄存器，在底层设定的零点或周期点装载生效。
        regs->CMPB = compare;
        p->PWM.Compare = compare;
        p->PWM.Duty = (float)compare / (float)p->PWM.TBPRD;
    }
    return 1U;
}

/**
 * @brief                    将占空比换算为比较计数。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @param[in] tbprd          增减计数模式的周期计数。
 * @param[out] compare       换算后的比较计数，仅在成功时写入。
 * @return                   1：换算成功；0：给定无效，输出参数保持不变。
 * @note                     成功时写入 *compare；失败时不修改输出参数。
 */
static Uint16 DutyToCompare(float duty, Uint16 tbprd, Uint16 *compare)
{
    Uint16 value;

    // 不以普通比较事件处理 0%/100%，非法给定保留最近一次有效输出。
    if (!(duty > 0.0f && duty < 1.0f) || tbprd < 2U)
    {
        return 0U;
    }
    value = (Uint16)((float)tbprd * duty + 0.5f);               // 先四舍五入，再确认比较计数仍位于周期内部。
    if (value == 0U || value >= tbprd)
    {
        return 0U;
    }
    *compare = value;                                           // 仅在全部检查通过后交付换算结果。
    return 1U;
}
