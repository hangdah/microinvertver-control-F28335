/**
 * @file    epwm.c
 * @brief   底层 ePWM1/ePWM2 外设寄存器初始化、时基冻结与 ePWM1/ePWM3 ADC 触发配置。
 * @author  dah
 */

#include "epwm.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

/**
 * @brief 初始化 Boost 的 ePWM1 时基、零点阴影比较、互补死区与 Trip-Zone 单次封锁。
 * @param[in] tbprd 增减计数模式的周期计数。
 * @return 无。
 */
void EPWM1_Init(Uint16 tbprd)
{
    EALLOW;
    // 初始化时基模块：接收软件同步脉冲并向 ePWM2、ePWM4 分发；不改变 Boost 计数器。
    EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm1Regs.TBPHS.half.TBPHS = 0;
    EPwm1Regs.TBCTR = 0x0000;
    EPwm1Regs.TBPRD = tbprd;
    EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // 初始化比较模块（CC）：统一在 CTR = 0 装载影子寄存器。
    EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // 初始化动作模块（AQ）：向上比较清零、向下比较置位，软件强制同步在零点装载。
    EPwm1Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;

    EPwm1Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm1Regs.AQCTLB.bit.CBD = AQ_SET;
    EPwm1Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm1Regs.AQCSFRC.all = 0;

    // 初始化死区模块（DB）：高有效互补输出，死区时间由驱动层写入 DBRED/DBFED。
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm1Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // 错误联防模块（TZ）：保留 TZ1 单次触发，故障时强制 ePWM1A/B 为低电平。
    EPwm1Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm1Regs.TZEINT.all = 0;

    // 先锁存单次关断，再将 GPIO 交给 ePWM，避免初始化期间引脚发波。
    EPwm1Regs.TZFRC.bit.OST = 1;
    EDIS;
    InitEPwm1Gpio();
}

/**
 * @brief 配置 ePWM1 零点每 3 周期触发一次 ADC SEQ1（150 kHz / 3 = 50 kHz），须在时基冻结且 ADC 就绪后调用。
 * @return 无。
 */
void EPWM1_ADCTrigger_Init(void)
{
    EALLOW;
    EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;              // 增减计数零点（波谷）触发，采样 Boost 平均电感电流。
    EPwm1Regs.ETPS.bit.SOCAPRD = ET_3RD;                    // 每 3 次零点事件产生一次 SOCA（150 kHz / 3 = 50 kHz，20 us）。
    EPwm1Regs.ETCLR.bit.SOCA = 1;                           // 清除旧 SOCA 标志。
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;                         // 使能 ePWM1 SOCA 触发 ADC SEQ1。
    EDIS;
}

/**
 * @brief 配置 ePWM3 周期峰值事件触发 ADC SEQ2（50 kHz），须在时基冻结且 ADC 就绪后调用。
 * @return 无。
 */
void EPWM3_ADCTrigger_Init(void)
{
    EALLOW;
    EPwm3Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;               // 增减计数峰值（中点）触发，避开零点查表中断并减小控制延迟。
    EPwm3Regs.ETPS.bit.SOCBPRD = ET_1ST;                    // 每次峰值事件均产生一次 SOCB 脉冲（50 kHz）。
    EPwm3Regs.ETCLR.bit.SOCB = 1;                           // 清除旧 SOCB 标志。
    EPwm3Regs.ETSEL.bit.SOCBEN = 1;                         // 使能 ePWM3 SOCB 触发 ADC SEQ2。
    EDIS;
}

/**
 * @brief 初始化 LLC 的 ePWM2 时基、固定 50% 调制、互补死区和输出封锁。
 * @param[in] tbprd 增减计数模式的初始周期计数。
 * @return 无。
 */
void EPWM2_Init(Uint16 tbprd)
{
    EALLOW;
    // 时基：转发来自 ePWM1 的同步脉冲至 ePWM3，不改变 LLC 计数器。
    EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm2Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm2Regs.TBPHS.half.TBPHS = 0;
    EPwm2Regs.TBCTR = 0x0000;
    EPwm2Regs.TBPRD = tbprd;
    EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // 比较模块：零点与周期点均装载影子值。
    EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;
    EPwm2Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;

    // 上数和下数各占半个周期，周期计数为奇数时死区前占空比仍为 50%。
    EPwm2Regs.AQCTLA.all = 0U;                              // 清除原动作，比较事件不参与调制。
    EPwm2Regs.AQCTLA.bit.ZRO = AQ_SET;                      // 零点置高，上数期间保持高电平。
    EPwm2Regs.AQCTLA.bit.PRD = AQ_CLEAR;                    // 峰值置低，下数期间保持低电平。
    EPwm2Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm2Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm2Regs.AQCTLB.bit.CBD = AQ_SET;

    // 死区：高有效互补输出，死区计数由驱动层装载。
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm2Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip-Zone：保留 TZ1 单次触发，故障时强制 A/B 为低电平。
    EPwm2Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm2Regs.TZEINT.all = 0;

    // 先锁存单次关断，再将 GPIO 交给 ePWM，避免初始化期间引脚发波。
    EPwm2Regs.TZFRC.bit.OST = 1;
    EDIS;
    InitEPwm2Gpio();
}

/**
 * @brief 冻结所有 ePWM 模块的全局时基计数器，供初始化配置期间使用。
 * @return 无。
 */
void EPWM_TimeBase_Freeze(void)
{
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    EDIS;
}
