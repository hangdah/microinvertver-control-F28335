/**
 * @file    epwm.c
 * @brief   底层 ePWM1～ePWM6 外设寄存器初始化、时基控制与 ADC 触发配置。
 * @author  dah
 */

#include "epwm.h"
#include "exit.h"
#include "led.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#pragma CODE_SECTION(EPwm1A_SetCompare, ".TI.ramfunc")

void EPwm1A_SetCompare(Uint16 val)
{
    EPwm1Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm1B_SetCompare(Uint16 val)
{
    EPwm1Regs.CMPB = val;  //设置占空比
}
void EPwm2A_SetCompare(Uint16 val)
{
    EPwm2Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm2B_SetCompare(Uint16 val)
{
    EPwm2Regs.CMPB = val;  //设置占空比
}
void EPwm3A_SetCompare(Uint16 val)
{
    EPwm3Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm3B_SetCompare(Uint16 val)
{
    EPwm3Regs.CMPB = val;  //设置占空比
}
void EPwm4A_SetCompare(Uint16 val)
{
    EPwm4Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm4B_SetCompare(Uint16 val)
{
    EPwm4Regs.CMPB = val;  //设置占空比
}
void EPwm5A_SetCompare(Uint16 val)
{
    EPwm5Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm5B_SetCompare(Uint16 val)
{
    EPwm5Regs.CMPB = val;  //设置占空比
}
void EPwm6A_SetCompare(Uint16 val)
{
    EPwm6Regs.CMPA.half.CMPA = val;  //设置占空比
}
void EPwm6B_SetCompare(Uint16 val)
{
    EPwm6Regs.CMPB = val;  //设置占空比
}



void EPWM1_Init(Uint16 tbprd){

    EALLOW;
    //初始化时基模块
    //SETUP SYNC
    // 接收软件同步脉冲并向 ePWM2、ePWM4 分发；不改变 Boost 计数器。
    EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    //ALLOW EACH TIMER TO BESYNC'ED
    EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm1Regs.TBPHS.half.TBPHS = 0;
    EPwm1Regs.TBCTR = 0x0000;
    EPwm1Regs.TBPRD = tbprd;
    EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    //初始化比较模块，CC
    //setup shadow register load on zero
    EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;     //影子装载模式
    EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;     //影子装载
    EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;   // 统一在 CTR = 0 装载影子寄存器
    EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;   // 统一在 CTR = 0 装载影子寄存器

    //初始化动作模块，AQ
    //set actions
    EPwm1Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;

    EPwm1Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm1Regs.AQCTLB.bit.CBD = AQ_SET;
    EPwm1Regs.AQSFRC.bit.RLDCSF = 0;                // AQ 软件强制在 CTR = 0 装载，与 CMPA/CMPB 装载点一致
    EPwm1Regs.AQCSFRC.all = 0;                      // 清除历史软件强制状态

    //初始化死区模块，DB
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;      //对epwmA还是epwmB有效
    EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;           //db输出极性选择，其他值可能会出现极性反转
    EPwm1Regs.DBCTL.bit.IN_MODE = DBA_ALL;      //
    //初始化斩波模块，PC

    //错误联防模块，TZ
    EPwm1Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;          // TZ1 will be one shot signal for EPWM1
    EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO;          // 错误事件发生时，强制ePWM1A低状态
    EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO;          // 错误事件发生时，强制ePWM1B低状态
    EPwm1Regs.TZEINT.all = 0;                       // 中断均不使能；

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
 * @brief 配置 ePWM3 周期峰值事件触发 ADC SEQ2，须在时基冻结且 ADC 就绪后调用。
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

    // Time base: match the EPWM1 counting and synchronization settings.
    // 转发来自 ePWM1 的同步脉冲至 ePWM3；不改变 LLC 计数器。
    EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm2Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm2Regs.TBPHS.half.TBPHS = 0;
    EPwm2Regs.TBCTR = 0x0000;
    EPwm2Regs.TBPRD = tbprd;
    EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // Compare: load shadow values at both zero and period.
    EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;
    EPwm2Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;

    // 上数和下数各占半个周期，周期计数为奇数时死区前占空比仍为 50%。
    EPwm2Regs.AQCTLA.all = 0U;               // 清除原动作，比较事件不参与调制。
    EPwm2Regs.AQCTLA.bit.ZRO = AQ_SET;       // 零点置高，上数期间保持高电平。
    EPwm2Regs.AQCTLA.bit.PRD = AQ_CLEAR;     // 峰值置低，下数期间保持低电平。
    EPwm2Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm2Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm2Regs.AQCTLB.bit.CBD = AQ_SET;

    // Dead band: complementary outputs from A; configure DBRED/DBFED separately.
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm2Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip zone: force both outputs low on a one-shot TZ1 event.
    EPwm2Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm2Regs.TZEINT.all = 0;

    // 先锁存单次关断，再将 GPIO 交给 ePWM，避免初始化期间引脚发波。
    EPwm2Regs.TZFRC.bit.OST = 1;
    EDIS;
    InitEPwm2Gpio();
}

void EPWM3_Init(Uint16 tbprd)
{
    InitEPwm3Gpio();

    EALLOW;

    // Inverter master: generate a synchronization pulse at counter zero.
    EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;
    EPwm3Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm3Regs.TBPHS.half.TBPHS = 0;
    EPwm3Regs.TBCTR = 0x0000;
    EPwm3Regs.TBPRD = tbprd;
    EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm3Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm3Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm3Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // Compare: load shadow values at counter zero.
    EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm3Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // Action qualifier: match the EPWM1 output actions.
    EPwm3Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm3Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm3Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm3Regs.AQCTLB.bit.CBD = AQ_SET;

    // Dead band: complementary outputs from A; configure DBRED/DBFED separately.
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm3Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm3Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip zone: force both outputs low on a one-shot TZ1 event.
    EPwm3Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm3Regs.TZCLR.all = 0xffff;
    EPwm3Regs.TZEINT.all = 0;

    // ADC triggers: SOCA at zero and SOCB at period, as in EPWM1.
    // EPwm3Regs.ETSEL.bit.SOCAEN = 1;
    // EPwm3Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
    // EPwm3Regs.ETPS.bit.SOCAPRD = ET_1ST;
    // EPwm3Regs.ETSEL.bit.SOCBEN = 1;
    // EPwm3Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
    // EPwm3Regs.ETPS.bit.SOCBPRD = ET_1ST;

    // Keep power outputs disabled until this module is explicitly enabled.
    EPwm3Regs.TZFRC.bit.OST = 1;

    EDIS;
}

void EPWM4_Init(Uint16 tbprd)
{
    InitEPwm4Gpio();

    EALLOW;

    // Inverter slave: receive and pass through the EPWM3 synchronization pulse.
    EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm4Regs.TBCTL.bit.PHSEN = TB_ENABLE;
    EPwm4Regs.TBCTR = 0x0000;
    EPwm4Regs.TBPRD = tbprd;
    EPwm4Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm4Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // 默认同相；逆变器初始化根据句柄中的调制模式重新配置相位。
    EPwm4Regs.TBPHS.half.TBPHS = 0;
    EPwm4Regs.TBCTL.bit.PHSDIR = TB_UP;

    // Compare: load shadow values at counter zero.
    EPwm4Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm4Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm4Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm4Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // Action qualifier: match the EPWM1 output actions.
    EPwm4Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm4Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm4Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm4Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm4Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm4Regs.AQCTLB.bit.CBD = AQ_SET;

    // Dead band: complementary outputs from A; configure DBRED/DBFED separately.
    EPwm4Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm4Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm4Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip zone: force both outputs low on a one-shot TZ1 event.
    EPwm4Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm4Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm4Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm4Regs.TZCLR.all = 0xffff;
    EPwm4Regs.TZEINT.all = 0;

    // ADC triggers: SOCA at zero and SOCB at period, as in EPWM1.
    // EPwm4Regs.ETSEL.bit.SOCAEN = 1;
    // EPwm4Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
    // EPwm4Regs.ETPS.bit.SOCAPRD = ET_1ST;
    // EPwm4Regs.ETSEL.bit.SOCBEN = 1;
    // EPwm4Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
    // EPwm4Regs.ETPS.bit.SOCBPRD = ET_1ST;

    // Keep power outputs disabled until this module is explicitly enabled.
    EPwm4Regs.TZFRC.bit.OST = 1;

    EDIS;
}

void EPWM5_Init(Uint16 tbprd)
{
    InitEPwm5Gpio();

    EALLOW;

    // Time base: match the EPWM1 counting and synchronization settings.
    EPwm5Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
    EPwm5Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm5Regs.TBPHS.half.TBPHS = 0;
    EPwm5Regs.TBCTR = 0x0000;
    EPwm5Regs.TBPRD = tbprd;
    EPwm5Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm5Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm5Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm5Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // Compare: load shadow values at both zero and period.
    EPwm5Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm5Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm5Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;
    EPwm5Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;

    // Action qualifier: match the EPWM1 output actions.
    EPwm5Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm5Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm5Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm5Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm5Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm5Regs.AQCTLB.bit.CBD = AQ_SET;

    // Dead band: complementary outputs from A; configure DBRED/DBFED separately.
    EPwm5Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm5Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm5Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip zone: force both outputs low on a one-shot TZ1 event.
    EPwm5Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm5Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm5Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm5Regs.TZCLR.all = 0xffff;
    EPwm5Regs.TZEINT.all = 0;

    // ADC triggers: SOCA at zero and SOCB at period, as in EPWM1.
    // EPwm5Regs.ETSEL.bit.SOCAEN = 1;
    // EPwm5Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
    // EPwm5Regs.ETPS.bit.SOCAPRD = ET_1ST;
    // EPwm5Regs.ETSEL.bit.SOCBEN = 1;
    // EPwm5Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
    // EPwm5Regs.ETPS.bit.SOCBPRD = ET_1ST;

    // Keep power outputs disabled until this module is explicitly enabled.
    EPwm5Regs.TZFRC.bit.OST = 1;

    EDIS;
}

void EPWM6_Init(Uint16 tbprd)
{
    InitEPwm6Gpio();

    EALLOW;

    // Time base: match the EPWM1 counting and synchronization settings.
    EPwm6Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
    EPwm6Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm6Regs.TBPHS.half.TBPHS = 0;
    EPwm6Regs.TBCTR = 0x0000;
    EPwm6Regs.TBPRD = tbprd;
    EPwm6Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm6Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm6Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm6Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // Compare: load shadow values at both zero and period.
    EPwm6Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm6Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm6Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;
    EPwm6Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;

    // Action qualifier: match the EPWM1 output actions.
    EPwm6Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm6Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm6Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm6Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm6Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm6Regs.AQCTLB.bit.CBD = AQ_SET;

    // Dead band: complementary outputs from A; configure DBRED/DBFED separately.
    EPwm6Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm6Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm6Regs.DBCTL.bit.IN_MODE = DBA_ALL;

    // Trip zone: force both outputs low on a one-shot TZ1 event.
    EPwm6Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm6Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm6Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm6Regs.TZCLR.all = 0xffff;
    EPwm6Regs.TZEINT.all = 0;

    // ADC triggers: SOCA at zero and SOCB at period, as in EPWM1.
    // EPwm6Regs.ETSEL.bit.SOCAEN = 1;
    // EPwm6Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
    // EPwm6Regs.ETPS.bit.SOCAPRD = ET_1ST;
    // EPwm6Regs.ETSEL.bit.SOCBEN = 1;
    // EPwm6Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
    // EPwm6Regs.ETPS.bit.SOCBPRD = ET_1ST;

    // Keep power outputs disabled until this module is explicitly enabled.
    EPwm6Regs.TZFRC.bit.OST = 1;

    EDIS;
}

void EPWM_TimeBase_Freeze(void)
{
    EALLOW;                                                // 允许访问受保护寄存器
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;                // 冻结所有ePWM模块的时基计数器
    EDIS;                                                  // 禁止访问受保护寄存器
}

// 仅在所有模块初始化并启动时基后调用一次，不在 PWM ISR 中周期调用。
void EPWM_SoftwareSync(void)
{
    EALLOW;
    EPwm1Regs.TBCTL.bit.SWFSYNC = 1;
    EDIS;
}

void EPWM_TimeBase_Start(void)
{
    EALLOW;                                                // 允许访问受保护寄存器
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;                // 解除冻结，使所有ePWM时基计数器开始工作
    EDIS;                                                  // 禁止访问受保护寄存器
}


