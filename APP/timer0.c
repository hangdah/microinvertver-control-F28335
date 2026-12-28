/**
 * @file    timer0.c
 * @brief   CPU Timer0 初始化与保留中断服务函数（当前主流程未启用）。
 * @author  dah
 */

#include "timer0.h"

// Timer0_Init 函数保持不变
void Timer0_Init(float Freq, float Period)
{
    EALLOW;
    SysCtrlRegs.PCLKCR3.bit.CPUTIMER0ENCLK = 1; // CPU Timer 0
    EDIS;

    EALLOW;
    PieVectTable.TINT0 = &Timer0_IRQn;
    EDIS;

    // CPU Timer 0
    CpuTimer0.RegsAddr = &CpuTimer0Regs;
    CpuTimer0Regs.PRD.all  = 0xFFFFFFFF;
    CpuTimer0Regs.TPR.all  = 0;
    CpuTimer0Regs.TPRH.all = 0;
    CpuTimer0Regs.TCR.bit.TSS = 1;
    CpuTimer0Regs.TCR.bit.TRB = 1;
    CpuTimer0.InterruptCount = 0;

    ConfigCpuTimer(&CpuTimer0, Freq, Period);
    CpuTimer0Regs.TCR.bit.TSS=0;

    IER |= M_INT1;
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;

    EINT;
    ERTM;
}

interrupt void Timer0_IRQn(void)
{
    // 预留 Timer0 中断入口，当前主流程未启用。
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
