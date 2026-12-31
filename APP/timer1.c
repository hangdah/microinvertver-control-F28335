/**
 * @file    timer1.c
 * @brief   CPU Timer1 初始化与 5 ms 整机状态机调度中断入口。
 * @author  dah
 */

#include "timer1.h"
#include "power_state.h"
#include "dcdc_control.h"

static volatile Uint16 timer1_bg_tick = 0U;         // 5 ms 后台任务节拍标志，由中断置位、主循环消费。

// 初始化 CPU Timer1，等待应用层统一启动。
void Timer1_Init(float Freq, float Period)          // Freq: CPU 时钟频率，单位是 MHz; Period: 定时器周期，单位是 μs
{
    EALLOW;                                         // 允许访问受保护寄存器
    SysCtrlRegs.PCLKCR3.bit.CPUTIMER1ENCLK = 1;     // 使能CPU Timer1外设时钟
    EDIS;                                           // 禁止访问受保护寄存器

    EALLOW;                                         // 允许访问受保护寄存器
    PieVectTable.XINT13 = &PowerApp_Timer1_IRQn;    // 直接使用 CPU INT13，不经过 PIE 分组。
    EDIS;                                           // 禁止访问受保护寄存器

    CpuTimer1.RegsAddr = &CpuTimer1Regs;            // 关联Timer1硬件寄存器
    CpuTimer1Regs.PRD.all = 0xFFFFFFFF;             // 设置周期寄存器初始值
    CpuTimer1Regs.TPR.all = 0;                      // 清零低位预分频寄存器
    CpuTimer1Regs.TPRH.all = 0;                     // 清零高位预分频寄存器
    CpuTimer1Regs.TCR.bit.TSS = 1;                  // 初始化期间停止Timer1
    CpuTimer1Regs.TCR.bit.TRB = 1;                  // 重新装载Timer1计数器
    CpuTimer1.InterruptCount = 0;                   // 清零软件中断计数值

    ConfigCpuTimer(&CpuTimer1, Freq, Period);       // 配置Timer1的计数周期
    CpuTimer1Regs.TCR.bit.TSS = 1;                  // 配置完成后仍保持停止状态
    timer1_bg_tick = 0U;                            // 清零后台任务节拍标志

    IER |= M_INT13;                                 // 使能CPU INT13中断
}

void Timer1_Start(void)
{
    CpuTimer1Regs.TCR.bit.TSS = 1;                  // 启动前先停止Timer1
    CpuTimer1Regs.TCR.bit.TIF = 1;                  // 清除可能残留的Timer1中断标志
    timer1_bg_tick = 0U;                            // 启动前清除旧的后台节拍标志
    CpuTimer1Regs.TCR.bit.TRB = 1;                  // 重新装载周期值并从头开始计数
    CpuTimer1Regs.TCR.bit.TSS = 0;                  // 启动Timer1计数
}
void Timer1_Freeze(void)
{
    CpuTimer1Regs.TCR.bit.TSS = 1;                  // 停止并冻结Timer1计数器
}

/**
 * @brief 消费一次由 Timer1 中断置位的 5 ms 后台节拍标志。
 * @return 1 表示已到达新的 5 ms 节拍并完成清零，0 表示尚未到达。
 */
Uint16 Timer1_ConsumeTick(void)
{
    if (timer1_bg_tick == 0U)
    {
        return 0U;
    }
    timer1_bg_tick = 0U;
    return 1U;
}

/**
 * @brief 每 5 ms 调度整机状态机与 V_400 慢速修正外外环，最后清除中断标志。
 * @return 无。
 */
#pragma CODE_SECTION(PowerApp_Timer1_IRQn, ".TI.ramfunc")
interrupt void PowerApp_Timer1_IRQn(void)
{
    // 1. 系统状态机
    Microinverter_StateM(GetMicroinverterStateMHandle());

    // 2. 慢速控制环计算：V_400 整周期均值就绪且外外环使能时微调 V_75 参考并钳位在安全窗口内。
    DCDCControl_SlowCalculate(GetDCDCControlHandle());

    // 3. MPPT 算法

    // 4. 其他周期性任务：向后台主循环通知 5 ms 节拍（按键扫描与状态灯刷新在后台执行，不占用高频中断）。
    timer1_bg_tick = 1U;

    // 5. 清除 Timer1 中断标志，CPU INT13 无需应答 PIE。
    CpuTimer1Regs.TCR.bit.TIF = 1;
}
