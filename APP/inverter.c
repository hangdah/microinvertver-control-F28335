/*
 * inverter.c
 * ePWM3/ePWM4 开环逆变器：配置换算、正弦表、启动管理及中断更新。
 */

#include "inverter.h"
#include "DSP2833x_Examples.h"
#include <math.h>

// AQ 寄存器编码属于硬件常量，不作为用户调参项。
#define INVERTER_AQ_FORCE_LOW  1U
#define INVERTER_AQ_FORCE_HIGH 2U

// 默认参数在程序装载时建立；重新初始化使用当前 Config，不恢复默认值。
static InverterController inverter_controller =
{
     // InverterConfig Config
    {
        150000000.0f,                                           // CPU 时钟，Hz
        50000.0f,                                               // 载波及查表更新频率，Hz
        50.0f,                                                  // 正弦频率，Hz
        0.78f,                                                  // 调制度
        0.3f,                                                   // ePWM3 死区，us
        0.3f,                                                   // ePWM4 死区，us
        100.0f,                                                 // 启动等待，ms
        0.95f,                                                  // 普通单极性调制限幅
        0.05f,                                                  // 倍频占空比下限
        0.95f,                                                  // 倍频占空比上限
        INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ
    },
    {0},    // InverterPwmValues PWM：计算结果和生效参数
    {0},    // InverterRunState State：启动计数、查表索引和运行标志
    {0}     // SineTable[INVERTER_SINE_TABLE_POINTS] SineTable：初始化时生成完整正弦表
};

// 两路固定硬件仅绑定一个当前句柄，ISR 与前台始终使用同一个对象。
static InverterController *inverter_handle = &inverter_controller;

static Uint16 Inverter_PWMValues_Init(InverterController *p);
static void Inverter_EPWM3_Init(InverterController *p);
static void Inverter_EPWM4_Init(InverterController *p);
static void Inverter_GenerateSineTable(InverterController *p);
static void Inverter_UpdatePWM(InverterController *p, float modulationValue);

// 中断及关键调用放入 RAM 运行，Flash 构建由系统入口完成函数搬运。
#pragma CODE_SECTION(Inverter_EPWM3_ISR, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_Disable, ".TI.ramfunc")
#pragma CODE_SECTION(Inverter_UpdatePWM, ".TI.ramfunc")

/**
 * @brief                    获取当前绑定的逆变器句柄。
 * @return                   当前绑定的逆变器句柄。
 * @note                     不执行初始化或动态内存分配；默认对象具有静态存储期。
 */
InverterController *GetInverterHandle(void)
{
    return inverter_handle;                                     // 返回同一对象地址，供配置、前台和 ISR 共享。
}

/**
 * @brief                    根据 Config 初始化逆变器 PWM 和正弦表，禁用更新中断。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   1：初始化成功；0：句柄或配置无效。
 * @note                     调用前须关闭中断并冻结时基；使用当前 Config，不恢复默认值。
 * @note                     空句柄返回 0；自建句柄须在初始化及中断运行期间始终有效。
 * @note                     成功后仍封锁输出，禁止自动启动。
 */
Uint16 Inverter_Init(InverterController *p)
{
    // 空句柄直接返回失败，不执行初始化。
    if (p == 0)
    {
        return 0U;
    }

    inverter_handle = p;                                        // 调用方已冻结时基并关闭中断，先封锁输出再应用新配置。
    Inverter_Disable(p);
    p->State.Initialized = 0U;                                  // 清除旧成功标志和查表状态，配置无效时不允许继续自动启动。
    p->State.StartupTicks = 0U;
    p->State.Index = 0U;
    // 在 if 中实际执行换算函数；返回 0 就结束本次初始化。
    if (Inverter_PWMValues_Init(p) == 0U)
    {
        return 0U;
    }

    Inverter_GenerateSineTable(p);                              // 准备正弦表，再按主模块、从模块顺序配置硬件。
    Inverter_EPWM3_Init(p);
    Inverter_EPWM4_Init(p);
    Inverter_Disable(p);                                        // 保持输出封锁，提交各模式的初始比较值。

    if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
    {
        Inverter_UpdatePWM(p, 0.0f);
    }
    else
    {
        Inverter_UpdatePWM(p, 0.5f);
    }

    p->State.Initialized = 1U;                                  // 初始化完成，保留原查表逻辑但不启动。
    p->State.AutoStart = 0U;
    return 1U;
}

/**
 * @brief                    校验 Config 并换算逆变器 PWM 参数。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   1：换算成功；0：配置无效。
 * @note                     仅初始化时换算，不写硬件；ISR 使用已生效参数，保持模式与载波相位一致。
 */
static Uint16 Inverter_PWMValues_Init(InverterController *p)
{
    float period;
    float deadTime3;
    float deadTime4;
    float startupTicks;
    InverterConfig *config = &p->Config;                        // config 是 Config 的地址，不是另一份配置副本。

    // 检查频率、调制度、限幅、死区和等待时间，避免无效值参与计算。
    if (!(config->CPUFrequencyHz > 0.0f && config->CPUFrequencyHz <= 150000000.0f) ||
        !(config->PWMFrequencyHz > 0.0f && config->PWMFrequencyHz <= config->CPUFrequencyHz / 4.0f) ||
        !(config->SineFrequencyHz > 0.0f && config->SineFrequencyHz <= config->PWMFrequencyHz) ||
        !(config->ModulationMax > 0.0f && config->ModulationMax < 1.0f) ||
        !(config->ModulationIndex >= 0.0f && config->ModulationIndex <= config->ModulationMax) ||
        !(config->DutyMin > 0.0f && config->DutyMin < config->DutyMax && config->DutyMax < 1.0f) ||
        !(config->EPWM3DeadTimeUs >= 0.0f && config->EPWM4DeadTimeUs >= 0.0f) ||
        !(config->StartupDelayMs >= 0.0f))
    {
        return 0U;
    }
    // 仅接受已实现的两种模式，防止表值格式与载波配置不匹配。
    if ((config->ModulationMode != INVERTER_MODULATION_UNIPOLAR) &&
        (config->ModulationMode != INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ))
    {
        return 0U;
    }
    // 固定每次中断前进一步，不隐式改变查表长度或基波频率。
    if (fabs(config->PWMFrequencyHz - config->SineFrequencyHz *
             (float)INVERTER_SINE_TABLE_POINTS) > 0.01f)
    {
        return 0U;
    }

    // 不分频、增减计数模式：TBPRD = CPU频率 / (2 × PWM频率)。
    period = config->CPUFrequencyHz / (2.0f * config->PWMFrequencyHz);
    // 将两路死区从 us 换算成 TBCLK 计数，并检查硬件计数范围。
    deadTime3 = config->EPWM3DeadTimeUs * (config->CPUFrequencyHz / 1000000.0f);
    deadTime4 = config->EPWM4DeadTimeUs * (config->CPUFrequencyHz / 1000000.0f);
    if (!(period >= 2.0f && period < 65535.0f) ||
        !(deadTime3 <= 1023.0f && deadTime4 <= 1023.0f))
    {
        return 0U;
    }

    p->PWM.TBPRD = (Uint16)(period + 0.5f);                     // 周期四舍五入，同时为普通单极性使用的 TBPRD+1 保留表示空间。
    if (p->PWM.TBPRD == 65535U)
    {
        return 0U;
    }
    // 使用取整后的周期计算实际载波、正弦频率，便于调试观察。
    p->PWM.FrequencyHz = config->CPUFrequencyHz / (2.0f * (float)p->PWM.TBPRD);
    p->PWM.SineFrequencyHz = p->PWM.FrequencyHz / (float)INVERTER_SINE_TABLE_POINTS;
    // 等待时间换算成中断次数；默认 100 ms、50 kHz 对应 5000 次。
    startupTicks = config->StartupDelayMs * p->PWM.FrequencyHz / 1000.0f;
    if (!(startupTicks <= 65535.0f))
    {
        return 0U;
    }
    p->PWM.EPWM3DeadTime = (Uint16)(deadTime3 + 0.5f);          // 保存计数、模式和限幅，运行中 ISR 使用这份已生效参数。
    p->PWM.EPWM4DeadTime = (Uint16)(deadTime4 + 0.5f);
    p->PWM.StartupDelayTicks = (Uint16)(startupTicks + 0.5f);
    p->PWM.ModulationMode = config->ModulationMode;
    p->PWM.ModulationMax = config->ModulationMax;
    p->PWM.DutyMin = config->DutyMin;
    p->PWM.DutyMax = config->DutyMax;
    return 1U;
}

/**
 * @brief                    配置逆变主模块 ePWM3，关闭查表更新中断。
 * @param[in] p              逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留载波时基及同步配置，不注册 ePWM3 中断。
 */
static void Inverter_EPWM3_Init(InverterController *p)
{
    EALLOW;

    // 时基：ePWM3 经 ePWM2 接收一次性同步脉冲，不产生周期同步信号。
    EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
    EPwm3Regs.TBCTL.bit.PHSEN = TB_ENABLE;
    EPwm3Regs.TBPHS.half.TBPHS = 0;
    EPwm3Regs.TBCTL.bit.PHSDIR = TB_UP;
    EPwm3Regs.TBCTR = 0x0000;
    EPwm3Regs.TBPRD = p->PWM.TBPRD;
    EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm3Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm3Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm3Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // 比较：A/B 均使用影子寄存器，在计数器零点装载。
    EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm3Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // 动作限定：向上比较时清零，向下比较时置位，零点不动作。
    EPwm3Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm3Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm3Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm3Regs.AQCTLB.bit.CBD = AQ_SET;

    // 死区：以 A 为输入生成高有效互补输出，双沿死区取自句柄。
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm3Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm3Regs.DBCTL.bit.IN_MODE = DBA_ALL;
    EPwm3Regs.DBRED = p->PWM.EPWM3DeadTime;                     // 装载死区；AQ 软件强制命令在零点装载，与比较值更新时刻配套。
    EPwm3Regs.DBFED = p->PWM.EPWM3DeadTime;
    EPwm3Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm3Regs.AQCSFRC.all = 0;

    // Trip-Zone：保留 TZ1 单次触发，故障时 A/B 均强制为低电平。
    EPwm3Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm3Regs.TZEINT.all = 0;
    EPwm3Regs.TZFRC.bit.OST = 1;                               // 切换 GPIO 复用前锁存关断。

    EPwm3Regs.ETSEL.bit.SOCAEN = 0;                             // 只有 ePWM1 触发 ADC。
    EPwm3Regs.ETSEL.bit.SOCBEN = 0;
    EPwm3Regs.ETSEL.bit.INTEN = 0;
    EPwm3Regs.ETCLR.bit.INT = 1;
    PieCtrlRegs.PIEIER3.bit.INTx3 = 0;
    EDIS;
    InitEPwm3Gpio();                                            // 配置 ePWM3A/ePWM3B 对应的 GPIO 复用。
}

/**
 * @brief                    配置逆变从模块 ePWM4 的相位、死区和动作限定。
 * @param[in] p              逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     按一次性同步方案固定反相载波，调制模式仅决定表值和更新算法。
 */
static void Inverter_EPWM4_Init(InverterController *p)
{
    EALLOW;

    // 时基：ePWM4 直接接收 ePWM1 的一次性同步脉冲，不向后转发。
    EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
    EPwm4Regs.TBCTL.bit.PHSEN = TB_ENABLE;
    EPwm4Regs.TBCTR = 0x0000;
    EPwm4Regs.TBPRD = p->PWM.TBPRD;
    EPwm4Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm4Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    // 同步后从周期峰值向下计数，与 ePWM3 建立约 180° 载波相位差。
    EPwm4Regs.TBPHS.half.TBPHS = p->PWM.TBPRD;
    EPwm4Regs.TBCTL.bit.PHSDIR = TB_DOWN;
    // 比较：与主模块一致，A/B 影子寄存器均在本模块零点装载。
    EPwm4Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm4Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm4Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm4Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // 动作限定：向上比较时清零，向下比较时置位，零点不动作。
    EPwm4Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm4Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm4Regs.AQCTLA.bit.CAD = AQ_SET;
    EPwm4Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm4Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm4Regs.AQCTLB.bit.CBD = AQ_SET;

    // 死区：以 A 为输入生成高有效互补输出，双沿死区取自句柄。
    EPwm4Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm4Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;
    EPwm4Regs.DBCTL.bit.IN_MODE = DBA_ALL;
    EPwm4Regs.DBRED = p->PWM.EPWM4DeadTime;                     // 装载从模块死区并清旧 AQ 强制，避免重新初始化后残留固定电平。
    EPwm4Regs.DBFED = p->PWM.EPWM4DeadTime;
    EPwm4Regs.AQSFRC.bit.RLDCSF = 0;
    EPwm4Regs.AQCSFRC.all = 0;

    // Trip-Zone：保留 TZ1 单次触发，故障时 A/B 均强制为低电平。
    EPwm4Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;
    EPwm4Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm4Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm4Regs.TZEINT.all = 0;
    EPwm4Regs.TZFRC.bit.OST = 1;                               // 切换 GPIO 复用前锁存关断。

    EPwm4Regs.ETSEL.bit.SOCAEN = 0;                             // 从模块不触发 ADC 或更新中断。
    EPwm4Regs.ETSEL.bit.SOCBEN = 0;
    EPwm4Regs.ETSEL.bit.INTEN = 0;
    EDIS;
    InitEPwm4Gpio();                                            // 配置 ePWM4A/ePWM4B 对应的 GPIO 复用。
}

/**
 * @brief                    封锁 ePWM3/4 输出并取消自动启动。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     不停止时基或中断；p 为空时仍封锁硬件，仅跳过软件状态更新。
 */
void Inverter_Disable(InverterController *p)
{
    // 同时触发两路 OST，按底层 TZ 动作封锁整个逆变桥。
    EALLOW;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EPwm4Regs.TZFRC.bit.OST = 1;
    EDIS;
    // 取消本次自动启动，前台不会在主动停机后自行恢复输出。
    if (p != 0)
    {
        p->State.Running = 0U;
        p->State.AutoStart = 0U;
    }
}

/**
 * @brief                    等待启动计数满足条件后，从正弦表起点启动逆变器。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留原开环启动逻辑，当前主循环不调用。
 */
void Inverter_BackgroundTask(InverterController *p)
{
    // 只有句柄有效且初始化成功，才允许处理启动条件。
    if ((p == 0) || (p->State.Initialized == 0U))
    {
        return;
    }
    // 同步事件未全部到达时保持 Trip-Zone 封锁，前台继续等待，不阻塞 ISR。
    if ((EPwm2Regs.TBSTS.bit.SYNCI == 0U) ||
        (EPwm3Regs.TBSTS.bit.SYNCI == 0U) ||
        (EPwm4Regs.TBSTS.bit.SYNCI == 0U))
    {
        return;
    }
    // 读取 ISR 累计的计数，不用主循环执行次数计时。
    if ((p->State.AutoStart != 0U) &&
        (p->State.StartupTicks >= p->PWM.StartupDelayTicks))
    {
        DINT;                                                   // 短暂关闭中断，防止启动标志、查表索引和 Trip 清除过程被交叉访问。
        // 关中断后再次检查，避免 ISR 此前已取消启动却仍继续解封。
        if (p->State.AutoStart != 0U)
        {
            p->State.Index = 0U;                                // 从正弦表起点开始，只解除一次等待封锁；这不是幅值渐增软启动。
            p->State.AutoStart = 0U;
            EALLOW;
            EPwm3Regs.TZCLR.bit.OST = 1;
            EPwm4Regs.TZCLR.bit.OST = 1;
            EDIS;
            p->State.Running = 1U;
        }
        EINT;                                                   // 本函数由已启动应用的前台调用，操作完成后恢复中断响应。
    }
}

/**
 * @brief                    处理 ePWM3 零点中断：等待时计数，运行时逐点更新 PWM。
 * @return                   无。
 * @note                     默认 50 kHz，每 20 us 执行一次；主循环不应直接调用。
 */
interrupt void Inverter_EPWM3_ISR(void)
{
    InverterController *p = inverter_handle;                    // 中断使用初始化时绑定的句柄，不复制参数或正弦表。

    if (p->State.Initialized != 0U)
    {
        // 等待阶段只累计计数，不推进表索引，计数达到目标后停止递增。
        if ((p->State.AutoStart != 0U) &&
            (p->State.StartupTicks < p->PWM.StartupDelayTicks))
        {
            p->State.StartupTicks++;
        }
        // 只有 Running 为 1 才执行逐点更新，停机时保持当前表位置。
        if (p->State.Running != 0U)
        {
            // 任一路 OST 触发后封锁整个逆变桥，保留停机状态。
            if ((EPwm3Regs.TZFLG.bit.OST != 0U) || (EPwm4Regs.TZFLG.bit.OST != 0U))
            {
                Inverter_Disable(p);
            }
            else
            {
                // 表读完后回到起点，默认 1000 次更新完成一个 50 Hz 周期。
                if (p->State.Index >= INVERTER_SINE_TABLE_POINTS)
                {
                    p->State.Index = 0U;
                }
                // 先用当前表点更新比较值，再将索引移到下一点。
                Inverter_UpdatePWM(p, p->SineTable[p->State.Index]);
                p->State.Index++;
            }
        }
    }
    EPwm3Regs.ETCLR.bit.INT = 1;                                // 清事件标志并应答 PIE 分组，允许后续中断继续进入。
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

/**
 * @brief                    初始化整周期调制表。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     运行中修改 Config 不会自动重新生成正弦表。
 */
static void Inverter_GenerateSineTable(InverterController *p)
{
    Uint16 i;
    float rad;
    float value;

    // 在初始化阶段一次生成整张表，ISR 内不再实时计算 sin。
    for (i = 0U; i < INVERTER_SINE_TABLE_POINTS; i++)
    {
        // 索引均匀映射到 0～2π，再乘开环调制度。
        rad = 2.0f * 3.14159f * (float)i / (float)INVERTER_SINE_TABLE_POINTS;
        value = p->Config.ModulationIndex * (float)sin(rad);
        if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
        {
            p->SineTable[i] = value;                            // 普通单极性保留表值正负号，供更新函数区分两个半周。
        }
        else
        {
            p->SineTable[i] = 0.5f + 0.5f * value;              // 倍频表已经含有 0.5 偏置，更新比较值时不再重复添加。
        }
    }
}

/**
 * @brief                    将当前调制表点转换为两路比较值和桥臂电平。
 * @param[in] p              逆变器句柄，包含配置、生效参数和运行状态。
 * @param[in] modulationValue普通单极性为有符号调制量，倍频模式为含偏置的占空比。
 * @return                   无。
 * @note                     普通单极性输入有符号调制量；倍频模式输入已含偏置的占空比。
 */
static void Inverter_UpdatePWM(InverterController *p, float modulationValue)
{
    Uint16 compare;

    if (p->PWM.ModulationMode == INVERTER_MODULATION_UNIPOLAR)
    {
        // 普通单极性先按初始化时保存的正负调制限幅约束输入。
        if (modulationValue > p->PWM.ModulationMax)
        {
            modulationValue = p->PWM.ModulationMax;
        }
        else if (modulationValue < -p->PWM.ModulationMax)
        {
            modulationValue = -p->PWM.ModulationMax;
        }
        // ePWM3 作为调制桥臂，ePWM4 根据半周切换固定电平。
        if (modulationValue >= 0.0f)
        {
            // 正半周直接计算调制比较值，固定桥臂为高电平。
            compare = (Uint16)((float)p->PWM.TBPRD * modulationValue);
            EPwm3Regs.CMPA.half.CMPA = compare;
            EPwm4Regs.CMPA.half.CMPA = p->PWM.TBPRD + 1U;
            // 超周期比较值不产生事件，固定桥臂须显式设置电平。
            EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_HIGH;
        }
        else
        {
            // 负半周按 1+调制量计算，固定桥臂为低电平。
            compare = (Uint16)((float)p->PWM.TBPRD * (1.0f + modulationValue));
            EPwm3Regs.CMPA.half.CMPA = compare;
            EPwm4Regs.CMPA.half.CMPA = 0U;
            EPwm4Regs.AQCSFRC.bit.CSFA = INVERTER_AQ_FORCE_LOW;
        }
    }
    else
    {
        // 倍频表已含 0.5 偏置，直接按占空比限幅，不再额外加偏置。
        if (modulationValue > p->PWM.DutyMax)
        {
            modulationValue = p->PWM.DutyMax;
        }
        else if (modulationValue < p->PWM.DutyMin)
        {
            modulationValue = p->PWM.DutyMin;
        }
        // 两路写相同比较值，配合初始化设置的反相载波形成倍频调制。
        compare = (Uint16)((float)p->PWM.TBPRD * modulationValue);
        EPwm3Regs.CMPA.half.CMPA = compare;
        EPwm4Regs.CMPA.half.CMPA = compare;
    }
}
