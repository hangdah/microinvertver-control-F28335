/**
 * @file    sfra.h
 * @brief   轻量单频正交解调扫频（SFRA）模块接口声明与环路接入说明。
 * @author  dah
 *
 * @note
 * ========================== 快速接入指南（详见 md/sfra.md） ==========================
 *
 * 【第 1 步】开启编译开关（平时保持 0U，零代码/零 RAM/零中断开销）
 *   将下方 SFRA_ENABLE 改为 1U（或保留 0U，在 CCS 预定义宏中设置 SFRA_ENABLE=1）。
 *   开启时依赖 sci.h 中的 SCI_COMM_ENABLE == 1U，使用 SCI-A（GPIO35 TX / GPIO36 RX）。
 *
 * 【第 2 步】挂载初始化、后台与停机联锁（各 1 行，SFRA_ENABLE=0 时自动展开为空）
 *   1) 在 APP/power_app.c 的 PowerApp_Init() 中加入：
 *        #include "sfra.h"
 *        SFRA_INIT();              // 清零状态并按 Config.BaudRate 初始化 SCI-A
 *   2) 在 main.c 主循环中（或 APP/power_bg.c 的 PowerBg_Task() 的 Timer1_ConsumeTick 之前）加入：
 *        SFRA_BACKGROUND();        // 必须全速非阻塞轮询，防止 16 字节 RX FIFO 在 5 ms 节拍下溢出
 *   3) 在 APP/power_state.c 的 StateMDisableAll() 与 Microinverter_StateM_EmergencyStop() 中加入：
 *        SFRA_STOP();              // 停机/急停时立即撤销扰动注入
 *
 * 【第 3 步】在待测环路插入 2 行探针（同一时刻全工程仅挂载 1 个位置）
 *   先按注入点物理量设置 sfra.c 中的 Config.MaxAmp（安全幅值硬上限），再在目标 ISR 内配对调用：
 *   SFRA_INJECT(val) 在当前拍叠加扰动；SFRA_COLLECT(x, y) 用同拍相位累加并推进步进。
 *
 *   示例 A：Boost 开环对象 G_id(s) = I_L / D（APP/dcdc_control.c，fs = 50 kHz）
 *     float dutyCmd = SFRA_INJECT(p->State.Duty);
 *     p->State.Duty = ControlMath_Clamp(dutyCmd, p->Loop.ILoop.OutMin, p->Loop.ILoop.OutMax);
 *     SFRA_COLLECT(p->State.Duty, iL);
 *
 *   示例 B：Boost 电流内环开环增益 T_i(s)（APP/dcdc_control.c，fs = 50 kHz）
 *     float iRefInj = SFRA_INJECT(iRef);
 *     p->State.Duty = DCDCPI_ComputeWithFF(&p->Loop.ILoop, iRefInj - iL, dff);
 *     SFRA_COLLECT(iRefInj - iL, iL);
 *
 *   示例 C：Boost V_75 电压中环开环增益 T_v75(s)（APP/dcdc_control.c，fs = 5 kHz 分频块内）
 *     float v75RefInj = SFRA_INJECT(p->State.V75Ref);
 *     p->State.IRef = DCDCPI_Compute(&p->Loop.V75Loop, v75RefInj - p->State.V75);
 *     SFRA_COLLECT(v75RefInj - p->State.V75, p->State.V75);
 *
 *   示例 D：逆变电压外环开环增益 T_v(s)（APP/inverter_control.c，fs = 50 kHz）
 *     float vRefInj = SFRA_INJECT(vRef);
 *     qprOut = InverterQPR_Compute(&p->Loop.VLoop, vRefInj - vOut);
 *     SFRA_COLLECT(vRefInj - vOut, vOut);
 *
 * 【第 4 步】极简 SCI-A ASCII 协议（MATLAB 预计算三角步进，DSP 零三角函数）
 *   1) MATLAB -> DSP（以 '\n' 结尾）：
 *        握手检测  ："P\n"                     -> DSP 回复 "OK,SFRA\r\n"
 *        立即停止  ："S\n" 或 "STOP\n"         -> DSP 回复 "OK,STOP\r\n"
 *        单频点测量："M,<id>,<k1>,<k2>,<amp>,<settleN>,<measN>\n"
 *          id      : 频点序号（0~65535），用于帧对齐防错配
 *          k1      : 2 * sin(dTheta / 2)^2，由 MATLAB 双精度计算（消除低频 float 精度退化）
 *          k2      : sin(dTheta)，由 MATLAB 双精度计算（dTheta = 2*pi*f/fs）
 *          amp     : 注入正弦幅值，DSP 端硬限幅至 [0, Config.MaxAmp]
 *          settleN : 稳定等待拍数（只注入不累加）
 *          measN   : 积分测量拍数（注入并累加，须 > 0）
 *   2) DSP -> MATLAB：
 *        测量完成  ："R,<id>,<XI>,<XQ>,<YI>,<YQ>\r\n"（6 位有效数字科学计数法，已除以 measN）
 *        参数错误  ："E,<id>,<code>\r\n"（1=格式错，2=步进非法，3=measN 为 0）
 *   3) MATLAB 端复数频率响应计算：
 *        H = (YI - 1i * YQ) / (XI - 1i * XQ);
 * ====================================================================================
 */

#ifndef APP_APP_LIBRARIES_SFRA_H_
#define APP_APP_LIBRARIES_SFRA_H_

#include "DSP2833x_Device.h"
#include "sci.h"

/* 1U：编译并启用轻量扫频模块；0U：完全不编译，业务代码中的探针宏零开销展开。 */
#ifndef SFRA_ENABLE
#define SFRA_ENABLE                 0U
#endif

#if SFRA_ENABLE

#if !SCI_COMM_ENABLE
#error "SFRA_ENABLE requires SCI_COMM_ENABLE == 1U in sci.h"
#endif

// 扫频静态配置；接入具体环路前须按注入点物理量纲设置 MaxAmp 以防误输入导致过流/过压。
typedef struct
{
    Uint32 BaudRate;                                            // SCI-A 通信波特率，bps
    float MaxAmp;                                               // 注入正弦幅值硬上限（按当前注入点物理量设置）
} SFRAConfig;

// 扫频运行时状态；后台写参数并最后置位 Running，ISR 满拍后清 Running 并置 Done。
typedef struct
{
    volatile Uint16 Initialized;                                // 1：模块已完成初始化
    volatile Uint16 Running;                                    // 1：ISR 正在执行当前频点注入与采集
    volatile Uint16 Done;                                       // 1：单频点积分完成，待后台经串口发送结果
    Uint16 FreqId;                                              // 当前频点序号，随结果帧原样回传
    float Amp;                                                  // 当前频点注入幅值（已限幅）
    float OneMinusCos;                                          // 增量旋转系数 k1 = 1 - cos(dTheta) = 2*sin^2(dTheta/2)
    float SinStep;                                              // 增量旋转系数 k2 = sin(dTheta)
    float SinVal;                                               // 当前拍正弦值 sin(theta)
    float CosVal;                                               // 当前拍余弦值 cos(theta)
    Uint32 SettleSamples;                                       // 稳定等待阶段总拍数
    Uint32 MeasureSamples;                                      // 积分测量阶段总拍数
    Uint32 SampleCount;                                         // 当前阶段已执行的拍数计数
    Uint16 Measuring;                                           // 0：稳定等待阶段；1：积分累加阶段
    float SumXI;                                                // 激励端同相累加 sum(x * cos)
    float SumXQ;                                                // 激励端正交累加 sum(x * sin)
    float SumYI;                                                // 响应端同相累加 sum(y * cos)
    float SumYQ;                                                // 响应端正交累加 sum(y * sin)
} SFRARunState;

// SFRA 模块句柄。
typedef struct
{
    SFRAConfig Config;                                          // 串口波特率与幅值安全上限
    SFRARunState State;                                         // 实时扫频状态与正交累加器
} SFRAController;

/**
 * @brief 获取 SFRA 模块的静态句柄。
 * @return 静态对象 sfra_controller 的地址。
 */
SFRAController *GetSFRAHandle(void);

/**
 * @brief 初始化 SFRA 运行状态与 SCI-A 串口，保持停止注入状态。
 * @param[in,out] p SFRA 句柄。
 * @return 无。
 */
void SFRA_Init(SFRAController *p);

/**
 * @brief 立即停止当前频点注入与采集，可用于停机或急停联锁。
 * @param[in,out] p SFRA 句柄。
 * @return 无。
 */
void SFRA_Stop(SFRAController *p);

/**
 * @brief 在待测控制点叠加当前拍单频正弦扰动；未运行扫频时原样返回输入值。
 * @param[in] p SFRA 句柄。
 * @param[in] value 原控制量或参考量。
 * @return 叠加扰动后的信号值。
 */
float SFRA_Inject(const SFRAController *p, float value);

/**
 * @brief 使用与本拍 SFRA_Inject 相同的相位对 (x, y) 执行正交累加，并推进相位与拍数计数。
 * @param[in,out] p SFRA 句柄。
 * @param[in] x 本拍激励或误差信号。
 * @param[in] y 本拍响应或反馈信号。
 * @return 无。
 */
void SFRA_Collect(SFRAController *p, float x, float y);

/**
 * @brief 主循环非阻塞后台服务：接收 MATLAB 串口指令并回传已完成的单频点正交均值。
 * @param[in,out] p SFRA 句柄。
 * @return 无。
 */
void SFRA_BackgroundTask(SFRAController *p);

// 业务代码统一使用的零侵入调用宏（SFRA_ENABLE == 1U 时映射到真实函数）。
#define SFRA_INIT()                 SFRA_Init(GetSFRAHandle())
#define SFRA_STOP()                 SFRA_Stop(GetSFRAHandle())
#define SFRA_INJECT(val)            SFRA_Inject(GetSFRAHandle(), (val))
#define SFRA_COLLECT(x, y)          SFRA_Collect(GetSFRAHandle(), (x), (y))
#define SFRA_BACKGROUND()           SFRA_BackgroundTask(GetSFRAHandle())

#else

// SFRA_ENABLE == 0U 时全部展开为空或透传，实现零代码、零 RAM、零中断周期开销。
#define SFRA_INIT()                 ((void)0)
#define SFRA_STOP()                 ((void)0)
#define SFRA_INJECT(val)            (val)
#define SFRA_COLLECT(x, y)          ((void)0)
#define SFRA_BACKGROUND()           ((void)0)

#endif /* SFRA_ENABLE */

#endif /* APP_APP_LIBRARIES_SFRA_H_ */
