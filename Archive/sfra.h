/**
 * @file    sfra.h
 * @brief   轻量单频正交解调扫频（SFRA）模块接口声明与环路接入说明。
 * @author  dah
 *
 * @note
 * ========================== 快速接入指南（共 4 步） ==========================
 *
 * 【第 1 步】开启编译开关（平时关闭，零代码/零 RAM/零中断开销）
 *   将下方 SFRA_ENABLE 改为 1U（或保留 0U，在 CCS 预定义宏中设置 SFRA_ENABLE=1）。
 *   注意：开启时依赖 sci.h 中的 SCI_COMM_ENABLE == 1U，默认使用 SCI-A（GPIO35/36）。
 *
 * 【第 2 步】挂载初始化与后台服务（各 1 行，SFRA_ENABLE=0 时自动展开为空）
 *   1) 在 APP/power_app.c 的 PowerApp_Init() 中加入：
 *        #include "sfra.h"
 *        SFRA_INIT();              // 清零状态并按 Config.BaudRate 初始化 SCI-A
 *   2) 在 APP/power_app.c 的 PowerApp_BackgroundTask() 开头（Timer1_ConsumeTick 之前）加入：
 *        SFRA_BACKGROUND();        // 非阻塞解析串口指令并回传单频点结果
 *   3) 建议在停机/急停路径加入：
 *        SFRA_STOP();              // 立即停止扰动注入，防止退出运行后继续叠加正弦
 *
 * 【第 3 步】在待测环路插入 2 行探针（同一时刻只挂载 1 个待测位置）
 *   按被测物理量先调整 sfra.c 中的 Config.MaxAmp（安全幅值上限），再在目标 ISR 内配对调用：
 *   SFRA_INJECT(val) 在当前拍叠加扰动；SFRA_COLLECT(x, y) 用同一拍相位累加并推进步进。
 *
 *   示例 A：测 Boost 占空比 -> 电感电流对象 G_id(s)（APP/dcdc_control.c，50 kHz）
 *     float dutyCmd = SFRA_INJECT(p->State.Duty);
 *     p->State.Duty = DCDCControl_Clamp(dutyCmd, p->Loop.ILoop.OutMin, p->Loop.ILoop.OutMax);
 *     SFRA_COLLECT(p->State.Duty, iL);
 *     // MATLAB 算得 H = Y / X = I_L / D
 *
 *   示例 B：测 Boost 电流内环开环增益 T_i(s)（APP/dcdc_control.c，50 kHz，参考端注入）
 *     float iRefInj = SFRA_INJECT(iRef);
 *     ... // 用 iRefInj - iL 送入电流内环 PI
 *     SFRA_COLLECT(iRefInj - iL, iL);
 *     // MATLAB 算得 H = Y / X = I_L / (iRefInj - I_L) = T_i(jw)
 *
 *   示例 C：测 Boost V_75 电压中环开环增益 T_v75(s)（APP/dcdc_control.c，5 kHz 分频块内）
 *     float v75RefInj = SFRA_INJECT(p->State.V75Ref);
 *     p->State.IRef = DCDCPI_Step(&p->Loop.V75Loop, v75RefInj - p->State.V75);
 *     SFRA_COLLECT(v75RefInj - p->State.V75, p->State.V75);
 *     // 注意：MATLAB 计算 dTheta = 2*pi*f / 5000，且带载时避开 100 Hz 倍频
 *
 *   示例 D：测逆变电流内环 / 电压外环增益（APP/inverter_control.c，50 kHz）
 *     // 电压外环：
 *     float vRefInj = SFRA_INJECT(vRef);
 *     qprOut = InverterQPR_Step(&p->Loop.VLoop, vRefInj - vOut);
 *     SFRA_COLLECT(vRefInj - vOut, vOut);
 *     // 提示：逆变带 50 Hz 基波时，MATLAB 扫频点避开 50 Hz 奇次谐波，measN 取 20 ms 整数倍
 *
 * 【第 4 步】串口通信协议（MATLAB 主控单点步进，DSP 不算采样率与周期）
 *   1) MATLAB -> DSP（以 '\n' 结尾）：
 *        启动单频点："<dTheta>,<amp>,<settleN>,<measN>\n"
 *          dTheta  : 每拍相位步进 2*pi*f/fs（弧度），由 MATLAB 计算
 *          amp     : 注入正弦幅值，DSP 端自动限幅至 [0, Config.MaxAmp]
 *          settleN : 稳定等待拍数（只注入不累加）
 *          measN   : 整周期积分拍数（注入并累加，须 > 0）
 *        立即停止  ："S\n" 或 "STOP\n"
 *   2) DSP -> MATLAB（单频点测量完成自动回传）：
 *        "R,<XI>,<XQ>,<YI>,<YQ>\r\n"（6 位有效数字科学计数法，已除以 measN 归一化）
 *   3) MATLAB 端复数频率响应计算：
 *        H = (YI - 1i * YQ) / (XI - 1i * XQ);
 *        mag_dB = 20 * log10(abs(H));
 *        phase_deg = unwrap(angle(H)) * 180 / pi;
 * ============================================================================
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

// 扫频静态配置；按待测信号量纲设置 MaxAmp 以防误输入导致过流/过压。
typedef struct
{
    Uint32 BaudRate;                                            // SCI-A 通信波特率，bps
    float MaxAmp;                                               // 注入正弦幅值硬上限（按当前注入点物理量设置）
} SFRAConfig;

// 扫频运行时状态；后台写配置并置位 Running，ISR 仅在 Running==1 时读写累加器并在满拍后置 Done。
typedef struct
{
    volatile Uint16 Initialized;                                // 1：模块已完成初始化
    volatile Uint16 Running;                                    // 1：ISR 正在执行当前频点注入与采集
    volatile Uint16 Done;                                       // 1：单频点积分完成，待后台经串口发送结果
    float Amp;                                                  // 当前频点注入幅值（已限幅）
    float CosStep;                                              // cos(dTheta)，后台按上位机 dTheta 预计算
    float SinStep;                                              // sin(dTheta)，后台按上位机 dTheta 预计算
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
 * @param[in] x 本拍激励/误差信号。
 * @param[in] y 本拍响应/反馈信号。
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
