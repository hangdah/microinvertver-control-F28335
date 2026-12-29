/**
 * @file    dcdc_control.h
 * @brief   DC-DC 三层解耦闭环（V_400 外外环 + V_75 中环 + I_L 内环与占空比前馈）及单电流环接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_DCDC_CONTROL_H_
#define APP_APP_LIBRARIES_DCDC_CONTROL_H_

#include "DSP2833x_Device.h"
#include "adc_sample.h"

// DC-DC 闭环工作模式：由 Config.ControlMode 配置，初始化和使能时同步到 Loop.ControlMode 生效。
typedef enum
{
    DCDC_MODE_DUAL_LOOP = 0,                                    // 两级解耦三层环：V_75 中环（5 kHz）+ I_L 内环（50 kHz）+ 可选 V_400 慢速外外环
    DCDC_MODE_CURRENT_LOOP = 1                                  // 单 Boost 电感电流环（I_L，50 kHz），旁路电压中环与外外环
} DCDCControlMode;

// 位置式 PI：参数与积分状态放在一起，三层环路各用一份。
typedef struct
{
    float Kp;                                                   // 比例增益
    float KiTs;                                                 // 积分增益 × 执行周期，初始化时换算
    float OutMax;                                               // 输出上限
    float OutMin;                                               // 输出下限
    float Integral;                                             // 积分状态，单位与输出相同
} DCDCPI;

// 初始化输入；修改后须在闭环未使能时重新调用 DCDCControl_Init()（仅切换模式可在关闭闭环时修改后调用 Enable）。
typedef struct
{
    DCDCControlMode ControlMode;                                // 闭环模式：两级解耦闭环（默认）或单 Boost 电感电流环
    float ISRFrequencyHz;                                       // SEQ1 / SEQ2 中断频率，Hz
    Uint16 V75LoopDivider;                                      // V_75 电压中环分频，频率 = ISRFrequencyHz / V75LoopDivider
    float V75LoopKp;                                            // V_75 电压中环比例增益，A/V
    float V75LoopKi;                                            // V_75 电压中环积分增益，A/(V·s)
    float V75Target;                                            // 75 V 中间母线标称目标电压，V
    float V75RefMin;                                            // V_75 参考安全钳位下限，V
    float V75RefMax;                                            // V_75 参考安全钳位上限，V
    float V75FFMin;                                             // 占空比前馈 V_75 防除零下限，V
    Uint16 V400AvgSamples;                                      // V_400 整周期累加拍数（500 拍 = 10 ms，滤除 100 Hz 二次纹波）
    float V400LoopKp;                                           // V_400 慢速修正外外环比例增益，V/V
    float V400LoopKi;                                           // V_400 慢速修正外外环积分增益，V/(V·s)
    float V400Target;                                           // 400 V 副边直流母线目标电压，V
    float ILoopKp;                                              // 电流内环比例增益，1/A
    float ILoopKi;                                              // 电流内环积分增益，1/(A·s)
    Uint16 DutyFFEnable;                                        // 1：叠加理想占空比前馈 1 - V_in / V_75；0：关闭前馈
    float IRefTarget;                                           // 单电流环稳态电感电流目标，A
    float IRefMaxSS;                                            // 软启动阶段限流上限，A
    float IRefMax;                                              // 额定电感电流给定上限，A
    float IRefMin;                                              // 电感电流给定下限（>= 0 防止同步 Boost 反向倒灌），A
    float DutyMax;                                              // 占空比上限
    float DutyMin;                                              // 占空比下限
} DCDCControlConfig;

// 初始化换算结果，ISR 只读取这部分生效参数，不读取待应用的 Config。
typedef struct
{
    DCDCControlMode ControlMode;                                // 当前已生效的闭环工作模式
    DCDCPI V400Loop;                                            // V_400 慢速外外环，输出 V_75 微调量
    DCDCPI V75Loop;                                             // V_75 电压中环，输出电感电流给定
    DCDCPI ILoop;                                               // I_L 电流内环，叠加前馈后输出占空比
    Uint16 V75LoopDivider;                                      // 生效的 V_75 中环分频计数
    float InvV75LoopDivider;                                    // V_75 中环平均使用的分频倒数
    float V75Target;                                            // 生效的 75 V 标称目标，V
    float V75RefMin;                                            // 生效的 V_75 安全钳位下限，V
    float V75RefMax;                                            // 生效的 V_75 安全钳位上限，V
    float V75FFMin;                                             // 生效的占空比前馈 V_75 防除零下限，V
    Uint16 V400AvgSamples;                                      // 生效的 V_400 整周期累加拍数
    float InvV400AvgSamples;                                    // V_400 整周期平均倒数
    Uint16 DutyFFEnable;                                        // 生效的占空比前馈使能标志
    float IRefMaxSS;                                            // 生效的软启动限流上限，A
    float IRefMax;                                              // 生效的额定电流给定上限，A
    float IRefMin;                                              // 生效的电流给定下限，A
} DCDCControlLoop;

// Timer1、SEQ1 与 SEQ2 中断共享状态；volatile 保证每次实际读取字段值。
typedef struct
{
    volatile Uint16 Initialized;                                // 1：参数已换算
    volatile Uint16 Enable;                                     // 1：SEQ1 执行闭环并写 ePWM1
    volatile Uint16 V400LoopEnable;                             // 1：Timer1 执行 V_400 慢速外外环微调 V75Ref
    volatile Uint16 ILimitActive;                               // 1：V_75 中环输出触及动态限流上限，供状态机暂停斜坡
    volatile float V75Ref;                                      // V_75 中环在线参考（软启由状态机推进，稳态由 V_400 环微调），V
    volatile float V400Ref;                                     // V_400 慢速外外环目标母线电压，V
    volatile float VIn;                                         // 本拍输入电压瞬时值，V
    volatile float V75;                                         // 双闭环为 5 kHz 平均 V_75，单电流环为瞬时 V_75 观测值，V
    volatile float V400Avg;                                     // SEQ2 整周期平均 V_400（滤除 100 Hz 纹波），V
    volatile float V75Delta;                                    // V_400 外外环输出的 V_75 微调量，V
    volatile float IL;                                          // 本拍电感电流瞬时值，A
    volatile float IRef;                                        // 双闭环为 V_75 中环输出；单电流环为在线电感电流给定，A
    volatile float IRefLimit;                                   // 当前生效的动态电流上限（软启期 IRefMaxSS，稳态 IRefMax），A
    volatile float DutyFF;                                      // 本拍占空比前馈量
    volatile float Duty;                                        // 本拍合成总占空比
    Uint16 V75LoopCount;                                        // V_75 中环分频计数
    float V75Sum;                                               // V_75 中环周期内累加值，V
    Uint16 V400Count;                                           // SEQ2 侧 V_400 整周期累加计数
    float V400Sum;                                              // SEQ2 侧 V_400 整周期累加和，V
    volatile Uint16 V400AvgReady;                               // 1：新一轮 V_400 整周期均值就绪，待 Timer1 慢速环消费
} DCDCControlRunState;

// DC-DC 闭环句柄，各接口的 p 均指向此对象。
typedef struct
{
    DCDCControlConfig Config;                                   // 初始化参数，修改后须重新初始化
    DCDCControlLoop Loop;                                       // 换算结果和积分状态，不应直接修改
    DCDCControlRunState State;                                  // 运行状态与观察量
} DCDCControlController;

/**
 * @brief 获取 DC-DC 闭环的静态句柄。
 * @return 静态对象 dcdc_control_controller 的地址。
 */
DCDCControlController *GetDCDCControlHandle(void);

/**
 * @brief 根据 Config 换算三层 PI 参数、平均系数与安全限幅，闭环保持关闭。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Init(DCDCControlController *p);

/**
 * @brief 按当前 Config.ControlMode 无扰预置积分器、限流上限与在线给定初值，并使能闭环。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Enable(DCDCControlController *p);

/**
 * @brief 停止 DC-DC 闭环计算、关闭 V_400 外外环并停止 PWM 写入，不封锁硬件输出。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Disable(DCDCControlController *p);

/**
 * @brief 无扰投入 V_400 慢速修正外外环，由 Timer1 按整周期均值微调 V75Ref。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_EnableV400Loop(DCDCControlController *p);

/**
 * @brief 关闭 V_400 慢速修正外外环，保持当前 V75Ref 不被慢速环修改。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_DisableV400Loop(DCDCControlController *p);

/**
 * @brief SEQ1 50 kHz 中断内执行 V_75 中环（5 kHz）与 I_L 内环（50 kHz + 占空比前馈）或单电流环计算。
 * @param[in,out] p DC-DC 闭环句柄。
 * @param[in] adc 采样句柄，读取本拍 Pair 0/1 同步锁存的 V_in、V_75 与 I_L。
 * @return 无。
 */
void DCDCControl_Step(DCDCControlController *p, volatile ADCSample *adc);

/**
 * @brief 闭环使能时将本拍合成占空比写入 ePWM1。
 * @param[in] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_UpdatePWM(DCDCControlController *p);

/**
 * @brief SEQ2 50 kHz 中断内累加瞬时 V_400，满整周期拍数后输出均值并置位就绪标志。
 * @param[in,out] p DC-DC 闭环句柄。
 * @param[in] adc 采样句柄，读取本拍 Pair 2 同步锁存的 V_400。
 * @return 无。
 */
void DCDCControl_AccumV400(DCDCControlController *p, volatile ADCSample *adc);

/**
 * @brief Timer1 5 ms 中断内执行 V_400 慢速修正外外环，将 V75Ref 微调并钳位在安全窗口内。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_SlowStep(DCDCControlController *p);

#endif /* APP_APP_LIBRARIES_DCDC_CONTROL_H_ */
