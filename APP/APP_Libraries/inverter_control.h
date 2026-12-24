/*
 * inverter_control.h
 * 逆变器双闭环控制：50 Hz 离网电压外环（QPR）+ 输出电流前馈 + 逆变电感电流内环（P）
 * + 输出电压前馈 + 母线电压除法前馈，由 ADC SEQ2 中断以 50 kHz 调度。
 */

#ifndef APP_APP_LIBRARIES_INVERTER_CONTROL_H_
#define APP_APP_LIBRARIES_INVERTER_CONTROL_H_

#include "DSP2833x_Device.h"
#include "adc_sample.h"

// QPR 控制器（预畸变 Tustin 双梯形状态空间结构，适合 F28335 32 位单精度浮点）。
typedef struct
{
    float Kp;                                                   // 比例增益，A/V
    float C1;                                                   // 2 * (beta + alpha^2) / (1 + beta + alpha^2)
    float C2;                                                   // 2 * alpha / (1 + beta + alpha^2)
    float Ce;                                                   // beta * Kr / (1 + beta + alpha^2)
    float C3;                                                   // alpha = tan(w0 * Ts / 2)
    float OutMax;                                               // 输出上限，A
    float OutMin;                                               // 输出下限，A
    float X1;                                                   // 谐振输出状态（同相分量），A
    float X2;                                                   // 谐振积分状态（正交分量），A
    float ErrPrev;                                              // 上一拍电压误差，V
} InverterQPR;

// 旋转矩阵正交正弦参考发生器（产生单位正弦 sin(theta)，避免占用大数组 RAM）。
typedef struct
{
    float CosStep;                                              // cos(2 * pi * f0 / fs)
    float SinStep;                                              // sin(2 * pi * f0 / fs)
    float SinVal;                                               // 当前 sin(theta)，范围 -1～1
    float CosVal;                                               // 当前 cos(theta)，范围 -1～1
} InverterSineRef;

// 初始化输入；修改后须在闭环关闭时重新调用 InverterControl_Init()。
typedef struct
{
    float ISRFrequencyHz;                                       // SEQ2 中断频率，Hz
    float SineFrequencyHz;                                      // 离网基波正弦频率，Hz
    float VRefPeak;                                             // 输出电压目标峰值，V（220 Vrms 对应 311.127 V）
    float VLoopKp;                                              // 电压外环 QPR 比例增益 Kp，A/V
    float VLoopKr;                                              // 电压外环 QPR 谐振增益 Kr，A/V
    float VLoopWc;                                              // 电压外环 QPR 截止角频率 wc，rad/s
    float QPROutMax;                                            // 电压外环 QPR 输出对称限幅，A
    float ILOutFeedforwardGain;                                 // 输出电流 I_L_out 前馈增益 Gain
    float IRefMax;                                              // 合成内环电感电流给定对称限幅，A
    float ILoopKp;                                              // 电流内环 P 控制器比例增益，V/A
    float VOutFeedforwardGain;                                  // 输出电压 V_out 前馈增益
    float VBusMin;                                              // 母线电压除法防除零保护下限，V
    float ModulationMax;                                        // 调制度 m 对称限幅
} InverterControlConfig;

// 初始化换算后的生效参数和内部状态，ISR 只读取此段，不直接读取待应用的 Config。
typedef struct
{
    InverterQPR VLoop;                                          // 电压外环 QPR 控制器
    InverterSineRef SineRef;                                    // 50 Hz 单位正弦参考发生器
    float VRefPeak;                                             // 生效的输出电压目标峰值，V
    float ILOutFeedforwardGain;                                 // 生效的输出电流前馈增益
    float IRefMax;                                              // 生效的内环电感电流参考对称限幅，A
    float ILoopKp;                                              // 生效的电流内环 P 增益，V/A
    float VOutFeedforwardGain;                                  // 生效的输出电压前馈增益
    float VBusMin;                                              // 生效的母线电压下限，V
    float ModulationMax;                                        // 生效的调制度对称限幅
} InverterControlLoop;

// Timer1、前台与 SEQ2 中断共享的运行状态及 CCS 观测变量；volatile 保证每次实际读取。
typedef struct
{
    volatile Uint16 Initialized;                                // 1：参数已换算
    volatile Uint16 Enable;                                     // 1：SEQ2 中断执行闭环并写 ePWM3/4；0：沿用开环
    volatile float AmplitudeScale;                              // 参考电压幅值软启动缩放比例，0～1
    volatile float VRef;                                        // 本拍正弦电压参考瞬时值，V
    volatile float VOut;                                        // 本拍输出电压瞬时值，V
    volatile float VBus;                                        // 本拍 400 V 母线电压瞬时值，V
    volatile float ILInv;                                       // 本拍逆变桥侧电感电流瞬时值，A
    volatile float ILOut;                                       // 本拍输出/网侧电感电流瞬时值，A
    volatile float QPROut;                                      // 电压外环 QPR 输出，A
    volatile float IRef;                                        // 叠加输出电流前馈并限幅后的电感电流给定，A
    volatile float ILoopOut;                                    // 电流内环 P 控制器输出，V
    volatile float VInvRef;                                     // 叠加输出电压前馈后的逆变桥参考电压，V
    volatile float Modulation;                                  // 除以母线电压并限幅后的调制度 m，-1～1
} InverterControlRunState;

// 逆变闭环控制句柄，各接口的 p 均指向此对象。
typedef struct
{
    InverterControlConfig Config;                               // 初始化参数，修改后须重新初始化
    InverterControlLoop Loop;                                   // 换算结果与控制器内部状态，不应直接修改
    InverterControlRunState State;                              // 运行状态与观察量
} InverterControlController;

/**
 * @brief 获取逆变闭环控制的静态句柄。
 * @return 静态对象 inverter_control_controller 的地址。
 */
InverterControlController *GetInverterControlHandle(void);

/**
 * @brief 根据 Config 换算 QPR 离散系数、正交正弦步进和生效限幅，闭环保持关闭。
 * @param[in,out] p 逆变闭环句柄。
 * @return 无。
 */
void InverterControl_Init(InverterControlController *p);

/**
 * @brief 复位 QPR 状态与参考正弦相位至过零起点并使能闭环（AmplitudeScale 从 0 起步）。
 * @param[in,out] p 逆变闭环句柄。
 * @return 无。
 */
void InverterControl_Enable(InverterControlController *p);

/**
 * @brief 关闭逆变闭环计算和 PWM 写入并清零幅值比例，不直接封锁硬件 OST。
 * @param[in,out] p 逆变闭环句柄。
 * @return 无。
 */
void InverterControl_Disable(InverterControlController *p);

/**
 * @brief 每 20 us 在 SEQ2 中断中执行一次 QPR 外环、前馈与 P 内环计算，并检测逆变桥 OST。
 * @param[in,out] p 逆变闭环句柄，更新参考正弦、反馈、控制器状态与调制度。
 * @param[in] adc 采样句柄，读取 V_400、V_out、I_L_inv 和 I_L_out 的瞬时引脚电压与标定参数。
 * @return 无。
 */
void InverterControl_Step(InverterControlController *p, volatile ADCSample *adc);

/**
 * @brief 闭环使能且逆变桥运行时，将本拍调制度写入 ePWM3/4 比较寄存器。
 * @param[in] p 逆变闭环句柄。
 * @return 无。
 */
void InverterControl_UpdatePWM(InverterControlController *p);

#endif /* APP_APP_LIBRARIES_INVERTER_CONTROL_H_ */
