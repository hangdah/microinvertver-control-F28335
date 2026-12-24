/*
 * dcdc_control.h
 * DC-DC 闭环控制：支持 400 V 母线电压外环 + Boost 电感电流内环双闭环，以及单 Boost 电感电流环，
 * 由 ADC SEQ1 中断以 50 kHz 调度。
 */

#ifndef APP_APP_LIBRARIES_DCDC_CONTROL_H_
#define APP_APP_LIBRARIES_DCDC_CONTROL_H_

#include "DSP2833x_Device.h"
#include "adc_sample.h"

// DC-DC 闭环工作模式：由 Config.ControlMode 配置，初始化和使能时同步到 Loop.ControlMode 生效。
typedef enum
{
    DCDC_MODE_DUAL_LOOP = 0,                                    // 电压外环（V_400，5 kHz）+ 电感电流内环（I_L，50 kHz）双闭环
    DCDC_MODE_CURRENT_LOOP = 1                                  // 单 Boost 电感电流环（I_L，50 kHz），旁路电压外环
} DCDCControlMode;

// 位置式 PI：参数与积分状态放在一起，外环和内环各用一份。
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
    DCDCControlMode ControlMode;                                // 闭环模式：双闭环（默认）或单 Boost 电感电流环
    float ISRFrequencyHz;                                       // SEQ1 中断频率，Hz
    Uint16 VLoopDivider;                                        // 外环分频，外环频率 = ISRFrequencyHz / VLoopDivider
    float VLoopKp;                                              // 电压外环比例增益，A/V
    float VLoopKi;                                              // 电压外环积分增益，A/(V·s)
    float ILoopKp;                                              // 电流内环比例增益，1/A
    float ILoopKi;                                              // 电流内环积分增益，1/(A·s)
    float VRefTarget;                                           // 双闭环 400 V 母线目标，V
    float IRefTarget;                                           // 单电流环稳态电感电流目标，A
    float IRefMax;                                              // 电流给定上限，A
    float IRefMin;                                              // 电流给定下限，A
    float DutyMax;                                              // 占空比上限
    float DutyMin;                                              // 占空比下限
} DCDCControlConfig;

// 初始化换算结果，ISR 只读取这部分参数，不读取待应用的 Config。
typedef struct
{
    DCDCControlMode ControlMode;                                // 当前已生效的闭环工作模式
    DCDCPI VLoop;                                               // 电压外环，双闭环时输出电流给定
    DCDCPI ILoop;                                               // 电流内环，输出占空比
    Uint16 VLoopDivider;                                        // 生效的外环分频计数
    float InvVLoopDivider;                                      // 外环平均使用的分频倒数
    float IRefMax;                                              // 生效的电流给定上限，A
    float IRefMin;                                              // 生效的电流给定下限，A
} DCDCControlLoop;

// Timer1、前台与 SEQ1 中断共享状态；volatile 保证每次实际读取字段值。
typedef struct
{
    volatile Uint16 Initialized;                                // 1：参数已换算
    volatile Uint16 Enable;                                     // 1：SEQ1 中断执行闭环并写 ePWM1
    volatile float VRef;                                        // 双闭环在线母线电压给定（由状态机推进至 Config.VRefTarget），V
    volatile float VBus;                                        // 双闭环为外环平均 V_400，单电流环为瞬时 V_400 观测值，V
    volatile float IL;                                          // 本拍电感电流瞬时值，A
    volatile float IRef;                                        // 双闭环为外环输出；单电流环为在线电感电流给定（限幅后生效），A
    volatile float Duty;                                        // 内环输出的占空比
    Uint16 VLoopCount;                                          // 外环分频计数
    float VBusSum;                                              // 外环周期内 V_400 累加值，V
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
 * @brief 根据 Config 换算两环 PI 参数和外环平均系数，闭环保持关闭。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Init(DCDCControlController *p);

/**
 * @brief 按当前 Config.ControlMode 无扰预置积分器与在线给定初值，并使能闭环。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Enable(DCDCControlController *p);

/**
 * @brief 停止闭环计算和 PWM 写入，不封锁输出。
 * @param[in,out] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_Disable(DCDCControlController *p);

/**
 * @brief SEQ1 中断中按生效模式执行双闭环或单 Boost 电感电流环计算。
 * @param[in,out] p DC-DC 闭环句柄。
 * @param[in] adc 采样句柄，读取 I_L 与 V_400 的引脚电压和标定参数。
 * @return 无。
 */
void DCDCControl_Step(DCDCControlController *p, volatile ADCSample *adc);

/**
 * @brief 闭环使能时将内环占空比写入 ePWM1。
 * @param[in] p DC-DC 闭环句柄。
 * @return 无。
 */
void DCDCControl_UpdatePWM(DCDCControlController *p);

#endif /* APP_APP_LIBRARIES_DCDC_CONTROL_H_ */
