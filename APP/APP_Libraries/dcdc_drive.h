/**
 * @file    dcdc_drive.h
 * @brief   Boost（ePWM1 调占空比）与 LLC（ePWM2 固定 50% 调频）驱动句柄及解耦控制接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_DCDC_DRIVE_H_
#define APP_APP_LIBRARIES_DCDC_DRIVE_H_

#include "DSP2833x_Device.h"

// Module 标识硬件归属（ePWM1 为 Boost，ePWM2 为 LLC）。
typedef enum
{
    EPWM_DRIVE_1 = 1,                                           // Boost 使用 ePWM1
    EPWM_DRIVE_2 = 2                                            // LLC 使用 ePWM2
} EPWMDriveModule;

// 初始化输入，修改后须冻结时基并重新应用。
typedef struct
{
    float CPUFrequencyHz;                                       // 必须与实际系统时钟一致，不修改 PLL
    float PWMFrequencyHz;                                       // 开关频率，单位 Hz
    float Duty;                                                 // 初始化占空比给定，不含死区影响
    float DeadTimeUs;                                           // 上升沿和下降沿使用同一死区，单位 us
} EPWMDriveConfig;

// 生效参数和换算结果，仅用于观察，不直接调参。
typedef struct
{
    Uint16 TBPRD;                                               // 配置频率对应的目标周期，LLC 调频期间保持不变
    Uint16 Compare;                                             // 已提交给 CMPA/CMPB 的比较计数
    Uint16 DeadTime;                                            // 已换算的 TBCLK 计数
    float FrequencyHz;                                          // 目标周期取整后的频率，非 LLC 瞬时频率
    float Duty;                                                 // 比较值取整后的占空比，不含死区影响
    float InvTBPRD;                                             // 周期计数的倒数，供在线换算使用
} EPWMDrivePwmValues;

// 在线给定及状态；volatile 保证程序每次实际读取字段值。
typedef struct
{
    volatile float Duty;                                        // 运行时给定，当前前台不轮询此字段
    volatile Uint16 Initialized;                                // 1：已完成初始化；0：未初始化
    volatile Uint16 Running;                                    // 软件使能标志，不等于硬件的实时输出电平
    volatile Uint16 LLCTBPRD;                                   // ePWM2 最近提交的周期计数
} EPWMDriveRunState;

// 每个功率级持有独立对象，CCS 中可直接观察或经 g_power_debug 展开。
typedef struct
{
    EPWMDriveModule Module;                                     // 固定硬件归属，不应修改
    EPWMDriveConfig Config;                                     // 初始化参数，修改后须重新初始化
    EPWMDrivePwmValues PWM;                                     // 计算结果，不应直接修改
    EPWMDriveRunState State;                                    // 在线占空比给定和软件运行状态
} EPWMDriveController;

/**
 * @brief 获取 Boost（ePWM1）的静态驱动句柄。
 * @return Boost 的静态驱动句柄。
 */
EPWMDriveController *GetEPWM1DriveHandle(void);

/**
 * @brief 获取 LLC（ePWM2）的静态驱动句柄。
 * @return LLC 的静态驱动句柄。
 */
EPWMDriveController *GetEPWM2DriveHandle(void);

/**
 * @brief 根据 Boost 句柄 Config 初始化 ePWM1 并保持 OST 封锁（调用前须冻结时基）。
 * @return 无。
 */
void BoostDrive_Init(void);

/**
 * @brief 解除 Boost（ePWM1）的 OST 封锁。
 * @return 无。
 */
void BoostDrive_Start(void);

/**
 * @brief 强制锁存 Boost（ePWM1）的 OST 封锁。
 * @return 无。
 */
void BoostDrive_Disable(void);

/**
 * @brief 设置 Boost（ePWM1）在线占空比，进出零占空比时同步在零点切换 AQ 强制状态。
 * @param[in] duty 占空比比例值，例如 0.5f 表示 50%。
 * @return 无。
 */
void BoostDrive_SetDuty(float duty);

/**
 * @brief 根据 LLC 句柄 Config 初始化 ePWM2（固定 50% 调频）并保持 OST 封锁（调用前须冻结时基）。
 * @return 无。
 */
void LLCDrive_Init(void);

/**
 * @brief 解除 LLC（ePWM2）的 OST 封锁。
 * @return 无。
 */
void LLCDrive_Start(void);

/**
 * @brief 强制锁存 LLC（ePWM2）的 OST 封锁。
 * @return 无。
 */
void LLCDrive_Disable(void);

/**
 * @brief 提交 LLC（ePWM2）在线周期计数（影子寄存器在下一计数零点装载）。
 * @param[in] period 已由控制层或状态机限幅的 TBPRD 计数值。
 * @return 无。
 */
void LLCDrive_SetPeriod(Uint16 period);

/**
 * @brief 按通道包装接口：设置 Boost（ePWM1）在线占空比。
 * @param[in] duty 占空比比例值，例如 0.5f 表示 50%。
 * @return 无。
 */
void EPWM1_SetDuty(float duty);

/**
 * @brief 按通道包装接口：LLC 固定 50% 调频模式下忽略占空比设置请求。
 * @param[in] duty 占空比比例值（保留接口兼容，内部不使用）。
 * @return 无。
 */
void EPWM2_SetDuty(float duty);

/**
 * @brief 按通道包装接口：提交 LLC（ePWM2）在线周期计数。
 * @param[in] period 已限幅的 TBPRD 计数值。
 * @return 无。
 */
void EPWM2_SetPeriod(Uint16 period);

#endif /* APP_APP_LIBRARIES_DCDC_DRIVE_H_ */
