/*
 * epwm_drive.h
 * ePWM1（Boost）和 ePWM2（LLC）共用的驱动句柄与控制接口。
 */

#ifndef APP_APP_LIBRARIES_EPWM_DRIVE_H_
#define APP_APP_LIBRARIES_EPWM_DRIVE_H_

#include "DSP2833x_Device.h"

// Module 决定硬件归属，不用于选择控制算法。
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
    Uint16 TBPRD;                                               // 增减计数模式的周期计数
    Uint16 Compare;                                             // 已提交给 CMPA/CMPB 的比较计数
    Uint16 DeadTime;                                            // 已换算的 TBCLK 计数
    float FrequencyHz;                                          // TBPRD 取整后的实际频率
    float Duty;                                                 // 比较值取整后的占空比，不含死区影响
} EPWMDrivePwmValues;

// 在线给定及状态；volatile 保证程序每次实际读取字段值。
typedef struct
{
    volatile float Duty;                                        // 运行时给定，当前前台不轮询此字段
    volatile Uint16 Initialized;                                // 1：最近一次初始化成功；0：未初始化或失败
    volatile Uint16 Running;                                    // 软件使能标志，不等于硬件的实时输出电平
} EPWMDriveRunState;

// 每个功率级持有独立对象，各接口的 p 均指向此句柄。
typedef struct
{
    EPWMDriveModule Module;                                     // 固定硬件归属，不应修改
    EPWMDriveConfig Config;                                     // 初始化参数，修改后须重新初始化
    EPWMDrivePwmValues PWM;                                     // 计算结果，不应直接修改
    EPWMDriveRunState State;                                    // 在线占空比给定和软件运行状态
} EPWMDriveController;

/**
 * @brief                    获取 Boost 的静态驱动句柄。
 * @return                   Boost 的静态驱动句柄。
 * @note                     两个静态对象分别管理 ePWM1/ePWM2，无动态内存分配；本函数不执行初始化。
 */
EPWMDriveController *GetEPWM1DriveHandle(void);

/**
 * @brief                    获取 LLC 的静态驱动句柄。
 * @return                   LLC 的静态驱动句柄。
 * @note                     不执行硬件初始化。
 */
EPWMDriveController *GetEPWM2DriveHandle(void);

/**
 * @brief                    读取 Config，换算并装载该路 ePWM 参数。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   1：初始化成功；0：句柄、模块或配置无效。
 * @note                     调用前须关闭中断并冻结时基；初始化后仍保持输出封锁，不开始发波。
 * @note                     初始化失败时不允许启动该路输出。
 */
Uint16 EPWMDrive_Init(EPWMDriveController *p);

/**
 * @brief                    解除已初始化通道的 OST 封锁。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   1：已提交使能请求；0：句柄无效或未初始化。
 * @note                     仅提交使能请求，不启动全局时基。
 */
Uint16 EPWMDrive_Start(EPWMDriveController *p);

/**
 * @brief                    封锁句柄对应的输出。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留参数和时基；恢复输出须显式调用 EPWMDrive_Start。
 */
void EPWMDrive_Disable(EPWMDriveController *p);

/**
 * @brief                    应用 State.Duty 并同步 Trip 停机状态。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     在主循环中调用，不会自动解除输出封锁。
 */
void EPWMDrive_BackgroundTask(EPWMDriveController *p);

/**
 * @brief                    设置该功率级的在线占空比。
 * @param[in,out] p          功率级句柄，包含配置、生效参数和运行状态。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败，保留原输出和给定。
 * @note                     须满足 0 < duty < 1，且取整后的比较值位于周期内部。
 * @note                     更新硬件和在线给定，不覆盖 Config.Duty，也不解除输出封锁。
 */
Uint16 EPWMDrive_SetDuty(EPWMDriveController *p, float duty);

/**
 * @brief                    设置 Boost 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败。
 * @note                     保留按通道调用的接口，内部使用同一份句柄和 EPWMDrive_SetDuty 流程。
 */
Uint16 EPWM1_SetDuty(float duty);

/**
 * @brief                    设置 LLC 的在线占空比。
 * @param[in] duty           占空比比例值，例如 0.5f 表示 50%。
 * @return                   1：更新成功；0：更新失败。
 * @note                     内部调用 EPWMDrive_SetDuty，返回值含义相同。
 */
Uint16 EPWM2_SetDuty(float duty);

#endif /* APP_APP_LIBRARIES_EPWM_DRIVE_H_ */
