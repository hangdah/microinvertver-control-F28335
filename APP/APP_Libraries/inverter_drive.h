/**
 * @file    inverter_drive.h
 * @brief   ePWM3/ePWM4 逆变器句柄、调制模式及驱动控制接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_INVERTER_DRIVE_H_
#define APP_APP_LIBRARIES_INVERTER_DRIVE_H_

#include "DSP2833x_Device.h"
#include "epwm.h"

// 数组容量属于编译期常量；其余调参集中在句柄的 Config 中。
#define INVERTER_SINE_TABLE_POINTS 1000U

// 模式决定表值格式和更新算法；载波相位按一次性同步方案固定相差约 180°。
typedef enum
{
    INVERTER_MODULATION_UNIPOLAR = 0,                           // 普通单极性，ePWM4 按半周固定电平
    INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ                    // 单极性倍频，反相载波
} InverterModulationMode;

// 待应用配置：修改后须关闭中断、冻结时基并重新初始化。
typedef struct
{
    float CPUFrequencyHz;                                       // 与实际系统时钟一致，本字段不修改 PLL
    float PWMFrequencyHz;                                       // 载波频率，同时作为查表更新频率
    float SineFrequencyHz;                                      // 应满足 PWMFrequencyHz / 1000
    float ModulationIndex;                                      // 开环调制度
    float EPWM3DeadTimeUs;                                      // ePWM3 双沿死区，单位 us
    float EPWM4DeadTimeUs;                                      // ePWM4 双沿死区，单位 us
    float StartupDelayMs;                                       // 自动启动等待时间，单位 ms
    float ModulationMax;                                        // 普通单极性的正负调制限幅
    float DutyMin;                                              // 倍频模式的占空比下限
    float DutyMax;                                              // 倍频模式的占空比上限
    InverterModulationMode ModulationMode;                      // 初始化时选择调制方式
} InverterConfig;

// 已换算的计数、实际频率及生效模式，供运行和调试观察，不直接修改。
typedef struct
{
    Uint16 TBPRD;                                               // 两路共用的增减计数周期值
    Uint16 EPWM3DeadTime;                                       // 已换算的 TBCLK 计数
    Uint16 EPWM4DeadTime;                                       // ePWM4 双沿死区的 TBCLK 计数
    Uint16 StartupDelayTicks;                                   // 已换算的启动等待中断次数
    float FrequencyHz;                                          // TBPRD 取整后的实际载波频率
    float SineFrequencyHz;                                      // 实际载波频率 / 查表点数
    InverterModulationMode ModulationMode;                      // 当前已生效模式
    float ModulationMax;                                        // 初始化时保存的生效限幅，ISR 不读取待应用配置
    float DutyMin;                                              // 当前生效的倍频占空比下限
    float DutyMax;                                              // 当前生效的倍频占空比上限
} InverterPwmValues;

// 前台与 ISR 共享状态，volatile 保证程序每次实际读取字段值。
typedef struct
{
    volatile Uint16 Index;                                      // 下一次更新读取的正弦表位置
    volatile Uint16 StartupTicks;                               // 等待阶段累计的 50 kHz 步进次数
    volatile Uint16 Running;                                    // 1：允许查表更新；0：停止更新
    volatile Uint16 AutoStart;                                  // 1：等待自动启动；停机后清零，不自行恢复
    volatile Uint16 Initialized;                                // 1：已完成初始化；0：未初始化
    volatile float AmplitudeScale;                              // Timer1 给定的正弦幅值比例，0～1
} InverterRunState;

// 一个逆变桥使用一份句柄，配置、前台和 ISR 共享此对象。
typedef struct
{
    InverterConfig Config;                                      // 待应用配置；修改后须冻结时基并重新初始化
    InverterPwmValues PWM;                                      // 计算结果及当前生效参数，不应直接修改
    InverterRunState State;                                     // 前台与中断共享的运行状态
    float SineTable[INVERTER_SINE_TABLE_POINTS];                // 初始化时生成的整周期调制表
} InverterController;

/**
 * @brief                    获取当前绑定的逆变器句柄。
 * @return                   当前绑定的逆变器句柄。
 * @note                     不执行初始化或动态内存分配；默认对象具有静态存储期。
 */
InverterController *GetInverterHandle(void);

/**
 * @brief                    根据 Config 初始化逆变器 PWM 和正弦表，不启用 ePWM 中断。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     调用前须关闭中断并冻结时基；使用当前 Config，不恢复默认值。
 * @note                     传入的句柄须在初始化及运行期间始终有效。
 * @note                     初始化后仍封锁输出，禁止自动启动。
 */
void Inverter_Init(InverterController *p);

// 从零幅值启动逆变桥，返回 0 表示载波同步未就绪。
Uint16 Inverter_Start(InverterController *p);

/**
 * @brief                    封锁 ePWM3/4 输出并取消自动启动。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留时基，停止查表更新并预置零幅值。
 */
void Inverter_Disable(InverterController *p);

/**
 * @brief                    等待启动计数满足条件后，从正弦表起点启动逆变器。
 * @param[in,out] p          逆变器句柄，包含配置、生效参数和运行状态。
 * @return                   无。
 * @note                     保留原开环启动逻辑，当前主循环不调用。
 */
void Inverter_BackgroundTask(InverterController *p);

/**
 * @brief                    逆变器 50 kHz 周期步进：检测逆变桥 OST，运行时逐点查表更新两桥臂 PWM。
 * @param[in,out] p          逆变器句柄，读取幅值比例与正弦表，推进查表索引并更新 ePWM3/4 比较值。
 * @return                   无。
 * @note                     由同频 50 kHz 的 ADC_SEQ2_IRQn() 调用，不再使用 ePWM3 中断。
 */
void Inverter_Step(InverterController *p);

/**
 * @brief                    按已生效调制模式将归一化有符号调制度 m（-1～1）限幅并写入 ePWM3/4。
 * @param[in] p              逆变器句柄，读取已生效的调制模式、周期与限幅参数。
 * @param[in] modulation     闭环输出的归一化有符号调制度 m。
 * @return                   无。
 */
void Inverter_SetModulation(InverterController *p, float modulation);

#endif /* APP_APP_LIBRARIES_INVERTER_DRIVE_H_ */
