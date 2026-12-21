/*
 * microinverter_stateM.h
 * 整机五态调度。软启动给定为归一化进度，不直接驱动 PWM。
 */

#ifndef APP_APP_LIBRARIES_MICROINVERTER_STATEM_H_
#define APP_APP_LIBRARIES_MICROINVERTER_STATEM_H_

#include "DSP2833x_Device.h"

typedef enum
{
    MICRO_STATE_INIT,                       // 上电初始化
    MICRO_STATE_WAIT,                       // 等待起机条件连续满足
    MICRO_STATE_RISE,                       // 三级依次软启动
    MICRO_STATE_RUN,                        // 运行，实际输出仍封锁
    MICRO_STATE_ERR                         // 预留，当前无进入路径
} MicroinverterState;

typedef enum
{
    RISE_OPEN_LOOP = 0,                     // 开环，按时间推进
    RISE_CLOSED_LOOP                        // 闭环，预留
} MicroinverterRiseMode;

// 顺序同时对应 RampTicks 和 Ref 的数组下标。
typedef enum
{
    RISE_BOOST = 0,
    RISE_LLC,
    RISE_INVERTER,
    RISE_STEP_COUNT
} MicroinverterRiseStep;

// 时间参数均以 Timer1 的 5 ms 中断为一拍。
typedef struct
{
    MicroinverterRiseMode RiseMode;         // 起机前选择开环或闭环
    Uint16 WaitTicks;                       // 起机等待拍数
    Uint16 RampTicks[RISE_STEP_COUNT];      // 各级斜坡所需拍数，至少为 1 拍
    float RampStep[RISE_STEP_COUNT];        // 初始化时按拍数换算的每拍归一化增量
} MicroinverterStateMConfig;

typedef struct
{
    MicroinverterState StateM;
    MicroinverterRiseStep RiseStep;
    Uint16 RunEnable;                       // 置 0 正常停机，恢复为 1 后重新等待
    Uint16 WaitTicks;
    Uint16 StepTicks;
    float Ref[RISE_STEP_COUNT];             // 各级软启动进度，范围 0～1
} MicroinverterStateMRunState;

typedef struct
{
    MicroinverterStateMConfig Config;
    volatile MicroinverterStateMRunState State;
} MicroinverterStateMController;

// 获取整机独立静态句柄，CCS 中可直接观察 microinverter_stateM。
MicroinverterStateMController *GetMicroinverterStateMHandle(void);

// 在三级驱动初始化后、开放中断前调用一次。
void Microinverter_StateM_Init(MicroinverterStateMController *p);

// 每 5 ms 调度一次当前状态，不使能实际输出。
void Microinverter_StateM(MicroinverterStateMController *p);

#endif /* APP_APP_LIBRARIES_MICROINVERTER_STATEM_H_ */
