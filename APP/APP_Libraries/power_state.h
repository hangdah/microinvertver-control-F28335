/**
 * @file    power_state.h
 * @brief   整机五态机状态枚举、启动模式、句柄及调度接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_POWER_STATE_H_
#define APP_APP_LIBRARIES_POWER_STATE_H_

#include "DSP2833x_Device.h"

typedef enum
{
    MICRO_STATE_INIT,                       // 上电初始化
    MICRO_STATE_WAIT,                       // 等待起机条件连续满足
    MICRO_STATE_RISE,                       // 三级依次软启动
    MICRO_STATE_RUN,                        // 运行，三级保持运行目标
    MICRO_STATE_ERR                         // 急停锁定或故障态，保持全封锁，须按复位键退出
} MicroinverterState;

typedef enum
{
    RISE_OPEN_LOOP = 0,                     // 开环，按时间推进三级斜坡
    RISE_CLOSED_LOOP,                       // 闭环软启动（支持单 Boost 电流环及方案一两级解耦三层闭环软启动）
    RISE_DIRECT = 2                         // 等待结束后按目标值直接启动三级
} MicroinverterRiseMode;

// 顺序同时对应 RampTicks 和 Ref 的数组下标。
typedef enum
{
    RISE_BOOST = 0,
    RISE_LLC,
    RISE_INVERTER,
    RISE_STEP_COUNT
} MicroinverterRiseStep;

// 等待和斜坡时间以 Timer1 的 5 ms 中断为一拍，LLC 周期以 TBCLK 计数。
typedef struct
{
    MicroinverterRiseMode RiseMode;         // 停机时选择开环、闭环或直接启动
    Uint16 CalibDelayTicks;                 // 上电后等待预充与前端稳定的拍数，随后启动 20 ms 零偏自校准
    Uint16 WaitTicks;                       // 起机等待拍数
    Uint16 RampTicks[RISE_STEP_COUNT];      // 各级斜坡所需拍数，至少为 1 拍
    float RampStep[RISE_STEP_COUNT];        // 初始化时按拍数换算的每拍归一化增量
    Uint16 LLCStartTBPRD;                   // LLC 倍频启动时的周期计数
    Uint16 LLCDeltaTBPRD;                   // LLC 目标周期与启动周期的差值
} MicroinverterStateMConfig;

typedef struct
{
    MicroinverterState StateM;
    MicroinverterRiseStep RiseStep;
    Uint16 RunEnable;                       // 置 0 正常停机，恢复为 1 后重新等待
    Uint16 StopRequest;                     // 急停请求：由 KEY2 置 1，状态机全封锁并切入 ERR 锁定态
    Uint16 ResetRequest;                    // 复位请求：由 KEY3 置 1，状态机全封锁并回到 INIT 重校零偏
    Uint16 WaitTicks;
    Uint16 StepTicks;
    float Ref[RISE_STEP_COUNT];             // 各级软启动进度，范围 0～1
    float BoostIRefStart;                   // 单电流环闭环软启动切入瞬间的起始电感电流给定，A
    float BoostV75Start;                    // 两级解耦闭环软启动切入瞬间的起始 V_75 电压给定，V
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

// 每 5 ms 调度一次当前状态，按模式依次使能 Boost、LLC 和逆变器。
void Microinverter_StateM(MicroinverterStateMController *p);

// KEY1 启动请求：仅在 WAIT 态下置位 RunEnable。
void Microinverter_StateM_RequestStart(MicroinverterStateMController *p);

// KEY2 急停请求：立即硬件封锁四路 PWM 并锁定在 ERR 态，单向只停不开。
void Microinverter_StateM_EmergencyStop(MicroinverterStateMController *p);

// KEY3 复位请求：安全全封锁停机并回到 INIT 重新执行零偏自校准，完成后停在 WAIT 等待启动。
void Microinverter_StateM_RequestReset(MicroinverterStateMController *p);

#endif /* APP_APP_LIBRARIES_POWER_STATE_H_ */
