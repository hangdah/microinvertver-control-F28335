/**
 * @file    sci.h
 * @brief   SCI-A 轮询串口通信（GPIO35/GPIO36）与调试缓存接口声明。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_SCI_H_
#define APP_APP_LIBRARIES_SCI_H_

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "power_config.h"

#ifndef SCI_COMM_ENABLE
#define SCI_COMM_ENABLE         POWER_CFG_SCI_COMM_ENABLE
#endif

#if SCI_COMM_ENABLE

#define SCIA_LSPCLK_HZ          POWER_CFG_SCI_LSPCLK_HZ         // 低速外设时钟 LSPCLK，统一来自 power_config.h
#define SCIA_DEFAULT_BAUD       POWER_CFG_SCI_DEFAULT_BAUD      // 默认串口波特率，统一来自 power_config.h
#define SCIA_DEBUG_UPDATE_DIV   POWER_CFG_SCI_DEBUG_UPDATE_DIV  // 波形调试默认分频系数，统一来自 power_config.h

/**
 * @brief SCI 波形调试数据对象（与 SFRA 互斥使用，避免同一串口输出帧混杂）。
 * @note  ISR 只更新快照和请求标志，字符串转换与发送由后台任务完成。
 */
typedef struct
{
    volatile float data_1;
    volatile float data_2;
    volatile float data_3;
    volatile float data_4;

    volatile Uint16 Request;
    Uint16 Prescaler;
    Uint16 UpdateDiv;
    volatile Uint16 DroppedFrames;
} SCIA_Debug;

extern SCIA_Debug SCIA_Debug_1;

/**
 * @brief 初始化 SCI-A（8N1、收发 FIFO 轮询模式，不启用 SCI 中断）。
 * @param[in] baud 通信波特率，bps（如 115200UL）。
 * @return 无。
 */
void SCIA_Init(Uint32 baud);

/**
 * @brief 通过 SCI-A 发送单个字节（TX FIFO 满时轮询等待空位）。
 * @param[in] data 待发送字节（仅使用低 8 位）。
 * @return 无。
 */
void SCIA_SendByte(Uint16 data);

/**
 * @brief 通过 SCI-A 发送以空字符结尾的字符串。
 * @param[in] message 待发送字符串首地址。
 * @return 无。
 */
void SCIA_SendString(const char *message);

/**
 * @brief 非阻塞读取一个 SCI-A 接收字节；检测到硬件接收错误或 FIFO 溢出时自动软复位恢复。
 * @param[out] data 读取成功时写入接收到的 8 位字节。
 * @return 1U 表示读取成功，0U 表示当前无有效数据或刚完成异常恢复。
 */
Uint16 SCIA_TryReceiveByte(Uint16 *data);

/**
 * @brief 初始化 SCI 波形调试对象。
 * @param[out] p_debug 调试对象句柄。
 * @param[in] updateDiv 采集分频系数。
 * @return 无。
 */
void SCIA_Debug_Init(SCIA_Debug *p_debug, Uint16 updateDiv);

/**
 * @brief 在 ADC ISR 中分频保存一帧 4 通道调试数据快照。
 * @param[in,out] p_debug 调试对象句柄。
 * @param[in] data_1 通道 1 浮点值。
 * @param[in] data_2 通道 2 浮点值。
 * @param[in] data_3 通道 3 浮点值。
 * @param[in] data_4 通道 4 浮点值。
 * @return 无。
 */
void SCIA_Debug_Capture(SCIA_Debug *p_debug,
                        float data_1,
                        float data_2,
                        float data_3,
                        float data_4);

/**
 * @brief 在主循环后台将数据快照转换为 CSV 字符串并通过 SCI-A 发送。
 * @param[in,out] p_debug 调试对象句柄。
 * @return 无。
 */
void SCIA_Debug_Service(SCIA_Debug *p_debug);

#endif /* SCI_COMM_ENABLE */

#endif /* APP_APP_LIBRARIES_SCI_H_ */
