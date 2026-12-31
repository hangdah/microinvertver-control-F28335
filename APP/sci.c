/**
 * @file    sci.c
 * @brief   SCI-A 轮询串口驱动（GPIO35 发送、GPIO36 接收）与可选波形调试输出实现。
 * @author  dah
 */

#include "sci.h"
#include "led.h"
#include <stdint.h>

#if SCI_COMM_ENABLE

#define SCIA_DEBUG_BUFFER_SIZE      64U
#define SCIA_FIXED_MAX_VALUE        9999.999f
#define SCIA_FIXED_SCALE            1000.0f

SCIA_Debug SCIA_Debug_1;

static void SCIA_InitGpio(void);
static Uint16 SCIA_AppendUnsigned(char *buffer, Uint16 index, Uint32 value);
static Uint16 SCIA_AppendFixed3(char *buffer, Uint16 index, float value);

/**
 * @brief 初始化 SCI-A，配置为 8 位数据、无校验、1 位停止位及收发 FIFO 轮询模式。
 * @param[in] baud 通信波特率（bps），分频结果须在 16 位寄存器范围内。
 * @return 无。
 */
void SCIA_Init(Uint32 baud)
{
    Uint32 baudRegister;
    Uint32 baudDivisor;

    // 使用四舍五入计算 BRR，减小高波特率下的分频误差。
    baudDivisor = 8UL * baud;
    baudRegister = ((SCIA_LSPCLK_HZ + (baudDivisor / 2UL)) / baudDivisor) - 1UL;

    // 使能 SCI-A 外设时钟并配置对应 GPIO。
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.SCIAENCLK = 1;
    EDIS;
    SCIA_InitGpio();

    // 配置期间保持 SCI 处于软件复位状态（SWRESET = 0），配置 8N1 且关闭中断。
    SciaRegs.SCICTL1.all = 0x0003;
    SciaRegs.SCICCR.all = 0x0007;
    SciaRegs.SCICTL2.all = 0x0000;

    // 根据 37.5 MHz 低速外设时钟写入波特率寄存器。
    SciaRegs.SCIHBAUD = (Uint16)((baudRegister >> 8) & 0x00FFUL);
    SciaRegs.SCILBAUD = (Uint16)(baudRegister & 0x00FFUL);

    // 启用收发 FIFO 增强模式，不启用 SCI 中断以免抢占 50 kHz 控制中断。
    SciaRegs.SCIFFTX.all = 0xE040;
    SciaRegs.SCIFFRX.all = 0x204F;
    SciaRegs.SCIFFCT.all = 0x0000;

    // 使能收发功能并退出软件复位（SWRESET = 1）。
    SciaRegs.SCICTL1.all = 0x0023;
}

/**
 * @brief 通过 SCI-A 发送一个字节，TX FIFO 满时轮询等待硬件移出空位。
 * @param[in] data 待发送字节（仅使用低 8 位）。
 * @return 无。
 */
void SCIA_SendByte(Uint16 data)
{
    // FIFO 满（16 级）时等待硬件移出数据。
    while (SciaRegs.SCIFFTX.bit.TXFFST == 16U)
    {
    }

    SciaRegs.SCITXBUF = data & 0x00FFU;
}

/**
 * @brief 通过 SCI-A 发送以空字符结尾的字符串。
 * @param[in] message 待发送字符串首地址。
 * @return 无。
 */
void SCIA_SendString(const char *message)
{
    Uint16 index = 0U;

    while (message[index] != '\0')
    {
        SCIA_SendByte((Uint16)message[index]);
        index++;
    }
}

/**
 * @brief 非阻塞读取一个 SCI-A 接收字节；检测到帧错/溢出等硬件错误时自动软复位恢复接收通道。
 * @param[out] data 读取成功时写入接收到的 8 位字节。
 * @return 1U 表示读取成功，0U 表示当前无有效数据或刚完成接收错误恢复。
 */
Uint16 SCIA_TryReceiveByte(Uint16 *data)
{
    // F28335 SCI 在发生 FE/OE/PE/BRKDT 时置位 RXERROR 并锁死接收器，须执行 SWRESET 恢复。
    if ((SciaRegs.SCIRXST.bit.RXERROR != 0U) || (SciaRegs.SCIFFRX.bit.RXFFOVF != 0U))
    {
        SciaRegs.SCICTL1.bit.SWRESET = 0;
        SciaRegs.SCICTL1.bit.SWRESET = 1;
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
        SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
        return 0U;
    }

    if (SciaRegs.SCIFFRX.bit.RXFFST == 0U)
    {
        return 0U;
    }

    // SCIRXBUF 高位包含 FIFO 错误状态，仅保留低 8 位数据。
    *data = SciaRegs.SCIRXBUF.all & 0x00FFU;
    return 1U;
}

/**
 * @brief 初始化 SCI 波形调试对象并设置分频系数。
 * @param[out] p_debug 调试对象句柄，清零快照、请求标志与丢帧计数。
 * @param[in] updateDiv 采样捕获分频系数。
 * @return 无。
 */
void SCIA_Debug_Init(SCIA_Debug *p_debug, Uint16 updateDiv)
{
    p_debug->data_1 = 0.0f;
    p_debug->data_2 = 0.0f;
    p_debug->data_3 = 0.0f;
    p_debug->data_4 = 0.0f;
    p_debug->Request = 0U;
    p_debug->Prescaler = 0U;
    p_debug->DroppedFrames = 0U;

    p_debug->UpdateDiv = updateDiv;
}

/**
 * @brief 在 ADC ISR 中分频保存一帧 4 通道调试数据快照。
 * @param[in,out] p_debug 调试对象句柄，更新快照并置位 Request 标志。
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
                        float data_4)
{
    p_debug->Prescaler++;
    if (p_debug->Prescaler < p_debug->UpdateDiv)
    {
        return;
    }
    p_debug->Prescaler = 0U;

    // 上一帧尚未发送完时保留原快照并累计丢帧，避免后台读取期间数据撕裂。
    if (p_debug->Request != 0U)
    {
        if (p_debug->DroppedFrames < 0xFFFFU)
        {
            p_debug->DroppedFrames++;
        }
        return;
    }

    p_debug->data_1 = data_1;
    p_debug->data_2 = data_2;
    p_debug->data_3 = data_3;
    p_debug->data_4 = data_4;

    // 全部数据写入后再置位请求标志。
    p_debug->Request = 1U;
}

/**
 * @brief 在主循环后台将数据快照转换为固定三位小数的 CSV 字符串并发送。
 * @param[in,out] p_debug 调试对象句柄，发送完成后清零 Request 标志。
 * @return 无。
 */
void SCIA_Debug_Service(SCIA_Debug *p_debug)
{
    char buffer[SCIA_DEBUG_BUFFER_SIZE];
    Uint16 index;
    float data_1;
    float data_2;
    float data_3;
    float data_4;

    if (p_debug->Request == 0U)
    {
        return;
    }

    // Request 置位期间 ISR 不覆盖快照，安全复制到局部变量。
    data_1 = p_debug->data_1;
    data_2 = p_debug->data_2;
    data_3 = p_debug->data_3;
    data_4 = p_debug->data_4;

    index = 0U;
    index = SCIA_AppendFixed3(buffer, index, data_1);
    buffer[index++] = ',';
    index = SCIA_AppendFixed3(buffer, index, data_2);
    buffer[index++] = ',';
    index = SCIA_AppendFixed3(buffer, index, data_3);
    buffer[index++] = ',';
    index = SCIA_AppendFixed3(buffer, index, data_4);
    buffer[index++] = '\r';
    buffer[index++] = '\n';
    buffer[index] = '\0';

    SCIA_SendString(buffer);
    LED6_TOGGLE;

    // 完整发送后释放快照，允许 ISR 写入下一帧。
    p_debug->Request = 0U;
}

/**
 * @brief 将无符号 32 位整数以十进制形式追加到字符串缓冲区。
 * @param[out] buffer 目标字符缓冲区。
 * @param[in] index 当前写入起始下标。
 * @param[in] value 待转换无符号整数。
 * @return 追加结束后的下一写入下标。
 */
static Uint16 SCIA_AppendUnsigned(char *buffer, Uint16 index, Uint32 value)
{
    char digits[10];
    Uint16 count = 0U;

    do
    {
        digits[count] = (char)('0' + (value % 10UL));
        value /= 10UL;
        count++;
    }
    while (value != 0UL);

    // 临时数组中的数字顺序相反，需倒序写入输出缓冲区。
    while (count > 0U)
    {
        count--;
        buffer[index] = digits[count];
        index++;
    }

    return index;
}

/**
 * @brief 将浮点数以固定三位小数格式追加到字符串缓冲区。
 * @param[out] buffer 目标字符缓冲区。
 * @param[in] index 当前写入起始下标。
 * @param[in] value 待格式化浮点值（钳位至 [-9999.999, 9999.999]）。
 * @return 追加结束后的下一写入下标。
 */
static Uint16 SCIA_AppendFixed3(char *buffer, Uint16 index, float value)
{
    int32_t scaledValue;
    Uint32 magnitude;
    Uint32 integerPart;
    Uint16 fractionPart;

    if (value > SCIA_FIXED_MAX_VALUE)
    {
        value = SCIA_FIXED_MAX_VALUE;
    }
    else if (value < -SCIA_FIXED_MAX_VALUE)
    {
        value = -SCIA_FIXED_MAX_VALUE;
    }

    // 转换成千分之一单位，并对正负数分别四舍五入。
    if (value >= 0.0f)
    {
        scaledValue = (int32_t)(value * SCIA_FIXED_SCALE + 0.5f);
    }
    else
    {
        scaledValue = (int32_t)(value * SCIA_FIXED_SCALE - 0.5f);
    }

    if (scaledValue < 0)
    {
        buffer[index++] = '-';
        magnitude = (Uint32)(-scaledValue);
    }
    else
    {
        magnitude = (Uint32)scaledValue;
    }

    integerPart = magnitude / 1000UL;
    fractionPart = (Uint16)(magnitude % 1000UL);

    index = SCIA_AppendUnsigned(buffer, index, integerPart);
    buffer[index++] = '.';
    buffer[index++] = (char)('0' + (fractionPart / 100U));
    buffer[index++] = (char)('0' + ((fractionPart / 10U) % 10U));
    buffer[index++] = (char)('0' + (fractionPart % 10U));

    return index;
}

/**
 * @brief 配置 SCI-A 使用的 GPIO35（SCITXDA）和 GPIO36（SCIRXDA）。
 * @return 无。
 */
static void SCIA_InitGpio(void)
{
    EALLOW;

    // 使能内部上拉，GPIO36 接收端使用异步采样。
    GpioCtrlRegs.GPBPUD.bit.GPIO36 = 0;
    GpioCtrlRegs.GPBPUD.bit.GPIO35 = 0;
    GpioCtrlRegs.GPBQSEL1.bit.GPIO36 = 3;

    // GPIO36 复用为 SCIRXDA，GPIO35 复用为 SCITXDA。
    GpioCtrlRegs.GPBMUX1.bit.GPIO36 = 1;
    GpioCtrlRegs.GPBMUX1.bit.GPIO35 = 1;

    EDIS;
}

#endif /* SCI_COMM_ENABLE */
