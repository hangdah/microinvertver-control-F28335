/**
 * @file    sfra.c
 * @brief   轻量单频正交解调扫频（SFRA）核心实现：片内旋转正弦注入、I/Q 相关累加与极简串口交互。
 * @author  dah
 */

#include "sfra.h"

#if SFRA_ENABLE

#include <math.h>
#include <stdint.h>

#define SFRA_RX_BUF_SIZE            64U                         // 单行 ASCII 指令接收缓冲区长度
#define SFRA_PI_MAX_DTHETA          3.1415926f                  // 奈奎斯特上限（pi rad/sample）

// 静态句柄；接入具体环路前须按被测物理量调整 MaxAmp（默认 0.05 对应占空比/调制度小信号）。
static SFRAController sfra_controller =
{
    {
        SCIA_DEFAULT_BAUD,                                      // 默认 115200 bps
        0.05f                                                   // 默认安全幅值上限，按待测环路修改
    },
    {0}
};

static char sfra_rx_buf[SFRA_RX_BUF_SIZE];                      // 主循环串口指令行缓冲
static Uint16 sfra_rx_len = 0U;                                 // 当前已接收字节数

static void SFRA_ProcessLine(SFRAController *p, const char *line);
static void SFRA_SendResult(const SFRAController *p);
static void SFRA_SendFloatSci(float value);
static Uint16 SFRA_ParseFloat(const char **cursor, float *out);
static Uint16 SFRA_ParseUint32(const char **cursor, Uint32 *out);

// 高频 ISR 路径调用的函数放入片内 RAM 运行，避免 Flash 等待周期拖慢控制中断。
#pragma CODE_SECTION(GetSFRAHandle, ".TI.ramfunc")
#pragma CODE_SECTION(SFRA_Stop, ".TI.ramfunc")
#pragma CODE_SECTION(SFRA_Inject, ".TI.ramfunc")
#pragma CODE_SECTION(SFRA_Collect, ".TI.ramfunc")

/**
 * @brief 获取 SFRA 模块的静态句柄。
 * @return 静态对象 sfra_controller 的地址，初始化、主循环与目标控制中断共用。
 */
SFRAController *GetSFRAHandle(void)
{
    return &sfra_controller;
}

/**
 * @brief 初始化 SFRA 运行状态与 SCI-A 串口，保持停止注入状态。
 * @param[in,out] p SFRA 句柄，清零运行标志与累加器，并按 Config.BaudRate 初始化 SCI-A。
 * @return 无。
 */
void SFRA_Init(SFRAController *p)
{
    p->State.Running = 0U;
    p->State.Done = 0U;
    p->State.Amp = 0.0f;
    p->State.CosStep = 1.0f;
    p->State.SinStep = 0.0f;
    p->State.SinVal = 0.0f;
    p->State.CosVal = 1.0f;
    p->State.SettleSamples = 0UL;
    p->State.MeasureSamples = 0UL;
    p->State.SampleCount = 0UL;
    p->State.Measuring = 0U;
    p->State.SumXI = 0.0f;
    p->State.SumXQ = 0.0f;
    p->State.SumYI = 0.0f;
    p->State.SumYQ = 0.0f;
    sfra_rx_len = 0U;

    SCIA_Init(p->Config.BaudRate);
    p->State.Initialized = 1U;
}

/**
 * @brief 立即停止当前频点注入与采集，并清除完成标志。
 * @param[in,out] p SFRA 句柄，清除 Running、Done 与当前注入幅值。
 * @return 无。
 */
void SFRA_Stop(SFRAController *p)
{
    p->State.Running = 0U;
    p->State.Done = 0U;
    p->State.Amp = 0.0f;
}

/**
 * @brief 在待测控制点叠加当前拍单频正弦扰动；未运行扫频时直接返回原值。
 * @param[in] p SFRA 句柄，读取 Running、Amp 与当前拍 SinVal。
 * @param[in] value 原控制量或参考量。
 * @return 叠加小信号正弦扰动后的值。
 */
float SFRA_Inject(const SFRAController *p, float value)
{
    if (p->State.Running == 0U)
    {
        return value;
    }

    return value + p->State.Amp * p->State.SinVal;
}

/**
 * @brief 使用与本拍 SFRA_Inject 相同的相位对 (x, y) 做正交累加，并推进相位与拍数计数。
 * @param[in,out] p SFRA 句柄，更新正交累加器、正余弦旋转状态与完成标志。
 * @param[in] x 本拍激励或误差信号。
 * @param[in] y 本拍响应或反馈信号。
 * @return 无。
 */
void SFRA_Collect(SFRAController *p, float x, float y)
{
    float s;
    float c;
    float sNext;
    float cNext;
    float norm;

    if (p->State.Running == 0U)
    {
        return;
    }

    s = p->State.SinVal;
    c = p->State.CosVal;

    if (p->State.Measuring == 0U)
    {
        // 稳定等待阶段：仅注入不累加，等待被测对象渡过暂态。
        p->State.SampleCount++;
        if (p->State.SampleCount >= p->State.SettleSamples)
        {
            p->State.SampleCount = 0UL;
            p->State.Measuring = 1U;
        }
    }
    else
    {
        // 积分测量阶段：单频正交相关累加，满整周期拍数后停机并通知后台。
        p->State.SumXI += x * c;
        p->State.SumXQ += x * s;
        p->State.SumYI += y * c;
        p->State.SumYQ += y * s;

        p->State.SampleCount++;
        if (p->State.SampleCount >= p->State.MeasureSamples)
        {
            p->State.Running = 0U;
            p->State.Done = 1U;
            return;
        }
    }

    // 旋转矩阵推进相位至下一拍，并用一步牛顿近似维持单位幅值防长积分漂移。
    sNext = s * p->State.CosStep + c * p->State.SinStep;
    cNext = c * p->State.CosStep - s * p->State.SinStep;
    norm = 1.5f - 0.5f * (sNext * sNext + cNext * cNext);
    p->State.SinVal = sNext * norm;
    p->State.CosVal = cNext * norm;
}

/**
 * @brief 主循环非阻塞后台服务：解析 MATLAB 串口指令并回传已完成的单频点正交均值。
 * @param[in,out] p SFRA 句柄，接收单点配置或停止命令，并在 Done 置位时发送结果帧。
 * @return 无。
 */
void SFRA_BackgroundTask(SFRAController *p)
{
    Uint16 rxByte;

    // 1. 排空 SCI-A 接收 FIFO，按行组装上位机命令，无数据时立即返回不阻塞。
    while (SCIA_TryReceiveByte(&rxByte) != 0U)
    {
        if ((rxByte == (Uint16)'\n') || (rxByte == (Uint16)'\r'))
        {
            if (sfra_rx_len > 0U)
            {
                sfra_rx_buf[sfra_rx_len] = '\0';
                SFRA_ProcessLine(p, sfra_rx_buf);
                sfra_rx_len = 0U;
            }
        }
        else if (sfra_rx_len < (SFRA_RX_BUF_SIZE - 1U))
        {
            sfra_rx_buf[sfra_rx_len++] = (char)rxByte;
        }
        else
        {
            // 单行超长时丢弃本行，等待下一换行符重新对齐。
            sfra_rx_len = 0U;
        }
    }

    // 2. 单频点积分完成后 ISR 已置 Running=0，后台可无锁读取并回传结果。
    if (p->State.Done != 0U)
    {
        SFRA_SendResult(p);
        p->State.Done = 0U;
    }
}

/**
 * @brief 解析单行上位机指令："S"/"STOP" 急停，或 "<dTheta>,<amp>,<settleN>,<measN>" 启动单频点测量。
 * @param[in,out] p SFRA 句柄，预计算步进三角系数并无锁启动单频点测量。
 * @param[in] line 以空字符结尾的 ASCII 指令行。
 * @return 无。
 */
static void SFRA_ProcessLine(SFRAController *p, const char *line)
{
    const char *cursor = line;
    float dTheta;
    float amp;
    Uint32 settleN;
    Uint32 measN;

    // 首字符为 'S' 或 's' 时视为立即停止指令。
    if ((line[0] == 'S') || (line[0] == 's'))
    {
        SFRA_Stop(p);
        return;
    }

    // 依次解析四个逗号分隔参数：dTheta, amp, settleN, measN。
    if ((SFRA_ParseFloat(&cursor, &dTheta) == 0U) || (*cursor != ','))
    {
        return;
    }
    cursor++;
    if ((SFRA_ParseFloat(&cursor, &amp) == 0U) || (*cursor != ','))
    {
        return;
    }
    cursor++;
    if ((SFRA_ParseUint32(&cursor, &settleN) == 0U) || (*cursor != ','))
    {
        return;
    }
    cursor++;
    if (SFRA_ParseUint32(&cursor, &measN) == 0U)
    {
        return;
    }

    // 校验相步进在奈奎斯特范围内且积分拍数有效。
    if ((dTheta <= 0.0f) || (dTheta >= SFRA_PI_MAX_DTHETA) || (measN == 0UL))
    {
        return;
    }

    // 注入幅值安全钳位在 [0, Config.MaxAmp]，防止上位机误输大值冲击功率级。
    if (amp < 0.0f)
    {
        amp = 0.0f;
    }
    else if (amp > p->Config.MaxAmp)
    {
        amp = p->Config.MaxAmp;
    }

    // 先停机再更新全部参数，最后置 Running=1，保证与高频 ISR 间无锁一致。
    p->State.Running = 0U;
    p->State.Done = 0U;
    p->State.Amp = amp;
    p->State.CosStep = (float)cos(dTheta);
    p->State.SinStep = (float)sin(dTheta);
    p->State.SinVal = 0.0f;
    p->State.CosVal = 1.0f;
    p->State.SettleSamples = settleN;
    p->State.MeasureSamples = measN;
    p->State.SampleCount = 0UL;
    p->State.Measuring = (settleN == 0UL) ? 1U : 0U;
    p->State.SumXI = 0.0f;
    p->State.SumXQ = 0.0f;
    p->State.SumYI = 0.0f;
    p->State.SumYQ = 0.0f;
    p->State.Running = 1U;
}

/**
 * @brief 将本频点四个正交累加值除以 MeasureSamples 归一化，并按 "R,XI,XQ,YI,YQ\r\n" 发送。
 * @param[in] p SFRA 句柄，读取 SumXI/SumXQ/SumYI/SumYQ 与 MeasureSamples。
 * @return 无。
 */
static void SFRA_SendResult(const SFRAController *p)
{
    float invN = 1.0f / (float)p->State.MeasureSamples;

    SCIA_SendByte((Uint16)'R');
    SCIA_SendByte((Uint16)',');
    SFRA_SendFloatSci(p->State.SumXI * invN);
    SCIA_SendByte((Uint16)',');
    SFRA_SendFloatSci(p->State.SumXQ * invN);
    SCIA_SendByte((Uint16)',');
    SFRA_SendFloatSci(p->State.SumYI * invN);
    SCIA_SendByte((Uint16)',');
    SFRA_SendFloatSci(p->State.SumYQ * invN);
    SCIA_SendString("\r\n");
}

/**
 * @brief 以轻量 6 位有效数字科学计数法（如 -1.23456e-03）发送单精度浮点数，不依赖 stdio。
 * @param[in] value 待发送浮点值。
 * @return 无。
 */
static void SFRA_SendFloatSci(float value)
{
    int16_t exp10 = 0;
    Uint32 scaled;
    Uint32 divisor;
    Uint16 absExp;
    Uint16 i;

    Uint16 isNeg = 0U;

    if (value < 0.0f)
    {
        isNeg = 1U;
        value = -value;
    }

    // 过滤零、极小值及 NaN/Inf，避免下方归一化循环死锁。
    if ((value < 1.0e-35f) || !(value < 1.0e35f))
    {
        SCIA_SendString("0.00000e+00");
        return;
    }

    if (isNeg != 0U)
    {
        SCIA_SendByte((Uint16)'-');
    }

    // 将尾数归一化到 [1.0, 10.0) 区间，同时记录十进制指数。
    while (value >= 10.0f)
    {
        value *= 0.1f;
        exp10++;
    }
    while (value < 1.0f)
    {
        value *= 10.0f;
        exp10--;
    }

    // 四舍五入为 6 位有效整数（100000 ~ 999999），处理进位到 1000000 的边界。
    scaled = (Uint32)(value * 100000.0f + 0.5f);
    if (scaled >= 1000000UL)
    {
        scaled = 100000UL;
        exp10++;
    }

    SCIA_SendByte((Uint16)('0' + (scaled / 100000UL)));
    SCIA_SendByte((Uint16)'.');
    scaled %= 100000UL;

    divisor = 10000UL;
    for (i = 0U; i < 5U; i++)
    {
        SCIA_SendByte((Uint16)('0' + (scaled / divisor)));
        scaled %= divisor;
        divisor /= 10UL;
    }

    SCIA_SendByte((Uint16)'e');
    if (exp10 < 0)
    {
        SCIA_SendByte((Uint16)'-');
        absExp = (Uint16)(-exp10);
    }
    else
    {
        SCIA_SendByte((Uint16)'+');
        absExp = (Uint16)exp10;
    }
    SCIA_SendByte((Uint16)('0' + (absExp / 10U)));
    SCIA_SendByte((Uint16)('0' + (absExp % 10U)));
}

/**
 * @brief 轻量解析十进制浮点字符串（支持符号、小数点与可选 e/E 指数），并推进游标指针。
 * @param[in,out] cursor 输入起始指针，返回解析结束后的下一字符位置。
 * @param[out] out 解析得到的单精度浮点数。
 * @return 1U 表示解析成功，0U 表示格式无效。
 */
static Uint16 SFRA_ParseFloat(const char **cursor, float *out)
{
    const char *s = *cursor;
    float sign = 1.0f;
    float val = 0.0f;
    float fracScale = 0.1f;
    Uint16 hasDigit = 0U;
    int16_t expSign = 1;
    int16_t expVal = 0;

    while (*s == ' ')
    {
        s++;
    }
    if (*s == '-')
    {
        sign = -1.0f;
        s++;
    }
    else if (*s == '+')
    {
        s++;
    }

    while ((*s >= '0') && (*s <= '9'))
    {
        val = val * 10.0f + (float)(*s - '0');
        hasDigit = 1U;
        s++;
    }

    if (*s == '.')
    {
        s++;
        while ((*s >= '0') && (*s <= '9'))
        {
            val += (float)(*s - '0') * fracScale;
            fracScale *= 0.1f;
            hasDigit = 1U;
            s++;
        }
    }

    if (hasDigit == 0U)
    {
        return 0U;
    }

    // 支持 MATLAB 科学计数法输出（如 1.2566e-04）。
    if ((*s == 'e') || (*s == 'E'))
    {
        s++;
        if (*s == '-')
        {
            expSign = -1;
            s++;
        }
        else if (*s == '+')
        {
            s++;
        }

        while ((*s >= '0') && (*s <= '9'))
        {
            if (expVal < 38)
            {
                expVal = (int16_t)(expVal * 10 + (*s - '0'));
            }
            s++;
        }

        if (expSign > 0)
        {
            while (expVal > 0)
            {
                val *= 10.0f;
                expVal--;
            }
        }
        else
        {
            while (expVal > 0)
            {
                val *= 0.1f;
                expVal--;
            }
        }
    }

    *out = sign * val;
    *cursor = s;
    return 1U;
}

/**
 * @brief 轻量解析无符号十进制整数字符串，并推进游标指针。
 * @param[in,out] cursor 输入起始指针，返回解析结束后的下一字符位置。
 * @param[out] out 解析得到的 32 位无符号整数。
 * @return 1U 表示解析成功，0U 表示格式无效。
 */
static Uint16 SFRA_ParseUint32(const char **cursor, Uint32 *out)
{
    const char *s = *cursor;
    Uint32 val = 0UL;
    Uint16 hasDigit = 0U;

    while (*s == ' ')
    {
        s++;
    }

    while ((*s >= '0') && (*s <= '9'))
    {
        val = val * 10UL + (Uint32)(*s - '0');
        hasDigit = 1U;
        s++;
    }

    if (hasDigit == 0U)
    {
        return 0U;
    }

    *out = val;
    *cursor = s;
    return 1U;
}

#endif /* SFRA_ENABLE */
