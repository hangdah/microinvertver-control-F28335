/**
 * @file    sfra.c
 * @brief   轻量单频正交解调扫频（SFRA）核心实现：零三角函数增量旋转注入、I/Q 累加与极简 SCI 交互。
 * @author  dah
 */

#include "sfra.h"

#if SFRA_ENABLE

#include <stdint.h>

#define SFRA_RX_BUF_SIZE            96U                         // 单行 ASCII 指令接收缓冲区长度
#define SFRA_ERR_FORMAT             1U                          // 错误码 1：命令或参数格式无效
#define SFRA_ERR_STEP               2U                          // 错误码 2：旋转步进系数 k1/k2 超出有效范围
#define SFRA_ERR_MEASN              3U                          // 错误码 3：积分拍数 measN 为 0

// 默认值统一来自 power_config.h；接入具体环路前须按注入点物理量调整 POWER_CFG_SFRA_MAX_AMP。
static SFRAController sfra_controller =
{
    {
        POWER_CFG_SFRA_BAUDRATE,                                // 默认 SCI-A 波特率，bps
        POWER_CFG_SFRA_MAX_AMP                                  // 默认安全幅值硬上限
    },
    {0}
};

static char sfra_rx_buf[SFRA_RX_BUF_SIZE];                      // 主循环串口指令行缓冲
static Uint16 sfra_rx_len = 0U;                                 // 当前已接收字节数

static void SFRA_ProcessLine(SFRAController *p, const char *line);
static void SFRA_SendResult(const SFRAController *p);
static void SFRA_SendError(Uint16 freqId, Uint16 code);
static void SFRA_SendUint16(Uint16 value);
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
    p->State.FreqId = 0U;
    p->State.Amp = 0.0f;
    p->State.OneMinusCos = 0.0f;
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
 * @brief 使用与本拍 SFRA_Inject 相同的相位对 (x, y) 做正交累加，并推进增量旋转相位与拍数计数。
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

    // 增量旋转推进相位（k1 = 1 - cos(dTheta), k2 = sin(dTheta)），避免低频时 cos(dTheta) 舍入为 1.0f。
    sNext = s - p->State.OneMinusCos * s + p->State.SinStep * c;
    cNext = c - p->State.OneMinusCos * c - p->State.SinStep * s;
    // 一步牛顿近似维持单位幅值，消除单精度浮点长积分漂移。
    norm = 1.5f - 0.5f * (sNext * sNext + cNext * cNext);
    p->State.SinVal = sNext * norm;
    p->State.CosVal = cNext * norm;
}

/**
 * @brief 主循环非阻塞后台服务：全速排空 SCI-A 接收 FIFO 解析指令，并在单频点完成时回传结果。
 * @param[in,out] p SFRA 句柄，接收握手/停机/单点测量命令，并在 Done 置位时发送结果帧。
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
            // 单行超长时丢弃本行并上报格式错，等待下一换行符重新对齐。
            sfra_rx_len = 0U;
            SFRA_SendError(0U, SFRA_ERR_FORMAT);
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
 * @brief 解析单行上位机指令："P" 握手、"S"/"STOP" 急停、"M,<id>,<k1>,<k2>,<amp>,<settleN>,<measN>" 启动测量。
 * @param[in,out] p SFRA 句柄，校验参数后无锁装载并启动单频点测量。
 * @param[in] line 以空字符结尾的 ASCII 指令行。
 * @return 无。
 */
static void SFRA_ProcessLine(SFRAController *p, const char *line)
{
    const char *cursor = line;
    Uint32 idVal = 0UL;
    Uint16 freqId = 0U;
    float k1;
    float k2;
    float amp;
    Uint32 settleN;
    Uint32 measN;

    // 1. 链路握手指令：确认串口波特率与后台轮询存活。
    if ((line[0] == 'P') || (line[0] == 'p'))
    {
        SCIA_SendString("OK,SFRA\r\n");
        return;
    }

    // 2. 立即停止指令：撤销扰动注入并回复确认。
    if ((line[0] == 'S') || (line[0] == 's'))
    {
        SFRA_Stop(p);
        SCIA_SendString("OK,STOP\r\n");
        return;
    }

    // 3. 单频点测量指令：M,<id>,<k1>,<k2>,<amp>,<settleN>,<measN>
    if (((line[0] != 'M') && (line[0] != 'm')) || (line[1] != ','))
    {
        SFRA_SendError(0U, SFRA_ERR_FORMAT);
        return;
    }
    cursor = line + 2;

    if ((SFRA_ParseUint32(&cursor, &idVal) == 0U) || (*cursor != ','))
    {
        SFRA_SendError(0U, SFRA_ERR_FORMAT);
        return;
    }
    freqId = (Uint16)idVal;
    cursor++;

    if ((SFRA_ParseFloat(&cursor, &k1) == 0U) || (*cursor != ','))
    {
        SFRA_SendError(freqId, SFRA_ERR_FORMAT);
        return;
    }
    cursor++;

    if ((SFRA_ParseFloat(&cursor, &k2) == 0U) || (*cursor != ','))
    {
        SFRA_SendError(freqId, SFRA_ERR_FORMAT);
        return;
    }
    cursor++;

    if ((SFRA_ParseFloat(&cursor, &amp) == 0U) || (*cursor != ','))
    {
        SFRA_SendError(freqId, SFRA_ERR_FORMAT);
        return;
    }
    cursor++;

    if ((SFRA_ParseUint32(&cursor, &settleN) == 0U) || (*cursor != ','))
    {
        SFRA_SendError(freqId, SFRA_ERR_FORMAT);
        return;
    }
    cursor++;

    if (SFRA_ParseUint32(&cursor, &measN) == 0U)
    {
        SFRA_SendError(freqId, SFRA_ERR_FORMAT);
        return;
    }

    // 校验步进系数对应 0 < dTheta < pi：k1 = 2*sin^2(dTheta/2) in (0, 2)，k2 = sin(dTheta) in (0, 1]。
    if ((k1 <= 0.0f) || (k1 >= 2.0f) || (k2 <= 0.0f) || (k2 > 1.0f))
    {
        SFRA_SendError(freqId, SFRA_ERR_STEP);
        return;
    }

    if (measN == 0UL)
    {
        SFRA_SendError(freqId, SFRA_ERR_MEASN);
        return;
    }

    // 注入幅值硬限幅至 [0, Config.MaxAmp]，防止上位机误输入冲击功率级。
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
    p->State.FreqId = freqId;
    p->State.Amp = amp;
    p->State.OneMinusCos = k1;
    p->State.SinStep = k2;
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
 * @brief 将本频点四个正交累加值除以 MeasureSamples 归一化，并按 "R,<id>,<XI>,<XQ>,<YI>,<YQ>\r\n" 发送。
 * @param[in] p SFRA 句柄，读取 FreqId、SumXI/SumXQ/SumYI/SumYQ 与 MeasureSamples。
 * @return 无。
 */
static void SFRA_SendResult(const SFRAController *p)
{
    float invN = 1.0f / (float)p->State.MeasureSamples;

    SCIA_SendByte((Uint16)'R');
    SCIA_SendByte((Uint16)',');
    SFRA_SendUint16(p->State.FreqId);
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
 * @brief 发送参数或指令错误响应帧 "E,<id>,<code>\r\n"，避免上位机超时盲等。
 * @param[in] freqId 关联的频点序号（未解析出时为 0）。
 * @param[in] code 错误码（1=格式错，2=步进非法，3=measN 为 0）。
 * @return 无。
 */
static void SFRA_SendError(Uint16 freqId, Uint16 code)
{
    SCIA_SendByte((Uint16)'E');
    SCIA_SendByte((Uint16)',');
    SFRA_SendUint16(freqId);
    SCIA_SendByte((Uint16)',');
    SFRA_SendUint16(code);
    SCIA_SendString("\r\n");
}

/**
 * @brief 以无符号十进制文本发送 16 位整数，不依赖 stdio。
 * @param[in] value 待发送的 16 位无符号整数（0~65535）。
 * @return 无。
 */
static void SFRA_SendUint16(Uint16 value)
{
    char digits[5];
    Uint16 count = 0U;

    do
    {
        digits[count++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (value != 0U);

    while (count > 0U)
    {
        count--;
        SCIA_SendByte((Uint16)digits[count]);
    }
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

    // 支持 MATLAB 科学计数法输出（如 7.89568e-09）。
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
