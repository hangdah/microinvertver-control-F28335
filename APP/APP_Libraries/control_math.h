/**
 * @file    control_math.h
 * @brief   控制与驱动模块共用的轻量级内联数学算子（限幅等），在 -O2 下零调用开销展开。
 * @author  dah
 */

#ifndef APP_APP_LIBRARIES_CONTROL_MATH_H_
#define APP_APP_LIBRARIES_CONTROL_MATH_H_

/**
 * @brief 将浮点量限幅到闭区间 [minVal, maxVal]。
 * @param[in] value 待限幅值。
 * @param[in] minVal 允许下限。
 * @param[in] maxVal 允许上限。
 * @return 限幅后的结果。
 */
static inline float ControlMath_Clamp(float value, float minVal, float maxVal)
{
    if (value > maxVal)
    {
        return maxVal;
    }
    if (value < minVal)
    {
        return minVal;
    }
    return value;
}

/**
 * @brief 将浮点量对称限幅到闭区间 [-absMax, +absMax]。
 * @param[in] value 待限幅值。
 * @param[in] absMax 正向对称限幅幅值。
 * @return 限幅后的结果。
 */
static inline float ControlMath_ClampSym(float value, float absMax)
{
    return ControlMath_Clamp(value, -absMax, absMax);
}

#endif /* APP_APP_LIBRARIES_CONTROL_MATH_H_ */
