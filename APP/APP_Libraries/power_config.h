/**
 * @file    power_config.h
 * @brief   整机可调参数集中配置文件（时钟、PWM、ADC 标定与零偏、DC-DC/逆变闭环与状态机时序）。
 * @author  dah
 * @note    本文件仅定义编译期配置宏，不反向包含业务模块头文件，避免循环依赖。
 *          所有需要用户管理与整定的参数统一在本文件维护，各模块 .c 仅引用此处宏作为默认初值。
 */

#ifndef APP_APP_LIBRARIES_POWER_CONFIG_H_
#define APP_APP_LIBRARIES_POWER_CONFIG_H_

/* ============================================================================
 * 1. 系统启动、时钟与中断调度参数
 * ============================================================================ */
#define POWER_CFG_FLASH_ENABLE                  1                   // 1：Flash 启动（复制 RAM 函数并 InitFlash）；0：RAM 启动
#define POWER_CFG_CPU_FREQ_HZ                   150000000.0f        // 系统主频，Hz（必须与实际 PLL 配置一致）
#define POWER_CFG_CPU_FREQ_MHZ                  150.0f              // 系统主频，MHz（供 Timer1 配置使用）
#define POWER_CFG_SEQ1_ISR_FREQ_HZ              50000.0f            // SEQ1 采样与 DC-DC 快速控制环频率，Hz（ePWM1 零点每 3 周期 SOCA：150 kHz / 3）
#define POWER_CFG_SEQ2_ISR_FREQ_HZ              50000.0f            // SEQ2 采样与逆变控制/V_400 累加频率，Hz（ePWM3 峰值 SOCB）
#define POWER_CFG_TIMER1_PERIOD_US              5000.0f             // CPU Timer1 慢速调度周期，us（5 ms）

/* ============================================================================
 * 2. 三级功率级 PWM 驱动默认参数（ePWM1 Boost / ePWM2 LLC / ePWM3~4 Inverter）
 * ============================================================================ */
// Boost 级（ePWM1）
#define POWER_CFG_BOOST_PWM_FREQ_HZ             150000.0f           // Boost 开关频率，Hz
#define POWER_CFG_BOOST_OPENLOOP_DUTY           0.24f               // Boost 开环目标占空比（不含死区）
#define POWER_CFG_BOOST_DEADTIME_US             0.2f                // Boost 双沿互补死区，us

// LLC 级（ePWM2，固定 50% 调频）
#define POWER_CFG_LLC_PWM_FREQ_HZ               300000.0f           // LLC 目标谐振开关频率，Hz
#define POWER_CFG_LLC_DUTY                      0.5f                // LLC 固定占空比（零点置高、峰值清低）
#define POWER_CFG_LLC_DEADTIME_US               0.1f                // LLC 双沿互补死区，us

// Inverter 级（ePWM3/ePWM4）
#define POWER_CFG_INV_PWM_FREQ_HZ               50000.0f            // 逆变载波及查表更新频率，Hz
#define POWER_CFG_INV_SINE_FREQ_HZ              50.0f               // 离网基波正弦频率，Hz
#define POWER_CFG_INV_OPENLOOP_MOD_INDEX        0.78f               // 逆变开环调制度
#define POWER_CFG_INV_EPWM3_DEADTIME_US         0.3f                // ePWM3 双沿死区，us
#define POWER_CFG_INV_EPWM4_DEADTIME_US         0.3f                // ePWM4 双沿死区，us
#define POWER_CFG_INV_MOD_MAX                   0.95f               // 普通单极性正负调制限幅
#define POWER_CFG_INV_DUTY_MIN                  0.05f               // 单极性倍频占空比下限
#define POWER_CFG_INV_DUTY_MAX                  0.95f               // 单极性倍频占空比上限
#define POWER_CFG_INV_MOD_MODE                  INVERTER_MODULATION_UNIPOLAR_DOUBLE_FREQ

/* ============================================================================
 * 3. 八路 ADC 传感器标定系数与上电零偏自校准参数
 *    换算公式：ActualValue = Gain * Voltage + Offset
 *    注：参与自校准的 5 路（I_in/I_L/I_L_inv/I_L_out/离网 V_out）Offset 由上电校准自动回写
 * ============================================================================ */
// Pair 0：输入侧（SEQ1）
#define POWER_CFG_ADC_VIN_GAIN                  1.0f                // A0：输入电压 V_in 增益，V/V（待实测）
#define POWER_CFG_ADC_VIN_OFFSET                0.0f                // A0：输入电压 V_in 偏置，V（待实测）
#define POWER_CFG_ADC_IIN_GAIN                  1.0f                // B0：输入电流 I_in 增益，A/V（待实测）
#define POWER_CFG_ADC_IIN_OFFSET                0.0f                // B0：输入电流 I_in 偏置，A（上电自校准回写）

// Pair 1：Boost 级（SEQ1）
#define POWER_CFG_ADC_V75_GAIN                  1.0f                // A1：75 V 中间母线电压增益，V/V（待实测）
#define POWER_CFG_ADC_V75_OFFSET                0.0f                // A1：75 V 中间母线电压偏置，V（待实测）
#define POWER_CFG_ADC_IL_GAIN                   1.0f                // B1：Boost 电感电流 I_L 增益，A/V（待实测）
#define POWER_CFG_ADC_IL_OFFSET                 0.0f                // B1：Boost 电感电流 I_L 偏置，A（上电自校准回写）

// Pair 2：高压双电压（SEQ2）
#define POWER_CFG_ADC_V400_GAIN                 1.0f                // A2：400 V 母线电压增益，V/V（待实测）
#define POWER_CFG_ADC_V400_OFFSET               0.0f                // A2：400 V 母线电压偏置，V（待实测）
#define POWER_CFG_ADC_VOUT_GAIN                 1.0f                // B2：逆变输出电压 V_out 增益，V/V（待实测）
#define POWER_CFG_ADC_VOUT_OFFSET               0.0f                // B2：逆变输出电压 V_out 偏置，V（离网自校准回写）

// Pair 3：逆变 LCL 双电流（SEQ2）
#define POWER_CFG_ADC_IL_INV_GAIN               1.0f                // A3：逆变桥侧电感电流增益，A/V（待实测）
#define POWER_CFG_ADC_IL_INV_OFFSET             0.0f                // A3：逆变桥侧电感电流偏置，A（上电自校准回写）
#define POWER_CFG_ADC_IL_OUT_GAIN               1.0f                // B3：逆变输出/网侧电流增益，A/V（待实测）
#define POWER_CFG_ADC_IL_OUT_OFFSET             0.0f                // B3：逆变输出/网侧电流偏置，A（上电自校准回写）

// 零偏自校准配置与静态零点引脚电压安全窗口（V，实测后按单极性/1.5 V 双极性电路收紧）
#define POWER_CFG_ADC_CALIB_SEQ1_SAMPLES        1000U               // SEQ1 零偏累加拍数（50 kHz 下 1000 拍 = 20 ms = 1 个 50 Hz 周期）
#define POWER_CFG_ADC_CALIB_SEQ2_SAMPLES        1000U               // SEQ2 零偏累加拍数（50 kHz 下 1000 拍 = 20 ms = 1 个 50 Hz 周期）
#define POWER_CFG_ADC_CALIB_VOUT_ENABLE         1U                  // 1：离网校准 V_out；0：并网模式跳过 V_out 校准
#define POWER_CFG_ADC_IIN_ZERO_MIN              0.0f                // I_in 静态零点下限，V
#define POWER_CFG_ADC_IIN_ZERO_MAX              3.0f                // I_in 静态零点上限，V
#define POWER_CFG_ADC_IL_ZERO_MIN               0.0f                // I_L 静态零点下限，V
#define POWER_CFG_ADC_IL_ZERO_MAX               3.0f                // I_L 静态零点上限，V
#define POWER_CFG_ADC_VOUT_ZERO_MIN             0.0f                // V_out 静态零点下限，V
#define POWER_CFG_ADC_VOUT_ZERO_MAX             3.0f                // V_out 静态零点上限，V
#define POWER_CFG_ADC_IL_INV_ZERO_MIN           0.0f                // I_L_inv 静态零点下限，V
#define POWER_CFG_ADC_IL_INV_ZERO_MAX           3.0f                // I_L_inv 静态零点上限，V
#define POWER_CFG_ADC_IL_OUT_ZERO_MIN           0.0f                // I_L_out 静态零点下限，V
#define POWER_CFG_ADC_IL_OUT_ZERO_MAX           3.0f                // I_L_out 静态零点上限，V

/* ============================================================================
 * 4. DC-DC 三层解耦闭环（V_400 + V_75 + I_L）与单电流环控制参数
 * ============================================================================ */
#define POWER_CFG_DCDC_CONTROL_MODE             DCDC_MODE_DUAL_LOOP // 默认两级解耦闭环；可切 DCDC_MODE_CURRENT_LOOP

// V_75 电压中环（在 SEQ1 中断分频执行）
#define POWER_CFG_DCDC_V75_LOOP_DIVIDER         10U                 // SEQ1 10 分频（50 kHz / 10 = 5 kHz）
#define POWER_CFG_DCDC_V75_KP                   0.2f                // V_75 中环比例增益，A/V（待整定）
#define POWER_CFG_DCDC_V75_KI                   20.0f               // V_75 中环积分增益，A/(V·s)（待整定）
#define POWER_CFG_DCDC_V75_TARGET               75.0f               // 75 V 中间母线标称目标电压，V
#define POWER_CFG_DCDC_V75_REF_MIN              70.0f               // V_75 在线参考安全钳位下限，V
#define POWER_CFG_DCDC_V75_REF_MAX              80.0f               // V_75 在线参考安全钳位上限，V
#define POWER_CFG_DCDC_V75_FF_MIN               15.0f               // 占空比前馈 V_75 防除零下限，V

// V_400 慢速修正外外环（在 SEQ2 整周期平均滤除 100 Hz 纹波）
#define POWER_CFG_DCDC_V400_AVG_SAMPLES         500U                // SEQ2 累加拍数（50 kHz 下 500 拍 = 10 ms，100 Hz 整周期）
#define POWER_CFG_DCDC_V400_KP                  0.02f               // V_400 外外环比例增益，V/V（待整定）
#define POWER_CFG_DCDC_V400_KI                  0.5f                // V_400 外外环积分增益，V/(V·s)（待整定）
#define POWER_CFG_DCDC_V400_TARGET              400.0f              // 400 V 副边直流母线稳态目标，V

// I_L 电流内环（50 kHz）与占空比限幅
#define POWER_CFG_DCDC_I_KP                     0.01f               // I_L 电流内环比例增益，1/A（待整定）
#define POWER_CFG_DCDC_I_KI                     20.0f               // I_L 电流内环积分增益，1/(A·s)（待整定）
#define POWER_CFG_DCDC_DUTY_FF_ENABLE           1U                  // 1：使能理想占空比前馈 1 - V_in / V_75；0：关闭
#define POWER_CFG_DCDC_I_REF_TARGET             1.0f                // 单电流环稳态电感电流目标，A（待整定）
#define POWER_CFG_DCDC_I_REF_MAX_SS             1.0f                // 软启动阶段限流上限，A（待按额定 20%～30% 修改）
#define POWER_CFG_DCDC_I_REF_MAX                3.0f                // 额定电感电流给定上限，A（待按额定功率修改）
#define POWER_CFG_DCDC_I_REF_MIN                0.0f                // 电感电流给定下限，A（>= 0 防同步 Boost 倒灌）
#define POWER_CFG_DCDC_DUTY_MAX                 0.7f                // Boost 占空比上限
#define POWER_CFG_DCDC_DUTY_MIN                 0.05f               // Boost 占空比下限

/* ============================================================================
 * 5. 逆变器 QPR + P 双闭环与多路前馈控制参数（50 kHz）
 * ============================================================================ */
#define POWER_CFG_INV_VREF_PEAK                 311.127f            // 离网输出电压目标峰值，V（220 Vrms * sqrt(2)）
#define POWER_CFG_INV_VLOOP_KP                  0.05f               // 电压外环 QPR 比例增益 Kp，A/V（待整定）
#define POWER_CFG_INV_VLOOP_KR                  20.0f               // 电压外环 QPR 谐振增益 Kr，A/V（待整定）
#define POWER_CFG_INV_VLOOP_WC                  6.2831853f          // 电压外环 QPR 截止角频率 wc，rad/s（约 1 Hz）
#define POWER_CFG_INV_QPR_OUT_MAX               10.0f               // 电压外环 QPR 输出对称限幅，A（待整定）
#define POWER_CFG_INV_ILOUT_FF_GAIN             1.0f                // 输出电流 I_L_out 前馈增益（待整定）
#define POWER_CFG_INV_IREF_MAX                  15.0f               // 合成内环电感电流给定对称限幅，A（待整定）
#define POWER_CFG_INV_ILOOP_KP                  5.0f                // 电流内环 P 控制器比例增益，V/A（待整定）
#define POWER_CFG_INV_VOUT_FF_GAIN              1.0f                // 输出电压 V_out 前馈增益
#define POWER_CFG_INV_VBUS_MIN                  50.0f               // 母线电压除法防除零保护下限，V
#define POWER_CFG_INV_CTRL_MOD_MAX              0.95f               // 闭环输出调制度 m 对称限幅

/* ============================================================================
 * 6. 整机状态机启动模式与时序参数（1 拍 = 5 ms Timer1 中断）
 * ============================================================================ */
#define POWER_CFG_STATE_RISE_MODE               RISE_CLOSED_LOOP    // RISE_OPEN_LOOP / RISE_CLOSED_LOOP / RISE_DIRECT
#define POWER_CFG_STATE_CALIB_DELAY_TICKS       20U                 // 上电等待预充稳定拍数（100 ms）
#define POWER_CFG_STATE_WAIT_TICKS              300U                // 起机许可连续等待拍数（1.5 s）
#define POWER_CFG_STATE_RAMP_BOOST_TICKS        200U                // Boost 软启动斜坡拍数（1.0 s）
#define POWER_CFG_STATE_RAMP_LLC_TICKS          100U                // LLC 降频软启动拍数（0.5 s）
#define POWER_CFG_STATE_RAMP_INV_TICKS          200U                // 逆变幅值软启动拍数（1.0 s）

/* ============================================================================
 * 7. SCI-A 串口通信与轻量 SFRA 扫频配置参数
 *    注：POWER_CFG_SFRA_ENABLE = 0U 时，SFRA 全部宏零开销展开；开启时依赖 SCI 使能
 * ============================================================================ */
#define POWER_CFG_SCI_COMM_ENABLE               1U                  // 1：编译并启用 SCI-A 串口驱动（GPIO35 TX / GPIO36 RX）；0：关闭
#define POWER_CFG_SCI_LSPCLK_HZ                 37500000UL          // 低速外设时钟 LSPCLK，Hz（150 MHz / 4，LOSPCP = 2）
#define POWER_CFG_SCI_DEFAULT_BAUD              115200UL            // SCI-A 默认通信波特率，bps
#define POWER_CFG_SCI_DEBUG_UPDATE_DIV          400U                // SCI 波形调试默认采集分频系数

#define POWER_CFG_SFRA_ENABLE                   0U                  // 1：启用轻量 SFRA 扫频；0：零开销关闭
#define POWER_CFG_SFRA_BAUDRATE                 POWER_CFG_SCI_DEFAULT_BAUD  // SFRA 使用的 SCI-A 波特率，bps
#define POWER_CFG_SFRA_MAX_AMP                  0.03f               // SFRA 注入正弦幅值安全硬上限（按当前注入点物理量纲调整）

#endif /* APP_APP_LIBRARIES_POWER_CONFIG_H_ */
