/* ===================================================================
 * 文件:     UserMotor_Parameter.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     3.UserMotor电参库_控制参数
 * 链接:     https://github.com/Sguan-ZhouQing/SguanFOC_Library
 * 版权:     Copyright 2026 星必尘Sguan <3464647102@qq.com>
 * 许可证:   Apache License, Version 2.0
 * SPDX:     SPDX-License-Identifier: Apache-2.0
 *
 * 许可说明:
 *   [EN] Licensed under the Apache License, Version 2.0. You may use,
 *        copy, modify, and distribute this software, including for
 *        commercial purposes, provided you retain this copyright
 *        notice and the terms of the License.
 *   [中文] 本软件依据 Apache License 2.0 授权：可自由使用、复制、修改、
 *        分发（含商业用途），但必须保留本版权声明与许可证条款。
 *   [DE] Lizenziert unter der Apache License, Version 2.0. Nutzung,
 *        Vervielfaeltigung, Aenderung und Weitergabe (auch kommerziell)
 *        sind erlaubt, sofern dieser Urheberrechtshinweis und die
 *        Lizenzbedingungen erhalten bleiben.
 *   [JA] Apache License, Version 2.0 に基づき許諾されます。使用・複製・
 *        改変・再配布（商用を含む）が可能ですが、本著作権表示と
 *        ライセンス条項を保持する必要があります。
 * 完整许可文本: 参见仓库根目录下的 LICENSE-APACHE 文件。
 * =================================================================== */
#include "UserMotor_Parameter.h"

// ================================================================================
// 1.电机1号的内部处理逻辑
// (运行的参数集中设置)
void parameter_control_settings_m1(SguanFoc *zone){
    // ①.method方式方法
    zone->method.response = 5;

    // ②.motorstatus电机状态
    zone->motorstatus.params.value_interval = math_from_float(5.0f, VALUE_BASE_SPEED);
    zone->motorstatus.params.vbus_max = math_from_float(30.0f, VALUE_BASE_VOLTAGE);
    zone->motorstatus.params.vbus_min = math_from_float(8.0f, VALUE_BASE_VOLTAGE);
    zone->motorstatus.params.is_moment_max = VALUE_Q15_MAX;
    zone->motorstatus.params.is_stable_max = VALUE_Q15_MAX;
    zone->motorstatus.params.temp_motor_max = VALUE_Q15_MAX;
    zone->motorstatus.params.temp_motor_min = VALUE_Q15_MIN;
    zone->motorstatus.params.temp_driver_max = VALUE_Q15_MAX;
    zone->motorstatus.params.temp_driver_min = VALUE_Q15_MIN;
    zone->motorstatus.params.temp_pcb_max = VALUE_Q15_MAX;
    zone->motorstatus.params.temp_pcb_min = VALUE_Q15_MIN;
    zone->motorstatus.params.is_tick_ms = 1e3;
    zone->motorstatus.params.fault_tick_ms = 3e3;

    // ③.transfer传函模块
    zone->transfer.lpf1_ch[LPF_D]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_D]->params.wc = 31415.96f;
    zone->transfer.lpf1_ch[LPF_D]->params.recalculate_total_flag = 0;
    
    zone->transfer.lpf1_ch[LPF_Q]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_Q]->params.wc = 31415.96f;
    zone->transfer.lpf1_ch[LPF_Q]->params.recalculate_total_flag = 0;

    zone->transfer.lpf1_ch[LPF_VBUS]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_VBUS]->params.wc = 1.0f;
    zone->transfer.lpf1_ch[LPF_VBUS]->params.recalculate_total_flag = 0;

    zone->transfer.lpf1_ch[LPF_IS]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_IS]->params.wc = 66.6f;
    zone->transfer.lpf1_ch[LPF_IS]->params.recalculate_total_flag = 0;

    zone->transfer.pir_ch[PIR_D]->params.t = PMSM_RUN_T;
    zone->transfer.pir_ch[PIR_D]->params.kp = 0.5611029f;
    zone->transfer.pir_ch[PIR_D]->params.ki = 2244.3537917f;
    zone->transfer.pir_ch[PIR_D]->params.kr = 0.0f;
    zone->transfer.pir_ch[PIR_D]->params.wr = 0.0f;
    zone->transfer.pir_ch[PIR_D]->params.wo = 100.0f;
    zone->transfer.pir_ch[PIR_D]->params.out_max = DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_D]->params.out_min = -DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_D]->params.int_max = DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_D]->params.int_min = -DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_D]->params.recalculate_total_flag = 0;

    zone->transfer.pir_ch[PIR_Q]->params.t = PMSM_RUN_T;
    zone->transfer.pir_ch[PIR_Q]->params.kp = 0.5848104f;
    zone->transfer.pir_ch[PIR_Q]->params.ki = 2244.3537917f;
    zone->transfer.pir_ch[PIR_Q]->params.kr = 0.0f;
    zone->transfer.pir_ch[PIR_Q]->params.wr = 0.0f;
    zone->transfer.pir_ch[PIR_Q]->params.wo = 100.0f;
    zone->transfer.pir_ch[PIR_Q]->params.out_max = DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_Q]->params.out_min = -DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_Q]->params.int_max = DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_Q]->params.int_min = -DRIVER_VBUS*VALUE_F_INV_SQRT3;
    zone->transfer.pir_ch[PIR_Q]->params.recalculate_total_flag = 0;
    
    zone->transfer.pid_ch[PID_VEL]->params.t = 
        zone->method.response*PMSM_RUN_T;
    zone->transfer.pid_ch[PID_VEL]->params.kp = 0.01088f;
    zone->transfer.pid_ch[PID_VEL]->params.ki = 0.02882f;
    zone->transfer.pid_ch[PID_VEL]->params.kd = 0.0f;
    zone->transfer.pid_ch[PID_VEL]->params.wc = 100.0f;
    zone->transfer.pid_ch[PID_VEL]->params.out_max = 2.0f;
    zone->transfer.pid_ch[PID_VEL]->params.out_min = -2.0f;
    zone->transfer.pid_ch[PID_VEL]->params.int_max = 2.0f;
    zone->transfer.pid_ch[PID_VEL]->params.int_min = -2.0f;
    zone->transfer.pid_ch[PID_VEL]->params.recalculate_total_flag = 0;

    zone->transfer.pll_ch[PLL_OWN]->params.t = PMSM_RUN_T;
    zone->transfer.pll_ch[PLL_OWN]->params.wc = 30.0f;
    zone->transfer.pll_ch[PLL_OWN]->params.is_position_mode = 0;
    zone->transfer.pll_ch[PLL_OWN]->params.recalculate_total_flag = 0;

    zone->transfer.hall_ch[HALL_OWN]->params.t = PMSM_RUN_T;
    zone->transfer.hall_ch[HALL_OWN]->params.wc = 3888.8f;
    zone->transfer.hall_ch[HALL_OWN]->params.hall_high = 0.6f;
    zone->transfer.hall_ch[HALL_OWN]->params.hall_low = 0.4f;
    zone->transfer.hall_ch[HALL_OWN]->params.recalculate_total_flag = 0;

    // ④.foc控制核心
    zone->foc.target_speed = 0;
    zone->foc.target_position = 0;
    zone->foc.target_id = 0;
    zone->foc.target_iq = 0;
    zone->foc.target_ud = 0;
    zone->foc.target_uq = 0;

    // ⑤.encoder角度相关
    zone->encoder.real_offset = 0;
    zone->encoder.other_offset = 0;

    // ⑥.current电流相关
    zone->current.current_offset0 = 2024;
    zone->current.current_offset1 = 2024;
    zone->current.current_offset2 = 2024;

    // ⑦.identify
    zone->identify.rs = math_from_float(MOTOR_RS, VALUE_BASE_RESISTOR);
    zone->identify.ld = math_from_float(MOTOR_LD, VALUE_BASE_INDUCTOR);
    zone->identify.lq = math_from_float(MOTOR_LQ, VALUE_BASE_INDUCTOR);
    zone->identify.flux = math_from_float(MOTOR_FLUX, VALUE_BASE_FLUX);
}

// ================================================================================
// 2.电机2号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_TWO
void parameter_control_settings_m2(SguanFoc *zone){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 3.电机3号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_THREE
void parameter_control_settings_m3(SguanFoc *zone){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 4.电机4号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FOUR
void parameter_control_settings_m4(SguanFoc *zone){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 5.电机5号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FIVE
void parameter_control_settings_m5(SguanFoc *zone){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 6.电机6号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_SIX
void parameter_control_settings_m6(SguanFoc *zone){ }
#endif // CONFIG_MOTOR


