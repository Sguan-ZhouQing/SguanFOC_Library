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
    zone->method.sguanq_ch[SGUANQ_POS] = 10.0f;
    zone->method.response = 5;

    // ②.motorstatus电机状态
    zone->motorstatus.params.value_interval = 5.0f; 
    zone->motorstatus.params.vbus_max = 28.0f;
    zone->motorstatus.params.vbus_min = 8.0f;
    zone->motorstatus.params.is_moment_max = 2.0f;
    zone->motorstatus.params.is_stable_max = 1.5f;
    zone->motorstatus.params.temp_motor_max = 8.8f;
    zone->motorstatus.params.temp_motor_min = -8.8f;
    zone->motorstatus.params.temp_driver_max = 8.8f;
    zone->motorstatus.params.temp_driver_min = -8.8f;
    zone->motorstatus.params.temp_pcb_max = 8.8f;
    zone->motorstatus.params.temp_pcb_min = -8.8f;
    zone->motorstatus.params.is_tick_ms = 2e3;
    zone->motorstatus.params.fault_tick_ms = 1e4;

    // ③.transfer传函模块
    zone->transfer.lpf1_ch[LPF_D]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_D]->params.wc = 31415.96f;
    zone->transfer.lpf1_ch[LPF_D]->params.recalculate_total_flag = 0;
    
    zone->transfer.lpf1_ch[LPF_Q]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_Q]->params.wc = 31415.96f;
    zone->transfer.lpf1_ch[LPF_Q]->params.recalculate_total_flag = 0;

    zone->transfer.lpf1_ch[LPF_VEL]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_VEL]->params.wc = 388.8f;
    zone->transfer.lpf1_ch[LPF_VEL]->params.recalculate_total_flag = 0;

    zone->transfer.lpf1_ch[LPF_VBUS]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_VBUS]->params.wc = 0.3f;
    zone->transfer.lpf1_ch[LPF_VBUS]->params.recalculate_total_flag = 0;

    zone->transfer.lpf1_ch[LPF_IS]->params.t = PMSM_RUN_T;
    zone->transfer.lpf1_ch[LPF_IS]->params.wc = 30.0f;
    zone->transfer.lpf1_ch[LPF_IS]->params.recalculate_total_flag = 0;

    zone->transfer.pir_ch[PIR_D]->params.t = PMSM_RUN_T;
    zone->transfer.pir_ch[PIR_D]->params.kp = 0.28f;
    zone->transfer.pir_ch[PIR_D]->params.ki = 42.8f;
    zone->transfer.pir_ch[PIR_D]->params.kr = 0.0f;
    zone->transfer.pir_ch[PIR_D]->params.wr = 10.0f;
    zone->transfer.pir_ch[PIR_D]->params.wo = 140.0f;
    zone->transfer.pir_ch[PIR_D]->params.out_max = DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_D]->params.out_min = -DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_D]->params.int_max = DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_D]->params.int_min = -DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_D]->params.recalculate_total_flag = 0;

    zone->transfer.pir_ch[PIR_Q]->params.t = PMSM_RUN_T;
    zone->transfer.pir_ch[PIR_Q]->params.kp = 0.28f;
    zone->transfer.pir_ch[PIR_Q]->params.ki = 42.8f;
    zone->transfer.pir_ch[PIR_Q]->params.kr = 0.0f;
    zone->transfer.pir_ch[PIR_Q]->params.wr = 10.0f;
    zone->transfer.pir_ch[PIR_Q]->params.wo = 140.0f;
    zone->transfer.pir_ch[PIR_Q]->params.out_max = DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_Q]->params.out_min = -DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_Q]->params.int_max = DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_Q]->params.int_min = -DRIVER_VBUS;
    zone->transfer.pir_ch[PIR_Q]->params.recalculate_total_flag = 0;

    zone->transfer.pid_ch[PID_VEL]->params.t = 
        zone->method.response*PMSM_RUN_T;
    zone->transfer.pid_ch[PID_VEL]->params.kp = 0.682f;
    zone->transfer.pid_ch[PID_VEL]->params.ki = 0.208f;
    zone->transfer.pid_ch[PID_VEL]->params.kd = 0.0f;
    zone->transfer.pid_ch[PID_VEL]->params.wc = 10.0f;
    zone->transfer.pid_ch[PID_VEL]->params.out_max = 10.0f;
    zone->transfer.pid_ch[PID_VEL]->params.out_min = -10.f;
    zone->transfer.pid_ch[PID_VEL]->params.int_max = 10.0f;
    zone->transfer.pid_ch[PID_VEL]->params.int_min = -10.0f;
    zone->transfer.pid_ch[PID_VEL]->params.recalculate_total_flag = 0;

    zone->transfer.pid_ch[PID_POS]->params.t = 
        zone->method.response*zone->method.response*PMSM_RUN_T;
    zone->transfer.pid_ch[PID_POS]->params.kp = 10.0f;
    zone->transfer.pid_ch[PID_POS]->params.ki = 0.0f;
    zone->transfer.pid_ch[PID_POS]->params.kd = 0.0f;
    zone->transfer.pid_ch[PID_POS]->params.wc = 10.0f;
    zone->transfer.pid_ch[PID_POS]->params.out_max = 30.0f;
    zone->transfer.pid_ch[PID_POS]->params.out_min = -30.f;
    zone->transfer.pid_ch[PID_POS]->params.int_max = 30.0f;
    zone->transfer.pid_ch[PID_POS]->params.int_min = -30.0f;
    zone->transfer.pid_ch[PID_POS]->params.recalculate_total_flag = 0;

    zone->transfer.pll_ch[PLL_OWN]->params.t = PMSM_RUN_T;
    zone->transfer.pll_ch[PLL_OWN]->params.wc = 2850.0f;
    zone->transfer.pll_ch[PLL_OWN]->params.is_position_mode = 0;
    zone->transfer.pll_ch[PLL_OWN]->params.recalculate_total_flag = 0;
    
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
    zone->identify.rs = MOTOR_RS;
    zone->identify.ld = MOTOR_LD;
    zone->identify.lq = MOTOR_LQ;
    zone->identify.flux = MOTOR_FLUX;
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


