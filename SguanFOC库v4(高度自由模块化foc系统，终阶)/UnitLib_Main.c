/* ===================================================================
 * 文件:     UnitLib_Main.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_(应用)算法核心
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
#include "UnitLib_main.h"

/* SguanFOC配置文件声明 */
#include "UserMotor_Parameter.h"
#include "Zone_Driver.h"

// ================================================================================
void main_high_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

void main_high_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.帕克逆变换及归一化
    SguanQ u_alpha=0, u_beta=0;
    math_ipark(
        &sguan->foc.ualpha, 
        &sguan->foc.ubeta, 
        sguan->foc.ud_in, 
        sguan->foc.uq_in, 
        sguan->foc.sine, 
        sguan->foc.cosine);
    u_alpha = sguan->foc.ualpha/sguan->foc.real_vbus;
    u_beta = sguan->foc.ubeta/sguan->foc.real_vbus;

    // 2.PWM调制量运算
    math_svpwm(
        u_alpha, 
        u_beta,
        &sguan->foc.du,
        &sguan->foc.dv,
        &sguan->foc.dw);

    // 3.三相归一化电压值限幅
    sguan->foc.du = math_limit(sguan->foc.du, VALUE_F_ONE, 0);
    sguan->foc.dv = math_limit(sguan->foc.dv, VALUE_F_ONE, 0);
    sguan->foc.dw = math_limit(sguan->foc.dw, VALUE_F_ONE, 0);

    // 4.电机占空比输出
    uint32_t duty_u,duty_v,duty_w;
    if (DRIVER_DIR_PWM == 1){
        duty_u = (uint32_t)(sguan->foc.du*DRIVER_DUTY);
        duty_v = (uint32_t)(sguan->foc.dv*DRIVER_DUTY);
        duty_w = (uint32_t)(sguan->foc.dw*DRIVER_DUTY);
    }
    else if (DRIVER_DIR_PWM == -1){
        duty_u = (uint32_t)((VALUE_F_ONE - sguan->foc.du)*DRIVER_DUTY);
        duty_v = (uint32_t)((VALUE_F_ONE - sguan->foc.dv)*DRIVER_DUTY);
        duty_w = (uint32_t)((VALUE_F_ONE - sguan->foc.dw)*DRIVER_DUTY);
    }
    if (MOTOR_DIR == -1){ // 判断电机方向并修改(原理是AB相序交换)
        uint32_t duty_temp = duty_u;
        duty_u = duty_v;
        duty_v = duty_temp;
    }

    // 5.执行PWM占空比数值
    uint32_t duty[6] = {duty_u, duty_v, duty_w, 0, 0, 0};
    driver_ops[0].set_pwm(duty);
}

void main_high_current_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.读取原始电流数据
    SguanQ i0 = (driver_ops[0].read_adc0_raw_x() - sguan->current.current_offset0)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    SguanQ i1 = (driver_ops[0].read_adc1_raw_x() - sguan->current.current_offset1)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    #if 1 // (三双电阻采样，切换位置)
    SguanQ i2 = (driver_ops[0].read_adc2_raw_x() - sguan->current.current_offset2)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    #else // (三双电阻采样，切换位置)
    SguanQ i2 = -(i0 + i1);
    #endif // (三双电阻采样，切换位置)

    // 2.交换采样(判断电流相序和电机方向)
    sguan->current.real_ia = MOTOR_DIR == 1 ? i0 : i1;
    sguan->current.real_ib = MOTOR_DIR == 1 ? i1 : i0;
    sguan->current.real_ic = i2;

    // 3.坐标变换到DQ轴电流并低通滤波
    math_clarke1(
        &sguan->current.real_ialpha, 
        &sguan->current.real_ibeta, 
        sguan->current.real_ia, 
        sguan->current.real_ib, 
        sguan->current.real_ic);
    math_park(
        &sguan->current.real_id, 
        &sguan->current.real_iq, 
        sguan->current.real_ialpha, 
        sguan->current.real_ibeta, 
        sguan->foc.sine, 
        sguan->foc.cosine);
    sguan->transfer.lpf1_ch[0]->in.input = sguan->current.real_id;
    sguan->transfer.lpf1_ch[1]->in.input = sguan->current.real_iq;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[0]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[1]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[0]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[1]->out.output;

    // 4.母线电压计算
    #if 0 // (测试母线电压实时计算)
    sguan->foc.real_vbus = DRIVER_VBUS;
    #else // (测试母线电压实时计算)
    sguan->transfer.lpf1_ch[2]->in.input = driver_ops[0].read_vbus();
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[2]);
    sguan->foc.real_vbus = sguan->transfer.lpf1_ch[2]->out.output;
    #endif // (测试母线电压实时计算)

    // 5.设置PIR的Q轴电流环输出限制
    sguan->transfer.pir_ch[1]->params.out_max = sguan->foc.real_vbus;
    sguan->transfer.pir_ch[1]->params.out_min = -sguan->foc.real_vbus;
    sguan->transfer.pir_ch[1]->params.int_max = sguan->foc.real_vbus;
    sguan->transfer.pir_ch[1]->params.int_min = -sguan->foc.real_vbus;
}

void main_high_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

void main_high_com_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// (分割线)-------------------------------------------------------------------------
void main_low_value_m1(SguanFoc *sguan){
    // Write_your_main_code
    sguan->motorstatus.data.value_real = sguan->encoder.real_speed;
    sguan->motorstatus.data.value_target = sguan->foc.speed_in;
}

// (分割线)-------------------------------------------------------------------------
void main_master_ready_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.读取电流偏置
    int32_t sum0 = 0, sum1 = 0, sum2 = 0;
    uint8_t n = 8; // 外层：8组
    uint8_t m = 8; // 内层：每组8次
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < m; j++) {
            sum0 += driver_ops[0].read_adc0_raw_x();
            sum1 += driver_ops[0].read_adc1_raw_x();
            sum2 += driver_ops[0].read_adc2_raw_x();
        }
        driver_delay(1); // 每组之间延时
    }

    // 2.计算电流偏置
    sguan->current.current_offset0 = sum0/(n*m);
    sguan->current.current_offset1 = sum1/(n*m);
    sguan->current.current_offset2 = sum2/(n*m);

   // 3.计算电流最后增益
   sguan->current.final_gain = DRIVER_VOLTAGE/
       (DRIVER_PRECISION*DRIVER_AMPLIFIER*DRIVER_SAMPLING_RS);
}

void main_master_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

void main_master_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
    #if 1 // (转子角度零位校准)
    // 1.转子零点定位
    sguan->foc.sine = 0.0f;
    sguan->foc.cosine = 1.0f;
    sguan->foc.ud_in = 2.0f;
    driver_delay(300);

    // 2.读取角度偏置
    SguanQ sum = 0;
    uint8_t n = 8; // 外层：8组
    uint8_t m = 8; // 内层：每组8次
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < m; j++) {
            sum += driver_ops[0].read_encoder();
        }
        driver_delay(1); // 每组之间延时
    }

    // 3.计算角度偏置
    sguan->encoder.real_offset = sum/(n*m);
    sguan->foc.ud_in = 0.0f;
    #endif // (转子角度零位校准)
}

void main_master_current_m1(SguanFoc *sguan){
    // Write_your_main_code
}

void main_master_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ================================================================================
#if CONFIG_MOTOR>SGUANFOC_MOTOR_TWO
void main_high_idle_m2(SguanFoc *sguan){ }
void main_high_vector_m2(SguanFoc *sguan){ }
void main_high_current_m2(SguanFoc *sguan){ }
void main_high_angle_m2(SguanFoc *sguan){ }
void main_high_com_m2(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m2(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m2(SguanFoc *sguan){ }
void main_master_idle_m2(SguanFoc *sguan){ }
void main_master_vector_m2(SguanFoc *sguan){ }
void main_master_current_m2(SguanFoc *sguan){ }
void main_master_angle_m2(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
#if CONFIG_MOTOR>SGUANFOC_MOTOR_THREE
void main_high_idle_m3(SguanFoc *sguan){ }
void main_high_vector_m3(SguanFoc *sguan){ }
void main_high_current_m3(SguanFoc *sguan){ }
void main_high_angle_m3(SguanFoc *sguan){ }
void main_high_com_m3(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m3(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m3(SguanFoc *sguan){ }
void main_master_idle_m3(SguanFoc *sguan){ }
void main_master_vector_m3(SguanFoc *sguan){ }
void main_master_current_m3(SguanFoc *sguan){ }
void main_master_angle_m3(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FOUR
void main_high_idle_m4(SguanFoc *sguan){ }
void main_high_vector_m4(SguanFoc *sguan){ }
void main_high_current_m4(SguanFoc *sguan){ }
void main_high_angle_m4(SguanFoc *sguan){ }
void main_high_com_m4(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m4(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m4(SguanFoc *sguan){ }
void main_master_idle_m4(SguanFoc *sguan){ }
void main_master_vector_m4(SguanFoc *sguan){ }
void main_master_current_m4(SguanFoc *sguan){ }
void main_master_angle_m4(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FIVE
void main_high_idle_m5(SguanFoc *sguan){ }
void main_high_vector_m5(SguanFoc *sguan){ }
void main_high_current_m5(SguanFoc *sguan){ }
void main_high_angle_m5(SguanFoc *sguan){ }
void main_high_com_m5(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m5(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m5(SguanFoc *sguan){ }
void main_master_idle_m5(SguanFoc *sguan){ }
void main_master_vector_m5(SguanFoc *sguan){ }
void main_master_current_m5(SguanFoc *sguan){ }
void main_master_angle_m5(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
#if CONFIG_MOTOR>SGUANFOC_MOTOR_SIX
void main_high_idle_m6(SguanFoc *sguan){ }
void main_high_vector_m6(SguanFoc *sguan){ }
void main_high_current_m6(SguanFoc *sguan){ }
void main_high_angle_m6(SguanFoc *sguan){ }
void main_high_com_m6(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m6(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m6(SguanFoc *sguan){ }
void main_master_idle_m6(SguanFoc *sguan){ }
void main_master_vector_m6(SguanFoc *sguan){ }
void main_master_current_m6(SguanFoc *sguan){ }
void main_master_angle_m(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR
