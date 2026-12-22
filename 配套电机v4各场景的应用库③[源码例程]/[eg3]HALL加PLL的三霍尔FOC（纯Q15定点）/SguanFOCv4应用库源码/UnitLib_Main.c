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
// 1.电机1号的内部处理逻辑
// ([high_loop]空闲中...仅PWM开启)
void main_high_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.读取原始电流数据
    SguanQ i0 = (driver_ops[MAIN].read_adc0_raw_x() - sguan->current.current_offset0)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    SguanQ i1 = (driver_ops[MAIN].read_adc1_raw_x() - sguan->current.current_offset1)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    #if 0 // (三双电阻采样，切换位置)
    SguanQ i2 = (driver_ops[MAIN].read_adc2_raw_x() - sguan->current.current_offset2)*
        sguan->current.final_gain*DRIVER_DIR_CURRENT2;
    #else // (三双电阻采样，切换位置)
    SguanQ i2 = -(i0 + i1);
    #endif // (三双电阻采样，切换位置)

    // 2.交换采样(判断电流相序和电机方向)
    sguan->current.real_ia = MOTOR_DIR == 1 ? i0 : i1;
    sguan->current.real_ib = MOTOR_DIR == 1 ? i1 : i0;
    sguan->current.real_ic = i2;

    // 3.母线电压计算
    #if 1 // (测试母线电压实时计算)
    sguan->transfer.lpf1_ch[LPF_VBUS]->in.input = driver_ops[MAIN].read_vbus();
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_VBUS]);
    sguan->foc.real_vbus = sguan->transfer.lpf1_ch[LPF_VBUS]->out.output;
    #endif // (测试母线电压实时计算)

    // 4.相电流峰值计算
    sguan->transfer.lpf1_ch[LPF_IS]->in.input = math_max3(
        sguan->current.real_ia, 
        sguan->current.real_ib, 
        sguan->current.real_ic);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_IS]);
    sguan->foc.real_is = sguan->transfer.lpf1_ch[LPF_IS]->out.output;

    // 6.设置继续状态机
    if (sguan->motorstatus.status == status_idle){
        sguan->motorstatus.status = status_start_temp;
    }
}

// ([high_loop]矢量开启...PWM开启、矢量合成)
void main_high_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.限幅DQ电压
    SguanQ vbus_limit = 
        math_mul(sguan->foc.real_vbus, VALUE_Q15_INV_SQRT3);
    sguan->foc.ud_in = 
        math_limit(sguan->foc.ud_in, vbus_limit, -vbus_limit);
    sguan->foc.uq_in = 
        math_limit(sguan->foc.uq_in, vbus_limit, -vbus_limit);

    // 2.Park逆变换
    math_ipark(
       &sguan->foc.ualpha, 
       &sguan->foc.ubeta, 
       sguan->foc.ud_in, 
       sguan->foc.uq_in, 
       sguan->foc.sine, 
       sguan->foc.cosine);

    // 3.归一化并运行SPWM函数
    SguanQ ualpha_n = 0;
    SguanQ ubeta_n = 0;
    SguanQ vbus = sguan->foc.real_vbus;
    if (vbus > 0){
        SguanQ inv_vbus;
        uint8_t inv_shift;
        inv_shift = math_recip(vbus, &inv_vbus);
        ualpha_n = math_shift_scale(
            math_mul(sguan->foc.ualpha, inv_vbus),
            (int)inv_shift);
        ubeta_n = math_shift_scale(
            math_mul(sguan->foc.ubeta, inv_vbus),
            (int)inv_shift);
    }
    math_spwm(
        ualpha_n,
        ubeta_n,
        &sguan->foc.du,
        &sguan->foc.dv,
        &sguan->foc.dw);

    // 4.电机占空比输出
    uint32_t duty_u,duty_v,duty_w;
    if (DRIVER_DIR_PWM == 1){
        duty_u = (uint32_t)(math_mul(sguan->foc.du,(SguanQ)DRIVER_DUTY));
        duty_v = (uint32_t)(math_mul(sguan->foc.dv,(SguanQ)DRIVER_DUTY));
        duty_w = (uint32_t)(math_mul(sguan->foc.dw,(SguanQ)DRIVER_DUTY));
    }
    else if (DRIVER_DIR_PWM == -1){
        duty_u = (uint32_t)DRIVER_DUTY-(uint32_t)(math_mul(sguan->foc.du,(SguanQ)DRIVER_DUTY));
        duty_v = (uint32_t)DRIVER_DUTY-(uint32_t)(math_mul(sguan->foc.dv,(SguanQ)DRIVER_DUTY));
        duty_w = (uint32_t)DRIVER_DUTY-(uint32_t)(math_mul(sguan->foc.dw,(SguanQ)DRIVER_DUTY));
    }
    if (MOTOR_DIR == -1){ // 判断电机方向并修改(原理是AB相序交换)
        uint32_t duty_temp = duty_u;
        duty_u = duty_v;
        duty_v = duty_temp;
    }

    // 5.执行PWM占空比数值
    uint32_t duty[6] = {duty_u, duty_v, duty_w, 0, 0, 0};
    driver_ops[MAIN].set_pwm(duty);
}

// ([high_loop]电流计算开始...PWM开启、矢量合成、电流计算)
void main_high_current_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.坐标变换到DQ轴电流
    SguanQ id_temp=0, iq_temp=0;
    math_clarke1(
        &sguan->current.real_ialpha, 
        &sguan->current.real_ibeta, 
        sguan->current.real_ia, 
        sguan->current.real_ib, 
        sguan->current.real_ic);
    math_park(
        &id_temp, 
        &iq_temp, 
        sguan->current.real_ialpha, 
        sguan->current.real_ibeta, 
        sguan->foc.sine, 
        sguan->foc.cosine);

    // 2.电流LPF低通滤波
    sguan->transfer.lpf1_ch[LPF_D]->in.input = id_temp;
    sguan->transfer.lpf1_ch[LPF_Q]->in.input = iq_temp;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_D]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_Q]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[LPF_D]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[LPF_Q]->out.output;
}

// ([high_loop]角度计算开始...PWM开启、矢量合成、电流计算、角度计算)
void main_high_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.(HALL)三霍尔读取电机角度信息
    sguan->transfer.hall_ch[HALL_OWN]->in.gpio_a = driver_ops[MAIN].read_hall0();
    sguan->transfer.hall_ch[HALL_OWN]->in.gpio_b = driver_ops[MAIN].read_hall1();
    sguan->transfer.hall_ch[HALL_OWN]->in.gpio_c = driver_ops[MAIN].read_hall2();
    transfer_hall_loop(sguan->transfer.hall_ch[HALL_OWN]);
    
    // 2.(PLL)sector差分解缠绕(处理5->0 / 0->5回绕)
    static SguanQ theta_in = 0;
    static int8_t sector_prev = -1;
    int8_t ds = 0;
    if (sector_prev >= 0){
        ds = sguan->transfer.hall_ch[HALL_OWN]->out.sector - sector_prev;
        if (ds > 3){
            ds -= 6; // 5->0: 折算为+1
        }
        else if (ds < -3){
            ds += 6; // 0->5(反向): 折算为-1
        }
    }

    /* A sector is exactly 2*pi/6 of an electrical revolution.  In Q15,
        4289 LSB is only an approximation: 6*4289 = 25734, while
        VALUE_Q15_2PI = 25736.  Keep the fractional error in units of
        1/3 LSB and carry it into theta_in.  60 degrees is
        3*(2*pi/6) = 12868 thirds-of-LSB, so the carry is periodic and
        direction-aware. */
    static int8_t theta_residual_third = 0;
    if (sector_prev < 0){
        theta_residual_third = 0;
    }
    else if (ds != 0){
        const int32_t angle_third_per_sector =
            ((int32_t)VALUE_Q15_2PI * 3) / 6;
        int32_t angle_third =
            (int32_t)(ds * MOTOR_DIR) * angle_third_per_sector +
            (int32_t)theta_residual_third;
        int32_t angle_step = angle_third / 3;

        theta_residual_third =
            (int8_t)(angle_third - angle_step * 3);
        theta_in = math_add(theta_in, (SguanQ)angle_step);
    }
    sector_prev = sguan->transfer.hall_ch[HALL_OWN]->out.sector;

    // 3.(PLL)共同平移回绕:theta_in折叠时,OutRe平移相同的2π整数倍
    // (误差严格不变,且两者永远有界,不会溢出)
    SguanQ shift = 0;
    while (theta_in >= VALUE_Q15_PI){
        theta_in -= VALUE_Q15_2PI;
        shift -= VALUE_Q15_2PI;
    }
    while (theta_in < -VALUE_Q15_PI){
        theta_in += VALUE_Q15_2PI;
        shift += VALUE_Q15_2PI;
    }
    sguan->transfer.pll_ch[PLL_OWN]->out.re = math_add(
        shift, sguan->transfer.pll_ch[PLL_OWN]->out.re);
    sguan->transfer.pll_ch[PLL_OWN]->in.error = math_sub(
        theta_in, sguan->transfer.pll_ch[PLL_OWN]->out.re);

    // 4.(PLL)更新电机角度相关信息
    transfer_pll_loop(sguan->transfer.pll_ch[PLL_OWN]);
    sguan->encoder.real_we = sguan->transfer.pll_ch[PLL_OWN]->out.we;
    sguan->encoder.real_speed = sguan->encoder.real_we/MOTOR_POLES;
    sguan->encoder.real_re = math_normalize(
        sguan->transfer.pll_ch[PLL_OWN]->out.re);
    
    // 5.更新角度sin和cos三角信息
    math_sin_cos(
        math_normalize(sguan->encoder.real_re), 
        &sguan->foc.sine, 
        &sguan->foc.cosine);
}

// ([high_loop]控制器运算开始...PWM开启、矢量合成、电流计算、角度计算、控制器)
void main_high_com_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.频率记拍器
    #if CONFIG_MODE==MODE_HALL
    static uint32_t control_count = 0;  
    control_count++;

    // 2.速度环PID闭环
    sguan->foc.speed_in = sguan->foc.target_speed;
    if (control_count >= sguan->method.response){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.real_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        control_count = 0;
    }

    // 3.双电流环PIR_前馈补偿
    sguan->transfer.pir_ch[PIR_D]->in.ref = sguan->foc.target_id;
    sguan->transfer.pir_ch[PIR_D]->in.fbk = sguan->current.real_id;
    sguan->transfer.pir_ch[PIR_Q]->in.ref = sguan->foc.target_iq;
    sguan->transfer.pir_ch[PIR_Q]->in.fbk = sguan->current.real_iq;
    transfer_pir_loop(sguan->transfer.pir_ch[PIR_D]);
    transfer_pir_loop(sguan->transfer.pir_ch[PIR_Q]);
    sguan->foc.target_ud = sguan->transfer.pir_ch[PIR_D]->out.output;
    sguan->foc.target_uq = sguan->transfer.pir_ch[PIR_Q]->out.output;

    sguan->foc.ud_in = sguan->foc.target_ud;
    sguan->foc.uq_in = sguan->foc.target_uq;
    // sguan->foc.ud_in += method_current_d(
    //     sguan->encoder.real_we, 
    //     sguan->current.real_iq, 
    //     sguan->identify.lq);
    // sguan->foc.uq_in += method_current_q(
    //     sguan->encoder.real_we, 
    //     sguan->current.real_id, 
    //     sguan->identify.ld, 
    //     sguan->identify.flux);
    #endif // CONFIG_MODE
}

// (分割线)-------------------------------------------------------------------------
// ([low_loop]状态机变量输入的数值)
void main_low_value_m1(SguanFoc *sguan){
    // Write_your_main_code
    sguan->motorstatus.data.value_real = sguan->encoder.real_speed;
    sguan->motorstatus.data.value_target = sguan->foc.speed_in;
}

// (分割线)-------------------------------------------------------------------------
// ([master_loop]驱动器PWM开启之前)
void main_master_ready_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.读取电流偏置
    int32_t sum0 = 0, sum1 = 0;
    uint8_t n = 8; // 外层：8组
    uint8_t m = 8; // 内层：每组8次
    for (uint8_t i = 0; i < n; i++){
        for (uint8_t j = 0; j < m; j++){
            sum0 += driver_ops[MAIN].read_adc0_raw_x();
            sum1 += driver_ops[MAIN].read_adc1_raw_x();
        }
        driver_delay(1); // 每组之间延时
    }

    // 2.计算电流偏置
    sguan->current.current_offset0 = sum0/(n*m);
    sguan->current.current_offset1 = sum1/(n*m);

    // 3.计算电流最后增益
    SguanF final_gain = DRIVER_VOLTAGE/
       (DRIVER_PRECISION*DRIVER_AMPLIFIER*DRIVER_SAMPLING_RS);
    sguan->current.final_gain =
        math_from_float(final_gain, VALUE_BASE_CURRENT);

    // 4.母线电压初始化
    sguan->foc.real_vbus = math_from_float(DRIVER_VBUS, VALUE_BASE_VOLTAGE);
    sguan->transfer.lpf1_ch[LPF_VBUS]->out.output = sguan->foc.real_vbus;
}

// ([master_loop]驱动器PWM开启后)
void main_master_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM开启、矢量合成开启)
void main_master_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.转子零点定位
    sguan->foc.sine = 0;
    sguan->foc.cosine = VALUE_Q15_MAX;
    sguan->foc.ud_in = 42;
    driver_delay(600);

    // 2.电机电压回零
    sguan->foc.ud_in = 0;
    driver_delay(400);
}

// ([master_loop]PWM开启、矢量合成开启、电流计算开启)
void main_master_current_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM、矢量、电流、角度计算开启...但控制器还未开启)
void main_master_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ================================================================================
// 2.电机2号的内部处理逻辑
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
// 3.电机3号的内部处理逻辑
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
// 4.电机4号的内部处理逻辑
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
// 5.电机5号的内部处理逻辑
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
// 6.电机6号的内部处理逻辑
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
