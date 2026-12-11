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
    #if 1 // (三双电阻采样，切换位置)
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

    // 5.设置PIR的Q轴电流环输出限制
    SguanQ limit = sguan->foc.real_vbus*VALUE_F_INV_SQRT3;
    sguan->transfer.pir_ch[PIR_Q]->params.out_max = limit;
    sguan->transfer.pir_ch[PIR_Q]->params.out_min = -limit;
    sguan->transfer.pir_ch[PIR_Q]->params.int_max = limit;
    sguan->transfer.pir_ch[PIR_Q]->params.int_min = -limit;
}

// ([high_loop]矢量开启...PWM开启、矢量合成)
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
    SguanQ temp = VALUE_F_ONE/(sguan->foc.real_vbus*VALUE_F_INV_SQRT3);
    u_alpha = sguan->foc.ualpha*temp;
    u_beta = sguan->foc.ubeta*temp;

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
    driver_ops[MAIN].set_pwm(duty);
}

// ([high_loop]电流计算开始...PWM开启、矢量合成、电流计算)
void main_high_current_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.坐标变换到DQ轴电流并低通滤波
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
    sguan->transfer.lpf1_ch[LPF_D]->in.input = sguan->current.real_id;
    sguan->transfer.lpf1_ch[LPF_Q]->in.input = sguan->current.real_iq;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_D]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_Q]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[LPF_D]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[LPF_Q]->out.output;

    // 2.计算母线电流
    sguan->transfer.lpf1_ch[LPF_IBUS]->in.input = 
        1.5f*(sguan->foc.ud_in*sguan->current.real_id + 
        sguan->foc.uq_in*sguan->current.real_iq)/(sguan->foc.real_vbus*DRIVER_ETA);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_IBUS]);
    sguan->current.real_ibus = sguan->transfer.lpf1_ch[LPF_IBUS]->out.output;
}

// ([high_loop]角度计算开始...PWM开启、矢量合成、电流计算、角度计算)
void main_high_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.读取编码器机械角度并偏置处理
    SguanQ input_rad = driver_ops[MAIN].read_encoder();
    input_rad -= sguan->encoder.real_offset;

    // 2.电机PLL模式设置
    #if (CONFIG_MODE==MODE_POS) || (CONFIG_MODE==MODE_FC)
    sguan->transfer.pll_ch[PLL_OWN]->params.is_position_mode = 1;
    #else // CONFIG_MODE
    sguan->transfer.pll_ch[PLL_OWN]->params.is_position_mode = 0;
    #endif // CONFIG_MODE
    
    // 3.计算角度误差,始终归一化到[-π, π)范围
    if (sguan->transfer.pll_ch[PLL_OWN]->params.is_position_mode){
        // 位置环模式：PLL连续积分（可以超过2π）
        // （math_correct可以解决位置环下...）
        // （input_Rad为0-2pi,OutRe*Poles取模后的越界行为）
        sguan->transfer.pll_ch[PLL_OWN]->in.error = 
            math_normalize(input_rad) - 
            math_normalize(sguan->transfer.pll_ch[PLL_OWN]->out.re);
    }
    else{
        // 非位置环模式：PLL输出归一化到[0, 2π)
        sguan->transfer.pll_ch[PLL_OWN]->in.error = 
            math_normalize(input_rad) - 
            sguan->transfer.pll_ch[PLL_OWN]->out.re;
    }
    math_correct(
        &sguan->transfer.pll_ch[PLL_OWN]->in.error, 
        sguan->transfer.pll_ch[PLL_OWN]->in.error);
    transfer_pll_loop(sguan->transfer.pll_ch[PLL_OWN]);

    // 4.机械角速度低通滤波
    sguan->transfer.lpf1_ch[LPF_VEL]->in.input = 
        sguan->transfer.pll_ch[PLL_OWN]->out.we;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_VEL]);
    sguan->encoder.real_speed = 
        sguan->transfer.lpf1_ch[LPF_VEL]->out.output;

    // 5.更新其余角度相关数值
    sguan->encoder.real_position = 
        sguan->transfer.pll_ch[PLL_OWN]->out.re;
    sguan->encoder.real_we = 
        sguan->encoder.real_speed*MOTOR_POLES;
    sguan->encoder.real_re = 
        math_normalize(sguan->encoder.real_position*MOTOR_POLES);

    // 6.计算三角函数
    math_sin_cos(
        sguan->encoder.real_re, 
        &sguan->foc.sine, 
        &sguan->foc.cosine);

    // 7.电机参数在线辨识
    #if CONFIG_MODE==MODE_VEL
    if (sguan->foc.target_speed >= 30.0f){
        // 非线性磁链观测器(Flux)
        sguan->transfer.nfo_ch[NFO_OWN]->in.ualpha = sguan->foc.ualpha;
        sguan->transfer.nfo_ch[NFO_OWN]->in.ubeta = sguan->foc.ubeta;
        sguan->transfer.nfo_ch[NFO_OWN]->in.ialpha = sguan->current.real_ialpha;
        sguan->transfer.nfo_ch[NFO_OWN]->in.ibeta = sguan->current.real_ibeta;
        transfer_nfo_loop(sguan->transfer.nfo_ch[NFO_OWN]);
        SguanQ flux_temp = math_sqrt(
            (sguan->transfer.nfo_ch[NFO_OWN]->out.sine_hat*
            sguan->transfer.nfo_ch[NFO_OWN]->out.sine_hat) + 
            (sguan->transfer.nfo_ch[NFO_OWN]->out.cosine_hat*
            sguan->transfer.nfo_ch[NFO_OWN]->out.cosine_hat));
    
        sguan->transfer.lpf1_ch[LPF_FLUX]->in.input = MOTOR_FLUX*flux_temp;
        transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_FLUX]);
        sguan->identify.flux = sguan->transfer.lpf1_ch[LPF_FLUX]->out.output;

        // 电机参数在线辨识flux输入更新
        sguan->transfer.rls_ch[RLS_OWN]->params.flux = sguan->identify.flux;

        // 电机参数在线辨识(Rs,Ld,Lq)
        sguan->transfer.rls_ch[RLS_OWN]->in.ud = sguan->foc.ud_in;
        sguan->transfer.rls_ch[RLS_OWN]->in.uq = sguan->foc.uq_in;
        sguan->transfer.rls_ch[RLS_OWN]->in.id = sguan->current.real_id;
        sguan->transfer.rls_ch[RLS_OWN]->in.iq = sguan->current.real_iq;
        sguan->transfer.rls_ch[RLS_OWN]->in.we = sguan->encoder.real_we;
        transfer_rls_loop(sguan->transfer.rls_ch[RLS_OWN]);
        sguan->identify.rs = sguan->transfer.rls_ch[RLS_OWN]->out.rs;
        sguan->identify.ld = sguan->transfer.rls_ch[RLS_OWN]->out.ld;
        sguan->identify.lq = sguan->transfer.rls_ch[RLS_OWN]->out.lq;

        // 正弦波电流注入的电机参数辨识
        static SguanQ num = 0;
        math_rad_loop(&num, sguan->method.sguanq_ch[SGUANQ_RLS], PMSM_RUN_T);
        sguan->foc.target_id = math_sin(num)*VALUE_F_HALF;    
    }
    else{
        sguan->identify.rs = MOTOR_RS;
        sguan->identify.ld = MOTOR_LD;
        sguan->identify.lq = MOTOR_LQ;
        sguan->identify.flux = MOTOR_FLUX;
    }
    #endif // CONFIG_MODE

    // 8.FC模式应用层
    #if CONFIG_MODE==MODE_FC
    #define SECTOR_ANGLE  (VALUE_F_2PI / 6.0f)      // 60° 的扇区宽度
    #define HYSTERESIS    (75.0f*VALUE_F_PI/180.0f) // 75° 的触发阈值
    static int current_sector = 0; 
    float pos = sguan->encoder.real_position;

    // ①.计算当前位置“裸”对应的最近扇区索引（带符号四舍五入）
    float offset = (pos >= 0.0f) ? 0.5f : -0.5f;
    int n_raw = (int)((pos / SECTOR_ANGLE) + offset);

    // ②.如果计算出的最近裸扇区与当前锁定的扇区不同，则判断是否需要越界
    if (n_raw != current_sector) {
        float diff_angle = pos - (float)current_sector * SECTOR_ANGLE;
        
        // ③.仅当差值超过 75° 才允许切换（每次只动一格，防止跳变）
        if (diff_angle > HYSTERESIS) {
            current_sector++;
        } else if (diff_angle < -HYSTERESIS) {
            current_sector--;
        }
    }

    // ④.强制输出当前锁定的绝对目标点
    sguan->foc.target_position = (float)current_sector * SECTOR_ANGLE;
    #endif // CONFIG_MODE
}

// ([high_loop]控制器运算开始...PWM开启、矢量合成、电流计算、角度计算、控制器)
void main_high_com_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.频率记拍器
    #if CONFIG_MODE>=MODE_VEL
    static uint8_t control_count = 0;  
    control_count++;
    #endif // CONFIG_MODE

    // 2.阻尼环PID(串在电流环上)
    #if CONFIG_MODE==MODE_FC
    if (control_count >= sguan->method.response){
        sguan->transfer.pid_ch[PID_FC]->in.ref = sguan->foc.target_position;
        sguan->transfer.pid_ch[PID_FC]->in.fbk = sguan->encoder.real_position;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_FC]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_FC]->out.output;
        control_count = 0;
    }
    #endif // CONFIG_MODE

    // 3.位置环PID
    #if CONFIG_MODE==MODE_POS
    sguan->transfer.pid_ch[PID_POS]->params.out_max = sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.out_min = -sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.int_max = sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.int_min = -sguan->method.sguanq_ch[SGUANQ_POS];
    if (control_count >= sguan->method.response*sguan->method.response){
        sguan->transfer.pid_ch[PID_POS]->in.ref = sguan->foc.target_position;
        sguan->transfer.pid_ch[PID_POS]->in.fbk = sguan->encoder.real_position;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_POS]);
        sguan->foc.target_speed = sguan->transfer.pid_ch[PID_POS]->out.output;
        control_count = 0;
    }
    #endif // CONFIG_MODE

    // 4.速度环PID
    #if (CONFIG_MODE==MODE_VEL) || (CONFIG_MODE==MODE_POS)        
    sguan->foc.speed_in = sguan->foc.target_speed;
    if ((control_count % sguan->method.response) == 0){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.real_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        #if CONFIG_MODE==MODE_VEL
        control_count = 0;
        #endif // CONFIG_MODE
    }
    #endif // CONFIG_MODE

    // 5.双电流环PIR_前馈补偿
    #if CONFIG_MODE>=MODE_CUR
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
    sguan->foc.ud_in += method_current_d(
        sguan->encoder.real_we, 
        sguan->current.real_iq, 
        MOTOR_LQ);
    sguan->foc.uq_in += method_current_q(
        sguan->encoder.real_we, 
        sguan->current.real_id, 
        MOTOR_LD, 
        MOTOR_FLUX);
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
    int32_t sum0 = 0, sum1 = 0, sum2 = 0;
    uint8_t n = 8; // 外层：8组
    uint8_t m = 8; // 内层：每组8次
    for (uint8_t i = 0; i < n; i++){
        for (uint8_t j = 0; j < m; j++){
            sum0 += driver_ops[MAIN].read_adc0_raw_x();
            sum1 += driver_ops[MAIN].read_adc1_raw_x();
            sum2 += driver_ops[MAIN].read_adc2_raw_x();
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

    // 4.母线电压初始化
    sguan->foc.real_vbus = DRIVER_VBUS;
    sguan->transfer.lpf1_ch[LPF_VBUS]->out.output = DRIVER_VBUS;
}

// ([master_loop]驱动器PWM开启后)
void main_master_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM开启、矢量合成开启)
void main_master_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
    #if 1 // (转子角度零位校准)
    // 1.转子零点定位
    sguan->foc.sine = 0.0f;
    sguan->foc.cosine = 1.0f;
    sguan->foc.ud_in = 1.0f;
    driver_delay(500);

    // 2.读取角度偏置
    SguanQ sum = 0;
    uint8_t n = 8; // 外层：8组
    uint8_t m = 8; // 内层：每组8次
    for (uint8_t i = 0; i < n; i++){
        for (uint8_t j = 0; j < m; j++){
            sum += driver_ops[MAIN].read_encoder();
        }
        driver_delay(1); // 每组之间延时
    }

    // 3.计算角度偏置
    sguan->encoder.real_offset = sum/(n*m);
    sguan->foc.ud_in = 0.0f;
    driver_delay(500);
    #endif // (转子角度零位校准)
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
