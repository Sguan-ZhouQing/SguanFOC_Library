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

    // ===== 母线电压最小值滤波：每10ms采1点，滑动窗口最近200点(2s)，每采1点更新min =====
    {
        static SguanQ   vbus_buf[200] = {0};  // 200格环形缓冲
        static uint16_t vbus_sample_cnt = 0;  // 采样子计数 0~199（每200次中断采1点）
        static uint16_t vbus_idx = 0;         // 环形写入位置 0~199（uint16_t，200超uint8_t范围）
        static uint16_t vbus_filled = 0;      // 已填充点数 0~200（uint16_t）
        static SguanQ   vbus_last_min = 0;    // 最近一次计算的最小值
        static uint8_t  vbus_has_last = 0;    // 是否已有历史 min

        SguanQ lpf_vbus = sguan->transfer.lpf1_ch[LPF_VBUS]->out.output;

        vbus_sample_cnt++;
        if (vbus_sample_cnt >= 200) {         // 每200次中断(10ms)采1点
            vbus_sample_cnt = 0;

            // 环形写入
            vbus_buf[vbus_idx] = lpf_vbus;
            vbus_idx++;
            if (vbus_idx >= 200) vbus_idx = 0;
            if (vbus_filled < 200) vbus_filled++;

            // 每采1点，立即计算最近 filled 个点的最小值
            SguanQ min = vbus_buf[0];
            for (uint16_t i = 1; i < vbus_filled; i++) {
                if (vbus_buf[i] < min) min = vbus_buf[i];
            }
            vbus_last_min = min;
            vbus_has_last = 1;
        }

        if (vbus_has_last) {
            sguan->foc.real_vbus = vbus_last_min;
        } else {
            sguan->foc.real_vbus = lpf_vbus;  // 前10ms还没采到第1点，用实时值兜底
        }
    }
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

    // 6.设置继续状态机
    if (sguan->motorstatus.status == status_idle){
        sguan->motorstatus.status = status_start_temp;
    }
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
        
    // 2.高频注入处理
    SguanQ temp = VALUE_F_ONE/sguan->foc.real_vbus;
    #if CONFIG_MODE==MODE_HFI
    u_alpha = (sguan->foc.ualpha + 
        sguan->method.sguanq_ch[SGUANQ_HFI_ALPHA])*temp;
    u_beta = (sguan->foc.ubeta + 
        sguan->method.sguanq_ch[SGUANQ_HFI_BETA])*temp;
    #else // CONFIG_MODE
    u_alpha = sguan->foc.ualpha*temp;
    u_beta = sguan->foc.ubeta*temp;
    #endif // CONFIG_MODE

    // 3.PWM调制量运算
    math_svpwm(
        u_alpha, 
        u_beta, 
        &sguan->foc.du,
        &sguan->foc.dv,
        &sguan->foc.dw);

    // 4.三相归一化电压值限幅
    sguan->foc.du = math_limit(sguan->foc.du, VALUE_F_ONE, 0);
    sguan->foc.dv = math_limit(sguan->foc.dv, VALUE_F_ONE, 0);
    sguan->foc.dw = math_limit(sguan->foc.dw, VALUE_F_ONE, 0);

    // 5.电机占空比输出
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

    // 6.执行PWM占空比数值
    uint32_t duty[6] = {duty_u, duty_v, duty_w, 0, 0, 0};
    driver_ops[MAIN].set_pwm(duty);
}

// ([high_loop]电流计算开始...PWM开启、矢量合成、电流计算)
void main_high_current_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.坐标变换到DQ轴电流并低通滤波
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

    // 2.无感HFI（电流滤波处理）
    // (②纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    sguan->transfer.nf_ch[NF_D]->in.input = id_temp;
    sguan->transfer.nf_ch[NF_Q]->in.input = iq_temp;
    transfer_nf_loop(sguan->transfer.nf_ch[NF_D]);
    transfer_nf_loop(sguan->transfer.nf_ch[NF_Q]);
    id_temp = sguan->transfer.nf_ch[NF_D]->out.output;
    iq_temp = sguan->transfer.nf_ch[NF_Q]->out.output;
    #endif // CONFIG_MODE

    // 3.基频电流滤波
    sguan->transfer.lpf1_ch[LPF_D]->in.input = id_temp;
    sguan->transfer.lpf1_ch[LPF_Q]->in.input = iq_temp;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_D]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_Q]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[LPF_D]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[LPF_Q]->out.output;

    // 4.无感HFI（角度观测处理）
    // (②纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    SguanQ hfi_sin=0, hfi_cos=0;
    math_sin_cos(
        sguan->transfer.pll_ch[PLL_OTHER]->out.re, 
        &hfi_sin, &hfi_cos);
    math_park(
        &sguan->method.sguanq_ch[SGUANQ_HFI_D_RAW], 
        &sguan->method.sguanq_ch[SGUANQ_HFI_Q_RAW], 
        sguan->current.real_ialpha, 
        sguan->current.real_ibeta, 
        hfi_sin, 
        hfi_cos);

    sguan->transfer.hfi_ch[HFI_OWN]->in.in_iq = 
        sguan->method.sguanq_ch[SGUANQ_HFI_Q_RAW];
    transfer_hfi_loop(sguan->transfer.hfi_ch[HFI_OWN]);
    sguan->transfer.pll_ch[PLL_OTHER]->in.error = 
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_iq;
    transfer_pll_loop(sguan->transfer.pll_ch[PLL_OTHER]);
    
    sguan->transfer.lpf1_ch[LPF_OTHER]->in.input = 
        sguan->transfer.pll_ch[PLL_OTHER]->out.we;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_OTHER]);
    sguan->encoder.other_we = sguan->transfer.lpf1_ch[LPF_OTHER]->out.output;
    sguan->encoder.other_speed = sguan->encoder.other_we/MOTOR_POLES;
    sguan->encoder.other_re = math_normalize(
        sguan->transfer.pll_ch[PLL_OTHER]->out.re + 
        sguan->encoder.other_offset);

    switch (sguan->method.uint8_ch[UINT8_HFI_NSD]){
    case 1:
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_ud += 1.0f;
        break;
    case 2:
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_ud += 1.0f;
        break;
    case 3:
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_ud -= 1.0f;
        break;
    case 4:
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_ud -= 1.0f;
        break;
    
    default:
        break;
    }
    math_ipark(
        &sguan->method.sguanq_ch[SGUANQ_HFI_ALPHA], 
        &sguan->method.sguanq_ch[SGUANQ_HFI_BETA], 
        sguan->transfer.hfi_ch[HFI_OWN]->out.out_ud, 
        0.0f, hfi_sin, hfi_cos);
    #endif // CONFIG_MODE

    // 5.计算母线电流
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
    #if CONFIG_MODE==MODE_POS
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

    // 6.无感期望机械角速度缓慢更新
    #if CONFIG_MODE>=MODE_VF
    #if CONFIG_MODE==MODE_HFI
    sguan->transfer.lpf1_ch[LPF_LTD]->in.input = sguan->foc.target_uq;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_LTD]);
    sguan->foc.uq_in = sguan->transfer.lpf1_ch[LPF_LTD]->out.output;
    #else // CONFIG_MODE
    sguan->transfer.lpf1_ch[LPF_LTD]->in.input = sguan->foc.target_speed;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_LTD]);
    sguan->foc.speed_in = sguan->transfer.lpf1_ch[LPF_LTD]->out.output;
    #endif // CONFIG_MODE
    #else // CONFIG_MODE
    #if CONFIG_MODE!=MODE_POS
    sguan->foc.speed_in = sguan->foc.target_speed;
    #endif // CONFIG_MODE
    #endif // CONFIG_MODE

    sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] = 
        math_abs(sguan->foc.speed_in);

    // 7.无感观测角度并更新角度信息（大篇幅）
    // (①VF开环 || IF开环)---------------------------------------------------------
    #if (CONFIG_MODE==MODE_VF) || (CONFIG_MODE==MODE_IF)
    sguan->encoder.other_we = sguan->foc.speed_in*MOTOR_POLES;
    math_rad_loop(
        &sguan->encoder.other_re, 
        sguan->encoder.other_we, 
        PMSM_RUN_T);
    #endif // CONFIG_MODE

    // (②纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    if (sguan->method.uint8_ch[UINT8_HFI_NSD]){     
        sguan->transfer.bpf2_ch[BPF_OWN]->in.input = 
            sguan->method.sguanq_ch[SGUANQ_HFI_D_RAW];
        transfer_bpf2_loop(sguan->transfer.bpf2_ch[BPF_OWN]);
        switch (sguan->method.uint8_ch[UINT8_HFI_NSD]){
        case 2:
            sguan->method.sguanq_ch[SGUANQ_HFI_D_HIGH0] += 
                math_abs(sguan->transfer.bpf2_ch[BPF_OWN]->out.output);
            break;
        case 4:
            sguan->method.sguanq_ch[SGUANQ_HFI_D_HIGH1] += 
                math_abs(sguan->transfer.bpf2_ch[BPF_OWN]->out.output);
            break;
        
        default:
            break;
        }
    }
    #endif // CONFIG_MODE

    // (③VF切SMO中高速域无感闭环)---------------------------------------------------
    #if CONFIG_MODE==MODE_SMO
    static SguanQ high_we=0, high_re=0, low_we=0, low_re=0;
    static SguanQ final_we=0, final_re=0;
    if (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] >= 
        sguan->method.sguanq_ch[SGUANQ_SW_OPEN]){
        sguan->transfer.smo_ch[SMO_OWN]->in.ialpha = sguan->current.real_ialpha;
        sguan->transfer.smo_ch[SMO_OWN]->in.ibeta = sguan->current.real_ibeta;
        sguan->transfer.smo_ch[SMO_OWN]->in.ualpha = sguan->foc.ualpha;
        sguan->transfer.smo_ch[SMO_OWN]->in.ubeta = sguan->foc.ubeta;
        sguan->transfer.smo_ch[SMO_OWN]->in.we = high_we;
        transfer_smo_loop(sguan->transfer.smo_ch[SMO_OWN]);

        SguanQ wc_temp = math_limit(
            sguan->method.sguanq_ch[SGUANQ_ABS_SPEED]*MOTOR_POLES, 1e12, 
            sguan->method.sguanq_ch[SGUANQ_SMO_WC]);
        sguan->transfer.lpf1_ch[LPF_SMO_0]->params.wc = wc_temp;
        sguan->transfer.lpf1_ch[LPF_SMO_1]->params.wc = wc_temp;
        sguan->transfer.lpf1_ch[LPF_SMO_0]->in.input = 
            sguan->transfer.smo_ch[SMO_OWN]->out.e_alpha;
        sguan->transfer.lpf1_ch[LPF_SMO_1]->in.input = 
            sguan->transfer.smo_ch[SMO_OWN]->out.e_beta;
        transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_SMO_0]);
        transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_SMO_1]);

        SguanQ sine, cosine;
        math_sin_cos(sguan->transfer.pll_ch[PLL_OTHER]->out.re, &sine, &cosine);

        sguan->transfer.pll_ch[PLL_OTHER]->in.error = 
            -sguan->transfer.lpf1_ch[LPF_SMO_0]->out.output*cosine - 
            sguan->transfer.lpf1_ch[LPF_SMO_1]->out.output*sine;
        transfer_pll_loop(sguan->transfer.pll_ch[PLL_OTHER]);
        sguan->transfer.lpf1_ch[LPF_OTHER]->in.input = 
            sguan->transfer.pll_ch[PLL_OTHER]->out.we;
        transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_OTHER]);
        high_we = sguan->transfer.lpf1_ch[LPF_OTHER]->out.output;
        high_re = sguan->transfer.pll_ch[PLL_OTHER]->out.re;

        if (sguan->foc.speed_in < 0){
            high_re = math_normalize(
                sguan->transfer.pll_ch[PLL_OTHER]->out.re + VALUE_F_PI);
        }
    }

    static uint8_t switch_count_flag = 0;
    if (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] < 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED]){
        low_we = sguan->foc.speed_in*MOTOR_POLES;
        math_rad_loop(
            &low_re, 
            low_we, 
            PMSM_RUN_T);

        if (sguan->foc.speed_in >= 0){
            sguan->foc.uq_in = 
                sguan->foc.speed_in*sguan->method.sguanq_ch[SGUANQ_VF_K] + 
                sguan->method.sguanq_ch[SGUANQ_VF_MIN];
        }
        else{
            sguan->foc.uq_in = 
                sguan->foc.speed_in*sguan->method.sguanq_ch[SGUANQ_VF_K] - 
                sguan->method.sguanq_ch[SGUANQ_VF_MIN];
        }
        final_we = low_we;
        final_re = low_re;
        switch_count_flag = 0;
    }
    else{
        final_we = high_we;
        final_re = high_re;

        // (速度环积分项初始化为iq*cos(error) + id*sin(error))
        // (电流环D轴PID积分项初始化为uq_in*sin(error) + ud_in*cos(error))
        // (电流环Q轴PID积分项初始化为uq_in*cos(error) - ud_in*sin(error))
        if (!switch_count_flag){
            SguanQ error = math_normalize(high_re - low_re);
            SguanQ error_sin, error_cos;
            math_sin_cos(error, &error_sin, &error_cos);

            sguan->transfer.pid_ch[PID_VEL]->out.i_part = 
                sguan->current.real_iq*error_cos + 
                sguan->current.real_id*error_sin;
            sguan->transfer.pir_ch[PIR_D]->out.i_part = 
                sguan->foc.uq_in*error_sin + sguan->foc.ud_in*error_cos;
            sguan->transfer.pir_ch[PIR_Q]->out.i_part = 
                sguan->foc.uq_in*error_cos - sguan->foc.ud_in*error_cos;
            
            switch_count_flag = 1;
        }
        low_we = high_we;
        low_re = high_re;
    }
    sguan->encoder.other_speed = final_we/MOTOR_POLES;
    sguan->encoder.other_we = final_we;
    sguan->encoder.other_re = final_re;
    #endif // CONFIG_MODE

    // (④IF切MRAS中高速域无感闭环)--------------------------------------------------
    #if CONFIG_MODE==MODE_MRAS
    static SguanQ high_we=0, high_re=0, low_we=0, low_re=0;
    static SguanQ final_we=0, final_re=0;
    if (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] >= 
        sguan->method.sguanq_ch[SGUANQ_SW_OPEN]){
        SguanQ mras_sin, mras_cos, id, iq, ud, uq;
        math_sin_cos(
            sguan->transfer.mras_ch[MRAS_OWN]->out.theta, 
            &mras_sin, 
            &mras_cos);
        math_park(&id, &iq, 
            sguan->current.real_ialpha, 
            sguan->current.real_ibeta, 
            mras_sin, mras_cos);
        math_park(&ud, &uq, 
            sguan->foc.ualpha, 
            sguan->foc.ubeta, 
            mras_sin, mras_cos);

        sguan->transfer.mras_ch[MRAS_OWN]->in.id = id;
        sguan->transfer.mras_ch[MRAS_OWN]->in.iq = iq;
        sguan->transfer.mras_ch[MRAS_OWN]->in.ud = ud;
        sguan->transfer.mras_ch[MRAS_OWN]->in.uq = uq;
        transfer_mras_loop(sguan->transfer.mras_ch[MRAS_OWN]);

        sguan->transfer.lpf1_ch[LPF_OTHER]->in.input = sguan->transfer.mras_ch[MRAS_OWN]->out.we;
        transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_OTHER]);
        high_we = sguan->transfer.lpf1_ch[LPF_OTHER]->out.output;
        high_re = sguan->transfer.mras_ch[MRAS_OWN]->out.theta;
    }

    static uint8_t switch_count_flag = 0;
    if (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] < 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED]){
        low_we = sguan->foc.speed_in*MOTOR_POLES;
        math_rad_loop(
            &low_re, 
            low_we, 
            PMSM_RUN_T);

        sguan->foc.target_iq = sguan->method.sguanq_ch[SGUANQ_IF_IQ];
        final_we = low_we;
        final_re = low_re;
        switch_count_flag = 0;
    }
    else{
        final_we = high_we;
        final_re = high_re;

        // (速度环积分项初始化为IF_Iq*cos(error))
        // (电流环D轴PID积分项初始化为uq_in*sin(error) + ud_in*cos(error))
        // (电流环Q轴PID积分项初始化为uq_in*cos(error) - ud_in*sin(error))
        if (!switch_count_flag){
            SguanQ error = math_normalize(high_re - low_re);
            SguanQ error_sin, error_cos;
            math_sin_cos(error, &error_sin, &error_cos);

            sguan->transfer.pid_ch[PID_VEL]->out.i_part = 
                sguan->method.sguanq_ch[SGUANQ_IF_IQ]*error_cos;
            sguan->transfer.pir_ch[PIR_D]->out.i_part = 
                sguan->foc.uq_in*error_sin + sguan->foc.ud_in*error_cos;
            sguan->transfer.pir_ch[PIR_Q]->out.i_part = 
                sguan->foc.uq_in*error_cos - sguan->foc.ud_in*error_cos;
            
            switch_count_flag = 1;
        }
        low_we = high_we;
        low_re = high_re;
    }
    sguan->encoder.other_speed = final_we/MOTOR_POLES;
    sguan->encoder.other_we = final_we;
    sguan->encoder.other_re = final_re;
    #endif // CONFIG_MODE

    // (⑤纯NFO全速域无感闭环控制)---------------------------------------------------
    #if CONFIG_MODE==MODE_NFO
    sguan->transfer.nfo_ch[NFO_OWN]->in.ialpha = sguan->current.real_ialpha;
    sguan->transfer.nfo_ch[NFO_OWN]->in.ibeta = sguan->current.real_ibeta;
    sguan->transfer.nfo_ch[NFO_OWN]->in.ualpha = sguan->foc.ualpha;
    sguan->transfer.nfo_ch[NFO_OWN]->in.ubeta = sguan->foc.ubeta;
    transfer_nfo_loop(sguan->transfer.nfo_ch[NFO_OWN]);

    SguanQ sine, cosine;
    math_sin_cos(sguan->transfer.pll_ch[PLL_OTHER]->out.re, &sine, &cosine);

    sguan->transfer.pll_ch[PLL_OTHER]->in.error = 
        sguan->transfer.nfo_ch[NFO_OWN]->out.sine_hat*cosine - 
        sguan->transfer.nfo_ch[NFO_OWN]->out.cosine_hat*sine;
    transfer_pll_loop(sguan->transfer.pll_ch[PLL_OTHER]);
    sguan->transfer.lpf1_ch[LPF_OTHER]->in.input = 
        sguan->transfer.pll_ch[PLL_OTHER]->out.we;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_OTHER]);
    sguan->encoder.other_we = sguan->transfer.lpf1_ch[LPF_OTHER]->out.output;
    sguan->encoder.other_speed = sguan->encoder.other_we/MOTOR_POLES;
    sguan->encoder.other_re = sguan->transfer.pll_ch[PLL_OTHER]->out.re;

    if (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] <= 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED]){
        sguan->foc.target_id = 
            (sguan->method.sguanq_ch[SGUANQ_SW_SPEED] - 
            sguan->method.sguanq_ch[SGUANQ_ABS_SPEED])*
            sguan->method.sguanq_ch[SGUANQ_NFO_ID]/
            sguan->method.sguanq_ch[SGUANQ_SW_SPEED];
    }
    else{
        sguan->foc.target_id = 0.0f;
    }
    #endif // CONFIG_MODE

    // 8.计算三角函数
    #if CONFIG_MODE>=MODE_VF
    math_sin_cos(
        sguan->encoder.other_re, 
        &sguan->foc.sine, 
        &sguan->foc.cosine);
    #else // CONFIG_MODE
    math_sin_cos(
        sguan->encoder.real_re, 
        &sguan->foc.sine, 
        &sguan->foc.cosine);
    #endif // CONFIG_MODE
}

// ([high_loop]控制器运算开始...PWM开启、矢量合成、电流计算、角度计算、控制器)
void main_high_com_m1(SguanFoc *sguan){
    // Write_your_main_code
    // 1.频率记拍器
    #if (CONFIG_MODE>=MODE_VEL) && (CONFIG_MODE!=MODE_VF) && (CONFIG_MODE!=MODE_IF)
    static uint32_t control_count = 0;  
    control_count++;
    #endif // CONFIG_MODE

    // 2.位置环PID“编码器”
    #if CONFIG_MODE==MODE_POS
    sguan->transfer.pid_ch[PID_POS]->params.out_max = sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.out_min = -sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.int_max = sguan->method.sguanq_ch[SGUANQ_POS];
    sguan->transfer.pid_ch[PID_POS]->params.int_min = -sguan->method.sguanq_ch[SGUANQ_POS];
    if (control_count >= sguan->method.response*sguan->method.response){
        sguan->transfer.pid_ch[PID_POS]->in.ref = sguan->foc.target_position;
        sguan->transfer.pid_ch[PID_POS]->in.fbk = sguan->encoder.real_position;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_POS]);
        sguan->foc.speed_in = sguan->transfer.pid_ch[PID_POS]->out.output;
        control_count = 0;
    }
    #endif // CONFIG_MODE

    // 3.速度环PID“编码器”
    #if (CONFIG_MODE==MODE_VEL) || (CONFIG_MODE==MODE_POS)
    if ((control_count % sguan->method.response) == 0){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.real_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        #if CONFIG_MODE!=MODE_POS
        control_count = 0;
        #endif // CONFIG_MODE
    }
    #endif // CONFIG_MODE

    // 4.无感控制算法单开（大篇幅）“无感”
    // (①VF开环)-------------------------------------------------------------------
    #if (CONFIG_MODE==MODE_VF)
    if (sguan->foc.speed_in >= 0){
        sguan->foc.uq_in = 
            sguan->foc.speed_in*sguan->method.sguanq_ch[SGUANQ_VF_K] + 
            sguan->method.sguanq_ch[SGUANQ_VF_MIN];
    }
    else{
        sguan->foc.uq_in = 
            sguan->foc.speed_in*sguan->method.sguanq_ch[SGUANQ_VF_K] - 
            sguan->method.sguanq_ch[SGUANQ_VF_MIN];
    }
    #endif // CONFIG_MODE

    // (②IF开环)-------------------------------------------------------------------
    #if CONFIG_MODE==MODE_IF
    sguan->foc.target_iq = sguan->method.sguanq_ch[SGUANQ_IF_IQ];
    #endif // CONFIG_MODE

    // (③纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    return;
    #endif // CONFIG_MODE

    // (④VF切SMO中高速域无感闭环)---------------------------------------------------
    #if CONFIG_MODE==MODE_SMO
    if ((control_count >= sguan->method.response) && 
        (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] >= 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED])){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.other_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        control_count = 0;
    }
    if ((sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] < 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED])){
        return;
    }
    #endif // CONFIG_MODE

    // (⑤IF切MRAS中高速域无感闭环)--------------------------------------------------
    #if CONFIG_MODE==MODE_MRAS
    if ((control_count >= sguan->method.response) && 
        (sguan->method.sguanq_ch[SGUANQ_ABS_SPEED] >= 
        sguan->method.sguanq_ch[SGUANQ_SW_SPEED])){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.other_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        control_count = 0;
    }
    #endif // CONFIG_MODE

    // (⑥纯NFO全速域无感闭环控制)---------------------------------------------------
    #if CONFIG_MODE==MODE_NFO
    if ((control_count % sguan->method.response) == 0){
        sguan->transfer.pid_ch[PID_VEL]->in.ref = sguan->foc.speed_in;
        sguan->transfer.pid_ch[PID_VEL]->in.fbk = sguan->encoder.other_speed;
        transfer_pid_loop(sguan->transfer.pid_ch[PID_VEL]);
        sguan->foc.target_iq = sguan->transfer.pid_ch[PID_VEL]->out.output;
        #if CONFIG_MODE!=MODE_POS
        control_count = 0;
        #endif // CONFIG_MODE
    }
    #endif // CONFIG_MODE

    // 5.双电流环PIR_前馈补偿“编码器或者无感”
    #if (CONFIG_MODE>=MODE_CUR) && (CONFIG_MODE!=MODE_VF)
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
    sguan->foc.ud_in = 1.28f;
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
    // (②纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    driver_delay(800); // 角度收敛0度或者180度
    #endif // CONFIG_MODE
}

// ([master_loop]PWM、矢量、电流、角度计算开启...但控制器还未开启)
void main_master_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
    // (②纯HFI低速域电压开环)---------------------------------------------------
    #if CONFIG_MODE==MODE_HFI
    sguan->method.uint8_ch[UINT8_HFI_NSD] = 1;
    driver_delay(600);  // 正向电压偏置
    sguan->method.uint8_ch[UINT8_HFI_NSD] = 2;
    driver_delay(200);  // 正向电流偏置+高频电流积分
    sguan->method.uint8_ch[UINT8_HFI_NSD] = 3;
    driver_delay(600);  // 反向电流偏置
    sguan->method.uint8_ch[UINT8_HFI_NSD] = 4;
    driver_delay(200);  // 反向电流偏置+高频电流积分
    sguan->method.uint8_ch[UINT8_HFI_NSD] = 0;
    driver_delay(20);   // 停止电压偏置
    if (sguan->method.sguanq_ch[SGUANQ_HFI_D_HIGH0] < 
        sguan->method.sguanq_ch[SGUANQ_HFI_D_HIGH1]){
        sguan->encoder.other_offset = VALUE_F_PI;
    }
    #endif // CONFIG_MODE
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
