/* ===================================================================
 * 文件:     UnitLib_Patch.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_定点补丁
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
#include "UnitLib_Patch.h"

// ================================================================================
// 1.定点运算补丁初始化和离散运行函数
void patch_transfer1_init(__LocalTransfer1 *transfer){ }
void patch_transfer2_init(__LocalTransfer2 *transfer){ }
void patch_transfer3_init(__LocalTransfer3 *transfer){ }
void patch_transfer4_init(__LocalTransfer4 *transfer){ }
void patch_transfer5_init(__LocalTransfer5 *transfer){ }
void patch_integrator_init(__LocalIntegrator *integrator){ }
void patch_derivative_init(__LocalDerivative *derivative){ }

void patch_hall_init(__LocalHall *hall){ 
    SguanQ high = math_from_float(hall->params.hall_high, VALUE_F_ONE);
    SguanQ low = math_from_float(hall->params.hall_low, VALUE_F_ONE);
    if (low >= high){
        low = (SguanQ)(high - 1);
        if (low < 0){
            low = 0;
        }
    }
    hall->data->hall_high = high;
    hall->data->hall_low = low;

    static uint8_t count = 0;
    if (!count){
        hall->data->gain = VALUE_Q15_MAX;
        hall->data->complement_gain = 0;
        count = 1;
        return;
    }

    SguanF gain = (hall->params.t*hall->params.wc)/
        (VALUE_F_ONE + hall->params.t*hall->params.wc);
    SguanF complement_gain = VALUE_F_ONE/
        (VALUE_F_ONE + hall->params.t*hall->params.wc);

    hall->data->gain = math_from_float(gain, VALUE_F_ONE);
    hall->data->complement_gain = 
        math_from_float(complement_gain, VALUE_F_ONE);
}

void patch_ladrc1_init(__LocalLadrc1 *ladrc){ }
void patch_ladrc2_init(__LocalLadrc2 *ladrc){ }
void patch_smc_init(__LocalSmc *smc){ }
void patch_dpcc_init(__LocalDpcc *dpcc){ }

void patch_pir_init(__LocalPir *pir){ 
    pir->data->t = math_from_float(PMSM_RUN_T, VALUE_BASE_TIME);
    pir->data->kp = math_from_float_shift(
        pir->params.kp, VALUE_BASE_RESISTOR, &pir->data->kp_n);
    pir->data->ki = math_from_float_shift(
        pir->params.ki, (VALUE_BASE_RESISTOR/VALUE_BASE_TIME),
        &pir->data->ki_n);

    pir->data->out_max = math_from_float(pir->params.out_max, VALUE_BASE_VOLTAGE);
    pir->data->out_min = math_from_float(pir->params.out_min, VALUE_BASE_VOLTAGE);
    pir->data->int_max = math_from_float(pir->params.int_max, VALUE_BASE_VOLTAGE);
    pir->data->int_min = math_from_float(pir->params.int_min, VALUE_BASE_VOLTAGE);
}

void patch_pid_init(__LocalPid *pid){ 
    pid->data->t = math_from_float(pid->params.t, VALUE_BASE_TIME);
    pid->data->kp = math_from_float_shift(
        pid->params.kp, (VALUE_BASE_CURRENT/VALUE_BASE_SPEED),
        &pid->data->kp_n);
    pid->data->ki = math_from_float_shift(
        pid->params.ki, (VALUE_BASE_CURRENT/VALUE_BASE_RAD),
        &pid->data->ki_n);

    pid->data->out_max = math_from_float(pid->params.out_max, VALUE_BASE_CURRENT);
    pid->data->out_min = math_from_float(pid->params.out_min, VALUE_BASE_CURRENT);
    pid->data->int_max = math_from_float(pid->params.int_max, VALUE_BASE_CURRENT);
    pid->data->int_min = math_from_float(pid->params.int_min, VALUE_BASE_CURRENT);
}

void patch_pll_init(__LocalPll *pll){
    pll->data->t = math_from_float(PMSM_RUN_T, VALUE_BASE_TIME);
    SguanF gain = (pll->params.t*pll->params.wc)/
        (VALUE_F_ONE + pll->params.t*pll->params.wc);
    SguanF complement_gain = VALUE_F_ONE/
        (VALUE_F_ONE + pll->params.t*pll->params.wc);
    
    pll->data->gain = math_from_float(gain, VALUE_F_ONE);
    pll->data->complement_gain = 
        math_from_float(complement_gain, VALUE_F_ONE);

    pll->data->kp_n = 4; // 13-9
    pll->data->ki_n = 6; // 24-18
}

void patch_lpf1_init(__LocalLpf1 *lpf){ 
    SguanF gain = (lpf->params.t*lpf->params.wc)/
        (VALUE_F_ONE + lpf->params.t*lpf->params.wc);
    SguanF complement_gain = VALUE_F_ONE/
        (VALUE_F_ONE + lpf->params.t*lpf->params.wc);
    
    lpf->data->gain = math_from_float(gain, VALUE_F_ONE);
    lpf->data->complement_gain = 
        math_from_float(complement_gain, VALUE_F_ONE);
}

void patch_lpf2_init(__LocalLpf2 *lpf){ }
void patch_hpf1_init(__LocalHpf1 *hpf){ }
void patch_hpf2_init(__LocalHpf2 *hpf){ }
void patch_bpf1_init(__LocalBpf1 *bpf){ }
void patch_bpf2_init(__LocalBpf2 *bpf){ }
void patch_sogi_init(__LocalSogi *sogi){ }
void patch_nf_init(__LocalNf *nf){ }
void patch_tpnf_init(__LocalTpnf *tpnf){ }
void patch_dob_init(__LocalDob *dob){ }
void patch_rls_init(__LocalRls *rls){ }
void patch_smo_init(__LocalSmo *smo){ }
void patch_nfo_init(__LocalNfo *nlfo){ }
void patch_afo_init(__LocalAfo *vcfo){ }
void patch_hfi_init(__LocalHfi *hfi){ }
void patch_rolo_init(__LocalRolo *rolo){ }
void patch_mras_init(__LocalMras *mras){ }
void patch_ekf_init(__LocalEkf *ekf){ }
// (分割线)------------------------------------------------------------------------
void patch_transfer1_loop(__LocalTransfer1 *transfer){ }
void patch_transfer2_loop(__LocalTransfer2 *transfer){ }
void patch_transfer3_loop(__LocalTransfer3 *transfer){ }
void patch_transfer4_loop(__LocalTransfer4 *transfer){ }
void patch_transfer5_loop(__LocalTransfer5 *transfer){ }
void patch_integrator_loop(__LocalIntegrator *integrator){ }
void patch_derivative_loop(__LocalDerivative *derivative){ }

void patch_hall_loop(__LocalHall *hall){ 
    if (hall->params.recalculate_total_flag){
        patch_hall_init(hall);
    }

    static const uint8_t v[6] = {5, 3, 4, 1, 0, 2};
    uint8_t signal_a=0, signal_b=0, signal_c=0 ,sector=0;

    hall->data->hall_a = math_mul(hall->data->hall_a, hall->data->complement_gain);
    hall->data->hall_b = math_mul(hall->data->hall_b, hall->data->complement_gain);
    hall->data->hall_c = math_mul(hall->data->hall_c, hall->data->complement_gain);
    if (hall->in.gpio_a){
        hall->data->hall_a = math_add(hall->data->hall_a, hall->data->gain);
    }
    if (hall->in.gpio_b){
        hall->data->hall_b = math_add(hall->data->hall_b, hall->data->gain);
    }
    if (hall->in.gpio_c){
        hall->data->hall_c = math_add(hall->data->hall_c, hall->data->gain);
    }
    
    if (hall->data->hall_a >= hall->data->hall_high)   signal_a = 1;
    else if(hall->data->hall_a <= hall->data->hall_low)signal_a = 0;
    if (hall->data->hall_b >= hall->data->hall_high)   signal_b = 1;
    else if(hall->data->hall_b <= hall->data->hall_low)signal_b = 0;
    if (hall->data->hall_c >= hall->data->hall_high)   signal_c = 1;
    else if(hall->data->hall_c <= hall->data->hall_low)signal_c = 0;

    sector = (signal_a << 2) | (signal_b << 1) | (signal_c);
    if ((sector >= 1) && (sector <= 6)){
        hall->out.sector = v[sector - 1];
    }
}

void patch_ladrc1_loop(__LocalLadrc1 *ladrc){ }
void patch_ladrc2_loop(__LocalLadrc2 *ladrc){ }
void patch_smc_loop(__LocalSmc *smc){ }
void patch_dpcc_loop(__LocalDpcc *dpcc){ }

void patch_pir_loop(__LocalPir *pir){ 
    if (pir->params.recalculate_total_flag){
        patch_pir_init(pir);
    }
    
    // (计算比例积分项)
    pir->data->input = math_sub(pir->in.ref, pir->in.fbk);
    if (pir->data->ki){
        const int32_t limit_max = (int32_t)pir->data->int_max * 32768;
        const int32_t limit_min = (int32_t)pir->data->int_min * 32768;

        if (pir->data->integralfrozen_flag){
            // 误差反向，或积分已回到上下限之内，则解除冻结
            if (((pir->data->input >= 0) && (pir->data->i_acc_q30 < 0)) ||
                ((pir->data->input < 0) && (pir->data->i_acc_q30 >= 0)) ||
                ((pir->data->i_acc_q30 > limit_min) &&
                 (pir->data->i_acc_q30 < limit_max))){
                pir->data->integralfrozen_flag = 0;
            }
        }

        if (!pir->data->integralfrozen_flag){
            // Q30积分：Q15电流积分的低15位保留为小数，避免小误差被舍掉
            int32_t product = (int32_t)pir->data->input *
                              (int32_t)pir->data->ki;
            int64_t term = (int64_t)product * (int64_t)pir->data->t;
            int32_t right = 15 - pir->data->ki_n;
            int64_t delta;

            if (right > 0){
                if (term >= 0){
                    delta = (term + (1LL << (right - 1))) >> right;
                } else{
                    delta = -(((-term) + (1LL << (right - 1))) >> right);
                }
            } else if (right == 0){
                delta = term;
            } else{
                // 自动缩放限幅在±15以内，这里只做安全饱和
                delta = (term > 0) ? (1LL << 60) : -(1LL << 60);
            }

            int64_t next = (int64_t)pir->data->i_acc_q30 + delta;
            if (next > limit_max){
                next = limit_max;
                pir->data->integralfrozen_flag = 1;
            }
            else if (next < limit_min){
                next = limit_min;
                pir->data->integralfrozen_flag = 1;
            }
            pir->data->i_acc_q30 = (int32_t)next;
        }

        // Q30 -> Q15（四舍五入），作为对外可见的积分项
        if (pir->data->i_acc_q30 >= 0){
            pir->out.i_part = 
                (SguanQ)((pir->data->i_acc_q30 + 16384) >> 15);
        } else{
            pir->out.i_part = 
                (SguanQ)(-(((-pir->data->i_acc_q30) + 16384) >> 15));
        }
    }
    
    // (更新最终输出并限幅)
    SguanQ output = math_add(
        math_mul_shift_scale(
            pir->data->input, pir->data->kp, pir->data->kp_n),
        pir->out.i_part);
    pir->out.output = math_limit(
        output, 
        pir->data->out_max, 
        pir->data->out_min);
}

void patch_pid_loop(__LocalPid *pid){ 
    if (pid->params.recalculate_total_flag){
        patch_pid_init(pid);
    }
    
    // (计算比例积分项)
    pid->data->input = math_sub(pid->in.ref, pid->in.fbk);
    if (pid->data->ki){
        const int32_t limit_max = (int32_t)pid->data->int_max * 32768;
        const int32_t limit_min = (int32_t)pid->data->int_min * 32768;

        if (pid->data->integralfrozen_flag){
            // 误差反向，或积分已回到上下限之内，则解除冻结
            if (((pid->data->input >= 0) && (pid->data->i_acc_q30 < 0)) ||
                ((pid->data->input < 0) && (pid->data->i_acc_q30 >= 0)) ||
                ((pid->data->i_acc_q30 > limit_min) &&
                 (pid->data->i_acc_q30 < limit_max))){
                pid->data->integralfrozen_flag = 0;
            }
        }

        if (!pid->data->integralfrozen_flag){
            // Q30积分：Q15电流积分的低15位保留为小数，避免小误差被舍掉
            int32_t product = (int32_t)pid->data->input *
                              (int32_t)pid->data->ki;
            int64_t term = (int64_t)product * (int64_t)pid->data->t;
            int32_t right = 15 - pid->data->ki_n;
            int64_t delta;

            if (right > 0){
                if (term >= 0){
                    delta = (term + (1LL << (right - 1))) >> right;
                } else{
                    delta = -(((-term) + (1LL << (right - 1))) >> right);
                }
            } else if (right == 0){
                delta = term;
            } else{
                // 自动缩放限幅在±15以内，这里只做安全饱和
                delta = (term > 0) ? (1LL << 60) : -(1LL << 60);
            }

            int64_t next = (int64_t)pid->data->i_acc_q30 + delta;
            if (next > limit_max){
                next = limit_max;
                pid->data->integralfrozen_flag = 1;
            }
            else if (next < limit_min){
                next = limit_min;
                pid->data->integralfrozen_flag = 1;
            }
            pid->data->i_acc_q30 = (int32_t)next;
        }

        // Q30 -> Q15（四舍五入），作为对外可见的积分项
        if (pid->data->i_acc_q30 >= 0){
            pid->out.i_part = (SguanQ)(
                (pid->data->i_acc_q30 + 16384) >> 15);
        } else{
            pid->out.i_part = (SguanQ)(
                -(((-pid->data->i_acc_q30) + 16384) >> 15));
        }
    }
    
    // (更新最终输出并限幅)
    SguanQ output = math_add(
        math_mul_shift_scale(
            pid->data->input, pid->data->kp, pid->data->kp_n),
        pid->out.i_part);
    pid->out.output = math_limit(
        output, 
        pid->data->out_max, 
        pid->data->out_min);
}

void patch_pll_loop(__LocalPll *pll){ 
    if (pll->params.recalculate_total_flag){
        patch_pll_init(pll);
    }
    SguanQ we_q = math_limit(
        math_abs(pll->out.we), 
        VALUE_Q15_MAX, 
        240);
    pll->data->kp = math_mul(we_q, 23170);  // 自适应pll参数
    pll->data->ki = math_mul(we_q, we_q);

    // (后续PLL整数流程)
    pll->data->io = math_add(
        math_mul(pll->in.error, pll->data->t), 
        pll->data->io);
    SguanQ kp_out = math_mul_shift_scale(
        pll->data->kp, pll->in.error, pll->data->kp_n);
    SguanQ ki_out = math_mul_shift_scale(
        pll->data->ki, pll->data->io, pll->data->ki_n);

    SguanQ we_temp = math_add(kp_out, ki_out);
    pll->out.re = math_add(
        math_mul(we_temp, pll->data->t), 
        pll->out.re);

    // (PLL输出we滤波)
    pll->out.we = math_add(
        math_mul(we_temp, pll->data->gain), 
        math_mul(pll->out.we, pll->data->complement_gain));
}

void patch_lpf1_loop(__LocalLpf1 *lpf){ 
    if (lpf->params.recalculate_total_flag){
        patch_lpf1_init(lpf);
    }

    lpf->out.output = math_add(
        math_mul(lpf->in.input, lpf->data->gain), 
        math_mul(lpf->out.output, lpf->data->complement_gain));
}

void patch_lpf2_loop(__LocalLpf2 *lpf){ }
void patch_hpf1_loop(__LocalHpf1 *hpf){ }
void patch_hpf2_loop(__LocalHpf2 *hpf){ }
void patch_bpf1_loop(__LocalBpf1 *bpf){ }
void patch_bpf2_loop(__LocalBpf2 *bpf){ }
void patch_sogi_loop(__LocalSogi *sogi){ }
void patch_nf_loop(__LocalNf *nf){ }
void patch_tpnf_loop(__LocalTpnf *tpnf){ }
void patch_dob_loop(__LocalDob *dob){ }
void patch_rls_loop(__LocalRls *rls){ }
void patch_smo_loop(__LocalSmo *smo){ }
void patch_nfo_loop(__LocalNfo *nlfo){ }
void patch_afo_loop(__LocalAfo *vcfo){ }
void patch_hfi_loop(__LocalHfi *hfi){ }
void patch_rolo_loop(__LocalRolo *rolo){ }
void patch_mras_loop(__LocalMras *mras){ }
void patch_ekf_loop(__LocalEkf *ekf){ }

