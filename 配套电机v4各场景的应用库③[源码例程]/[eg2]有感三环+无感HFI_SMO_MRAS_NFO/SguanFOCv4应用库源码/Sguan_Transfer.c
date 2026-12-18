/* ===================================================================
 * 文件:     Sguan_Transfer.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     1.Sguan固件库_传函模块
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
#include "Sguan_Transfer.h"

/* SguanFOC配置文件声明 */
#include "UnitLib_Patch.h"

// ================================================================================
// 1.局部量__local声明
// (最简初始化声明，依赖参数的固定系数)
static void __local_transfer1_initial(__LocalTransfer1 *transfer);
static void __local_transfer2_initial(__LocalTransfer2 *transfer);
static void __local_transfer3_initial(__LocalTransfer3 *transfer);
static void __local_transfer4_initial(__LocalTransfer4 *transfer);
static void __local_transfer5_initial(__LocalTransfer5 *transfer);
// __local_integrator_initial...........此函数无需定义
static void __local_derivative_initial(__LocalDerivative *derivative);
// __local_hall_initial.................此函数无需定义
static void __local_ladrc1_initial(__LocalLadrc1 *ladrc);
static void __local_ladrc2_initial(__LocalLadrc2 *ladrc);
// __local_smc_initial..................此函数无需定义
// __local_dpcc_initial.................此函数无需定义
static void __local_pir_initial(__LocalPir *pir);
static void __local_pid_initial(__LocalPid *pid);
static void __local_pll_initial(__LocalPll *pll);
static void __local_lpf1_initial(__LocalLpf1 *lpf);
static void __local_lpf2_initial(__LocalLpf2 *lpf);
static void __local_hpf1_initial(__LocalHpf1 *hpf);
static void __local_hpf2_initial(__LocalHpf2 *hpf);
static void __local_bpf1_initial(__LocalBpf1 *bpf);
static void __local_bpf2_initial(__LocalBpf2 *bpf);
static void __local_sogi_initial(__LocalSogi *sogi);
static void __local_nf_initial(__LocalNf *nf);
static void __local_tpnf_initial(__LocalTpnf *tpnf);
static void __local_dob_initial(__LocalDob *dob);
static void __local_rls_step(
    __LocalRls *rls, const SguanQ phi[3], SguanQ y);
static void __local_smo_step(
    __LocalSmo *smo, 
    SguanQ ix_input, 
    SguanQ ux_input, 
    SguanQ iy_input, 
    SguanQ *ix_output, 
    SguanQ *ex_output, 
    uint8_t *integralfrozen_flag, 
    int8_t dir);
static void __local_nfo_initial(__LocalNfo *nfo);
static void __local_afo_initial(__LocalAfo *afo);
static void __local_hfi_initial(__LocalHfi *hfi);
static void __local_rolo_initial(__LocalRolo *rolo);
// __local_mras_initial.................此函数无需定义
// __local_ekf_initial..................此函数无需定义

// (局部函数完整初始化声明)
static void __local_transfer1_init(__LocalTransfer1 *transfer);
static void __local_transfer2_init(__LocalTransfer2 *transfer);
static void __local_transfer3_init(__LocalTransfer3 *transfer);
static void __local_transfer4_init(__LocalTransfer4 *transfer);
static void __local_transfer5_init(__LocalTransfer5 *transfer);
static void __local_integrator_init(__LocalIntegrator *integrator);
static void __local_derivative_init(__LocalDerivative *derivative);
static void __local_hall_init(__LocalHall *hall);
static void __local_ladrc1_init(__LocalLadrc1 *ladrc);
static void __local_ladrc2_init(__LocalLadrc2 *ladrc);
static void __local_smc_init(__LocalSmc *smc);
static void __local_dpcc_init(__LocalDpcc *dpcc);
static void __local_pir_init(__LocalPir *pir);
static void __local_pid_init(__LocalPid *pid);
static void __local_pll_init(__LocalPll *pll);
static void __local_lpf1_init(__LocalLpf1 *lpf);
static void __local_lpf2_init(__LocalLpf2 *lpf);
static void __local_hpf1_init(__LocalHpf1 *hpf);
static void __local_hpf2_init(__LocalHpf2 *hpf);
static void __local_bpf1_init(__LocalBpf1 *bpf);
static void __local_bpf2_init(__LocalBpf2 *bpf);
static void __local_sogi_init(__LocalSogi *sogi);
static void __local_nf_init(__LocalNf *nf);
static void __local_tpnf_init(__LocalTpnf *tpnf);
static void __local_dob_init(__LocalDob *dob);
static void __local_rls_init(__LocalRls *rls);
static void __local_smo_init(__LocalSmo *smo);
static void __local_nfo_init(__LocalNfo *nfo);
static void __local_afo_init(__LocalAfo *afo);
static void __local_hfi_init(__LocalHfi *hfi);
static void __local_rolo_init(__LocalRolo *rolo);
static void __local_mras_init(__LocalMras *mras);
static void __local_ekf_init(__LocalEkf *ekf);
// (分割线)-------------------------------------------------------------------------
static void __local_delay1_init(__LocalDelay1 *delay);
static void __local_delay2_init(__LocalDelay2 *delay);
static void __local_delay3_init(__LocalDelay3 *delay);

// (通用清零宏，整体清零实例)
#define __LOCAL_ZERO_ALL(obj) \
    do{ \
        math_memset(&(obj)->in,  0, sizeof((obj)->in)); \
        math_memset(&(obj)->out, 0, sizeof((obj)->out)); \
        math_memset((obj)->data, 0, sizeof(*(obj)->data)); \
    }while(0)

// ================================================================================
// 2.实例获取静态池(声明)
// (实例静态池获取声明)
#if CONFIG_TRANSFER1
static __LocalTransfer1 *__local_transfer1_get(uint8_t motor, int ch);
#endif
#if CONFIG_TRANSFER2
static __LocalTransfer2 *__local_transfer2_get(uint8_t motor, int ch);
#endif
#if CONFIG_TRANSFER3
static __LocalTransfer3 *__local_transfer3_get(uint8_t motor, int ch);
#endif
#if CONFIG_TRANSFER4
static __LocalTransfer4 *__local_transfer4_get(uint8_t motor, int ch);
#endif
#if CONFIG_TRANSFER5
static __LocalTransfer5 *__local_transfer5_get(uint8_t motor, int ch);
#endif
#if CONFIG_INTEGRATOR
static __LocalIntegrator *__local_integrator_get(uint8_t motor, int ch);
#endif
#if CONFIG_DERIVATIVE
static __LocalDerivative *__local_derivative_get(uint8_t motor, int ch);
#endif
#if CONFIG_HALL
static __LocalHall *__local_hall_get(uint8_t motor, int ch);
#endif
#if CONFIG_LADRC1
static __LocalLadrc1 *__local_ladrc1_get(uint8_t motor, int ch);
#endif
#if CONFIG_LADRC2
static __LocalLadrc2 *__local_ladrc2_get(uint8_t motor, int ch);
#endif
#if CONFIG_SMC
static __LocalSmc *__local_smc_get(uint8_t motor, int ch);
#endif
#if CONFIG_DPCC
static __LocalDpcc *__local_dpcc_get(uint8_t motor, int ch);
#endif
#if CONFIG_PIR
static __LocalPir *__local_pir_get(uint8_t motor, int ch);
#endif
#if CONFIG_PID
static __LocalPid *__local_pid_get(uint8_t motor, int ch);
#endif
#if CONFIG_PLL
static __LocalPll *__local_pll_get(uint8_t motor, int ch);
#endif
#if CONFIG_LPF1
static __LocalLpf1 *__local_lpf1_get(uint8_t motor, int ch);
#endif
#if CONFIG_LPF2
static __LocalLpf2 *__local_lpf2_get(uint8_t motor, int ch);
#endif
#if CONFIG_HPF1
static __LocalHpf1 *__local_hpf1_get(uint8_t motor, int ch);
#endif
#if CONFIG_HPF2
static __LocalHpf2 *__local_hpf2_get(uint8_t motor, int ch);
#endif
#if CONFIG_BPF1
static __LocalBpf1 *__local_bpf1_get(uint8_t motor, int ch);
#endif
#if CONFIG_BPF2
static __LocalBpf2 *__local_bpf2_get(uint8_t motor, int ch);
#endif
#if CONFIG_SOGI
static __LocalSogi *__local_sogi_get(uint8_t motor, int ch);
#endif
#if CONFIG_NF
static __LocalNf *__local_nf_get(uint8_t motor, int ch);
#endif
#if CONFIG_TPNF
static __LocalTpnf *__local_tpnf_get(uint8_t motor, int ch);
#endif
#if CONFIG_DOB
static __LocalDob *__local_dob_get(uint8_t motor, int ch);
#endif
#if CONFIG_RLS
static __LocalRls *__local_rls_get(uint8_t motor, int ch);
#endif
#if CONFIG_SMO
static __LocalSmo *__local_smo_get(uint8_t motor, int ch);
#endif
#if CONFIG_NFO
static __LocalNfo *__local_nfo_get(uint8_t motor, int ch);
#endif
#if CONFIG_AFO
static __LocalAfo *__local_afo_get(uint8_t motor, int ch);
#endif
#if CONFIG_HFI
static __LocalHfi *__local_hfi_get(uint8_t motor, int ch);
#endif
#if CONFIG_ROLO
static __LocalRolo *__local_rolo_get(uint8_t motor, int ch);
#endif
#if CONFIG_MRAS
static __LocalMras *__local_mras_get(uint8_t motor, int ch);
#endif
#if CONFIG_EKF
static __LocalEkf *__local_ekf_get(uint8_t motor, int ch);
#endif
// (分割线)-------------------------------------------------------------------------
#if CONFIG_DELAY1
static __LocalDelay1 *__local_delay1_get(uint8_t motor, int ch);
#endif
#if CONFIG_DELAY2
static __LocalDelay2 *__local_delay2_get(uint8_t motor, int ch);
#endif
#if CONFIG_DELAY3
static __LocalDelay3 *__local_delay3_get(uint8_t motor, int ch);
#endif

// (数学函数实例(正弦/余弦/正切/反正切)获取声明)
__LocalSine *__local_sine_get(uint8_t motor);
__LocalCosine *__local_cosine_get(uint8_t motor);
__LocalSinCos *__local_sincos_get(uint8_t motor);
__LocalTan *__local_tan_get(uint8_t motor);
__LocalAtan *__local_atan_get(uint8_t motor);

// ================================================================================
// 3.全局函数transfer高级模块
// (典型一阶传递函数，计数1)--------------------------|------------------------------
struct __LocalTransfer1Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTransfer1 data;                            // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i;                                       // (状态)历史输入
    SguanQ o;                                       // (状态)历史输出

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[2];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (典型一阶传递函数，计数1)
static void __local_transfer1_initial(__LocalTransfer1 *transfer){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    transfer->data->data_num[0] = 
        VALUE_F_TWO*transfer->params.num1 + 
        transfer->params.num0*transfer->params.t;
    transfer->data->data_num[1] = 
        -VALUE_F_TWO*transfer->params.num1 + 
        transfer->params.num0*transfer->params.t;

    transfer->data->data_den[0] = 
        VALUE_F_TWO*transfer->params.den1 + 
        transfer->params.den0*transfer->params.t;
    transfer->data->data_den[1] = 
        -VALUE_F_TWO*transfer->params.den1 + 
        transfer->params.den0*transfer->params.t;
    #endif // VALUE_MODE_MATH
}

// (典型一阶传递函数，计数1)
static void __local_transfer1_init(__LocalTransfer1 *transfer){
    // 初始化为零
    __LOCAL_ZERO_ALL(transfer);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_transfer1_initial;
    patch_transfer1_init(transfer);
    #else // VALUE_MODE_MATH
    __local_transfer1_initial(transfer);
    #endif // VALUE_MODE_MATH
}

// (典型一阶传递函数，计数1)
void transfer_transfer1_loop(__LocalTransfer1 *transfer){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_transfer1_loop(transfer);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (transfer->params.recalculate_total_flag){
        __local_transfer1_initial(transfer);
    }

    // 2.运算传递函数
    transfer->out.output = 
        (transfer->in.input*transfer->data->data_num[0] + 
        transfer->data->i*transfer->data->data_num[1] - 
        transfer->data->o*transfer->data->data_den[1])/transfer->data->data_den[0];

    // 3.更新历史数值
    transfer->data->i = transfer->in.input;
    transfer->data->o = transfer->out.output;
    #endif // VALUE_MODE_MATH
}

// (典型二阶传递函数，计数2)--------------------------|------------------------------
struct __LocalTransfer2Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTransfer2 data;                            // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ t_pow2;                                  // (系数)t的平方

    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[3];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (典型二阶传递函数，计数2)
static void __local_transfer2_initial(__LocalTransfer2 *transfer){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    transfer->data->data_num[0] = 
        VALUE_F_FOUR*transfer->params.num2 + 
        VALUE_F_TWO*transfer->params.num1*transfer->params.t + 
        transfer->params.num0*transfer->data->t_pow2;
    transfer->data->data_num[1] = 
        -VALUE_F_EIGHT*transfer->params.num2 + 
        VALUE_F_TWO*transfer->params.num0*transfer->data->t_pow2;
    transfer->data->data_num[2] = 
        VALUE_F_FOUR*transfer->params.num2 - 
        VALUE_F_TWO*transfer->params.num1*transfer->params.t + 
        transfer->params.num0*transfer->data->t_pow2;
    
    transfer->data->data_den[0] = 
        VALUE_F_FOUR*transfer->params.den2 + 
        VALUE_F_TWO*transfer->params.den1*transfer->params.t + 
        transfer->params.den0*transfer->data->t_pow2;
    transfer->data->data_den[1] = 
        -VALUE_F_EIGHT*transfer->params.den2 + 
        VALUE_F_TWO*transfer->params.den0*transfer->data->t_pow2;
    transfer->data->data_den[2] = 
        VALUE_F_FOUR*transfer->params.den2 - 
        VALUE_F_TWO*transfer->params.den1*transfer->params.t + 
        transfer->params.den0*transfer->data->t_pow2;
    #endif // VALUE_MODE_MATH
}

// (典型二阶传递函数，计数2)
static void __local_transfer2_init(__LocalTransfer2 *transfer){
    // 初始化为零
    __LOCAL_ZERO_ALL(transfer);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_transfer2_initial;
    patch_transfer2_init(transfer);
    #else // VALUE_MODE_MATH
    transfer->data->t_pow2 = math_pow(transfer->params.t, 2);
    __local_transfer2_initial(transfer);
    #endif // VALUE_MODE_MATH
}

// (典型二阶传递函数，计数2)
void transfer_transfer2_loop(__LocalTransfer2 *transfer){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_transfer2_loop(transfer);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (transfer->params.recalculate_total_flag){
        __local_transfer2_initial(transfer);
    }

    // 2.运算传递函数
    transfer->out.output = 
        (transfer->in.input*transfer->data->data_num[0] + 
        transfer->data->i[0]*transfer->data->data_num[1] + 
        transfer->data->i[1]*transfer->data->data_num[2] - 
        transfer->data->o[0]*transfer->data->data_den[1] - 
        transfer->data->o[1]*transfer->data->data_den[2])/transfer->data->data_den[0];

    // 3.更新历史数值
    transfer->data->i[1] = transfer->data->i[0];
    transfer->data->i[0] = transfer->in.input;

    transfer->data->o[1] = transfer->data->o[0];
    transfer->data->o[0] = transfer->out.output;
    #endif // VALUE_MODE_MATH
}

// (典型三阶传递函数，计数3)--------------------------|------------------------------
struct __LocalTransfer3Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTransfer3 data;                            // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ t_pow2;                                  // (系数)t的平方
    SguanQ t_pow3;                                  // (系数)t的三次方

    SguanQ i[3];                                    // (状态)输入历史
    SguanQ o[3];                                    // (状态)输出历史

    SguanQ data_num[4];                             // (系数)分子系数表
    SguanQ data_den[4];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (典型三阶传递函数，计数3)
static void __local_transfer3_initial(__LocalTransfer3 *transfer){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    transfer->data->data_num[0] = 
        VALUE_F_EIGHT*transfer->params.num3 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->params.t + 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow2 + 
        transfer->params.num0*transfer->data->t_pow3;
    transfer->data->data_num[1] = 
        -VALUE_F_TWENTY_FOUR*transfer->params.num3 - 
        VALUE_F_FOUR*transfer->params.num2*transfer->params.t + 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow2 + 
        VALUE_F_THREE*transfer->params.num0*transfer->data->t_pow3;
    transfer->data->data_num[2] = 
        VALUE_F_TWENTY_FOUR*transfer->params.num3 - 
        VALUE_F_FOUR*transfer->params.num2*transfer->params.t - 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow2 + 
        VALUE_F_THREE*transfer->params.num0*transfer->data->t_pow3;
    transfer->data->data_num[3] = 
        -VALUE_F_EIGHT*transfer->params.num3 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->params.t - 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow2 + 
        transfer->params.num0*transfer->data->t_pow3;
    
    transfer->data->data_den[0] = 
        VALUE_F_EIGHT*transfer->params.den3 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->params.t + 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow2 + 
        transfer->params.den0*transfer->data->t_pow3;
    transfer->data->data_den[1] = 
        -VALUE_F_TWENTY_FOUR*transfer->params.den3 - 
        VALUE_F_FOUR*transfer->params.den2*transfer->params.t + 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow2 + 
        VALUE_F_THREE*transfer->params.den0*transfer->data->t_pow3;
    transfer->data->data_den[2] = 
        VALUE_F_TWENTY_FOUR*transfer->params.den3 - 
        VALUE_F_FOUR*transfer->params.den2*transfer->params.t - 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow2 + 
        VALUE_F_THREE*transfer->params.den0*transfer->data->t_pow3;
    transfer->data->data_den[3] = 
        -VALUE_F_EIGHT*transfer->params.den3 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->params.t - 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow2 + 
        transfer->params.den0*transfer->data->t_pow3;
    #endif // VALUE_MODE_MATH
}

// (典型三阶传递函数，计数3)
static void __local_transfer3_init(__LocalTransfer3 *transfer){
    // 初始化为零
    __LOCAL_ZERO_ALL(transfer);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_transfer3_initial;
    patch_transfer3_init(transfer);
    #else // VALUE_MODE_MATH
    transfer->data->t_pow2 = math_pow(transfer->params.t, 2);
    transfer->data->t_pow3 = math_pow(transfer->params.t, 3);
    __local_transfer3_initial(transfer);
    #endif // VALUE_MODE_MATH
}

// (典型三阶传递函数，计数3)
void transfer_transfer3_loop(__LocalTransfer3 *transfer){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_transfer3_loop(transfer);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (transfer->params.recalculate_total_flag){
        __local_transfer3_initial(transfer);
    }

    // 2.运算传递函数
    transfer->out.output = 
        (transfer->in.input*transfer->data->data_num[0] + 
        transfer->data->i[0]*transfer->data->data_num[1] + 
        transfer->data->i[1]*transfer->data->data_num[2] + 
        transfer->data->i[2]*transfer->data->data_num[3] - 
        transfer->data->o[0]*transfer->data->data_den[1] - 
        transfer->data->o[1]*transfer->data->data_den[2] - 
        transfer->data->o[2]*transfer->data->data_den[3])/transfer->data->data_den[0];

    // 3.更新历史数值
    transfer->data->i[2] = transfer->data->i[1];
    transfer->data->i[1] = transfer->data->i[0];
    transfer->data->i[0] = transfer->in.input;

    transfer->data->o[2] = transfer->data->o[1];
    transfer->data->o[1] = transfer->data->o[0];
    transfer->data->o[0] = transfer->out.output;
    #endif // VALUE_MODE_MATH
}

// (典型四阶传递函数，计数4)--------------------------|------------------------------
struct __LocalTransfer4Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTransfer4 data;                            // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ t_pow2;                                  // (系数)t的平方
    SguanQ t_pow3;                                  // (系数)t的三次方
    SguanQ t_pow4;                                  // (系数)t的四次方

    SguanQ i[4];                                    // (状态)输入历史
    SguanQ o[4];                                    // (状态)输出历史

    SguanQ data_num[5];                             // (系数)分子系数表
    SguanQ data_den[5];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (典型四阶传递函数，计数4)
static void __local_transfer4_initial(__LocalTransfer4 *transfer){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    transfer->data->data_num[0] = 
        VALUE_F_SIXTEEN*transfer->params.num4 + 
        VALUE_F_EIGHT*transfer->params.num3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow2 + 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow3 + 
        transfer->params.num0*transfer->data->t_pow4;
    transfer->data->data_num[1] = 
        -VALUE_F_SIXTY_FOUR*transfer->params.num4 - 
        VALUE_F_SIXTEEN*transfer->params.num3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.num1*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.num0*transfer->data->t_pow4;
    transfer->data->data_num[2] = 
        VALUE_F_NINETY_SIX*transfer->params.num4 - 
        VALUE_F_EIGHT*transfer->params.num2*transfer->data->t_pow2 + 
        VALUE_F_SIX*transfer->params.num0*transfer->data->t_pow4;
    transfer->data->data_num[3] = 
        -VALUE_F_SIXTY_FOUR*transfer->params.num4 + 
        VALUE_F_SIXTEEN*transfer->params.num3*transfer->params.t - 
        VALUE_F_FOUR*transfer->params.num1*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.num0*transfer->data->t_pow4;
    transfer->data->data_num[4] = 
        VALUE_F_SIXTEEN*transfer->params.num4 - 
        VALUE_F_EIGHT*transfer->params.num3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow2 - 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow3 + 
        transfer->params.num0*transfer->data->t_pow4;
    
    transfer->data->data_den[0] = 
        VALUE_F_SIXTEEN*transfer->params.den4 + 
        VALUE_F_EIGHT*transfer->params.den3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow2 + 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow3 + 
        transfer->params.den0*transfer->data->t_pow4;
    transfer->data->data_den[1] = 
        -VALUE_F_SIXTY_FOUR*transfer->params.den4 - 
        VALUE_F_SIXTEEN*transfer->params.den3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.den1*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.den0*transfer->data->t_pow4;
    transfer->data->data_den[2] = 
        VALUE_F_NINETY_SIX*transfer->params.den4 - 
        VALUE_F_EIGHT*transfer->params.den2*transfer->data->t_pow2 + 
        VALUE_F_SIX*transfer->params.den0*transfer->data->t_pow4;
    transfer->data->data_den[3] = 
        -VALUE_F_SIXTY_FOUR*transfer->params.den4 + 
        VALUE_F_SIXTEEN*transfer->params.den3*transfer->params.t - 
        VALUE_F_FOUR*transfer->params.den1*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.den0*transfer->data->t_pow4;
    transfer->data->data_den[4] = 
        VALUE_F_SIXTEEN*transfer->params.den4 - 
        VALUE_F_EIGHT*transfer->params.den3*transfer->params.t + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow2 - 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow3 + 
        transfer->params.den0*transfer->data->t_pow4;
    #endif // VALUE_MODE_MATH
}

// (典型四阶传递函数，计数4)
static void __local_transfer4_init(__LocalTransfer4 *transfer){
    // 初始化为零
    __LOCAL_ZERO_ALL(transfer);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_transfer4_initial;
    patch_transfer4_init(transfer);
    #else // VALUE_MODE_MATH
    transfer->data->t_pow2 = math_pow(transfer->params.t, 2);
    transfer->data->t_pow3 = math_pow(transfer->params.t, 3);
    transfer->data->t_pow4 = math_pow(transfer->params.t, 4);
    __local_transfer4_initial(transfer);
    #endif // VALUE_MODE_MATH
}

// (典型四阶传递函数，计数4)
void transfer_transfer4_loop(__LocalTransfer4 *transfer){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_transfer4_loop(transfer);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (transfer->params.recalculate_total_flag){
        __local_transfer4_initial(transfer);
    }
    
    // 2.运算传递函数
    transfer->out.output = 
        (transfer->in.input*transfer->data->data_num[0] + 
        transfer->data->i[0]*transfer->data->data_num[1] + 
        transfer->data->i[1]*transfer->data->data_num[2] + 
        transfer->data->i[2]*transfer->data->data_num[3] + 
        transfer->data->i[3]*transfer->data->data_num[4] - 
        transfer->data->o[0]*transfer->data->data_den[1] - 
        transfer->data->o[1]*transfer->data->data_den[2] - 
        transfer->data->o[2]*transfer->data->data_den[3] - 
        transfer->data->o[3]*transfer->data->data_den[4])/transfer->data->data_den[0];

    // 3.更新历史数值
    transfer->data->i[3] = transfer->data->i[2];
    transfer->data->i[2] = transfer->data->i[1];
    transfer->data->i[1] = transfer->data->i[0];
    transfer->data->i[0] = transfer->in.input;

    transfer->data->o[3] = transfer->data->o[2];
    transfer->data->o[2] = transfer->data->o[1];
    transfer->data->o[1] = transfer->data->o[0];
    transfer->data->o[0] = transfer->out.output;
    #endif // VALUE_MODE_MATH
}

// (典型五阶传递函数，计数5)--------------------------|------------------------------
struct __LocalTransfer5Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTransfer5 data;                            // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ t_pow2;                                  // (系数)t的平方
    SguanQ t_pow3;                                  // (系数)t的三次方
    SguanQ t_pow4;                                  // (系数)t的四次方
    SguanQ t_pow5;                                  // (系数)t的五次方

    SguanQ i[5];                                    // (状态)输入历史
    SguanQ o[5];                                    // (状态)输出历史

    SguanQ data_num[6];                             // (系数)分子系数表
    SguanQ data_den[6];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (典型五阶传递函数，计数5)
static void __local_transfer5_initial(__LocalTransfer5 *transfer){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    transfer->data->data_num[0] = 
        VALUE_F_THIRTY_TWO*transfer->params.num5 + 
        VALUE_F_SIXTEEN*transfer->params.num4*transfer->params.t + 
        VALUE_F_EIGHT*transfer->params.num3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow3 + 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow4 + 
        transfer->params.num0*transfer->data->t_pow5;
    transfer->data->data_num[1] = 
        -VALUE_F_1H_SIXTY*transfer->params.num5 - 
        VALUE_F_FORTY_EIGHT*transfer->params.num4*transfer->params.t - 
        VALUE_F_EIGHT*transfer->params.num3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow3 + 
        VALUE_F_SIX*transfer->params.num1*transfer->data->t_pow4 + 
        VALUE_F_FIVE*transfer->params.num0*transfer->data->t_pow5;
    transfer->data->data_num[2] = 
        VALUE_F_3H_TWENTY*transfer->params.num5 + 
        VALUE_F_THIRTY_TWO*transfer->params.num4*transfer->params.t - 
        VALUE_F_SIXTEEN*transfer->params.num3*transfer->data->t_pow2 - 
        VALUE_F_EIGHT*transfer->params.num2*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.num1*transfer->data->t_pow4 + 
        VALUE_F_TEN*transfer->params.num0*transfer->data->t_pow5;
    transfer->data->data_num[3] = 
        -VALUE_F_3H_TWENTY*transfer->params.num5 + 
        VALUE_F_THIRTY_TWO*transfer->params.num4*transfer->params.t + 
        VALUE_F_SIXTEEN*transfer->params.num3*transfer->data->t_pow2 - 
        VALUE_F_EIGHT*transfer->params.num2*transfer->data->t_pow3 - 
        VALUE_F_FOUR*transfer->params.num1*transfer->data->t_pow4 + 
        VALUE_F_TEN*transfer->params.num0*transfer->data->t_pow5;
    transfer->data->data_num[4] = 
        VALUE_F_1H_SIXTY*transfer->params.num5 - 
        VALUE_F_FORTY_EIGHT*transfer->params.num4*transfer->params.t + 
        VALUE_F_EIGHT*transfer->params.num3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow3 - 
        VALUE_F_SIX*transfer->params.num1*transfer->data->t_pow4 + 
        VALUE_F_FIVE*transfer->params.num0*transfer->data->t_pow5;
    transfer->data->data_num[5] = 
        -VALUE_F_THIRTY_TWO*transfer->params.num5 + 
        VALUE_F_SIXTEEN*transfer->params.num4*transfer->params.t - 
        VALUE_F_EIGHT*transfer->params.num3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.num2*transfer->data->t_pow3 - 
        VALUE_F_TWO*transfer->params.num1*transfer->data->t_pow4 + 
        transfer->params.num0*transfer->data->t_pow5;
    
    transfer->data->data_den[0] = 
        VALUE_F_THIRTY_TWO*transfer->params.den5 + 
        VALUE_F_SIXTEEN*transfer->params.den4*transfer->params.t + 
        VALUE_F_EIGHT*transfer->params.den3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow3 + 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow4 + 
        transfer->params.den0*transfer->data->t_pow5;
    transfer->data->data_den[1] = 
        -VALUE_F_1H_SIXTY*transfer->params.den5 - 
        VALUE_F_FORTY_EIGHT*transfer->params.den4*transfer->params.t - 
        VALUE_F_EIGHT*transfer->params.den3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow3 + 
        VALUE_F_SIX*transfer->params.den1*transfer->data->t_pow4 + 
        VALUE_F_FIVE*transfer->params.den0*transfer->data->t_pow5;
    transfer->data->data_den[2] = 
        VALUE_F_3H_TWENTY*transfer->params.den5 + 
        VALUE_F_THIRTY_TWO*transfer->params.den4*transfer->params.t - 
        VALUE_F_SIXTEEN*transfer->params.den3*transfer->data->t_pow2 - 
        VALUE_F_EIGHT*transfer->params.den2*transfer->data->t_pow3 + 
        VALUE_F_FOUR*transfer->params.den1*transfer->data->t_pow4 + 
        VALUE_F_TEN*transfer->params.den0*transfer->data->t_pow5;
    transfer->data->data_den[3] = 
        -VALUE_F_3H_TWENTY*transfer->params.den5 + 
        VALUE_F_THIRTY_TWO*transfer->params.den4*transfer->params.t + 
        VALUE_F_SIXTEEN*transfer->params.den3*transfer->data->t_pow2 - 
        VALUE_F_EIGHT*transfer->params.den2*transfer->data->t_pow3 - 
        VALUE_F_FOUR*transfer->params.den1*transfer->data->t_pow4 + 
        VALUE_F_TEN*transfer->params.den0*transfer->data->t_pow5;
    transfer->data->data_den[4] = 
        VALUE_F_1H_SIXTY*transfer->params.den5 - 
        VALUE_F_FORTY_EIGHT*transfer->params.den4*transfer->params.t + 
        VALUE_F_EIGHT*transfer->params.den3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow3 - 
        VALUE_F_SIX*transfer->params.den1*transfer->data->t_pow4 + 
        VALUE_F_FIVE*transfer->params.den0*transfer->data->t_pow5;
    transfer->data->data_den[5] = 
        -VALUE_F_THIRTY_TWO*transfer->params.den5 + 
        VALUE_F_SIXTEEN*transfer->params.den4*transfer->params.t - 
        VALUE_F_EIGHT*transfer->params.den3*transfer->data->t_pow2 + 
        VALUE_F_FOUR*transfer->params.den2*transfer->data->t_pow3 - 
        VALUE_F_TWO*transfer->params.den1*transfer->data->t_pow4 + 
        transfer->params.den0*transfer->data->t_pow5;
    #endif // VALUE_MODE_MATH
}

// (典型五阶传递函数，计数5)
static void __local_transfer5_init(__LocalTransfer5 *transfer){
    // 初始化为零
    __LOCAL_ZERO_ALL(transfer);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_transfer5_initial;
    patch_transfer5_init(transfer);
    #else // VALUE_MODE_MATH
    transfer->data->t_pow2 = math_pow(transfer->params.t, 2);
    transfer->data->t_pow3 = math_pow(transfer->params.t, 3);
    transfer->data->t_pow4 = math_pow(transfer->params.t, 4);
    transfer->data->t_pow5 = math_pow(transfer->params.t, 5);
    __local_transfer5_initial(transfer);
    #endif // VALUE_MODE_MATH
}

// (典型五阶传递函数，计数5)
void transfer_transfer5_loop(__LocalTransfer5 *transfer){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_transfer5_loop(transfer);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (transfer->params.recalculate_total_flag){
        __local_transfer5_initial(transfer);
    }
    
    // 2.运算传递函数
    transfer->out.output = 
        (transfer->in.input*transfer->data->data_num[0] + 
        transfer->data->i[0]*transfer->data->data_num[1] + 
        transfer->data->i[1]*transfer->data->data_num[2] + 
        transfer->data->i[2]*transfer->data->data_num[3] + 
        transfer->data->i[3]*transfer->data->data_num[4] + 
        transfer->data->i[4]*transfer->data->data_num[5] - 
        transfer->data->o[0]*transfer->data->data_den[1] - 
        transfer->data->o[1]*transfer->data->data_den[2] - 
        transfer->data->o[2]*transfer->data->data_den[3] - 
        transfer->data->o[3]*transfer->data->data_den[4] - 
        transfer->data->o[4]*transfer->data->data_den[5])/transfer->data->data_den[0];

    // 3.更新历史数值
    transfer->data->i[4] = transfer->data->i[3];
    transfer->data->i[3] = transfer->data->i[2];
    transfer->data->i[2] = transfer->data->i[1];
    transfer->data->i[1] = transfer->data->i[0];
    transfer->data->i[0] = transfer->in.input;

    transfer->data->o[4] = transfer->data->o[3];
    transfer->data->o[3] = transfer->data->o[2];
    transfer->data->o[2] = transfer->data->o[1];
    transfer->data->o[1] = transfer->data->o[0];
    transfer->data->o[0] = transfer->out.output;
    #endif // VALUE_MODE_MATH
}

// (积分器，计数6)-----------------------------------|------------------------------
struct __LocalIntegratorData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchIntegrator data;                           // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i;                                       // (状态)历史输入
    SguanQ data_num;                                // (系数)分子系数
    #endif // VALUE_MODE_MATH
};

// (积分器，计数6)
static void __local_integrator_init(__LocalIntegrator *integrator){
    // 初始化为零
    __LOCAL_ZERO_ALL(integrator);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_integrator_init(integrator);
    #else // VALUE_MODE_MATH
    integrator->data->data_num = integrator->params.t/VALUE_F_TWO;
    #endif // VALUE_MODE_MATH
}

// (积分器，计数6)
void transfer_integrator_loop(__LocalIntegrator *integrator){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_integrator_loop(integrator);
    #else // VALUE_MODE_MATH
    // 1.运算传递函数
    integrator->out.output += 
        (integrator->in.input + integrator->data->i)*integrator->data->data_num;

    // 2.更新历史数值
    integrator->data->i = integrator->in.input;
    #endif // VALUE_MODE_MATH
}

// (微分器，计数7)-----------------------------------|------------------------------
struct __LocalDerivativeData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchDerivative data;                           // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i;                                       // (状态)历史输入
    SguanQ o;                                       // (状态)历史输出

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[2];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (微分器，计数7)
static void __local_derivative_initial(__LocalDerivative *derivative){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    derivative->data->data_num[0] = VALUE_F_TWO*derivative->params.wc;
    derivative->data->data_num[1] = -VALUE_F_TWO*derivative->params.wc;

    derivative->data->data_den[0] = 
        VALUE_F_TWO + 
        derivative->params.t*derivative->params.wc;
    derivative->data->data_den[1] = 
        -VALUE_F_TWO + 
        derivative->params.t*derivative->params.wc;
    #endif // VALUE_MODE_MATH
}

// (微分器，计数7)
static void __local_derivative_init(__LocalDerivative *derivative){
    // 初始化为零
    __LOCAL_ZERO_ALL(derivative);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_derivative_initial;
    patch_derivative_init(derivative);
    #else // VALUE_MODE_MATH
    __local_derivative_initial(derivative);
    #endif // VALUE_MODE_MATH
}

// (微分器，计数7)
void transfer_derivative_loop(__LocalDerivative *derivative){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_derivative_loop(derivative);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (derivative->params.recalculate_total_flag){
        __local_derivative_initial(derivative);
    }

    // 2.运算传递函数
    derivative->out.output = 
        (derivative->in.input*derivative->data->data_num[0] + 
        derivative->data->i*derivative->data->data_num[1] - 
        derivative->data->o*derivative->data->data_den[1])/derivative->data->data_den[0];

    // 3.更新历史数值
    derivative->data->i = derivative->in.input;
    derivative->data->o = derivative->out.output;
    #endif // VALUE_MODE_MATH
}

// (霍尔编码器，计数8)-------------------------------|-------------------------------
struct __LocalHallData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchHall data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ hall_a;                                  // (状态)霍尔A滤波值
    SguanQ hall_b;                                  // (状态)霍尔B滤波值
    SguanQ hall_c;                                  // (状态)霍尔C滤波值

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
    #endif // VALUE_MODE_MATH
};

// (霍尔编码器，计数8)
static void __local_hall_init(__LocalHall *hall){
    // 初始化为零
    __LOCAL_ZERO_ALL(hall);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_hall_init(hall);
    #else // VALUE_MODE_MATH
    hall->data->gain = VALUE_F_ONE;
    hall->data->complement_gain = 0;
    #endif // VALUE_MODE_MATH
}

// (霍尔编码器，计数8)
void transfer_hall_loop(__LocalHall *hall){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_hall_loop(hall);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (hall->params.recalculate_total_flag){
        hall->data->gain = hall->params.t*hall->params.wc;
        if (hall->data->gain >= VALUE_F_HALF){
            hall->data->gain = VALUE_F_HALF;
        }
        
        hall->data->complement_gain = VALUE_F_ONE - hall->data->gain;
    }

    // 2.创建函数局部变量
    static uint8_t v[6] = {5, 3, 4, 1, 0, 2};
    uint8_t signal_a=0, signal_b=0, signal_c=0 ,sector=0;

    // 3.低通滤波及信号边界判断(防抖动)
    hall->data->hall_a = hall->data->gain*((SguanF)hall->in.gpio_a) + 
                    hall->data->complement_gain*hall->data->hall_a;
    hall->data->hall_b = hall->data->gain*((SguanF)hall->in.gpio_b) + 
                    hall->data->complement_gain*hall->data->hall_b;
    hall->data->hall_c = hall->data->gain*((SguanF)hall->in.gpio_c) + 
                    hall->data->complement_gain*hall->data->hall_c;
    
    if (hall->data->hall_a >= hall->params.hall_high)   signal_a = 1;
    else if(hall->data->hall_a <= hall->params.hall_low)signal_a = 0;
    if (hall->data->hall_b >= hall->params.hall_high)   signal_b = 1;
    else if(hall->data->hall_b <= hall->params.hall_low)signal_b = 0;
    if (hall->data->hall_c >= hall->params.hall_high)   signal_c = 1;
    else if(hall->data->hall_c <= hall->params.hall_low)signal_c = 0;

    // 4.霍尔数据处理并输出角度值
    //    sector=1~6(001~110) 合法：查表输出扇区 0~5；
    //    sector=0(000)/7(111) 非法：不更新 out.sector，保持上一时刻的扇区值
    //    （out.sector 在 __local_hall_init 里清零，初始默认扇区 0）
    sector = (signal_a << 2) | (signal_b << 1) | (signal_c);
    if ((sector >= 1) && (sector <= 6)){
        hall->out.sector = v[sector - 1];
    }
    #endif // VALUE_MODE_MATH
}

// (一阶线性自抗扰控制，计数9)------------------------|------------------------------
struct __LocalLadrc1Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchLadrc1 data;                               // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ z1;                                      // (状态)输出估计
    SguanQ z2;                                      // (状态)总扰动估计
    SguanQ u_last;                                  // (状态)上一拍实际输出

    SguanQ inv_b0;                                  // (系数)b0的倒数

    SguanQ data_phi[2][2];                          // (系数)状态转移矩阵
    SguanQ data_gu[2];                              // (系数)输入增益
    SguanQ data_gy[2];                              // (系数)反馈增益
    #endif // VALUE_MODE_MATH
};

// (一阶线性自抗扰控制，计数9)
static void __local_ladrc1_initial(__LocalLadrc1 *ladrc){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ beta1 = VALUE_F_TWO*ladrc->params.wo;
    SguanQ beta2 = ladrc->params.wo*ladrc->params.wo;
    SguanQ h = ladrc->params.t;
    SguanQ b0 = ladrc->params.b0;
    SguanQ a = VALUE_F_HALF*h*beta1;
    SguanQ c = h*h*beta2/VALUE_F_FOUR;
    SguanQ det = VALUE_F_ONE + a + c;
    SguanQ b0_abs = (b0 >= 0) ? b0 : -b0;

    ladrc->data->data_phi[0][0] = (VALUE_F_ONE - a - c)/det;
    ladrc->data->data_phi[0][1] = h/det;
    ladrc->data->data_phi[1][0] = -h*beta2/det;
    ladrc->data->data_phi[1][1] = (VALUE_F_ONE + a - c)/det;

    ladrc->data->data_gu[0] = h*b0/det;
    ladrc->data->data_gu[1] = -(h*h*b0*beta2)/(VALUE_F_TWO*det);
    ladrc->data->data_gy[0] = 
        h*(beta1 + VALUE_F_HALF*h*beta2)/det;
    ladrc->data->data_gy[1] = 
        h*((VALUE_F_ONE + a)*beta2 - 
        VALUE_F_HALF*h*beta2*beta1)/det;
    ladrc->data->inv_b0 = (b0_abs > ((SguanQ)1e-12))?(VALUE_F_ONE/b0):0;
    #endif // VALUE_MODE_MATH
}

// (一阶线性自抗扰控制，计数9)
static void __local_ladrc1_init(__LocalLadrc1 *ladrc){
    // 初始化为零
    __LOCAL_ZERO_ALL(ladrc);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_ladrc1_initial;
    patch_ladrc1_init(ladrc);
    #else // VALUE_MODE_MATH
    __local_ladrc1_initial(ladrc);
    #endif // VALUE_MODE_MATH
}

// (一阶线性自抗扰控制，计数9)
void transfer_ladrc1_loop(__LocalLadrc1 *ladrc){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_ladrc1_loop(ladrc);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (ladrc->params.recalculate_total_flag){
        __local_ladrc1_initial(ladrc);
    }

    // 2.创建函数局部变量
    SguanQ z1_next;
    SguanQ z2_next;
    SguanQ output;

    // 3.观测器状态更新并抗饱和
    z1_next = ladrc->data->data_phi[0][0]*ladrc->data->z1 + 
              ladrc->data->data_phi[0][1]*ladrc->data->z2 + 
              ladrc->data->data_gu[0]*ladrc->data->u_last + 
              ladrc->data->data_gy[0]*ladrc->in.fbk;
    z2_next = ladrc->data->data_phi[1][0]*ladrc->data->z1 + 
              ladrc->data->data_phi[1][1]*ladrc->data->z2 + 
              ladrc->data->data_gu[1]*ladrc->data->u_last + 
              ladrc->data->data_gy[1]*ladrc->in.fbk;

    // 4.控制律u=(wc*(ref-z1)-z2)/b0及输出限幅
    output = 
        (ladrc->params.wc*(ladrc->in.ref-z1_next) - z2_next)*
        ladrc->data->inv_b0;
    if (output > ladrc->params.out_max) output = ladrc->params.out_max;
    if (output < ladrc->params.out_min) output = ladrc->params.out_min;

    // 5.更新历史数值
    ladrc->data->z1 = z1_next;
    ladrc->data->z2 = z2_next;
    ladrc->data->u_last = output;
    ladrc->out.output = output;
    #endif // VALUE_MODE_MATH
}

// (二阶线性自抗扰控制，计数10)-----------------------|------------------------------
struct __LocalLadrc2Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchLadrc2 data;                               // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ z1;                                      // (状态)输出估计
    SguanQ z2;                                      // (状态)输出导数估计
    SguanQ z3;                                      // (状态)总扰动估计
    SguanQ u_last;                                  // (状态)上一拍实际输出

    SguanQ wc_pow2;                                 // (系数)wc的平方
    SguanQ inv_b0;                                  // (系数)b0的倒数

    SguanQ data_phi[3][3];                          // (系数)状态转移矩阵
    SguanQ data_gu[3];                              // (系数)输入增益
    SguanQ data_gy[3];                              // (系数)反馈增益
    #endif // VALUE_MODE_MATH
};

// (二阶线性自抗扰控制，计数10)
static void __local_ladrc2_initial(__LocalLadrc2 *ladrc){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ beta1 = VALUE_F_THREE*ladrc->params.wo;
    SguanQ beta2 = VALUE_F_THREE*ladrc->params.wo*ladrc->params.wo;
    SguanQ beta3 = ladrc->params.wo*ladrc->params.wo*ladrc->params.wo;
    SguanQ h = ladrc->params.t;
    SguanQ b0 = ladrc->params.b0;
    SguanQ b0_abs = (b0 >= 0) ? b0 : -b0;

    const SguanQ mat_m[3][3] = {
        {VALUE_F_ONE+VALUE_F_HALF*h*beta1, -VALUE_F_HALF*h, 0},
        {VALUE_F_HALF*h*beta2, VALUE_F_ONE, -VALUE_F_HALF*h},
        {VALUE_F_HALF*h*beta3, 0, VALUE_F_ONE}
    };
    SguanQ mat_n[3][3] = {
        {VALUE_F_ONE-VALUE_F_HALF*h*beta1, VALUE_F_HALF*h,  0},
        {-VALUE_F_HALF*h*beta2, VALUE_F_ONE, VALUE_F_HALF*h},
        {-VALUE_F_HALF*h*beta3, 0, VALUE_F_ONE}
    };
    SguanQ mat_inv[3][3];
    SguanQ vec_u[3];
    SguanQ vec_y[3];
    math_matrix3_inv(mat_m, mat_inv);

    ladrc->data->data_phi[0][0] = 
        mat_inv[0][0]*mat_n[0][0] + mat_inv[0][1]*mat_n[1][0] + mat_inv[0][2]*mat_n[2][0];
    ladrc->data->data_phi[0][1] = 
        mat_inv[0][0]*mat_n[0][1] + mat_inv[0][1]*mat_n[1][1] + mat_inv[0][2]*mat_n[2][1];
    ladrc->data->data_phi[0][2] = 
        mat_inv[0][0]*mat_n[0][2] + mat_inv[0][1]*mat_n[1][2] + mat_inv[0][2]*mat_n[2][2];
    ladrc->data->data_phi[1][0] = 
        mat_inv[1][0]*mat_n[0][0] + mat_inv[1][1]*mat_n[1][0] + mat_inv[1][2]*mat_n[2][0];
    ladrc->data->data_phi[1][1] = 
        mat_inv[1][0]*mat_n[0][1] + mat_inv[1][1]*mat_n[1][1] + mat_inv[1][2]*mat_n[2][1];
    ladrc->data->data_phi[1][2] = 
        mat_inv[1][0]*mat_n[0][2] + mat_inv[1][1]*mat_n[1][2] + mat_inv[1][2]*mat_n[2][2];
    ladrc->data->data_phi[2][0] = 
        mat_inv[2][0]*mat_n[0][0] + mat_inv[2][1]*mat_n[1][0] + mat_inv[2][2]*mat_n[2][0];
    ladrc->data->data_phi[2][1] = 
        mat_inv[2][0]*mat_n[0][1] + mat_inv[2][1]*mat_n[1][1] + mat_inv[2][2]*mat_n[2][1];
    ladrc->data->data_phi[2][2] = 
        mat_inv[2][0]*mat_n[0][2] + mat_inv[2][1]*mat_n[1][2] + mat_inv[2][2]*mat_n[2][2];

    vec_u[0] = 0;
    vec_u[1] = h*b0;
    vec_u[2] = 0;
    ladrc->data->data_gu[0] = mat_inv[0][1]*vec_u[1];
    ladrc->data->data_gu[1] = mat_inv[1][1]*vec_u[1];
    ladrc->data->data_gu[2] = mat_inv[2][1]*vec_u[1];

    vec_y[0] = h*beta1;
    vec_y[1] = h*beta2;
    vec_y[2] = h*beta3;
    ladrc->data->data_gy[0] = 
        mat_inv[0][0]*vec_y[0] + mat_inv[0][1]*vec_y[1] + mat_inv[0][2]*vec_y[2];
    ladrc->data->data_gy[1] = 
        mat_inv[1][0]*vec_y[0] + mat_inv[1][1]*vec_y[1] + mat_inv[1][2]*vec_y[2];
    ladrc->data->data_gy[2] = 
        mat_inv[2][0]*vec_y[0] + mat_inv[2][1]*vec_y[1] + mat_inv[2][2]*vec_y[2];

    ladrc->data->wc_pow2 = ladrc->params.wc*ladrc->params.wc;
    ladrc->data->inv_b0  = (b0_abs > ((SguanQ)1e-12)) ? (VALUE_F_ONE/b0) : 0;
    #endif // VALUE_MODE_MATH
}

// (二阶线性自抗扰控制，计数10)
static void __local_ladrc2_init(__LocalLadrc2 *ladrc){
    // 初始化为零
    __LOCAL_ZERO_ALL(ladrc);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_ladrc2_initial;
    patch_ladrc2_init(ladrc);
    #else // VALUE_MODE_MATH
    __local_ladrc2_initial(ladrc);
    #endif // VALUE_MODE_MATH
}

// (二阶线性自抗扰控制，计数10)
void transfer_ladrc2_loop(__LocalLadrc2 *ladrc){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_ladrc2_loop(ladrc);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (ladrc->params.recalculate_total_flag){
        __local_ladrc2_initial(ladrc);
    }

    // 2.创建函数局部变量
    SguanQ z1_next;
    SguanQ z2_next;
    SguanQ z3_next;
    SguanQ output;

    // 3.观测器状态更新(输入用上一拍实际输出，实现抗饱和)
    z1_next = ladrc->data->data_phi[0][0]*ladrc->data->z1 + 
              ladrc->data->data_phi[0][1]*ladrc->data->z2 + 
              ladrc->data->data_phi[0][2]*ladrc->data->z3 + 
              ladrc->data->data_gu[0]*ladrc->data->u_last + 
              ladrc->data->data_gy[0]*ladrc->in.fbk;
    z2_next = ladrc->data->data_phi[1][0]*ladrc->data->z1 + 
              ladrc->data->data_phi[1][1]*ladrc->data->z2 + 
              ladrc->data->data_phi[1][2]*ladrc->data->z3 + 
              ladrc->data->data_gu[1]*ladrc->data->u_last + 
              ladrc->data->data_gy[1]*ladrc->in.fbk;
    z3_next = ladrc->data->data_phi[2][0]*ladrc->data->z1 + 
              ladrc->data->data_phi[2][1]*ladrc->data->z2 + 
              ladrc->data->data_phi[2][2]*ladrc->data->z3 + 
              ladrc->data->data_gu[2]*ladrc->data->u_last + 
              ladrc->data->data_gy[2]*ladrc->in.fbk;

    // 4.控制律u=(wc^2*(ref-z1)-2*wc*z2-z3)/b0及输出限幅
    output = (ladrc->data->wc_pow2*(ladrc->in.ref - z1_next) - 
        VALUE_F_TWO*ladrc->params.wc*z2_next - z3_next)*ladrc->data->inv_b0;
    if (output > ladrc->params.out_max) output = ladrc->params.out_max;
    if (output < ladrc->params.out_min) output = ladrc->params.out_min;

    // 5.更新历史数值
    ladrc->data->z1 = z1_next;
    ladrc->data->z2 = z2_next;
    ladrc->data->z3 = z3_next;
    ladrc->data->u_last = output;
    ladrc->out.output = output;
    #endif // VALUE_MODE_MATH
}

// (传统指数型趋近率的滑模控制，计数11)----------------|------------------------------
struct __LocalSmcData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchSmc data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ d_i;                                     // (状态)上拍误差

    uint8_t integralfrozen_flag;                    // (状态)积分冻结标志
    #endif // VALUE_MODE_MATH
};

// (传统指数型趋近率的滑模控制，计数11)
static void __local_smc_init(__LocalSmc *smc){
    // 初始化为零
    __LOCAL_ZERO_ALL(smc);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_smc_init(smc);
    #else // VALUE_MODE_MATH
    smc->data->d_i = 0;
    smc->data->integralfrozen_flag = 0;
    #endif // VALUE_MODE_MATH
}

// (传统指数型趋近率的滑模控制，计数11)
void transfer_smc_loop(__LocalSmc *smc){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_smc_loop(smc);
    #else // VALUE_MODE_MATH
    // 1.计算误差和滑模微分
    SguanQ error_value,d_value,value,i_in;
    error_value = smc->in.ref - smc->in.fbk;
    d_value = (error_value - smc->data->d_i)/smc->params.t;
    value = smc->params.c*error_value + d_value;

    // 2.计算滑模积分输入量
    i_in = (math_sign(value, VALUE_F_ONE)*smc->params.miu + 
        smc->params.q*value + 
        smc->params.c*d_value)*
        smc->params.gain;

    // 3.积分限幅
    if (smc->data->integralfrozen_flag){
        // 如果积分已冻结，保持上次的积分值
        
        // 检查是否可以解除冻结
        // 情况1：误差反向（误差符号与积分输出符号相反）
        // 情况2：积分值回到限幅范围内
        if ((i_in*smc->out.output < 0) ||
            ((smc->out.output < smc->params.int_max) && 
            (smc->out.output > smc->params.int_min))){
            smc->data->integralfrozen_flag = 0;
        }
    } else{
        // 正常计算积分
        smc->out.output += i_in*smc->params.t;
        
        // 检查是否达到限幅，达到则冻结积分
        if (smc->out.output > smc->params.int_max){
            smc->out.output = smc->params.int_max;
            smc->data->integralfrozen_flag = 1;
        }
        else if (smc->out.output < smc->params.int_min){
            smc->out.output = smc->params.int_min;
            smc->data->integralfrozen_flag = 1;
        }
    }

    // 4.更新历史输入输出值
    smc->data->d_i = error_value;
    #endif // VALUE_MODE_MATH
}

// (增量式电流预测控制，计数12)-----------------------|------------------------------
struct __LocalDpccData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchDpcc data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ id_last;                                 // (状态)上一拍d轴电流
    SguanQ iq_last;                                 // (状态)上一拍q轴电流

    SguanQ ud_last;                                 // (状态)上一拍d轴电压
    SguanQ uq_last;                                 // (状态)上一拍q轴电压
    #endif // VALUE_MODE_MATH
};

// (增量式电流预测控制，计数12)
static void __local_dpcc_init(__LocalDpcc *dpcc){
    // 初始化为零
    __LOCAL_ZERO_ALL(dpcc);

    // 载入初值
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_dpcc_init(dpcc);
    #else // VALUE_MODE_MATH
    dpcc->data->id_last = 0;
    dpcc->data->iq_last = 0;
    dpcc->data->ud_last = 0;
    dpcc->data->uq_last = 0;
    #endif // VALUE_MODE_MATH
}

// (增量式电流预测控制，计数12)
void transfer_dpcc_loop(__LocalDpcc *dpcc){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_dpcc_loop(dpcc);
    #else // VALUE_MODE_MATH
    SguanQ did, diq;
    SguanQ ed, eq;
    SguanQ dud, duq;
    SguanQ ud, uq;

    // 1.电流增量
    did = dpcc->in.id_fbk - dpcc->data->id_last;
    diq = dpcc->in.iq_fbk - dpcc->data->iq_last;

    // 2.增量误差：e = (i* - i) - Δi  = i* - 2i(k) + i(k-1)
    ed = (dpcc->in.id_ref - dpcc->in.id_fbk) - did;
    eq = (dpcc->in.iq_ref - dpcc->in.iq_fbk) - diq;

    // 3.增量电压（含电阻项与旋转耦合项）
    dud = (dpcc->params.ld/dpcc->params.t)*ed + 
        dpcc->params.rs*did - 
        dpcc->in.we*dpcc->params.lq*diq;
    duq = (dpcc->params.lq/dpcc->params.t)*eq + 
        dpcc->params.rs*diq + 
        dpcc->in.we*dpcc->params.ld*did;

    // 4.电压累加与限幅
    ud = math_limit(
        dpcc->data->ud_last + dud, 
        dpcc->params.out_max, 
        dpcc->params.out_min);
    uq = math_limit(dpcc->data->uq_last + duq, 
        dpcc->params.out_max, 
        dpcc->params.out_min);

    // 5.更新历史值
    dpcc->data->id_last = dpcc->in.id_fbk;
    dpcc->data->iq_last = dpcc->in.iq_fbk;
    dpcc->data->ud_last = ud;
    dpcc->data->uq_last = uq;

    // 6.输出
    dpcc->out.ud = ud;
    dpcc->out.uq = uq;
    #endif // VALUE_MODE_MATH
}

// (比例积分谐振调节器，计数13)-----------------------|------------------------------
struct __LocalPirData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchPir data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ r_part;                                  // (状态)谐振项

    SguanQ i[3];                                    // (状态)输入历史
    SguanQ r[2];                                    // (状态)输出历史
    
    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表

    uint8_t integralfrozen_flag;                    // (状态)积分冻结标志
    #endif // VALUE_MODE_MATH
};

// (比例积分谐振调节器，计数13)
static void __local_pir_initial(__LocalPir *pir){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twr = pir->params.t*pir->params.wr;
    SguanQ two_pow2 = pir->params.t*pir->params.wo*pir->params.t*pir->params.wo;

    pir->data->data_num[0] = VALUE_F_FOUR*twr;
    pir->data->data_num[1] = -VALUE_F_FOUR*twr;

    pir->data->data_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*twr + two_pow2;
    pir->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    pir->data->data_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*twr + two_pow2;
    #endif // VALUE_MODE_MATH
}

// (比例积分谐振调节器，计数13)
static void __local_pir_init(__LocalPir *pir){
    // 初始化为零
    __LOCAL_ZERO_ALL(pir);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_pir_initial;
    patch_pir_init(pir);
    #else // VALUE_MODE_MATH
    __local_pir_initial(pir);
    #endif // VALUE_MODE_MATH
}

// (比例积分谐振调节器，计数13)
void transfer_pir_loop(__LocalPir *pir){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_pir_loop(pir);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (pir->params.recalculate_total_flag){
        __local_pir_initial(pir);
    }

    // 2.计算比例、积分、微分项
    pir->data->i[0] = pir->in.ref - pir->in.fbk;
    if (pir->params.ki){
        // 判断是否需要冻结积分
        if (pir->data->integralfrozen_flag){
            // 如果积分已冻结，保持上次的积分值
            
            // 检查是否可以解除冻结
            // 情况1：误差反向（误差符号与积分输出符号相反）
            // 情况2：积分值回到限幅范围内
            if ((pir->data->i[0]*pir->out.i_part < 0) ||
                ((pir->out.i_part < pir->params.int_max) && 
                (pir->out.i_part > pir->params.int_min))){
                pir->data->integralfrozen_flag = 0;
            }
        } else{
            // 正常计算积分
            pir->out.i_part += 
                pir->params.ki*pir->params.t*pir->data->i[0];
            
            // 检查是否达到限幅，达到则冻结积分
            if (pir->out.i_part > pir->params.int_max){
                pir->out.i_part = pir->params.int_max;
                pir->data->integralfrozen_flag = 1;
            }
            else if (pir->out.i_part < pir->params.int_min){
                pir->out.i_part = pir->params.int_min;
                pir->data->integralfrozen_flag = 1;
            }
        }
    }
    if (pir->params.kr){
        // 谐振环节计算
        pir->data->r_part = 
            (pir->data->i[0]*pir->data->data_num[0] + 
            pir->data->i[2]*pir->data->data_num[1] - 
            pir->data->r[0]*pir->data->data_den[1] - 
            pir->data->r[1]*pir->data->data_den[2])/pir->data->data_den[0];

        // 更新谐振历史数值
        pir->data->i[2] = pir->data->i[1];
        pir->data->i[1] = pir->data->i[0];
        pir->data->r[1] = pir->data->r[0];
        pir->data->r[0] = pir->data->r_part;
    }

    // 3.运算控制器输出量并输出限幅
    pir->out.output = 
        pir->data->i[0]*pir->params.kp + 
        pir->out.i_part +
        pir->params.kr*pir->data->r_part;
    pir->out.output = math_limit(pir->out.output, 
        pir->params.out_max, 
        pir->params.out_min);
    #endif // VALUE_MODE_MATH
}

// (传统闭环控制器，计数14)---------------------------|------------------------------
struct __LocalPidData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchPid data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ input;                                   // (输入)输入值
    SguanQ d_part;                                  // (状态)微分项

    SguanQ num;                                     // (系数)分子系数
    SguanQ den;                                     // (系数)分母系数

    uint8_t integralfrozen_flag;                    // (状态)积分冻结标志
    #endif // VALUE_MODE_MATH
};

// (传统闭环控制器，计数14)
static void __local_pid_initial(__LocalPid *pid){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ wc_max = VALUE_F_ONE / pid->params.t;
    if (pid->params.wc >= wc_max){
        pid->params.wc = wc_max;
    }

    SguanQ temp1 = pid->params.kd*pid->params.wc;
    SguanQ temp2 = pid->params.t*pid->params.wc;
    SguanQ den = -VALUE_F_TWO+temp2;
    pid->data->num = (VALUE_F_FOUR*temp1)/den;
    pid->data->den = (VALUE_F_TWO+temp2)/den;
    #endif // VALUE_MODE_MATH
}

// (传统闭环控制器，计数14)
static void __local_pid_init(__LocalPid *pid){
    // 初始化为零
    __LOCAL_ZERO_ALL(pid);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_pid_initial;
    patch_pid_init(pid);
    #else // VALUE_MODE_MATH
    __local_pid_initial(pid);
    #endif // VALUE_MODE_MATH
}

// (传统闭环控制器，计数14)
void transfer_pid_loop(__LocalPid *pid){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_pid_loop(pid);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (pid->params.recalculate_total_flag){
        __local_pid_initial(pid);
    }

    // 2.计算比例、积分、微分项
    pid->data->input = pid->in.ref - pid->in.fbk;
    if (pid->params.ki){
        // 判断是否需要冻结积分
        if (pid->data->integralfrozen_flag){
            // 如果积分已冻结，保持上次的积分值
            
            // 检查是否可以解除冻结
            // 情况1：误差反向（误差符号与积分输出符号相反）
            // 情况2：积分值回到限幅范围内
            if ((pid->data->input*pid->out.i_part < 0) ||
                ((pid->out.i_part < pid->params.int_max) && 
                (pid->out.i_part > pid->params.int_min))){
                pid->data->integralfrozen_flag = 0;
            }
        } else{
            // 正常计算积分
            pid->out.i_part += 
                pid->params.ki*pid->params.t*pid->data->input;
            
            // 检查是否达到限幅，达到则冻结积分
            if (pid->out.i_part > pid->params.int_max){
                pid->out.i_part = pid->params.int_max;
                pid->data->integralfrozen_flag = 1;
            }
            else if (pid->out.i_part < pid->params.int_min){
                pid->out.i_part = pid->params.int_min;
                pid->data->integralfrozen_flag = 1;
            }
        }
    }
    if (pid->params.kd){
        pid->data->d_part = 
            pid->data->num*pid->data->input -  
            pid->data->den*pid->data->d_part;
    }

    // 3.运算控制器输出量并输出限幅
    pid->out.output = 
        pid->data->input*pid->params.kp + 
        pid->out.i_part + 
        pid->data->d_part;
    pid->out.output = math_limit(pid->out.output, 
        pid->params.out_max, 
        pid->params.out_min);
    #endif // VALUE_MODE_MATH
}

// (开环锁相环，计数15)------------------------------|-------------------------------
struct __LocalPllData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchPll data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ we_in;                                   // (状态)上拍电角速度
    SguanQ re_in;                                   // (状态)上拍角度

    SguanQ x_num[2];                                // (系数)分子系数表
    SguanQ y_num;                                   // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (开环锁相环，计数15)
static void __local_pll_initial(__LocalPll *pll){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ kp = VALUE_F_SQRT2*pll->params.wc;
    SguanQ ki = pll->params.wc*pll->params.wc;

    SguanQ temp = pll->params.t*ki;
    pll->data->x_num[0] = (VALUE_F_TWO*kp+temp)/VALUE_F_TWO;
    pll->data->x_num[1] = (-VALUE_F_TWO*kp+temp)/VALUE_F_TWO;
    pll->data->y_num = pll->params.t/VALUE_F_TWO;
    #endif // VALUE_MODE_MATH
}

// (开环锁相环，计数15)
static void __local_pll_init(__LocalPll *pll){
    // 初始化为零
    __LOCAL_ZERO_ALL(pll);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_pll_initial;
    patch_pll_init(pll);
    #else // VALUE_MODE_MATH
    __local_pll_initial(pll);
    #endif // VALUE_MODE_MATH
}

// (开环锁相环，计数15)
void transfer_pll_loop(__LocalPll *pll){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_pll_loop(pll);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (pll->params.recalculate_total_flag){
        __local_pll_initial(pll);
    }

    // 2.计算PI控制器(并输出We)
    pll->out.we += 
        pll->data->x_num[0]*pll->in.error + 
        pll->data->x_num[1]*pll->data->we_in;

    // 3.计算积分器(并输出Re)
    pll->out.re += 
        pll->data->y_num*(pll->out.we + pll->data->re_in);
    if (!pll->params.is_position_mode){
        // 非位置环模式：使用normalize_angle函数归一化到[0, 2π)
        pll->out.re = math_normalize(pll->out.re);
    }

    // 4.更新历史输入和输出数值
    pll->data->we_in = pll->in.error;
    pll->data->re_in = pll->out.we;
    #endif // VALUE_MODE_MATH
}

// (一阶低通滤波器，计数16)---------------------------|------------------------------
struct __LocalLpf1Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchLpf1 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
    #endif // VALUE_MODE_MATH
};

// (一阶低通滤波器，计数16)
static void __local_lpf1_initial(__LocalLpf1 *lpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    lpf->data->gain = lpf->params.t*lpf->params.wc;
    if (lpf->data->gain >= VALUE_F_HALF){
        lpf->data->gain = VALUE_F_HALF;
    }

    lpf->data->complement_gain = VALUE_F_ONE - lpf->data->gain;
    #endif // VALUE_MODE_MATH
}

// (一阶低通滤波器，计数16)
static void __local_lpf1_init(__LocalLpf1 *lpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(lpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_lpf1_initial;
    patch_lpf1_init(lpf);
    #else // VALUE_MODE_MATH
    __local_lpf1_initial(lpf);
    #endif // VALUE_MODE_MATH
}

// (一阶低通滤波器，计数16)
void transfer_lpf1_loop(__LocalLpf1 *lpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_lpf1_loop(lpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (lpf->params.recalculate_total_flag){
        __local_lpf1_initial(lpf);
    }

    // 2.运算传递函数
    lpf->out.output = 
        lpf->data->gain*lpf->in.input + 
        lpf->data->complement_gain*lpf->out.output;
    #endif // VALUE_MODE_MATH
}

// (二阶低通滤波器，计数17)---------------------------|------------------------------
struct __LocalLpf2Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchLpf2 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ t_pow2;                                  // (系数)t的平方

    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史
    
    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (二阶低通滤波器，计数17)
static void __local_lpf2_initial(__LocalLpf2 *lpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twc = lpf->params.t*lpf->params.wc;
    SguanQ twc_pow2 = lpf->data->t_pow2*lpf->params.wc*lpf->params.wc;

    lpf->data->data_num[0] = twc_pow2;
    lpf->data->data_num[1] = VALUE_F_TWO*twc_pow2;

    lpf->data->data_den[0] = VALUE_F_FOUR + VALUE_F_2_SQRT2*twc + twc_pow2;
    lpf->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*twc_pow2;
    lpf->data->data_den[2] = VALUE_F_FOUR - VALUE_F_2_SQRT2*twc + twc_pow2;
    #endif // VALUE_MODE_MATH
}

// (二阶低通滤波器，计数17)
static void __local_lpf2_init(__LocalLpf2 *lpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(lpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_lpf2_initial;
    patch_lpf2_init(lpf);
    #else // VALUE_MODE_MATH
    lpf->data->t_pow2 = math_pow(lpf->params.t, 2);
    __local_lpf2_initial(lpf);
    #endif // VALUE_MODE_MATH
}

// (二阶低通滤波器，计数17)
void transfer_lpf2_loop(__LocalLpf2 *lpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_lpf2_loop(lpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (lpf->params.recalculate_total_flag){
        __local_lpf2_initial(lpf);
    }

    // 2.运算传递函数
    lpf->out.output = 
        ((lpf->in.input + lpf->data->i[1])*lpf->data->data_num[0] + 
        lpf->data->i[0]*lpf->data->data_num[1] - 
        lpf->data->o[0]*lpf->data->data_den[1] - 
        lpf->data->o[1]*lpf->data->data_den[2])/lpf->data->data_den[0];

    // 3.更新历史数值
    lpf->data->i[1] = lpf->data->i[0];
    lpf->data->i[0] = lpf->in.input;
    
    lpf->data->o[1] = lpf->data->o[0];
    lpf->data->o[0] = lpf->out.output;
    #endif // VALUE_MODE_MATH
}

// (一阶高通滤波器，计数18)---------------------------|------------------------------
struct __LocalHpf1Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchHpf1 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ lpf_out;                                 // (状态)内部低通输出

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
    #endif // VALUE_MODE_MATH
};

// (一阶高通滤波器，计数18)
static void __local_hpf1_initial(__LocalHpf1 *hpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    hpf->data->gain = hpf->params.t*hpf->params.wc;
    if (hpf->data->gain >= VALUE_F_HALF){
        hpf->data->gain = VALUE_F_HALF;
    }

    hpf->data->complement_gain = VALUE_F_ONE - hpf->data->gain;
    #endif // VALUE_MODE_MATH
}

// (一阶高通滤波器，计数18)
static void __local_hpf1_init(__LocalHpf1 *hpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(hpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_hpf1_initial;
    patch_hpf1_init(hpf);
    #else // VALUE_MODE_MATH
    __local_hpf1_initial(hpf);
    #endif // VALUE_MODE_MATH
}

// (一阶高通滤波器，计数18)
void transfer_hpf1_loop(__LocalHpf1 *hpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_hpf1_loop(hpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (hpf->params.recalculate_total_flag){
        __local_hpf1_initial(hpf);
    }

    // 2.运算传递函数（Lpf1 的互补：x - lpf）
    hpf->data->lpf_out = 
        hpf->data->gain*hpf->in.input + 
        hpf->data->complement_gain*hpf->data->lpf_out;

    // 3.输出
    hpf->out.output = hpf->in.input - hpf->data->lpf_out;
    #endif // VALUE_MODE_MATH
}

// (二阶高通滤波器，计数19)---------------------------|------------------------------
struct __LocalHpf2Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchHpf2 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (二阶高通滤波器，计数19)
static void __local_hpf2_initial(__LocalHpf2 *hpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twc = hpf->params.t*hpf->params.wc;
    SguanQ twc_pow2 = 
        hpf->params.t*hpf->params.wc*hpf->params.t*hpf->params.wc;

    hpf->data->data_num[0] = VALUE_F_FOUR;
    hpf->data->data_num[1] = -VALUE_F_EIGHT;

    hpf->data->data_den[0] = VALUE_F_FOUR + VALUE_F_2_SQRT2*twc + twc_pow2;
    hpf->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*twc_pow2;
    hpf->data->data_den[2] = VALUE_F_FOUR - VALUE_F_2_SQRT2*twc + twc_pow2;
    #endif // VALUE_MODE_MATH
}

// (二阶高通滤波器，计数19)
static void __local_hpf2_init(__LocalHpf2 *hpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(hpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_hpf2_initial;
    patch_hpf2_init(hpf);
    #else // VALUE_MODE_MATH
    __local_hpf2_initial(hpf);
    #endif // VALUE_MODE_MATH
}

// (二阶高通滤波器，计数19)
void transfer_hpf2_loop(__LocalHpf2 *hpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_hpf2_loop(hpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (hpf->params.recalculate_total_flag){
        __local_hpf2_initial(hpf);
    }

    // 2.运算传递函数
    hpf->out.output = 
        ((hpf->in.input + hpf->data->i[1])*hpf->data->data_num[0] + 
        hpf->data->i[0]*hpf->data->data_num[1] - 
        hpf->data->o[0]*hpf->data->data_den[1] - 
        hpf->data->o[1]*hpf->data->data_den[2])/hpf->data->data_den[0];

    // 3.更新历史数值
    hpf->data->i[1] = hpf->data->i[0];
    hpf->data->i[0] = hpf->in.input;
    
    hpf->data->o[1] = hpf->data->o[0];
    hpf->data->o[0] = hpf->out.output;
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"一阶低通和高通串联"，计数20)------------|------------------------------
struct __LocalBpf1Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchBpf1 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (带通滤波器"一阶低通和高通串联"，计数20)
static void __local_bpf1_initial(__LocalBpf1 *bpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twc_low = bpf->params.t*bpf->params.wc_low;
    SguanQ twc_high = bpf->params.t*bpf->params.wc_high;

    bpf->data->data_num[0] = VALUE_F_TWO*twc_low;
    bpf->data->data_num[1] = -VALUE_F_TWO*twc_low;

    bpf->data->data_den[0] = 
        VALUE_F_FOUR + 
        VALUE_F_TWO*twc_high + 
        VALUE_F_TWO*twc_low + 
        twc_low*twc_high;
    bpf->data->data_den[1] = 
        -VALUE_F_EIGHT + 
        VALUE_F_TWO*twc_low*twc_high;
    bpf->data->data_den[2] = 
        VALUE_F_FOUR - 
        VALUE_F_TWO*twc_high - 
        VALUE_F_TWO*twc_low + 
        twc_low*twc_high;
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"一阶低通和高通串联"，计数20)
static void __local_bpf1_init(__LocalBpf1 *bpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(bpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_bpf1_initial;
    patch_bpf1_init(bpf);
    #else // VALUE_MODE_MATH
    __local_bpf1_initial(bpf);
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"一阶低通和高通串联"，计数20)
void transfer_bpf1_loop(__LocalBpf1 *bpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_bpf1_loop(bpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (bpf->params.recalculate_total_flag){
        __local_bpf1_initial(bpf);
    }

    // 2.运算传递函数
    bpf->out.output = 
        (bpf->in.input*bpf->data->data_num[0] + 
        bpf->data->i[1]*bpf->data->data_num[1] - 
        bpf->data->o[0]*bpf->data->data_den[1] - 
        bpf->data->o[1]*bpf->data->data_den[2])/bpf->data->data_den[0];

    // 3.更新历史数值
    bpf->data->i[1] = bpf->data->i[0];
    bpf->data->i[0] = bpf->in.input;

    bpf->data->o[1] = bpf->data->o[0];
    bpf->data->o[0] = bpf->out.output;
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"典型二阶系统改型"，计数21)--------------|------------------------------
struct __LocalBpf2Data{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchBpf2 data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (带通滤波器"典型二阶系统改型"，计数21)
static void __local_bpf2_initial(__LocalBpf2 *bpf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twr = bpf->params.t*bpf->params.wr;
    SguanQ two_pow2 = bpf->params.t*bpf->params.wo*bpf->params.t*bpf->params.wo;

    bpf->data->data_num[0] = VALUE_F_FOUR*twr;
    bpf->data->data_num[1] = -VALUE_F_FOUR*twr;

    bpf->data->data_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*twr + two_pow2;
    bpf->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    bpf->data->data_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*twr + two_pow2;
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"典型二阶系统改型"，计数21)
static void __local_bpf2_init(__LocalBpf2 *bpf){
    // 初始化为零
    __LOCAL_ZERO_ALL(bpf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_bpf2_initial;
    patch_bpf2_init(bpf);
    #else // VALUE_MODE_MATH
    __local_bpf2_initial(bpf);
    #endif // VALUE_MODE_MATH
}

// (带通滤波器"典型二阶系统改型"，计数21)
void transfer_bpf2_loop(__LocalBpf2 *bpf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_bpf2_loop(bpf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (bpf->params.recalculate_total_flag){
        __local_bpf2_initial(bpf);
    }

    // 2.运算传递函数
    bpf->out.output = 
        (bpf->in.input*bpf->data->data_num[0] + 
        bpf->data->i[1]*bpf->data->data_num[1] - 
        bpf->data->o[0]*bpf->data->data_den[1] - 
        bpf->data->o[1]*bpf->data->data_den[2])/bpf->data->data_den[0];

    // 3.更新历史数值
    bpf->data->i[1] = bpf->data->i[0];
    bpf->data->i[0] = bpf->in.input;

    bpf->data->o[1] = bpf->data->o[0];
    bpf->data->o[0] = bpf->out.output;
    #endif // VALUE_MODE_MATH
}

// (广义积分器"典型二阶系统改型"，计数22)--------------|------------------------------
struct __LocalSogiData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchSogi data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ lpf_out;                                 // (状态)低通输出

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
    #endif // VALUE_MODE_MATH
};

// (广义积分器"典型二阶系统改型"，计数22)
static void __local_sogi_initial(__LocalSogi *sogi){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    sogi->data->gain = sogi->params.t*sogi->params.wc;
    if (sogi->data->gain >= VALUE_F_HALF){
        sogi->data->gain = VALUE_F_HALF;
    }

    sogi->data->complement_gain = VALUE_F_ONE - sogi->data->gain;
    #endif // VALUE_MODE_MATH
}

// (广义积分器"典型二阶系统改型"，计数22)
static void __local_sogi_init(__LocalSogi *sogi){
    // 初始化为零
    __LOCAL_ZERO_ALL(sogi);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_sogi_initial;
    patch_sogi_init(sogi);
    #else // VALUE_MODE_MATH
    __local_sogi_initial(sogi);
    #endif // VALUE_MODE_MATH
}

// (广义积分器"典型二阶系统改型"，计数22)
void transfer_sogi_loop(__LocalSogi *sogi){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_sogi_loop(sogi);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (sogi->params.recalculate_total_flag){
        __local_sogi_initial(sogi);
    }

    // 2.运算传递函数
    SguanQ first_in = 
        (sogi->in.input - sogi->data->lpf_out)*sogi->params.zeta;
    SguanQ second_in = first_in - sogi->out.out_q;
    sogi->out.out_d += 
        sogi->params.wo*sogi->params.t*second_in;
    sogi->out.out_q += 
        sogi->params.wo*sogi->params.t*sogi->out.out_d;

    sogi->data->lpf_out = 
        sogi->data->gain*sogi->out.out_d + 
        sogi->data->complement_gain*sogi->data->lpf_out;
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"典型二阶系统改型"，计数23)--------------|------------------------------
struct __LocalNfData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchNf data;                                   // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[2];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (陷波滤波器"典型二阶系统改型"，计数23)
static void __local_nf_initial(__LocalNf *nf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twr = nf->params.t*nf->params.wr;
    SguanQ two_pow2 = nf->params.t*nf->params.wo*nf->params.t*nf->params.wo;

    nf->data->data_num[0] = VALUE_F_FOUR + two_pow2;
    nf->data->data_num[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;

    nf->data->data_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*twr + two_pow2;
    nf->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    nf->data->data_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*twr + two_pow2;
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"典型二阶系统改型"，计数23)
static void __local_nf_init(__LocalNf *nf){
    // 初始化为零
    __LOCAL_ZERO_ALL(nf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_nf_initial;
    patch_nf_init(nf);
    #else // VALUE_MODE_MATH
    __local_nf_initial(nf);
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"典型二阶系统改型"，计数23)
void transfer_nf_loop(__LocalNf *nf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_nf_loop(nf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (nf->params.recalculate_total_flag){
        __local_nf_initial(nf);
    }

    // 2.运算传递函数
    nf->out.output = 
        ((nf->in.input + nf->data->i[1])*nf->data->data_num[0] + 
        nf->data->i[0]*nf->data->data_num[1] - 
        nf->data->o[0]*nf->data->data_den[1] - 
        nf->data->o[1]*nf->data->data_den[2])/nf->data->data_den[0];

    // 3.更新历史数值
    nf->data->i[1] = nf->data->i[0];
    nf->data->i[0] = nf->in.input;
    
    nf->data->o[1] = nf->data->o[0];
    nf->data->o[0] = nf->out.output;
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"三参数陷波滤波器"，计数24)--------------|------------------------------
struct __LocalTpnfData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchTpnf data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i[2];                                    // (状态)输入历史
    SguanQ o[2];                                    // (状态)输出历史

    SguanQ data_num[3];                             // (系数)分子系数表
    SguanQ data_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// (陷波滤波器"三参数陷波滤波器"，计数24)
static void __local_tpnf_initial(__LocalTpnf *tpnf){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ two_k2 = tpnf->params.k2*tpnf->params.t*tpnf->params.wo;
    SguanQ two_k1 = tpnf->params.k1*tpnf->params.t*tpnf->params.wo;
    SguanQ two_pow2 = tpnf->params.t*tpnf->params.wo*tpnf->params.t*tpnf->params.wo;

    tpnf->data->data_num[0] = VALUE_F_FOUR + VALUE_F_FOUR*two_k2 + two_pow2;
    tpnf->data->data_num[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    tpnf->data->data_num[2] = VALUE_F_FOUR - VALUE_F_FOUR*two_k2 + two_pow2;

    tpnf->data->data_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*two_k1 + two_pow2;
    tpnf->data->data_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    tpnf->data->data_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*two_k1 + two_pow2;
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"三参数陷波滤波器"，计数24)
static void __local_tpnf_init(__LocalTpnf *tpnf){
    // 初始化为零
    __LOCAL_ZERO_ALL(tpnf);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_tpnf_initial;
    patch_tpnf_init(tpnf);
    #else // VALUE_MODE_MATH
    __local_tpnf_initial(tpnf);
    #endif // VALUE_MODE_MATH
}

// (陷波滤波器"三参数陷波滤波器"，计数24)
void transfer_tpnf_loop(__LocalTpnf *tpnf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_tpnf_loop(tpnf);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (tpnf->params.recalculate_total_flag){
        __local_tpnf_initial(tpnf);
    }

    // 2.运算传递函数
    tpnf->out.output = 
        (tpnf->in.input*tpnf->data->data_num[0] + 
        tpnf->data->i[0]*tpnf->data->data_num[1] + 
        tpnf->data->i[1]*tpnf->data->data_num[2] - 
        tpnf->data->o[0]*tpnf->data->data_den[1] - 
        tpnf->data->o[1]*tpnf->data->data_den[2])/tpnf->data->data_den[0];

    // 3.更新历史数值
    tpnf->data->i[1] = tpnf->data->i[0];
    tpnf->data->i[0] = tpnf->in.input;
    
    tpnf->data->o[1] = tpnf->data->o[0];
    tpnf->data->o[0] = tpnf->out.output;
    #endif // VALUE_MODE_MATH
}

// (超螺旋滑模扰动观测器，计数25)---------------------|------------------------------
struct __LocalDobData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchDob data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ i_num;                                   // (系数)输入分子系数
    SguanQ o_num;                                   // (系数)输出分子系数
    SguanQ o_den;                                   // (系数)输出分母系数

    SguanQ fd_in;                                   // (状态)上拍负载转矩
    SguanQ wm_in;                                   // (状态)上拍机械角速度

    SguanQ gain0;                                   // (系数)增益0
    SguanQ gain1;                                   // (系数)增益1
    #endif // VALUE_MODE_MATH
};

// (超螺旋滑模扰动观测器，计数25)
static void __local_dob_initial(__LocalDob *dob){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ den = VALUE_F_TWO*dob->params.j + dob->params.b*dob->params.t;

    dob->data->i_num = dob->params.t/VALUE_F_TWO;
    dob->data->o_num = (dob->params.j)*(dob->params.t)/den;
    dob->data->o_den = 
        (VALUE_F_TWO*dob->params.j - dob->params.b*dob->params.t)/den;
    dob->data->gain0 = 
        (((SguanF)1.5)*dob->params.pn*dob->params.flux)/dob->params.j;
    dob->data->gain1 = VALUE_F_ONE/(dob->params.j);
    #endif // VALUE_MODE_MATH
}

// (超螺旋滑模扰动观测器，计数25)
static void __local_dob_init(__LocalDob *dob){
    // 初始化为零
    __LOCAL_ZERO_ALL(dob);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_dob_initial;
    patch_dob_init(dob);
    #else // VALUE_MODE_MATH
    __local_dob_initial(dob);
    #endif // VALUE_MODE_MATH
}

// (超螺旋滑模扰动观测器，计数25)
void transfer_dob_loop(__LocalDob *dob){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_dob_loop(dob);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (dob->params.recalculate_total_flag){
        __local_dob_initial(dob);
    }

    // 2.创建局部变量，并运算(part0)
    SguanQ part_main,part0,part1,part2,error_wm,sign,temp_fd;
    part0 = dob->in.iq*dob->data->gain0;

    // 3.计算扰动力矩(part1)
    error_wm = dob->out.wm - dob->in.wm;
    sign = math_sign(error_wm, VALUE_F_ONE);
    temp_fd = sign*dob->params.k2;
    dob->out.fd += dob->data->i_num*(temp_fd + dob->data->fd_in);
    dob->out.fd = math_limit(dob->out.fd,
        dob->params.out_fd_max,
        dob->params.out_fd_min);
    part1 = dob->out.fd*dob->data->gain1;
    
    // 4.计算不连续量(part3)
    part2 = math_sqrt(math_abs(error_wm))*sign*dob->params.k1;

    // 5.总积分项运算
    part_main = part0 - part1 - part2;
    dob->out.wm = dob->data->o_num*(part_main + dob->data->wm_in) + 
        dob->data->o_den*dob->out.wm;
    dob->out.wm = math_limit(dob->out.wm,
        dob->params.out_wm_max,
        dob->params.out_wm_min);

    // 6.更新历史输入输出值
    dob->data->fd_in = temp_fd;
    dob->data->wm_in = part_main;
    #endif // VALUE_MODE_MATH
}

// (电机参数在线辨识观测器，计数26)-------------------|-------------------------------
struct __LocalRlsData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchRls data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ theta[3];                                // (状态)参数估计 [Rs;Ld;Lq]
    SguanQ p[3][3];                                 // (状态)协方差矩阵 P

    SguanQ id_last;                                 // (状态)上一拍 d 轴电流
    SguanQ iq_last;                                 // (状态)上一拍 q 轴电流
    #endif // VALUE_MODE_MATH
};

// (电机参数在线辨识观测器，计数26) 
static void __local_rls_step(
    __LocalRls *rls, const SguanQ phi[3], SguanQ y){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ pphi[3]; // 单次标量递推最小二乘更新
    SguanQ k[3];
    SguanQ den = rls->params.lambda;
    SguanQ err = y;
    uint8_t i, j;

    // 1.计算P*phi与遗忘因子分母
    for (i = 0; i < 3; i++){
        pphi[i] = 0;
        for (j = 0; j < 3; j++){
            pphi[i] += rls->data->p[i][j]*phi[j];
        }
        den += phi[i]*pphi[i];
    }

    // 2.计算增益与先验误差，并更新参数估计
    for (i = 0; i < 3; i++){
        k[i] = pphi[i]/den;
        err -= phi[i]*rls->data->theta[i];
    }
    for (i = 0; i < 3; i++){
        rls->data->theta[i] += k[i]*err;
    }

    // 3.最后更新协方差矩阵
    for (i = 0; i < 3; i++){
        for (j = 0; j < 3; j++){
            rls->data->p[i][j] = 
                (rls->data->p[i][j] - k[i]*pphi[j])/rls->params.lambda;
        }
    }
    #endif // VALUE_MODE_MATH
}

// (电机参数在线辨识观测器，计数26)
static void __local_rls_init(__LocalRls *rls){
    // 1.清除输入输出与运算状态
    __LOCAL_ZERO_ALL(rls);

    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_rls_init(rls);
    #else // VALUE_MODE_MATH
    // 2.载入用户初值
    uint8_t i, j;
    for (i = 0; i < 3; i++){
        rls->data->theta[i] = rls->params.theta0[i];
        for (j = 0; j < 3; j++){
            rls->data->p[i][j] = rls->params.p0[i][j];
        }
    }
    rls->data->id_last = 0;
    rls->data->iq_last = 0;
    #endif // VALUE_MODE_MATH
}

// (电机参数在线辨识观测器，计数26)
void transfer_rls_loop(__LocalRls *rls){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_rls_step;
    patch_rls_loop(rls);
    #else // VALUE_MODE_MATH
    SguanQ did, diq;
    SguanQ phi[3];

    // 1.内部差分计算电流导数
    did = (rls->in.id - rls->data->id_last)/rls->params.t;
    diq = (rls->in.iq - rls->data->iq_last)/rls->params.t;

    // 2.d 轴行：ud = Rs*id + Ld*did/dt - we*Lq*iq
    phi[0] = rls->in.id;
    phi[1] = did;
    phi[2] = -rls->in.we*rls->in.iq;
    __local_rls_step(rls, phi, rls->in.ud);

    // 3.q 轴行：uq - we*flux = Rs*iq + we*Ld*id + Lq*diq/dt
    phi[0] = rls->in.iq;
    phi[1] = rls->in.we*rls->in.id;
    phi[2] = diq;
    __local_rls_step(rls, phi, rls->in.uq - rls->in.we*rls->params.flux);

    // 4.更新历史电流
    rls->data->id_last = rls->in.id;
    rls->data->iq_last = rls->in.iq;

    // 5.输出辨识结果
    rls->out.rs = rls->data->theta[0];
    rls->out.ld = rls->data->theta[1];
    rls->out.lq = rls->data->theta[2];
    #endif // VALUE_MODE_MATH
}

// ("无感"滑模观测器，计数27)-------------------------|------------------------------
struct __LocalSmoData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchSmo data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ ialpha_now;                              // (状态)本拍alpha轴电流
    SguanQ ibeta_now;                               // (状态)本拍beta轴电流
    SguanQ ialpha_last;                             // (状态)上拍alpha轴电流
    SguanQ ibeta_last;                              // (状态)上拍beta轴电流

    SguanQ gain0;                                   // (系数)增益0
    SguanQ gain1;                                   // (系数)增益1
    SguanQ gain2;                                   // (系数)增益2

    uint8_t integralfrozen_alpha_flag;              // (状态)alpha轴积分冻结标志
    uint8_t integralfrozen_beta_flag;               // (状态)beta轴积分冻结标志
    #endif // VALUE_MODE_MATH
};

// ("无感"滑模观测器，计数27)
static void __local_smo_step(
    __LocalSmo *smo, 
    SguanQ ix_input, 
    SguanQ ux_input, 
    SguanQ iy_input, 
    SguanQ *ix_output, 
    SguanQ *ex_output, 
    uint8_t *integralfrozen_flag, 
    int8_t dir){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    // 局部临时变量定义
    SguanQ integrate_input,part0,part1,part2,part3;
    part0 = ux_input*smo->data->gain0;
    part1 = (*ex_output)*smo->data->gain0;
    part2 = (*ix_output)*smo->data->gain1;
    part3 = smo->in.we*smo->data->gain2*iy_input*dir;
    integrate_input = part0 - part1 - part2 + part3;
    
    // 积分x轴，判断是否需要冻结积分
    if (*integralfrozen_flag){
        // 如果积分已冻结，保持上次的积分值
        
        // 检查是否可以解除冻结
        // 情况1：误差反向（误差符号与积分输出符号相反）
        // 情况2：积分值回到限幅范围内
        if ((integrate_input*(*ix_output) < 0) ||  // 误差反向
            (((*ix_output) < smo->params.int_max) && 
            ((*ix_output) > smo->params.int_min))){
            (*integralfrozen_flag) = 0;
        }
    } else{
        // 正常计算积分
        (*ix_output) += integrate_input*smo->params.t;
        
        // 检查是否达到限幅，达到则冻结积分
        if ((*ix_output) > smo->params.int_max){
            (*ix_output) = smo->params.int_max;
            (*integralfrozen_flag) = 1;
        }
        else if ((*ix_output) < smo->params.int_min){
            (*ix_output) = smo->params.int_min;
            (*integralfrozen_flag) = 1;
        }
    }

    // 输出x轴的预测反电动势，并滤波
    SguanQ error = (*ix_output) - ix_input;
	error = math_limit(error, 
        smo->params.out_max, 
        smo->params.out_min);	
    (*ex_output) = error*smo->params.gain;
    #endif // VALUE_MODE_MATH
}

// ("无感"滑模观测器，计数27)
static void __local_smo_init(__LocalSmo *smo){
    // 初始化为零
    __LOCAL_ZERO_ALL(smo);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_smo_init(smo);
    #else // VALUE_MODE_MATH
    smo->data->gain0 = VALUE_F_ONE/smo->params.ld;
    smo->data->gain1 = smo->params.rs/smo->params.ld;
    smo->data->gain2 = 
        (smo->params.ld-smo->params.lq)/smo->params.ld;
    #endif // VALUE_MODE_MATH
}

// ("无感"滑模观测器，计数27)
void transfer_smo_loop(__LocalSmo *smo){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_smo_step;
    patch_smo_loop(smo);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (smo->params.recalculate_total_flag){
        smo->data->gain0 = VALUE_F_ONE/smo->params.ld;
        smo->data->gain1 = smo->params.rs/smo->params.ld;
        smo->data->gain2 = 
            (smo->params.ld-smo->params.lq)/smo->params.ld;
    }

    // 2.运算静止坐标系下的滑模观测器
    __local_smo_step(smo, 
        smo->in.ialpha, 
        smo->in.ualpha, 
        smo->data->ibeta_last, 
        &smo->data->ialpha_now, 
        &smo->out.e_alpha, 
        &smo->data->integralfrozen_alpha_flag, 
        -1);
    __local_smo_step(smo, 
        smo->in.ibeta, 
        smo->in.ubeta, 
        smo->data->ialpha_last, 
        &smo->data->ibeta_now, 
        &smo->out.e_beta, 
        &smo->data->integralfrozen_beta_flag, 
        1);
    
    // 3.更新历史数值
    smo->data->ialpha_last = smo->data->ialpha_now;
    smo->data->ibeta_last = smo->data->ibeta_now;
    #endif // VALUE_MODE_MATH
}

// ("无感"非线性磁链观测器，计数28)-------------------|------------------------------
struct __LocalNfoData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchNfo data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ alpha_out;                               // (状态)alpha轴磁链估计
    SguanQ beta_out;                                // (状态)beta轴磁链估计

    SguanQ ls;                                      // (参数)平均电感
    SguanQ flux_pow;                                // (系数)磁链平方
    SguanQ flux_inv;                                // (系数)磁链倒数
    #endif // VALUE_MODE_MATH
};

// ("无感"非线性磁链观测器，计数28)
static void __local_nfo_initial(__LocalNfo *nfo){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    nfo->data->ls = (nfo->params.ld+nfo->params.lq)/VALUE_F_TWO;
    nfo->data->flux_pow = nfo->params.flux*nfo->params.flux;
    nfo->data->flux_inv = (VALUE_F_ONE/(nfo->params.flux));
    #endif // VALUE_MODE_MATH
}

// ("无感"非线性磁链观测器，计数28)
static void __local_nfo_init(__LocalNfo *nfo){
    // 初始化为零
    __LOCAL_ZERO_ALL(nfo);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_nfo_initial;
    patch_nfo_init(nfo);
    #else // VALUE_MODE_MATH
    __local_nfo_initial(nfo);
    #endif // VALUE_MODE_MATH
}

// ("无感"非线性磁链观测器，计数28)
void transfer_nfo_loop(__LocalNfo *nfo){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_nfo_loop(nfo);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (nfo->params.recalculate_total_flag){
        __local_nfo_initial(nfo);
    }

    // 2.运算非线性磁链观测器
    SguanQ num0,num1,gain0,gain1,flux_error;
    num0 = nfo->in.ialpha*nfo->data->ls;
    num1 = nfo->in.ibeta*nfo->data->ls;

    gain0 = nfo->data->alpha_out - num0;
    gain1 = nfo->data->beta_out - num1;
    flux_error = 
        nfo->data->flux_pow - 
        gain0*gain0 - 
        gain1*gain1;

    SguanQ alpha = 
        nfo->params.gain*gain0*flux_error + 
        nfo->in.ualpha - 
        nfo->in.ialpha*nfo->params.rs;
    SguanQ beta = 
        nfo->params.gain*gain1*flux_error + 
        nfo->in.ubeta - 
        nfo->in.ibeta*nfo->params.rs;

    // 3.计算积分器
    nfo->data->alpha_out += alpha*nfo->params.t;
    nfo->data->beta_out += beta*nfo->params.t;

    // 4.输出角度信息sin和cos
    nfo->out.cosine_hat = 
        (nfo->data->alpha_out - num0)*nfo->data->flux_inv;
    nfo->out.sine_hat = 
        (nfo->data->beta_out - num1)*nfo->data->flux_inv;
    #endif // VALUE_MODE_MATH
}

// ("无感"有效磁链观测器，计数29)---------------------|------------------------------
struct __LocalAfoData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchAfo data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ alpha_out;                               // (状态)alpha轴磁链估计
    SguanQ beta_out;                                // (状态)beta轴磁链估计
    SguanQ alpha_lpf;                               // (状态)alpha轴内部低通
    SguanQ beta_lpf;                                // (状态)beta轴内部低通

    SguanQ flux_inv;                                // (系数)磁链倒数

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
    #endif // VALUE_MODE_MATH
};

// ("无感"有效磁链观测器，计数29)
static void __local_afo_initial(__LocalAfo *afo){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    afo->data->flux_inv = VALUE_F_ONE/afo->params.flux;

    afo->data->gain = afo->params.t*afo->params.wc;
    if (afo->data->gain >= VALUE_F_HALF){
        afo->data->gain = VALUE_F_HALF;
    }
    
    afo->data->complement_gain = VALUE_F_ONE - afo->data->gain;
    #endif // VALUE_MODE_MATH
}

// ("无感"有效磁链观测器，计数29)
static void __local_afo_init(__LocalAfo *afo){
    // 初始化为零
    __LOCAL_ZERO_ALL(afo);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_afo_initial;
    patch_afo_init(afo);
    #else // VALUE_MODE_MATH
    __local_afo_initial(afo);
    #endif // VALUE_MODE_MATH
}

// ("无感"有效磁链观测器，计数29)
void transfer_afo_loop(__LocalAfo *afo){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_afo_loop(afo);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (afo->params.recalculate_total_flag){
        __local_afo_initial(afo);
    }

    // 2.运算有效磁链观测器
    SguanQ alpha_in = afo->in.ualpha - afo->in.ialpha*afo->params.rs;
    SguanQ beta_in = afo->in.ubeta - afo->in.ibeta*afo->params.rs;
    afo->data->alpha_lpf = 
        afo->data->gain*alpha_in + 
        afo->data->complement_gain*afo->data->alpha_lpf;
    afo->data->beta_lpf = 
        afo->data->gain*beta_in + 
        afo->data->complement_gain*afo->data->beta_lpf;

    afo->data->alpha_out = alpha_in - afo->data->alpha_lpf;
    afo->data->beta_out = beta_in - afo->data->beta_lpf;

    SguanQ alpha = afo->data->alpha_out - afo->in.ialpha*afo->params.lq;
    SguanQ beta = afo->data->beta_out - afo->in.ibeta*afo->params.lq;
    afo->out.cosine_hat = alpha*afo->data->flux_inv;
    afo->out.sine_hat = beta*afo->data->flux_inv;
    #endif // VALUE_MODE_MATH
}

// ("无感"高频正弦波注入，计数30)---------------------|------------------------------
struct __LocalHfiData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchHfi data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ hfi_angle;                               // (状态)注入相位
    SguanQ sine[2];                                 // (状态)注入正弦值

    SguanQ bpf_i[2];                                // (状态)输入历史
    SguanQ bpf_o[2];                                // (状态)输出历史
    SguanQ bpf_num[2];                              // (系数)分子系数表
    SguanQ bpf_den[3];                              // (系数)分母系数表

    SguanQ tpnf_i[2];                               // (状态)输入历史
    SguanQ tpnf_o[2];                               // (状态)输出历史
    SguanQ tpnf_num[3];                             // (系数)分子系数表
    SguanQ tpnf_den[3];                             // (系数)分母系数表
    #endif // VALUE_MODE_MATH
};

// ("无感"高频正弦波注入，计数30)
static void __local_hfi_initial(__LocalHfi *hfi){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ twr = hfi->params.t*hfi->params.wr;
    SguanQ two_pow2 = hfi->params.t*hfi->params.wo*hfi->params.t*hfi->params.wo;
    SguanQ two_4_pow2 = two_pow2*VALUE_F_FOUR;
    SguanQ two_k2 = hfi->params.k2*hfi->params.t*hfi->params.wo*VALUE_F_TWO;
    SguanQ two_k1 = hfi->params.k1*hfi->params.t*hfi->params.wo*VALUE_F_TWO;

    hfi->data->bpf_num[0] = VALUE_F_FOUR*twr;
    hfi->data->bpf_num[1] = -VALUE_F_FOUR*twr;
    hfi->data->bpf_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*twr + two_pow2;
    hfi->data->bpf_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_pow2;
    hfi->data->bpf_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*twr + two_pow2;

    hfi->data->tpnf_num[0] = VALUE_F_FOUR + VALUE_F_FOUR*two_k2 + two_4_pow2;
    hfi->data->tpnf_num[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_4_pow2;
    hfi->data->tpnf_num[2] = VALUE_F_FOUR - VALUE_F_FOUR*two_k2 + two_4_pow2;
    hfi->data->tpnf_den[0] = VALUE_F_FOUR + VALUE_F_FOUR*two_k1 + two_4_pow2;
    hfi->data->tpnf_den[1] = -VALUE_F_EIGHT + VALUE_F_TWO*two_4_pow2;
    hfi->data->tpnf_den[2] = VALUE_F_FOUR - VALUE_F_FOUR*two_k1 + two_4_pow2;
    #endif // VALUE_MODE_MATH
}

// ("无感"高频正弦波注入，计数30)
static void __local_hfi_init(__LocalHfi *hfi){
    // 初始化为零
    __LOCAL_ZERO_ALL(hfi);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_hfi_initial;
    patch_hfi_init(hfi);
    #else // VALUE_MODE_MATH
    __local_hfi_initial(hfi);
    #endif // VALUE_MODE_MATH
}

// ("无感"高频正弦波注入，计数30)
void transfer_hfi_loop(__LocalHfi *hfi){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_hfi_loop(hfi);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (hfi->params.recalculate_total_flag){
        __local_hfi_initial(hfi);
    }

    // 2.带通滤波，得到高频电流分量
    SguanQ high = 
        (hfi->in.in_iq*hfi->data->bpf_num[0] + 
        hfi->data->bpf_i[1]*hfi->data->bpf_num[1] - 
        hfi->data->bpf_o[0]*hfi->data->bpf_den[1] - 
        hfi->data->bpf_o[1]*hfi->data->bpf_den[2])/hfi->data->bpf_den[0];

    // 3.更新历史输入和输出数值
    hfi->data->bpf_i[1] = hfi->data->bpf_i[0];
    hfi->data->bpf_i[0] = hfi->in.in_iq;
    hfi->data->bpf_o[1] = hfi->data->bpf_o[0];
    hfi->data->bpf_o[0] = high;

    // 4.同频相乘，得到待解调的高频量
    SguanQ in_tpnf = high*hfi->data->sine[1];

    // 5.陷波滤波，滤除二倍高频分量
    SguanQ out = 
        (in_tpnf*hfi->data->tpnf_num[0] + 
        hfi->data->tpnf_i[0]*hfi->data->tpnf_num[1] + 
        hfi->data->tpnf_i[1]*hfi->data->tpnf_num[2] - 
        hfi->data->tpnf_o[0]*hfi->data->tpnf_den[1] - 
        hfi->data->tpnf_o[1]*hfi->data->tpnf_den[2])/hfi->data->tpnf_den[0];

    // 6.更新历史输入和输出数值
    hfi->data->tpnf_i[1] = hfi->data->tpnf_i[0];
    hfi->data->tpnf_i[0] = in_tpnf;
    hfi->data->tpnf_o[1] = hfi->data->tpnf_o[0];
    hfi->data->tpnf_o[0] = out;
    
    hfi->out.out_iq = hfi->params.gain*out;
    hfi->data->sine[1] = hfi->data->sine[0];

    // 7.刷新注入信号
    hfi->data->hfi_angle += hfi->params.wh*hfi->params.t;
    hfi->data->hfi_angle = math_normalize(hfi->data->hfi_angle);
    SguanQ cosine;
    math_sin_cos(hfi->data->hfi_angle, &hfi->data->sine[0], &cosine);
    hfi->out.out_ud = cosine*hfi->params.uh;
    #endif // VALUE_MODE_MATH
}

// ("无感"降阶龙伯格观测器，计数31)-------------------|------------------------------
struct __LocalRoloData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchRolo data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ z1;                                      // (状态)辅助状态 alpha
    SguanQ z2;                                      // (状态)辅助状态 beta

    SguanQ g1;                                      // (系数)gain/ls
    SguanQ g2;                                      // (系数)gain*(gain-rs)/ls
    #endif // VALUE_MODE_MATH
};

// ("无感"降阶龙伯格观测器，计数31)
static void __local_rolo_initial(__LocalRolo *rolo){
    #if VALUE_MODE_MATH<VALUE_MODE_Q15
    SguanQ ls = (rolo->params.ld + rolo->params.lq)*VALUE_F_HALF;
    rolo->data->g1 = rolo->params.gain/ls;
    rolo->data->g2 = 
        rolo->params.gain*(rolo->params.gain - rolo->params.rs)/ls;
    #endif // VALUE_MODE_MATH
}

// ("无感"降阶龙伯格观测器，计数31)
static void __local_rolo_init(__LocalRolo *rolo){
    // 初始化为零
    __LOCAL_ZERO_ALL(rolo);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    (void)__local_rolo_initial;
    patch_rolo_init(rolo);
    #else // VALUE_MODE_MATH
    __local_rolo_initial(rolo);
    #endif // VALUE_MODE_MATH
}

// ("无感"降阶龙伯格观测器，计数31)
void transfer_rolo_loop(__LocalRolo *rolo){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_rolo_loop(rolo);
    #else // VALUE_MODE_MATH
    // 1.传递函数运算系数动态计算
    if (rolo->params.recalculate_total_flag){
        __local_rolo_initial(rolo);
    }
    
    // 2.输出反电势估计：ê = z-gain*i
    SguanQ dz1, dz2;
    rolo->out.valpha = rolo->data->z1 - rolo->params.gain*rolo->in.ialpha;
    rolo->out.vbeta  = rolo->data->z2 - rolo->params.gain*rolo->in.ibeta;

    // 3.状态更新（前向欧拉）
    dz1 = rolo->data->g1*(rolo->in.ualpha - rolo->data->z1)
        + rolo->data->g2*rolo->in.ialpha
        + rolo->params.gain*rolo->in.we*rolo->in.ibeta
        - rolo->in.we*rolo->data->z2;
    dz2 = rolo->data->g1*(rolo->in.ubeta - rolo->data->z2)
        + rolo->data->g2*rolo->in.ibeta
        - rolo->params.gain*rolo->in.we*rolo->in.ialpha
        + rolo->in.we*rolo->data->z1;
    rolo->data->z1 += rolo->params.t*dz1;
    rolo->data->z2 += rolo->params.t*dz2;
    #endif // VALUE_MODE_MATH
}

// ("无感"模型参考自适应观测器，计数32)---------------|-------------------------------
struct __LocalMrasData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchMras data;                                 // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ id_ref;                                  // (状态)参考模型 d 轴电流
    SguanQ iq_ref;                                  // (状态)参考模型 q 轴电流

    SguanQ eps_int;                                 // (状态)自适应误差积分
    #endif // VALUE_MODE_MATH
};

// ("无感"模型参考自适应观测器，计数32)
static void __local_mras_init(__LocalMras *mras){
    // 初始化为零
    __LOCAL_ZERO_ALL(mras);

    // 传递函数运算系数固定计算
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_mras_init(mras);
    #else // VALUE_MODE_MATH
    mras->data->id_ref = 0;
    mras->data->iq_ref = 0;
    mras->data->eps_int = 0;
    #endif // VALUE_MODE_MATH
}

// ("无感"模型参考自适应观测器，计数32)
void transfer_mras_loop(__LocalMras *mras){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_mras_loop(mras);
    #else // VALUE_MODE_MATH
    // 1.初始变量定义
    SguanQ eps, we_raw, did_ref, diq_ref, theta;
    SguanQ id_ref, iq_ref, we;
    id_ref = mras->data->id_ref;
    iq_ref = mras->data->iq_ref;
    we = mras->out.we;

    // 2.自适应误差：eps = id*iq_ref - iq*id_ref - (flux/ls)*(iq - iq_ref)
    eps = mras->in.id*iq_ref - 
        mras->in.iq*id_ref - 
        (mras->params.flux*VALUE_F_TWO/(mras->params.ld+mras->params.lq))*
        (mras->in.iq - iq_ref);

    // 3.PI + 一阶低通
    mras->data->eps_int += mras->params.t*eps;
    we_raw = 
        mras->params.kp*eps + mras->params.ki*mras->data->eps_int;
    mras->out.we += 
        mras->params.t*mras->params.wc*(we_raw - mras->out.we);

    // 4.参考电流模型（前向欧拉）
    did_ref = 
        (-mras->params.rs*id_ref + 
        we*mras->params.lq*iq_ref + 
        mras->in.ud)/mras->params.ld;
    diq_ref = (-mras->params.rs*iq_ref - we*mras->params.ld*id_ref
        - we*mras->params.flux + mras->in.uq)/mras->params.lq;
    mras->data->id_ref += mras->params.t*did_ref;
    mras->data->iq_ref += mras->params.t*diq_ref;

    // 5.角度积分并归一化到 [0,2*pi)
    theta = mras->out.theta + mras->params.t*mras->out.we;
    mras->out.theta = math_normalize(theta);
    #endif // VALUE_MODE_MATH
}

// ("无感"扩展卡尔曼滤波，计数33)---------------------|-------------------------------
struct __LocalEkfData{
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    PatchEkf data;                                  // (data)定点补丁数据结构体
    #else // VALUE_MODE_MATH
    SguanQ x[4];                                    // (状态)状态估计 [iα;iβ;we;theta]
    SguanQ p[4][4];                                 // (状态)协方差矩阵 P

    SguanQ inv_ls;                                  // (系数)1/ls
    #endif // VALUE_MODE_MATH
};

// ("无感"扩展卡尔曼滤波，计数33)
static void __local_ekf_init(__LocalEkf *ekf){
    // 1.清除输入输出与运算状态
    __LOCAL_ZERO_ALL(ekf);

    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_ekf_init(ekf);
    #else // VALUE_MODE_MATH
    // 2.载入用户初值
    uint8_t i, j;
    ekf->data->inv_ls = 
        VALUE_F_ONE/(VALUE_F_HALF*(ekf->params.ld + ekf->params.lq));
    for (i = 0; i < 4; i++){
        ekf->data->x[i] = ekf->params.x0[i];
        for (j = 0; j < 4; j++){
            ekf->data->p[i][j] = ekf->params.p0[i][j];
        }
    }
    #endif // VALUE_MODE_MATH
}

// ("无感"扩展卡尔曼滤波，计数33)
void transfer_ekf_loop(__LocalEkf *ekf){
    #if VALUE_MODE_MATH>=VALUE_MODE_Q15
    patch_ekf_loop(ekf);
    #else // VALUE_MODE_MATH
    SguanQ xp[4];
    SguanQ f[4];
    SguanQ phi_m[4][4];
    SguanQ tmp[4][4];
    SguanQ pp[4][4];
    SguanQ k[4];
    SguanQ den, innov;
    SguanQ rs, inv_ls, flux, ts;
    SguanQ w, th, s, c;
    uint8_t i, j, m;

    // 1.重新初始化，不影响本拍输入
    rs = ekf->params.rs;
    inv_ls = ekf->data->inv_ls;
    flux = ekf->params.flux;
    ts = ekf->params.t;
    w = ekf->data->x[2];
    th = ekf->data->x[3];
    math_sin_cos(th, &s, &c);

    // 2.状态预测 x- = x + t*f(x,u)
    f[0] = (-rs*ekf->data->x[0] + ekf->in.ualpha + w*flux*s)*inv_ls;
    f[1] = (-rs*ekf->data->x[1] + ekf->in.ubeta  - w*flux*c)*inv_ls;
    f[2] = 0;
    f[3] = w;
    for (i = 0; i < 4; i++){
        xp[i] = ekf->data->x[i] + ts*f[i];
    }

    // 3.Phi = I + t*A
    for (i = 0; i < 4; i++){
        for (j = 0; j < 4; j++){
            phi_m[i][j] = (i == j) ? VALUE_F_ONE : 0;
        }
    }
    phi_m[0][0] += ts*(-rs*inv_ls);
    phi_m[0][2] += ts*(flux*s*inv_ls);
    phi_m[0][3] += ts*(w*flux*c*inv_ls);
    phi_m[1][1] += ts*(-rs*inv_ls);
    phi_m[1][2] += ts*(-flux*c*inv_ls);
    phi_m[1][3] += ts*(w*flux*s*inv_ls);
    phi_m[3][2] += ts;

    // 4.P- = Phi*P*Phi^T + Q
    for (i = 0; i < 4; i++){
        for (j = 0; j < 4; j++){
            tmp[i][j] = 0;
            for (m = 0; m < 4; m++){
                tmp[i][j] += phi_m[i][m]*ekf->data->p[m][j];
            }
        }
    }
    for (i = 0; i < 4; i++){
        for (j = 0; j < 4; j++){
            pp[i][j] = 0;
            for (m = 0; m < 4; m++){
                pp[i][j] += tmp[i][m]*phi_m[j][m];
            }
            if (i == j){
                pp[i][j] += ekf->params.q[i][j];
            }
        }
    }

    // 5.量测更新(1)：i_alpha
    den = pp[0][0] + ekf->params.r;
    for (i = 0; i < 4; i++){
        k[i] = pp[i][0]/den;
    }
    innov = ekf->in.ialpha - xp[0];
    for (i = 0; i < 4; i++){
        ekf->data->x[i] = xp[i] + k[i]*innov;
    }
    for (i = 0; i < 4; i++){
        for (j = 0; j < 4; j++){
            ekf->data->p[i][j] = pp[i][j] - k[i]*pp[0][j];
        }
    }

    // 6.量测更新(2)：i_beta
    den = ekf->data->p[1][1] + ekf->params.r;
    for (i = 0; i < 4; i++){
        k[i] = ekf->data->p[i][1]/den;
    }
    innov = ekf->in.ibeta - ekf->data->x[1];
    for (i = 0; i < 4; i++){
        ekf->data->x[i] += k[i]*innov;
    }
    for (i = 0; i < 4; i++){
        for (j = 0; j < 4; j++){
            ekf->data->p[i][j] -= k[i]*ekf->data->p[1][j];
        }
    }

    // 7.内部状态也保持在[0,2*pi)，避免长时间积分浮点精度下降
    ekf->data->x[3] = math_normalize(ekf->data->x[3]);

    // 8.输出
    ekf->out.we = ekf->data->x[2];
    ekf->out.theta = ekf->data->x[3];
    #endif // VALUE_MODE_MATH
}

// ================================================================================
// 4.全局函数transfer用户模块
// (用户观测器其一)
void transfer_user0_loop(UserObservator0 *user){
    userobservator_user0_loop(user);
}

// (用户观测器其二)
void transfer_user1_loop(UserObservator1 *user){
    userobservator_user1_loop(user);
}

// (用户观测器其三)
void transfer_user2_loop(UserObservator2 *user){
    userobservator_user2_loop(user);
}

// ================================================================================
// 5.全局函数transfer延时模块
// (延时函数"延时一拍"，计数①)------------------------|------------------------------
struct __LocalDelay1Data{
    SguanQ last;                                    // (状态)上一拍输入
};

// (延时函数"延时一拍"，计数①)
static void __local_delay1_init(__LocalDelay1 *delay){
    // 初始化为零
    __LOCAL_ZERO_ALL(delay);
}

// (延时函数"延时一拍"，计数①)
void transfer_delay1_loop(__LocalDelay1 *delay){
    // 1.运算结果
    delay->out.output = delay->data->last;

    // 2.更新历史数值
    delay->data->last = delay->in.input;
}

// (延时函数"延时二拍"，计数②)------------------------|------------------------------
struct __LocalDelay2Data{
    SguanQ last[2];                                 // (状态)输入历史
};

// (延时函数"延时二拍"，计数②)
static void __local_delay2_init(__LocalDelay2 *delay){
    // 初始化为零
    __LOCAL_ZERO_ALL(delay);
}

// (延时函数"延时二拍"，计数②)
void transfer_delay2_loop(__LocalDelay2 *delay){
    // 1.运算结果
    delay->out.output = delay->data->last[1];

    // 2.更新历史数值
    delay->data->last[1] = delay->data->last[0];
    delay->data->last[0] = delay->in.input;
}

// (延时函数"延时三拍"，计数③)------------------------|------------------------------
struct __LocalDelay3Data{
    SguanQ last[3];                                 // (状态)输入历史
};

// (延时函数"延时三拍"，计数③)
static void __local_delay3_init(__LocalDelay3 *delay){
    // 初始化为零
    __LOCAL_ZERO_ALL(delay);
}

// (延时函数"延时三拍"，计数③)
void transfer_delay3_loop(__LocalDelay3 *delay){
    // 1.运算结果
    delay->out.output = delay->data->last[2];

    // 2.更新历史数值
    delay->data->last[2] = delay->data->last[1];
    delay->data->last[1] = delay->data->last[0];
    delay->data->last[0] = delay->in.input;  
}

// ================================================================================
// 6.全局函数transfer基础模块
// (正弦发生器，计数1！)------------------------------------------------------------
void transfer_sine_loop(__LocalSine *sine){
    sine->out.output = math_sin(sine->in.input);
}

// (余弦发生器，计数2！)------------------------------------------------------------
void transfer_cosine_loop(__LocalCosine *cosine){
    cosine->out.output = math_cos(cosine->in.input);
}

// (正余弦发生器，计数3！)----------------------------------------------------------
void transfer_sincos_loop(__LocalSinCos *sincos){
    math_sin_cos(sincos->in.input, 
        &sincos->out.sine, 
        &sincos->out.cosine);
}

// (正切求解器，计数4！)------------------------------------------------------------
void transfer_tan_loop(__LocalTan *tan){
    tan->out.output = math_tan(tan->in.input, tan->in.base);
}

// (反正切求解器，计数5！)----------------------------------------------------------
void transfer_atan_loop(__LocalAtan *atan){
    atan->out.output = math_tan(atan->in.input, atan->in.base);
}

// ================================================================================
// 7.实例获取静态池(实现)
#if CONFIG_TRANSFER1
static __LocalTransfer1 transfer1_pool[CONFIG_MOTOR][CONFIG_TRANSFER1];
static __LocalTransfer1Data transfer1_data_pool[CONFIG_MOTOR][CONFIG_TRANSFER1];
static __LocalTransfer1 *__local_transfer1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TRANSFER1) return 0;
    __LocalTransfer1 *self = &transfer1_pool[motor][ch];
    self->data = &transfer1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_TRANSFER2
static __LocalTransfer2 transfer2_pool[CONFIG_MOTOR][CONFIG_TRANSFER2];
static __LocalTransfer2Data transfer2_data_pool[CONFIG_MOTOR][CONFIG_TRANSFER2];
static __LocalTransfer2 *__local_transfer2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TRANSFER2) return 0;
    __LocalTransfer2 *self = &transfer2_pool[motor][ch];
    self->data = &transfer2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_TRANSFER3
static __LocalTransfer3 transfer3_pool[CONFIG_MOTOR][CONFIG_TRANSFER3];
static __LocalTransfer3Data transfer3_data_pool[CONFIG_MOTOR][CONFIG_TRANSFER3];
static __LocalTransfer3 *__local_transfer3_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TRANSFER3) return 0;
    __LocalTransfer3 *self = &transfer3_pool[motor][ch];
    self->data = &transfer3_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_TRANSFER4
static __LocalTransfer4 transfer4_pool[CONFIG_MOTOR][CONFIG_TRANSFER4];
static __LocalTransfer4Data transfer4_data_pool[CONFIG_MOTOR][CONFIG_TRANSFER4];
static __LocalTransfer4 *__local_transfer4_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TRANSFER4) return 0;
    __LocalTransfer4 *self = &transfer4_pool[motor][ch];
    self->data = &transfer4_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_TRANSFER5
static __LocalTransfer5 transfer5_pool[CONFIG_MOTOR][CONFIG_TRANSFER5];
static __LocalTransfer5Data transfer5_data_pool[CONFIG_MOTOR][CONFIG_TRANSFER5];
static __LocalTransfer5 *__local_transfer5_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TRANSFER5) return 0;
    __LocalTransfer5 *self = &transfer5_pool[motor][ch];
    self->data = &transfer5_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_INTEGRATOR
static __LocalIntegrator integrator_pool[CONFIG_MOTOR][CONFIG_INTEGRATOR];
static __LocalIntegratorData integrator_data_pool[CONFIG_MOTOR][CONFIG_INTEGRATOR];
static __LocalIntegrator *__local_integrator_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_INTEGRATOR) return 0;
    __LocalIntegrator *self = &integrator_pool[motor][ch];
    self->data = &integrator_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_DERIVATIVE
static __LocalDerivative derivative_pool[CONFIG_MOTOR][CONFIG_DERIVATIVE];
static __LocalDerivativeData derivative_data_pool[CONFIG_MOTOR][CONFIG_DERIVATIVE];
static __LocalDerivative *__local_derivative_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DERIVATIVE) return 0;
    __LocalDerivative *self = &derivative_pool[motor][ch];
    self->data = &derivative_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_HALL
static __LocalHall hall_pool[CONFIG_MOTOR][CONFIG_HALL];
static __LocalHallData hall_data_pool[CONFIG_MOTOR][CONFIG_HALL];
static __LocalHall *__local_hall_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_HALL) return 0;
    __LocalHall *self = &hall_pool[motor][ch];
    self->data = &hall_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_LADRC1
static __LocalLadrc1 ladrc1_pool[CONFIG_MOTOR][CONFIG_LADRC1];
static __LocalLadrc1Data ladrc1_data_pool[CONFIG_MOTOR][CONFIG_LADRC1];
static __LocalLadrc1 *__local_ladrc1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_LADRC1) return 0;
    __LocalLadrc1 *self = &ladrc1_pool[motor][ch];
    self->data = &ladrc1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_LADRC2
static __LocalLadrc2 ladrc2_pool[CONFIG_MOTOR][CONFIG_LADRC2];
static __LocalLadrc2Data ladrc2_data_pool[CONFIG_MOTOR][CONFIG_LADRC2];
static __LocalLadrc2 *__local_ladrc2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_LADRC2) return 0;
    __LocalLadrc2 *self = &ladrc2_pool[motor][ch];
    self->data = &ladrc2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_SMC
static __LocalSmc smc_pool[CONFIG_MOTOR][CONFIG_SMC];
static __LocalSmcData smc_data_pool[CONFIG_MOTOR][CONFIG_SMC];
static __LocalSmc *__local_smc_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_SMC) return 0;
    __LocalSmc *self = &smc_pool[motor][ch];
    self->data = &smc_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_DPCC
static __LocalDpcc dpcc_pool[CONFIG_MOTOR][CONFIG_DPCC];
static __LocalDpccData dpcc_data_pool[CONFIG_MOTOR][CONFIG_DPCC];
static __LocalDpcc *__local_dpcc_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DPCC) return 0;
    __LocalDpcc *self = &dpcc_pool[motor][ch];
    self->data = &dpcc_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_PIR
static __LocalPir pir_pool[CONFIG_MOTOR][CONFIG_PIR];
static __LocalPirData pir_data_pool[CONFIG_MOTOR][CONFIG_PIR];
static __LocalPir *__local_pir_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_PIR) return 0;
    __LocalPir *self = &pir_pool[motor][ch];
    self->data = &pir_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_PID
static __LocalPid pid_pool[CONFIG_MOTOR][CONFIG_PID];
static __LocalPidData pid_data_pool[CONFIG_MOTOR][CONFIG_PID];
static __LocalPid *__local_pid_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_PID) return 0;
    __LocalPid *self = &pid_pool[motor][ch];
    self->data = &pid_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_PLL
static __LocalPll pll_pool[CONFIG_MOTOR][CONFIG_PLL];
static __LocalPllData pll_data_pool[CONFIG_MOTOR][CONFIG_PLL];
static __LocalPll *__local_pll_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_PLL) return 0;
    __LocalPll *self = &pll_pool[motor][ch];
    self->data = &pll_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_LPF1
static __LocalLpf1 lpf1_pool[CONFIG_MOTOR][CONFIG_LPF1];
static __LocalLpf1Data lpf1_data_pool[CONFIG_MOTOR][CONFIG_LPF1];
static __LocalLpf1 *__local_lpf1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_LPF1) return 0;
    __LocalLpf1 *self = &lpf1_pool[motor][ch];
    self->data = &lpf1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_LPF2
static __LocalLpf2 lpf2_pool[CONFIG_MOTOR][CONFIG_LPF2];
static __LocalLpf2Data lpf2_data_pool[CONFIG_MOTOR][CONFIG_LPF2];
static __LocalLpf2 *__local_lpf2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_LPF2) return 0;
    __LocalLpf2 *self = &lpf2_pool[motor][ch];
    self->data = &lpf2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_HPF1
static __LocalHpf1 hpf1_pool[CONFIG_MOTOR][CONFIG_HPF1];
static __LocalHpf1Data hpf1_data_pool[CONFIG_MOTOR][CONFIG_HPF1];
static __LocalHpf1 *__local_hpf1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_HPF1) return 0;
    __LocalHpf1 *self = &hpf1_pool[motor][ch];
    self->data = &hpf1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_HPF2
static __LocalHpf2 hpf2_pool[CONFIG_MOTOR][CONFIG_HPF2];
static __LocalHpf2Data hpf2_data_pool[CONFIG_MOTOR][CONFIG_HPF2];
static __LocalHpf2 *__local_hpf2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_HPF2) return 0;
    __LocalHpf2 *self = &hpf2_pool[motor][ch];
    self->data = &hpf2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_BPF1
static __LocalBpf1 bpf1_pool[CONFIG_MOTOR][CONFIG_BPF1];
static __LocalBpf1Data bpf1_data_pool[CONFIG_MOTOR][CONFIG_BPF1];
static __LocalBpf1 *__local_bpf1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_BPF1) return 0;
    __LocalBpf1 *self = &bpf1_pool[motor][ch];
    self->data = &bpf1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_BPF2
static __LocalBpf2 bpf2_pool[CONFIG_MOTOR][CONFIG_BPF2];
static __LocalBpf2Data bpf2_data_pool[CONFIG_MOTOR][CONFIG_BPF2];
static __LocalBpf2 *__local_bpf2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_BPF2) return 0;
    __LocalBpf2 *self = &bpf2_pool[motor][ch];
    self->data = &bpf2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_SOGI
static __LocalSogi sogi_pool[CONFIG_MOTOR][CONFIG_SOGI];
static __LocalSogiData sogi_data_pool[CONFIG_MOTOR][CONFIG_SOGI];
static __LocalSogi *__local_sogi_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_SOGI) return 0;
    __LocalSogi *self = &sogi_pool[motor][ch];
    self->data = &sogi_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_NF
static __LocalNf nf_pool[CONFIG_MOTOR][CONFIG_NF];
static __LocalNfData nf_data_pool[CONFIG_MOTOR][CONFIG_NF];
static __LocalNf *__local_nf_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_NF) return 0;
    __LocalNf *self = &nf_pool[motor][ch];
    self->data = &nf_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_TPNF
static __LocalTpnf tpnf_pool[CONFIG_MOTOR][CONFIG_TPNF];
static __LocalTpnfData tpnf_data_pool[CONFIG_MOTOR][CONFIG_TPNF];
static __LocalTpnf *__local_tpnf_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_TPNF) return 0;
    __LocalTpnf *self = &tpnf_pool[motor][ch];
    self->data = &tpnf_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_DOB
static __LocalDob dob_pool[CONFIG_MOTOR][CONFIG_DOB];
static __LocalDobData dob_data_pool[CONFIG_MOTOR][CONFIG_DOB];
static __LocalDob *__local_dob_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DOB) return 0;
    __LocalDob *self = &dob_pool[motor][ch];
    self->data = &dob_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_RLS
static __LocalRls rls_pool[CONFIG_MOTOR][CONFIG_RLS];
static __LocalRlsData rls_data_pool[CONFIG_MOTOR][CONFIG_RLS];
static __LocalRls *__local_rls_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_RLS) return 0;
    __LocalRls *self = &rls_pool[motor][ch];
    self->data = &rls_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_SMO
static __LocalSmo smo_pool[CONFIG_MOTOR][CONFIG_SMO];
static __LocalSmoData smo_data_pool[CONFIG_MOTOR][CONFIG_SMO];
static __LocalSmo *__local_smo_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_SMO) return 0;
    __LocalSmo *self = &smo_pool[motor][ch];
    self->data = &smo_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_NFO
static __LocalNfo nfo_pool[CONFIG_MOTOR][CONFIG_NFO];
static __LocalNfoData nfo_data_pool[CONFIG_MOTOR][CONFIG_NFO];
static __LocalNfo *__local_nfo_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_NFO) return 0;
    __LocalNfo *self = &nfo_pool[motor][ch];
    self->data = &nfo_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_AFO
static __LocalAfo afo_pool[CONFIG_MOTOR][CONFIG_AFO];
static __LocalAfoData afo_data_pool[CONFIG_MOTOR][CONFIG_AFO];
static __LocalAfo *__local_afo_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_AFO) return 0;
    __LocalAfo *self = &afo_pool[motor][ch];
    self->data = &afo_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_HFI
static __LocalHfi hfi_pool[CONFIG_MOTOR][CONFIG_HFI];
static __LocalHfiData hfi_data_pool[CONFIG_MOTOR][CONFIG_HFI];
static __LocalHfi *__local_hfi_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_HFI) return 0;
    __LocalHfi *self = &hfi_pool[motor][ch];
    self->data = &hfi_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_ROLO
static __LocalRolo rolo_pool[CONFIG_MOTOR][CONFIG_ROLO];
static __LocalRoloData rolo_data_pool[CONFIG_MOTOR][CONFIG_ROLO];
static __LocalRolo *__local_rolo_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_ROLO) return 0;
    __LocalRolo *self = &rolo_pool[motor][ch];
    self->data = &rolo_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_MRAS
static __LocalMras mras_pool[CONFIG_MOTOR][CONFIG_MRAS];
static __LocalMrasData mras_data_pool[CONFIG_MOTOR][CONFIG_MRAS];
static __LocalMras *__local_mras_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_MRAS) return 0;
    __LocalMras *self = &mras_pool[motor][ch];
    self->data = &mras_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_EKF
static __LocalEkf ekf_pool[CONFIG_MOTOR][CONFIG_EKF];
static __LocalEkfData ekf_data_pool[CONFIG_MOTOR][CONFIG_EKF];
static __LocalEkf *__local_ekf_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_EKF) return 0;
    __LocalEkf *self = &ekf_pool[motor][ch];
    self->data = &ekf_data_pool[motor][ch];
    return self;
}
#endif
// (分割线)------------------------------------------------------------------------
#if CONFIG_DELAY1
static __LocalDelay1 delay1_pool[CONFIG_MOTOR][CONFIG_DELAY1];
static __LocalDelay1Data delay1_data_pool[CONFIG_MOTOR][CONFIG_DELAY1];
static __LocalDelay1 *__local_delay1_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DELAY1) return 0;
    __LocalDelay1 *self = &delay1_pool[motor][ch];
    self->data = &delay1_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_DELAY2
static __LocalDelay2 delay2_pool[CONFIG_MOTOR][CONFIG_DELAY2];
static __LocalDelay2Data delay2_data_pool[CONFIG_MOTOR][CONFIG_DELAY2];
static __LocalDelay2 *__local_delay2_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DELAY2) return 0;
    __LocalDelay2 *self = &delay2_pool[motor][ch];
    self->data = &delay2_data_pool[motor][ch];
    return self;
}
#endif
#if CONFIG_DELAY3
static __LocalDelay3 delay3_pool[CONFIG_MOTOR][CONFIG_DELAY3];
static __LocalDelay3Data delay3_data_pool[CONFIG_MOTOR][CONFIG_DELAY3];
static __LocalDelay3 *__local_delay3_get(uint8_t motor, int ch){
    if (motor >= CONFIG_MOTOR || ch >= CONFIG_DELAY3) return 0;
    __LocalDelay3 *self = &delay3_pool[motor][ch];
    self->data = &delay3_data_pool[motor][ch];
    return self;
}
#endif
// (分割线)------------------------------------------------------------------------
static __LocalSine sine_pool[CONFIG_MOTOR];
__LocalSine *__local_sine_get(uint8_t motor){
    if (motor >= CONFIG_MOTOR) return 0;
    return &sine_pool[motor];
}
static __LocalCosine cosine_pool[CONFIG_MOTOR];
__LocalCosine *__local_cosine_get(uint8_t motor){
    if (motor >= CONFIG_MOTOR) return 0;
    return &cosine_pool[motor];
}
static __LocalSinCos sincos_pool[CONFIG_MOTOR];
__LocalSinCos *__local_sincos_get(uint8_t motor){
    if (motor >= CONFIG_MOTOR) return 0;
    return &sincos_pool[motor];
}
static __LocalTan tan_pool[CONFIG_MOTOR];
__LocalTan *__local_tan_get(uint8_t motor){
    if (motor >= CONFIG_MOTOR) return 0;
    return &tan_pool[motor];
}
static __LocalAtan atan_pool[CONFIG_MOTOR];
__LocalAtan *__local_atan_get(uint8_t motor){
    if (motor >= CONFIG_MOTOR) return 0;
    return &atan_pool[motor];
}

// ================================================================================
// 8.全局函数transfer初始化函数
// (初始化函数，拿指针)
void transfer_init_begin(Transfer *transfer, uint8_t id){
    int ch;

    (void)ch;
    if (transfer == 0){
        return;
    }

    #if CONFIG_TRANSFER1
    for (ch = 0; ch < CONFIG_TRANSFER1; ch++){
        transfer->transfer1_ch[ch] = __local_transfer1_get(id, ch);
    }
    #endif

    #if CONFIG_TRANSFER2
    for (ch = 0; ch < CONFIG_TRANSFER2; ch++){
        transfer->transfer2_ch[ch] = __local_transfer2_get(id, ch);
    }
    #endif

    #if CONFIG_TRANSFER3
    for (ch = 0; ch < CONFIG_TRANSFER3; ch++){
        transfer->transfer3_ch[ch] = __local_transfer3_get(id, ch);
    }
    #endif

    #if CONFIG_TRANSFER4
    for (ch = 0; ch < CONFIG_TRANSFER4; ch++){
        transfer->transfer4_ch[ch] = __local_transfer4_get(id, ch);
    }
    #endif

    #if CONFIG_TRANSFER5
    for (ch = 0; ch < CONFIG_TRANSFER5; ch++){
        transfer->transfer5_ch[ch] = __local_transfer5_get(id, ch);
    }
    #endif

    #if CONFIG_INTEGRATOR
    for (ch = 0; ch < CONFIG_INTEGRATOR; ch++){
        transfer->integrator_ch[ch] = __local_integrator_get(id, ch);
    }
    #endif

    #if CONFIG_DERIVATIVE
    for (ch = 0; ch < CONFIG_DERIVATIVE; ch++){
        transfer->derivative_ch[ch] = __local_derivative_get(id, ch);
    }
    #endif

    #if CONFIG_HALL
    for (ch = 0; ch < CONFIG_HALL; ch++){
        transfer->hall_ch[ch] = __local_hall_get(id, ch);
    }
    #endif

    #if CONFIG_LADRC1
    for (ch = 0; ch < CONFIG_LADRC1; ch++){
        transfer->ladrc1_ch[ch] = __local_ladrc1_get(id, ch);
    }
    #endif

    #if CONFIG_LADRC2
    for (ch = 0; ch < CONFIG_LADRC2; ch++){
        transfer->ladrc2_ch[ch] = __local_ladrc2_get(id, ch);
    }
    #endif

    #if CONFIG_SMC
    for (ch = 0; ch < CONFIG_SMC; ch++){
        transfer->smc_ch[ch] = __local_smc_get(id, ch);
    }
    #endif

    #if CONFIG_DPCC
    for (ch = 0; ch < CONFIG_DPCC; ch++){
        transfer->dpcc_ch[ch] = __local_dpcc_get(id, ch);
    }
    #endif

    #if CONFIG_PIR
    for (ch = 0; ch < CONFIG_PIR; ch++){
        transfer->pir_ch[ch] = __local_pir_get(id, ch);
    }
    #endif

    #if CONFIG_PID
    for (ch = 0; ch < CONFIG_PID; ch++){
        transfer->pid_ch[ch] = __local_pid_get(id, ch);
    }
    #endif

    #if CONFIG_PLL
    for (ch = 0; ch < CONFIG_PLL; ch++){
        transfer->pll_ch[ch] = __local_pll_get(id, ch);
    }
    #endif

    #if CONFIG_LPF1
    for (ch = 0; ch < CONFIG_LPF1; ch++){
        transfer->lpf1_ch[ch] = __local_lpf1_get(id, ch);
    }
    #endif

    #if CONFIG_LPF2
    for (ch = 0; ch < CONFIG_LPF2; ch++){
        transfer->lpf2_ch[ch] = __local_lpf2_get(id, ch);
    }
    #endif

    #if CONFIG_HPF1
    for (ch = 0; ch < CONFIG_HPF1; ch++){
        transfer->hpf1_ch[ch] = __local_hpf1_get(id, ch);
    }
    #endif

    #if CONFIG_HPF2
    for (ch = 0; ch < CONFIG_HPF2; ch++){
        transfer->hpf2_ch[ch] = __local_hpf2_get(id, ch);
    }
    #endif

    #if CONFIG_BPF1
    for (ch = 0; ch < CONFIG_BPF1; ch++){
        transfer->bpf1_ch[ch] = __local_bpf1_get(id, ch);
    }
    #endif

    #if CONFIG_BPF2
    for (ch = 0; ch < CONFIG_BPF2; ch++){
        transfer->bpf2_ch[ch] = __local_bpf2_get(id, ch);
    }
    #endif

    #if CONFIG_SOGI
    for (ch = 0; ch < CONFIG_SOGI; ch++){
        transfer->sogi_ch[ch] = __local_sogi_get(id, ch);
    }
    #endif

    #if CONFIG_NF
    for (ch = 0; ch < CONFIG_NF; ch++){
        transfer->nf_ch[ch] = __local_nf_get(id, ch);
    }
    #endif

    #if CONFIG_TPNF
    for (ch = 0; ch < CONFIG_TPNF; ch++){
        transfer->tpnf_ch[ch] = __local_tpnf_get(id, ch);
    }
    #endif

    #if CONFIG_DOB
    for (ch = 0; ch < CONFIG_DOB; ch++){
        transfer->dob_ch[ch] = __local_dob_get(id, ch);
    }
    #endif

    #if CONFIG_RLS
    for (ch = 0; ch < CONFIG_RLS; ch++){
        transfer->rls_ch[ch] = __local_rls_get(id, ch);
    }
    #endif

    #if CONFIG_SMO
    for (ch = 0; ch < CONFIG_SMO; ch++){
        transfer->smo_ch[ch] = __local_smo_get(id, ch);
    }
    #endif

    #if CONFIG_NFO
    for (ch = 0; ch < CONFIG_NFO; ch++){
        transfer->nfo_ch[ch] = __local_nfo_get(id, ch);
    }
    #endif

    #if CONFIG_AFO
    for (ch = 0; ch < CONFIG_AFO; ch++){
        transfer->afo_ch[ch] = __local_afo_get(id, ch);
    }
    #endif

    #if CONFIG_HFI
    for (ch = 0; ch < CONFIG_HFI; ch++){
        transfer->hfi_ch[ch] = __local_hfi_get(id, ch);
    }
    #endif

    #if CONFIG_ROLO
    for (ch = 0; ch < CONFIG_ROLO; ch++){
        transfer->rolo_ch[ch] = __local_rolo_get(id, ch);
    }
    #endif

    #if CONFIG_MRAS
    for (ch = 0; ch < CONFIG_MRAS; ch++){
        transfer->mras_ch[ch] = __local_mras_get(id, ch);
    }
    #endif

    #if CONFIG_EKF
    for (ch = 0; ch < CONFIG_EKF; ch++){
        transfer->ekf_ch[ch] = __local_ekf_get(id, ch);
    }
    #endif

    #if CONFIG_DELAY1
    for (ch = 0; ch < CONFIG_DELAY1; ch++){
        transfer->delay1_ch[ch] = __local_delay1_get(id, ch);
    }
    #endif

    #if CONFIG_DELAY2
    for (ch = 0; ch < CONFIG_DELAY2; ch++){
        transfer->delay2_ch[ch] = __local_delay2_get(id, ch);
    }
    #endif

    #if CONFIG_DELAY3
    for (ch = 0; ch < CONFIG_DELAY3; ch++){
        transfer->delay3_ch[ch] = __local_delay3_get(id, ch);
    }
    #endif

    transfer->sine = __local_sine_get(id);
    transfer->cosine = __local_cosine_get(id);
    transfer->sincos = __local_sincos_get(id);
    transfer->tan = __local_tan_get(id);
    transfer->atan = __local_atan_get(id);
}

// (初始化函数，功能模块初始化)
void transfer_init_end(Transfer *transfer){
    int ch;

    (void)ch;
    (void)__local_transfer1_init;
    (void)__local_transfer2_init;
    (void)__local_transfer3_init;
    (void)__local_transfer4_init;
    (void)__local_transfer5_init;
    (void)__local_integrator_init;
    (void)__local_derivative_init;
    (void)__local_hall_init;
    (void)__local_ladrc1_init;
    (void)__local_ladrc2_init;
    (void)__local_smc_init;
    (void)__local_dpcc_init;
    (void)__local_pir_init;
    (void)__local_pid_init;
    (void)__local_pll_init;
    (void)__local_lpf1_init;
    (void)__local_lpf2_init;
    (void)__local_hpf1_init;
    (void)__local_hpf2_init;
    (void)__local_bpf1_init;
    (void)__local_bpf2_init;
    (void)__local_sogi_init;
    (void)__local_nf_init;
    (void)__local_tpnf_init;
    (void)__local_dob_init;
    (void)__local_rls_init;
    (void)__local_smo_init;
    (void)__local_nfo_init;
    (void)__local_afo_init;
    (void)__local_hfi_init;
    (void)__local_rolo_init;
    (void)__local_mras_init;
    (void)__local_ekf_init;
    (void)__local_delay1_init;
    (void)__local_delay2_init;
    (void)__local_delay3_init;
    if (transfer == 0){
        return;
    }

    #if CONFIG_TRANSFER1
    for (ch = 0; ch < CONFIG_TRANSFER1; ch++){
        if (transfer->transfer1_ch[ch] != 0){
            __local_transfer1_init(transfer->transfer1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_TRANSFER2
    for (ch = 0; ch < CONFIG_TRANSFER2; ch++){
        if (transfer->transfer2_ch[ch] != 0){
            __local_transfer2_init(transfer->transfer2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_TRANSFER3
    for (ch = 0; ch < CONFIG_TRANSFER3; ch++){
        if (transfer->transfer3_ch[ch] != 0){
            __local_transfer3_init(transfer->transfer3_ch[ch]);
        }
    }
    #endif

    #if CONFIG_TRANSFER4
    for (ch = 0; ch < CONFIG_TRANSFER4; ch++){
        if (transfer->transfer4_ch[ch] != 0){
            __local_transfer4_init(transfer->transfer4_ch[ch]);
        }
    }
    #endif

    #if CONFIG_TRANSFER5
    for (ch = 0; ch < CONFIG_TRANSFER5; ch++){
        if (transfer->transfer5_ch[ch] != 0){
            __local_transfer5_init(transfer->transfer5_ch[ch]);
        }
    }
    #endif

    #if CONFIG_INTEGRATOR
    for (ch = 0; ch < CONFIG_INTEGRATOR; ch++){
        if (transfer->integrator_ch[ch] != 0){
            __local_integrator_init(transfer->integrator_ch[ch]);
        }
    }
    #endif

    #if CONFIG_DERIVATIVE
    for (ch = 0; ch < CONFIG_DERIVATIVE; ch++){
        if (transfer->derivative_ch[ch] != 0){
            __local_derivative_init(transfer->derivative_ch[ch]);
        }
    }
    #endif

    #if CONFIG_HALL
    for (ch = 0; ch < CONFIG_HALL; ch++){
        if (transfer->hall_ch[ch] != 0){
            __local_hall_init(transfer->hall_ch[ch]);
        }
    }
    #endif

    #if CONFIG_LADRC1
    for (ch = 0; ch < CONFIG_LADRC1; ch++){
        if (transfer->ladrc1_ch[ch] != 0){
            __local_ladrc1_init(transfer->ladrc1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_LADRC2
    for (ch = 0; ch < CONFIG_LADRC2; ch++){
        if (transfer->ladrc2_ch[ch] != 0){
            __local_ladrc2_init(transfer->ladrc2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_SMC
    for (ch = 0; ch < CONFIG_SMC; ch++){
        if (transfer->smc_ch[ch] != 0){
            __local_smc_init(transfer->smc_ch[ch]);
        }
    }
    #endif

    #if CONFIG_DPCC
    for (ch = 0; ch < CONFIG_DPCC; ch++){
        if (transfer->dpcc_ch[ch] != 0){
            __local_dpcc_init(transfer->dpcc_ch[ch]);
        }
    }
    #endif

    #if CONFIG_PIR
    for (ch = 0; ch < CONFIG_PIR; ch++){
        if (transfer->pir_ch[ch] != 0){
            __local_pir_init(transfer->pir_ch[ch]);
        }
    }
    #endif

    #if CONFIG_PID
    for (ch = 0; ch < CONFIG_PID; ch++){
        if (transfer->pid_ch[ch] != 0){
            __local_pid_init(transfer->pid_ch[ch]);
        }
    }
    #endif

    #if CONFIG_PLL
    for (ch = 0; ch < CONFIG_PLL; ch++){
        if (transfer->pll_ch[ch] != 0){
            __local_pll_init(transfer->pll_ch[ch]);
        }
    }
    #endif

    #if CONFIG_LPF1
    for (ch = 0; ch < CONFIG_LPF1; ch++){
        if (transfer->lpf1_ch[ch] != 0){
            __local_lpf1_init(transfer->lpf1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_LPF2
    for (ch = 0; ch < CONFIG_LPF2; ch++){
        if (transfer->lpf2_ch[ch] != 0){
            __local_lpf2_init(transfer->lpf2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_HPF1
    for (ch = 0; ch < CONFIG_HPF1; ch++){
        if (transfer->hpf1_ch[ch] != 0){
            __local_hpf1_init(transfer->hpf1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_HPF2
    for (ch = 0; ch < CONFIG_HPF2; ch++){
        if (transfer->hpf2_ch[ch] != 0){
            __local_hpf2_init(transfer->hpf2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_BPF1
    for (ch = 0; ch < CONFIG_BPF1; ch++){
        if (transfer->bpf1_ch[ch] != 0){
            __local_bpf1_init(transfer->bpf1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_BPF2
    for (ch = 0; ch < CONFIG_BPF2; ch++){
        if (transfer->bpf2_ch[ch] != 0){
            __local_bpf2_init(transfer->bpf2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_SOGI
    for (ch = 0; ch < CONFIG_SOGI; ch++){
        if (transfer->sogi_ch[ch] != 0){
            __local_sogi_init(transfer->sogi_ch[ch]);
        }
    }
    #endif

    #if CONFIG_NF
    for (ch = 0; ch < CONFIG_NF; ch++){
        if (transfer->nf_ch[ch] != 0){
            __local_nf_init(transfer->nf_ch[ch]);
        }
    }
    #endif

    #if CONFIG_TPNF
    for (ch = 0; ch < CONFIG_TPNF; ch++){
        if (transfer->tpnf_ch[ch] != 0){
            __local_tpnf_init(transfer->tpnf_ch[ch]);
        }
    }
    #endif

    #if CONFIG_DOB
    for (ch = 0; ch < CONFIG_DOB; ch++){
        if (transfer->dob_ch[ch] != 0){
            __local_dob_init(transfer->dob_ch[ch]);
        }
    }
    #endif

    #if CONFIG_RLS
    for (ch = 0; ch < CONFIG_RLS; ch++){
        if (transfer->rls_ch[ch] != 0){
            __local_rls_init(transfer->rls_ch[ch]);
        }
    }
    #endif

    #if CONFIG_SMO
    for (ch = 0; ch < CONFIG_SMO; ch++){
        if (transfer->smo_ch[ch] != 0){
            __local_smo_init(transfer->smo_ch[ch]);
        }
    }
    #endif

    #if CONFIG_NFO
    for (ch = 0; ch < CONFIG_NFO; ch++){
        if (transfer->nfo_ch[ch] != 0){
            __local_nfo_init(transfer->nfo_ch[ch]);
        }
    }
    #endif

    #if CONFIG_AFO
    for (ch = 0; ch < CONFIG_AFO; ch++){
        if (transfer->afo_ch[ch] != 0){
            __local_afo_init(transfer->afo_ch[ch]);
        }
    }
    #endif

    #if CONFIG_HFI
    for (ch = 0; ch < CONFIG_HFI; ch++){
        if (transfer->hfi_ch[ch] != 0){
            __local_hfi_init(transfer->hfi_ch[ch]);
        }
    }
    #endif

    #if CONFIG_ROLO
    for (ch = 0; ch < CONFIG_ROLO; ch++){
        if (transfer->rolo_ch[ch] != 0){
            __local_rolo_init(transfer->rolo_ch[ch]);
        }
    }
    #endif

    #if CONFIG_MRAS
    for (ch = 0; ch < CONFIG_MRAS; ch++){
        if (transfer->mras_ch[ch] != 0){
            __local_mras_init(transfer->mras_ch[ch]);
        }
    }
    #endif

    #if CONFIG_EKF
    for (ch = 0; ch < CONFIG_EKF; ch++){
        if (transfer->ekf_ch[ch] != 0){
            __local_ekf_init(transfer->ekf_ch[ch]);
        }
    }
    #endif

    #if CONFIG_USER0
        for (ch = 0; ch < CONFIG_USER0; ch++){
            userobservator_user0_init(&transfer->user0_ch[ch]);
        }
    #endif

    #if CONFIG_USER1
        for (ch = 0; ch < CONFIG_USER1; ch++){
            userobservator_user1_init(&transfer->user1_ch[ch]);
        }
    #endif

    #if CONFIG_USER2
        for (ch = 0; ch < CONFIG_USER2; ch++){
            userobservator_user2_init(&transfer->user2_ch[ch]);
        }
    #endif

    #if CONFIG_DELAY1
    for (ch = 0; ch < CONFIG_DELAY1; ch++){
        if (transfer->delay1_ch[ch] != 0){
            __local_delay1_init(transfer->delay1_ch[ch]);
        }
    }
    #endif

    #if CONFIG_DELAY2
    for (ch = 0; ch < CONFIG_DELAY2; ch++){
        if (transfer->delay2_ch[ch] != 0){
            __local_delay2_init(transfer->delay2_ch[ch]);
        }
    }
    #endif

    #if CONFIG_DELAY3
    for (ch = 0; ch < CONFIG_DELAY3; ch++){
        if (transfer->delay3_ch[ch] != 0){
            __local_delay3_init(transfer->delay3_ch[ch]);
        }
    }
    #endif
}
