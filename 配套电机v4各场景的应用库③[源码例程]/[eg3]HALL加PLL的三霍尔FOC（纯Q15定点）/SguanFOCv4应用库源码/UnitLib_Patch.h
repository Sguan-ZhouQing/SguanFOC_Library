/* ===================================================================
 * 文件:     UnitLib___Local.h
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
#ifndef __UNITLIB___Local_H
#define __UNITLIB___Local_H

/* SguanFOC配置文件声明 */
#include "Sguan_Transfer.h"

// =================================================|==============================
// 1.补丁的结构体定义
#if VALUE_MODE_MATH>=VALUE_MODE_Q15
struct __LocalTransfer1Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalTransfer2Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalTransfer3Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalTransfer4Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalTransfer5Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalIntegratorData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalDerivativeData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalHallData{
    SguanQ hall_a;                                  // (状态)霍尔A滤波值
    SguanQ hall_b;                                  // (状态)霍尔B滤波值
    SguanQ hall_c;                                  // (状态)霍尔C滤波值

    SguanQ hall_high;                               // (参数)霍尔上阈值
    SguanQ hall_low;                                // (参数)霍尔下阈值

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
};

struct __LocalLadrc1Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalLadrc2Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalSmcData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalDpccData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalPirData{
    SguanQ t;                                       // (参数)采样周期
    SguanQ kp;                                      // (参数)比例增益
    SguanQ ki;                                      // (参数)积分增益
    int kp_n;                                       // (增益)kp的2幂基值指数
    int ki_n;                                       // (增益)ki的2幂基值指数

    SguanQ input;                                   // (状态)输入误差

    SguanQ out_max;                                 // (参数)输出上限
    SguanQ out_min;                                 // (参数)输出下限
    SguanQ int_max;                                 // (参数)积分上限
    SguanQ int_min;                                 // (参数)积分下限

    int32_t i_acc_q30;                              // (状态)Q15电流积分值，低15位为小数
    uint8_t integralfrozen_flag;                    // (状态)积分冻结标志
};

struct __LocalPidData{
    SguanQ t;                                       // (参数)采样周期
    SguanQ kp;                                      // (参数)比例增益
    SguanQ ki;                                      // (参数)积分增益
    int kp_n;                                       // (增益)kp的2幂基值指数
    int ki_n;                                       // (增益)ki的2幂基值指数

    SguanQ input;                                   // (状态)输入误差

    SguanQ out_max;                                 // (参数)输出上限
    SguanQ out_min;                                 // (参数)输出下限
    SguanQ int_max;                                 // (参数)积分上限
    SguanQ int_min;                                 // (参数)积分下限

    int32_t i_acc_q30;                              // (状态)Q15电流积分值，低15位为小数
    uint8_t integralfrozen_flag;                    // (状态)积分冻结标志
};

struct __LocalPllData{
    SguanQ t;                                       // (参数)采样周期
    SguanQ kp;                                      // (参数)比例增益
    SguanQ ki;                                      // (参数)积分增益

    SguanQ io;                                      // (状态)积分累加值

    int kp_n;                                       // (增益)kp的2幂基值指数
    int ki_n;                                       // (增益)ki的2幂基值指数

    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
};

struct __LocalLpf1Data{
    SguanQ gain;                                    // (系数)滤波增益
    SguanQ complement_gain;                         // (系数)互补增益
};

struct __LocalLpf2Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalHpf1Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalHpf2Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalBpf1Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalBpf2Data{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalSogiData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalNfData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalTpnfData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalDobData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalRlsData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalSmoData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalNfoData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalAfoData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalHfiData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalRoloData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalMrasData{
    SguanQ data;                                    // (data)临时占位数值
};

struct __LocalEkfData{
    SguanQ data;                                    // (data)临时占位数值
};
#endif // VALUE_MODE_MATH

// ================================================================================
// 2.定点运算补丁函数的声明
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
void patch_transfer1_init(__LocalTransfer1 *transfer);
void patch_transfer2_init(__LocalTransfer2 *transfer);
void patch_transfer3_init(__LocalTransfer3 *transfer);
void patch_transfer4_init(__LocalTransfer4 *transfer);
void patch_transfer5_init(__LocalTransfer5 *transfer);
void patch_integrator_init(__LocalIntegrator *integrator);
void patch_derivative_init(__LocalDerivative *derivative);
void patch_hall_init(__LocalHall *hall);
void patch_ladrc1_init(__LocalLadrc1 *ladrc);
void patch_ladrc2_init(__LocalLadrc2 *ladrc);
void patch_smc_init(__LocalSmc *smc);
void patch_dpcc_init(__LocalDpcc *dpcc);
void patch_pir_init(__LocalPir *pir);
void patch_pid_init(__LocalPid *pid);
void patch_pll_init(__LocalPll *pll);
void patch_lpf1_init(__LocalLpf1 *lpf);
void patch_lpf2_init(__LocalLpf2 *lpf);
void patch_hpf1_init(__LocalHpf1 *hpf);
void patch_hpf2_init(__LocalHpf2 *hpf);
void patch_bpf1_init(__LocalBpf1 *bpf);
void patch_bpf2_init(__LocalBpf2 *bpf);
void patch_sogi_init(__LocalSogi *sogi);
void patch_nf_init(__LocalNf *nf);
void patch_tpnf_init(__LocalTpnf *tpnf);
void patch_dob_init(__LocalDob *dob);
void patch_rls_init(__LocalRls *rls);
void patch_smo_init(__LocalSmo *smo);
void patch_nfo_init(__LocalNfo *nlfo);
void patch_afo_init(__LocalAfo *vcfo);
void patch_hfi_init(__LocalHfi *hfi);
void patch_rolo_init(__LocalRolo *rolo);
void patch_mras_init(__LocalMras *mras);
void patch_ekf_init(__LocalEkf *ekf);
// (分割线)------------------------------------------------------------------------
void patch_transfer1_loop(__LocalTransfer1 *transfer);
void patch_transfer2_loop(__LocalTransfer2 *transfer);
void patch_transfer3_loop(__LocalTransfer3 *transfer);
void patch_transfer4_loop(__LocalTransfer4 *transfer);
void patch_transfer5_loop(__LocalTransfer5 *transfer);
void patch_integrator_loop(__LocalIntegrator *integrator);
void patch_derivative_loop(__LocalDerivative *derivative);
void patch_hall_loop(__LocalHall *hall);
void patch_ladrc1_loop(__LocalLadrc1 *ladrc);
void patch_ladrc2_loop(__LocalLadrc2 *ladrc);
void patch_smc_loop(__LocalSmc *smc);
void patch_dpcc_loop(__LocalDpcc *dpcc);
void patch_pir_loop(__LocalPir *pir);
void patch_pid_loop(__LocalPid *pid);
void patch_pll_loop(__LocalPll *pll);
void patch_lpf1_loop(__LocalLpf1 *lpf);
void patch_lpf2_loop(__LocalLpf2 *lpf);
void patch_hpf1_loop(__LocalHpf1 *hpf);
void patch_hpf2_loop(__LocalHpf2 *hpf);
void patch_bpf1_loop(__LocalBpf1 *bpf);
void patch_bpf2_loop(__LocalBpf2 *bpf);
void patch_sogi_loop(__LocalSogi *sogi);
void patch_nf_loop(__LocalNf *nf);
void patch_tpnf_loop(__LocalTpnf *tpnf);
void patch_dob_loop(__LocalDob *dob);
void patch_rls_loop(__LocalRls *rls);
void patch_smo_loop(__LocalSmo *smo);
void patch_nfo_loop(__LocalNfo *nlfo);
void patch_afo_loop(__LocalAfo *vcfo);
void patch_hfi_loop(__LocalHfi *hfi);
void patch_rolo_loop(__LocalRolo *rolo);
void patch_mras_loop(__LocalMras *mras);
void patch_ekf_loop(__LocalEkf *ekf);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // UNITLIB___Local_H
