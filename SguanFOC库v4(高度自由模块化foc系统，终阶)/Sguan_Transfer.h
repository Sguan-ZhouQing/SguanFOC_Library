/* ===================================================================
 * 文件:     Sguan_Transfer.h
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
#ifndef __SGUAN_TRANSFER_H
#define __SGUAN_TRANSFER_H

/* SguanFOC配置文件声明 */
#include "UnitLib_UserObservator.h"

// =================================================|==============================
// 1.半隐藏设计(声明)
//   In/Out/Params 结构体公开 —— 用户要直接读写（喂信号、配参数）
//   Data 为不透明类型 —— 运行状态定义在 Sguan_Transfer.c，外部不可见
//   块实例从 transfer_xxx_get() 获取（静态池），data 指针自动绑定
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTransfer1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTransfer1Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF num0;                                    // (系数)分子系数0
    SguanF num1;                                    // (系数)分子系数1

    SguanF den0;                                    // (系数)分母系数0
    SguanF den1;                                    // (系数)分母系数1

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTransfer1Params;

typedef struct __LocalTransfer1Data __LocalTransfer1Data;

typedef struct __LocalTransfer1{
    __LocalTransfer1In in;
    __LocalTransfer1Out out;
    __LocalTransfer1Params params;
    __LocalTransfer1Data *data;
}__LocalTransfer1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTransfer2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTransfer2Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF num0;                                    // (系数)分子系数0
    SguanF num1;                                    // (系数)分子系数1
    SguanF num2;                                    // (系数)分子系数2

    SguanF den0;                                    // (系数)分母系数0
    SguanF den1;                                    // (系数)分母系数1
    SguanF den2;                                    // (系数)分母系数2

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTransfer2Params;

typedef struct __LocalTransfer2Data __LocalTransfer2Data;

typedef struct __LocalTransfer2{
    __LocalTransfer2In in;
    __LocalTransfer2Out out;
    __LocalTransfer2Params params;
    __LocalTransfer2Data *data;
}__LocalTransfer2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTransfer3In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTransfer3Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF num0;                                    // (系数)分子系数0
    SguanF num1;                                    // (系数)分子系数1
    SguanF num2;                                    // (系数)分子系数2
    SguanF num3;                                    // (系数)分子系数3

    SguanF den0;                                    // (系数)分母系数0
    SguanF den1;                                    // (系数)分母系数1
    SguanF den2;                                    // (系数)分母系数2
    SguanF den3;                                    // (系数)分母系数3

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTransfer3Params;

typedef struct __LocalTransfer3Data __LocalTransfer3Data;

typedef struct __LocalTransfer3{
    __LocalTransfer3In in;
    __LocalTransfer3Out out;
    __LocalTransfer3Params params;
    __LocalTransfer3Data *data;
}__LocalTransfer3;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTransfer4In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTransfer4Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF num0;                                    // (系数)分子系数0
    SguanF num1;                                    // (系数)分子系数1
    SguanF num2;                                    // (系数)分子系数2
    SguanF num3;                                    // (系数)分子系数3
    SguanF num4;                                    // (系数)分子系数4

    SguanF den0;                                    // (系数)分母系数0
    SguanF den1;                                    // (系数)分母系数1
    SguanF den2;                                    // (系数)分母系数2
    SguanF den3;                                    // (系数)分母系数3
    SguanF den4;                                    // (系数)分母系数4

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTransfer4Params;

typedef struct __LocalTransfer4Data __LocalTransfer4Data;

typedef struct __LocalTransfer4{
    __LocalTransfer4In in;
    __LocalTransfer4Out out;
    __LocalTransfer4Params params;
    __LocalTransfer4Data *data;
}__LocalTransfer4;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTransfer5In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTransfer5Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF num0;                                    // (系数)分子系数0
    SguanF num1;                                    // (系数)分子系数1
    SguanF num2;                                    // (系数)分子系数2
    SguanF num3;                                    // (系数)分子系数3
    SguanF num4;                                    // (系数)分子系数4
    SguanF num5;                                    // (系数)分子系数5

    SguanF den0;                                    // (系数)分母系数0
    SguanF den1;                                    // (系数)分母系数1
    SguanF den2;                                    // (系数)分母系数2
    SguanF den3;                                    // (系数)分母系数3
    SguanF den4;                                    // (系数)分母系数4
    SguanF den5;                                    // (系数)分母系数5

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTransfer5Params;

typedef struct __LocalTransfer5Data __LocalTransfer5Data;

typedef struct __LocalTransfer5{
    __LocalTransfer5In in;
    __LocalTransfer5Out out;
    __LocalTransfer5Params params;
    __LocalTransfer5Data *data;
}__LocalTransfer5;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalIntegratorIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalIntegratorOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
}__LocalIntegratorParams;

typedef struct __LocalIntegratorData __LocalIntegratorData;

typedef struct __LocalIntegrator{
    __LocalIntegratorIn in;
    __LocalIntegratorOut out;
    __LocalIntegratorParams params;
    __LocalIntegratorData *data;
}__LocalIntegrator;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalDerivativeIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalDerivativeOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalDerivativeParams;

typedef struct __LocalDerivativeData __LocalDerivativeData;

typedef struct __LocalDerivative{
    __LocalDerivativeIn in;
    __LocalDerivativeOut out;
    __LocalDerivativeParams params;
    __LocalDerivativeData *data;
}__LocalDerivative;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    uint8_t gpio_a;                                 // (输入)霍尔A电平
    uint8_t gpio_b;                                 // (输入)霍尔B电平
    uint8_t gpio_c;                                 // (输入)霍尔C电平
}__LocalHallIn;

typedef struct{
    uint8_t sector;                                 // (输出)扇区号
}__LocalHallOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    SguanF hall_high;                               // (参数)霍尔上阈值
    SguanF hall_low;                                // (参数)霍尔下阈值

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalHallParams;

typedef struct __LocalHallData __LocalHallData;

typedef struct __LocalHall{
    __LocalHallIn in;
    __LocalHallOut out;
    __LocalHallParams params;
    __LocalHallData *data;
}__LocalHall;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ref;                                     // (输入)给定值
    SguanQ fbk;                                     // (输入)反馈值
}__LocalLadrc1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalLadrc1Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率
    SguanF b0;                                      // (参数)控制增益

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalLadrc1Params;

typedef struct __LocalLadrc1Data __LocalLadrc1Data;

typedef struct __LocalLadrc1{
    __LocalLadrc1In in;
    __LocalLadrc1Out out;
    __LocalLadrc1Params params;
    __LocalLadrc1Data *data;
}__LocalLadrc1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ref;                                     // (输入)给定值
    SguanQ fbk;                                     // (输入)反馈值
}__LocalLadrc2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalLadrc2Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率
    SguanF b0;                                      // (参数)控制增益

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalLadrc2Params;

typedef struct __LocalLadrc2Data __LocalLadrc2Data;

typedef struct __LocalLadrc2{
    __LocalLadrc2In in;
    __LocalLadrc2Out out;
    __LocalLadrc2Params params;
    __LocalLadrc2Data *data;
}__LocalLadrc2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ref;                                     // (输入)给定值
    SguanQ fbk;                                     // (输入)反馈值
}__LocalSmcIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalSmcOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    
    SguanF miu;                                     // (参数)滑模增益
    SguanF q;                                       // (参数)滑模系数
    SguanF c;                                       // (参数)滑模面系数
    SguanF gain;                                    // (参数)增益

    SguanF int_max;                                 // (参数)积分上限
    SguanF int_min;                                 // (参数)积分下限
}__LocalSmcParams;

typedef struct __LocalSmcData __LocalSmcData;

typedef struct __LocalSmc{
    __LocalSmcIn in;
    __LocalSmcOut out;
    __LocalSmcParams params;
    __LocalSmcData *data;
}__LocalSmc;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ id_ref;                                  // (输入)d轴电流给定
    SguanQ iq_ref;                                  // (输入)q轴电流给定
    SguanQ id_fbk;                                  // (输入)d轴电流反馈
    SguanQ iq_fbk;                                  // (输入)q轴电流反馈
    SguanQ we;                                      // (输入)电角速度
}__LocalDpccIn;

typedef struct{
    SguanQ ud;                                      // (输出)d轴电压
    SguanQ uq;                                      // (输出)q轴电压
}__LocalDpccOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限
}__LocalDpccParams;

typedef struct __LocalDpccData __LocalDpccData;

typedef struct __LocalDpcc{
    __LocalDpccIn in;
    __LocalDpccOut out;
    __LocalDpccParams params;
    __LocalDpccData *data;
}__LocalDpcc;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ref;                                     // (输入)给定值
    SguanQ fbk;                                     // (输入)反馈值
}__LocalPirIn;

typedef struct{
    SguanQ i_part;                                  // (输出)积分项
    SguanQ output;                                  // (输出)输出值
}__LocalPirOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    
    SguanF kp;                                      // (参数)比例增益
    SguanF ki;                                      // (参数)积分增益
    SguanF kr;                                      // (参数)谐振增益
    SguanF wr;                                      // (参数)阻尼角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限
    SguanF int_max;                                 // (参数)积分上限
    SguanF int_min;                                 // (参数)积分下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalPirParams;

typedef struct __LocalPirData __LocalPirData;

typedef struct __LocalPir{
    __LocalPirIn in;
    __LocalPirOut out;
    __LocalPirParams params;
    __LocalPirData *data;
}__LocalPir;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ref;                                     // (输入)给定值
    SguanQ fbk;                                     // (输入)反馈值
}__LocalPidIn;

typedef struct{
    SguanQ i_part;                                  // (输出)积分项
    SguanQ output;                                  // (输出)输出值
}__LocalPidOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    
    SguanF kp;                                      // (参数)比例增益
    SguanF ki;                                      // (参数)积分增益
    SguanF kd;                                      // (参数)微分增益
    SguanF wc;                                      // (参数)截止角频率

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限
    SguanF int_max;                                 // (参数)积分上限
    SguanF int_min;                                 // (参数)积分下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalPidParams;

typedef struct __LocalPidData __LocalPidData;

typedef struct __LocalPid{
    __LocalPidIn in;
    __LocalPidOut out;
    __LocalPidParams params;
    __LocalPidData *data;
}__LocalPid;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ error;                                   // (输入)相位误差
}__LocalPllIn;

typedef struct{
    SguanQ we;                                      // (输出)电角速度
    SguanQ re;                                      // (输出)电角度
}__LocalPllOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t is_position_mode;                       // (参数)位置模式标志
    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalPllParams;

typedef struct __LocalPllData __LocalPllData;

typedef struct __LocalPll{
    __LocalPllIn in;
    __LocalPllOut out;
    __LocalPllParams params;
    __LocalPllData *data;
}__LocalPll;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalLpf1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalLpf1Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalLpf1Params;

typedef struct __LocalLpf1Data __LocalLpf1Data;

typedef struct __LocalLpf1{
    __LocalLpf1In in;
    __LocalLpf1Out out;
    __LocalLpf1Params params;
    __LocalLpf1Data *data;
}__LocalLpf1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalLpf2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalLpf2Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalLpf2Params;

typedef struct __LocalLpf2Data __LocalLpf2Data;

typedef struct __LocalLpf2{
    __LocalLpf2In in;
    __LocalLpf2Out out;
    __LocalLpf2Params params;
    __LocalLpf2Data *data;
}__LocalLpf2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalHpf1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalHpf1Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalHpf1Params;

typedef struct __LocalHpf1Data __LocalHpf1Data;

typedef struct __LocalHpf1{
    __LocalHpf1In in;
    __LocalHpf1Out out;
    __LocalHpf1Params params;
    __LocalHpf1Data *data;
}__LocalHpf1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalHpf2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalHpf2Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalHpf2Params;

typedef struct __LocalHpf2Data __LocalHpf2Data;

typedef struct __LocalHpf2{
    __LocalHpf2In in;
    __LocalHpf2Out out;
    __LocalHpf2Params params;
    __LocalHpf2Data *data;
}__LocalHpf2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalBpf1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalBpf1Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc_low;                                  // (参数)低通截止角频率
    SguanF wc_high;                                 // (参数)高通截止角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalBpf1Params;

typedef struct __LocalBpf1Data __LocalBpf1Data;

typedef struct __LocalBpf1{
    __LocalBpf1In in;
    __LocalBpf1Out out;
    __LocalBpf1Params params;
    __LocalBpf1Data *data;
}__LocalBpf1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalBpf2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalBpf2Out;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wr;                                      // (参数)阻尼角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalBpf2Params;

typedef struct __LocalBpf2Data __LocalBpf2Data;

typedef struct __LocalBpf2{
    __LocalBpf2In in;
    __LocalBpf2Out out;
    __LocalBpf2Params params;
    __LocalBpf2Data *data;
}__LocalBpf2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalSogiIn;

typedef struct{
    SguanQ out_q;                                   // (输出)q轴输出
    SguanQ out_d;                                   // (输出)d轴输出
}__LocalSogiOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率
    SguanF zeta;                                    // (参数)阻尼比

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalSogiParams;

typedef struct __LocalSogiData __LocalSogiData;

typedef struct __LocalSogi{
    __LocalSogiIn in;
    __LocalSogiOut out;
    __LocalSogiParams params;
    __LocalSogiData *data;
}__LocalSogi;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalNfIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalNfOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wr;                                      // (参数)阻尼角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalNfParams;

typedef struct __LocalNfData __LocalNfData;

typedef struct __LocalNf{
    __LocalNfIn in;
    __LocalNfOut out;
    __LocalNfParams params;
    __LocalNfData *data;
}__LocalNf;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalTpnfIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTpnfOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wo;                                      // (参数)观测器/谐振角频率

    SguanF k1;                                      // (参数)增益1
    SguanF k2;                                      // (参数)增益2

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalTpnfParams;

typedef struct __LocalTpnfData __LocalTpnfData;

typedef struct __LocalTpnf{
    __LocalTpnfIn in;
    __LocalTpnfOut out;
    __LocalTpnfParams params;
    __LocalTpnfData *data;
}__LocalTpnf;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ iq;                                      // (输入)q轴电流
    SguanQ wm;                                      // (输入)机械角速度
}__LocalDobIn;

typedef struct{
    SguanQ fd;                                      // (输出)负载转矩
    SguanQ wm;                                      // (输出)机械角速度
}__LocalDobOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF k1;                                      // (参数)增益1
    SguanF k2;                                      // (参数)增益2

    uint8_t pn;                                     // (参数)极对数
    SguanF flux;                                    // (参数)永磁体磁链
    SguanF b;                                       // (参数)粘滞阻尼
    SguanF j;                                       // (参数)转动惯量

    SguanF out_fd_max;                              // (参数)负载估计上限
    SguanF out_fd_min;                              // (参数)负载估计下限
    SguanF out_wm_max;                              // (参数)转速估计上限
    SguanF out_wm_min;                              // (参数)转速估计下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalDobParams;

typedef struct __LocalDobData __LocalDobData;

typedef struct __LocalDob{
    __LocalDobIn in;
    __LocalDobOut out;
    __LocalDobParams params;
    __LocalDobData *data;
}__LocalDob;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ud;                                      // (输入)d轴电压
    SguanQ uq;                                      // (输入)q轴电压
    SguanQ id;                                      // (输入)d轴电流
    SguanQ iq;                                      // (输入)q轴电流
    SguanQ we;                                      // (输入)电角速度
}__LocalRlsIn;

typedef struct{
    SguanQ rs;                                      // (参数)定子电阻
    SguanQ ld;                                      // (参数)d轴电感
    SguanQ lq;                                      // (参数)q轴电感
}__LocalRlsOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF lambda;                                  // (参数)遗忘因子
    SguanF flux;                                    // (参数)永磁体磁链
    SguanF theta0[3];                               // (参数)参数初值(Rs,Ld,Lq)
    SguanF p0[3][3];                                // (参数)协方差矩阵初值
}__LocalRlsParams;

typedef struct __LocalRlsData __LocalRlsData;

typedef struct __LocalRls{
    __LocalRlsIn in;
    __LocalRlsOut out;
    __LocalRlsParams params;
    __LocalRlsData *data;
}__LocalRls;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ialpha;                                  // (输入)alpha轴电流
    SguanQ ibeta;                                   // (输入)beta轴电流
    SguanQ ualpha;                                  // (输入)alpha轴电压
    SguanQ ubeta;                                   // (输入)beta轴电压
    SguanQ we;                                      // (输入)电角速度
}__LocalSmoIn;

typedef struct{
    SguanQ e_alpha;                                 // (输出)alpha轴反电势
    SguanQ e_beta;                                  // (输出)beta轴反电势
}__LocalSmoOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感

    SguanF gain;                                    // (参数)增益

    SguanF out_max;                                 // (参数)输出上限
    SguanF out_min;                                 // (参数)输出下限
    SguanF int_max;                                 // (参数)积分上限
    SguanF int_min;                                 // (参数)积分下限

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalSmoParams;

typedef struct __LocalSmoData __LocalSmoData;

typedef struct __LocalSmo{
    __LocalSmoIn in;
    __LocalSmoOut out;
    __LocalSmoParams params;
    __LocalSmoData *data;
}__LocalSmo;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ialpha;                                  // (输入)alpha轴电流
    SguanQ ibeta;                                   // (输入)beta轴电流
    SguanQ ualpha;                                  // (输入)alpha轴电压
    SguanQ ubeta;                                   // (输入)beta轴电压
}__LocalNfoIn;

typedef struct{
    SguanQ sine_hat;                                // (输出)正弦估计
    SguanQ cosine_hat;                              // (输出)余弦估计
}__LocalNfoOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感
    SguanF flux;                                    // (参数)永磁体磁链

    SguanF gain;                                    // (参数)增益

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalNfoParams;

typedef struct __LocalNfoData __LocalNfoData;

typedef struct __LocalNfo{
    __LocalNfoIn in;
    __LocalNfoOut out;
    __LocalNfoParams params;
    __LocalNfoData *data;
}__LocalNfo;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ialpha;                                  // (输入)alpha轴电流
    SguanQ ibeta;                                   // (输入)beta轴电流
    SguanQ ualpha;                                  // (输入)alpha轴电压
    SguanQ ubeta;                                   // (输入)beta轴电压
}__LocalAfoIn;

typedef struct{
    SguanQ sine_hat;                                // (输出)正弦估计
    SguanQ cosine_hat;                              // (输出)余弦估计
}__LocalAfoOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wc;                                      // (参数)截止角频率

    SguanF rs;                                      // (参数)定子电阻
    SguanF lq;                                      // (参数)q轴电感
    SguanF flux;                                    // (参数)永磁体磁链

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalAfoParams;

typedef struct __LocalAfoData __LocalAfoData;

typedef struct __LocalAfo{
    __LocalAfoIn in;
    __LocalAfoOut out;
    __LocalAfoParams params;
    __LocalAfoData *data;
}__LocalAfo;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ in_iq;                                   // (输入)q轴高频电流
}__LocalHfiIn;

typedef struct{
    SguanQ out_ud;                                  // (输出)d轴注入电压
    SguanQ out_iq;                                  // (输出)解调后的q轴高频电流
}__LocalHfiOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期
    SguanF wr;                                      // (参数)阻尼角频率
    SguanF wh;                                      // (参数)注入角频率
    SguanF wo;                                      // (参数)观测器/谐振角频率

    SguanF k1;                                      // (参数)增益1
    SguanF k2;                                      // (参数)增益2

    SguanF gain;                                    // (参数)增益
    SguanF uh;                                      // (参数)注入电压幅值

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalHfiParams;

typedef struct __LocalHfiData __LocalHfiData;

typedef struct __LocalHfi{
    __LocalHfiIn in;
    __LocalHfiOut out;
    __LocalHfiParams params;
    __LocalHfiData *data;
}__LocalHfi;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ualpha;                                  // (输入)alpha轴电压
    SguanQ ubeta;                                   // (输入)beta轴电压
    SguanQ ialpha;                                  // (输入)alpha轴电流
    SguanQ ibeta;                                   // (输入)beta轴电流
    SguanQ we;                                      // (输入)电角速度
}__LocalRoloIn;

typedef struct{
    SguanQ valpha;                                  // (输出)alpha轴反电势估计
    SguanQ vbeta;                                   // (输出)beta轴反电势估计
}__LocalRoloOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感

    SguanF gain;                                    // (参数)增益

    uint8_t recalculate_total_flag;                 // (标志)参数变更后重算标志
}__LocalRoloParams;

typedef struct __LocalRoloData __LocalRoloData;

typedef struct __LocalRolo{
    __LocalRoloIn in;
    __LocalRoloOut out;
    __LocalRoloParams params;
    __LocalRoloData *data;
}__LocalRolo;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ id;                                      // (输入)d轴电流
    SguanQ iq;                                      // (输入)q轴电流
    SguanQ ud;                                      // (输入)d轴电压
    SguanQ uq;                                      // (输入)q轴电压
}__LocalMrasIn;

typedef struct{
    SguanQ we;                                      // (输出)电角速度
    SguanQ theta;                                   // (输出)电角度
}__LocalMrasOut;

typedef struct{
    SguanF t;                                       // (参数)采样周期

    SguanF kp;                                      // (参数)比例增益
    SguanF ki;                                      // (参数)积分增益
    SguanF wc;                                      // (参数)截止角频率

    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感
    SguanF flux;                                    // (参数)永磁体磁链
}__LocalMrasParams;

typedef struct __LocalMrasData __LocalMrasData;

typedef struct __LocalMras{
    __LocalMrasIn in;
    __LocalMrasOut out;
    __LocalMrasParams params;
    __LocalMrasData *data;
}__LocalMras;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ ualpha;                                  // (输入)alpha轴电压
    SguanQ ubeta;                                   // (输入)beta轴电压
    SguanQ ialpha;                                  // (输入)alpha轴电流
    SguanQ ibeta;                                   // (输入)beta轴电流
}__LocalEkfIn;

typedef struct{
    SguanQ we;                                      // (输出)电角速度
    SguanQ theta;                                   // (输出)电角度
}__LocalEkfOut;

typedef struct{
    SguanF rs;                                      // (参数)定子电阻
    SguanF ld;                                      // (参数)d轴电感
    SguanF lq;                                      // (参数)q轴电感
    SguanF flux;                                    // (参数)永磁体磁链
    SguanF t;                                       // (参数)采样周期
    SguanF q[4][4];                                 // (参数)过程噪声协方差
    SguanF r;                                       // (参数)测量噪声协方差
    SguanF x0[4];                                   // (参数)初始状态
    SguanF p0[4][4];                                // (参数)协方差矩阵初值
}__LocalEkfParams;

typedef struct __LocalEkfData __LocalEkfData;

typedef struct __LocalEkf{
    __LocalEkfIn in;
    __LocalEkfOut out;
    __LocalEkfParams params;
    __LocalEkfData *data;
}__LocalEkf;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalDelay1In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalDelay1Out;

typedef struct __LocalDelay1Data __LocalDelay1Data;

typedef struct __LocalDelay1{
    __LocalDelay1In in;
    __LocalDelay1Out out;
    __LocalDelay1Data *data;
}__LocalDelay1;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalDelay2In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalDelay2Out;

typedef struct __LocalDelay2Data __LocalDelay2Data;

typedef struct __LocalDelay2{
    __LocalDelay2In in;
    __LocalDelay2Out out;
    __LocalDelay2Data *data;
}__LocalDelay2;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalDelay3In;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalDelay3Out;

typedef struct __LocalDelay3Data __LocalDelay3Data;

typedef struct __LocalDelay3{
    __LocalDelay3In in;
    __LocalDelay3Out out;
    __LocalDelay3Data *data;
}__LocalDelay3;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalSineIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalSineOut;

typedef struct __LocalSine{
    __LocalSineIn in;
    __LocalSineOut out;
}__LocalSine;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalCosineIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalCosineOut;

typedef struct __LocalCosine{
    __LocalCosineIn in;
    __LocalCosineOut out;
}__LocalCosine;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
}__LocalSinCosIn;

typedef struct{
    SguanQ sine;                                    // (输出)注入正弦值
    SguanQ cosine;                                  // (输出)注入余弦值
}__LocalSinCosOut;

typedef struct __LocalSinCos{
    __LocalSinCosIn in;
    __LocalSinCosOut out;
}__LocalSinCos;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
    SguanQ base;                                    // (输入)基准值
}__LocalTanIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalTanOut;

typedef struct __LocalTan{
    __LocalTanIn in;
    __LocalTanOut out;
}__LocalTan;
// (分割线)-----------------------------------------|-------------------------------
typedef struct{
    SguanQ input;                                   // (输入)输入值
    SguanQ base;                                    // (输入)基准值
}__LocalAtanIn;

typedef struct{
    SguanQ output;                                  // (输出)输出值
}__LocalAtanOut;

typedef struct __LocalAtan{
    __LocalAtanIn in;
    __LocalAtanOut out;
}__LocalAtan;

// =================================================|==============================
// 2.全局结构体Transfer定义
typedef struct{
    #if CONFIG_TRANSFER1 // 典型一阶传递函数
    __LocalTransfer1 *transfer1_ch[CONFIG_TRANSFER1];
    #endif // CONFIG_TRANSFER1

    #if CONFIG_TRANSFER2 // 典型二阶传递函数
    __LocalTransfer2 *transfer2_ch[CONFIG_TRANSFER2];
    #endif // CONFIG_TRANSFER2

    #if CONFIG_TRANSFER3 // 典型三阶传递函数
    __LocalTransfer3 *transfer3_ch[CONFIG_TRANSFER3];
    #endif // CONFIG_TRANSFER3

    #if CONFIG_TRANSFER4 // 典型四阶传递函数
    __LocalTransfer4 *transfer4_ch[CONFIG_TRANSFER4];
    #endif // CONFIG_TRANSFER4

    #if CONFIG_TRANSFER5 // 典型五阶传递函数
    __LocalTransfer5 *transfer5_ch[CONFIG_TRANSFER5];
    #endif // CONFIG_TRANSFER5

    #if CONFIG_INTEGRATOR // 积分器
    __LocalIntegrator *integrator_ch[CONFIG_INTEGRATOR];
    #endif // CONFIG_INTEGRATOR

    #if CONFIG_DERIVATIVE // 微分器
    __LocalDerivative *derivative_ch[CONFIG_DERIVATIVE];
    #endif // CONFIG_DERIVATIVE

    #if CONFIG_HALL // 霍尔编码器
    __LocalHall *hall_ch[CONFIG_HALL];
    #endif // CONFIG_HALL

    #if CONFIG_LADRC1 // 一阶线性自适应抗干扰控制
    __LocalLadrc1 *ladrc1_ch[CONFIG_LADRC1];
    #endif // CONFIG_LADRC1

    #if CONFIG_LADRC2 // 二阶线性自适应抗干扰控制
    __LocalLadrc2 *ladrc2_ch[CONFIG_LADRC2];
    #endif // CONFIG_LADRC2

    #if CONFIG_SMC // 传统指数型趋近率的滑模控制
    __LocalSmc *smc_ch[CONFIG_SMC];
    #endif // CONFIG_SMC

    #if CONFIG_DPCC // 增量式电流预测控制
    __LocalDpcc *dpcc_ch[CONFIG_DPCC];
    #endif // CONFIG_DPCC

    #if CONFIG_PIR // 比例积分谐振调节器
    __LocalPir *pir_ch[CONFIG_PIR];
    #endif // CONFIG_PIR

    #if CONFIG_PID // 传统闭环控制器
    __LocalPid *pid_ch[CONFIG_PID];
    #endif // CONFIG_PID

    #if CONFIG_PLL // 开环锁相环
    __LocalPll *pll_ch[CONFIG_PLL];
    #endif // CONFIG_PLL

    #if CONFIG_LPF1 // 一阶低通滤波器
    __LocalLpf1 *lpf1_ch[CONFIG_LPF1];
    #endif // CONFIG_LPF1

    #if CONFIG_LPF2 // 二阶低通滤波器
    __LocalLpf2 *lpf2_ch[CONFIG_LPF2];
    #endif // CONFIG_LPF2

    #if CONFIG_HPF1 // 一阶高通滤波器
    __LocalHpf1 *hpf1_ch[CONFIG_HPF1];
    #endif // CONFIG_HPF1

    #if CONFIG_HPF2 // 二阶高通滤波器
    __LocalHpf2 *hpf2_ch[CONFIG_HPF2];
    #endif // CONFIG_HPF2

    #if CONFIG_BPF1 // 带通滤波器"一阶低通和高通串联"
    __LocalBpf1 *bpf1_ch[CONFIG_BPF1];
    #endif // CONFIG_BPF1

    #if CONFIG_BPF2 // 带通滤波器"典型二阶系统改型"
    __LocalBpf2 *bpf2_ch[CONFIG_BPF2];
    #endif // CONFIG_BPF2

    #if CONFIG_SOGI // 广义积分器"典型二阶系统改型"
    __LocalSogi *sogi_ch[CONFIG_SOGI];
    #endif // CONFIG_BPF2

    #if CONFIG_NF // 陷波滤波器"典型二阶系统改型"
    __LocalNf *nf_ch[CONFIG_NF];
    #endif // CONFIG_NF

    #if CONFIG_TPNF // 陷波滤波器"三参数陷波滤波器"
    __LocalTpnf *tpnf_ch[CONFIG_TPNF];
    #endif // CONFIG_TPNF

    #if CONFIG_DOB // 超螺旋滑模扰动观测器
    __LocalDob *dob_ch[CONFIG_DOB];
    #endif // CONFIG_DOB

    #if CONFIG_RLS // 电机参数在线辨识观测器
    __LocalRls *rls_ch[CONFIG_RLS];
    #endif // CONFIG_RLS

    #if CONFIG_SMO // "无感"滑模观测器
    __LocalSmo *smo_ch[CONFIG_SMO];
    #endif // CONFIG_SMO

    #if CONFIG_NFO // "无感"非线性磁链观测器
    __LocalNfo *nfo_ch[CONFIG_NFO];
    #endif // CONFIG_NFO

    #if CONFIG_AFO // "无感"电压电流互补磁链观测器
    __LocalAfo *afo_ch[CONFIG_AFO];
    #endif // CONFIG_AFO

    #if CONFIG_HFI // "无感"高频正弦波注入
    __LocalHfi *hfi_ch[CONFIG_HFI];
    #endif // CONFIG_HFI

    #if CONFIG_ROLO // "无感"降阶龙伯格观测器
    __LocalRolo *rolo_ch[CONFIG_ROLO];
    #endif // CONFIG_ROLO

    #if CONFIG_MRAS // "无感"模型参考自适应观测器
    __LocalMras *mras_ch[CONFIG_MRAS];
    #endif // CONFIG_MRAS

    #if CONFIG_EKF // "无感"扩展卡尔曼滤波
    __LocalEkf *ekf_ch[CONFIG_EKF];
    #endif // CONFIG_EKF

    // (分割线)-------------------------------------|------------------------------
    #if CONFIG_USER0 // 用户自己观测器其一
    UserObservator0 user0_ch[CONFIG_USER0];
    #endif // CONFIG_USER0

    #if CONFIG_USER1 // 用户自己观测器其二
    UserObservator1 user1_ch[CONFIG_USER1];
    #endif // CONFIG_USER1

    #if CONFIG_USER2 // 用户自己观测器其三
    UserObservator2 user2_ch[CONFIG_USER2];
    #endif // CONFIG_USER2

    // (分割线)-------------------------------------|------------------------------
    #if CONFIG_DELAY1 // 延时函数"延时一拍"
    __LocalDelay1 *delay1_ch[CONFIG_DELAY1];
    #endif // CONFIG_DELAY1

    #if CONFIG_DELAY2 // 延时函数"延时两拍"
    __LocalDelay2 *delay2_ch[CONFIG_DELAY2];
    #endif // CONFIG_DELAY2

    #if CONFIG_DELAY3 // 延时函数"延时三拍"
    __LocalDelay3 *delay3_ch[CONFIG_DELAY3];
    #endif // CONFIG_DELAY3

    // (分割线)-------------------------------------|------------------------------
    __LocalSine *sine;                              // 正弦发生器
    __LocalCosine *cosine;                          // 余弦发生器
    __LocalSinCos *sincos;                          // 正余弦发生器
    __LocalTan *tan;                                // 正切求解器
    __LocalAtan *atan;                              // 反正切求解器
}Transfer;

// =================================================|==============================
// 3.全局函数init和loop(声明)
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
void transfer_transfer1_loop(__LocalTransfer1 *transfer);
void transfer_transfer2_loop(__LocalTransfer2 *transfer);
void transfer_transfer3_loop(__LocalTransfer3 *transfer);
void transfer_transfer4_loop(__LocalTransfer4 *transfer);
void transfer_transfer5_loop(__LocalTransfer5 *transfer);
void transfer_integrator_loop(__LocalIntegrator *integrator);
void transfer_derivative_loop(__LocalDerivative *derivative);
void transfer_hall_loop(__LocalHall *hall);
void transfer_ladrc1_loop(__LocalLadrc1 *ladrc);
void transfer_ladrc2_loop(__LocalLadrc2 *ladrc);
void transfer_smc_loop(__LocalSmc *smc);
void transfer_dpcc_loop(__LocalDpcc *dpcc);
void transfer_pir_loop(__LocalPir *pir);
void transfer_pid_loop(__LocalPid *pid);
void transfer_pll_loop(__LocalPll *pll);
void transfer_lpf1_loop(__LocalLpf1 *lpf);
void transfer_lpf2_loop(__LocalLpf2 *lpf);
void transfer_hpf1_loop(__LocalHpf1 *hpf);
void transfer_hpf2_loop(__LocalHpf2 *hpf);
void transfer_bpf1_loop(__LocalBpf1 *bpf);
void transfer_bpf2_loop(__LocalBpf2 *bpf);
void transfer_sogi_loop(__LocalSogi *sogi);
void transfer_nf_loop(__LocalNf *nf);
void transfer_tpnf_loop(__LocalTpnf *tpnf);
void transfer_dob_loop(__LocalDob *dob);
void transfer_rls_loop(__LocalRls *rls);
void transfer_smo_loop(__LocalSmo *smo);
void transfer_nfo_loop(__LocalNfo *nfo);
void transfer_afo_loop(__LocalAfo *afo);
void transfer_hfi_loop(__LocalHfi *hfi);
void transfer_rolo_loop(__LocalRolo *rolo);
void transfer_mras_loop(__LocalMras *mras);
void transfer_ekf_loop(__LocalEkf *ekf);
// (分割线)------------------------------------------------------------------------
void transfer_user0_loop(UserObservator0 *user);
void transfer_user1_loop(UserObservator1 *user);
void transfer_user2_loop(UserObservator2 *user);
// (分割线)------------------------------------------------------------------------
void transfer_delay1_loop(__LocalDelay1 *delay);
void transfer_delay2_loop(__LocalDelay2 *delay);
void transfer_delay3_loop(__LocalDelay3 *delay);
// (分割线)------------------------------------------------------------------------
void transfer_sine_loop(__LocalSine *sine);
void transfer_cosine_loop(__LocalCosine *cosine);
void transfer_sincos_loop(__LocalSinCos *sincos);
void transfer_tan_loop(__LocalTan *tan);
void transfer_atan_loop(__LocalAtan *atan);
// (分割线)------------------------------------------------------------------------
void transfer_init_begin(Transfer *transfer, uint8_t id);
void transfer_init_end(Transfer *transfer);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // SGUAN_TRANSFER_H
