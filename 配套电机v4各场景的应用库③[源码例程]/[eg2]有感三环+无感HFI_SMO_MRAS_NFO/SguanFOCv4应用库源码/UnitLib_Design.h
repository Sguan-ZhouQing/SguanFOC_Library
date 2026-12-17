/* ===================================================================
 * 文件:     UnitLib_Design.h
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_全局设计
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
#ifndef __UNITLIB_DESIGN_H
#define __UNITLIB_DESIGN_H

// =================================================|==============================
// 1.书写用户应用场景的Transfer和Method模块号数宏定义
#define MAIN                                0x00    // (MOTOR)电机1号
// (分割线)------------------------------------------------------------------------
#define MODE_NULL                           0x00    // (MODE)电压开环模式
#define MODE_CUR                            0x01    // (MODE)电流单闭环
#define MODE_VEL                            0x02    // (MODE)速度-电流环
#define MODE_POS                            0x03    // (MODE)三环位置环
#define MODE_VF                             0x04    // (MODE)VF角度开环
#define MODE_IF                             0x05    // (MODE)IF角度开环
#define MODE_HFI                            0x06    // (MODE)"无感"纯HFI电压开环
#define MODE_SMO                            0x07    // (MODE)"无感"VF切SMO
#define MODE_MRAS                           0x08    // (MODE)"无感"IF切MRAS
#define MODE_NFO                            0x09    // (MODE)"无感"纯NFO
// (分割线)------------------------------------------------------------------------
#define LPF_D                               0x00    // (LPF)D轴电流滤波
#define LPF_Q                               0x01    // (LPF)Q轴电流滤波
#define LPF_VEL                             0x02    // (LPF)机械角速度滤波“编码器”
#define LPF_VBUS                            0x03    // (LPF)母线电压滤波
#define LPF_IBUS                            0x04    // (LPF)母线电流滤波
#define LPF_IS                              0x05    // (LPF)相电流峰值滤波
#define LPF_OTHER                           0x06    // (LPF)电子角速度滤波“无感”
#define LPF_LTD                             0x07    // (LPF)无感期望速度LTD
#define LPF_SMO_0                           0x08    // (LPF)SMO反电动势alpha轴滤波
#define LPF_SMO_1                           0x09    // (LPF)SMO反电动势beta轴滤波
// (分割线)------------------------------------------------------------------------
#define PIR_D                               0x00    // (PIR)D轴电流比例谐振控制
#define PIR_Q                               0x01    // (PIR)Q轴电流比例谐振控制
// (分割线)------------------------------------------------------------------------
#define PID_VEL                             0x00    // (PID)机械角速度闭环控制
#define PID_POS                             0x01    // (PID)机械角度闭环控制
// (分割线)------------------------------------------------------------------------
#define PLL_OWN                             0x00    // (PLL)锁相环“编码器”
#define PLL_OTHER                           0x01    // (PLL)锁相环“无感”
#define SMO_OWN                             0x00    // (SMO)静止坐标系滑模观测器
#define NFO_OWN                             0x00    // (NFO)非线性磁链观测器
#define HFI_OWN                             0x00    // (HFI)同步坐标系高频正弦波注入
#define MRAS_OWN                            0x00    // (MRAS)模型参考自适应观测器
// (分割线)------------------------------------------------------------------------
#define BPF_OWN                             0x00    // (BPF)HFI相关
#define NF_D                                0x00    // (NF)HFI相关
#define NF_Q                                0x01    // (NF)HFI相关
// (分割线)------------------------------------------------------------------------
#define SGUANQ_VF_MIN                       0x00    // (SGUANQ)VF开环运行参数
#define SGUANQ_VF_K                         0x01    // (SGUANQ)VF开环运行参数
#define SGUANQ_IF_IQ                        0x02    // (SGUANQ)IF开环运行参数
#define SGUANQ_POS                          0x03    // (SGUANQ)位置环运行的速度最大值
#define SGUANQ_SW_OPEN                      0x04    // (SGUANQ)需切换的无感开启速度点
#define SGUANQ_SW_SPEED                     0x05    // (SGUANQ)无感切换点
#define SGUANQ_SMO_WC                       0x06    // (SGUANQ)SMO反电动势滤波wc最小值
#define SGUANQ_HFI_D_HIGH0                  0x07    // (SGUANQ)HFI高频信号D轴(积分)
#define SGUANQ_HFI_D_HIGH1                  0x08    // (SGUANQ)HFI高频信号D轴(积分)
#define SGUANQ_HFI_D_RAW                    0x09    // (SGUANQ)HFI高频信号D轴raw
#define SGUANQ_HFI_Q_RAW                    0x0A    // (SGUANQ)HFI高频信号Q轴raw
#define SGUANQ_HFI_ALPHA                    0x0B    // (SGUANQ)HFI注入alpha轴偏置
#define SGUANQ_HFI_BETA                     0x0C    // (SGUANQ)HFI注入beta轴偏置
#define SGUANQ_NFO_ID                       0x0D    // (SGUANQ)NFO注入电流
#define SGUANQ_ABS_SPEED                    0x0E    // (SGUANQ)“无感”存储速度绝对值
#define UINT8_HFI_NSD                       0x00    // (UINT8)HFI的电机极性辨识标志


#endif // UNITLIB_DESIGN_H
