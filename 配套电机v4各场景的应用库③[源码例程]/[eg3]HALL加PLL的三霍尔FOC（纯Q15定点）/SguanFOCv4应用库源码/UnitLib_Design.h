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
#define MODE_NULL                           0x00    // (MODE)电压开环“霍尔”
#define MODE_HALL                           0x01    // (MODE)速度-电流环“霍尔”
// (分割线)------------------------------------------------------------------------
#define LPF_D                               0x00    // (LPF)D轴电流滤波
#define LPF_Q                               0x01    // (LPF)Q轴电流滤波
#define LPF_VBUS                            0x02    // (LPF)母线电压滤波
#define LPF_IS                              0x03    // (LPF)相电流峰值滤波
// (分割线)------------------------------------------------------------------------
#define PIR_D                               0x00    // (PIR)D轴电流闭环控制
#define PIR_Q                               0x01    // (PIR)Q轴电流闭环控制
// (分割线)------------------------------------------------------------------------
#define PID_VEL                             0x00    // (PID)机械角速度闭环控制
// (分割线)------------------------------------------------------------------------
#define PLL_OWN                             0x00    // (PLL)锁相环“编码器”
#define HALL_OWN                            0x00    // (HALL)霍尔编码器


#endif // UNITLIB_DESIGN_H
