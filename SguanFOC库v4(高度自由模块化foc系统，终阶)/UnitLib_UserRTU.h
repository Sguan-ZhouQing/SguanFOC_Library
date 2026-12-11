/* ===================================================================
 * 文件:     UnitLib_UserRTU.h
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_协议函数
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
#ifndef __UNITLIB_USERRTU_H
#define __UNITLIB_USERRTU_H

/* SguanFOC配置文件声明 */
#include "Sguan_Config.h"

// =================================================|==============================
// 1.全局用户定义RTU写区和读区
typedef enum{
    write_ready = 0,                                // (写)ready指令
    write_start,                                    // (写)start指令
    write_standby,                                  // (写)standby指令
    write_speed,                                    // (写)期望_机械角速度
    write_position,                                 // (写)期望_机械角度
    write_id,                                       // (写)期望_D轴电流
    write_iq,                                       // (写)期望_Q轴电流
    write_ud,                                       // (写)期望_D轴电压
    write_uq,                                       // (写)期望_Q轴电压

    // (分割线)-------------------------------------|-------------------------------
    userwrite_count                                 // (标志位)write区的个数
}UserWrite;

typedef enum{
    read_speed = userwrite_count,                   // (读)实际_机械角速度
    read_position,                                  // (读)实际_机械角度
    read_id,                                        // (读)实际_D轴电流
    read_iq,                                        // (读)实际_Q轴电流
    read_ud,                                        // (读)实际_D轴电压
    read_uq,                                        // (读)实际_Q轴电压
    read_status,                                    // (读)status电机状态机
    read_vbus,                                      // (读)vbus母线电压
    read_ibus,                                      // (读)ibus母线电流
    read_temp,                                      // (读)temp某温度

    // (分割线)-------------------------------------|-------------------------------
    userread_count                                  // (标志位)总区个数
}UserRead;

// =================================================|==============================
// 2.全局函数userrtu定义
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
void userrtu_set_data(void);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // UNITLIB_USERRTU_H
