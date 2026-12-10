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

// =================================================|==============================
typedef enum{
    write_ready = 0,                                // ()
    write_start,                                    // ()
    write_standby,                                  // ()
    write_speed,                                    // ()
    write_position,                                 // ()
    write_id,                                       // ()
    write_iq,                                       // ()
    write_ud,                                       // ()
    write_uq,                                       // ()

    // (分割线)-------------------------------------|-------------------------------
    userwrite_count                                 // ()
}UserWrite;

typedef enum{
    read_speed = userwrite_count,                   // ()
    read_position,                                  // ()
    read_id,                                        // ()
    read_iq,                                        // ()
    read_ud,                                        // ()
    read_uq,                                        // ()
    read_status,                                    // ()
    read_vbus,                                      // ()
    read_ibus,                                      // ()
    read_temp,                                      // ()

    // (分割线)-------------------------------------|-------------------------------
    userread_count                                  // ()
}UserRead;



#endif // UNITLIB_USERRTU_H
