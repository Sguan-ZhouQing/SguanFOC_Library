/* ===================================================================
 * 文件:     Sguan_Method.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     1.Sguan固件库_方式方法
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
#include "Sguan_Method.h"

// ================================================================================
// 1.全局函数method实现
// (D轴电流前馈量)
SguanQ method_current_d(
    SguanQ we,
    SguanQ iq,
    SguanQ lq){
    return math_mul(math_mul(we,lq), -iq);
}

// (Q轴电流前馈量)
SguanQ method_current_q(
    SguanQ we,
    SguanQ id,
    SguanQ ld,
    SguanQ flux){
    return math_mul(math_add(math_mul(ld,id),flux), we);
}

// (转速环速度前馈量)
SguanQ method_velocity(
    SguanQ speed,
    SguanQ ba){
    return math_mul(speed, ba);
}

// (扰动观测器前馈量)
SguanQ method_dob(
    SguanQ fd,
    SguanQ pn,
    SguanQ flux){
    return math_div(fd*2, math_mul(pn*3, flux));
}
