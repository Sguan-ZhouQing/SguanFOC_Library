/* ===================================================================
 * 文件:     UnitLib_UserObservator.h
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_调试函数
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
#ifndef __UNITLIB_USEROBSERVATOR_H
#define __UNITLIB_USEROBSERVATOR_H

/* SguanFOC配置文件声明 */
#include "Sguan_Config.h"

// ================================================================================
// 1.用户自己观测器的结构体定义
typedef struct{
    // Write_your_observator_code
    SguanQ in;
}__LocalUser0In;

typedef struct{
    // Write_your_observator_code
    SguanQ out;
}__LocalUser0Out;

typedef struct{
    // Write_your_observator_code
    SguanQ params;
}__LocalUser0Params;

typedef struct{
    // Write_your_observator_code
    SguanQ data;
}__LocalUser0Data;

typedef struct{
    __LocalUser0In in;
    __LocalUser0Out out;
    __LocalUser0Params params;
    __LocalUser0Data data;
}UserObservator0;
// (分割线)-------------------------------------------------------------------------
typedef struct{
    // Write_your_observator_code
    SguanQ in;
}__LocalUser1In;

typedef struct{
    // Write_your_observator_code
    SguanQ out;
}__LocalUser1Out;

typedef struct{
    // Write_your_observator_code
    SguanQ params;
}__LocalUser1Params;

typedef struct{
    // Write_your_observator_code
    SguanQ data;
}__LocalUser1Data;

typedef struct{
    __LocalUser1In in;
    __LocalUser1Out out;
    __LocalUser1Params params;
    __LocalUser1Data data;
}UserObservator1;
// (分割线)-------------------------------------------------------------------------
typedef struct{
    // Write_your_observator_code
    SguanQ in;
}__LocalUser2In;

typedef struct{
    // Write_your_observator_code
    SguanQ out;
}__LocalUser2Out;

typedef struct{
    // Write_your_observator_code
    SguanQ params;
}__LocalUser2Params;

typedef struct{
    // Write_your_observator_code
    SguanQ data;
}__LocalUser2Data;

typedef struct{
    __LocalUser2In in;
    __LocalUser2Out out;
    __LocalUser2Params params;
    __LocalUser2Data data;
}UserObservator2;

// ================================================================================
// 2.用户自己观测器的函数声明
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
void userobservator_user0_init(UserObservator0 *user);
void userobservator_user0_loop(UserObservator0 *user);
void userobservator_user1_init(UserObservator1 *user);
void userobservator_user1_loop(UserObservator1 *user);
void userobservator_user2_init(UserObservator2 *user);
void userobservator_user2_loop(UserObservator2 *user);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // UNITLIB_USEROBSERVATOR_H
