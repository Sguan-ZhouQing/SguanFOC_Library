/* ===================================================================
 * 文件:     UnitLib_UserControl.c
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
#include "UnitLib_UserControl.h"

/* SguanFOC配置文件声明 */
#include "SguanFOC.h"
#include "Func_It.h"

// ================================================================================
// 1.局部静态函数的声明
static void __local_ready(float value);
static void __local_start(float value);
static void __local_standby(float value);
static void __local_speed(float value);
static void __local_position(float value);
static void __local_id(float value);
static void __local_iq(float value);
static void __local_ud(float value);
static void __local_uq(float value);

// ================================================================================
// 2.指令集hash字典的定义
// (hash_val串口指令字典)
__LocalMap usercontrol_dict[] = {
    {"Ready",       0, __local_ready},
    {"Start",       0, __local_start},
    {"Standby",     0, __local_standby},
    {"Ready",       0, __local_ready},
    {"Speed",       0, __local_speed},
    {"Position",    0, __local_position},
    {"Id",          0, __local_id},
    {"Iq",          0, __local_iq},
    {"Ud",          0, __local_ud},
    {"Uq",          0, __local_uq}
};

// (字典子集个数)
const uint8_t usercontrol_dict_count = 
    (uint8_t)(sizeof(usercontrol_dict) / sizeof(usercontrol_dict[0]));

// ================================================================================
// 3.局部静态函数__local的实现
// (指令处理回调函数Ready=xx?)
static void __local_ready(float value){
    // Write_your_usercontrol_code
    if (value >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_READY;
    }
}

// (指令处理回调函数Start=xx?)
static void __local_start(float value){
    // Write_your_usercontrol_code
    if (value >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_START;
    }
}

// (指令处理回调函数Standby=xx?)
static void __local_standby(float value){
    // Write_your_usercontrol_code
    if (value >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_STANDBY;
    }
}

// (指令处理回调函数Speed=xx?)
static void __local_speed(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.target_speed = value;
}

// (指令处理回调函数Position=xx?)
static void __local_position(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.target_position = value;
}

// (指令处理回调函数Id=xx?)
static void __local_id(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.target_id = value;
}

// (指令处理回调函数Iq=xx?)
static void __local_iq(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.target_iq = value;
}

// (指令处理回调函数Ud=xx?)
static void __local_ud(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.ud_in = value;
}

// (指令处理回调函数Uq=xx?)
static void __local_uq(float value){
    // Write_your_usercontrol_code
    sguanfoc[MAIN].foc.uq_in = value;
}

// ================================================================================
// 4.全局函数usercontrol自定义功能
// (用户串口各通道的发送内容)
void usercontrol_send_data(Printf *usercontrol){
    // Write_your_usercontrol_code
    usercontrol->fdata[0] = sguanfoc[MAIN].motorstatus.status;
    usercontrol->fdata[1] = sguanfoc[MAIN].foc.target_speed;
    usercontrol->fdata[2] = sguanfoc[MAIN].encoder.real_speed;
    usercontrol->fdata[3] = sguanfoc[MAIN].encoder.real_re;
    usercontrol->fdata[4] = sguanfoc[MAIN].encoder.real_position;
    usercontrol->fdata[5] = sguanfoc[MAIN].encoder.other_speed;
    usercontrol->fdata[6] = sguanfoc[MAIN].encoder.other_re;
    usercontrol->fdata[7] = sguanfoc[MAIN].foc.real_vbus;
    usercontrol->fdata[8] = g_Adc2_InjRaw[3]*0.01307f;
    usercontrol->fdata[9] = sguanfoc[MAIN].foc.uq_in;
}
