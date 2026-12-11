/* ===================================================================
 * 文件:     UnitLib_Main.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_(应用)算法核心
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
#include "UnitLib_main.h"

/* SguanFOC配置文件声明 */
#include "UserMotor_Parameter.h"
#include "Zone_Driver.h"

// ================================================================================
// 1.电机1号的内部处理逻辑
// ([high_loop]空闲中...仅PWM开启)
void main_high_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([high_loop]矢量开启...PWM开启、矢量合成)
void main_high_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([high_loop]电流计算开始...PWM开启、矢量合成、电流计算)
void main_high_current_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([high_loop]角度计算开始...PWM开启、矢量合成、电流计算、角度计算)
void main_high_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([high_loop]控制器运算开始...PWM开启、矢量合成、电流计算、角度计算、控制器)
void main_high_com_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// (分割线)-------------------------------------------------------------------------
// ([low_loop]状态机变量输入的数值)
void main_low_value_m1(SguanFoc *sguan){
    // Write_your_main_code
    sguan->motorstatus.data.value_real = sguan->encoder.real_speed;
    sguan->motorstatus.data.value_target = sguan->foc.speed_in;
}

// (分割线)-------------------------------------------------------------------------
// ([master_loop]驱动器PWM开启之前)
void main_master_ready_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]驱动器PWM开启后)
void main_master_idle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM开启、矢量合成开启)
void main_master_vector_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM开启、矢量合成开启、电流计算开启)
void main_master_current_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ([master_loop]PWM、矢量、电流、角度计算开启...但控制器还未开启)
void main_master_angle_m1(SguanFoc *sguan){
    // Write_your_main_code
}

// ================================================================================
// 2.电机2号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_TWO
void main_high_idle_m2(SguanFoc *sguan){ }
void main_high_vector_m2(SguanFoc *sguan){ }
void main_high_current_m2(SguanFoc *sguan){ }
void main_high_angle_m2(SguanFoc *sguan){ }
void main_high_com_m2(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m2(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m2(SguanFoc *sguan){ }
void main_master_idle_m2(SguanFoc *sguan){ }
void main_master_vector_m2(SguanFoc *sguan){ }
void main_master_current_m2(SguanFoc *sguan){ }
void main_master_angle_m2(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 3.电机3号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_THREE
void main_high_idle_m3(SguanFoc *sguan){ }
void main_high_vector_m3(SguanFoc *sguan){ }
void main_high_current_m3(SguanFoc *sguan){ }
void main_high_angle_m3(SguanFoc *sguan){ }
void main_high_com_m3(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m3(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m3(SguanFoc *sguan){ }
void main_master_idle_m3(SguanFoc *sguan){ }
void main_master_vector_m3(SguanFoc *sguan){ }
void main_master_current_m3(SguanFoc *sguan){ }
void main_master_angle_m3(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 4.电机4号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FOUR
void main_high_idle_m4(SguanFoc *sguan){ }
void main_high_vector_m4(SguanFoc *sguan){ }
void main_high_current_m4(SguanFoc *sguan){ }
void main_high_angle_m4(SguanFoc *sguan){ }
void main_high_com_m4(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m4(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m4(SguanFoc *sguan){ }
void main_master_idle_m4(SguanFoc *sguan){ }
void main_master_vector_m4(SguanFoc *sguan){ }
void main_master_current_m4(SguanFoc *sguan){ }
void main_master_angle_m4(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 5.电机5号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_FIVE
void main_high_idle_m5(SguanFoc *sguan){ }
void main_high_vector_m5(SguanFoc *sguan){ }
void main_high_current_m5(SguanFoc *sguan){ }
void main_high_angle_m5(SguanFoc *sguan){ }
void main_high_com_m5(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m5(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m5(SguanFoc *sguan){ }
void main_master_idle_m5(SguanFoc *sguan){ }
void main_master_vector_m5(SguanFoc *sguan){ }
void main_master_current_m5(SguanFoc *sguan){ }
void main_master_angle_m5(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

// ================================================================================
// 6.电机6号的内部处理逻辑
#if CONFIG_MOTOR>SGUANFOC_MOTOR_SIX
void main_high_idle_m6(SguanFoc *sguan){ }
void main_high_vector_m6(SguanFoc *sguan){ }
void main_high_current_m6(SguanFoc *sguan){ }
void main_high_angle_m6(SguanFoc *sguan){ }
void main_high_com_m6(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_low_value_m6(SguanFoc *sguan){ }
// (分割线)-------------------------------------------------------------------------
void main_master_ready_m6(SguanFoc *sguan){ }
void main_master_idle_m6(SguanFoc *sguan){ }
void main_master_vector_m6(SguanFoc *sguan){ }
void main_master_current_m6(SguanFoc *sguan){ }
void main_master_angle_m(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR
