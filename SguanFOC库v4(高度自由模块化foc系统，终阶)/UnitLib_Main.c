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

void main_high_loop_m1(SguanFoc *sguan){
    if (sguan->motorstatus.state >= status_initializing){
        
    }

    if (sguan->motorstatus.state >= status_start0_current){
        
    }

    if (sguan->motorstatus.state >= status_start1_angle){
        
    }

    if (sguan->motorstatus.state >= status_idle){
        
    }
}

void main_master_loop_m1(SguanFoc *sguan){
    if (sguan->motorstatus.state == status_ready){
        
    }

    if (sguan->motorstatus.state == status_initializing){
        
    }
}

#if CONFIG_MOTOR>SGUANFOC_MOTOR_TWO
void main_high_loop_m2(SguanFoc *sguan){ }
void main_master_loop_m2(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_THREE
void main_high_loop_m3(SguanFoc *sguan){ }
void main_master_loop_m3(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_FOUR
void main_high_loop_m4(SguanFoc *sguan){ }
void main_master_loop_m4(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_FIVE
void main_high_loop_m5(SguanFoc *sguan){ }
void main_master_loop_m5(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_SIX
void main_high_loop_m6(SguanFoc *sguan){ }
void main_master_loop_m6(SguanFoc *sguan){ }
#endif // CONFIG_MOTOR
