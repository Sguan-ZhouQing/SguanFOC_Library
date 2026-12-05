/* ===================================================================
 * 文件:     SguanFOC.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     1.Sguan固件库_(固件)算法核心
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
#include "SguanFOC.h"

/* SguanFOC配置文件声明 */
#include "UnitLib_Main.h"
#include "Zone_Driver.h"

// 1.先定义基础宏
#define __LOCAL_CONCAT(a, b) a##b
#define __LOCAL_EXPAND_MOTOR(n) __LOCAL_CONCAT(__LOCAL_LIST_, n)

#define __LOCAL_LIST_1  X(1)
#define __LOCAL_LIST_2  X(1) X(2)
#define __LOCAL_LIST_3  X(1) X(2) X(3)
#define __LOCAL_LIST_4  X(1) X(2) X(3) X(4)
#define __LOCAL_LIST_5  X(1) X(2) X(3) X(4) X(5)
#define __LOCAL_LIST_6  X(1) X(2) X(3) X(4) X(5) X(6)

// 2.定义 MOTOR_LIST
#define __LOCAL_MOTOR_LIST __LOCAL_EXPAND_MOTOR(CONFIG_MOTOR)

// 3.定义函数生成宏
#define __LOCAL_MAKE_MOTOR_FUNCS(n) \
    static void __local_high_loop_m##n(void); \
    static void __local_low_loop_m##n(void); \
    static void __local_master_loop_m##n(void); \
    \
    static void __local_high_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        main_high_loop_m##n(p); \
    } \
    static void __local_low_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        p->motorstatus.data.value_real = p->encoder.real_speed; \
        p->motorstatus.data.value_target = p->foc.speed_in; \
        p->motorstatus.data.vbus_real = p->foc.real_vbus; \
        p->motorstatus.data.is_real = p->foc.real_is; \
        p->motorstatus.data.temp_motor_real = p->foc.real_temp_motor; \
        p->motorstatus.data.temp_driver_real = p->foc.real_temp_driver; \
        p->motorstatus.data.temp_pcb_real = p->foc.real_temp_pcb; \
        p->motorstatus.data.system_tick_now = driver_read_tick(); \
        p->motorstatus.data.system_run_flag = p->run; \
        motorstatus_loop(&p->motorstatus); \
    } \
    static void __local_master_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        main_master_loop_m##n(p); \
    }

// 4.生成所有电机函数
#define X(n) __LOCAL_MAKE_MOTOR_FUNCS(n)
__LOCAL_MOTOR_LIST
#undef X

// 5.结构体数组初始化
SguanFoc sguanfoc[CONFIG_MOTOR] = {
    #define X(n) { \
        .id = (n) - 1, \
        .func_high_loop = __local_high_loop_m##n, \
        .func_low_loop = __local_low_loop_m##n, \
        .func_master_loop = __local_master_loop_m##n \
    },
    __LOCAL_MOTOR_LIST
    #undef X
};

void sguanfoc_master_loop(void){

}

void sguanfoc_printf_loop(uint8_t *data, uint16_t length){

}

void sguanfoc_modbus_loop(uint8_t *data, uint16_t length){

}