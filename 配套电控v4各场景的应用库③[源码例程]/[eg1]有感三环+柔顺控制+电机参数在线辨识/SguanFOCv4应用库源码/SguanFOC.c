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
#include "UserMotor_Parameter.h"
#include "Zone_Driver.h"

// ================================================================================
// 1.局部宏定义设计与实现
// (Sguan清零宏，整体清零实例)
#define __LOCAL_ZERO_SGUAN(obj) \
    do{ \
        math_memset(&(obj)->method,          0, sizeof((obj)->method)); \
        math_memset(&(obj)->motorstatus.data,0, sizeof((obj)->motorstatus.data)); \
        math_memset(&(obj)->foc,             0, sizeof((obj)->foc)); \
        math_memset(&(obj)->encoder,         0, sizeof((obj)->encoder)); \
        math_memset(&(obj)->current,         0, sizeof((obj)->current)); \
    }while(0)

// (定义X基础宏)
#define __LOCAL_CONCAT(a, b) a##b
#define __LOCAL_EXPAND_MOTOR(n) __LOCAL_CONCAT(__LOCAL_LIST_, n)

#define __LOCAL_LIST_1  X(1)
#define __LOCAL_LIST_2  X(1) X(2)
#define __LOCAL_LIST_3  X(1) X(2) X(3)
#define __LOCAL_LIST_4  X(1) X(2) X(3) X(4)
#define __LOCAL_LIST_5  X(1) X(2) X(3) X(4) X(5)
#define __LOCAL_LIST_6  X(1) X(2) X(3) X(4) X(5) X(6)

// (定义MOTOR_LIST)
#define __LOCAL_MOTOR_LIST __LOCAL_EXPAND_MOTOR(CONFIG_MOTOR)

// (定义函数生成的宏)
#define __LOCAL_MAKE_MOTOR_FUNCS(n) \
    static void __local_high_loop_m##n(void); \
    static void __local_low_loop_m##n(void); \
    static void __local_master_loop_m##n(void); \
    \
    static void __local_high_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        if (p->motorstatus.state >= state_permission0_idle){ \
            main_high_idle_m##n(p); \
        } \
        if (p->motorstatus.state >= state_permission2_current){ \
            main_high_current_m##n(p); \
        } \
        if (p->motorstatus.state >= state_permission3_angle){ \
            main_high_angle_m##n(p); \
        } \
        if (p->motorstatus.state >= state_permission4_com){ \
            main_high_com_m##n(p); \
        } \
        if (p->motorstatus.state >= state_permission1_vector){ \
            main_high_vector_m##n(p); \
        } \
        if (((p->motorstatus.status == status_standby) || \
            (p->motorstatus.status >= status_overvoltage)) && \
            (p->motorstatus.counter == 1)){ \
            driver_ops[p->motorstatus.motor_id].stop_deinit(); \
            p->motorstatus.counter = 0; \
        } \
        if (((p->motorstatus.status > status_standby) && \
            (p->motorstatus.status < status_overvoltage)) && \
            (p->motorstatus.counter != 1)){ \
            p->motorstatus.counter = 1; \
        } \
        motorstatus_high_loop(&p->motorstatus); \
    } \
    static void __local_low_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        p->motorstatus.data.vbus_real = p->foc.real_vbus; \
        p->motorstatus.data.is_real = p->foc.real_is; \
        p->motorstatus.data.temp_motor_real = p->foc.real_temp_motor; \
        p->motorstatus.data.temp_driver_real = p->foc.real_temp_driver; \
        p->motorstatus.data.temp_pcb_real = p->foc.real_temp_pcb; \
        p->motorstatus.data.system_tick_now = driver_read_tick(); \
        main_low_value_m##n(p); \
        motorstatus_low_loop(&p->motorstatus); \
    } \
    static void __local_master_loop_m##n(void){ \
        SguanFoc *p = &sguanfoc[(n) -1]; \
        if (p->motorstatus.status == status_ready_temp){ \
            p->motorstatus.status = status_ready; \
            __LOCAL_ZERO_SGUAN(p); \
            transfer_init_begin(&p->transfer, p->motorstatus.motor_id); \
            parameter_control_settings_m##n(p); \
            transfer_init_end(&p->transfer); \
            main_master_ready_m##n(p); \
            driver_ops[p->motorstatus.motor_id].start_init(); \
            p->motorstatus.status = status_idle; \
        } \
        if (p->motorstatus.status == status_ready){ \
            p->motorstatus.status = status_idle; \
        } \
        if (p->motorstatus.status == status_start_temp){ \
            p->motorstatus.status = status_start0_idle; \
            main_master_idle_m##n(p); \
            p->motorstatus.status = status_start1_vector; \
            main_master_vector_m##n(p); \
            p->motorstatus.status = status_start2_current; \
            main_master_current_m##n(p); \
            p->motorstatus.status = status_start3_angle; \
            main_master_angle_m##n(p); \
            p->motorstatus.status = status_com; \
        } \
    }

// (生成所有电机函数的宏)
#define X(n) __LOCAL_MAKE_MOTOR_FUNCS(n)
__LOCAL_MOTOR_LIST
#undef X

// ================================================================================
// 2.全局结构体sguan的实例初始
// (结构体数组初始化)
SguanDebug sguandebug;
SguanFoc sguanfoc[CONFIG_MOTOR] = {
    #define X(n) { \
        .motorstatus.motor_id = (n) - 1,\
        .func_high_loop = __local_high_loop_m##n, \
        .func_low_loop = __local_low_loop_m##n, \
        .func_master_loop = __local_master_loop_m##n \
    },
    __LOCAL_MOTOR_LIST
    #undef X
};

// ================================================================================
// 3.全局函数sguanfoc的实现
// (主循环通信发送)
void sguanfoc_master_loop(void){
    static uint8_t count = 0;
    if (!count){
        driver_initial();
        printf_tx_init(&sguandebug.printf);
        printf_rx_init();
        count = 1;
    }    

    // tx_can通信打印调试
    if ((sguandebug.flag == SGUANFOC_DEBUG_CAN) || 
        (sguandebug.flag == SGUANFOC_DEBUG_ALL)){
        modbus_tx_loop(&sguandebug.modbus);
    }
    
    // tx_uart通信打印调试
    if ((sguandebug.flag == SGUANFOC_DEBUG_UART) || 
        (sguandebug.flag == SGUANFOC_DEBUG_ALL)){
        printf_tx_loop(&sguandebug.printf);
    }
}

// (rx_can通信接收)
void sguanfoc_modbus_loop(const uint8_t data[8]){
    modbus_rx_loop(&sguandebug.modbus, data);
}

// (rx_uart通信接收)
void sguanfoc_printf_loop(const uint8_t *data, uint16_t length){
    printf_rx_loop(data,length);
}
