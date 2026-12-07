/* ===================================================================
 * 文件:     Sguan_MotorStatus.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     1.Sguan固件库_电机状态（switch(status) 状态分发）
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
#include "Sguan_MotorStatus.h"

/* SguanFOC配置文件声明 */
#include "Zone_Driver.h"

// ================================================================================
// 1.内部宏定义与事件枚举
// ================================================================================
// (状态事件强转宏)
#define STATUS(x) ((uint8_t)(x))
#define EVENT(x)  ((uint8_t)(x))
#define RUN(x)    ((uint8_t)(x))

// (触发事件的枚举量)
//  注意：故障事件必须保持“过压…欠温 → fault0/1/2”的顺序，
//        并与 __LocalStatus 的故障段一一对应，才能用线性映射。
typedef enum{
    event_none = 0,                                 // (空)没有事件

    event_ready,                                    // (手动)用户触发准备
    event_start,                                    // (手动)用户触发启动
    event_next,                                     // (手动)用户触发下一步
    event_standby0,                                 // (手动)用户触发待机
    event_standby1,                                 // (自动)待机超时

    event_com,                                      // (自动)数值回到区间
    event_value_above,                              // (自动)数值高于区间
    event_value_below,                              // (自动)数值低于区间

    event_overvoltage,                              // (自动)过压
    event_undervoltage,                             // (自动)欠压
    event_overcurrent_moment,                       // (自动)瞬态过流
    event_overcurrent_stable,                       // (自动)稳态过流
    event_overtemp_motor,                           // (自动)电机过温
    event_undertemp_motor,                          // (自动)电机欠温
    event_overtemp_driver,                          // (自动)驱动过温
    event_undertemp_driver,                         // (自动)驱动欠温
    event_overtemp_pcb,                             // (自动)电路板过温
    event_undertemp_pcb,                            // (自动)电路板欠温
    event_fault0,                                   // (手动)未知错误0
    event_fault1,                                   // (手动)未知错误1
    event_fault2                                    // (手动)未知错误2
}__LocalEvent;

// ================================================================================
// 2.状态动作封装（把 driver_ops 的成员包成 (uint8_t id) 形式）
// ================================================================================
#define __LOCAL_ACTION(name) \
    static void __local_##name(uint8_t id){ driver_ops[id].name(); }

__LOCAL_ACTION(standby_loop)
__LOCAL_ACTION(ready_loop)
__LOCAL_ACTION(start_loop)
__LOCAL_ACTION(com_loop)
__LOCAL_ACTION(above_loop)
__LOCAL_ACTION(below_loop)
__LOCAL_ACTION(overvoltage_loop)
__LOCAL_ACTION(undervoltage_loop)
__LOCAL_ACTION(overcurrent_moment_loop)
__LOCAL_ACTION(overcurrent_stable_loop)
__LOCAL_ACTION(overtemp_motor_loop)
__LOCAL_ACTION(undertemp_motor_loop)
__LOCAL_ACTION(overtemp_driver_loop)
__LOCAL_ACTION(undertemp_driver_loop)
__LOCAL_ACTION(overtemp_pcb_loop)
__LOCAL_ACTION(undertemp_pcb_loop)
__LOCAL_ACTION(fault0_loop)
__LOCAL_ACTION(fault1_loop)
__LOCAL_ACTION(fault2_loop)

static void (*const __local_action_loop[])(uint8_t id) = {
    __local_standby_loop,               // status_standby

    __local_ready_loop,                 // status_ready_temp
    __local_ready_loop,                 // status_ready
    __local_ready_loop,                 // status_idle

    __local_start_loop,                 // status_start_temp
    __local_start_loop,                 // status_start0_idle
    __local_start_loop,                 // status_start1_vector
    __local_start_loop,                 // status_start2_current
    __local_start_loop,                 // status_start3_angle
    __local_com_loop,                   // status_com

    __local_above_loop,                 // status_value_above
    __local_below_loop,                 // status_value_below

    __local_overvoltage_loop,           // status_overvoltage
    __local_undervoltage_loop,          // status_undervoltage
    __local_overcurrent_moment_loop,    // status_overcurrent_moment
    __local_overcurrent_stable_loop,    // status_overcurrent_stable
    __local_overtemp_motor_loop,        // status_overtemp_motor
    __local_undertemp_motor_loop,       // status_undertemp_motor
    __local_overtemp_driver_loop,       // status_overtemp_driver
    __local_undertemp_driver_loop,      // status_undertemp_driver
    __local_overtemp_pcb_loop,          // status_overtemp_pcb
    __local_undertemp_pcb_loop,         // status_undertemp_pcb
    __local_fault0_loop,                // status_fault0
    __local_fault1_loop,                // status_fault1
    __local_fault2_loop                 // status_fault2
};

// ================================================================================
// 3.状态/错误码查询表
// ================================================================================
// (权益状态state查询表)
static const __LocalState status_to_state[] = {
    // ①.当前状态机(自变量)              ②.该状态机下对应的state权益状态
    [status_standby] =                  state_null,
    [status_ready_temp] =               state_null,
    [status_ready] =                    state_null,
    [status_idle] =                     state_permission0_idle,

    [status_start_temp] =               state_permission0_idle,
    [status_start0_idle] =              state_permission0_idle,
    [status_start1_vector] =            state_permission1_vector,
    [status_start2_current] =           state_permission2_current,
    [status_start3_angle] =             state_permission3_angle,
    [status_com] =                      state_permission4_com,

    [status_value_above] =              state_permission4_com,
    [status_value_below] =              state_permission4_com,

    [status_overvoltage] =              state_null,
    [status_undervoltage] =             state_null,
    [status_overcurrent_moment] =       state_null,
    [status_overcurrent_stable] =       state_null,
    [status_overtemp_motor] =           state_null,
    [status_undertemp_motor] =          state_null,
    [status_overtemp_driver] =          state_null,
    [status_undertemp_driver] =         state_null,
    [status_overtemp_pcb] =             state_null,
    [status_undertemp_pcb] =            state_null,
    [status_fault0] =                   state_null,
    [status_fault1] =                   state_null,
    [status_fault2] =                   state_null
};

// (故障状态→错误码查询表)
//  未列出的状态默认 0（正常状态），故障状态依次 0x01~0x0D。
static const uint8_t status_to_error[] = {
    [status_overvoltage] =              MOTORSTATUS_ERROR_OVERVOLTAGE,
    [status_undervoltage] =             MOTORSTATUS_ERROR_UNDERVOLTAGE,
    [status_overcurrent_moment] =       MOTORSTATUS_ERROR_OVERCURRENT_MOMENT,
    [status_overcurrent_stable] =       MOTORSTATUS_ERROR_OVERCURRENT_STABLE,
    [status_overtemp_motor] =           MOTORSTATUS_ERROR_OVERTEMP_MOTOR,
    [status_undertemp_motor] =          MOTORSTATUS_ERROR_UNDERTEMP_MOTOR,
    [status_overtemp_driver] =          MOTORSTATUS_ERROR_OVERTEMP_DRIVER,
    [status_undertemp_driver] =         MOTORSTATUS_ERROR_UNDERTEMP_DRIVER,
    [status_overtemp_pcb] =             MOTORSTATUS_ERROR_OVERTEMP_PCB,
    [status_undertemp_pcb] =            MOTORSTATUS_ERROR_UNDERTEMP_PCB,
    [status_fault0] =                   MOTORSTATUS_ERROR_FAULT0,
    [status_fault1] =                   MOTORSTATUS_ERROR_FAULT1,
    [status_fault2] =                   MOTORSTATUS_ERROR_FAULT2
};

// (查表函数)
static __LocalState __local_get_state(__LocalStatus status){
    if ((uint32_t)status >= sizeof(status_to_state)){
        return state_null;                          // 越界保护
    }
    return status_to_state[status];
}

static uint8_t __local_get_error(__LocalStatus status){
    if ((uint32_t)status >= sizeof(status_to_error)){
        return MOTORSTATUS_ERROR_ZERO;              // 越界保护
    }
    return status_to_error[status];
}

// ================================================================================
// 4.局部辅助函数
// ================================================================================
// (取手动标志：匹配则清零并返回 1)
static uint8_t __local_take_flag(MotorStatus *motorstatus, uint8_t run_flag){
    if (motorstatus->data.system_run_flag == run_flag){
        motorstatus->data.system_run_flag = 0;
        return 1;
    }
    return 0;
}

// (待机事件：手动 standby0 或 standby1 超时)
static uint8_t __local_standby(MotorStatus *motorstatus, uint32_t standby1_temp){
    if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_STANDBY))){
        return 1;
    }
    if (standby1_temp >= motorstatus->params.fault_tick_count){
        return 1;
    }
    return 0;
}

// (故障扫描A：硬件/温度故障，status_idle ~ status_value_below 可触发)
//  顺序即优先级，越靠前越优先。
static __LocalEvent __local_fault0_scan(MotorStatus *motorstatus,
                                        uint32_t overcurrent_stable_temp){
    if (motorstatus->data.vbus_real >= motorstatus->params.vbus_max){
        return event_overvoltage;
    }
    if (motorstatus->data.vbus_real <= motorstatus->params.vbus_min){
        return event_undervoltage;
    }
    if (motorstatus->data.is_real >= motorstatus->params.is_moment_max){
        return event_overcurrent_moment;
    }
    if ((motorstatus->data.is_real >= motorstatus->params.is_stable_max) &&
        (overcurrent_stable_temp >= motorstatus->params.is_tick_count)){
        return event_overcurrent_stable;
    }
    if (motorstatus->data.temp_motor_real >= motorstatus->params.temp_motor_max){
        return event_overtemp_motor;
    }
    if (motorstatus->data.temp_motor_real <= motorstatus->params.temp_motor_min){
        return event_undertemp_motor;
    }
    if (motorstatus->data.temp_driver_real >= motorstatus->params.temp_driver_max){
        return event_overtemp_driver;
    }
    if (motorstatus->data.temp_driver_real <= motorstatus->params.temp_driver_min){
        return event_undertemp_driver;
    }
    if (motorstatus->data.temp_pcb_real >= motorstatus->params.temp_pcb_max){
        return event_overtemp_pcb;
    }
    if (motorstatus->data.temp_pcb_real <= motorstatus->params.temp_pcb_min){
        return event_undertemp_pcb;
    }
    return event_none;
}

// (故障扫描B：手动 fault0/1/2，仅 status_com ~ status_value_below 可触发)
static __LocalEvent __local_fault1_scan(MotorStatus *motorstatus){
    if (motorstatus->data.fault_flag0){
        return event_fault0;
    }
    if (motorstatus->data.fault_flag1){
        return event_fault1;
    }
    if (motorstatus->data.fault_flag2){
        return event_fault2;
    }
    return event_none;
}

// (故障事件 → 故障状态：利用两段枚举顺序一致做线性映射)
#define __LOCAL_FAULT0_STATUS(e) \
    ((__LocalStatus)(status_overvoltage + ((e) - event_overvoltage)))
#define __LOCAL_FAULT1_STATUS(e) \
    ((__LocalStatus)(status_fault0 + ((e) - event_fault0)))

// (进入故障状态：切换、错误码、state、动作)
static void __local_fault_enter(MotorStatus *motorstatus, __LocalStatus status){
    motorstatus->status = status;
    motorstatus->error_code = __local_get_error(status);
    motorstatus->state = __local_get_state(status);

    motorstatus->last = status;
    __local_action_loop[status](motorstatus->params.motor_id);
}

// ================================================================================
// 5.全局函数motorstatus实现
// ================================================================================
// (就绪标志置位)
void motorstatus_ready_init(MotorStatus *motorstatus){
    motorstatus->data.system_run_flag = RUN(MOTORSTATUS_RUN_READY);
}

// (启动标志置位)
void motorstatus_start_init(MotorStatus *motorstatus){
    motorstatus->data.system_run_flag = RUN(MOTORSTATUS_RUN_START);
}

// (下一步标志置位)
void motorstatus_next_init(MotorStatus *motorstatus){
    motorstatus->data.system_run_flag = RUN(MOTORSTATUS_RUN_NEXT);
}

// (待机标志置位)
void motorstatus_standby_init(MotorStatus *motorstatus){
    motorstatus->data.system_run_flag = RUN(MOTORSTATUS_RUN_STANDBY);
}

// (状态机主循环)
void motorstatus_loop(MotorStatus *motorstatus){
    uint32_t standby1_temp;
    uint32_t overcurrent_stable_temp;
    SguanQ value_temp_max;
    SguanQ value_temp_min;
    __LocalEvent fault;

    // 1.通用量（每循环算一次，各状态共用）
    if (motorstatus->status < status_overvoltage){
        motorstatus->data.fault_tick_now = motorstatus->data.system_tick_now;
    }
    if (motorstatus->data.is_real < motorstatus->params.is_stable_max){
        motorstatus->data.is_tick_now = motorstatus->data.system_tick_now;
    }

    standby1_temp = motorstatus->data.system_tick_now -
                    motorstatus->data.fault_tick_now;

    value_temp_max = math_add(motorstatus->data.value_target,
                              motorstatus->params.value_interval);
    value_temp_min = math_sub(motorstatus->data.value_target,
                              motorstatus->params.value_interval);

    overcurrent_stable_temp = motorstatus->data.system_tick_now -
                              motorstatus->data.is_tick_now;

    // 2.故障优先（分两类）
    //   A.status_idle ~ status_value_below：10 个硬件/温度故障
    if ((motorstatus->status >= status_idle) &&
        (motorstatus->status <= status_value_below)){
        fault = __local_fault0_scan(motorstatus, overcurrent_stable_temp);
        if (fault != event_none){
            __local_fault_enter(motorstatus, __LOCAL_FAULT0_STATUS(fault));
            return;
        }
    }

    //   B.status_com ~ status_value_below：手动 fault0/1/2
    if ((motorstatus->status >= status_com) &&
        (motorstatus->status <= status_value_below)){
        fault = __local_fault1_scan(motorstatus);
        if (fault != event_none){
            // 手动故障标志用完清零，避免回到待机后再次触发
            if (fault == event_fault0){
                motorstatus->data.fault_flag0 = 0;
            } else if (fault == event_fault1){
                motorstatus->data.fault_flag1 = 0;
            } else if (fault == event_fault2){
                motorstatus->data.fault_flag2 = 0;
            }

            __local_fault_enter(motorstatus, __LOCAL_FAULT1_STATUS(fault));
            return;
        }
    }

    // 3.正常流程：switch(status) 状态分发
    //    每个 case 只检查该状态允许的事件，顺序即事件优先级。
    switch (motorstatus->status){

        case status_standby:
            // 待机：只等“准备”
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_READY))){
                motorstatus->status = status_ready_temp;
            }
            break;

        case status_ready_temp:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_ready;
            }
            break;

        case status_ready:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_idle;
            }
            break;

        case status_idle:
            // 顺序：start → standby0 → ready
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_START))){
                motorstatus->status = status_start_temp;
            } else if (__local_standby(motorstatus, standby1_temp)){
                motorstatus->status = status_standby;
            } else if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_READY))){
                motorstatus->status = status_ready;
            }
            break;

        case status_start_temp:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_start0_idle;
            }
            break;

        case status_start0_idle:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_start1_vector;
            }
            break;

        case status_start1_vector:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_start2_current;
            }
            break;

        case status_start2_current:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_start3_angle;
            }
            break;

        case status_start3_angle:
            if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_NEXT))){
                motorstatus->status = status_com;
            }
            break;

        case status_com:
            // 顺序：value_above → value_below → standby0 → ready
            if (motorstatus->data.value_real >= value_temp_max){
                motorstatus->status = status_value_above;
            } else if (motorstatus->data.value_real <= value_temp_min){
                motorstatus->status = status_value_below;
            } else if (__local_standby(motorstatus, standby1_temp)){
                motorstatus->status = status_standby;
            } else if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_READY))){
                motorstatus->status = status_ready;
            }
            break;

        case status_value_above:
            // 顺序：com → value_below → standby0 → ready
            if ((motorstatus->data.value_real < value_temp_max) &&
                (motorstatus->data.value_real > value_temp_min)){
                motorstatus->status = status_com;
            } else if (motorstatus->data.value_real <= value_temp_min){
                motorstatus->status = status_value_below;
            } else if (__local_standby(motorstatus, standby1_temp)){
                motorstatus->status = status_standby;
            } else if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_READY))){
                motorstatus->status = status_ready;
            }
            break;

        case status_value_below:
            // 顺序：com → value_above → standby0 → ready
            if ((motorstatus->data.value_real < value_temp_max) &&
                (motorstatus->data.value_real > value_temp_min)){
                motorstatus->status = status_com;
            } else if (motorstatus->data.value_real >= value_temp_max){
                motorstatus->status = status_value_above;
            } else if (__local_standby(motorstatus, standby1_temp)){
                motorstatus->status = status_standby;
            } else if (__local_take_flag(motorstatus, RUN(MOTORSTATUS_RUN_READY))){
                motorstatus->status = status_ready;
            }
            break;

        default:
            // status_overvoltage … status_fault2：故障状态只等“回待机”
            if (__local_standby(motorstatus, standby1_temp)){
                motorstatus->status = status_standby;
            }
            break;
    }

    // 4.重新初始化到 status_ready 时，错误码清零
    if (motorstatus->status == status_ready){
        motorstatus->error_code = MOTORSTATUS_ERROR_ZERO;
    }

    // 5.state 同步、记录并执行当前状态的动作
    motorstatus->state = __local_get_state(motorstatus->status);
    motorstatus->last = motorstatus->status;
    __local_action_loop[motorstatus->status](motorstatus->params.motor_id);
}
