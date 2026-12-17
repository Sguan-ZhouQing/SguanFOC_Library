/* ===================================================================
 * 文件:     SguanFOC.h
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
#ifndef __SGUANFOC_H
#define __SGUANFOC_H

/* SguanFOC配置文件声明 */
#include "Sguan_Method.h"                           // (方式方法)
#include "Sguan_Modbus.h"                           // (通信协议)
#include "Sguan_MotorStatus.h"                      // (电机状态)
#include "Sguan_Printf.h"                           // (串口调试)
#include "Sguan_Transfer.h"                         // (传函模块)
#include "UnitLib_Design.h"                         // (用户宏定义)

// =================================================|==============================
// 1.全局宏定义设计
#define SGUANFOC_MOTOR_ONE                  0X00    // 电机1号宏定义
#define SGUANFOC_MOTOR_TWO                  0X01    // 电机2号宏定义
#define SGUANFOC_MOTOR_THREE                0X02    // 电机3号宏定义
#define SGUANFOC_MOTOR_FOUR                 0X03    // 电机4号宏定义
#define SGUANFOC_MOTOR_FIVE                 0X04    // 电机5号宏定义
#define SGUANFOC_MOTOR_SIX                  0X05    // 电机6号宏定义

#define SGUANFOC_DEBUG_NULL                 0x00    // 调试功能码定义
#define SGUANFOC_DEBUG_CAN                  0x01    // 调试功能码定义
#define SGUANFOC_DEBUG_UART                 0x02    // 调试功能码定义
#define SGUANFOC_DEBUG_ALL                  0x03    // 调试功能码定义

// =================================================|==============================
// 2.局部结构体(声明)
typedef struct{
    SguanQ target_speed;                            // (期望速度)Target期望机械角速度
    SguanQ target_position;                              // (期望角度)Target期望机械角度
    SguanQ target_id;                               // (期望电流)期望D轴电流
    SguanQ target_iq;                               // (期望电流)期望Q轴电流
    SguanQ target_ud;                               // (期望电压)期望D轴电压
    SguanQ target_uq;                               // (期望电压)期望Q轴电压

    SguanQ speed_in;                                // (输入量end)速度环输入值
    SguanQ ud_in;                                   // (输入量end)D轴电压输入
    SguanQ uq_in;                                   // (输入值end)Q轴电压输入

    // (分割线)-------------------------------------|-------------------------------
    SguanQ ualpha;                                  // (中间量)alpha轴电压
    SguanQ ubeta;                                   // (中间量)beta轴电压

    SguanQ du;                                      // (数据)U相占空比输入0~1
    SguanQ dv;                                      // (数据)V相占空比输入0~1
    SguanQ dw;                                      // (数据)W相占空比输入0~1

    SguanQ sine;                                    // (数据)sine临时保存的正弦值
    SguanQ cosine;                                  // (数据)cosine临时保存的余弦值

    SguanQ real_vbus;                               // (数据)Real实际的电机母线电压
    SguanQ real_is;                                 // (数据)Current实际的电流数值
    SguanQ real_temp_motor;                         // (数据)Temp实际的驱动器物理温度
    SguanQ real_temp_driver;                        // (数据)Temp实际的驱动器物理温度
    SguanQ real_temp_pcb;                           // (数据)Temp实际的驱动器物理温度
}Foc;

typedef struct{
    SguanQ real_speed;                              // (编码器)speed机械角速度
    SguanQ real_position;                           // (编码器)position机械角度
    SguanQ real_we;                                 // (编码器)we电子角速度
    SguanQ real_re;                                 // (编码器)re电子角度

    SguanQ real_offset;                             // (编码器)offset角度偏置

    // (分割线)-------------------------------------|-------------------------------
    SguanQ other_speed;                             // (编码器other)speed机械角速度
    SguanQ other_position;                          // (编码器other)position机械角度
    SguanQ other_we;                                // (编码器other)we电子角速度
    SguanQ other_re;                                // (编码器other)re电子角度

    SguanQ other_offset;                            // (编码器other)offset角度偏置
}Encoder;

typedef struct{
    SguanQ real_id;                                 // (电流)Real实际D轴电流
    SguanQ real_iq;                                 // (电流)Real实际Q轴电流

    SguanQ real_ia;                                 // (相电流)A相电流
    SguanQ real_ib;                                 // (相电流)B相电流
    SguanQ real_ic;                                 // (相电流)C相电流

    SguanQ real_ialpha;                             // (中间量电流)alpha轴电流
    SguanQ real_ibeta;                              // (中间量电流)beta轴电流

    SguanQ real_ibus;                               // (电流)母线电流

    SguanQ final_gain;                              // (ADC增益)最终的ADC电流采样增益
    int32_t current_offset0;                        // (电流偏置)offset偏置位
    int32_t current_offset1;                        // (电流偏置)offset偏置位
    int32_t current_offset2;                        // (电流偏置)offset偏置位
}Current;

typedef struct{
    SguanQ rs;                                      // (电参数)相电阻
    SguanQ ld;                                      // (电参数)D轴电感
    SguanQ lq;                                      // (电参数)Q轴电感
    SguanQ flux;                                    // (电参数)电机磁链
}Identify;

// =================================================|==============================
// 3.全局结构体(声明)
typedef struct{
    uint32_t flag;                                  // [标志位]运行打印函数

    Modbus modbus;                                  // [外部结构]通信协议
    Printf printf;                                  // [外部结构]串口调试
}SguanDebug;

typedef struct{
    Method method;                                  // [外部结构]方式方法
    MotorStatus motorstatus;                        // [外部结构]电机状态
    Transfer transfer;                              // [外部结构]传函模块

    Foc foc;                                        // [内嵌结构]控制核心
    Encoder encoder;                                // [内嵌结构]角度相关
    Current current;                                // [内嵌结构]电流相关
    Identify identify;                              // [内嵌结构]辨识相关

    void (*func_high_loop)(void);                   // [函数]高频电控核心任务
    void (*func_low_loop)(void);                    // [函数]低频状态调度任务
    void (*func_master_loop)(void);                 // [函数]主循环初始化任务
}SguanFoc;

// =================================================|==============================
// 4.全局函数和相关结构体的声明
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
extern SguanDebug sguandebug;
extern SguanFoc sguanfoc[CONFIG_MOTOR];

void sguanfoc_master_loop(void);
void sguanfoc_modbus_loop(const uint8_t data[8]);
void sguanfoc_printf_loop(const uint8_t *data, uint16_t length);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // SGUANFOC_H
