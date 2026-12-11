/* ===================================================================
 * 文件:     Sguan_Modbus.h
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     1.Sguan固件库_通信协议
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
#ifndef __SGUAN_MODBUS_H
#define __SGUAN_MODBUS_H

/* SguanFOC配置文件声明 */
#include "Sguan_Config.h"
#include "UnitLib_UserRTU.h"

// =================================================|==============================
// 1.通信协议主从机宏定义
#define MODBUS_MODE 1                               // 定义为0，则是主机...1则是从机

// =================================================|==============================
// 2.全局结构体设计
typedef struct{
    uint8_t flag;                                   // 任务完成标志位：0=成功/进行中，1=出错
    uint8_t address;                                // 从站地址（主站=目标地址，从站=本机地址）

    uint8_t frame[8];                               // 标准数据帧：地址+功能码+数据4+CRC2
    float rtu_write[userwrite_count];               // 寄存器“写”
    float rtu_read[userread_count-userwrite_count]; // 寄存器“读”

    uint32_t com_tick;                              // 时间计数值
    uint32_t com_ms;                                // 延时ms数值

    uint8_t state;                                  // 内部状态：__LOCAL_STATE_xxx
}Modbus;

// =================================================|==============================
// 3.全局函数设计
CPLUSPLUS_C_BEGIN // C和C++配置文件声明_BEGIN
void modbus_write(Modbus *modbus, uint8_t code);
void modbus_read(Modbus *modbus, uint8_t code);
void modbus_convert_data(Modbus *modbus, uint8_t code, float *data);

void modbus_tx_loop(Modbus *modbus);
void modbus_rx_loop(Modbus *modbus, const uint8_t data[8]);
CPLUSPLUS_C_END // C和C++配置文件声明_END


#endif // SGUAN_MODBUS_H
