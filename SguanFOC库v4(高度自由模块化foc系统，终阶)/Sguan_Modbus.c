/* ===================================================================
 * 文件:     Sguan_Modbus.c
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
#include "Sguan_Modbus.h"

/* SguanFOC配置文件声明 */
#include "Zone_Driver.h"

// ================================================================================
// 1.内部协议帧与CRC函数
// ================================================================================
// (CRC16/Modbus：poly=0xA001，init=0xFFFF)
static uint16_t __local_crc16_calc(const uint8_t data[6]){
    uint16_t crc = 0xFFFF;
    uint8_t i, j;

    for (i = 0; i < 6; i++){
        crc ^= data[i];
        for (j = 0; j < 8; j++){
            if (crc & 0x0001){
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// (把CRC填入帧尾：低字节在前)
static void __local_crc16_get(uint8_t data[8]){
    uint16_t crc = __local_crc16_calc(data);
    data[6] = (uint8_t)(crc & 0xFF);
    data[7] = (uint8_t)((crc >> 8) & 0xFF);
}

// (校验帧尾CRC)
static uint8_t __local_crc16_read(const uint8_t data[8]){
    uint16_t crc_calc = __local_crc16_calc(data);
    uint16_t crc_recv = (uint16_t)data[6] | ((uint16_t)data[7] << 8);

    return (crc_calc == crc_recv) ? 1U : 0U;
}

// (float -> 4字节，LSB先)
static void __local_to_uint8_t(float data0, uint8_t data1[4]){
    uint32_t temp;
    math_memcpy(&temp, &data0, sizeof(temp));

    data1[0] = (uint8_t)(temp & 0xFF);
    data1[1] = (uint8_t)((temp >> 8) & 0xFF);
    data1[2] = (uint8_t)((temp >> 16) & 0xFF);
    data1[3] = (uint8_t)((temp >> 24) & 0xFF);
}

// (4字节 -> float，LSB先)
static void __local_from_uint8_t(float *data0, const uint8_t data1[4]){
    uint32_t temp;

    temp  = (uint32_t)data1[0];
    temp |= (uint32_t)data1[1] << 8;
    temp |= (uint32_t)data1[2] << 16;
    temp |= (uint32_t)data1[3] << 24;

    math_memcpy(data0, &temp, sizeof(temp));
}

// (按功能码和数值组装一帧：地址+功能码+float4+CRC2)
static void __local_frame_build(Modbus *modbus, uint8_t code, float value){
    modbus->frame[0] = modbus->address;
    modbus->frame[1] = code;
    __local_to_uint8_t(value, &modbus->frame[2]);
    __local_crc16_get(modbus->frame);
}

// (主站发送请求：记录起始时间，进入等待回帧状态)
static void __local_frame_send(Modbus *modbus){
    modbus->com_tick = driver_read_tick();
    modbus->flag = 0U;
    modbus->state = MODBUS_STATE_WAIT;
    driver_send_can(modbus->frame);
}

// ================================================================================
// 2.主站接口
// ================================================================================
// (主站写：从 rtu_write[code] 取数据组帧发送)
void modbus_write(Modbus *modbus, uint8_t code){
    if (MODBUS_MODE != 0){
        return;                             // 从机不发送
    }
    if (modbus == 0){
        return;
    }
    if (modbus->state != MODBUS_STATE_IDLE){
        return;                             // 上一帧未完成，忽略
    }
    if (code >= userwrite_count){
        modbus->flag = 1U;
        return;
    }

    __local_frame_build(modbus, code, modbus->rtu_write[code]);
    __local_frame_send(modbus);
}

// (主站读：数据段填0，发送后等待从机回传)
void modbus_read(Modbus *modbus, uint8_t code){
    if (MODBUS_MODE != 0){
        return;                             // 从机不发送
    }
    if (modbus == 0){
        return;
    }
    if (modbus->state != MODBUS_STATE_IDLE){
        return;                             // 上一帧未完成，忽略
    }
    if ((code < userwrite_count) || (code >= userread_count)){
        modbus->flag = 1U;
        return;
    }

    __local_frame_build(modbus, code, 0.0f);
    __local_frame_send(modbus);
}

// ================================================================================
// 3.主循环任务
// ================================================================================
void modbus_own_loop(Modbus *modbus){
    if (modbus == 0){
        return;
    }

    if (MODBUS_MODE == 0){
        // 主站：等待回帧超时
        if (modbus->state == MODBUS_STATE_WAIT){
            if ((driver_read_tick() - modbus->com_tick) >= modbus->com_ms){
                modbus->flag = 1U;
                modbus->state = MODBUS_STATE_IDLE;
            }
        }
    } else {
        // 从站：待回传帧在main循环里发，避免在CAN中断里发送
        if (modbus->state == MODBUS_STATE_REPLY){
            driver_send_can(modbus->frame);
            modbus->state = MODBUS_STATE_IDLE;
            modbus->flag = 0U;
        }
    }
}

// ================================================================================
// 4.接收解析
// ================================================================================
void modbus_rx_loop(Modbus *modbus, const uint8_t data[8]){
    uint8_t code;
    uint8_t i;
    float value;

    if ((modbus == 0) || (data == 0)){
        return;
    }

    // 1.CRC校验
    if (__local_crc16_read(data) == 0U){
        if (MODBUS_MODE == 0){
            if (modbus->state == MODBUS_STATE_WAIT){
                modbus->flag = 1U;
                modbus->state = MODBUS_STATE_IDLE;
            }
        } else {
            modbus->flag = 1U;
        }
        return;
    }

    // 2.从站地址校验（不匹配静默忽略）
    if (data[0] != modbus->address){
        return;
    }

    code = data[1];

    if (MODBUS_MODE == 0){
        // ---------------- 主站：解析从机回帧 ----------------
        if (modbus->state != MODBUS_STATE_WAIT){
            return;
        }
        if (code != modbus->frame[1]){
            modbus->flag = 1U;
            modbus->state = MODBUS_STATE_IDLE;
            return;
        }

        if (code < userwrite_count){
            // 写回显：8字节完全一致才算成功
            for (i = 0; i < 8U; i++){
                if (data[i] != modbus->frame[i]){
                    modbus->flag = 1U;
                    modbus->state = MODBUS_STATE_IDLE;
                    return;
                }
            }
            modbus->flag = 0U;
            modbus->state = MODBUS_STATE_IDLE;
        } else if (code < userread_count){
            // 读回传：解析float存进rtu_read
            __local_from_uint8_t(&value, &data[2]);
            modbus->rtu_read[code - userwrite_count] = value;
            modbus->flag = 0U;
            modbus->state = MODBUS_STATE_IDLE;
        } else {
            modbus->flag = 1U;
            modbus->state = MODBUS_STATE_IDLE;
        }
    } else {
        // ---------------- 从站：解析主机请求 ----------------
        if (modbus->state == MODBUS_STATE_REPLY){
            return;                         // 上一帧回传还没发
        }

        if (code < userwrite_count){
            // 被写：存进rtu_write，回显原帧
            __local_from_uint8_t(&value, &data[2]);
            modbus_convert_data(modbus, code, &value);
            for (i = 0; i < 8U; i++){
                modbus->frame[i] = data[i];
            }
            modbus->state = MODBUS_STATE_REPLY;
            modbus->flag = 0U;
        } else if (code < userread_count){
            // 被读：从rtu_read取数据组回传帧
            modbus_convert_data(modbus, code, &value);
            __local_frame_build(modbus, code, value);
            modbus->state = MODBUS_STATE_REPLY;
            modbus->flag = 0U;
        } else {
            modbus->flag = 1U;
        }
    }
}

// ================================================================================
// 5.寄存器访问
// ================================================================================
void modbus_convert_data(Modbus *modbus, uint8_t code, float *data){
    if ((modbus == 0) || (data == 0)){
        return;
    }

    if (code < userwrite_count){
        modbus->rtu_write[code] = *data;    // 写区：存
    } else if (code < userread_count){
        *data = modbus->rtu_read[code - userwrite_count]; // 读区：取
    }
}
