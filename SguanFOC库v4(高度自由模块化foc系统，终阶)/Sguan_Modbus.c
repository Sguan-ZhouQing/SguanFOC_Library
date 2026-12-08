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

static uint16_t __local_crc16_calc(const uint8_t data[6]);
static void __local_crc16_get(uint8_t data[8]);
static uint8_t __local_crc16_read(const uint8_t data[8]);

// ()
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

// ()
static void __local_crc16_get(uint8_t data[8]){
    uint16_t crc = __local_crc16_calc(data);
    data[6] = crc & 0xFF;          // CRC 低字节
    data[7] = (crc >> 8) & 0xFF;   // CRC 高字节
}

// ()
static uint8_t __local_crc16_read(const uint8_t data[8]){
    uint16_t crc_calc = __local_crc16_calc(data);
    uint16_t crc_recv = (uint16_t)data[6] | ((uint16_t)data[7] << 8);

    return (crc_calc == crc_recv) ? 1 : 0;
}



void modbus_master_tx_loop(Modbus *modbus){
    (void)__local_crc16_get;
    (void)__local_crc16_read;
}

void modbus_master_rx_loop(const uint8_t data[8]){

}

void modbus_slave_tx_loop(Modbus *modbus){

}

void modbus_slave_rx_loop(const uint8_t data[8]){

}
