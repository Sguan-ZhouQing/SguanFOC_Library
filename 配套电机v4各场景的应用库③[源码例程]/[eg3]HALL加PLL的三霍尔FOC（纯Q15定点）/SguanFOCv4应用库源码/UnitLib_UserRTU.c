/* ===================================================================
 * 文件:     UnitLib_UserRTU.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     2.UnitLib应用库_协议函数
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
#include "UnitLib_UserRTU.h"

/* SguanFOC配置文件声明 */
#include "SguanFOC.h"

// ================================================================================
// 1.全局函数userrtu的实现
// (写区和读区的数据更新)
void userrtu_set_data(void){
    // Write_your_userrtu_code
    if (sguandebug.modbus.rtu_write[write_ready] >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_READY;
        sguandebug.modbus.rtu_write[write_ready] = 0;
    }
    if (sguandebug.modbus.rtu_write[write_start] >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_START;
        sguandebug.modbus.rtu_write[write_start] = 0;
    }
    if (sguandebug.modbus.rtu_write[write_standby] >= 0.5f){
        sguanfoc[MAIN].motorstatus.run_flag = (uint32_t)MOTORSTATUS_RUN_STANDBY;
        sguandebug.modbus.rtu_write[write_standby] = 0;
    }
    sguanfoc[MAIN].foc.target_speed = 
        sguandebug.modbus.rtu_write[write_speed];
    sguanfoc[MAIN].foc.target_position = 
        sguandebug.modbus.rtu_write[write_position];
    sguanfoc[MAIN].foc.target_id = 
        sguandebug.modbus.rtu_write[write_id];
    sguanfoc[MAIN].foc.target_iq = 
        sguandebug.modbus.rtu_write[write_iq];
    sguanfoc[MAIN].foc.target_ud = 
        sguandebug.modbus.rtu_write[write_ud];
    sguanfoc[MAIN].foc.target_uq = 
        sguandebug.modbus.rtu_write[write_uq];
    sguandebug.modbus.rtu_read[read_speed-userwrite_count] = 
        sguanfoc[MAIN].encoder.real_speed;
    sguandebug.modbus.rtu_read[read_position-userwrite_count] = 
        sguanfoc[MAIN].encoder.real_position;
    sguandebug.modbus.rtu_read[read_id-userwrite_count] = 
        sguanfoc[MAIN].current.real_id;
    sguandebug.modbus.rtu_read[read_iq-userwrite_count] = 
        sguanfoc[MAIN].current.real_iq;
    sguandebug.modbus.rtu_read[read_ud-userwrite_count] = 
        sguanfoc[MAIN].foc.ud_in;
    sguandebug.modbus.rtu_read[read_uq-userwrite_count] = 
        sguanfoc[MAIN].foc.uq_in;
    sguandebug.modbus.rtu_read[read_status-userwrite_count] = 
        (SguanF)sguanfoc[MAIN].motorstatus.status;
    sguandebug.modbus.rtu_read[read_vbus-userwrite_count] = 
        sguanfoc[MAIN].foc.real_vbus;
    sguandebug.modbus.rtu_read[read_ibus-userwrite_count] = 
        sguanfoc[MAIN].current.real_ibus;
    sguandebug.modbus.rtu_read[read_temp-userwrite_count] = 
        sguanfoc[MAIN].foc.real_temp_motor;
}

