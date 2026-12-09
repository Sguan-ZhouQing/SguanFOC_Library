/* ===================================================================
 * 文件:     Zone_Driver.c
 * 项目:     SguanFOC_v4 —— 开源 FOC 电机控制框架
 * 说明:     4.Zone用户驱动层_用户驱动（精炼版1：表驱动直接调用）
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
#include "Zone_Driver.h"

// (分割线)-------------------------------------------------------------------------
// 用户驱动文件包含，如有则include驱动
// 代码包含在此处：
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "adc.h"
#include "usart.h"
#include "fdcan.h"
#include "Bsp_Can.h"
#include "Bsp_Vce2755.h"
#include "Func_It.h"
// (分割线)-------------------------------------------------------------------------

// ================================================================================
// 1.电机数量裁剪(m1~m6)
#if CONFIG_MOTOR > SGUANFOC_MOTOR_TWO
#define __LOCAL_MOTOR_2(f)     f(2)
#else
#define __LOCAL_MOTOR_2(f)
#endif
#if CONFIG_MOTOR > SGUANFOC_MOTOR_THREE
#define __LOCAL_MOTOR_3(f)     f(3)
#else
#define __LOCAL_MOTOR_3(f)
#endif
#if CONFIG_MOTOR > SGUANFOC_MOTOR_FOUR
#define __LOCAL_MOTOR_4(f)     f(4)
#else
#define __LOCAL_MOTOR_4(f)
#endif
#if CONFIG_MOTOR > SGUANFOC_MOTOR_FIVE
#define __LOCAL_MOTOR_5(f)     f(5)
#else
#define __LOCAL_MOTOR_5(f)
#endif
#if CONFIG_MOTOR > SGUANFOC_MOTOR_SIX
#define __LOCAL_MOTOR_6(f)     f(6)
#else
#define __LOCAL_MOTOR_6(f)
#endif

// ================================================================================
// 2.生成宏和本地驱动函数声明
// (电机遍历宏定义)
#define __LOCAL_MOTOR_FOREACH(f) \
    f(1) __LOCAL_MOTOR_2(f) __LOCAL_MOTOR_3(f) \
    __LOCAL_MOTOR_4(f) __LOCAL_MOTOR_5(f) __LOCAL_MOTOR_6(f)

// (本地函数声明宏)
#define __LOCAL_DECLARE(n) \
    static void   __local_set_pwm_m##n(const uint32_t duty[6]); \
    static uint8_t __local_read_hall0_m##n(void); \
    static uint8_t __local_read_hall1_m##n(void); \
    static uint8_t __local_read_hall2_m##n(void); \
    static int32_t __local_read_adc0_raw_x_m##n(void); \
    static int32_t __local_read_adc1_raw_x_m##n(void); \
    static int32_t __local_read_adc2_raw_x_m##n(void); \
    static int32_t __local_read_adc3_raw_x_m##n(void); \
    static int32_t __local_read_adc0_raw_y_m##n(void); \
    static int32_t __local_read_adc1_raw_y_m##n(void); \
    static int32_t __local_read_adc2_raw_y_m##n(void); \
    static int32_t __local_read_adc3_raw_y_m##n(void); \
    static SguanQ __local_read_encoder_m##n(void); \
    static SguanQ __local_read_vbus_m##n(void); \
    static SguanQ __local_read_temp_motor_m##n(void); \
    static SguanQ __local_read_temp_driver_m##n(void); \
    static SguanQ __local_read_temp_pcb_m##n(void); \
    static void   __local_start_init_m##n(void); \
    static void   __local_stop_deinit_m##n(void); \
    static void   __local_standby_loop_m##n(void); \
    static void   __local_ready_loop_m##n(void); \
    static void   __local_start_loop_m##n(void); \
    static void   __local_com_loop_m##n(void); \
    static void   __local_above_loop_m##n(void); \
    static void   __local_below_loop_m##n(void); \
    static void   __local_overvoltage_loop_m##n(void); \
    static void   __local_undervoltage_loop_m##n(void); \
    static void   __local_overcurrent_moment_loop_m##n(void); \
    static void   __local_overcurrent_stable_loop_m##n(void); \
    static void   __local_overtemp_motor_loop_m##n(void); \
    static void   __local_undertemp_motor_loop_m##n(void); \
    static void   __local_overtemp_driver_loop_m##n(void); \
    static void   __local_undertemp_driver_loop_m##n(void); \
    static void   __local_overtemp_pcb_loop_m##n(void); \
    static void   __local_undertemp_pcb_loop_m##n(void); \
    static void   __local_fault0_loop_m##n(void); \
    static void   __local_fault1_loop_m##n(void); \
    static void   __local_fault2_loop_m##n(void);

// (展开全部函数声明)
__LOCAL_MOTOR_FOREACH(__LOCAL_DECLARE)

// ================================================================================
// 3.局部电机的驱动能力表
// (能力表项生成宏)
#define __LOCAL_OPS_ENTRY(n) { \
    __local_set_pwm_m##n, \
    __local_read_hall0_m##n, \
    __local_read_hall1_m##n, \
    __local_read_hall2_m##n, \
    __local_read_adc0_raw_x_m##n, \
    __local_read_adc1_raw_x_m##n, \
    __local_read_adc2_raw_x_m##n, \
    __local_read_adc3_raw_x_m##n, \
    __local_read_adc0_raw_y_m##n, \
    __local_read_adc1_raw_y_m##n, \
    __local_read_adc2_raw_y_m##n, \
    __local_read_adc3_raw_y_m##n, \
    __local_read_encoder_m##n, \
    __local_read_vbus_m##n, \
    __local_read_temp_motor_m##n, \
    __local_read_temp_driver_m##n, \
    __local_read_temp_pcb_m##n, \
    __local_start_init_m##n, \
    __local_stop_deinit_m##n, \
    __local_standby_loop_m##n, \
    __local_ready_loop_m##n, \
    __local_start_loop_m##n, \
    __local_com_loop_m##n, \
    __local_above_loop_m##n, \
    __local_below_loop_m##n, \
    __local_overvoltage_loop_m##n, \
    __local_undervoltage_loop_m##n, \
    __local_overcurrent_moment_loop_m##n, \
    __local_overcurrent_stable_loop_m##n, \
    __local_overtemp_motor_loop_m##n, \
    __local_undertemp_motor_loop_m##n, \
    __local_overtemp_driver_loop_m##n, \
    __local_undertemp_driver_loop_m##n, \
    __local_overtemp_pcb_loop_m##n, \
    __local_undertemp_pcb_loop_m##n, \
    __local_fault0_loop_m##n, \
    __local_fault1_loop_m##n, \
    __local_fault2_loop_m##n \
},

// (驱动能力表总表)
const __LocalOps driver_ops[] = {
    __LOCAL_MOTOR_FOREACH(__LOCAL_OPS_ENTRY)
};

// ================================================================================
// 4.用户驱动代码书写
// (读取运行节拍)
uint32_t driver_read_tick(void){
    // Write_your_driver_code
    // return 0;
    return HAL_GetTick();
}

// (毫秒延时函数)
void driver_delay(uint32_t ms){
    // Write_your_driver_code
    // (void)ms;
    HAL_Delay(ms);
}

// (CAN帧发送...也可以发送串口)
void driver_send_can(const uint8_t data[8]){
    // Write_your_driver_code
    // (void)data;
    can.tx_data[0] = data[0];
    can.tx_data[1] = data[1];
    can.tx_data[2] = data[2];
    can.tx_data[3] = data[3];
    can.tx_data[4] = data[4];
    can.tx_data[5] = data[5];
    can.tx_data[6] = data[6];
    can.tx_data[7] = data[7];
    Can_Send();
}

// (串口发送数据)
void driver_send_uart(uint8_t *ch, uint16_t size){
    // Write_your_driver_code
    // (void)ch;
    // (void)size;
    HAL_UART_Transmit(&huart2, ch, size, 0xFFFF);
}

// (驱动层初始化)
void driver_initial(void){
    // Write_your_driver_code
    HAL_TIM_Base_Start_IT(&htim8);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, sguan_printfbuff, sizeof(sguan_printfbuff));
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

// (分割线)-------------------------------------------------------------------------
// (下发三相PWM)
static void __local_set_pwm_m1(const uint32_t duty[6]){ 
    // Write_your_driver_code
    // (void)duty; 
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,duty[0]);
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_2,duty[1]);
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_3,duty[2]);
}

// (Hall的A相)
static uint8_t __local_read_hall0_m1(void){ 
    // Write_your_driver_code
    return 0; 
}

// (Hall的B相)
static uint8_t __local_read_hall1_m1(void){ 
    // Write_your_driver_code
    return 0; 
}

// (Hall的C相)
static uint8_t __local_read_hall2_m1(void){ 
    // Write_your_driver_code
    return 0; 
}

// (ADC0采样值)
static int32_t __local_read_adc0_raw_x_m1(void){ 
    // Write_your_driver_code
    // return (int32_t)0; 
    return (int32_t)g_adc_raw[0];
}

// (ADC1采样值)
static int32_t __local_read_adc1_raw_x_m1(void){ 
    // Write_your_driver_code
    // return (int32_t)0; 
    return (int32_t)g_adc_raw[1];
}

// (ADC2采样值)
static int32_t __local_read_adc2_raw_x_m1(void){ 
    // Write_your_driver_code
    // return (int32_t)0; 
    return (int32_t)g_adc_raw[2];
}

// (ADC3采样值)
static int32_t __local_read_adc3_raw_x_m1(void){ 
    // Write_your_driver_code
    return (int32_t)0; 
}

// (ADC0采样值)
static int32_t __local_read_adc0_raw_y_m1(void){ 
    // Write_your_driver_code
    return (int32_t)0; 
}

// (ADC1采样值)
static int32_t __local_read_adc1_raw_y_m1(void){ 
    // Write_your_driver_code
    return (int32_t)0; 
}

// (ADC2采样值)
static int32_t __local_read_adc2_raw_y_m1(void){ 
    // Write_your_driver_code
    return (int32_t)0; 
}

// (ADC3采样值)
static int32_t __local_read_adc3_raw_y_m1(void){ 
    // Write_your_driver_code
    return (int32_t)0; 
}

// (encoder编码器读取)
static SguanQ __local_read_encoder_m1(void){ 
    // Write_your_driver_code
    // return (SguanQ)0; 
    return ((SguanQ)g_vce2755.raw)*VALUE_F_2PI/16383.0f;
}

// (母线电压采样)
static SguanQ __local_read_vbus_m1(void){ 
    // Write_your_driver_code
    // return (SguanQ)0; 
    return (SguanQ)g_adc_raw[3]*0.01749271137f;
}

// (电机温度采样)
static SguanQ __local_read_temp_motor_m1(void){ 
    // Write_your_driver_code
    return (SguanQ)0; 
}

// (驱动温度采样)
static SguanQ __local_read_temp_driver_m1(void){ 
    // Write_your_driver_code
    return (SguanQ)0; 
}

// (电路板温度采样)
static SguanQ __local_read_temp_pcb_m1(void){ 
    // Write_your_driver_code
    return (SguanQ)0; 
}

// (启动电机输出)
static void __local_start_init_m1(void){ 
    // Write_your_driver_code
    HAL_GPIO_WritePin(SD_CLR_GPIO_Port,SD_CLR_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SD_PRE_GPIO_Port,SD_PRE_Pin,GPIO_PIN_SET);
    HAL_Delay(10);
    // HAL_GPIO_WritePin(SD_CLR_GPIO_Port,SD_CLR_Pin,GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_3);
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,(DRIVER_DUTY/2));
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_2,(DRIVER_DUTY/2));
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_3,(DRIVER_DUTY/2));
}

// (停止电机输出)
static void __local_stop_deinit_m1(void){ 
    // Write_your_driver_code
    HAL_TIM_PWM_Stop(&htim8,TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim8,TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim8,TIM_CHANNEL_3);
    HAL_GPIO_WritePin(SD_CLR_GPIO_Port,SD_CLR_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_PRE_GPIO_Port,SD_PRE_Pin,GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,(DRIVER_DUTY/2));
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_2,(DRIVER_DUTY/2));
    __HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_3,(DRIVER_DUTY/2));
}

// (待机状态循环)
static void __local_standby_loop_m1(void){ 
    // Write_your_driver_code
}

// (就绪状态循环)
static void __local_ready_loop_m1(void){ 
    // Write_your_driver_code
}

// (初始化状态循环)
static void __local_start_loop_m1(void){ 
    // Write_your_driver_code
}

// (保持状态循环)
static void __local_com_loop_m1(void){ 
    // Write_your_driver_code
}


// (加速状态循环)
static void __local_above_loop_m1(void){ 
    // Write_your_driver_code
}

// (减速状态循环)
static void __local_below_loop_m1(void){ 
    // Write_your_driver_code
}

// (过压故障处理)
static void __local_overvoltage_loop_m1(void){ 
    // Write_your_driver_code
}

// (欠压故障处理)
static void __local_undervoltage_loop_m1(void){ 
    // Write_your_driver_code
}

// (瞬态过流处理)
static void __local_overcurrent_moment_loop_m1(void){ 
    // Write_your_driver_code
}

// (稳态过流处理)
static void __local_overcurrent_stable_loop_m1(void){ 
    // Write_your_driver_code
}

// (电机过温处理)
static void __local_overtemp_motor_loop_m1(void){ 
    // Write_your_driver_code
}

// (电机欠温处理)
static void __local_undertemp_motor_loop_m1(void){ 
    // Write_your_driver_code
}

// (驱动过温处理)
static void __local_overtemp_driver_loop_m1(void){ 
    // Write_your_driver_code
}

// (驱动欠温处理)
static void __local_undertemp_driver_loop_m1(void){ 
    // Write_your_driver_code
}

// (电路板过温处理)
static void __local_overtemp_pcb_loop_m1(void){ 
    // Write_your_driver_code
}

// (电路板欠温处理)
static void __local_undertemp_pcb_loop_m1(void){ 
    // Write_your_driver_code
}

// (故障0处理)
static void __local_fault0_loop_m1(void){ 
    // Write_your_driver_code
}

// (故障1处理)
static void __local_fault1_loop_m1(void){ 
    // Write_your_driver_code
}

// (故障2处理)
static void __local_fault2_loop_m1(void){ 
    // Write_your_driver_code
}

#if CONFIG_MOTOR>SGUANFOC_MOTOR_TWO
static void   __local_set_pwm_m2(const uint32_t duty[6]){ (void)duty; }
static uint8_t __local_read_hall0_m2(void){ return 0; }
static uint8_t __local_read_hall1_m2(void){ return 0; }
static uint8_t __local_read_hall2_m2(void){ return 0; }
static int32_t __local_read_adc0_raw_x_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_x_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_x_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_x_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc0_raw_y_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_y_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_y_m2(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_y_m2(void){ return (int32_t)0; }
static SguanQ __local_read_encoder_m2(void){ return (SguanQ)0; }
static SguanQ __local_read_vbus_m2(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_motor_m2(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_driver_m2(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_pcb_m2(void){ return (SguanQ)0; }
static void   __local_start_init_m2(void){ }
static void   __local_stop_deinit_m2(void){ }
static void   __local_standby_loop_m2(void){ }
static void   __local_ready_loop_m2(void){ }
static void   __local_start_loop_m2(void){ }
static void   __local_com_loop_m2(void){ }
static void   __local_above_loop_m2(void){ }
static void   __local_below_loop_m2(void){ }
static void   __local_overvoltage_loop_m2(void){ }
static void   __local_undervoltage_loop_m2(void){ }
static void   __local_overcurrent_moment_loop_m2(void){ }
static void   __local_overcurrent_stable_loop_m2(void){ }
static void   __local_overtemp_motor_loop_m2(void){ }
static void   __local_undertemp_motor_loop_m2(void){ }
static void   __local_overtemp_driver_loop_m2(void){ }
static void   __local_undertemp_driver_loop_m2(void){ }
static void   __local_overtemp_pcb_loop_m2(void){ }
static void   __local_undertemp_pcb_loop_m2(void){ }
static void   __local_fault0_loop_m2(void){ }
static void   __local_fault1_loop_m2(void){ }
static void   __local_fault2_loop_m2(void){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_THREE
static void   __local_set_pwm_m3(const uint32_t duty[6]){ (void)duty; }
static uint8_t __local_read_hall0_m3(void){ return 0; }
static uint8_t __local_read_hall1_m3(void){ return 0; }
static uint8_t __local_read_hall2_m3(void){ return 0; }
static int32_t __local_read_adc0_raw_x_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_x_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_x_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_x_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc0_raw_y_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_y_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_y_m3(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_y_m3(void){ return (int32_t)0; }
static SguanQ __local_read_encoder_m3(void){ return (SguanQ)0; }
static SguanQ __local_read_vbus_m3(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_motor_m3(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_driver_m3(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_pcb_m3(void){ return (SguanQ)0; }
static void   __local_start_init_m3(void){ }
static void   __local_stop_deinit_m3(void){ }
static void   __local_standby_loop_m3(void){ }
static void   __local_ready_loop_m3(void){ }
static void   __local_start_loop_m3(void){ }
static void   __local_com_loop_m3(void){ }
static void   __local_above_loop_m3(void){ }
static void   __local_below_loop_m3(void){ }
static void   __local_overvoltage_loop_m3(void){ }
static void   __local_undervoltage_loop_m3(void){ }
static void   __local_overcurrent_moment_loop_m3(void){ }
static void   __local_overcurrent_stable_loop_m3(void){ }
static void   __local_overtemp_motor_loop_m3(void){ }
static void   __local_undertemp_motor_loop_m3(void){ }
static void   __local_overtemp_driver_loop_m3(void){ }
static void   __local_undertemp_driver_loop_m3(void){ }
static void   __local_overtemp_pcb_loop_m3(void){ }
static void   __local_undertemp_pcb_loop_m3(void){ }
static void   __local_fault0_loop_m3(void){ }
static void   __local_fault1_loop_m3(void){ }
static void   __local_fault2_loop_m3(void){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_FOUR
static void   __local_set_pwm_m4(const uint32_t duty[6]){ (void)duty; }
static uint8_t __local_read_hall0_m4(void){ return 0; }
static uint8_t __local_read_hall1_m4(void){ return 0; }
static uint8_t __local_read_hall2_m4(void){ return 0; }
static int32_t __local_read_adc0_raw_x_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_x_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_x_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_x_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc0_raw_y_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_y_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_y_m4(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_y_m4(void){ return (int32_t)0; }
static SguanQ __local_read_encoder_m4(void){ return (SguanQ)0; }
static SguanQ __local_read_vbus_m4(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_motor_m4(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_driver_m4(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_pcb_m4(void){ return (SguanQ)0; }
static void   __local_start_init_m4(void){ }
static void   __local_stop_deinit_m4(void){ }
static void   __local_standby_loop_m4(void){ }
static void   __local_ready_loop_m4(void){ }
static void   __local_start_loop_m4(void){ }
static void   __local_com_loop_m4(void){ }
static void   __local_above_loop_m4(void){ }
static void   __local_below_loop_m4(void){ }
static void   __local_overvoltage_loop_m4(void){ }
static void   __local_undervoltage_loop_m4(void){ }
static void   __local_overcurrent_moment_loop_m4(void){ }
static void   __local_overcurrent_stable_loop_m4(void){ }
static void   __local_overtemp_motor_loop_m4(void){ }
static void   __local_undertemp_motor_loop_m4(void){ }
static void   __local_overtemp_driver_loop_m4(void){ }
static void   __local_undertemp_driver_loop_m4(void){ }
static void   __local_overtemp_pcb_loop_m4(void){ }
static void   __local_undertemp_pcb_loop_m4(void){ }
static void   __local_fault0_loop_m4(void){ }
static void   __local_fault1_loop_m4(void){ }
static void   __local_fault2_loop_m4(void){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_FIVE
static void   __local_set_pwm_m5(const uint32_t duty[6]){ (void)duty; }
static uint8_t __local_read_hall0_m5(void){ return 0; }
static uint8_t __local_read_hall1_m5(void){ return 0; }
static uint8_t __local_read_hall2_m5(void){ return 0; }
static int32_t __local_read_adc0_raw_x_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_x_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_x_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_x_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc0_raw_y_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_y_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_y_m5(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_y_m5(void){ return (int32_t)0; }
static SguanQ __local_read_encoder_m5(void){ return (SguanQ)0; }
static SguanQ __local_read_vbus_m5(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_motor_m5(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_driver_m5(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_pcb_m5(void){ return (SguanQ)0; }
static void   __local_start_init_m5(void){ }
static void   __local_stop_deinit_m5(void){ }
static void   __local_standby_loop_m5(void){ }
static void   __local_ready_loop_m5(void){ }
static void   __local_start_loop_m5(void){ }
static void   __local_com_loop_m5(void){ }
static void   __local_above_loop_m5(void){ }
static void   __local_below_loop_m5(void){ }
static void   __local_overvoltage_loop_m5(void){ }
static void   __local_undervoltage_loop_m5(void){ }
static void   __local_overcurrent_moment_loop_m5(void){ }
static void   __local_overcurrent_stable_loop_m5(void){ }
static void   __local_overtemp_motor_loop_m5(void){ }
static void   __local_undertemp_motor_loop_m5(void){ }
static void   __local_overtemp_driver_loop_m5(void){ }
static void   __local_undertemp_driver_loop_m5(void){ }
static void   __local_overtemp_pcb_loop_m5(void){ }
static void   __local_undertemp_pcb_loop_m5(void){ }
static void   __local_fault0_loop_m5(void){ }
static void   __local_fault1_loop_m5(void){ }
static void   __local_fault2_loop_m5(void){ }
#endif // CONFIG_MOTOR

#if CONFIG_MOTOR>SGUANFOC_MOTOR_SIX
static void   __local_set_pwm_m6(const uint32_t duty[6]){ (void)duty; }
static uint8_t __local_read_hall0_m6(void){ return 0; }
static uint8_t __local_read_hall1_m6(void){ return 0; }
static uint8_t __local_read_hall2_m6(void){ return 0; }
static int32_t __local_read_adc0_raw_x_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_x_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_x_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_x_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc0_raw_y_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc1_raw_y_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc2_raw_y_m6(void){ return (int32_t)0; }
static int32_t __local_read_adc3_raw_y_m6(void){ return (int32_t)0; }
static SguanQ __local_read_encoder_m6(void){ return (SguanQ)0; }
static SguanQ __local_read_vbus_m6(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_motor_m6(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_driver_m6(void){ return (SguanQ)0; }
static SguanQ __local_read_temp_pcb_m6(void){ return (SguanQ)0; }
static void   __local_start_init_m6(void){ }
static void   __local_stop_deinit_m6(void){ }
static void   __local_standby_loop_m6(void){ }
static void   __local_ready_loop_m6(void){ }
static void   __local_start_loop_m6(void){ }
static void   __local_com_loop_m6(void){ }
static void   __local_above_loop_m6(void){ }
static void   __local_below_loop_m6(void){ }
static void   __local_overvoltage_loop_m6(void){ }
static void   __local_undervoltage_loop_m6(void){ }
static void   __local_overcurrent_moment_loop_m6(void){ }
static void   __local_overcurrent_stable_loop_m6(void){ }
static void   __local_overtemp_motor_loop_m6(void){ }
static void   __local_undertemp_motor_loop_m6(void){ }
static void   __local_overtemp_driver_loop_m6(void){ }
static void   __local_undertemp_driver_loop_m6(void){ }
static void   __local_overtemp_pcb_loop_m6(void){ }
static void   __local_undertemp_pcb_loop_m6(void){ }
static void   __local_fault0_loop_m6(void){ }
static void   __local_fault1_loop_m6(void){ }
static void   __local_fault2_loop_m6(void){ }
#endif // CONFIG_MOTOR
