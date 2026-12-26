# SguanFOC v4 - 高度自由模块化的 FOC 系统 ![无刷电机](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/MOTOR.svg)

> *「纯 C 语言。积木式搭建。你的电机丝滑运转。」*
> *"Pure C. Stack the blocks. Your motor spins like silk."*

[![Version](https://img.shields.io/badge/Version-v4-blue)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![License](https://img.shields.io/badge/License-Apache--2.0-green)](LICENSE-APACHE)
[![Language](https://img.shields.io/badge/Language-C-00599C)](https://en.wikipedia.org/wiki/C_(programming_language))
[![Platform](https://img.shields.io/badge/Platform-ARM%20%7C%20DSP%20%7C%20任何C语言MCU-orange)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![Motors](https://img.shields.io/badge/⏱_1--6_路电机-red)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![官网](https://img.shields.io/badge/官网-sguanfoc.com-blue)](https://sguanfoc.com)
[**English**](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/README_EN.md) | [**中文**](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/README.md)

<br>

**把电机、算法、数值类型、通信、驱动层全部拆开，再让你用积木拼回去。**

不用再去库的 `.c` 文件里改一行行常量：电机参数在 `UserMotor`、硬件接口在 `Zone`、控制链路在 `UnitLib`、算法积木在 `Sguan_Transfer`。你只决定「怎么搭」，不关心「改哪行」。

**Sguan 固件库 → UnitLib 应用库 → UserMotor 电参库 → Zone 驱动层**，四层解耦，`DEFINE0_MOTOR_COUNT` 一行宏决定跑 1 路还是 6 路电机，`DEFINE0_MOTOR_MATH` 一行宏切换 `float / double / Q15 / Q31`。

**你看到的每一块积木，都有一张 Simulink 模型和它一一对应。** 不是论文截图，不是概念验证，就是 C 语言 + MCU。

![SguanFOC v4 代码框架图](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_Framework.svg)

<p align="center"><sub>
  ▲ 【v4 代码框架图】四层架构与文件包含关系：谁管算法、谁管搭配、谁管电机、谁管单片机（含 v4 代码书写规范）
  👉 <a href="https://www.bilibili.com/video/BV13e9gBEEce?vd_source=7aed43223d7aff10698a55de16717980">观看SguanFOC最新移植视频（哔哩哔哩）</a>
</sub></p>

> 📣 **v4 与配套 Simulink 模型采用 Apache-2.0 开源，v3 系列保持 MIT。** 个人和商用都免费，无需授权。跨平台通用...ARM、DSP、任何支持 C 语言的 MCU 都能用！

---

## 1.简单开始 Start 🚀

> *「引入头文件。三段 loop。你的电机闭环转动。」*
> *"Include the header. Three loops. Motor closes loop."*

```c
#include "SguanFOC.h"

int main(void){
    MCU_Init();                              // ① 你的MCU平台 + 外设初始化：TIM / ADC / CAN / UART
    while(1){
        sguanfoc_master_loop();              // ② 初始化 + 通信发送（Modbus 私有协议 / JustFloat）
        for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
            sguanfoc[i].func_master_loop();  // ③ 初始化流程 + 状态机推进（主循环任务）
        }
    }
}

void TIM1_IRQHandler(void){                  // PWM 周期中断：高频
    for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
        sguanfoc[i].func_high_loop();        // ④ 电流环、角度计算、SVPWM、故障检测
    }
}

void TIM2_IRQHandler(void){                  // 1ms 调度中断：低频
    for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
        sguanfoc[i].func_low_loop();         // ⑤ 状态机切换、故障保护、温度监测
    }
}

void CAN1_RX0_IRQHandler(void){              // CAN 中断：Modbus 私有协议，一帧 8 字节
    sguanfoc_modbus_loop(can_rx_data);
}

void USART1_IRQHandler(void){                // 串口中断：JustFloat / printf 调试
    sguanfoc_printf_loop(uart_rx_buff, uart_rx_len);
}
```

**五步上手：**

| 步骤 | 改哪里 | 做什么 |
|:----:|:-------|:-------|
| **1** | `SguanFOC库v4(...)` 整个文件夹 | 34 个文件全加进工程，只 `#include "SguanFOC.h"` |
| **2** | `UnitLib_Define0.h` | 把要用的积木数量从 `0` 改成 `N`（不用就留 0，零开销）；设电机路数、数值格式 |
| **3** | `UserMotor_Define1.h` | 填 `Rs / Ld / Lq / 磁链 / 极对数`，换电机只改这里 |
| **4** | `Zone_Driver.c` | 在 `driver_ops[]` 表里实现 PWM 下发、ADC 读取、编码器/霍尔、温度、CAN/UART、tick |
| **5** | `UnitLib_Main.c` | 在 `main_high_* / main_low_value_* / main_master_*` 里把积木连起来 —— 这一步和 Simulink 里拖线一模一样 |

---

## 2.三十秒看懂 v4：四层架构

> *「一层管一件事。你的代码不打架。」*
> *"One layer, one job. Your code stops fighting itself."*

| 层 | 前缀 | 管什么 | 你动不动 |
|:---|:-----|:-------|:---------|
| **① Sguan 固件库** | `Sguan_*` | 算法积木本体：传函、控制器、观测器、滤波器、SVPWM、Modbus、状态机、数学库 | 基本不动，只跟着升级 |
| **② UnitLib 应用库** | `UnitLib_*` | 积木怎么配、怎么连、用哪些 —— 每个应用场景一套独立的使用逻辑 | **你要改的地方** |
| **③ UserMotor 电参库** | `UserMotor_*` | 用的什么电机：Rs、Ld、Lq、磁链、极对数、控制器参数 | 换电机改这里 |
| **④ Zone 用户驱动层** | `Zone_*` | 用的什么单片机：PWM、ADC、编码器、霍尔、温度、CAN/UART | 换板子改这里 |

几个设计上的取舍，用起来能感觉到：

- **少用 C 语言标准库**：内部用 `math_memset` / `math_memcpy` 这类自实现替掉 libc，不依赖堆，裸机、DSP、小容量 MCU 都塞得下。而且这 46 个 `math_*` 函数**全部是弱定义（`__weak`）**，编译器支持时你可以整段换成硬件实现。
- **一个实例数组管所有电机**：`sguanfoc[CONFIG_MOTOR]`，1–6 路电机各自独立的状态、参数、通信地址，互不干扰。
- **驱动是函数指针表**：`driver_ops[n]` 里 38 个钩子（PWM 下发、ADC 读取、编码器、霍尔、温度、启停、6 个运行态回调、13 个故障回调），你实现多少就填多少。
- **固件库向下兼容**：v3 时代的算法没有丢，它们被重新长成了一块块积木，老功能还在，新模块继续加。

---

## 3.像搭 Simulink 一样搭 FOC

> *「一块积木。一个 loop。一对输入输出。」*
> *"One block. One loop. One input/output pair."*

整套框架的核心只有一句话：**每块算法积木都是「一个结构体 + 一个 `transfer_xxx_loop()` + 一对 `in.input` / `out.output`」**。所以连线就是赋值，串级就是顺序调用。

```c
/* UnitLib_Main.c —— 你的控制链路就写在这里（摘自配套应用库 eg1） */
void main_high_current_m1(SguanFoc *sguan){
    /* ① Clarke / Park 变换到 DQ 轴 */
    math_clarke1(&sguan->current.real_ialpha, &sguan->current.real_ibeta,
                 sguan->current.real_ia, sguan->current.real_ib, sguan->current.real_ic);
    math_park(&sguan->current.real_id, &sguan->current.real_iq,
              sguan->current.real_ialpha, sguan->current.real_ibeta,
              sguan->foc.sine, sguan->foc.cosine);

    /* ② 电流低通：一块 LPF 积木，喂输入 → 跑一拍 → 取输出 */
    sguan->transfer.lpf1_ch[LPF_D]->in.input = sguan->current.real_id;
    sguan->transfer.lpf1_ch[LPF_Q]->in.input = sguan->current.real_iq;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_D]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_Q]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[LPF_D]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[LPF_Q]->out.output;
}
```

积木和仿真模型是一一对应的，参数口径也是同一套（Simulink 的 `InitFcn` 里那几个 `kp/ki/wc/gain`，填进 C 端就是同一份）：

| Simulink 模型 | C 积木块 | 调用方式 |
|:---|:---|:---|
| `Pid.slx` | 传统闭环控制器（含微分滤波） | `transfer_pid_loop()` |
| `Pir.slx` | 比例积分谐振调节器 | `transfer_pir_loop()` |
| `Ladrc1.slx` / `Ladrc2.slx` | 一阶 / 二阶线性自抗扰 | `transfer_ladrc1_loop()` / `transfer_ladrc2_loop()` |
| `Smc.slx` | 指数趋近率滑模控制 | `transfer_smc_loop()` |
| `Dpcc.slx` | 增量式电流预测控制 | `transfer_dpcc_loop()` |
| `Lpf1.slx` / `Lpf2.slx` | 一阶 / 二阶低通 | `transfer_lpf1_loop()` / `transfer_lpf2_loop()` |
| `Tpnf.slx` | 三参数陷波（HFI 基频/高频分离靠它） | `transfer_tpnf_loop()` |
| `Smo.slx` | 静止坐标系滑模观测器 + PLL | `transfer_smo_loop()` |
| `Hfi.slx` | 高频正弦注入 + 解调 | `transfer_hfi_loop()` |
| `Rls.slx` | 电机参数在线辨识 | `transfer_rls_loop()` |
| `Ekf.slx` | 扩展卡尔曼滤波 | `transfer_ekf_loop()` |

![Simulink Pid 模块](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Pid.png)

<p align="center"><sub>▲ Pid.slx：位置式 PID + 微分滤波，InitFcn 里的 kp / ki / kd / wc 就是 C 端参数表里的那一份</sub></p>

![Simulink Smo 模块](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Smo.png)

<p align="center"><sub>▲ Smo.slx：静止坐标系滑模观测器 + 正交锁相环，反电动势预估、限幅、PLL 参数全在图里</sub></p>

![Simulink Hfi 模块](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Hfi.png)

<p align="center"><sub>▲ Hfi.slx：Q 轴高频分量提取 → PLL 解算角度 → DQ 基频分离，窄带通 + 三参数陷波都是现成积木</sub></p>

> 🔍 **能力边界说清楚**：控制器、观测器、滤波器、锁相环、传函类积木全部有对应的 Simulink 模型，也全部通过仿真验证（延时、积分、微分这类基础积木直接调用）；其中电流环、速度环、位置环、SMO / HFI 无感、LADRC、SMC、RLS 辨识等常用链路已在实物上跑过。

---

## 4.算法积木一览

> *「36 块积木。三个位置。留给你自己发挥。」*
> *"36 blocks. Three slots. The rest is yours."*

| 分类 | 数量 | 积木 |
|:---|:--:|:---|
| **控制器** | 6 | PID / PIR / LADRC1（一阶自抗扰）/ LADRC2（二阶自抗扰）/ SMC（指数趋近率滑模）/ DPCC（增量式电流预测） |
| **无感观测器** | 7 | SMO（滑模）/ NFO（非线性磁链）/ AFO（有效磁链）/ HFI（高频正弦注入）/ ROLO（降阶龙伯格）/ MRAS（模型参考自适应）/ EKF（扩展卡尔曼） |
| **辨识与扰动** | 2 | RLS（电机参数在线辨识）/ DOB（超螺旋滑模扰动观测器） |
| **滤波器** | 9 | LPF1 / LPF2 / HPF1 / HPF2 / BPF1 / BPF2 / SOGI / NF（陷波）/ TPNF（三参数陷波） |
| **锁相与传函** | 9 | PLL（开环锁相环）/ Transfer1~5（典型一~五阶传函）/ Integrator / Derivative / Hall（三霍尔） |
| **延时环节** | 3 | Delay1 / Delay2 / Delay3（延时 1~3 拍，做采样对齐和相位补偿用） |
| **用户自定义** | 3 | USER0 / USER1 / USER2（照着积木模板写自己的观测器，接口不用改） |
| **数学库（底层）** | 46 | `math_*` 全套：类型转换、三角函数、坐标变换、SVPWM / 单电阻采样、矩阵求逆……**全部 `__weak`，可被重写或换成硬件计算** |

前七类是算法积木（36 块可配置 + 3 个用户槽位），最后一类是垫在它们底下的数学地基（46 个函数）——不是同一类东西，放一起只是想让你一眼看全。

另有 `Sine / Cosine / SinCos / Tan / Atan` 这 5 个三角函数积木（在传函模块里），它们背后调的就是 `math_sin / math_cos / math_atan`。

**积木用几块就开几块。** 全在 `UnitLib_Define0.h`：

```c
#define DEFINE0_NUM0_LPF1       2       // (uint8_t)一阶低通：开 2 块
#define DEFINE0_NUM0_PID        3       // (uint8_t)传统闭环控制器：开 3 块
#define DEFINE0_NUM0_SMO        1       // (uint8_t)"无感"滑模观测器：开 1 块
#define DEFINE0_NUM0_EKF        0       // (uint8_t)"无感"扩展卡尔曼：不用，留 0

#define DEFINE0_MOTOR_COUNT     1       // (uint8_t)1-6 的电机控制数量
#define DEFINE0_MOTOR_MATH      0       // (uint8_t)0-3：0=float，1=double，2=Q15，3=Q31
```

### 数学库 MATH：46 个函数全部 `__weak`，想换哪个就换哪个

`Sguan_Math.c` 里的 46 个全局函数**全部用 `__LOCAL_WEAK` 修饰**。文件开头会自动探测编译器（Keil AC5 / AC6、IAR、GCC、Clang、TI、GHS、TASKING），支持就展开成 `__weak` / `__attribute__((weak))`。

这意味着：**你在自己工程里写一个同名同签名的函数，链接器就自动用你的版本顶掉库里的** —— 不改库、不加宏、不打补丁。

```c
/* 你自己的工程里，同名同签名再写一遍，库里的实现就被顶掉了 */
SguanQ math_sqrt(SguanQ x){
    return (SguanQ)__builtin_sqrtf((float)x);   // 或者直接用 FPU 的 VSQRT / 定点开方指令
}
```

实际能拿来干的事：

- `math_sin` / `math_cos` / `math_sin_cos` → 换成 CORDIC 硬件或 DMA 查表；
- `math_sqrt` / `math_div` → 换成 FPU、硬件除法器或快速倒数；
- `math_clarke1` / `math_park` / `math_svpwm` → 换成 DSP 指令、SIMD 或定点汇编；
- `math_memset` / `math_memcpy` → 换成带 Cache / 位宽优化的版本；
- `math_atan` → 换成你惯用的分段线性近似。

编译器不支持 `__weak` 时 `__LOCAL_WEAK` 自动展开为空，库照常链接；也可以自己提前 `#define __LOCAL_WEAK` 指定写法。

**它到底能算什么：**

| 分类 | 函数（全部 `__weak`） |
|:---|:---|
| 类型与基值 | `math_from_float` / `math_to_float` / `math_add` / `math_sub` / `math_mul` / `math_div` / `math_convert_base` |
| 三角函数 | `math_sin` / `math_cos` / `math_sin_cos` / `math_tan` / `math_atan`（查表 + 插值：正弦 512 点、反正切 91 点，float / Q15 / Q31 各一套表） |
| 常规数学 | `math_sqrt` / `math_pow` / `math_ln` / `math_log2` / `math_abs` / `math_max` / `math_min` / `math_max3` / `math_limit` / `math_sign` / `math_normalize` / `math_rad_loop` / `math_correct` |
| 参数与单位 | `math_find_base`（2 的幂基值）/ `math_find_unit`（Hz ↔ Rad/s ↔ Rpm）/ `math_find_wo`（双线性变换预畸变） |
| 坐标变换 | `math_clarke0` / `math_clarke1` / `math_iclarke` / `math_park` / `math_ipark` |
| 调制与采样 | `math_spwm` / `math_svpwm` / `math_swpwm` / `math_singlers_begin` / `math_singlers_end`（SVPWM 扇区 + 单电阻采样电流重构） |
| 内存与矩阵 | `math_memset` / `math_memcpy` / `math_strcmp` / `math_matrix3_inv` |

同一套接口覆盖 `float / double / Q15 / Q31` 四种格式：`math_from_float` / `math_to_float` 负责物理量与内部量互转，定点走编译期宏切换，**业务代码一行都不用改**。

---

## 5.状态机管理

> *「每个状态都有进入条件、退出事件和错误码。调参时不再靠猜。」*
> *"Every state has an entry, an event, and an error code. No more guessing."*

![SguanFOC v4 状态机管理](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_StateMachine.svg)

<p align="center"><sub>▲ v4 状态机：standby → ready → start → com 四段推进，13 类故障随时打断；括号里标的是触发它的 loop</sub></p>

**分四大类：**

| 大类 | 状态 | 干什么 |
|:---|:---|:---|
| **待机** | `status_standby` | 只允许待机回调，PWM 关闭 |
| **初始化** | `status_ready_temp` → `status_ready` → `status_start0_idle` → `status_start1_vector` → `status_start2_current` → `status_start3_angle` | 清实例、跑 `transfer_init`、按序点亮矢量/电流/角度计算，最后开 PWM |
| **正常运行** | `status_idle` / `status_com` / `status_value_above` / `status_value_below` | 数值保持与高/低区间判定，控制链路全开 |
| **故障保护** | `status_overvoltage` … `status_fault2` | 关 PWM、记录错误码、等复位事件 |

**权限阶梯**（`state_permission0_idle` → `1_vector` → `2_current` → `3_angle` → `4_com`）：每放开一档，高频 loop 就多跑一段 —— 是**叠加**而不是覆盖，所以"只开 PWM 不跑控制"这种调试态天然存在。

**每路电机 11 个 loop 函数，加 3 个全局 loop：**

| 分类 | 函数 | 跑在哪 |
|:---|:---|:---|
| 高频（5） | `main_high_idle_*` / `main_high_vector_*` / `main_high_current_*` / `main_high_angle_*` / `main_high_com_*` | PWM 周期中断 |
| 低频（1） | `main_low_value_*` | 1ms 调度中断，喂状态机实时量（母线电压、电流、三路温度、tick） |
| 主循环（5） | `main_master_ready_*` / `main_master_idle_*` / `main_master_vector_*` / `main_master_current_*` / `main_master_angle_*` | `while(1)`，跑初始化流程 |
| 全局（3） | `sguanfoc_master_loop()` / `sguanfoc_modbus_loop()` / `sguanfoc_printf_loop()` | 主循环 + 通信中断 |

**错误码表**（`MOTORSTATUS_ERROR_*`）：

| 码 | 状态 | 含义 | 码 | 状态 | 含义 |
|:--:|:---|:---|:--:|:---|:---|
| `0x00` | `ERROR_ZERO` | 正常 | `0x07` | `overtemp_driver` | 功率器件过温 |
| `0x01` | `overvoltage` | 过压 | `0x08` | `undertemp_driver` | 功率器件低温 |
| `0x02` | `undervoltage` | 欠压 | `0x09` | `overtemp_pcb` | 驱动板过温 |
| `0x03` | `overcurrent_moment` | 瞬态过流 | `0x0A` | `undertemp_pcb` | 驱动板低温 |
| `0x04` | `overcurrent_stable` | 稳态过流 | `0x0B` | `fault0` | 外部传入故障 0（失速/卡死等） |
| `0x05` | `overtemp_motor` | 电机过温 | `0x0C` | `fault1` | 外部传入故障 1（短路/缺相等） |
| `0x06` | `undertemp_motor` | 电机低温 | `0x0D` | `fault2` | 外部传入故障 2 |

`fault0/1/2` 的触发信号和门限都由你自己定：把判断结果丢给 `motorstatus.data.fault_flag0/1/2`，剩下的关 PWM、记录错误码、故障回调，状态机全包。

---

## 6.Modbus 私有协议

> *「一帧 8 字节。CAN 一条报文，串口一个小包。」*
> *"8 bytes a frame. One CAN message. One tiny serial packet."*

![SguanFOC v4 Modbus 私有协议](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_Modbus.svg)

<p align="center"><sub>▲ 上：主机发送 / 从机应答的帧结构；下：功能码与寄存器区的对应关系（写区 + 读区）</sub></p>

**帧结构（固定 8 字节）：**

| 字节 | `[0]` | `[1]` | `[2]~[5]` | `[6]~[7]` |
|:---|:---|:---|:---|:---|
| 内容 | 从机 ID | 功能码 | 数据：float32，**低字节在前** | CRC16，**低字节在前** |

- **CRC16/Modbus**：`poly = 0xA001`、`init = 0xFFFF`，只算前 6 字节。
- **一帧塞进一条 CAN 报文**（正好 8 字节数据段），也能走 UART；`MODBUS_MODE` 一行宏切主/从：`0` = 主站，`1` = 从站。
- **功能码 = 寄存器编号**，前半区写、后半区读，寄存器表在 `UnitLib_UserRTU.h`，用户自己增删。

**默认寄存器表：**

| 功能码 | 写区（主站 → 从站） | 功能码 | 读区（从站 → 主站） |
|:---|:---|:---|:---|
| `0x00` | `write_ready` 就绪指令 | `0x09` | `read_speed` 实际机械角速度 |
| `0x01` | `write_start` 启动指令 | `0x0A` | `read_position` 实际机械角度 |
| `0x02` | `write_standby` 待机指令 | `0x0B` | `read_id` 实际 D 轴电流 |
| `0x03` | `write_speed` 期望机械角速度 | `0x0C` | `read_iq` 实际 Q 轴电流 |
| `0x04` | `write_position` 期望机械角度 | `0x0D` | `read_ud` 实际 D 轴电压 |
| `0x05` | `write_id` 期望 D 轴电流 | `0x0E` | `read_uq` 实际 Q 轴电压 |
| `0x06` | `write_iq` 期望 Q 轴电流 | `0x0F` | `read_status` 状态机状态 |
| `0x07` | `write_ud` 期望 D 轴电压 | `0x10` | `read_vbus` 母线电压 |
| `0x08` | `write_uq` 期望 Q 轴电压 | `0x11` | `read_ibus` 母线电流 |
| | | `0x12` | `read_temp` 温度 |

**举个例**（从机地址 `0x0A`，功能码 `0x03` 写速度 3.928 rad/s）：

```
主机 → 0A 03 5A 64 7B 40 34 B6      // 地址 + 功能码 + float(3.928) + CRC16
从机 → 0A 03 5A 64 7B 40 34 B6      // 写命中：原帧回显，主机比对一致才算成功
```

写入走"原帧回显"，读走"从机打包回传"—— 不握手、不重传，主站靠回帧比对自证，`modbus->flag` 就是结果位。

---

## 7.📁仓库结构

```
SguanFOC库v4(高度自由模块化foc系统，终阶)/
│
├── ① Sguan 固件库 ─────────── 管算法模块实现（向下兼容，功能只增不减）
│   ├── SguanFOC.c/h                # 核心框架、实例数组、三段 loop 入口
│   ├── Sguan_Config.h              # 把 UnitLib 的宏转成固件库配置
│   ├── Sguan_Value.h               # 全局常量、基值、宏定义
│   ├── Sguan_Math.c/h              # 数学运算 + Clarke/Park/SVPWM
│   ├── Sguan_Method.c/h            # 方式方法：数据类型扩展与封装
│   ├── Sguan_Transfer.c/h          # 传函模块：36 块积木的本体（最大的一块）
│   ├── Sguan_Modbus.c/h            # 8 字节私有协议，CRC16，主/从
│   ├── Sguan_MotorStatus.c/h       # 状态机：每路 11 个 loop 的调度器
│   └── Sguan_Printf.c/h            # JustFloat 波形 + printf 重定向
│
├── ② UnitLib 应用库 ───────── 管算法怎么搭配、用哪些（每个场景一套）
│   ├── UnitLib_Define0.h           # 积木数量、电机路数、数值格式、定点基值
│   ├── UnitLib_Design.h            # 场景内的积木编号（LPF_D / PLL_OWN ...）
│   ├── UnitLib_Main.c/h            # ★ 控制链路就搭在这里
│   ├── UnitLib_UserControl.c/h     # 用户指令：模式切换、目标值下装
│   ├── UnitLib_UserObservator.c/h  # 用户观测器：接自己的无感算法
│   ├── UnitLib_UserRTU.c/h         # 寄存器表：写区 + 读区
│   └── UnitLib_Patch.c/h           # 传函运算补丁：临时修/补丁逻辑
│
├── ③ UserMotor 电参库 ──────── 管用的什么电机（一个应用库下可挂多个电参库）
│   ├── UserMotor_Define1.h         # Rs / Ld / Lq / 磁链 / 极对数 / 方向
│   └── UserMotor_Parameter.c/h     # 电机参数 + 控制器参数表（parameter_control_settings_*）
│
└── ④ Zone 用户驱动层 ───────── 管用的什么单片机（无版本更迭）
    ├── Zone_Define2.h              # 硬件宏：母线电压、ETA、ADC 精度/增益、采样电阻、方向
    └── Zone_Driver.c/h             # driver_ops[] 驱动能力表 + CAN/UART/tick 收发
```

**34 个文件，四层各管一件事。** 换电机不碰驱动，换板子不碰算法，换算法不碰电机参数。

---

## 8.配套资源

> *「模型。上位机。例程。你想抄的都在。」*
> *"Models. Host software. Examples. Everything you want to steal."*

### ① 配套 Simulink 模型开源[算法原理图]

**31 个 `.slx` 模型 + 31 张对应原理图**，覆盖控制器、观测器、滤波器、锁相环与传函类积木：`Pid / Pir / Ladrc1 / Ladrc2 / Smc / Dpcc / Lpf1 / Lpf2 / Hpf1 / Hpf2 / Bpf1 / Bpf2 / Sogi / Nf / Tpnf / Pll / Dob / Rls / Smo / Nfo / Afo / Hfi / Rolo / Mras / Ekf / Hall / Transfer1~5`。

每个模型都在 `InitFcn` 里写好了参数计算（比如 `kp = sqrt(2)*wc`），和 C 端参数表同一套口径 —— 仿真调完直接搬进固件。**Apache-2.0 授权。**

### ② 配套电控上位机及FOC说明书

- **Sguan 电控上位机**：走 8 字节 Modbus 私有协议，实时看波形、下发目标值（当前版本，后续会改版，以实际发布为准）。
- **`Sguan使用说明书.pdf`**：v4 API 与调参手册，就在这个文件夹里（当前为 v4 版）。
- **16 个离线网页工具**（双击就能用，不用联网）：FOC PI 计算器、SVPWM 单电阻采样可视化、PFC 功率因数校正、复频域 DFT、IQmath 定点化数值运算器、IQmath 基值计算（标幺化）、DQ 轴电感和磁链计算、FOC 核心公式查表、S 型曲线（100 点线性插值）、双线性变换预畸变补偿、矩阵×向量求解器、GM6020 CAN 指令计算器、单精度浮点转 uint8_t、TPNF 三参数陷波器、电机运行 SVPWM 观测站、MakeFile 转 VSCode 工具。
- **VSCode 编译配置工具**：`Makefile` 一键转 VSCode 工程。

### ③ 配套电机 v4 各场景的应用库[源码例程]

- **`[eg1] 有感三环 + 柔顺控制 + 电机参数在线辨识`**：完整应用库，可直接编译对照 `UnitLib_Main.c` 看三环怎么搭（含实物图示与工程源码，STM32G4 三电阻下桥臂采样 + VCE2755Q 编码器 + 4006KV380 电机，24V 测试）。
- **`[eg2] 有感三环 + 无感 HFI / SMO / MRAS / NFO`**：有感三环 + 四种无感方案——HFI 高频注入、SMO 滑模观测器、MRAS 模型参考自适应、NFO 非线性磁链，共 10 种运行模式（电压开环 / 电流单闭环 / 速度环 / 位置三环 / VF / IF / 纯 HFI / VF 切 SMO / IF 切 MRAS / 纯 NFO），含实物图示与工程源码。
- **`[eg3] HALL 加 PLL 的三霍尔 FOC（纯 Q15 定点）`**：CW32L012 平台、双电阻下桥臂采样、三霍尔 + PLL 的方案，全程 Q15 定点运算（`DEFINE0_MOTOR_MATH=2`），电压开环 / 速度-电流环两种运行模式，含实物图例与工程源码。
- **`[eg4] 步进电机的有感三环（SguanFOC 扩展）`**：两相步进电机跑有感三环——两相电流直接作 α/β 轴、电流环用 PIR，4 种运行模式；STM32G4 双电阻下桥臂采样 + VCE2755Q 编码器 + 42DND005C-22D18(CZ) 电机，12V 测试，含实物图例与工程源码。
- **`[eg5] 待开发，欢迎投稿`**：欢迎把你的场景做成应用库发过来。

### ④ 官网 [sguanfoc.com](https://sguanfoc.com)

在线工具箱、版本下载、文档入口都在官网：**[https://sguanfoc.com](https://sguanfoc.com)** ｜ [工具箱](https://sguanfoc.com/tools.html) ｜ [下载](https://sguanfoc.com/download.html) ｜ [库介绍](https://sguanfoc.com/library.html)

---

## 9.📋版本路线图

```
SguanFOC Library Evolution
═══════════════════════════════════════════════════════════════

SguanFOC库v3.0.0 ->  [MIT]
定位：有感FOC电机控制算法库  浮点运算
电机状态机  优化的数学运算  Justfloat串口协议
PLL锁相环速度跟踪  PID闭环控制  IMC内模思想
LADRC线性自抗扰控制  MTPA最大转矩比控制  前馈解耦
巴特沃斯滤波器  printf重定向  用户接口提供

SguanFOC库v3.0.1 ->  [MIT]
定位：有感FOC电机控制算法库  Q31定点运算
在v3.0.0能力基础上，STA超螺旋滑模替换，适配无FPU的MCU

SguanFOC库v3.1.0 ->  [MIT]
定位：无感FOC电机控制算法库  浮点运算
HFI高频正弦波注入与转子位置估算  谐波抑制
SMO静止坐标系滑模观测器算法  NLFO非线性磁链观测器  AFO有效磁链
DOB超螺旋滑模扰动观测器  弱磁控制  抗齿槽算法
角度相位延迟补偿  死区补偿  NSD转子极性辨识  电机参数辨识
SPWM与三次谐波注入  SMC/STA/LADRC/PID  PLL  MTPA  三种二阶滤波器

SguanFOC库v3.1.1 ->  [MIT]
定位：无感FOC电机控制算法库  Q31定点运算
在v3.1.0能力基础上定点化，适配无FPU、算力受限的量产项目

SguanFOC库v4    ->  [Apache-2.0]
定位：高度自由模块化FOC系统（终阶）
四层架构：Sguan固件库 / UnitLib应用库 / UserMotor电参库 / Zone驱动层
36块可配置算法积木 + 3个用户自定义槽位  "像搭Simulink一样搭FOC"
1-6路电机  4种全局数值格式(float/double/Q15/Q31)  少用C标准库
46个math_*函数全弱定义(__weak)：三角/坐标变换/SVPWM 都能被重写成硬件实现
每路11个loop + 3个全局loop 的状态机调度 + 13类故障码  Modbus私有协议8字节跑CAN和UART
传函/积分/微分/延时/锁相环/霍尔  参数在线辨识  扰动观测  电流预测控制
═══════════════════════════════════════════════════════════════
```

> 🕰️ **v3.0.0 ~ v3.1.1 的源码仍在仓库对应目录里**，需要旧版（或手头 MCU 还没准备好上 v4）直接进对应文件夹拿；v4 是当前主线。

---

## 10.Star 趋势(^^)

> *「点个 Star。收藏项目。你的同行都在用。」*
> *"Hit the star. Bookmark it. Your peers are already using it."*

<a href="https://www.star-history.com/?repos=Sguan-ZhouQing%2FSguanFOC_Library&type=date&legend=top-left">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&theme=dark&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
   <img alt="Star History Chart" src="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
 </picture>
</a>

---

## 11.License

**v4 及配套 Simulink 模型** 采用 **Apache-2.0** 开源：

- 可以**自由使用、修改、分发、商用**，无需授权、无需付费；
- 需要**保留版权声明与许可证条款**；
- 附带**明确的专利授权**，公司项目里用更放心。

**v3.0.0 / v3.0.1 / v3.1.0 / v3.1.1** 继续保持 **MIT** 协议。

> 📄 详见 [LICENSE-APACHE](LICENSE-APACHE) 与 [LICENSE-MIT](LICENSE-MIT)

---

## 12.Connect 源代码作者

星必尘Sguan 是一名嵌入式算法工程师、开源硬件爱好者、独立开发者。代表作：SguanFOC 开源项目（GitHub FOC 算法库）。全平台分享电机控制、嵌入式开发与开源硬件技术。

| 平台 | 账号 | 链接 |
|---|---|---|
| 官网 | SguanFOC | [https://sguanfoc.com](https://sguanfoc.com) |
| GitHub | Sguan-ZhouQing | https://github.com/Sguan-ZhouQing |
| B 站 | 星必尘Sguan | [https://space.bilibili.com/564956515](https://space.bilibili.com/564956515) |
| 抖音 | 星必尘Sguan | 抖音号：dy9q15ail4xc |
| 粉丝群 | 【Sguan(^^)】水友快乐屋 | 群号：716279199 |
| 邮箱 | 技术交流 | 3464647102@qq.com |

技术咨询、项目合作、应用库投稿 → 通过以上平台或邮箱联系即可。

---

## 13.致自己，也致大家！

SguanFOC 写了一年多，大部分时间是一个人，对着屏幕。

这几年，AI 像一阵风，吹得人有点站不稳。它总在耳边提醒你：你随时会被替代，节奏永远由它牵着走。
我也怀疑过——半夜关掉电脑，会突然想，自己敲的这些东西，还值不值得。
后来慢慢想明白：很多焦虑，其实是杞人忧天。

只是有一件事，我越来越确定：代码越便宜，越危险。
AI 可以一口气吐出成千上万行代码，像下雨一样；可雨下得越多，地上就越泥泞。
一套库真正的价值，不在它写得多快、多满，而在它能不能被读懂、被接手、被活下去。
结构清晰，命名合理，逻辑简单——这三件事，才决定它三年后还站不站得住。
最终昂贵的，从来不是写代码，而是维护一个已经失控的代码库。

所以这个库做了四层，各管一件事；所以我坚持手搓命名、注释和结构，把重复的、机械的脑力活交给 AI。
我想让它既可靠、又稳定，也想让几年后的自己打开它时，不用猜。

写它最大的感受，其实不是「我做了个多厉害的东西」。
而是：真正难的，从来不是把功能做出来。
是让它过了很久，还愿意被人打开。
代码会越来越便宜，这大概挡不住。
但一个被认真对待过的代码库，它的秩序，它的克制，它每一条注释背后那一点点耐心——这些东西，AI 替不了，也不该替。

致自己，也致大家。
愿我们都不被焦虑牵着走；愿我们写下的东西，很多年以后，还能被人温柔地打开。

<p align="center"><sub>星必尘Sguan · 2026</sub></p>

---

<p align="center">
  <b>SguanFOC v4 - 让电机控制更自由</b> 🚀
</p>

<p align="center">
  <img src="https://img.shields.io/badge/⭐-无论您是大佬或者小白，在此电机控制代码项目中，如果对你有帮助，请给我们一个Star！-brightgreen">
</p>
