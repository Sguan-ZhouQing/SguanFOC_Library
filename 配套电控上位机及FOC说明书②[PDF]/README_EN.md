# SguanFOC v4 - A Highly Modular FOC System ![Brushless Motor](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/MOTOR.svg)

> *"Pure C. Stack the blocks. Your motor spins like silk."*

[![Version](https://img.shields.io/badge/Version-v4-blue)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![License](https://img.shields.io/badge/License-Apache--2.0-green)](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/LICENSE-APACHE)
[![Language](https://img.shields.io/badge/Language-C-00599C)](https://en.wikipedia.org/wiki/C_(programming_language))
[![Platform](https://img.shields.io/badge/Platform-ARM%20%7C%20DSP%20%7C%20Any%20C%20MCU-orange)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![Motors](https://img.shields.io/badge/Motors-1--6-red)](https://github.com/Sguan-ZhouQing/SguanFOC_Library)
[![Website](https://img.shields.io/badge/Website-sguanfoc.com-blue)](https://sguanfoc.com)
[**English**](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/README_EN.md) | [**中文**](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/README.md)

<br>

**Pull the motor, the algorithms, the numeric types, the communication and the driver layer apart — then let you put them back together with blocks.**

No more editing lines of constants inside the library's `.c` files: motor parameters live in `UserMotor`, hardware hooks live in `Zone`, the control chain lives in `UnitLib`, and the algorithm blocks live in `Sguan_Transfer`. You decide **how to assemble it**, never **which line to hack**.

**Sguan firmware library → UnitLib application library → UserMotor parameter library → Zone driver layer.** Four decoupled layers. `DEFINE0_MOTOR_COUNT` decides 1 or 6 motors; `DEFINE0_MOTOR_MATH` switches between `float / double / Q15 / Q31` — one macro each.

**Every block you see has a Simulink model that maps to it one-to-one.** Not a paper screenshot, not a proof of concept — just C language + MCU.

![SguanFOC v4 code framework](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_Framework.svg)

<p align="center"><sub>
  ▲ [v4 code framework] the four layers and their file-inclusion relationships — who owns the algorithms, who owns the assembly, who owns the motor, who owns the MCU (plus the v4 coding conventions)
  👉 <a href="https://www.bilibili.com/video/BV13e9gBEEce?vd_source=7aed43223d7aff10698a55de16717980">Watch the latest SguanFOC porting video (Bilibili)</a>
</sub></p>

> 📣 **v4 and its Simulink models are open-sourced under Apache-2.0; the v3 series stays MIT.** Free for personal and commercial use, no authorization required. Cross-platform universal... ARM, DSP, any C-language MCU can use it!

---

## 1. Simple Start 🚀

> *"Include the header. Three loops. Motor closes loop."*

```c
#include "SguanFOC.h"

int main(void){
    MCU_Init();                              // ① Your MCU platform + peripheral init: TIM / ADC / CAN / UART
    while(1){
        sguanfoc_master_loop();              // ② Init + communication transmit (Modbus private protocol / JustFloat)
        for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
            sguanfoc[i].func_master_loop();  // ③ Init sequence + state machine advance (main-loop task)
        }
    }
}

void TIM1_IRQHandler(void){                  // PWM period interrupt: high frequency
    for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
        sguanfoc[i].func_high_loop();        // ④ Current loop, angle calculation, SVPWM, fault detection
    }
}

void TIM2_IRQHandler(void){                  // 1 ms scheduling interrupt: low frequency
    for(uint8_t i = 0; i < CONFIG_MOTOR; i++){
        sguanfoc[i].func_low_loop();         // ⑤ State machine transitions, fault protection, temperature monitoring
    }
}

void CAN1_RX0_IRQHandler(void){              // CAN interrupt: Modbus private protocol, 8 bytes per frame
    sguanfoc_modbus_loop(can_rx_data);
}

void USART1_IRQHandler(void){                // Serial interrupt: JustFloat / printf debugging
    sguanfoc_printf_loop(uart_rx_buff, uart_rx_len);
}
```

**Five steps to get running:**

| Step | Where | What |
|:----:|:------|:-----|
| **1** | the whole `SguanFOC库v4(...)` folder | Add all 34 files to your project; a single `#include "SguanFOC.h"` |
| **2** | `UnitLib_Define0.h` | Change each block count from `0` to `N` (leave `0` and it costs nothing); set motor count and numeric format |
| **3** | `UserMotor_Define1.h` | Fill in `Rs / Ld / Lq / flux / pole pairs`; a new motor only touches this file |
| **4** | `Zone_Driver.c` | Implement the `driver_ops[]` table: PWM output, ADC reads, encoder/Hall, temperatures, CAN/UART, tick |
| **5** | `UnitLib_Main.c` | Wire the blocks inside `main_high_* / main_low_value_* / main_master_*` — exactly like dragging lines in Simulink |

---

## 2. Understand v4 in 30 Seconds: The Four Layers

> *"One layer, one job. Your code stops fighting itself."*

| Layer | Prefix | Owns | Do you touch it? |
|:---|:-----|:-------|:---------|
| **① Sguan firmware library** | `Sguan_*` | The blocks themselves: transfer functions, controllers, observers, filters, SVPWM, Modbus, state machine, math library | Barely — you just upgrade |
| **② UnitLib application library** | `UnitLib_*` | How the blocks are configured and wired, and which ones are used — one independent logic per scenario | **This is where you work** |
| **③ UserMotor parameter library** | `UserMotor_*` | Which motor: Rs, Ld, Lq, flux, pole pairs, controller gains | Change motor → change here |
| **④ Zone user driver layer** | `Zone_*` | Which MCU: PWM, ADC, encoder, Hall, temperature, CAN/UART | Change board → change here |

A few deliberate trade-offs you will notice in use:

- **Minimal C standard library** — `math_memset` / `math_memcpy` and friends replace libc, nothing touches the heap. Bare-metal, DSP and small-flash MCUs all fit. Better still, all 46 `math_*` functions are **weak (`__weak`)**: where the compiler supports it you can swap the whole math layer for hardware implementations.
- **One instance array for all motors** — `sguanfoc[CONFIG_MOTOR]`: 1–6 motors, each with its own state, parameters and communication address, fully independent.
- **Drivers are function-pointer tables** — 38 hooks in `driver_ops[n]` (PWM output, ADC reads, encoder, Hall, temperatures, start/stop, 6 runtime-state callbacks, 13 fault callbacks). Fill in as many as you need.
- **The firmware library stays backward compatible** — nothing from the v3 era was thrown away; it was re-grown into blocks, and new modules keep being added.

---

## 3. Build FOC the Way You Build Simulink

> *"One block. One loop. One input/output pair."*

The whole framework reduces to one sentence: **every algorithm block is "a struct + a `transfer_xxx_loop()` + an `in.input` / `out.output` pair"**. So wiring is assignment, and cascading is sequential calls.

```c
/* UnitLib_Main.c — your control chain lives here (excerpt from the bundled example library eg1) */
void main_high_current_m1(SguanFoc *sguan){
    /* ① Clarke / Park transform to the DQ frame */
    math_clarke1(&sguan->current.real_ialpha, &sguan->current.real_ibeta,
                 sguan->current.real_ia, sguan->current.real_ib, sguan->current.real_ic);
    math_park(&sguan->current.real_id, &sguan->current.real_iq,
              sguan->current.real_ialpha, sguan->current.real_ibeta,
              sguan->foc.sine, sguan->foc.cosine);

    /* ② Current low-pass: one LPF block — feed the input, run one step, take the output */
    sguan->transfer.lpf1_ch[LPF_D]->in.input = sguan->current.real_id;
    sguan->transfer.lpf1_ch[LPF_Q]->in.input = sguan->current.real_iq;
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_D]);
    transfer_lpf1_loop(sguan->transfer.lpf1_ch[LPF_Q]);
    sguan->current.real_id = sguan->transfer.lpf1_ch[LPF_D]->out.output;
    sguan->current.real_iq = sguan->transfer.lpf1_ch[LPF_Q]->out.output;
}
```

Blocks map one-to-one onto the simulation models, and the parameter conventions are shared (the `kp / ki / wc / gain` values in a model's `InitFcn` are the very same values in the C-side parameter tables):

| Simulink model | C block | Call |
|:---|:---|:---|
| `Pid.slx` | Classic closed-loop controller (with derivative filtering) | `transfer_pid_loop()` |
| `Pir.slx` | Proportional-integral-resonant regulator | `transfer_pir_loop()` |
| `Ladrc1.slx` / `Ladrc2.slx` | First- / second-order linear ADRC | `transfer_ladrc1_loop()` / `transfer_ladrc2_loop()` |
| `Smc.slx` | Exponential-reaching-law sliding mode control | `transfer_smc_loop()` |
| `Dpcc.slx` | Incremental current predictive control | `transfer_dpcc_loop()` |
| `Lpf1.slx` / `Lpf2.slx` | First- / second-order low-pass | `transfer_lpf1_loop()` / `transfer_lpf2_loop()` |
| `Tpnf.slx` | Three-parameter notch (this is what splits HFI fundamental vs. high frequency) | `transfer_tpnf_loop()` |
| `Smo.slx` | Stationary-frame sliding mode observer + PLL | `transfer_smo_loop()` |
| `Hfi.slx` | High-frequency sine injection + demodulation | `transfer_hfi_loop()` |
| `Rls.slx` | Online motor parameter identification | `transfer_rls_loop()` |
| `Ekf.slx` | Extended Kalman filter | `transfer_ekf_loop()` |

![Simulink Pid model](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Pid.png)

<p align="center"><sub>▲ Pid.slx: positional PID with derivative filtering — the kp / ki / kd / wc in InitFcn are the same numbers in the C-side parameter table</sub></p>

![Simulink Smo model](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Smo.png)

<p align="center"><sub>▲ Smo.slx: stationary-frame sliding mode observer + quadrature PLL — back-EMF estimation, limiting and PLL gains are all visible</sub></p>

![Simulink Hfi model](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97Simulink%E6%A8%A1%E5%9E%8B%E5%BC%80%E6%BA%90%E2%91%A0%5B%E7%AE%97%E6%B3%95%E5%8E%9F%E7%90%86%E5%9B%BE%5D/Hfi.png)

<p align="center"><sub>▲ Hfi.slx: Q-axis high-frequency extraction → PLL angle solving → DQ fundamental separation; the narrow band-pass and the three-parameter notch are both stock blocks</sub></p>

> 🔍 **Scope, stated plainly**: every controller, observer, filter, PLL and transfer-function block has a matching Simulink model and every one of them passed simulation (delay, integrator and derivative are basic blocks used directly); among them the current loop, speed loop, position loop, SMO / HFI sensorless, LADRC, SMC and RLS identification chains have been run on real hardware.

---

## 4. The Block Catalog

> *"36 blocks. Three slots. The rest is yours."*

| Category | Count | Blocks |
|:---|:--:|:---|
| **Controllers** | 6 | PID / PIR / LADRC1 (first-order ADRC) / LADRC2 (second-order ADRC) / SMC (exponential reaching law) / DPCC (incremental current predictive) |
| **Sensorless observers** | 7 | SMO (sliding mode) / NFO (nonlinear flux) / AFO (active flux) / HFI (high-frequency sine injection) / ROLO (reduced-order Luenberger) / MRAS (model reference adaptive) / EKF (extended Kalman) |
| **Identification & disturbance** | 2 | RLS (online parameter identification) / DOB (super-twisting sliding mode disturbance observer) |
| **Filters** | 9 | LPF1 / LPF2 / HPF1 / HPF2 / BPF1 / BPF2 / SOGI / NF (notch) / TPNF (three-parameter notch) |
| **PLL & transfer functions** | 9 | PLL (open-loop phase-locked loop) / Transfer1~5 (typical 1st–5th order transfer functions) / Integrator / Derivative / Hall (three-Hall processing) |
| **Delay blocks** | 3 | Delay1 / Delay2 / Delay3 (1–3 sample delays, for sampling alignment and phase compensation) |
| **Your own** | 3 | USER0 / USER1 / USER2 (write your own observer against the block template — the interface never changes) |
| **Math library (foundation)** | 46 | The full `math_*` set: type conversion, trigonometry, coordinate transforms, SVPWM / single-shunt sampling, matrix inversion... **all `__weak`, so you can override them or swap in hardware computation** |

The first seven rows are algorithm blocks (36 configurable blocks + 3 user slots); the last row is the mathematical foundation underneath them (46 functions) — not the same kind of thing, listed together so you can see the whole picture at a glance.

There are also 5 trigonometric blocks — `Sine / Cosine / SinCos / Tan / Atan` (they live in the transfer module) — and behind them sit `math_sin / math_cos / math_atan`.

**You pay only for the blocks you instantiate.** All in `UnitLib_Define0.h`:

```c
#define DEFINE0_NUM0_LPF1       2       // (uint8_t) First-order low-pass: 2 blocks
#define DEFINE0_NUM0_PID        3       // (uint8_t) Classic closed-loop controller: 3 blocks
#define DEFINE0_NUM0_SMO        1       // (uint8_t) Sensorless sliding mode observer: 1 block
#define DEFINE0_NUM0_EKF        0       // (uint8_t) Sensorless extended Kalman: unused, keep 0

#define DEFINE0_MOTOR_COUNT     1       // (uint8_t) 1-6 motors to control
#define DEFINE0_MOTOR_MATH      0       // (uint8_t) 0-3: 0=float, 1=double, 2=Q15, 3=Q31
```

### The MATH library: all 46 functions are `__weak` — override any of them

Every one of the 46 global functions in `Sguan_Math.c` is annotated with `__LOCAL_WEAK`. The file detects the toolchain up front (Keil AC5 / AC6, IAR, GCC, Clang, TI, GHS, TASKING) and expands it to `__weak` or `__attribute__((weak))` when supported.

The consequence: **write a function with the same name and signature in your own project and the linker quietly uses yours instead of the library's** — no library edits, no extra macros, no patches.

```c
/* Define the same name with the same signature in your project and the library's version is replaced */
SguanQ math_sqrt(SguanQ x){
    return (SguanQ)__builtin_sqrtf((float)x);   // or the FPU's VSQRT / a fixed-point square root
}
```

What people actually do with it:

- `math_sin` / `math_cos` / `math_sin_cos` → CORDIC hardware or DMA-driven lookup tables;
- `math_sqrt` / `math_div` → FPU, hardware divider or fast reciprocal;
- `math_clarke1` / `math_park` / `math_svpwm` → DSP intrinsics, SIMD or fixed-point assembly;
- `math_memset` / `math_memcpy` → cache- or bus-width-optimised versions;
- `math_atan` → your favourite piecewise-linear approximation.

If the compiler has no weak-symbol support, `__LOCAL_WEAK` expands to nothing and the library links as usual; you can also pre-define `__LOCAL_WEAK` yourself.

**What it can compute:**

| Category | Functions (all `__weak`) |
|:---|:---|
| Types & base values | `math_from_float` / `math_to_float` / `math_add` / `math_sub` / `math_mul` / `math_div` / `math_convert_base` |
| Trigonometry | `math_sin` / `math_cos` / `math_sin_cos` / `math_tan` / `math_atan` (table + interpolation: 512-point sine, 91-point arctangent, one table set each for float / Q15 / Q31) |
| General math | `math_sqrt` / `math_pow` / `math_ln` / `math_log2` / `math_abs` / `math_max` / `math_min` / `math_max3` / `math_limit` / `math_sign` / `math_normalize` / `math_rad_loop` / `math_correct` |
| Parameters & units | `math_find_base` (power-of-two base) / `math_find_unit` (Hz ↔ rad/s ↔ rpm) / `math_find_wo` (bilinear pre-warping) |
| Coordinate transforms | `math_clarke0` / `math_clarke1` / `math_iclarke` / `math_park` / `math_ipark` |
| Modulation & sampling | `math_spwm` / `math_svpwm` / `math_swpwm` / `math_singlers_begin` / `math_singlers_end` (SVPWM sector handling + single-shunt current reconstruction) |
| Memory & matrix | `math_memset` / `math_memcpy` / `math_strcmp` / `math_matrix3_inv` |

One interface covers all four numeric formats — `float / double / Q15 / Q31`. `math_from_float` / `math_to_float` convert between physical quantities and internal values, fixed-point is selected at compile time, and **not a single line of application code changes**.

---

## 5. State Machine Management

> *"Every state has an entry, an event, and an error code. No more guessing."*

![SguanFOC v4 state machine](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_StateMachine.svg)

<p align="center"><sub>▲ v4 state machine: standby → ready → start → com, with 13 fault states able to interrupt at any time (the parentheses mark the loop that triggers each step)</sub></p>

**Four groups:**

| Group | States | What happens |
|:---|:---|:---|
| **Standby** | `status_standby` | Only the standby callback runs; PWM is off |
| **Initialization** | `status_ready_temp` → `status_ready` → `status_start0_idle` → `status_start1_vector` → `status_start2_current` → `status_start3_angle` | Clear instances, run `transfer_init`, enable vector/current/angle in order, then enable PWM |
| **Normal run** | `status_idle` / `status_com` / `status_value_above` / `status_value_below` | Value holding and above/below-range detection with the full control chain enabled |
| **Fault protection** | `status_overvoltage` … `status_fault2` | PWM off, error code latched, waiting for a reset event |

**The permission ladder** (`state_permission0_idle` → `1_vector` → `2_current` → `3_angle` → `4_com`): each step up lets the high-frequency loop run one more section — sections **accumulate** rather than replace each other, so debug states such as "PWM on but no control" exist naturally.

**11 loop functions per motor, plus 3 global loops:**

| Group | Function | Runs in |
|:---|:---|:---|
| High frequency (5) | `main_high_idle_*` / `main_high_vector_*` / `main_high_current_*` / `main_high_angle_*` / `main_high_com_*` | PWM period interrupt |
| Low frequency (1) | `main_low_value_*` | 1 ms scheduling interrupt; feeds the state machine (bus voltage, current, three temperatures, tick) |
| Main loop (5) | `main_master_ready_*` / `main_master_idle_*` / `main_master_vector_*` / `main_master_current_*` / `main_master_angle_*` | `while(1)`; runs the initialization sequence |
| Global (3) | `sguanfoc_master_loop()` / `sguanfoc_modbus_loop()` / `sguanfoc_printf_loop()` | Main loop + communication interrupts |

**Error codes** (`MOTORSTATUS_ERROR_*`):

| Code | State | Meaning | Code | State | Meaning |
|:--:|:---|:---|:--:|:---|:---|
| `0x00` | `ERROR_ZERO` | Normal | `0x07` | `overtemp_driver` | Power device over-temperature |
| `0x01` | `overvoltage` | Over-voltage | `0x08` | `undertemp_driver` | Power device under-temperature |
| `0x02` | `undervoltage` | Under-voltage | `0x09` | `overtemp_pcb` | Driver board over-temperature |
| `0x03` | `overcurrent_moment` | Transient over-current | `0x0A` | `undertemp_pcb` | Driver board under-temperature |
| `0x04` | `overcurrent_stable` | Steady-state over-current | `0x0B` | `fault0` | External fault 0 (stall / jam) |
| `0x05` | `overtemp_motor` | Motor over-temperature | `0x0C` | `fault1` | External fault 1 (short circuit / phase loss) |
| `0x06` | `undertemp_motor` | Motor under-temperature | `0x0D` | `fault2` | External fault 2 |

The trigger and threshold of `fault0/1/2` are entirely yours: write your judgment into `motorstatus.data.fault_flag0/1/2`, and the state machine handles PWM shutdown, error-code logging and the fault callback.

---

## 6. The Modbus Private Protocol

> *"8 bytes a frame. One CAN message. One tiny serial packet."*

![SguanFOC v4 Modbus private protocol](https://fastly.jsdelivr.net/gh/Sguan-ZhouQing/SguanFOC_Library@main/%E9%85%8D%E5%A5%97%E7%94%B5%E6%8E%A7%E4%B8%8A%E4%BD%8D%E6%9C%BA%E5%8F%8AFOC%E8%AF%B4%E6%98%8E%E4%B9%A6%E2%91%A1%5BPDF%5D/Image/SguanFOCv4_Modbus.svg)

<p align="center"><sub>▲ Top: host-request / slave-reply frame layout. Bottom: how function codes map onto register regions (write region + read region)</sub></p>

**Frame layout (fixed 8 bytes):**

| Byte | `[0]` | `[1]` | `[2]~[5]` | `[6]~[7]` |
|:---|:---|:---|:---|:---|
| Content | Slave ID | Function code | Data: float32, **LSB first** | CRC16, **LSB first** |

- **CRC16/Modbus**: `poly = 0xA001`, `init = 0xFFFF`, computed over the first 6 bytes only.
- **One frame fits exactly one CAN message** (8-byte payload) and also runs over UART; `MODBUS_MODE` selects the role: `0` = master, `1` = slave.
- **The function code *is* the register index** — the first half is written, the second half is read. The register table lives in `UnitLib_UserRTU.h` and you add or remove entries freely.

**Default register table:**

| Code | Write region (master → slave) | Code | Read region (slave → master) |
|:---|:---|:---|:---|
| `0x00` | `write_ready` ready command | `0x09` | `read_speed` actual mechanical speed |
| `0x01` | `write_start` start command | `0x0A` | `read_position` actual mechanical position |
| `0x02` | `write_standby` standby command | `0x0B` | `read_id` actual D-axis current |
| `0x03` | `write_speed` target mechanical speed | `0x0C` | `read_iq` actual Q-axis current |
| `0x04` | `write_position` target mechanical position | `0x0D` | `read_ud` actual D-axis voltage |
| `0x05` | `write_id` target D-axis current | `0x0E` | `read_uq` actual Q-axis voltage |
| `0x06` | `write_iq` target Q-axis current | `0x0F` | `read_status` state machine status |
| `0x07` | `write_ud` target D-axis voltage | `0x10` | `read_vbus` bus voltage |
| `0x08` | `write_uq` target Q-axis voltage | `0x11` | `read_ibus` bus current |
| | | `0x12` | `read_temp` temperature |

**A worked example** (slave address `0x0A`, function code `0x03`, speed 3.928 rad/s):

```
Master → 0A 03 5A 64 7B 40 34 B6      // address + function code + float(3.928) + CRC16
Slave  → 0A 03 5A 64 7B 40 34 B6      // write hit: the frame is echoed back byte-for-byte
```

Writes are confirmed by byte-for-byte echo, reads are packed and returned by the slave — no handshake, no retry. The master proves success by comparing the reply, and `modbus->flag` carries the result.

---

## 7. 📁 Repository Structure

```
SguanFOC库v4(高度自由模块化foc系统，终阶)/
│
├── ① Sguan firmware library ─── the algorithms themselves (backward compatible, features only grow)
│   ├── SguanFOC.c/h                # Core framework, instance array, three loop entry points
│   ├── Sguan_Config.h              # Turns UnitLib macros into firmware-library configuration
│   ├── Sguan_Value.h               # Global constants, base values, macro definitions
│   ├── Sguan_Math.c/h              # Math + Clarke/Park/SVPWM
│   ├── Sguan_Method.c/h            # Methods: numeric-type extension and wrappers
│   ├── Sguan_Transfer.c/h          # Transfer module: the body of all 36 blocks (largest file)
│   ├── Sguan_Modbus.c/h            # 8-byte private protocol, CRC16, master/slave
│   ├── Sguan_MotorStatus.c/h       # State machine: the 11-loop scheduler per motor
│   └── Sguan_Printf.c/h            # JustFloat waveform + printf redirection
│
├── ② UnitLib application library ─ how blocks are wired and which ones (one set per scenario)
│   ├── UnitLib_Define0.h           # Block counts, motor count, numeric format, fixed-point bases
│   ├── UnitLib_Design.h            # Block indices for this scenario (LPF_D / PLL_OWN ...)
│   ├── UnitLib_Main.c/h            # ★ Your control chain is assembled here
│   ├── UnitLib_UserControl.c/h     # User commands: mode switching, target value download
│   ├── UnitLib_UserObservator.c/h  # User observers: plug in your own sensorless algorithm
│   ├── UnitLib_UserRTU.c/h         # Register table: write region + read region
│   └── UnitLib_Patch.c/h           # Transfer-function patches: temporary fixes / overrides
│
├── ③ UserMotor parameter library ─ which motor (several motors per application library)
│   ├── UserMotor_Define1.h         # Rs / Ld / Lq / flux / pole pairs / direction
│   └── UserMotor_Parameter.c/h     # Motor parameters + controller parameter tables (parameter_control_settings_*)
│
└── ④ Zone user driver layer ───── which MCU (no version churn)
    ├── Zone_Define2.h              # Hardware macros: bus voltage, ETA, ADC precision/gain, shunt, directions
    └── Zone_Driver.c/h             # driver_ops[] capability table + CAN/UART/tick transmit & receive
```

**34 files, four layers, one responsibility each.** Change motor without touching drivers, change board without touching algorithms, change algorithms without touching motor parameters.

---

## 8. Bundled Resources

> *"Models. Host software. Examples. Everything you want to steal."*

### ① Simulink Model Open Source [Algorithm Diagrams]

**31 `.slx` models + 31 matching diagrams**, covering controllers, observers, filters, PLL and transfer-function blocks: `Pid / Pir / Ladrc1 / Ladrc2 / Smc / Dpcc / Lpf1 / Lpf2 / Hpf1 / Hpf2 / Bpf1 / Bpf2 / Sogi / Nf / Tpnf / Pll / Dob / Rls / Smo / Nfo / Afo / Hfi / Rolo / Mras / Ekf / Hall / Transfer1~5`.

Every model carries its parameter derivation in `InitFcn` (e.g. `kp = sqrt(2)*wc`) — the same convention as the C-side parameter tables, so a tuned simulation transfers straight into firmware. **Apache-2.0 licensed.**

### ② Electronic-Control Host Software & FOC Manual

- **Sguan host software**: speaks the 8-byte Modbus private protocol for live waveforms and target downloads (current version; it will be revised, the released build is authoritative).
- **`Sguan使用说明书.pdf`**: the v4 API and tuning manual, located in this same folder (currently the v4 edition).
- **16 offline web tools** (double-click, no internet needed): FOC PI calculator, single-shunt SVPWM visualizer, PFC power-factor correction, complex-domain DFT, IQmath fixed-point calculator, IQmath base-value (per-unit) calculator, DQ-axis inductance & flux linkage calculator, FOC formula cheat sheet, S-curve planning (100-point linear interpolation), bilinear-transform pre-warping, matrix×vector solver, GM6020 CAN command calculator, float-to-uint8_t packer, TPNF three-parameter notch filter calculator, SVPWM interactive station, and MakeFile-to-VSCode tool.
- **VSCode build configurator**: converts a `Makefile` into a VSCode project in one click.

### ③ Application Libraries for Common v4 Scenarios [Source Examples]

- **`[eg1] Sensored three-loop + compliance control + online parameter identification`**: a complete application library; compile it and read `UnitLib_Main.c` to see how the three loops are wired (hardware photo and project source included; STM32G4, three-shunt low-side current sensing, VCE2755Q encoder, 4006KV380 motor, 24V bench).
- **`[eg2] Sensored three-loop + sensorless HFI / SMO / MRAS / NFO`**: sensored three-loop control plus four sensorless schemes — HFI high-frequency injection, SMO sliding-mode observer, MRAS model-reference adaptive system, and NFO nonlinear flux observer — with 10 run modes (voltage open-loop / single current loop / speed loop / position three-loop / VF / IF / pure HFI / VF-to-SMO / IF-to-MRAS / pure NFO); hardware photo and project source included.
- **`[eg3] Three-Hall FOC with HALL + PLL (pure Q15 fixed-point)`**: a CW32L012 build with dual-shunt low-side current sensing and three Hall sensors + PLL, running entirely in Q15 fixed-point (`DEFINE0_MOTOR_MATH=2`); two run modes (voltage open-loop / speed-current loop); hardware photo and project source included.
- **`[eg4] Sensored three-loop for stepper motors (SguanFOC extension)`**: runs a two-phase stepper as a two-phase PMSM — phase currents map directly to α/β and the current loops use PIR; 4 run modes; STM32G4, dual-shunt low-side current sensing, VCE2755Q encoder, 42DND005C-22D18(CZ) motor, 12V bench; hardware photo and project source included.
- **`[eg5] To be developed — contributions welcome`**: turn your own scenario into an application library and send it in.

### ④ Official Website [sguanfoc.com](https://sguanfoc.com)

Online toolbox, version downloads and documentation: **[https://sguanfoc.com](https://sguanfoc.com)** | [Toolbox](https://sguanfoc.com/tools.html) | [Downloads](https://sguanfoc.com/download.html) | [Library](https://sguanfoc.com/library.html)

---

## 9. 📋 Version Roadmap

```
SguanFOC Library Evolution
═══════════════════════════════════════════════════════════════

SguanFOC Library v3.0.0 ->  [MIT]
Positioning: Sensored FOC motor control algorithm library, floating-point operations
Motor state machine, optimized math, Justfloat serial protocol
PLL phase-locked loop speed tracking, PID closed-loop, IMC internal-model concept
LADRC linear active disturbance rejection, MTPA maximum torque per ampere, feedforward decoupling
Butterworth filter, printf redirection, user interface provided

SguanFOC Library v3.0.1 ->  [MIT]
Positioning: Sensored FOC motor control algorithm library, Q31 fixed-point operations
Built on v3.0.0, with STA super-twisting sliding mode for MCUs without an FPU

SguanFOC Library v3.1.0 ->  [MIT]
Positioning: Sensorless FOC motor control algorithm library, floating-point operations
HFI high-frequency sine injection and rotor position estimation, harmonic suppression
SMO stationary-frame sliding mode observer, NLFO nonlinear flux observer, AFO active flux
DOB super-twisting disturbance observer, field weakening, anti-cogging
Angle phase-delay compensation, dead-time compensation, NSD polarity detection, parameter identification
SPWM with third harmonic injection, SMC/STA/LADRC/PID, PLL, MTPA, three second-order filters

SguanFOC Library v3.1.1 ->  [MIT]
Positioning: Sensorless FOC motor control algorithm library, Q31 fixed-point operations
Fixed-point port of v3.1.0 for MCUs without an FPU or with tight compute budgets

SguanFOC Library v4    ->  [Apache-2.0]
Positioning: Highly modular FOC system (final stage)
Four layers: Sguan firmware library / UnitLib application library / UserMotor parameter library / Zone driver layer
36 configurable algorithm blocks + 3 user slots  "Build FOC the way you build Simulink"
1-6 motors  4 global numeric formats (float/double/Q15/Q31)  minimal C standard library
46 weak-defined math_* functions (__weak): trig / transforms / SVPWM can be replaced by hardware
11-loop-per-motor + 3 global loops state machine, 13 fault codes  Modbus private protocol, 8 bytes over CAN and UART
Transfer function / integrator / derivative / delay / PLL / Hall  online parameter identification
disturbance observation  current predictive control
═══════════════════════════════════════════════════════════════
```

> 🕰️ **Sources for v3.0.0 ~ v3.1.1 remain in their repository folders.** If you need an older version (or your MCU is not ready for v4 yet), just open the corresponding folder. v4 is the current mainline.

---

## 10. Star Trends (^^)

> *"Hit the star. Bookmark it. Your peers are already using it."*

<a href="https://www.star-history.com/?repos=Sguan-ZhouQing%2FSguanFOC_Library&type=date&legend=top-left">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&theme=dark&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
   <img alt="Star History Chart" src="https://api.star-history.com/chart?repos=Sguan-ZhouQing/SguanFOC_Library&type=date&legend=top-left&sealed_token=DCNZHrFTcRWg8JwcxzJZ7Me5CysRVo28rEYaTqCv7jwAFsEV2JCu7urRkgF67jWIudWG1NzAXrsyGJAKMvDuN9xXhMSHM9Upuw94HtD1lZx1Cn9p5KdCiQ" />
 </picture>
</a>

---

## 11. License

**v4 and its Simulink models** are released under **Apache-2.0**:

- Free to **use, modify, distribute and sell commercially** — no authorization, no fees;
- You must **retain the copyright notice and the license terms**;
- It includes an **explicit patent grant**, which makes corporate adoption safer.

**v3.0.0 / v3.0.1 / v3.1.0 / v3.1.1** remain under **MIT**.

> 📄 See [LICENSE-APACHE](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/LICENSE-APACHE) and [LICENSE-MIT](https://github.com/Sguan-ZhouQing/SguanFOC_Library/blob/main/LICENSE-MIT)

---

## 12. Connect with the Source Code Author

Xingbichen Sguan is an embedded algorithm engineer, open-source hardware enthusiast, and independent developer. Representative work: the SguanFOC open-source project (a GitHub FOC algorithm library). He shares motor control, embedded development and open-source hardware technology across platforms.

| Platform | Account | Link |
|---|---|---|
| Website | SguanFOC | [https://sguanfoc.com](https://sguanfoc.com) |
| GitHub | Sguan-ZhouQing | https://github.com/Sguan-ZhouQing |
| Bilibili | Xingbichen Sguan | [https://space.bilibili.com/564956515](https://space.bilibili.com/564956515) |
| TikTok | Xingbichen Sguan | TikTok ID: dy9q15ail4xc |
| Fan Group | [Sguan(^^)] Water Friends Happy House | Group ID: 716279199 |
| Email | Technical Communication | 3464647102@qq.com |

Technical inquiries, project collaboration, application-library contributions → reach out via any platform above or by email.

Here is the English translation of the passage:

---

## 13. To Myself, and to Everyone!

I spent over a year writing SguanFOC, mostly alone, staring at a screen.

In recent years, AI has swept through like a gust of wind, making people feel a bit unsteady on their feet. It constantly whispers in your ear: you could be replaced at any moment, and the pace will always be dictated by it.
I've had my doubts too—late at night, after shutting down the computer, I'd suddenly wonder whether the things I'm typing are still worth it.
Eventually, I came to understand: much of this anxiety is just borrowing trouble.

But one thing I've grown increasingly certain of: the cheaper code becomes, the more dangerous it gets.
AI can spit out tens of thousands of lines of code in one breath, like rain pouring down; but the more it rains, the muddier the ground gets.
The true value of a code library doesn't lie in how fast or how much it writes, but in whether it can be understood, taken over, and kept alive.
Clear structure, sensible naming, simple logic—these three things determine whether it will still stand three years from now.
Ultimately, what is truly expensive has never been writing code, but maintaining a codebase that has already spiraled out of control.

That's why this library is built in four layers, each handling one thing; that's why I insist on hand-crafting the naming, comments, and structure, while delegating the repetitive, mechanical mental labor to AI.
I want it to be both reliable and stable, and I also want my future self, years from now, to open it without having to guess.

The biggest takeaway from writing it isn't actually "what an impressive thing I've built."
It's this: the truly hard part has never been getting the features to work.
It's making it something that, after a long time, people still want to open.
Code will keep getting cheaper—that's probably unstoppable.
But a codebase that has been treated with care—its order, its restraint, that little bit of patience behind every comment—these things AI cannot replace, and shouldn't.

To myself, and to everyone.
May we all not be led astray by anxiety; may the things we write still be gently opened by someone many years from now.

<p align="center"><sub>星必尘Sguan · 2026</sub></p>

---

<p align="center">
  <b>SguanFOC v4 - Making Motor Control Freer</b> 🚀
</p>

<p align="center">
  <img src="https://img.shields.io/badge/⭐-Whether%20you%20are%20an%20expert%20or%20beginner%2C%20if%20this%20motor%20control%20code%20project%20helps%20you%2C%20please%20give%20us%20a%20Star!-brightgreen">
</p>
