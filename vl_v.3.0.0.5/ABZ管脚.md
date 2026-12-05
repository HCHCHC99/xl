# ABZ 编码器管脚调整方案（PA0 / PA1 / PA15）

> 2026-11-25 评估并实施：A=PA0、B=PA1、Z=PA15（EXTI），定时器 TMRA_1 → TMRA_2；VOFA 迁 USART3（PC13/RX、PH2/TX）。

## 0. 结论

**硬件上可行**：

- PA0 `FUNC_4` = `TIMA_2_CLKA`，PA1 `FUNC_4` = `TIMA_2_CLKB`，可组成 TMRA_2 正交计数；
- PA15 `FUNC_6` = `TIMA_2_TRIG` 确实存在，但**不建议**用它做 Z；
- Z 建议继续用 **EXTI 外部中断**（PA15 / EXTINT_CH15），与当前 PA10 的 Z 方案一致，只做“圈计数”。

**但当前工程有 3 个直接冲突必须先处理**：

| 引脚 | 当前用途 | 冲突 |
|---|---|---|
| PA0 | ADC1 EOCA 观测探针输出（`foc_eoca_probe.c`） | 会把 PA0 配成推挽输出，破坏 TIMA_2_CLKA 输入 |
| PA1 | VOFA USART1_RX（`foc_vofa.c`） | 会把 PA1 配成 USART1_RX，破坏 TIMA_2_CLKB 输入；方案：VOFA 整体迁 USART3（PC13/PH2） |
| PC13/PH2 | 当前是 Hall 传感器（`bsp_hall.c`） | `BSP_USING_ABS_ENCODER=1` 时 Hall 不初始化，运行时空闲；切 Hall 模式会冲突 |
| PA15 | JTDI（JTAG） | 不关闭 JTAG 时不能作 GPIO/EXTI；当前 PWM 初始化已关 JTAG，但依赖初始化顺序 |

---

## 1. 当前情况

### 1.1 当前 ABZ 配置

`board/board_config.h`：

```c
#define ENC_A_PORT   GPIO_PORT_A
#define ENC_A_PIN    GPIO_PIN_08
#define ENC_A_FUNC   GPIO_FUNC_4     /* TIMA_1_CLKA */

#define ENC_B_PORT   GPIO_PORT_A
#define ENC_B_PIN    GPIO_PIN_09
#define ENC_B_FUNC   GPIO_FUNC_4     /* TIMA_1_CLKB */

#define ENC_Z_PORT   GPIO_PORT_A
#define ENC_Z_PIN    GPIO_PIN_10
#define ENC_Z_EIRQ   EXTINT_CH10
#define ENC_Z_IRQn   INT010_IRQn
#define ENC_Z_IRQ_SRC INT_SRC_PORT_EIRQ10
```

`applications/motor/drv/hw_encoder.c`：

- A/B 复用为 TMRA_1 的 CLKA/CLKB，硬件 4 倍频正交计数；
- Z 用 EXTI 上升沿中断，**只做圈计数**（不复位计数器）；
- 软件累加量是 `int32 g_enc_count`（底层硬件 16 bit 计数器只作增量源）；2600 rpm 连续约 3.36 h（485 筒圈）后才回绕；CPR=4096 不变；
- 初始化：`FCG2_PERIPH_TMRA_1` → `TMRA_Init(CM_TMRA_1)` → 4 条加计数条件 + 4 条减计数条件 → `TMRA_Start`；
- 日志：`[HW_ENC] ABZ init: TMRA_1 quad x4 (CPR=4096), Z rev-count only`。

### 1.2 初始化顺序（关键）

`applications/bsp/bsp_hw_init.c` 的步骤表：

```
pc15_en → brake_pin → pwm_pin → tim4 → abz_enc → adc_unit → ...
```

- `pwm_pin` 调用 `rt_hw_board_pwm_init()`，其中执行：

  ```c
  GPIO_SetDebugPort(GPIO_PIN_DEBUG_JTAG & ~GPIO_PIN_DEBUG_SWD, DISABLE);
  ```

  **JTAG 已关闭、SWD 保留**，所以 PA15（JTDI）在 `abz_enc` 之前已经释放；
- `abz_enc` 之后才是 `adc_unit`（`bsp_adc_init`），而 `bsp_adc_foc.c` 在该步里调用 `foc_eoca_probe_init()`，**会把 PA0 重新配成输出**；
- `foc_vofa_init()` 在更晚的启动步骤（BOOT 11/34）里配置 PA1 为 USART1_RX；
- 因此：**即使把 ENC_A/B 改成 PA0/PA1，后面的 ADC 和 VOFA 初始化仍会把它们抢回去**，必须同时改这两处。

---

## 2. 目标引脚与资源

| 信号 | 引脚 | 复用 | 说明 |
|---|---|---|---|
| A | PA0 | `GPIO_FUNC_4` = `TIMA_2_CLKA` | TMRA_2 正交 A |
| B | PA1 | `GPIO_FUNC_4` = `TIMA_2_CLKB` | TMRA_2 正交 B |
| Z | PA15 | **EXTI**（`EXTINT_CH15`） | 上升沿中断，圈计数；**不用 FUNC_6** |
| 定时器 | TMRA_2 | `CM_TMRA_2` / `FCG2_PERIPH_TMRA_2` | 与 TMRA_1 同套 DDL API |

### 2.1 为什么 Z 不用 `TIMA_2_TRIG`

`TIMA_2_TRIG` 是 TMRA 的**外部触发输入**，典型用途是启动/停止/捕获触发；在正交编码器模式下，它通常不能像“第三路编码器输入”那样作为 Z 索引，也不能直接把 16 bit 计数器清零（本工程 Z 本来也**不复位计数**，只累计圈数）。

用 TRIG 的风险：

- 需要确认 TMRA_2 在 quadrature 模式下 TRIG 是否仍可用；
- 即使可用，还要额外配置触发事件/清零/捕获，逻辑比 EXTI 复杂；
- 当前 Z 只做“圈计数”，EXTI 完全够用，且与 PA10 方案一致，改动最小。

**推荐：PA15 → GPIO 输入 + EXTI_CH15 上升沿**，代码结构与当前 `hw_encoder_z_isr()` 完全一致。

---

## 3. 冲突与解决

### 3.1 PA0：ADC1 EOCA 探针

现状：

- `foc_eoca_probe.c : foc_eoca_probe_init()` 把 PA0 配成推挽输出，每次 EOCA 翻转；
- `bsp_adc_foc.c` 在 `bsp_adc_init()` 里调用它（`#include` 处约 961 行）；
- 启动日志：`[FOC-EOCA] PA0 probe ready...`。

影响：如果 A 用 PA0，ADC 初始化会把 PA0 变成输出，**正交 A 相失效**。

方案（二选一）：

1. **禁用探针（推荐）**：新增 `FOC_EOCA_PROBE_ENABLE`（默认 1），在 `bsp_adc_foc.c` 里 `#if FOC_EOCA_PROBE_ENABLE` 包住 `foc_eoca_probe_init()`；ABZ 方案里设为 0；
2. **改探针引脚**：把 PA0 换到其它空闲脚（需确认板上引出/不冲突）；探针只是调试波形，优先级低于编码器。

> 禁用后失去“ADC EOCA 时序观测”，不影响 FOC 功能。

### 3.2 PA1/PA2：VOFA 迁到 USART3（PC13 / PH2）

现状：

- `foc_vofa.h`：`FOC_VOFA_RX_PIN = PA1`、`FOC_VOFA_TX_PIN = PA2`，`CM_USART1`，DMA2 CH0，AOS 事件 `EVT_SRC_USART1_TI`；
- VOFA 是 JustFloat **只发不收**，代码里没有 USART1 RX 读取逻辑。

目标：VOFA 整体迁到 **USART3**，**沿用现有板级映射**：

| 信号 | 引脚 | 复用 |
|---|---|---|
| USART3_RX | PC13 | `GPIO_FUNC_33` |
| USART3_TX | PH2 | `GPIO_FUNC_32` |

> 2026-11-25 用户确认：PC13/PH2 的 TX/RX 复用号只是“谁发谁收”的区别，两种接法都可接受；**按原来的 `board_config.h` 配置即可**（PC13=RX、PH2=TX）。VOFA 是只发不收，实际只需要 **PH2/USART3_TX**，PC13 可留作 RX 备用。

**软件改动（VOFA 侧）**：

```c
#define FOC_VOFA_USART          CM_USART3
#define FOC_VOFA_FCG_USART      FCG1_PERIPH_USART3
#define FOC_VOFA_DMA_AOS_EVT    EVT_SRC_USART3_TI   /* 原 EVT_SRC_USART1_TI */
/* DMA2 CH0 / AOS_DMA2_0 不变 */
```

- 波特率表基于 PCLK1，USART3 也在 PCLK1 组，`USART_CLK_DIV` / BRR 计算不变；
- 发射仍用 DMA2 CH0，AOS 触发源改为 `USART3_TI`；
- USART3 中断不使用（与 USART1 一样只轮询 DMA TC）。

**引脚/资源冲突**：

- **PC13/PH2 当前是 Hall 传感器**（`bsp_hall.c`：HALL-A=PH2、HALL-B=PC13、HALL-C=PC14）；
- 当前 `BSP_USING_ABS_ENCODER=1`，`bsp_hall_hw_init()` 在步骤表里被 `#if !BSP_USING_ABS_ENCODER` 排除，**运行时不会初始化 Hall**，所以 PC13/PH2 空闲可用；
- 但若以后切回 Hall 模式（`BSP_USING_ABS_ENCODER=0`），会与 VOFA 的 USART3 冲突，需要在 `board_config.h` 用宏二选一；
- PC13 还带 RTC/TAMPER 属性，作 USART3 复用前确认没有 RTC 校准输出等占用。

### 3.3 PA15：JTAG JTDI

现状：

- PA15 上电默认 JTDI；
- `rt_hw_board_pwm_init()` 已执行 `GPIO_SetDebugPort(JTAG & ~SWD, DISABLE)`，且该步在 `abz_enc` 之前；
- 因此当前构建下 PA15 可用作 GPIO/EXTI。

注意：

- 若以后调整初始化顺序、或在没有 `BSP_USING_PWM_TIM4_3` 的构建里，必须在 `hw_encoder_init()` 里**自己再关一次 JTAG**（保留 SWD），否则 PA15 配置会被静默忽略；
- 只保留 SWD（PA13/PA14），JTAG 调试器将不可用（当前工程本来就已经关闭 JTAG）。

### 3.4 其它相关

- PA8/PA9/PA10 搬走后空闲；`BSP_USING_ABS_ENCODER=1` 时 SPI 编码器初始化被 `#if` 掉，KTH7812 的 CS42/CS43（PA8/PA9）不会初始化；若以后启用 SPI，需要重新分配；
- `ENC_ABZ_Z0_A/B/Z` 旧宏（board_config.h 231~260）本来就是 PA0/PA1/PA15，可直接复用/改名，避免两套宏并存；
- `INT015_IRQn` 与 UART4 RXTO 共用；当前 `BSP_USING_UART4` 未定义，不冲突；若以后启用 UART4，需要错开。

---

## 4. 计划改动（文件级）

| 文件 | 改动 |
|---|---|
| `board/board_config.h` | `ENC_A_PIN` → `GPIO_PIN_00`、`ENC_A_FUNC` → `GPIO_FUNC_4`；`ENC_B_PIN` → `GPIO_PIN_01`、`ENC_B_FUNC` → `GPIO_FUNC_4`；`ENC_Z_PIN` → `GPIO_PIN_15`、`ENC_Z_EIRQ` → `EXTINT_CH15`、`ENC_Z_IRQn` → `INT015_IRQn`、`ENC_Z_IRQ_SRC` → `INT_SRC_PORT_EIRQ15`；更新头注释 |
| `applications/motor/drv/hw_encoder.c` | `CM_TMRA_1` → `CM_TMRA_2`（全部 8 处）；`FCG2_PERIPH_TMRA_1` → `FCG2_PERIPH_TMRA_2`；日志改 `TMRA_2`；文件头注释改 PA0/PA1/PA15 |
| `applications/motor/drv/hw_encoder.h` | 注释改新引脚/定时器 |
| `applications/motor/diag/foc_eoca_probe.h` | 新增 `FOC_EOCA_PROBE_ENABLE`（默认 1；ABZ 方案设 0） |
| `applications/bsp/bsp_adc_foc.c` | 用 `#if FOC_EOCA_PROBE_ENABLE` 包住 `foc_eoca_probe_init()` |
| `applications/motor/diag/foc_vofa.h` | `FOC_VOFA_USART` → `CM_USART3`；`FOC_VOFA_FCG_USART` → `FCG1_PERIPH_USART3`；`FOC_VOFA_DMA_AOS_EVT` → `EVT_SRC_USART3_TI`；TX/RX 改 PC13/PH2（功能号按数据手册确认） |
| `applications/motor/diag/foc_vofa.c` | 启动日志改 `USART3 PC13(TX)/PH2(RX)`；其余 DMA/BRR 逻辑不变 |
| `board/board_config.h` | 沿用现有 `USART3_RX=PC13/FUNC33`、`USART3_TX=PH2/FUNC32`；确认 `BSP_USING_UART3` 与 Hall 宏二选一 |
| `applications/bsp/bsp_hw_init.c` | 注释改为 PA0/PA1/PA15 + TMRA_2 |
| （可选）`board/board_config.c` | 在 ABZ 初始化前补一次 `GPIO_SetDebugPort`，不依赖 PWM 步的顺序 |

### 4.1 Z 中断宏（目标形态）

```c
#define ENC_Z_PORT      (GPIO_PORT_A)
#define ENC_Z_PIN       (GPIO_PIN_15)
#define ENC_Z_EIRQ      (EXTINT_CH15)
#define ENC_Z_IRQn      (INT015_IRQn)
#define ENC_Z_IRQ_SRC   (INT_SRC_PORT_EIRQ15)
```

`hw_encoder.c` 的 Z 初始化逻辑不用变（`PIN_EXTINT_ON` + `EXTINT_Init` + `INTC_IrqSignIn` + NVIC）。

---

## 5. 验证计划（改完后）

1. **编译 + 启动日志**：
   - `[HW_ENC] ABZ init: TMRA_2 quad x4 (CPR=4096), Z rev-count only`；
   - 不再出现 `[FOC-EOCA] PA0 probe ready`（若选禁用）；
   - VOFA 日志为 TX PA2（不再提 RX PA1）。
2. **静态电平**：PA0/PA1 为输入（编码器输出），PA15 空闲高/低由编码器 Z 决定；用示波器看 A/B 正交、Z 每圈一个脉冲。
3. **计数**：`t_abz` 读 count；手转一圈，count 变化 ±4096；反向符号正确。
4. **Z 圈数**：转多圈，`t_abz` 的 rev/Z 计数每次过 Z 加 1；不丢脉冲。
5. **FOC 对齐**：`focmode 3`，`offset/dir/moved` 与当前 PA8/9/10 方案同量级。
6. **业务**：`t_axis zero` → 手动左/右 → 一键；确认方向/角度正确。
7. **VOFA**：上位机仍能收到 20 通道帧（TX PA2）。
8. **调试口**：SWD 仍可连接；JTAG 不可用属预期。

---

## 6. 风险 / 待确认

| 项 | 风险 | 处理 |
|---|---|---|
| PA0 探针 | 禁用后失去 ADC EOCA 时序观测 | 可接受；需要时改到其它空闲脚 |
| PA1/PA2 VOFA | 迁 USART3 后 PA1/PA2 释放；PC13/PH2 与 Hall 冲突 | 当前 ABZ 模式 Hall 不初始化，PC13/PH2 空闲；切 Hall 才需二选一 |
| PC13/PH2 复用 | 沿用原板级映射（PC13=RX、PH2=TX）；两种接法都可接受 | 接线上位机时用 **PH2/TX** 收 VOFA |
| PA15 JTAG | JTAG 调试器不可用 | 保留 SWD；当前工程已关 JTAG |
| TMRA_2_TRIG | 与编码器模式共用性未确认 | **不用 TRIG，改用 EXTI** |
| 电气电平 | PA0/PA1/PA15 为 3.3V | 确认编码器输出为 3.3V 或开漏+上拉，不能直接 5V |
| INT015 共用 | UART4 RXTO 也用 INT015 | 当前 UART4 未启用；若启用需错开 |
| PA8/9/10 释放 | KTH7812 CS 使用 PA8/PA9 | 当前 SPI 编码器初始化被关闭；以后启用需重新分配 |

---

## 7. 建议实施顺序

1. 先改 `board_config.h` + `hw_encoder.c/.h`（TMRA_2 + PA0/PA1 + PA15 EXTI）；
2. 再处理 PA0 EOCA 探针（禁用或迁脚）；
3. 再处理 PA1 VOFA RX（去掉 RX 配置）；
4. 编译、烧录，按第 5 节验证；
5. 若发现 PA15 配置无效，优先检查 `GPIO_SetDebugPort` 是否在 `hw_encoder_init()` 之前执行。

> 2026-11-25 已按本方案实施，代码改动见第 8 节；台架验证待做。

---

## 8. 实施记录（2026-11-25）

| 文件 | 实际改动 |
| --- | --- |
| oard/board_config.h | ENC_A → PA0/FUNC_4；ENC_B → PA1/FUNC_4；ENC_Z → PA15/EXTINT_CH15/INT015_IRQn/INT_SRC_PORT_EIRQ15；注释同步 |
| pplications/motor/drv/hw_encoder.c | CM_TMRA_1 → CM_TMRA_2、FCG2_PERIPH_TMRA_1 → _2；初始化前补 GPIO_SetDebugPort(JTAG & ~SWD, DISABLE)；日志/注释改 TMRA_2、PA0/PA1/PA15 |
| pplications/motor/drv/hw_encoder.h | 注释改 TMRA_2 / PA0/PA1/PA15 |
| pplications/motor/diag/foc_eoca_probe.h | 新增 FOC_EOCA_PROBE_ENABLE，默认 **0**（PA0 让给 ABZ A 相） |
| pplications/motor/drv/bsp_adc_foc.c | oc_eoca_probe_init() 用 #if FOC_EOCA_PROBE_ENABLE 包住 |
| pplications/motor/diag/foc_vofa.h | CM_USART3 / FCG1_PERIPH_USART3；RX=PC13/FUNC33，TX=PH2/FUNC32；AOS_EVT=EVT_SRC_USART3_TI |
| pplications/motor/diag/foc_vofa.c | 注释/日志改 USART3 PC13(RX)/PH2(TX)；DMA2 CH0 与 BRR 逻辑不变 |

**未改动**：Hall 代码保留但 BSP_USING_ABS_ENCODER=1 时不初始化；PA8/PA9/PA10 释放。

**已通过**：oc_vofa.c、oard_config.c 的 -fsyntax-only；hw_encoder.c / sp_adc_foc.c / sp_hw_init.c 因宿主机 MinGW 头文件限制无法做同等语法检查，需 IDE 全量 Build。

**待验证**：
1. 启动日志 [HW_ENC] ABZ init: TMRA_2 ... PA0/PA1/PA15；
2. 不再出现 [FOC-EOCA] PA0 probe ready；
3. [VOFA] USART3 PC13(RX)/PH2(TX)，上位机接 PH2 能收到 20 通道；
4. 	_abz 手转一圈 ±4096，Z 每圈 +1；
5. ocmode 3 对齐、	_axis zero、手动/一键方向正常；
6. SWD 可连、JTAG 不可用（预期）。

---

## 2026-11-26 板型相关 ABZ CPR

实测结果分两种，不能只看板型：

- 早期新板/电机：ABZ 一圈约 **8192** 个正交计数；
- **当前卸粮控制板/卸粮电机：一圈约 4096 个正交计数**；
- 板型 1/2：仍为 **4096**。

2026-11-26 当前代码按卸粮电机改为：

- 板型 0：`CFG_ENCODER_LINES = 1024u` → **4096 CPR**；
- 板型 1/2：`CFG_ENCODER_LINES = 1024u` → **4096 CPR**。

代码位置：

- `applications/motor/foc/cfg_motor.h`
  ```c
  #if (CFG_SAMPLING_BOARD_IU_SENSOR == 0)
  #define CFG_ENCODER_LINES  1024u   /* x4 = 4096 CPR，当前卸粮电机 */
  #else
  #define CFG_ENCODER_LINES  1024u   /* x4 = 4096 CPR */
  #endif
  ```
- `applications/angle/mech_cfg.c` 内所有 ABZ 计数换算由硬编码 `4096` 改为 `MECH_ENC_CPR`（= `CFG_ENCODER_CPR`）。
- `hw_encoder`、`encoder_calib`、`calib_ctrl`、`foc_position_loop`、`foc_speed_loop`、`app_main`、`foc_vofa` 继续使用 `CFG_ENCODER_CPR`。

### 影响

- 板型 0（当前卸粮板）：`t_abz` 手转一圈 count 变化约 **±4096**；
- 板型 1/2：约 **±4096**；
- `mech_cfg` 输出的筒角、限位计数、分辨率随 CPR 变化；
- `focmode 3` 的 `g_enc_elec_offset` 范围变为 `0~4095`；
- 切板型后必须重新 `focmode 3`、`t_axis zero`，并建议全片擦除参数，避免快区 `cpr` 仍为旧值。

> 如果另一块板/电机确实是 8192 CPR，不能和当前卸粮电机共用同一个板型宏，需要单独配置。

> 注意：`motor_angle.c` / `motor_speed.c` 里的 `4096` 是 KTH7812 绝对编码器 12 bit，不是 ABZ，未改。

---

## 2026-11-26 板型相关极对数

- `CFG_SAMPLING_BOARD_IU_SENSOR == 0`（新板）：**4 对极**；
- `CFG_SAMPLING_BOARD_IU_SENSOR == 1/2`：**10 对极**。

代码已改为随板型选择：

- `applications/motor/foc/cfg_motor.h`
  ```c
  #if (CFG_SAMPLING_BOARD_IU_SENSOR == 0)
  #define CFG_MOTOR_POLE_PAIRS 4u
  #else
  #define CFG_MOTOR_POLE_PAIRS 10u
  #endif
  ```
- `applications/motor/board_motor_cfg.h` `MOTOR_POLE_PAIRS` 同步；
- `applications/motor/motor_config.c` 的 `.pole_pairs` 改用 `MOTOR_POLE_PAIRS`；
- `applications/config/param_defaults.h` 的 `PDEF_FAST_POLE_PAIRS` / `PDEF_MECH_POLE_PAIRS` 改用 `CFG_MOTOR_POLE_PAIRS`；
- `applications/config/sys_config.c` 的 `motor_pole_pairs` 默认值改用 `CFG_MOTOR_POLE_PAIRS`。

### 切换后必须处理

1. 全片擦除或手动改旧参数：
   ```text
   t_mech_set pole_pairs 4
   t_cfg set motor_pole_pairs 4 save
   ```
   板型 1/2 则仍为 10。
2. 重新做 FOC 对齐：
   ```text
   focmode 3
   ```
3. 重新 `t_axis zero`。

旧 Flash 中 `mech_cfg.pole_pairs`、`fast.pole_pairs`、`sys_config 0x0503` 可能仍是 10；不擦除就要逐项改。

---

## 2026-11-27 ABZ 方向统一

- ABZ 输出实际来自 dev2（KTH42）。
- 修改前：dev2 SPI 角度递增，ABZ 递减。
- 修改：`HW_ENC_INVERT_DIR = 0`，ABZ 保持原方向（2026-11-30 已改回）。
- 修改后：dev2 SPI 与 ABZ 同向递增。
- 已重新 `focmode 3`、`t_axis zero`。
- 后续电角度以 dev2 为绝对源，ABZ 做 20 kHz 增量。

---

## 2026-11-30 当前状态

- `HW_ENC_INVERT_DIR=0`，ABZ 不再取反；
- dev1 与 ABZ 1:1 同源；
- 最终电角度源为 dev1；
- 之前 `HW_ENC_INVERT_DIR=1` 的段落为历史记录。
