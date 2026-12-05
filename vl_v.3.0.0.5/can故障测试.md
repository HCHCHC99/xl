# 保护故障注入测试清单（0x18FF5858）

> 2026-12-05。目的：用 msh 现场注入各类保护故障，观察
> ① 电机是否按预期停机 ② 业务/轴状态是否进入预期 ③ CAN 帧 `0x18FF5858` 是否与 RTT 一致。
>
> 相关：`配置存储.md`（参数落盘）、`优化.md` §5/§7（故障位与调试帧）、
> `applications/protect/protect_bits.h`（唯一位定义）。
> 解码器：`tools/protect_can_decode.py`。

---

## 0. 通用准备

### 0.1 前置

```
t_bench                     # 起车 + cansilent 0 + 母线 13.2V（台架）
t_protect stat              # 基线：bits=0x00000000  last=none  stops=0
t_cfg get swing_zero_stop   # 过零截停开关，默认 1
focmode                     # 确认当前 0=IDLE
```

整车 `PROTECT_CAN_DEBUG_ENABLE` 必须为 **1**（`protect_cfg.h:31`，当前就是 1），
否则总线上一帧都不会有。

### 0.2 观测三处

| 观测点 | 命令/位置 | 看什么 |
|---|---|---|
| RTT | `[PRT] bit=N name=... layer=L? detail=...` | 首次置位时打印一次，50 ms 内补打 |
| 状态 | `t_protect stat` | bits / last / stops / FOC 模式 / OC 参数 |
| CAN | `0x18FF5858`，100 ms 周期 | byte0~3 位图、byte4 last、byte5 状态、byte6 计数、byte7 alive |

### 0.3 解码器（只输 4 字节即可）

`tools/protect_can_decode.py` 已支持只给 bit0~3 的 4 个字节：

```
python tools\protect_can_decode.py "00 00 20 01"
```

```
ID=0x18FF5858  bits=0x01200000
  [21] LIFT_SENSOR_FAULT L3  举升传感器故障
  [24] SEQ_TIMEOUT      L3  序列超时
  (only bit0~3 given; last/state/stops/alive not provided)
```

给满 8 字节则连 last/state/stops/alive 一起解；双击运行进交互模式，粘一行解一行。

### 0.4 每个用例前后必做

```
t_protect clear             # 清故障位（否则下一个用例 bits 会累计）
focmode 0                   # 回 IDLE
```

- 故障位 **sticky**：只由 `t_protect clear` 或重新上电清除。不清就测下一个，CAN 帧会同时亮多个位。
- `t_protect clear` **不清** `stops`（byte6 是上电累计）。
- 抓帧要等 ≥150 ms（帧周期 100 ms），别在触发瞬间判"没发"。

### 0.5 参数生效方式（很关键）

| 参数类 | 生效方式 | 例子 |
|---|---|---|
| FOC 过流组 | **热生效**，`t_protect set` 后立即 `Foc_Protect_ApplyCfg()` | `prot_oc_fast_a_x100`、`prot_oc_slow_a_x100` |
| 轴保护组 | **需重启**（`axis_prot_load()` 只在 init 跑） | `prot_axis_limit_r_x10`、`prot_axis_stop_timeout_ms` |
| 堵转组 | **需重启**（`motor_stall_init()` 在启动表里读一次） | `stall_oc1_a10` 等 |
| 过零截停 | **热生效**，`swing_angle_update()` 每拍读一次 | `swing_zero_stop` |

改完要重启的项，用 `t_protect set <id> <val> save` + `reset`；
测完记得改回默认值（下表每个用例都写了恢复命令）。

---

## 1. 故障位与注入方式总表

| bit | 名称 | 注入手段 | 需重启 | CAN 前 4 字节 |
|---|---|---|---|---|
| 0 | OC_FAST | `t_protect set prot_oc_fast_a_x100 100` | 否 | `01 00 00 00` |
| 1 | OC_SLOW | `t_protect set prot_oc_slow_a_x100 100` + `prot_oc_slow_confirm_ms 10` | 否 | `02 00 00 00` |
| 2 | STALL_OC | `t_cfg set stall_oc1_a10 20 save` + 重启，再堵转 | **是** | `04 00 00 00` |
| 3 | STALL_LOW_RPM | 已废弃，**永不置位** | — | 预期不出现 |
| 4 | CAL_OC | 过流阈值压低后跑 `focmode 3` | 否 | `10 00 00 00` |
| 8 | LIMIT_LEFT | `prot_axis_limit_l_x10 -50` + 重启，向左点动 | **是** | `00 01 00 00` |
| 9 | LIMIT_RIGHT | `prot_axis_limit_r_x10 50` + 重启，向右点动 | **是** | `00 02 00 00` |
| 10 | ZERO_STOP | `swing_zero_stop 1`，从正角度长按向左过 0° | 否 | `00 04 00 00` |
| 11 | STOP_TIMEOUT | `prot_axis_stop_timeout_ms 100` + 重启，运动后松手 | **是** | `00 08 00 00` |
| 12 | BRAKE_FAULT | **无注入点**（`BRAKE_STATE_FAULT` 只在被注释的代码里） | — | 预期不出现 |
| 13 | ENCODER_FAULT | 运动中 `t_sim clear swing`（关掉台架模拟 → 真实解算无效） | 否 | `00 20 00 00` |
| 14 | FOC_MODE_LOST | 松手进入 STOPPING 后立刻 `focmode 1` | 否 | `00 40 00 00` |
| 16 | UV_EMERGENCY | 运动中 `t_sim bus 10500` | 否 | `00 00 01 00` |
| 17 | COMM_FAULT | **未接入**，无置位点 | — | 预期不出现 |
| 18 | VEHICLE_FAULT | **未接入**，无置位点 | — | 预期不出现 |
| 19 | VALVE_FAULT_UP | `t_valve_fb test`（自带注入） | 否 | `00 00 08 00` |
| 20 | VALVE_FAULT_DOWN | 同上 | 否 | `00 00 10 00` |
| 21 | LIFT_SENSOR_FAULT | `t_sim lift 4900`（≥4800 mV 持续 2 s） | 否 | `00 00 20 00` |
| 22 | LIFT_LIMIT_UPPER | `t_sim lift 4200` 后 `t_lift up hold` 到 ≥55° | 否 | `00 00 40 00` |
| 23 | LIFT_LIMIT_LOWER | `t_sim lift 300` 后 `t_lift down hold` 到 ≤−54° | 否 | `00 00 80 00` |
| 24 | SEQ_TIMEOUT | 一键运行中打断举升（`t_sim lift 4900`） | 否 | `00 00 00 01` |
| 25 | SEQ_ABORT_FAULT | 一键运行中注入非超时类故障 | 否 | `00 00 00 02` |
| 26 | SEQ_ABORT_MANUAL | 一键运行中按手动键 | 否 | `00 00 00 04` |
| 27 | ACC_OFF_STOP | 运动中 `t_sim acc off` | 否 | `00 00 00 08` |
| 31 | OTHER | 保留，无置位点 | — | 预期不出现 |

> 表中的"CAN 前 4 字节"就是给解码器的输入，例如 `00 00 20 00` = bit21。

---

## 2. L1 电机侧

### F-01 快层过流（bit0）

```
t_protect set prot_oc_fast_a_x100 100        # 1.00A，热生效
t_protect get prot_oc_fast_a_x100            # 确认 RAM=100
focmode 9 600                                # 或长按方向键
```

期望：

- 起转 **150 ms 后**才进入统计（`prot_oc_blank_ms`），之后约 1~2 ms 跳闸
- RTT：`[PRT] bit=0 name=OC_FAST layer=L1 detail=...` + `[PRT] STOP bits=0x1 ...`
- 电机：立即全低 + 抱闸急停，`focmode` 回 0
- `t_protect stat`：`bits=0x00000001  last=0`
- CAN：`01 00 00 00`, byte5=3

恢复：

```
t_protect set prot_oc_fast_a_x100 6000 save
t_protect clear
focmode 0
```

> `prot_oc_latch_trips` 默认 3：连续 3 次跳闸后进入 LATCH，需 `t_protect clear` 才能再起转。

### F-02 慢层过流（bit1）

```
t_protect set prot_oc_fast_a_x100 6000       # 确保快层不先跳
t_protect set prot_oc_slow_a_x100 100
t_protect set prot_oc_slow_confirm_ms 10
focmode 9 600
```

期望：约 10 ms 后 `bit=1 name=OC_SLOW`；电机停 + 抱闸；CAN `02 00 00 00`。

恢复：`prot_oc_slow_a_x100 5000`、`prot_oc_slow_confirm_ms 500`，均 `save`；`t_protect clear`。

### F-03 堵转（bit2）— 需重启

```
t_cfg set stall_oc1_a10 20 save      # 2.0A（原 48A）
reset
```

重启后：长按方向键让筒顶住机械死点（或用 `t_axis jog` 顶住），母线电流持续 >2A：

- RTT：`[PRT] bit=2 name=STALL_OC layer=L1 detail=...`
- 电机：全低 + 20 kHz 紧急抱闸
- CAN：`04 00 00 00`

恢复：`t_cfg set stall_oc1_a10 480 save` + `reset`；`t_protect clear`。

### F-04 校准中过流（bit4）

```
t_protect set prot_oc_fast_a_x100 100
t_calib start          # 或长按标定键
```

期望：对齐强拖电流 >1A → 同时置 `CAL_OC` 与 `OC_FAST`：

- RTT：两条 `[PRT] bit=4` / `bit=0`
- CAN：`11 00 00 00`（bit0+bit4），last=4
- `t_calib status` → `FAIL`，reason=`foc refused` 或 `align invalid`

恢复：`prot_oc_fast_a_x100 6000 save`、`t_protect clear`。

---

## 3. L2 轴侧

### F-05 右软限位（bit9）— 需重启

```
t_protect set prot_axis_limit_r_x10 50 save     # +5.0°
reset
t_veh                                            # 确认 STARTED
t_sim key right hold                             # 从 0° 向右
```

期望：

- 目标被钳到 5.0°：`[Axis] over-limit high: outward refused`（若已越限）或目标直接钳位
- RTT：`[PRT] bit=9 name=LIMIT_RIGHT layer=L2`
- 电机：到 5° 停，方向被禁
- CAN：`00 02 00 00`

恢复：`prot_axis_limit_r_x10 2160 save` + `reset`；`t_protect clear`；`t_sim key none`。

### F-06 左软限位（bit8）— 需重启

同上，改 `prot_axis_limit_l_x10 -50`，向左点动，期望 `00 01 00 00`。
恢复改回 `-1010`。

### F-07 过零截停（bit10）

```
t_cfg set swing_zero_stop 1 save     # 热生效，默认已是 1
t_sim key right pulse                # 先走到 +10° 左右
t_sim key left hold                  # 长按向左，跨过 0°
```

期望：

- `[Axis] zero-stop: cur=.. target=.. -> clamp 0 (release required)`
- 停在 0° 附近，必须松手重按才能继续
- CAN：`00 04 00 00`

恢复：`t_protect clear`；`t_sim key none`。

### F-08 停止超时（bit11）— 需重启，时序敏感

```
t_protect set prot_axis_stop_timeout_ms 100 save
reset
focmode 9 600          # 或长按方向键后松手
t_sim key left hold
t_sim key none
```

期望：`[Axis] stop timeout, force lock` + `[PRT] bit=11`；电机断电 + 锁闸；CAN `00 08 00 00`。

> 位置环通常 100~300 ms 就给 `in_pos`，100 ms 超时才有机会触发；不触发就把超时再调小（下限 100 ms）。

恢复：`prot_axis_stop_timeout_ms 5000 save` + `reset`。

### F-09 抱闸故障（bit12）

**当前无注入点**。`BRAKE_STATE_FAULT` 只在 `hw_brake.c` 被注释的代码里出现，
没有任何命令能把它置起来。本项**不做注入测试**，只在真实抱闸故障时验证。

### F-10 编码器故障（bit13）

```
t_sim swing 600            # 激活台架模拟，让解算有效
t_sim key left hold        # 开始转
# 转起来之后：
t_sim clear swing          # 关掉模拟 → 真实 SPI 解算无效
```

期望：

- `[Swing] angle solve INVALID` / `encoder_fault -> 1`
- `[Axis] encoder fault: abort`
- RTT：`[PRT] bit=13 name=ENCODER_FAULT layer=L2`
- 电机：立即停 + 锁闸；回转状态机进 FAULT
- CAN：`00 20 00 00`

恢复：`t_sim swing 600`（解算恢复 → 故障自动清除）；`t_protect clear`；`t_sim key none`。

> 必须在**运动中**注入：`swing_axis` 只在 `ALIGN/GATE/POSITION` 态才置这一位。

### F-11 FOC 模式丢失（bit14）

```
t_sim key left hold
t_sim key none             # 松手 → 轴进 STOPPING
focmode 1                  # 200 ms 内敲，把位置环踢掉
```

期望：`[Axis] stop: FOC mode=1, lock now` + `[PRT] bit=14`；CAN `00 40 00 00`。

> 时间窗只有减速那几百毫秒，敲慢了就变正常停机。多做几次。

恢复：`focmode 0`；`t_protect clear`。

---

## 4. L3 业务侧

### F-12 欠压急停（bit16）

```
t_sim key left hold
t_sim bus 10500            # < 11.0V 持续 30ms
```

期望：

- `[UV] ...` + `app_emergency_stop`：FOC IDLE + 锁闸 + 举升关阀
- RTT：`[PRT] bit=16 name=UV_EMERGENCY layer=L3`
- CAN：`00 00 01 00`
- 状态帧 `t_sta` 的 `power_voltage_sta` = 欠压

恢复：`t_sim bus 13200`；`t_protect clear`；`t_sim key none`。

> 母线跌到 11.0V 以下才算，设 11000 整不算（判据是 `<`）。给 10500 稳。

### F-13 阀故障（bit19/20）

```
t_valve_fb stat            # 先看基线
t_valve_fb test            # 自带注入：开路/短路各测一遍，约数秒
```

期望：测试过程中先后出现

- `[PRT] bit=19 name=VALVE_FAULT_UP layer=L3` → CAN `00 00 08 00`
- `[PRT] bit=20 name=VALVE_FAULT_DOWN layer=L3` → CAN `00 00 10 00`
- 举升进 FAULT，阀输出关断

恢复：`t_protect clear`；`t_lift` 看传感器链路、`t_sta` 看 B1 的阀故障位是否回 0。

> `test` 走的是 `input_sim` 注入（`0x18FF0E63`），不需要真实阀反馈接线；
> 若 `t_valve_fb` 打印 `sim=off`，先确认 `VFB_SIM_OK` 已编入。

### F-14 举升传感器故障（bit21）

```
t_sim lift 4900            # ≥4800 mV，持续 2 s
```

期望：`[LiftSensor] FAULT: 4900mV held 2000ms` → `[PRT] bit=21`；CAN `00 00 20 00`。

恢复：`t_sim lift 2203`（约 0°）；2 s 后 `[LiftSensor] RECOVER`；`t_protect clear`。

### F-15 举升上/下限（bit22/23）

```
t_sim lift 4200            # ≈54.9°，贴着上限 55.0°
t_sim key up hold          # 举升上升（开阀后模拟角度 ~6°/s 自行爬升）
```

期望：到 55.0° 停 → `[PRT] bit=22`；CAN `00 00 40 00`。
下限同理：`t_sim lift 300` + `t_sim key down hold` → `bit=23` / `00 00 80 00`。

> 注意 `t_lift` 只是诊断（打印传感器链路），不能驱动举升；开阀要用 `t_sim key up/down`。

### F-16 一键超时（bit24）

```
t_seq_run rear             # 一键右后：先抬举升 → 再回转，约 20 s
t_sim lift 4900            # 运行中把举升读数打到超限 → 举升动作失败
```

期望（实测过，2026-12-05 14:52 日志）：

```
[LiftMove] TIMEOUT: cur=292 target=340 elapsed=15049ms
[Seq] Step 2 TIMEOUT
[Seq] Abort reason: TIMEOUT
[PRT] bit=24 name=SEQ_TIMEOUT layer=L3
```

CAN：`00 00 00 01`（若同时有 bit21，则是 `00 00 20 01`）。

### F-17 一键手动中止（bit26）

```
t_seq_run rear             # 一键跑起来
t_sim key left hold        # 运行中按手动键
```

期望：`[Seq] Abort reason=INTERRUPT` + `[PRT] bit=26`；CAN `00 00 00 04`。

### F-18 一键故障中止（bit25）

一键运行中注入**非超时**类故障（例如 `t_sim clear swing` 造编码器故障）：

期望：`Abort reason=FAULT` + `bit=25`；CAN `00 00 00 02`。
这条和 bit24 的区别只在 `Abort reason`，容易混淆，测时注意看 RTT。

### F-19 钥匙下电停机（bit27）

```
t_sim key left hold
t_sim acc off              # 运动中掉钥匙
```

期望：`[ACC] OFF` + 急停 + `[PRT] bit=27`；CAN `00 00 00 08`。

恢复：`t_sim acc on`；`t_bench` 重新起车；`t_protect clear`。

### F-20 不可注入的位

| bit | 名称 | 原因 |
|---|---|---|
| 3 | STALL_LOW_RPM | A 方案已移除低速判据，代码不再置位 |
| 12 | BRAKE_FAULT | 无注入点，`BRAKE_STATE_FAULT` 只在注释里 |
| 17 | COMM_FAULT | `Protect_SetBit` 无调用点（P5 未接） |
| 18 | VEHICLE_FAULT | 同上 |
| 31 | OTHER | 保留 |

这几个位在 CAN 上**应该永远为 0**。如果看到它们亮，说明有未登记的置位路径，要当缺陷报。

---

## 5. 结果判定

每个用例按三条同时判：

| 维度 | 通过标准 |
|---|---|
| 电机 | 立即停转、抱闸锁止（`[HW-BRAKE] locking/locked`），不会自己再动 |
| 状态 | `t_protect stat` 的 bits/last 与注入位一致；`t_sta` 对应故障位为 1 |
| CAN | 前 4 字节等于表中值，byte5=3，byte4=该位序号，byte6 较上一次 +1 |

三条中任一不符即为缺陷，记录时请附：注入命令、注入时刻、`t_protect stat` 全文、
连续 5 帧 `0x18FF5858` 原始数据（相邻两帧 alive 应 +1）。

## 6. 收尾

```
t_protect clear
t_protect stat                      # bits=0, stops 保留
focmode 0
t_sim key none
t_sim bus 13200
t_sim lift 2203
t_cfg get swing_zero_stop
```

被改过的、需要重启才生效的参数（限位/超时/堵转），务必改回默认并 `reset`：

```
t_protect set prot_axis_limit_r_x10 2160 save
t_protect set prot_axis_limit_l_x10 -1010 save
t_protect set prot_axis_stop_timeout_ms 5000 save
t_cfg set stall_oc1_a10 480 save
reset
```
