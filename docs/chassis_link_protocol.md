# 底盘板间通信协议（CAN v0）

> 目标：在**两块 STM32H723 喵板**之间恢复原有的底盘通信语义：
> 云台板把 DT7 解析出的归一化底盘速度指令发给底盘板，底盘板回传四轮转速/温度。
> 物理层从 UART7 改为 **FDCAN3 经典 CAN**；旧的 16/20 字节 UART 帧保留为
> `BOARD_LINK_USE_CAN = 0` 的回退路径。

---

## 1. 物理层

| 项 | 值 |
|---|---|
| 接口 | FDCAN3，经典 CAN 2.0B（不使用 CAN FD） |
| 速率 | 1 Mbps |
| 数据长度 | 固定 8 字节/帧 |
| ID | 11 位标准帧；只使用 `0x100`、`0x110`、`0x111` |
| 引脚 | 喵板 FDCAN3：PD12 RX / PD13 TX |
| 终端 | 链路两端各 120 Ω；中间滑环不作为终端 |
| 共地 | 随滑环 GND 共地 |
| 用途 | FDCAN3 只用于板间链路，不挂电机 |
| 校验 | 数据完整性由 CAN 控制器（CRC15 + ACK + 错误帧）保证；不另加应用层 CRC |

> 旧 UART7 链路（PE7/PE8）和 C 板 USART1 链路已停用。`BOARD_LINK_USE_CAN = 0`
> 可编译回旧 UART 实现，仅用于台架对比/回退。

---

## 2. 帧格式

所有多字节字段为**小端**。实现按字节显式打包/解包，不依赖结构体对齐。

### 2.1 指令帧（云台板 → 底盘板）`0x100`，8 字节，100 Hz

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `seq` | uint8 | 帧序号，每发一帧 +1，溢出回绕 |
| 1 | `flags` | uint8 | bit0 使能；bit1 小陀螺；bit2–3 保留必须 0；bit4–7 协议版本 = 1 |
| 2–3 | `vx` | int16 | 归一化 vx ×10000，∈[-10000,10000] |
| 4–5 | `vy` | int16 | 归一化 vy ×10000 |
| 6–7 | `wz` | int16 | 归一化 yaw rate ×10000（不含小陀螺偏置） |

### 2.2 轮速反馈帧（底盘板 → 云台板）`0x110`，8 字节，100 Hz

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0–1 | `wheel_omega[0]` | int16 | 轮 1 转速，rad/s ×100 |
| 2–3 | `wheel_omega[1]` | int16 | 轮 2 转速 |
| 4–5 | `wheel_omega[2]` | int16 | 轮 3 转速 |
| 6–7 | `wheel_omega[3]` | int16 | 轮 4 转速 |

> 轮速用 **×100**，范围 ±327.67 rad/s，分辨率 0.01 rad/s。
> 旧 UART 协议用 ×10000，int16 只能到 ±3.27 rad/s，实际会饱和。

### 2.3 状态反馈帧（底盘板 → 云台板）`0x111`，8 字节，100 Hz

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `seq` | uint8 | 帧序号，+1 回绕 |
| 1 | `link_online` | uint8 | 1 = 底盘板认为最近指令未超时 |
| 2 | `error_code` | uint8 | bit0 = 指令超时；其余保留 |
| 3–6 | `temperature[4]` | uint8[4] | 四轮电机温度（℃） |
| 7 | `version` | uint8 | 协议版本 = 1 |

---

## 3. 定标与语义

- **vx / vy / wz**：归一化值 ∈ [-1,1]，乘 `kChassisLinkScale = 10000` 后放进 int16。
  - `+vx` = 车头向前；`+vy` = 车头向左；`+wz` = 逆时针（俯视）。
- **使能位（flags bit0）**：1 = 允许底盘动作。来源为云台板 `!StandardIsSafeMode()`，
  即「DT7 在线且不在开关安全模式」。
- **小陀螺位（flags bit1）**：1 = 开启小陀螺。来源为 `SwitchIsUp(sw1)`。
- **wz 不含小陀螺偏置**：底盘板收到后自己叠加 `kStandardChassisAutoSpinOmegaRadps`。
- **轮速反馈**：`wheel_omega ×100`，底盘板由 `DjiMotor.state.omega` 填。
- **温度反馈**：四轮电机温度（℃）。
- **链路在线**：`link_online` + 100 ms 超时共同判断；超时清零 `vx/vy/wz`、撤使能、停车。

---

## 4. 定时与超时

| 方向 | 周期 | 说明 |
|---|---|---|
| 指令帧 `0x100` | 10 ms（100 Hz） | 云台板 `ChassisTaskLoop()`，2 ms 节拍 5 分频 |
| 反馈帧 `0x110/0x111` | 10 ms（100 Hz） | 底盘板 Manager 任务；`ChassisLinkSendFeedback()` |
| 指令超时 | 100 ms | 底盘板 `ChassisLinkUpdate()` 清零、撤使能、停车 |
| 反馈超时 | 100 ms | 云台板 `ChassisLinkFeedbackIsOnline()` 用 |

底盘板建议在 10 ms 的 Manager 任务里调用：

```c
ChassisLinkUpdate();   // 超时检查 + 在线状态
```

云台板不需要 `ChassisLinkUpdate()`；`ChassisLinkSendCommand()` 每 10 ms 调用一次。

---

## 5. 安全链

1. 云台板 DT7 失联（>100 ms）→ `StandardIsSafeMode()` 为真 → `0x100` 使能位 = 0。
2. 底盘板 >100 ms 收不到合法 `0x100` → `ChassisLinkUpdate()` 清零
   `vx/vy/wz`、撤使能 → 底盘安全模式停车。
3. `0x110/0x111` 反馈丢失不影响底盘安全链，但云台板可据此标记反馈离线。
4. CAN 层坏帧由控制器丢弃；应用层再做：
   - `DLC == 8`、ID 属于 `0x100/0x110/0x111`、版本 = 1；
   - `seq` 重复/旧帧丢弃；序号跳变计数；
   - `vx/vy/wz` 限幅到 [-1,1]。
5. FDCAN3 当前保持 CubeMX 默认的自动重传；断线恢复后依赖 `seq`、100 ms 超时和
   下一帧保证新鲜度。如果实测发现旧帧/FIFO 占用有影响，再单独调整 FDCAN3 的
   `AutoRetransmission`（不影响电机总线 FDCAN1/2）。

---

## 6. 代码位置与接口

| 文件 | 内容 |
|---|---|
| `Skywalker/Application/Inc/app_chassis_link.h` | 8 字节帧、ID、定标、状态/统计结构、API |
| `Skywalker/Application/Src/app_chassis_link.c` | FDCAN3 收发、seq/DLC/版本/超时、统计 |
| `Skywalker/Application/Src/app_robot.c` | `ChassisTaskInit()` 调 `ChassisLinkInit()`；`ChassisTaskLoop()` 调 `ChassisLinkSendCommand()` |

平台接口：

```c
void ChassisLinkInit(void);
void ChassisLinkSendCommand(float vx, float vy, float wz,
                            bool enable, bool auto_spin);
void ChassisLinkSendFeedback(const float wheel_omega[4],
                             const uint8_t temperature[4],
                             bool link_online, uint8_t error_code);
void ChassisLinkUpdate(void);
bool ChassisLinkIsOnline(void);
bool ChassisLinkFeedbackIsOnline(void);
bool ChassisLinkGetCommand(ChassisCommand *out);
bool ChassisLinkGetFeedback(ChassisFeedback *out);
void ChassisLinkGetStats(ChassisLinkStats *out);
```

- `ChassisLinkSendCommand()`：云台板用，100 Hz。
- `ChassisLinkSendFeedback()`：底盘板用，100 Hz，一次发 `0x110` + `0x111`。
- `ChassisLinkUpdate()`：底盘板 10 ms 调；做 100 ms 超时清零。
- `ChassisLinkGetCommand()` / `ChassisLinkGetFeedback()`：带临界区拷贝，返回是否在线。
- `ChassisLinkGetStats()`：tx/rx、DLC/版本/未知 ID、seq gap/dup、超时计数。

---

## 7. 与旧 UART 协议的差异

| 项 | 旧 UART | CAN v0 |
|---|---|---|
| 物理层 | UART7 921600 8N1，DMA+空闲中断 | FDCAN3 经典 CAN 1 Mbps |
| 指令 | 16 字节 `CB` + CRC16 | 8 字节 `0x100`，无应用 CRC |
| 反馈 | 20 字节 `CF` + CRC16 | 8 字节 `0x110` + 8 字节 `0x111` |
| 轮速定标 | int16 ×10000（±3.27 rad/s 饱和） | int16 ×100（±327.67 rad/s） |
| 校验 | 应用层 CRC16 | CAN 硬件 CRC15/ACK/错误帧 + DLC/版本/seq/超时 |
| 频率 | 100 Hz | 100 Hz |
| 超时 | 100 ms | 100 ms |
| yaw | 无 | 无（yaw 迁移到任务三再加 `0x101/0x112`） |

---

## 8. 测试建议（对应 subsystem-tests）

- **COM-06**：两块 H723 对联，CAN 分析仪确认 `0x100/0x110/0x111` 收发、DLC=8、
  未知 ID 被丢弃；断线后恢复。
- **COM-07**：确认 `0x100/0x110/0x111` 都是 100 Hz；60 s 内 `tx_command_count`
  与 `rx_command_count` 匹配；总线负载约 3.3%。
- **ENV-02**：`ChassisLinkInit()` 在任务上下文调用；FDCAN3 只被链路初始化。
- **ENV-04**：`ChassisLinkRxCallback` 单次用时、`ChassisLinkUpdate()` 用时、栈余量。
- **COM-05（回归）**：UART7 不再用于链路；UART1/5/10 的原有功能不变。
- **超时**：拔掉链路，底盘板 100 ms 内 `ChassisLinkIsOnline()` 为 false，
  `g_chassis_command` 清零、使能撤掉；恢复后下一帧重新在线。
- **seq/坏帧**：注入重复 seq、跳变 seq、错误版本、DLC=7、未知 ID，确认计数增加且
  不污染控制值。

---

## 附录：旧 UART 协议（回退/历史）

`BOARD_LINK_USE_CAN = 0` 时仍可编译旧实现：

- UART7，921600 8N1，DMA + 空闲中断；喵板 PE8 TX / PE7 RX。
- 指令帧 16 字节：`head[2]='C','B'`、`seq`、`flags`、`vx/vy/wz` int16 ×10000、
  `reserved_0/1`、`crc16`（CRC-16/MCRF4XX）。
- 反馈帧 20 字节：`head[2]='C','F'`、`seq`、`link_online`、`wheel_omega[4]` int16 ×10000、
  `temperature[4]`、`error_code`、`reserved`、`crc16`。
- 旧 C 板（STM32F407）使用 USART1：PA9 TX / PB7 RX；该硬件已退役，仅作历史参考。
