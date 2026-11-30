# 底盘板间通信协议（CAN v0）

> 目标：在**两块 STM32H723 喵板**之间恢复原有的底盘通信语义：
> 云台板把 DT7 解析出的归一化底盘速度指令发给底盘板，底盘板回传四轮转速/温度。
> 物理层从 UART7 改为 **FDCAN3 经典 CAN**；旧的 16/20 字节 UART 帧保留为
> `BOARD_LINK_USE_CAN = 0` 的回退路径。
>
> 本版新增 **0x101 / 0x112**：云台板把 yaw 关节角速度指令发给底盘板，底盘板
> 直接下发 DM4310 速度模式，并回传电机角度/角速度/错误码/温度。

---

## 1. 物理层

| 项 | 值 |
|---|---|
| 接口 | FDCAN3，经典 CAN 2.0B（不使用 CAN FD） |
| 速率 | 1 Mbps |
| 数据长度 | 固定 8 字节/帧 |
| ID | 11 位标准帧；只使用 `0x100`、`0x101`、`0x110`、`0x111`、`0x112` |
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

### 2.4 yaw 指令帧（云台板 → 底盘板）`0x101`，8 字节，100 Hz

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `seq` | uint8 | 帧序号，每发一帧 +1，溢出回绕 |
| 1 | `flags` | uint8 | bit0 使能；bit1–3 保留必须 0；bit4–7 协议版本 = 1 |
| 2–3 | `yaw_rate` | int16 | 关节角速度指令，rad/s ×1000，∈[-32.767,32.767] |
| 4–7 | `reserved` | uint8[4] | 必须 0 |

> `yaw_rate` 是云台板已经闭环算出的**关节角速度**（不是归一化量）。底盘板在
> 速度模式下直接把它写进 `DmMotor.state.given_omega`，不再做角速度闭环。
> 云台板控制律限幅 ±3 rad/s；底盘板建议再加一道 ±5 rad/s 的硬限幅。

### 2.5 yaw 反馈帧（底盘板 → 云台板）`0x112`，8 字节，100 Hz

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `seq` | uint8 | 帧序号，+1 回绕 |
| 1 | `flags` | uint8 | bit0 底盘板认为 `0x101` 在线；bit1 达妙反馈在线；bit2 底盘板 IMU 就绪；bit3 保留必须 0；bit4–7 协议版本 = 1 |
| 2 | `error_code` | uint8 | 达妙错误码，0–15 |
| 3–4 | `angle` | int16 | 达妙反馈角，rad ×1000 |
| 5–6 | `omega` | int16 | 达妙反馈角速度，rad/s ×1000 |
| 7 | `temperature` | uint8 | MOS 温度（℃） |

> `angle` / `omega` 是驱动层按 J4310 量程换算后的物理量，不做额外零位/减速比
> 处理；云台板只用于遥测/视觉/诊断，不参与 yaw 控制闭环。
>
> bit2 `chassis_imu_ready` 是云台板决定 `0x100` 是否做云台系→场地系旋转的门控：
> 底盘板 IMU 未就绪时会退化为车头相对（ψ=0），云台板必须同时停止旋转，
> 否则会重复旋转/错向。

---

## 3. 定标与语义

- **vx / vy / wz**：归一化值 ∈ [-1,1]，乘 `kChassisLinkScale = 10000` 后放进 int16。
  - `+wz` = 逆时针（俯视）。
  - **vx/vy 的语义是场地系**，不是云台系。`+vx` 是云台系前方经 `φ` 旋转后的
    世界方向，`+vy` 是该方向的左侧。云台板用自己的云台 IMU 绝对航向 `φ`
    把摇杆（前=云台前）旋到场地系后再发：
    `vx_world = cosφ·vx_stick - sinφ·vy_stick`，
    `vy_world = sinφ·vx_stick + cosφ·vy_stick`；
    旋转后若模长大于 1，按模长归一化，避免 0x100 限幅改变方向。
  - 底盘板继续用底板 IMU 航向 `ψ` 做场地系→车体系：
    `vx_body = cosψ·vx_world + sinψ·vy_world`，
    `vy_body = -sinψ·vx_world + cosψ·vy_world`。
  - 两次旋转合起来是 `R(φ-ψ)`，即云台相对底盘的转角。这样"前后左右以云台为准"
    由两次旋转自然得到，底盘板的平移代码不需要改。
  - 云台板只有在 `0x112` 的 bit2（底盘 IMU 就绪）为 1 时才做这次旋转；底盘板
    IMU 失效时它按车头相对处理（ψ=0），云台板同步退回发原始云台系指令。
  - **上电零点**：`φ` 和 `ψ` 都是各自上电后积分，两个坐标系必须在同一朝向上
    上电（云台与底盘正向对齐），否则车头会有固定偏角。做不到对齐时，在云台板
    `kStandardGimbalYawWorldOffsetRad` 填上电时的关节角。
- **使能位（flags bit0）**：1 = 允许底盘动作。来源为云台板 `!StandardIsSafeMode()`，
  即「DT7 在线且不在开关安全模式」。
- **小陀螺位（flags bit1）**：1 = 开启小陀螺。来源为 `SwitchIsUp(sw1)`。
  - 底盘板按 `wz + kStandardChassisAutoSpinOmegaRadps` 自转。
  - 云台板在进入小陀螺的瞬间把目标航向锁在当前绝对航向，由 P 环保持；
    车体 4 rad/s、kp=6 时约有 0.67 rad 固定滞后。**不要每拍把目标跟住实测**，
    否则 P 项恒为 0、只剩 `-yaw_rate` 阻尼，云台会以约一半车体转速漂移。
- **wz 不含小陀螺偏置**：底盘板收到后自己叠加 `kStandardChassisAutoSpinOmegaRadps`。
- **yaw 指令（0x101）**：`yaw_rate` 是 rad/s 物理量，乘 `kChassisLinkYawScale = 1000`
  后放进 int16；底盘板速度模式直接下发，限幅 ±5 rad/s。
- **yaw 使能（0x101 flags bit0）**：与 0x100 同一来源；0 时底盘板把 yaw 目标置 0。
- **轮速反馈**：`wheel_omega ×100`，底盘板由 `DjiMotor.state.omega` 填。
- **温度反馈**：四轮电机温度（℃）。
- **yaw 反馈（0x112）**：`angle/omega` 为达妙协议反馈，乘 1000 放进 int16；
  `error_code` 为达妙错误码；`temperature` 为 MOS 温度。仅遥测，不参与闭环。
- **链路在线**：`link_online` + 100 ms 超时共同判断；超时清零 `vx/vy/wz`、撤使能、停车；
  `0x101` 独立做 100 ms 超时，超时把 yaw 目标置 0。

---

## 4. 定时与超时

| 方向 | 周期 | 说明 |
|---|---|---|
| 指令帧 `0x100` | 10 ms（100 Hz） | 云台板 `ChassisTaskLoop()`，2 ms 节拍 5 分频 |
| yaw 指令 `0x101` | 10 ms（100 Hz） | 云台板 `ChassisTaskLoop()`，与 `0x100` 同拍；`ChassisLinkSendYawCommand()` |
| 反馈帧 `0x110/0x111` | 10 ms（100 Hz） | 底盘板 Manager 任务；`ChassisLinkSendFeedback()` |
| yaw 反馈 `0x112` | 10 ms（100 Hz） | 底盘板 Manager 任务；`ChassisLinkSendYawFeedback()` |
| 指令超时 | 100 ms | 底盘板 `ChassisLinkUpdate()` 清零、撤使能、停车 |
| yaw 指令超时 | 100 ms | 底盘板 `ChassisLinkUpdate()` 把 yaw 目标置 0 |
| 反馈超时 | 100 ms | 云台板 `ChassisLinkFeedbackIsOnline()` / `ChassisLinkYawFeedbackIsOnline()` |

底盘板建议在 10 ms 的 Manager 任务里调用：

```c
ChassisLinkUpdate();   // 超时检查 + 在线状态
```

云台板不需要 `ChassisLinkUpdate()`；`ChassisLinkSendCommand()` 和
`ChassisLinkSendYawCommand()` 每 10 ms 各调用一次。

---

## 5. 安全链

1. 云台板 DT7 失联（>100 ms）→ `StandardIsSafeMode()` 为真 → `0x100` 和
   `0x101` 的使能位都 = 0。
2. 底盘板 >100 ms 收不到合法 `0x100` → `ChassisLinkUpdate()` 清零
   `vx/vy/wz`、撤使能 → 底盘安全模式停车。
3. 底盘板 >100 ms 收不到合法 `0x101` → `ChassisLinkUpdate()` 把 yaw 目标置 0；
   `ChassisStop()` 每 2 ms 发零速帧，达妙保持使能但速度为 0（电刹车）。
4. **`ChassisStop()` 必须显式把 `yaw.state.given_omega` 写 0**，不能只发当前值：
   否则链路掉线时会把最后一帧的速度一直发下去。
5. `0x110/0x111/0x112` 反馈丢失不影响底盘安全链，但云台板可据此标记反馈离线；
   云台板 yaw 控制用自身 IMU，不依赖 `0x112` 闭环。
6. CAN 层坏帧由控制器丢弃；应用层再做：
   - `DLC == 8`、ID 属于 `0x100/0x101/0x110/0x111/0x112`、版本 = 1；
   - `seq` 重复/旧帧丢弃；序号跳变计数；
   - `vx/vy/wz` 限幅到 [-1,1]；`yaw_rate` 限幅到 ±32 rad/s（底盘板再限 ±5）；
   - `0x112` 的 `angle/omega` 限幅到 ±32 rad。
7. FDCAN3 当前保持 CubeMX 默认的自动重传；断线恢复后依赖 `seq`、100 ms 超时和
   下一帧保证新鲜度。如果实测发现旧帧/FIFO 占用有影响，再单独调整 FDCAN3 的
   `AutoRetransmission`（不影响电机总线 FDCAN1/2）。

---

## 6. 代码位置与接口

| 文件 | 内容 |
|---|---|
| `Skywalker/Application/Inc/app_chassis_link.h` | 8 字节帧、ID、定标、状态/统计结构、API |
| `Skywalker/Application/Src/app_chassis_link.c` | FDCAN3 收发、seq/DLC/版本/超时、统计 |
| `Skywalker/Application/Src/app_robot.c` | 云台板：`ManagerTaskInit()` 初始化 BMI088，`GimbalTaskLoop()` 算 yaw 指令，`ChassisTaskLoop()` 把摇杆旋到场地系并调 `ChassisLinkSendCommand()` / `ChassisLinkSendYawCommand()` |

平台接口：

```c
void ChassisLinkInit(void);
void ChassisLinkSendCommand(float vx, float vy, float wz,
                            bool enable, bool auto_spin);
void ChassisLinkSendYawCommand(float yaw_rate, bool enable);
void ChassisLinkSendFeedback(const float wheel_omega[4],
                             const uint8_t temperature[4],
                             bool link_online, uint8_t error_code);
void ChassisLinkSendYawFeedback(const ChassisYawFeedback *feedback,
                                bool command_online);
void ChassisLinkUpdate(void);
bool ChassisLinkIsOnline(void);
bool ChassisLinkFeedbackIsOnline(void);
bool ChassisLinkIsYawOnline(void);
bool ChassisLinkYawFeedbackIsOnline(void);
bool ChassisLinkGetCommand(ChassisCommand *out);
bool ChassisLinkGetFeedback(ChassisFeedback *out);
bool ChassisLinkGetYawCommand(ChassisYawCommand *out);
bool ChassisLinkGetYawFeedback(ChassisYawFeedback *out);
void ChassisLinkGetStats(ChassisLinkStats *out);
```

- `ChassisLinkSendCommand()`：云台板用，100 Hz；vx/vy 已是场地系。
- `ChassisLinkSendYawCommand()`：云台板用，100 Hz；`yaw_rate` 为 rad/s。
- `ChassisLinkSendFeedback()`：底盘板用，100 Hz，一次发 `0x110` + `0x111`。
- `ChassisLinkSendYawFeedback()`：底盘板用，100 Hz，发 `0x112`。
- `ChassisLinkUpdate()`：底盘板 10 ms 调；做两条指令的 100 ms 超时清零。
- `ChassisLinkGetCommand()` / `ChassisLinkGetFeedback()` /
  `ChassisLinkGetYawCommand()` / `ChassisLinkGetYawFeedback()`：带临界区拷贝，
  返回是否在线。
- `ChassisLinkGetStats()`：tx/rx、DLC/版本/未知 ID、seq gap/dup、超时、yaw 计数。

### 底盘板落地清单（另开工程会话时按此执行）

1. 把本工程的 `Skywalker/Application/Inc/app_chassis_link.h` 和
   `Skywalker/Application/Src/app_chassis_link.c` 整文件同步到底盘板工程
   （两边原本逐字节一致；同步后保持同一份协议实现）。
2. `app_robot.c` 的 `ChassisTaskLoop()` / `ChassisControl()`：
   - 读 `ChassisLinkGetYawCommand()`；
   - 仅当返回在线且 `yaw_cmd.enable` 时，把 `yaw.state.given_omega` 设为
     `clamp(yaw_cmd.yaw_rate, ±5 rad/s)`；否则设 0；
   - 保留现有 `ChassisYawKeepEnabled()` 和 `ChassisYawTransmit()`。
3. `ChassisStop()` 里显式 `g_chassis_app.yaw.state.given_omega = 0.0f;`。
4. `ManagerTaskLoop()` 100 Hz 调 `ChassisLinkSendYawFeedback()`，填入：
   - `angle = yaw.state.angle`、`omega = yaw.state.omega`；
   - `error_code = yaw.state.error_code`、`temperature = yaw.state.temperature_mos`；
   - `motor_feedback_online = yaw_last_rx_tick 在 500 ms 内`；
   - `chassis_imu_ready = g_chassis_app.imu_ready`；
   - `command_online = ChassisLinkIsYawOnline()`。
5. **不要改底盘平移的旋转逻辑**：`0x100` 的 vx/vy 仍是场地系，继续用底盘 IMU
   航向做场地系→车体系。云台板已经在发送前用云台 IMU 转过一次。
6. DM4310 驱动不需要改；台架确认电机侧 CAN ID=6、Master ID=0x11、PMAX/VMAX/TMAX
   与 `dev_dm_motor.h` 的 J4310 默认量程一致。如果 yaw 方向相反，只翻一处：
   云台板 `kStandardGimbalYawMotorSign` 或底盘板新增的 yaw 方向常数。
7. 台架先确认 `0xFC` 使能生效。达妙特殊命令（`0xFC/0xFD/0xFE/0xFB`）在部分
   固件/例程里发到电机基础 ID（本例 `0x06`），而现有 `ChassisYawKeepEnabled()`
   用的是 `DmMotorTxId()` = `0x206`。若电机一直不使能，把特殊命令的 ID 改成
   `yaw.state.id` 再试；速度控制帧仍用 `0x206`。

---

## 7. 与旧 UART 协议的差异

| 项 | 旧 UART | CAN v0 |
|---|---|---|
| 物理层 | UART7 921600 8N1，DMA+空闲中断 | FDCAN3 经典 CAN 1 Mbps |
| 指令 | 16 字节 `CB` + CRC16 | 8 字节 `0x100` + 8 字节 `0x101`，无应用 CRC |
| 反馈 | 20 字节 `CF` + CRC16 | 8 字节 `0x110` + 8 字节 `0x111` + 8 字节 `0x112` |
| 轮速定标 | int16 ×10000（±3.27 rad/s 饱和） | int16 ×100（±327.67 rad/s） |
| 校验 | 应用层 CRC16 | CAN 硬件 CRC15/ACK/错误帧 + DLC/版本/seq/超时 |
| 频率 | 100 Hz | 100 Hz |
| 超时 | 100 ms | 100 ms |
| yaw | 无 | `0x101` 角速度指令 / `0x112` 电机状态（本版新增） |

---

## 8. 测试建议（对应 subsystem-tests）

- **COM-06**：两块 H723 对联，CAN 分析仪确认 `0x100/0x101/0x110/0x111/0x112`
  收发、DLC=8、未知 ID 被丢弃；断线后恢复。
- **COM-07**：确认五个 ID 都是 100 Hz；60 s 内 `tx_command_count` /
  `rx_command_count`、`tx_yaw_command_count` / `rx_yaw_command_count` 匹配；
  总线负载仍远低于 100%。
- **ENV-02**：`ChassisLinkInit()` 在任务上下文调用；FDCAN3 只被链路初始化。
- **ENV-04**：`ChassisLinkRxCallback` 单次用时、`ChassisLinkUpdate()` 用时、栈余量。
- **COM-05（回归）**：UART7 不再用于链路；UART1/5/10 的原有功能不变。
- **超时**：拔掉链路，底盘板 100 ms 内 `ChassisLinkIsOnline()` 和
  `ChassisLinkIsYawOnline()` 为 false，指令清零、使能撤掉、yaw 目标归零；
  恢复后下一帧重新在线。
- **seq/坏帧**：注入重复 seq、跳变 seq、错误版本、DLC=7、未知 ID，确认计数增加且
  不污染控制值。
- **yaw 台架**：DM4310 空载，发 `0x101` 给 ±1 rad/s，确认方向、幅值、
  `0x112` 的 `angle/omega` 跟随；给 0 或超时后电机停在 0；DM 报错时
  `error_code` 非 0 且可清。
- **云台绝对航向**：G 板转云台 90°，推前进，底盘应向云台指向平移而不是底盘
  前方；反向时只翻 `kStandardGimbalYawWorldRotationSign`，不要同时改底盘板。
- **上电零点**：云台与底盘上电对齐时，直行应沿云台指向；不对齐时用
  `kStandardGimbalYawWorldOffsetRad` 补偿，或在链路里验证 `φ-ψ` 与实测关节角一致。

---

## 附录：旧 UART 协议（回退/历史）

`BOARD_LINK_USE_CAN = 0` 时仍可编译旧实现：

- UART7，921600 8N1，DMA + 空闲中断；喵板 PE8 TX / PE7 RX。
- 指令帧 16 字节：`head[2]='C','B'`、`seq`、`flags`、`vx/vy/wz` int16 ×10000、
  `reserved_0/1`、`crc16`（CRC-16/MCRF4XX）。
- 反馈帧 20 字节：`head[2]='C','F'`、`seq`、`link_online`、`wheel_omega[4]` int16 ×10000、
  `temperature[4]`、`error_code`、`reserved`、`crc16`。
- 旧 C 板（STM32F407）使用 USART1：PA9 TX / PB7 RX；该硬件已退役，仅作历史参考。
