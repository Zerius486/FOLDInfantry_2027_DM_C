# Yaw 直接手动控制：当前版本

日期：2026-12-15。**当前代码是 CAN v3 直接关节速度控制，取代此前 v2 世界航向外环和 IMU 就绪门槛。两板必须一起更新。**

## 实际行为

1. C 板上电在 IMU 初始化之前，先向 0x203 发零速，再发 `FF FF FF FF FF FF FF FC`；失能时每 100 ms 重试，已使能不重复。
2. G 板在 100 Hz 发送任务直接读取 Yaw 摇杆 ch0，经原死区/方向/速度量程换算后发送。Pitch 状态为 Unfolded 时可发送操作速度；Idle、折叠、折叠前回正、展开过渡一律发送零速。鼠标增量沿用并按发送周期换算为速度，不积累旧航向目标。
3. 不再读取 G/C IMU 就绪决定 Yaw，不等待 0x112、命令在线回执或使能握手。删除 G 的 yaw_command_valid、yaw_command_tick 和原航向外环状态 g_yaw_control。
4. C 的 ChassisYawCommand 不再含 enable；ChassisLinkSendYawCommand 只有一个速度参数。C 直接按收到的关节速度处理，不减底盘转速、不查 IMU，不另设 Yaw 许可。
5. C 活动任务删除 Bmi088YawInit/Update 和 g_imu_yaw：没有等待静止、极差/均值判稳、窗口重试。C 的 BMI088 仅直接读取和加热，为底盘平移坐标提供角度；读错不阻止 Yaw。G 的 IMU 仍供平移估计使用，但与直接手动 Yaw 无关。
6. 保留原通信/遥控丢失停车、真实电机故障/反馈超时停车，以及原物理速度/加速度上限；它们不是新增的启动或标定评估。明确零速命令立即归零，不减底盘速度，不缓慢走停车斜坡。

G 速度上限仍为 ±3 rad/s；C 电机安装符号仍为 -1，物理上限仍为 ±5 rad/s，非零速度斜率仍为 40 rad/s²。未改电机 Flash、PID、ID、模式，未改 Pitch 轨迹或四轮 PID。

**这是一版直接速度控制，不包含世界航向保持、位置外环或底盘自转抵消。** 回中给关节零速；机械上能否消除全部摆动仍需实测，不用离线模型替代实车结论。

## 协议差异

- 0x101 仍为 8 字节：byte0=seq，byte1=0x30，byte2..3=小端 int16 关节 rad/s×1000，byte4..7=0。
- **没有 Yaw enable/运动许可位**。零速就是零速，无需另一布尔值解释。
- 所有带版本的帧版本为 3；0x100、0x111、0x112 的既有字段布局保留，0x112 的在线/IMU状态只作遥测或平移参考，不控制 Yaw。
- 0x100 的全车遥控/驾驶停车条件仍保留；这不是私有 Yaw 许可。遥控离线时 G 发零速/停车，C 任一所需指令流超时后停车。
- v2 的世界速度和 v3 的关节速度不兼容，禁止只更新其中一板。版本更新只防混用，不新增握手步骤。
- 总线不变：G 链路 FDCAN1，C 链路 FDCAN2，C Yaw 电机 FDCAN1；速度模式发送 ID0x203，反馈0x13。

## 烧录与操作

两板均已构建 Debug/Release。建议本轮使用各自 Debug ELF；不得交叉烧录。

- G：本板工程 build/Debug/h7_framework.elf；另提供 build/Debug/yaw_direct_v3_G.bin。
- C：本板工程 build/Debug/h7_framework.elf；另提供 build/Debug/yaw_direct_v3_C.bin。
- 使用 bin 时 Flash 起始地址均为 **0x08000000**。ELF 自带地址信息。
- 按原 Pitch 操作完成展开：SW1 先下位解锁，再中位展开；完成后再操作 Yaw 摇杆。不要用上位测试，上位还会触发发射相关功能。
- 用户此前已确认上电使能成功；本次助手没有烧录、复位、写目标变量或驱动电机。新版本实车运动尚待用户验证。

## 验证

最终 15/15 CTest 通过，两板 Debug/Release 四构建成功，日志无编译器 warning/error 匹配；两仓 git diff --check 通过。修改了真实函数测试而非复制控制逻辑：

- G：真实手动函数没有 IMU/反馈对象可读，正负摇杆直接输出，五种非展开状态为零，鼠标输入和原 IRQ 屏蔽保持。
- G 真实发送任务：双方 IMU/返回遥测的 8 种组合均不吞 Yaw；折叠、遥控停车输出零，平移变换一致性仍受测。
- C：真实任务 + 真实达妙打包，验证上电零速后0xFC、无 IMU/异常估计 dt 也可响应摇杆、正反转、零速立即停止、通信/真实故障停车和原速度边界。
- C 真实 IMU 包装：明显运动输入也直接读取，不等待窗口，不提交新零偏；读错暂停加热，下一次成功读取立即恢复。
- 两板真实解析器：v3 速度帧没有许可位，拒收旧 v2，序号/超时/保留字节处理正确。旧900组算法模型仍作为未挂载算法的库回归保留，不作为当前直接控制具有航向保持的证明。

构建日志为各工程 build/yaw-direct-v3-debug.log、build/yaw-direct-v3-release.log；主机结果为 G build/yaw-host/Testing/Temporary/LastTest.log。

最终 SHA-256：

```text
G Debug ELF   f69462cf6b31c04a380c736eaf5c3e6eeefe88926a75b099e484adb7df8229b0
G Release ELF 52c407af9239bc628dec341b08e9ac5c164e0519781562820e6bcad338cba19b
C Debug ELF   6ae0ad2252ebbea89ef4a94e583010848d29a862351f05745dce29c354153c11
C Release ELF 4fee2f975ed11c5461c1ebe4b6889ec63850e51b04ac8f222d241f93ac4612bc
G Debug BIN   3272aba2e9ccc16529f498eea099e8ed63fb5f9057ddea824759efaccb92ad26
C Debug BIN   c527fe7b36b973548bf7b1d2a407719cc16fbd0123a4579528686ab97364de22
```

本次未提交、推送、重置或重新暂存已有用户修改。此前关于“当前仍v2/写入被拦截/未完成删除”的记录仅属历史，本文件描述实际已落盘且已构建的版本。
