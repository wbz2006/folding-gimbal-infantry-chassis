# 全向轮底盘移植说明

参考工程：`D:/Users/Download/basic_framework-master/infantry/infantry-chassis`。
目标工程：`folding-gimbal_infantry-chassis`，配套云台为 `folding-gimbal_infantry-gimbal`。

## 对比与取舍

| 模块 | 移植结果 |
| --- | --- |
| 底盘运动学 | 保留 X 型全向轮投影、轮序和方向，以及已有麦轮条件分支；未引入舵向电机、舵角零位、最短转向和余弦补偿 |
| 硬件参数 | 正方形轮心对角线 490 mm，轴距和轮距均为 346.4823 mm，轮半径 65 mm、减速比 15.7 |
| 轮速输出 | 轮面 mm/s 换算为转子 degree/s，四轮等比例限速；上限由电机转速、轮半径和减速比宏计算；全向轮旋转系数包含 COS45 投影 |
| 实测速度 | 移入全向轮实测轮速反解，处理电机反向，反馈 `real_vx/real_vy/real_wz`；设备反馈失效时清零 |
| 故障处理 | 移入 `App_Fault_s`、`AppFaultUpdate()` 和通用电机在线接口；通信失效当周期停机，不再等待第二层命令超时 |
| DJI/PID | 移入反馈长度/编码器校验、停机跳过 PID、停机与恢复时清除 PID 历史；四轮逐个初始化，速度环与电流环 Kp/Ki/Kd 在 `application/chassis/chassis.c` 中直接使用数值配置 |
| IMU | 移入 INS 任务内初始化、初始化期间降优先级、SPI 错误传播、读取和姿态有效性检查、10 ms 采样超时及故障回传 |
| UART/裁判系统 | 移入实际接收长度、半帧保存、粘包解析、完整长度和 CRC 校验、错误重同步；有效报文才喂狗 |
| 其他电机库 | 底盘工程移入参考达妙统一控制入口和对应模型枚举、HT/LK 首帧在线判定及 LK 的总线状态判断；当前四轮仍只注册 M3508 |
| 调度 | 底盘电机控制由 1 kHz 改为参考的 500 Hz；云台三台达妙的现有调度保持不变 |
| 板间通信 | 底盘 CAN2 与云台 CAN2 通信，两端同步反馈结构和 65 字节缓存上限 |
| 已相同部分 | HAL/CubeMX 配置、FDCAN 恢复、CAN 分包实现、超级电容驱动和 UI 绘图接口保留现有实现 |
| 云台本地应用 | 云台/发射统一使用 `App_Fault_s`，CMD 按应用分别停机和恢复；机构动作故障独立锁存，详见云台工程根目录 `MIGRATION_4_5_7_8_9.md` |

`vx/vy` 命令现在按参考工程使用 mm/s，输出换算成驱动使用的 degree/s。原工程直接把轮面解算值当电机角速度；移植后相同数值命令的实际车速会改变，并受轮速上限约束。功率限制、超级电容功率分配以及裁判热量/弹速数据填充仍是原有 TODO。

## 接线与协议

板间 CAN_H/CAN_L 接 **底盘 CAN2 ↔ 云台 CAN2**，CAN 位速率为 1 Mbps。底盘四个驱动电机接 CAN3，超级电容当前未初始化；云台三个达妙电机接 CAN3。

| 轮位 | M3508 ID | 反馈 ID | 方向 |
| --- | --- | --- | --- |
| 左前 LF | 2 | 0x202 | REVERSE |
| 右前 RF | 1 | 0x201 | REVERSE |
| 左后 LB | 3 | 0x203 | REVERSE |
| 右后 RB | 4 | 0x204 | REVERSE |

底盘发 `0x311`、收 `0x312`；云台发 `0x312`、收 `0x311`。数据类型在两份 `application/robot_def.h` 中同步。命令和反馈均使用 `sizeof()` 注册，缓存上限为 65 字节。

底盘命令支持 `CHASSIS_ROTATE` 固定自旋、`CHASSIS_NO_FOLLOW` 不跟随、`CHASSIS_FOLLOW_GIMBAL_YAW` 云台跟随和 `CHASSIS_FOLDED_ROTATE` 折叠态直控旋转；后者将收到的 `wz` 限制在 ±4500 degree/s 后乘以当前调参系数 10，最终仍受四轮等比例限速。`CHASSIS_ZERO_FORCE` 为停机状态。

**实际 ARM ABI 已核对：** 当前 GNU Tools for STM32 14.3.1 使用短枚举，命令为 **21 字节**，反馈为 **59 字节**。参考工程使用相同工具链时也是相同布局。参考文档标注的 24/65 字节对应 4 字节枚举，不能直接当作当前固件长度。更换编译器或枚举编译选项时，两端必须一起重新核对、编译和烧录。

| 底盘反馈字段 | 实际偏移 | 长度 |
| --- | --- | --- |
| chassis_imu_data | 0 | 40 |
| rest_heat | 40 | 1 |
| bullet_speed | 41 | 1 |
| enemy_color | 42 | 1 |
| fault.motor_offline_flags | 43 | 1 |
| fault.comm_fault_flags | 44 | 1 |
| fault.imu_fault_flags | 45 | 1 |
| fault.control_fault_flags | 46 | 1 |
| real_vx / real_vy / real_wz | 47 / 51 / 55 | 各 4 |

59 字节反馈加 4 字节协议开销共 63 字节，分 8 帧经典 CAN 发送，最后一帧 7 字节。命令含开销共 25 字节，分 4 帧，最后一帧 1 字节。旧版底盘反馈布局与本次固件不兼容，两板需配套更新。

## 故障含义

`fault.motor_offline_flags` 的位 0～3 依次表示 LF、RF、LB、RB，未使用位为 0。`fault.comm_fault_flags` 区分命令离线与命令内容无效；`fault.imu_fault_flags` 区分未采样/采样超时与数据无效；底盘未直接接遥控器，`control_fault_flags` 当前为 0。通信、电机或控制输入故障触发底盘零力矩；底盘 IMU 故障仅回传，不阻止轮速控制。云台 CMD 当前不使用底盘反馈放行运动，由底盘自行处理通信与轮电机故障。

底盘 INS 硬件初始化在中断开启后的任务中执行。初始化失败时保持故障，排除问题后需重启；运行中读取恢复后故障自动清除。上传 IMU 与轮速估计独立，当前没有用 IMU 融合估速。

调试看两板 `can_bus_status[1]` 的板间总线与对端在线状态，以及两端 CANComm 的收发计数。总线恢复后必须收到新完整包，才重新放行旧数据。

## 本次验证

- 两板均通过原 Makefile、STM32 ARM GCC 的编译链接，生成 ELF/HEX/BIN；使用独立的 `build/omni_port` 目录。
- 使用真实 ARM 头文件对参考底盘、目标底盘和目标云台编译静态断言，检查命令/反馈长度及全部线上字段偏移一致。
- 主机集成校验直接编译生产 `chassis.c`、DJI、CANComm、daemon、PID、数学库、CRC 和裁判解析，仅替换 CAN/UART 外设、时钟、INS 数据入口和 UI 初始化。
- 已验证前进、横移、坐标旋转、比例限速、跟随/自旋/零力矩、实测速度反解、首次反馈、断线/总线故障、IMU 故障输入与恢复、无效命令、PID 清历史、无效 DJI 反馈、发送失败中止和 CRC 拒收，以及裁判拆包/粘包、错误长度、重同步与半帧超时。

本次临时校验脚本、桩和结果在底盘 `build/omni_port/host`，可运行 `python build/omni_port/host/run.py`；其断言直接调用生产代码，未复制业务算法。ARM ABI 断言在 `build/omni_port/protocol_abi.c`。固件目录下保留验证日志。

本轮两板实机联调已完成。主机校验中的 INS 状态是外设桩，后续硬件变更仍需实测 BMI088 初始化、SPI 读写、姿态精度、电机方向和负载下 CAN 恢复。
