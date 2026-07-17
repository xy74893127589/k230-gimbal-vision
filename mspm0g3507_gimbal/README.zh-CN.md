# MSPM0G3507 二维云台工程

本目录是独立的MSPM0G3507 FreeRTOS工程，参考`nuedc_control_car_freertos_template`的分层和CMake构建方式编写，没有修改模板仓库。工程只为X42S驱控一体步进电机模块产生`STEP/DIR`信号，不包含绕组、电流或功率驱动代码，也不读取X42S内部编码器。

## 数据链路

```text
K230视觉外环
  └─ UART 460800 8N1，24字节二进制帧
车体G3507转角状态
  └─ UART 115200 8N1，15字节二进制帧
旋转台MPU6050
  └─ I2C0 400 kHz，200 Hz Z轴角速度
       └─ 云台G3507融合控制和5 ms速度规划
            └─ 20 kHz双轴脉冲调度器 -> X/Y X42S
```

K230发送`-1000～1000`的归一化双轴速度。G3507把它映射到最大`4000 pulse/s`，按`12000 pulse/s²`限制速度变化，再通过相位累加器产生两轴独立脉冲。脉冲高电平宽度为50 us，最大频率4 kHz；每次改变DIR后至少等待一个50 us调度周期才允许输出下一脉冲。

MPU6050安装在水平旋转台上，Z轴垂直向上。上电后云台必须保持静止约2秒，程序采集400个样本校准Z轴零偏。MPU配置为±500°/s、200 Hz采样、约44 Hz DLPF。仅当车体串口报告正在转角时才累计平台角度；退出转角后积分立即清零，不把长期漂移带入直线阶段。

水平轴融合关系为：

```text
最终速度 = K230视觉速度
         - 车体预计角速度 × 8.8889 pulse/deg
         - 旋转台角速度反馈
         - 本次转角的平台积分角误差修正
```

## 已采用的正式校准参数

参数来自`Motor`仓库2026-07-16的最新正式验证记录，而不是旧源码中的802脉冲历史值：

| 参数 | X轴 | Y轴 |
|---|---:|---:|
| 每圈脉冲 | 3200 | 3200 |
| 90°脉冲 | 800 | 800 |
| 中心到±45° | 400 | 400 |
| 反向补偿 | 0 | 0 |

程序上电位置记为两轴`0`，并以`-400～+400`作为软限位。因此每次上电前必须先把机械云台放在允许行程中心。当前没有限位开关或自动回零，若上电位置不是机械中心，软件坐标和真实角度会不一致。

## 引脚配置

所有待定引脚集中在`config/board_config.h`，当前按要求保留占位符：

```text
K230 UART TX -> MSPM0 PAxx
车体 UART TX -> MSPM0 PBxx
MPU6050 SCL  -> MSPM0 PAxx
MPU6050 SDA  -> MSPM0 PAxx
X STEP       -> MSPM0 PBxx
X DIR        -> MSPM0 PBxx
Y STEP       -> MSPM0 PAxx
Y DIR        -> MSPM0 PAxx
```

默认`GIMBAL_BOARD_PINS_CONFIGURED=0`，固件可以编译，但不会启动STEP定时器或驱动任何GPIO。确定引脚后需要：

1. 把`board_config.h`中的端口、位号和IOMUX占位符换成真实DriverLib宏；
2. 把`GIMBAL_BOARD_PINS_CONFIGURED`改为`1`；
3. 确认K230输入引脚支持`UART1_RX`、车体输入引脚支持`UART0_RX`，MPU引脚支持`I2C0`复用；
4. K230、车体G3507、云台G3507与两个X42S的信号地必须共地；
5. X42S使用独立10～29 V电机电源，不得由G3507的3.3 V或5 V供电。

MPU6050使用3.3 V供电，`AD0`接GND以选择地址`0x68`。如果模块没有自带I2C上拉电阻，需要在SDA和SCL各接一个约4.7 kΩ电阻到3.3 V。车体G3507只需连接`UART_TX -> 云台UART_RX`和公共GND，不需要连接反向RX；建议TX串联1～4.7 kΩ电阻。

如果机械方向相反，只调整`config/gimbal_config.h`中的`GIMBAL_X_DIRECTION_SIGN`或`GIMBAL_Y_DIRECTION_SIGN`，不要同时在K230和G3507两侧反向。

## 串口协议

协议与仓库根目录K230代码完全一致：帧头`AA 55`、版本1、类型1、固定24字节、小端序，末尾为覆盖前22字节的CRC-16/CCITT-FALSE。字段表见根目录`README.md`。

车体G3507每10～20 ms发送一帧转角状态。公共打包函数为`CarTurnProtocol_BuildPacket()`，车体工程可以复用`protocol/car_turn_protocol.c/.h`和`k230_protocol.c`中的CRC函数。

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8[2]` | 帧头 | `AA 5A` |
| 2 | `uint8` | 版本 | 1 |
| 3 | `uint8` | 类型 | 1，转角状态 |
| 4 | `uint8` | 序号 | 0～255循环 |
| 5 | `uint8` | 标志 | bit0为正在转角 |
| 6 | `int8` | 方向 | -1或+1，具体正方向需联调 |
| 7 | `int16` | 预计角速度 | 单位0.1°/s，建议直接发送带符号值 |
| 9 | `uint16` | 目标转角 | 单位0.1°，直角为900 |
| 11 | `uint16` | 已转时间 | 单位ms |
| 13 | `uint16` | CRC | CRC-16/CCITT-FALSE，覆盖前13字节 |

如果预计角速度字段为0，程序根据方向字段采用默认90°/s。角速度字段非0时以其符号为准。

## 安全行为

G3507端安全处理：

- CRC、版本或类型错误的帧不会进入控制器；
- 直行时`target_valid=0`或150 ms没有K230有效帧立即停止两个轴；
- 转角期间视觉丢失后允许MPU和车体前馈最多接管800 ms，随后停止；
- 车体串口100 ms没有新帧即退出转角辅助；
- 云台任务超过25 ms未给脉冲层续期时，定时中断独立清零双轴脉冲；
- 任务栈溢出、断言或调度器异常时立即清零脉冲；
- 软件位置到达±400脉冲后禁止继续向外运动，但允许反向退出限位。

## 构建与测试

依赖TI MSPM0 SDK 2.10.00.04或兼容版本、`arm-none-eabi-gcc`、CMake和Ninja。

```bash
cd mspm0g3507_gimbal
./tests/run_tests.sh
./scripts/build.sh
```

固件输出：

```text
build-fw/mspm0g3507_gimbal.out
build-fw/mspm0g3507_gimbal.hex
build-fw/mspm0g3507_gimbal.bin
```

主机测试覆盖两路协议和CRC、MPU6050初始化/零偏/换算、车体前馈、角速度反馈、仅转角积分、速度融合、限幅、加速度限制和紧急停止。

## 首次联调顺序

1. 暂不连接X42S，把真实引脚填入并编译烧录；
2. 水平旋转台保持静止完成MPU6050约2秒零偏校准；
3. 用逻辑分析仪确认K230 UART为460800、车体UART为115200且STEP空闲为低；
4. 不接电机，手动转动平台并观察Z轴角速度方向；
5. 给车体串口发送固定+90°/s转角帧，确认水平轴产生约-800 pulse/s；
6. 给K230固定目标，确认X/Y方向和4 kHz最大频率；
7. 连接单轴X42S，低速确认方向后再连接另一轴；
8. 云台机械居中后重新上电，验证±400脉冲软限位；
9. 最后调整视觉增益、`GIMBAL_GYRO_RATE_KP`、`GIMBAL_GYRO_ANGLE_KP_HZ_PER_DEG`以及`GIMBAL_MPU_Z_SIGN`、`GIMBAL_CAR_YAW_SIGN`、`GIMBAL_YAW_ASSIST_OUTPUT_SIGN`方向符号。
