# MSPM0G3507 二维云台工程

本目录是独立的MSPM0G3507 FreeRTOS工程，参考`nuedc_control_car_freertos_template`的分层和CMake构建方式编写，没有修改模板仓库。工程只为X42S驱控一体步进电机模块产生`STEP/DIR`信号，不包含绕组、电流或功率驱动代码，也不读取X42S内部编码器。

## 数据链路

```text
K230视觉外环
  └─ UART 460800 8N1，24字节二进制帧
       └─ MSPM0G3507协议解析和5 ms速度规划
            └─ 20 kHz双轴脉冲调度器
                 ├─ X STEP/DIR -> X42S -> X轴电机
                 └─ Y STEP/DIR -> X42S -> Y轴电机
```

K230发送`-1000～1000`的归一化双轴速度。G3507把它映射到最大`4000 pulse/s`，按`12000 pulse/s²`限制速度变化，再通过相位累加器产生两轴独立脉冲。脉冲高电平宽度为50 us，最大频率4 kHz；每次改变DIR后至少等待一个50 us调度周期才允许输出下一脉冲。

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
X STEP       -> MSPM0 PBxx
X DIR        -> MSPM0 PBxx
Y STEP       -> MSPM0 PAxx
Y DIR        -> MSPM0 PAxx
```

默认`GIMBAL_BOARD_PINS_CONFIGURED=0`，固件可以编译，但不会启动STEP定时器或驱动任何GPIO。确定引脚后需要：

1. 把`board_config.h`中的端口、位号和IOMUX占位符换成真实DriverLib宏；
2. 把`GIMBAL_BOARD_PINS_CONFIGURED`改为`1`；
3. 确认选定的PAxx支持`UART1_RX`复用；
4. K230、G3507与两个X42S的信号地必须共地；
5. X42S使用独立10～29 V电机电源，不得由G3507的3.3 V或5 V供电。

如果机械方向相反，只调整`config/gimbal_config.h`中的`GIMBAL_X_DIRECTION_SIGN`或`GIMBAL_Y_DIRECTION_SIGN`，不要同时在K230和G3507两侧反向。

## 串口协议和安全行为

协议与仓库根目录K230代码完全一致：帧头`AA 55`、版本1、类型1、固定24字节、小端序，末尾为覆盖前22字节的CRC-16/CCITT-FALSE。字段表见根目录`README.md`。

G3507端安全处理：

- CRC、版本或类型错误的帧不会进入控制器；
- `target_valid=0`立即停止两个轴；
- 150 ms没有收到有效帧立即停止两个轴；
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

主机测试覆盖K230已知数据帧解码、CRC拒绝、速度映射、限幅、加速度限制和紧急停止。

## 首次联调顺序

1. 暂不连接X42S，把真实引脚填入并编译烧录；
2. 用逻辑分析仪确认UART为460800 8N1，STEP空闲为低；
3. 给K230固定目标，确认X/Y方向和4 kHz最大频率；
4. 连接单轴X42S，低速确认方向后再连接另一轴；
5. 云台机械居中后重新上电，验证±400脉冲软限位；
6. 最后调整K230侧`YAW_KP/PITCH_KP`和两侧方向符号。
