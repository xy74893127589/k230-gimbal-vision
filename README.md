# 2025 E 题 MSPM0G3507 云台控制工程

本分支是独立的云台下位机工程。它接收 K230 视觉指令和小车 G3507 的转角状态，读取安装在水平旋转台上的 MPU6050，并向两台驱控一体步进电机输出 `STEP/DIR`。

## 数据链路

```text
K230 -- UART1 460800 --> 云台 G3507
小车 G3507 -- UART0 115200 --> 云台 G3507
MPU6050 -- I2C0 400 kHz --> 云台 G3507
云台 G3507 -- STEP/DIR --> X/Y 两轴驱控一体步进电机
```

K230 帧头为 `AA 55`，固定 24 字节；小车转角帧头为 `AA 5A`，固定 15 字节。两种协议都使用小端序和 CRC-16/CCITT-FALSE。详细字段、控制关系、软限位和联调步骤见 [README.zh-CN.md](README.zh-CN.md)。

## 当前参数

- 两轴每圈 3200 脉冲，90 度 800 脉冲。
- 两轴软件范围均为中心位置正负 400 脉冲。
- 最大速度 4000 pulse/s，加速度限制 12000 pulse/s^2。
- MPU6050 仅在小车报告转角时积分，直行时清零。
- K230 超时、车端超时、任务超时和软限位均有停机保护。

## 引脚

实际引脚尚未确定，统一填写在 `config/board_config.h`，目前使用 `PAxx/PBxx` 占位。确定接线后再将 `GIMBAL_BOARD_PINS_CONFIGURED` 改为 `1`。K230、小车 G3507、云台 G3507 和电机控制信号必须共地。

## 构建与测试

```bash
./tests/run_tests.sh
./scripts/build.sh
```

生成的固件位于 `build-fw/`。工程依赖 TI MSPM0 SDK、CMake、Ninja 和 `arm-none-eabi-gcc`。

## 相关分支

- `k230-vision`：K230 视觉识别和视觉外环。
- `g3507-car`：小车巡线、计圈和转角状态发送。
