# 2025 E 小车无线调参面板

这套工具用于 `g3507-car` 分支的小车底盘调参。浏览器只连接笔记本上的 Python 服务，笔记本通过 Wi-Fi 连接车上的 ESP8266，ESP8266 再把 TCP 数据原样转发到小车 G3507 的 UART2。

```text
浏览器 -> 笔记本:8766 -> Wi-Fi/TCP:3333 -> ESP8266 -> UART2 -> 小车 G3507
```

它调整的是左右轮速度 PID、七路循迹 PD、直线/过弯速度、角点控制和丢线恢复参数，不包含云台 PID。

## 接线

| ESP8266 | 小车 MSPM0G3507 | 说明 |
|---|---|---|
| GPIO5 / D1 | PA22 / UART2_RX | ESP8266 发送到小车 |
| GPIO4 / D2 | PA21 / UART2_TX | 小车发送到 ESP8266 |
| GND | GND | 必须共地 |

两端串口均为 `115200 8N1`、无流控。ESP8266 使用 3.3 V 逻辑电平，不能向 G3507 IO 输入 5 V。UART0 仍用于调试，UART1/PB4 仍用于小车向云台发送转角帧。

## ESP8266 固件

固件位于 `tools/esp8266_car_bridge`，只连接现有 Wi-Fi，不创建热点。首次使用：

```bash
cd tools/esp8266_car_bridge
cp include/wifi_secrets.example.h include/wifi_secrets.h
```

填写 Wi-Fi 名称和密码后构建：

```bash
pio run
```

确认串口设备后才能执行 `pio run -t upload`。仓库忽略真实的 `wifi_secrets.h`，不会把密码推送到 GitHub。ESP8266 成功联网后可通过 `car-tune.local:3333` 访问；如果笔记本系统不支持 mDNS，可把面板启动参数换成串口日志里打印的 IP。

## 启动面板

无需安装第三方 Python 包：

```bash
python3 tools/car_tuner/server.py
```

浏览器打开 `http://127.0.0.1:8766`。若需指定 ESP8266 IP：

```bash
python3 tools/car_tuner/server.py --endpoint 192.168.0.123:3333
```

面板显示左右轮目标与实测速度、巡线偏差、转向量、航向进度、里程和圈数。参数修改会按顺序发送，每一项必须收到 G3507 的 ACK 后才继续。JSON 导入只载入草稿，仍需点击“应用修改”。“立即停车”是调试安全入口，但实车调试仍应保留物理断电手段。

## 参数分组

| 分组 | 参数 |
|---|---|
| 轮速 PID | `speed_kp`、`speed_ki`、`speed_kd` |
| 直线与循迹 | `line_kp`、`line_kd`、直线速度、最低过弯速度、转向限幅、偏差/宽线降速 |
| 角点控制 | 角点速度、转向量、退出偏差、最短保持、居中稳定和最长保持时间 |
| 搜索与安全 | 丢线搜索速度/转向、丢线停车时间、轮速目标上限 |

所有参数先从低速、小增益开始。调速度环时架空车轮；调循迹时先固定速度环；最后再提高直线速度并调整角点。单次修改尽量只改一个参数，以便从曲线判断影响。

## 数据是否掉电保存

当前版本只做运行时调参：参数在 G3507 RAM 中生效，小车停止后再次启动任务仍会保留，但 G3507 断电或复位后恢复编译时默认值。这样可以避免尚未验证的参数被永久写入并导致上电失控。确认最终参数后，应把数值写回配置头文件、重新构建并烧录。

## 测试

```bash
python3 -m unittest discover -s tools/car_tuner/tests -v
./competition_solution/test.sh
./scripts/build.sh
cd tools/esp8266_car_bridge && pio run
```
