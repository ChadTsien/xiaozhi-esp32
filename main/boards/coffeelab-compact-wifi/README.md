# CoffeeLab Compact Wi-Fi

基于 `bread-compact-wifi` 的 ESP32-S3 板型，沿用 16 MB Flash、`partitions/v2/16m.csv`、Wi-Fi、音频、按键和 OLED 配置。示例灯使用 GPIO2。`coffeelab-compact-wifi` 是独立的 OTA 板型标识。

## 电机驱动器接口

| GPIO | 驱动器线 | 接线 |
| --- | --- | --- |
| GPIO8 | 绿线，反转 | 经外部 N 沟道 MOSFET 下拉绿线。栅极由 GPIO8 控制并加下拉，源极接 GND，漏极接绿线。GPIO8 低电平时释放绿线（正转），高电平时把绿线拉到 GND（反转）。 |
| GPIO9 | 蓝线，FG | 接经确认的 3.3 V 转速脉冲。开漏 FG 需要外部上拉到 3.3 V，5 V 推挽 FG 需要降电平。PCNT 计数上升沿。 |
| GPIO10 | 黑线，调速 | 输出 20 kHz、10 位分辨率的 3.3 V PWM，上电初始化为 0% 占空比。按黑线的 0–5 V 模拟量标注，外接低通滤波和缓冲放大。若驱动器支持数字 PWM，按其规格核对电平与频率。 |

非隔离接法中，开发板 GND 与驱动器黄线共地。驱动器红线标为 5 V 电源输出，接线前核对其电流规格。GPIO 输入须保持在 3.3 V 逻辑范围内。调速转换电路应在 GPIO10 尚未初始化时也将黑线保持在停机电平。

## MCP 工具

- `self.motor.set_pwm` 接收整数 `percent`（0–100），设置 PWM 占空比。
- `self.motor.set_reverse` 接收布尔值 `reverse`。先把 PWM 设为 0%，等电机完全停止，再发出方向指令。固件检查 PWM 是否为 0%。
- `self.motor.get_fg_pulse_count` 返回开机以来累计的 FG 上升沿数。已知每转脉冲数时，可用两次读数计算 `RPM = 60 × 脉冲数差 / (采样间隔秒数 × 每转脉冲数)`。

## 构建

在 ESP-IDF 环境中执行对应 OLED 尺寸的命令。

```sh
python3 scripts/build.py coffeelab-compact-wifi --name coffeelab-compact-wifi --zip
python3 scripts/build.py coffeelab-compact-wifi --name coffeelab-compact-wifi-128x64 --zip
```

每个 ZIP 包包含从 `0x0` 地址烧录的合并固件。接入电机前，实测复位期间和初始化后的调速输入电压，并在低速下验证启停、正反转和 FG 读数。
