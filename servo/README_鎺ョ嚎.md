# SG90 → RDK X5 40pin 接线与使用（M1 舵机演示）

## 接线（每只 SG90 三根线）

| SG90 线 | 接 40pin | 说明 |
|---|---|---|
| 红（V+） | **PIN 2 / 4**（5V） | 40pin 5V 额定 **1A 上限**（电源树 revG） |
| 棕/黑（GND） | **PIN 6 / 9 / 14**（GND） | 与板共地 |
| 橙（信号） | **PIN 33**（SG90 #1）/ **PIN 32**（SG90 #2） | 3.3V 电平，SG90 可直接识别 |

- 33/32 属 **PWM3 组**，镜像默认启用，插上就能用。
- 其余引脚（29/31/37/24/28/27 = PWM0/1/2 组）默认未启用：板上跑
  `sudo srpi-config` → **3 Interface Options → I3 Peripheral bus config** →
  对应 PWM 组切 okay → **重启生效**。启用后在 `servo_map.yaml` 加通道。
- 信号线长度>30cm 或抖动明显时，靠近舵机加 470Ω 串联 + 信号-GND 100nF。

## 电流预算（防掉电）

| 状态 | 单只 SG90 | 40pin 5V 1A 预算 |
|---|---|---|
| 静止 | ~10mA | 无压力 |
| 正常转动 | 100–250mA | **≤2 只同时动** |
| 堵转 | 650mA–1A | 1 只堵转就顶格 → **限速+软限位是唯一闸** |

→ 超过 2 只、或换成大舵机：**外部 5V 独立供电**（共地！信号仍接 40pin）。
demo/标定阶段务必扶着舵机臂，避免堵转。

## 使用

```bash
cd /home/sunrise/servo
python3 servo_demo.py list                   # 查通道
python3 servo_demo.py --dry-run center       # 无舵机空跑（打印脉宽）
python3 servo_demo.py jog demo_a --deg 90    # 单路到 90°
python3 servo_demo.py sweep demo_a --loops 2 # 扫掠标定行程
```

## 与正式版（众灵 24 路板）的关系

- 本套代码即 `servo_driver` 抽象层：上层只调 `set_angle/set_pulse_us`，
  通道查 `servo_map.yaml`（zl_serial 段已把 11 路正式通道规划好）。
- 众灵 ZL-IS1 协议帧从官方资料提取（docs/05）后补 `ZlSerialBackend._build_frame()`
  → `servo_map.yaml` 改 `backend: zl_serial` → 上层零改动。
- SG90 只是**管线演示**件：塑料齿、中位易漂、扭矩 1.8kg·cm，正式表情机构仍用
  S55/SDS2451/OCS-351BL（docs/07）。
