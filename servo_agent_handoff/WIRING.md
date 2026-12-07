# 接线与供电

![24 路板串口接线图](assets/serial_wiring.jpg)

> 图片是官方示例：Arduino 的 TX 接控制板 RX，Arduino 的 RX 接控制板 TX。X5 同理。

## 1. 方案 A：X5 40PIN UART 直连（推荐当前方案）

X5 的 UART1 默认使能，物理管脚 **8/10**，IO 电平 **3.3V**，设备节点 `/dev/ttyS1`。

```text
24 路板 4pin              RDK X5 40PIN
5V（输出）      × 不接
TX        ───────────→   PIN 10  UART1_RX
RX        ←───────────   PIN 8   UART1_TX
GND       ────────────   GND
```

要点：

- 必须 **TX/RX 交叉**，不能同向对接；
- 必须共地；
- 24 路板 4pin 的 5V 是输出，**不要接 X5**；
- X5 40PIN 最大耐压约 3.46V；
- 如果 24 路板 TX 空闲电压是 5V，必须加电平转换，不能直连 X5 RX；
- 使用 `/dev/ttyS1`，不要用 `/dev/ttyS0`（调试 console）。

官方参考：

- X5 UART 案例：<https://developer.d-robotics.cc/x5_cases_doc/getting_started/uart>
- 40PIN 管脚定义：<https://developer.d-robotics.cc/rdk_x_doc/Basic_Application/01_40pin_user_sample/40pin_define>

## 2. 方案 B：USB 转串口（CH340 / CP2102）

```text
X5 USB-A
  → USB-TTL 模块
  → 24 路板 4pin

USB-TTL TX  → 24路板 RX
USB-TTL RX  → 24路板 TX
USB-TTL GND → 24路板 GND
USB-TTL VCC/5V → 不接
```

要点：

- 端口通常是 `/dev/ttyUSB0` 或 `/dev/ttyUSB1`；
- 不要接模块的 VCC/5V；
- 使用前确认：

  ```bash
  lsusb | grep -i 1a86
  ls -l /dev/ttyUSB*
  ```

## 3. 24 路板 4pin 的顺序

常见丝印/线序为：

```text
5V  TX  RX  GND
```

但**以你板子上的丝印为准**。不要只看杜邦线颜色。

如果 4pin 没有丝印，用万用表确认：

- 5V 与 GND 之间有 5V；
- TX 空闲时通常为高电平；
- 不确定时先不要接 X5。

## 4. 供电

### SG90

- 只能 **5V**；
- 不能直接使用 8.4V；
- 不能从 X5 的 40PIN 或 USB 取舵机动力。

### 24 路板

- 板子输入范围 5~8.4V（不同资料有 5~12V 口径，以实际板子为准）；
- **舵机通道输出等于板子输入电压**；
- 如果板子用 8.4V，SG90 必须单独 5V BEC，不能直接插板；
- 多舵机同时动作要核算电流，避免掉压/重启。

## 5. 上电前检查

1. 5V 线没有接；
2. TX/RX 是交叉的；
3. GND 共地；
4. 舵机信号线在 `S`，电源线在 `V+`/`GND`；
5. 机构没有干涉；
6. 第一次只发中位 `1500`，不要发全行程。

## 6. 常见错误

| 错误 | 后果 |
|---|---|
| TX 接 TX、RX 接 RX | 完全不通 |
| 不共地 | 能上电但通信不稳定/不通 |
| 24 路板 5V 接 X5 5V | 双电源冲突，可能掉电/损坏 |
| SG90 接 8.4V | 舵机烧毁/发热 |
| 用 `/dev/ttyS0` | 和调试 console 冲突 |
| 24 路板 TX 是 5V 直连 X5 RX | 可能损坏 X5 引脚 |

## 7. 板卡参考图

![24 路板布局](assets/board_layout.png)

![24 路板参数](assets/board_spec.png)
