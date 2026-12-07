# ZL-IS2 24 路舵机控制交付包

适用对象：**RDK X5 + 众灵 ZL-IS2 24 路舵机控制器 + PWM 舵机（如 SG90）**。

本包已在 X5 上实测：**S0 通道可以通过 `/dev/ttyS1` 正常动作**。  
队友拿到后，优先阅读 `AGENTS.md`，再按本文档接线和测试。

---

## 1. 先理解链路

```text
X5 40PIN UART1
  → 24 路板用户串口 4pin
  → 24 路板产生 PWM
  → 舵机
```

X5 不直接产生舵机 PWM，只通过串口发送 ASCII 指令：

```text
#000P1500T1000!
```

- `000`：S0 通道
- `1500`：PWM，1500 为中位
- `1000`：1000ms 内转到目标位置

---

## 2. 最快跑通

在 X5 上执行：

```bash
cd servo_agent_handoff

# 1. 确认串口存在
ls -l /dev/ttyS1

# 2. 自检，不发动作
python3 verify.py --port /dev/ttyS1

# 3. 自检并发送 S0 回中
python3 verify.py --port /dev/ttyS1 --send-center
```

正常应看到：

```text
[OK] /dev/ttyS1
[OK] pyserial 3.5
[OK] serial open 115200 8N1
sent center: #000P1500T1000!
```

如果提示权限不足：

```bash
sudo usermod -aG dialout $USER
```

重新登录后再试，或者直接用 `sudo` 运行。

---

## 2.1 没有 python3 / 没有 pyserial 怎么办

本包**不包含 python3 解释器和 pyserial**，`requirements.txt` 只是声明依赖：

```bash
pip3 install -r requirements.txt
```

X5 出厂镜像自带 `python3` + `pyserial 3.5`，实测可直接跑，不需要联网安装。

如果目标机器确实没有 python3 或装不了 pyserial，用零依赖脚本：

```bash
sudo sh examples/raw_send.sh 1500
sudo sh examples/raw_send.sh 1600
sudo sh examples/raw_send.sh 1400 000 800
```

它只用 `sh` + `stty` + `printf` 直写 `/dev/ttyS1`，不依赖任何 Python 包。

**注意：** 不需要 `python3` 的前提是「机器上已经有 `/dev/ttyS1` 这个串口」。
如果队友是把包拷到 Windows / 自己笔记本，那边没有 `/dev/ttyS1`，什么脚本都发不出去 ——
串口在 X5 上，必须在 X5 上跑，或者 SSH 到 X5 上跑。

---

## 3. 常用控制命令

所有命令都在 X5 上执行：

```bash
# S0 回中位
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000

# S0 向一侧小幅度动
python3 servo_driver.py --port /dev/ttyS1 move 0 1600 800

# S0 反方向小幅度动
python3 servo_driver.py --port /dev/ttyS1 move 0 1400 800

# S0 回中
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 800

# 急停（全部通道）
python3 servo_driver.py --port /dev/ttyS1 stop
```

多路同步：

```bash
python3 servo_driver.py --port /dev/ttyS1 \
  multi 0:1500:1000 1:1600:1000
```

> `multi` 的格式是 `通道:PWM:时间`，可以写多个。  
> 当前只有 S0 接舵机时，不要同时给未接舵机的通道发大动作。

约 30°：

```bash
python3 servo_driver.py --port /dev/ttyS1 move 0 1833 800
```

注意：`1833` 是理论值，实际可能已经接近机械限位。  
**先用 1600 验证，再考虑 1833。**

---

## 4. 端口选择

| 接线方式 | 端口 |
|---|---|
| X5 40PIN UART1，物理脚 8/10 | `/dev/ttyS1` |
| X5 USB-A → CH340/CP2102 等 USB-TTL | `/dev/ttyUSB0` 或 `/dev/ttyUSB1` |
| 板上调试串口 | `/dev/ttyS0`，**不要用来接舵机板** |

如果使用 CH340：

```bash
python3 servo_driver.py --port /dev/ttyUSB0 move 0 1500 1000
```

---

## 5. 接线

详细接线和电平注意事项见 [`WIRING.md`](WIRING.md)。

核心规则：

```text
24路板 TX  → X5 PIN 10（UART1_RX）
24路板 RX  → X5 PIN 8 （UART1_TX）
24路板 GND → X5 GND
24路板 5V  → 不接
```

- 必须 **TX/RX 交叉**，不能 TX 接 TX、RX 接 RX；
- 必须共地；
- 24 路板 4pin 的 5V 是输出，**不要接到 X5**；
- X5 40PIN IO 是 3.3V，最大耐压约 3.46V；
- 如果 24 路板 TX 空闲电压是 5V，必须加电平转换，不能直连 X5 RX。

---

## 6. 供电与安全

- SG90 只能使用 **5V**，不能直接吃 8.4V；
- 24 路板可以 5~8.4V 供电，但舵机通道输出的是板子输入电压；
- 如果 24 路板用 8.4V，SG90 必须单独用 5V BEC，不能直接插板；
- 舵机动力不要从 X5 取电；
- 先回中，再小步测试；
- 舵机出现持续嗡嗡声、发热、异味，立即断电；
- 机构装好后不要运行 `sweep`，不要硬顶限位。

---

## 7. 目录说明

```text
servo_agent_handoff/
├─ README.md              # 本文件，人工快速上手
├─ AGENTS.md              # 给 AI Agent 的操作规范
├─ AGENT_PROMPT.md        # 可直接粘给队友 Agent 的提示词
├─ WIRING.md              # 接线、电平、供电
├─ PROTOCOL.md            # ZL-IS2 串口协议
├─ TROUBLESHOOTING.md     # 常见故障排查
├─ VERIFIED.md            # 已实测记录
├─ servo_driver.py        # 驱动 + CLI
├─ verify.py              # 串口自检
├─ requirements.txt       # Python 依赖
├─ assets/                # 接线图、板卡布局、参数表
└─ examples/
   ├─ s0_center.sh
   ├─ s0_demo.sh
   └─ multi_demo.sh
```

---

## 8. Python 调用

```python
from servo_driver import ZL24Board

board = ZL24Board("/dev/ttyS1")
try:
    board.stop()
    board.move(0, 1500, 1000)   # S0 回中
    board.move(0, 1600, 800)    # S0 向一侧
    board.move(0, 1500, 800)    # 回中
finally:
    board.close()
```

---

## 9. 已验证信息

```text
X5 主机名：ubuntu
X5 地址示例：192.168.128.10
串口：/dev/ttyS1
参数：115200 8N1，raw，无流控
通道：S0 → 000
已验证动作：S0 1600 可动
```

X5 的 `/dev/ttyS0` 是调试 console，不要拿它接舵机板。

---

## 10. 给队友的 Agent 使用

1. 把整个 `servo_agent_handoff` 文件夹发给队友；
2. 让他先读 `AGENTS.md`；
3. 把 `AGENT_PROMPT.md` 里的提示词直接粘给他的 AI Agent；
4. Agent 必须先运行 `verify.py`，再按 `1500 → 1600 → 1400 → 1500` 小步测试。

---

## 11. 出问题先看

优先查看 [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md)。

最常见的三个问题：

1. **命令返回 `sent` 但舵机不动**  
   先看 24 路板红灯/绿灯、舵机供电和 S0 接线；再换 S1 测试。

2. **`bash: !': event not found`**  
   不要手打带 `!` 的 `printf`，直接用 `servo_driver.py`。

3. **远程 Ubuntu 里不动，SSH 里能动**  
   先确认远程那台是不是同一台 X5：

   ```bash
   hostname -I
   ls -l /dev/ttyS1
   ```

   不在 X5 上，`/dev/ttyS1` 不是舵机板那一路。
