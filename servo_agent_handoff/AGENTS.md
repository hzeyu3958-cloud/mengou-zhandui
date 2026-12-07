# AGENTS.md — ZL-IS2 舵机控制 Agent 规范

本文件给 AI Agent 阅读。目标：在 RDK X5 上安全地控制接在 ZL-IS2 24 路板上的 PWM 舵机。

## 0. 先决条件

- 运行位置：**RDK X5 本机**，不是 PC，也不是另一台 Ubuntu。
- 默认串口：`/dev/ttyS1`（X5 40PIN UART1，物理脚 8/10，3.3V）。
- 使用 USB-TTL（CH340/CP2102）时：`/dev/ttyUSB0` 或 `/dev/ttyUSB1`。
- 舵机板协议：`115200 8N1`，ASCII，指令以 `!` 结尾，无换行。
- 通道：板子丝印 `S0` = 指令通道 `000`，`S1` = `001`。

开始前阅读：

1. `WIRING.md`：接线、电平、供电；
2. `PROTOCOL.md`：指令格式；
3. `TROUBLESHOOTING.md`：故障处理。

## 1. 绝对规则

1. **发指令只用包里现成的脚本，不要自己手写 `printf`/`echo`/`stty`。**
   - 首选：`python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000`
   - 没有 python3 或 pyserial 时：`sudo sh examples/raw_send.sh 1500`
   原因：bash 会把 `!` 当历史展开；tty 还需要 raw、关闭流控，手写命令容易静默失败。
   `raw_send.sh` 已经封装好 `stty ... raw` 和单引号 `printf`，直接调用即可。

2. **24 路板 4pin 的 5V 绝对不能接 X5。**
   只接 TX、RX、GND。板子的 5V 是输出，接上会双电源冲突。

3. **SG90 只能 5V 供电。**
   24 路板如果输入 8.4V，舵机通道也会输出 8.4V，SG90 会烧。  
   8.4V 方案必须给 SG90 单独 5V BEC。

4. **不要从 X5 给舵机动力供电。**

5. **先回中，再小步测试。**
   标准顺序：`stop` → `1500` → `1600` → `1400` → `1500`。  
   不要一上来发 `500`、`2500` 或 `1833`。

6. **`sent` 只代表串口写入成功，不代表舵机真的动了。**
   必须让人类确认“动了/没动”，不要自行声称动作成功。

7. **出现嗡嗡声、发热、异味、卡住，立即 `stop` 并断开舵机电源。**

8. **不要对已装配机构运行 `sweep`。**
   `sweep` 只用于空载限位测试。

## 2. 标准流程

### 2.1 确认环境

```bash
hostname -I
ls -l /dev/ttyS1
python3 verify.py --port /dev/ttyS1
```

预期：X5 地址为板子地址（示例 `192.168.128.10`），`/dev/ttyS1` 存在，自检通过。

如果 `/dev/ttyS1` 不存在：

- 用 CH340 时检查 `/dev/ttyUSB*`；
- 不要用 `/dev/ttyS0`，它是 X5 调试 console；
- 不在 X5 上时，先 SSH 到 X5。

### 2.2 初始化和回中

```bash
python3 servo_driver.py --port /dev/ttyS1 stop
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000
```

让人类确认 S0 是否回中。

### 2.3 小步测试

```bash
python3 servo_driver.py --port /dev/ttyS1 move 0 1600 800
python3 servo_driver.py --port /dev/ttyS1 move 0 1400 800
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 800
```

每一步都等人类确认后再发下一条。

### 2.4 约 30°

只有 `1600` 已验证能动，才考虑：

```bash
python3 servo_driver.py --port /dev/ttyS1 move 0 1833 800
```

`1833` 是理论值，可能接近机械限位。若不动或有异响，立即回 `1500`。

### 2.5 多路

```bash
python3 servo_driver.py --port /dev/ttyS1 \
  multi 0:1500:1000 1:1600:1000
```

格式：`通道:PWM:时间`。只对已接舵机的通道发动作。

## 3. 指令格式

```text
#000P1500T1000!
 │   │    │
 │   │    └─ 时间 ms
 │   └────── PWM 500~2500，1500 中位
 └────────── 通道 000~023
```

停：

```text
$DST!
```

动作组：

```text
$DGS:0!
$DGT:0-10,1!
$DKT:1,5!
```

更多见 `PROTOCOL.md`。

## 4. 故障决策树

### 4.1 `sent` 但不动

1. 看 24 路板红灯是否亮、绿灯是否约 1 秒闪一次；
2. 确认舵机供电是 5V，不是 8.4V；
3. 拔插 S0 舵机线，确认信号线在 `S`；
4. 换 S1 测试：

   ```bash
   python3 servo_driver.py --port /dev/ttyS1 move 1 1500 800
   ```

   - S1 动：S0 通道或 S0 接线问题；
   - S1 也不动：舵机、供电或串口接收问题。

5. 不要再连续发大动作。

### 4.2 串口打不开

```bash
ls -l /dev/ttyS1
fuser -v /dev/ttyS1
```

- `Permission denied`：把用户加入 `dialout`，或使用 `sudo`；
- `No such file`：确认在 X5 上，或改用 `/dev/ttyUSB0`；
- 被占用：不要强杀，先确认哪个进程占用。

### 4.3 手写命令报 `event not found`

这是 bash 把 `!` 当历史展开：

```text
bash: !': event not found
```

解决：**不要手写 `printf`，改用 `servo_driver.py`。**

### 4.4 远程 Ubuntu 不动、SSH 能动

先确认远程那台是不是 X5：

```bash
hostname -I
ls -l /dev/ttyS1
```

不是 X5 的话，`/dev/ttyS1` 不是舵机板那一路，必须在 X5 上执行。

## 5. 汇报格式

每次动作后，向人类汇报：

```text
端口：/dev/ttyS1
通道：S0（000）
指令：#000P1600T800!
结果：sent
请确认：S0 是否动作？
```

不要只写“已完成”，也不要替人类判断物理动作。

## 6. 禁止事项

- 不要接 5V；
- 不要用 8.4V 直接驱动 SG90；
- 不要用 `/dev/ttyS0`；
- 不要手写 `printf`/`echo` 直接写串口（需要直写时用 `examples/raw_send.sh`）；
- 不要猜通道号；
- 不要在未确认限位时发 `500`/`2500`；
- 不要把 `sent` 当成“已动作”；
- 不要把密码、token 等凭据写入本目录。
