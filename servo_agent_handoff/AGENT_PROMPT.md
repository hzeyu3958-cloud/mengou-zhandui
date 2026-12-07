# 可直接粘给队友 Agent 的提示词

```text
你现在在一台 RDK X5（Ubuntu）上，需要通过 ZL-IS2 24 路舵机控制器控制 S0 舵机。

先阅读当前目录的：
1. AGENTS.md
2. WIRING.md
3. PROTOCOL.md

环境：
- 默认串口：/dev/ttyS1
- 协议：115200 8N1，ASCII，指令以 ! 结尾
- S0 通道号：0
- 驱动：python3 servo_driver.py --port /dev/ttyS1 ...

你的任务：
1. 先运行：
   hostname -I
   ls -l /dev/ttyS1
   python3 verify.py --port /dev/ttyS1
2. 如果自检通过，先发：
   python3 servo_driver.py --port /dev/ttyS1 stop
   python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000
3. 等待我确认 S0 是否回中。
4. 我确认后，再按顺序测试：
   python3 servo_driver.py --port /dev/ttyS1 move 0 1600 800
   python3 servo_driver.py --port /dev/ttyS1 move 0 1400 800
   python3 servo_driver.py --port /dev/ttyS1 move 0 1500 800

硬性规则：
- 只能使用 servo_driver.py 发指令，不要用 printf、echo、stty 直接写 /dev/ttyS1。
- 24 路板 4pin 的 5V 绝对不能接 X5，只接 TX、RX、GND。
- SG90 只能 5V 供电，不能接 8.4V。
- 先小步测试，不要一上来发 500、2500 或 1833。
- sent 只代表串口写入成功，不代表舵机真的动了；每次都要问我“动没动”。
- 出现嗡嗡声、发热、异味、卡住，立即 stop 并让我断电。
- 如果 S0 不动，不要连续重发；按 TROUBLESHOOTING.md 检查板子灯、供电、接线，并尝试 S1：
  python3 servo_driver.py --port /dev/ttyS1 move 1 1500 800

每次执行后，按这个格式汇报：
端口：/dev/ttyS1
通道：S0（000）
指令：#000P1600T800!
结果：sent
请确认：S0 是否动作？
```
