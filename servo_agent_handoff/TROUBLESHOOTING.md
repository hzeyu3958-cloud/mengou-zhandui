# 常见故障排查

## 1. 命令返回 `sent`，但舵机不动

`sent` 只表示驱动成功写入了串口，不代表 24 路板收到并执行。

按顺序检查：

1. 24 路板红灯是否亮；
2. 绿灯是否约每 1 秒闪一次；
3. 舵机是否 5V 供电；
4. S0 信号线是否插在 `S`；
5. 舵机线是否松动；
6. 是否已经顶到机械限位；
7. 换 S1 测试：

   ```bash
   python3 servo_driver.py --port /dev/ttyS1 move 1 1500 800
   ```

   - S1 动：S0 通道或 S0 接线问题；
   - S1 也不动：供电、舵机或串口接收问题。

不要连续重发大动作。

## 2. `bash: !': event not found`

原因：bash 把 `!` 当成历史展开，即使在外层双引号里也会触发。

错误写法：

```bash
sudo sh -c "printf '#000P1833T800!' > /dev/ttyS1"
```

正确做法：**不要手写 `printf`，直接用驱动**：

```bash
python3 servo_driver.py --port /dev/ttyS1 move 0 1833 800
```

如果一定要手写，外层用单引号：

```bash
sudo sh -c 'printf "#000P1833T800!" > /dev/ttyS1'
```

## 3. 手写 `printf` 不动，驱动能动

tty 不只是设置波特率，还需要：

- raw 模式；
- 关闭 `crtscts`；
- `clocal`；
- 不添加换行。

`servo_driver.py` 使用 pyserial，会自动处理这些。  
所以统一使用驱动，不要手写 `stty + printf`。

## 4. 远程 Ubuntu 里不动，SSH 里能动

先确认远程那台是不是同一台 X5：

```bash
hostname
hostname -I
ls -l /dev/ttyS1
```

- 如果是 `192.168.128.10`，说明是 X5；
- 如果不是，`/dev/ttyS1` 只是那台机器的串口，并没有接舵机板。

USB 串口设备只属于它插着的那台电脑，不能从另一台机器隔着访问。

## 5. `/dev/ttyS1` 不存在

检查：

```bash
ls -l /dev/ttyS*
```

- `/dev/ttyS0` 是调试 console，不要用；
- X5 40PIN UART1 对应 `/dev/ttyS1`；
- 如果使用 CH340，检查：

  ```bash
  lsusb | grep -i 1a86
  ls -l /dev/ttyUSB*
  ```

  没有 `ttyUSB*`：模块没枚举、线材/接口问题或驱动问题。

## 6. `Permission denied`

把当前用户加入 `dialout`：

```bash
sudo usermod -aG dialout $USER
```

重新登录后生效。  
临时测试可以直接用 `sudo`。

## 7. 舵机发热、嗡嗡响、异味

立即断电。

重点检查：

- SG90 是否接了 8.4V；
- 是否顶到机械限位；
- 是否长时间堵转；
- 舵机是否已经损坏。

SG90 只能 5V。24 路板输入 8.4V 时，舵机通道也会输出 8.4V。

## 8. `1833` 不动，`1600` 能动

说明 `1833` 方向接近或超过机械限位，不是串口问题。

先回中：

```bash
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 800
```

不要硬顶。需要 30° 时先确认机构行程，再逐步增加。

## 9. X5 突然 SSH 不通

现象：

```text
ping 192.168.128.10 超时
TCP 22 失败
```

检查：

1. X5 电源灯/风扇是否还工作；
2. Type-C 数据/闪连线是否插好；
3. PC 的 RNDIS 网卡是否还是 `192.168.128.1`；
4. 是否刚拔过 USB 或给板子断电。

如果 X5 黑了，先断电，检查 24 路板 5V 是否误接，再重新上电。

## 10. `dmesg` 出现 `failed to request DMA`

例如：

```text
dw-apb-uart 34070000.serial: failed to request DMA
```

这类信息不一定是当前故障主因。  
先确认：

```bash
ls -l /dev/ttyS1
python3 verify.py --port /dev/ttyS1
```

如果串口能打开且驱动返回 `sent`，优先检查板子供电、舵机和接线。

## 11. 用错驱动

本项目有两套舵机代码：

- `scripts/03_servo_driver.py` / 本包的 `servo_driver.py`：**ZL-IS2 24 路板串口驱动**；
- `servo/servo_driver.py`：X5 40PIN 直连 SG90 的 PWM 演示，不是 24 路板串口驱动。

控制 24 路板时不要用后者。

## 12. 拿到 CH340 但不识别

- 换一根**数据线**，不要用纯充电线；
- 换 USB 口，插紧；
- 看模块电源灯；
- 不要接 CH340 的 VCC/5V 到 24 路板；
- 在 X5 上执行：

  ```bash
  lsusb | grep -i 1a86
  dmesg | tail -30
  ```

  正常应看到 `1a86:7523` 和 `ch341-uart converter detected`。

## 13. 需要临时不装驱动

不推荐，但可以：

```bash
sudo python3 - <<'PY'
import serial
s = serial.Serial('/dev/ttyS1', 115200, timeout=0.5)
s.write(b'#000P1500T1000!')
s.flush()
s.close()
print('sent')
PY
```

这个写法没有 `!` 展开问题，也不依赖 `stty`。  
长期使用仍然建议用 `servo_driver.py`。
