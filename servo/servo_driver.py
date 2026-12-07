#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""servo_driver — 舵机驱动抽象层（DCDC 表情机器人头项目）

设计（docs/04）：
  - 上层（表情原语/口型/颈部跟踪）只调 set_angle/set_pulse_us/center/stop，
    不接触脉宽细节；通道与限位全部查 servo_map.yaml。
  - 统一插值器：目标脉宽经限速小步逼近（默认 50Hz 节拍、2000µs/s），
    防机构撞击、防电流尖峰。阻塞式 move_to 方便演示，非阻塞 set_target
    供行为节点流水线用。
  - 后端可换：pwm（X5 40pin 硬件 PWM，SG90 演示）→ zl_serial（众灵 24 路板，
    协议帧待提取）。换后端不改上层。

接线（SG90 → X5 40pin，详见 servo/README_接线.md）：
  红 V+  → 40pin 5V（PIN2/4，额定 1A 上限，≤2 只同时动作）
  棕 GND → 40pin GND（PIN6/9/14/…）
  橙信号 → PIN33 / PIN32（PWM3 组，默认启用）
"""
import threading
import time

import yaml

DEFAULT_MAP_PATH = "/home/sunrise/servo/servo_map.yaml"


class ServoError(Exception):
    pass


class _Channel:
    """一个舵机通道的静态配置 + 运行时状态。"""

    def __init__(self, cfg):
        self.id = str(cfg["id"])
        self.pin = cfg.get("pin")
        self.channel_no = cfg.get("channel_no")
        self.note = cfg.get("note", "")
        self.neutral_us = int(cfg["neutral_us"])
        self.min_us = int(cfg["min_us"])
        self.max_us = int(cfg["max_us"])
        if not (self.min_us < self.neutral_us < self.max_us):
            raise ServoError(f"{self.id}: neutral_us 必须在 min/max 之间")
        self.current_us = self.neutral_us
        self.target_us = self.neutral_us


class PwmBackend:
    """X5 40pin 硬件 PWM 后端（Hobot.GPIO，BOARD 模式物理引脚号）。

    舵机脉宽 → 占空比换算：duty% = pulse_us / (1e6/freq) * 100
    例：50Hz 下 1500µs → 7.5%。
    """

    def __init__(self, channels, frequency_hz, dry_run=False):
        import Hobot.GPIO as GPIO  # 板上预装，PC 上跑 dry_run 时才允许缺库
        self.GPIO = GPIO
        self.dry_run = dry_run
        self.frequency_hz = frequency_hz
        self._pwms = {}
        if dry_run:
            print("[pwm] DRY-RUN：不驱动真实引脚")
            return
        GPIO.setmode(GPIO.BOARD)
        for ch in channels:
            pwm = GPIO.PWM(ch.pin, frequency_hz)
            pwm.start(self._duty(ch.neutral_us))
            self._pwms[ch.id] = pwm

    @staticmethod
    def _duty(pulse_us, frequency_hz):
        period_us = 1e6 / frequency_hz
        if not 0 < pulse_us < period_us:
            raise ServoError(f"pulse_us={pulse_us} 超出周期 {period_us:.0f}µs")
        return pulse_us / period_us * 100.0

    def set_pulse_us(self, channel, pulse_us):
        if self.dry_run:
            print(f"[pwm dry] {channel.id} pin={channel.pin} → {pulse_us}µs")
            return
        self._pwms[channel.id].ChangeDutyCycle(self._duty(pulse_us, self.frequency_hz))

    def cleanup(self):
        if self.dry_run:
            return
        for pwm in self._pwms.values():
            pwm.stop()
        self.GPIO.cleanup()


class ZlSerialBackend:
    """众灵 ZL-IS1 24 路板串口后端（占位——协议帧待官方资料提取，docs/05）。

    已知旁证：二次开发串口 3.3V TTL、115200 8N1（未确认）。
    提取协议后实现 _build_frame() 与可选的批量同步帧即可，接口不变。
    """

    def __init__(self, channels, port, baudrate, dry_run=False):
        self.dry_run = dry_run
        try:
            import serial  # pyserial，setup 脚本已装
        except ImportError as ex:
            raise ServoError("需要 pyserial：pip3 install pyserial") from ex
        self.ser = None if dry_run else serial.Serial(port, baudrate, timeout=0.1)
        self.channels = {ch.channel_no: ch for ch in channels}

    def set_pulse_us(self, channel, pulse_us):
        frame = self._build_frame(channel.channel_no, pulse_us)
        if self.dry_run:
            print(f"[zl dry] ch{channel.channel_no} → {pulse_us}µs frame={frame.hex(' ')}")
            return
        self.ser.write(frame)

    def _build_frame(self, channel_no, pulse_us):
        # TODO: 从众灵官方资料提取协议帧（docs/05 → 27 课视频/文档）。
        # 已知要点：TX/RX 交叉、GND 共地、板 4pin 的 5V 输出脚不接。
        raise NotImplementedError("众灵协议帧待提取（docs/05），提取后补齐此函数")

    def cleanup(self):
        if self.ser:
            self.ser.close()


class ServoDriver:
    """对上层暴露的唯一接口。

    用法：
        drv = ServoDriver()                 # 读默认 servo_map.yaml
        drv.move_to("demo_a", 90)           # 阻塞式插值到 90°（演示直观）
        drv.set_target("demo_b", 45)        # 非阻塞（行为节点用），插值器后台逼近
        drv.center()                        # 全部回中
        drv.stop()                          # 回中后释放 PWM
    """

    def __init__(self, map_path=DEFAULT_MAP_PATH, dry_run=None):
        with open(map_path, encoding="utf-8") as f:
            self.map = yaml.safe_load(f)
        backend_name = self.map["backend"]
        if dry_run is not None:
            self.map["dry_run"] = dry_run
        self.dry_run = bool(self.map.get("dry_run"))
        limits = self.map["limits"]
        self.tick_hz = float(limits["interpolation_hz"])
        self.rate_limit_us_s = float(limits["rate_limit_us_s"])

        if backend_name == "pwm":
            cfg = self.map["pwm"]
            self.channels = [_Channel(c) for c in cfg["channels"]]
            self.backend = PwmBackend(self.channels, cfg["frequency_hz"], self.dry_run)
        elif backend_name == "zl_serial":
            cfg = self.map["zl_serial"]
            self.channels = [_Channel(c) for c in cfg["channels"]]
            self.backend = ZlSerialBackend(self.channels, cfg["port"], cfg["baudrate"], self.dry_run)
        else:
            raise ServoError(f"未知 backend: {backend_name}")

        self._by_id = {ch.id: ch for ch in self.channels}
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self.start_interpolator()

    # ---------- 查询 ----------
    def ids(self):
        return [ch.id for ch in self.channels]

    def describe(self):
        return [
            f"{ch.id:12s} {'pin=' + str(ch.pin) if ch.pin else 'ch=' + str(ch.channel_no):>5s}"
            f"  {ch.current_us}µs→{ch.target_us}µs  [{ch.min_us}..{ch.max_us}]  {ch.note}"
            for ch in self.channels
        ]

    # ---------- 上层接口 ----------
    def set_target(self, servo_id, pulse_us):
        """非阻塞：设定目标脉宽，插值器逐步逼近。"""
        ch = self._by_id[servo_id]
        pulse_us = int(pulse_us)
        if not ch.min_us <= pulse_us <= ch.max_us:
            raise ServoError(f"{servo_id}: {pulse_us}µs 超出软限位 [{ch.min_us}, {ch.max_us}]")
        with self._lock:
            ch.target_us = pulse_us

    def set_angle(self, servo_id, deg, angle_range=180):
        """角度接口（SG90 0–180° ↔ min..max 脉宽线性映射）。"""
        ch = self._by_id[servo_id]
        span = ch.max_us - ch.min_us
        deg = max(0.0, min(float(deg), angle_range))
        self.set_target(servo_id, ch.min_us + deg / angle_range * span)

    def move_to(self, servo_id, angle_or_us, is_angle=True):
        """阻塞式：插值到位才返回（演示/标定用）。"""
        ch = self._by_id[servo_id]
        if is_angle:
            self.set_angle(servo_id, angle_or_us)
        else:
            self.set_target(servo_id, angle_or_us)
        while True:
            with self._lock:
                if ch.current_us == ch.target_us:
                    return
            time.sleep(1.0 / self.tick_hz)

    def center(self, blocking=True):
        for ch in self.channels:
            self.set_target(ch.id, ch.neutral_us)
        if blocking:
            for ch in self.channels:
                self.move_to(ch.id, ch.neutral_us, is_angle=False)

    # ---------- 插值器 ----------
    def start_interpolator(self):
        self._running = True
        self._thread = threading.Thread(target=self._interp_loop, daemon=True)
        self._thread.start()

    def _interp_loop(self):
        step_max = self.rate_limit_us_s / self.tick_hz
        period = 1.0 / self.tick_hz
        while self._running:
            t0 = time.monotonic()
            with self._lock:
                for ch in self.channels:
                    delta = ch.target_us - ch.current_us
                    if delta == 0:
                        continue
                    step = max(-step_max, min(step_max, delta))
                    ch.current_us += int(step)
                    try:
                        self.backend.set_pulse_us(ch, ch.current_us)
                    except (ServoError, NotImplementedError) as ex:
                        print(f"[servo_driver] {ch.id}: {ex}")
            sleep = period - (time.monotonic() - t0)
            if sleep > 0:
                time.sleep(sleep)

    def stop(self):
        """回中 → 停插值器 → 释放硬件。"""
        self.center(blocking=True)
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self.backend.cleanup()
