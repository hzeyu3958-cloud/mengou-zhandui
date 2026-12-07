# -*- coding: utf-8 -*-
"""
face_center.py —— 让人脸居中：颈部舵机慢速 S 型闭环 + 方向指令输出

设计要点（针对「头舵机容易坏」）：
  * 全程 S 型缓动（余弦），起停无冲击：s(t)=0.5-0.5cos(pi*t)
  * 限速 max_speed 默认 12 deg/s（很慢）
  * 流式小步下发：每 step_ms=50ms 发一步，每步约 0.6 度，舵机永远走小段
  * 软限位比机械限位内缩：左右 [84,120]、俯仰 [87,107]，永不顶死
  * 迟滞 deadband，误差不大就不动，避免来回抖
  * 丢目标 3 秒后以同样慢速回中
  * 所有动作在独立线程里跑，不阻塞 ROS 回调
"""
import faulthandler
import json
import os
import math
import signal
import threading
import time
import urllib.request
from array import array

import cv2
import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ai_msgs.msg import PerceptionTargets

try:
    import voice as voice_mod
except Exception:          # 语音缺失不影响追视
    voice_mod = None

SERVO_API = 'http://127.0.0.1:8080/api/servo'
CH_YAW, CH_PITCH = 16, 8
YAW_MID = PITCH_MID = 90
# 软限位必须相对 MID 对称。原 (84,120) 实际是「左 30°/右 6°」，
# 人稍偏右头就顶死而 need_base 不触发，人直接跑出视野。
# 实测能动 80~125，机械限位 50~130，取对称 ±20°（两端各留 20° 余量）。
# 行程约 95px，加上 32px 死区 => 覆盖画面 ±127px（半宽的 40%）。
# 上线后建议实测：转到 70 / 110 看有没有顶住或画面被毛绒挡，再决定是否放到 ±24°。
YAW_RANGE = (70, 110)
PITCH_RANGE = (87, 107)        # 实测能动 84~110，抬 17°/低 3°
CJK_FONT = '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc'
FOCAL = 345.718
PERSON_H = 1.70


def post_servo(sid, angle, duration):
    body = json.dumps({'id': int(sid), 'angle': int(round(angle)),
                       'duration': int(duration)}).encode()
    req = urllib.request.Request(SERVO_API, data=body, method='POST',
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return json.loads(r.read().decode())
    except Exception as e:
        return {'error': str(e)}


class SmoothServo(threading.Thread):
    """单通道 S 型慢速运动器：目标变了就从当前位置重新规划。"""

    def __init__(self, sid, mid, lo, hi, max_speed=12.0, step_ms=100,
                 restart_deg=6.0, arrive_deg=2.5):
        super().__init__(daemon=True)
        # 曲线正在走的时候，目标变化小于 restart_deg 就不重新规划，
        # 让它一口气走完。这是「一卡一卡」的根因：检测 3~5Hz 一直在微调，
        # 每次 set_goal 都把 s0 拉回当前位置重算时长，余弦曲线起步慢
        # （t=0 速度=0），于是永远卡在起步段，看起来就是一顿一顿。
        self.restart_deg = float(restart_deg)
        # 已经到位（停下状态）时，误差小于这个就不动
        self.arrive_deg = float(arrive_deg)
        self.sid, self.lo, self.hi = sid, lo, hi
        self.max_speed = max_speed
        self.step_ms = step_ms
        self.cur = float(mid)
        self.goal = float(mid)
        self.s0 = float(mid)
        self.t0 = time.time()
        self.dur = 0.0
        self.lock = threading.Lock()
        self.alive = True
        self.start()

    def set_goal(self, ang):
        ang = max(self.lo, min(self.hi, float(ang)))
        with self.lock:
            if self.dur > 0:
                # 正在走：小幅变化直接忽略，把当前这段 S 曲线走完整。
                if abs(ang - self.goal) < self.restart_deg:
                    return
            else:
                # 已经停住：落在到位带里就不动，避免原地微抖
                if abs(ang - self.cur) < self.arrive_deg:
                    return
            # 真的要改终点：从「当前实际位置」重新规划一整段
            self.s0 = self.cur
            self.goal = ang
            # 余弦(S型)曲线的峰值 = 平均 × π/2，这里反算时长让「峰值」等于 max_speed
            span = abs(self.goal - self.s0)
            self.dur = max(0.6, span / max(self.max_speed, 1.0) * 1.5708)
            self.t0 = time.time()

    def run(self):
        lag = max(120, int(self.step_ms * 1.5))
        last_hold = 0.0
        while self.alive:
            time.sleep(self.step_ms / 1000.0)
            ang = None
            with self.lock:
                if self.dur > 0:
                    p = (time.time() - self.t0) / self.dur
                    if p >= 1.0:
                        p = 1.0
                        ang = self.goal
                        self.dur = 0.0
                    else:
                        s = 0.5 - 0.5 * math.cos(math.pi * p)     # S 型缓动
                        ang = self.s0 + (self.goal - self.s0) * s
                    self.cur = ang
            if ang is None:
                # 空闲时也定期重发当前角度。
                # 舵机是绝对位置设备，重发同一个角度物理上没有任何副作用，
                # 但能把「被外力拨开 / 上电时不在 90 / 别的程序动过」造成的
                # 模型-现实失配拉回来。
                # 没有这一条，模型一旦和现实脱节，追视就会永久死掉：
                # set_goal 看到 goal==cur 直接 return，一条指令都不发，
                # 而进程、CPU、话题全都正常，外表完全看不出坏了。
                if time.time() - last_hold < 0.8:
                    continue
                last_hold = time.time()
                ang = self.cur
            post_servo(self.sid, ang, lag)

    def stop(self):
        self.alive = False


def orb_shift(a, b):
    o = cv2.ORB_create(3000)
    k1, d1 = o.detectAndCompute(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), None)
    k2, d2 = o.detectAndCompute(cv2.cvtColor(b, cv2.COLOR_BGR2GRAY), None)
    if d1 is None or d2 is None or len(k1) < 30 or len(k2) < 30:
        return None
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    ms = [m for m in bf.match(d1, d2) if m.distance < 40]
    if len(ms) < 15:
        return None
    dx = np.array([k2[m.trainIdx].pt[0] - k1[m.queryIdx].pt[0] for m in ms])
    dy = np.array([k2[m.trainIdx].pt[1] - k1[m.queryIdx].pt[1] for m in ms])
    keep = (np.abs(dx - np.median(dx)) < 8) & (np.abs(dy - np.median(dy)) < 8)
    if keep.sum() < 10:
        return None
    return float(dx[keep].mean()), float(dy[keep].mean())


class FaceCenter(Node):
    def __init__(self):
        super().__init__('face_center')
        self.declare_parameter('enable_base', False)
        self.declare_parameter('hold_distance', 1.2)
        self.declare_parameter('deadband_px', 24)
        self.declare_parameter('max_speed', 6.5)      # deg/s 峰值，慢
        self.declare_parameter('publish_overlay', True)
        self.declare_parameter('calibrate', True)
        # 只跟这个距离以内的人。远处目标框小、关键点糊，跟着只会让云台
        # 在展厅里几个陌生人之间来回甩，还不如回中不动。
        self.declare_parameter('max_distance', 3.0)
        # 「五官清晰」的硬指标：双眼间距像素。544 宽画面下正脸约
        #   1.5m -> 40px，2.5m -> 24px，4m -> 15px。
        # 定 18px 等于「站到 3m 以内、且脸朝向镜头」才跟。
        self.declare_parameter('min_eye_px', 18.0)
        self.declare_parameter('min_face_conf', 0.60)
        # 换人必须「对视」这么久才允许切：新面孔持续出现在画面里 2 秒，
        # 且旧目标这 2 秒一直不在，才把云台交出去。防止多人场景来回猛甩。
        self.declare_parameter('switch_hold', 2.0)
        self.enable_base = bool(self.get_parameter('enable_base').value)
        self.hold_distance = float(self.get_parameter('hold_distance').value)
        self.deadband = int(self.get_parameter('deadband_px').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_distance = float(self.get_parameter('max_distance').value)
        self.min_eye_px = float(self.get_parameter('min_eye_px').value)
        self.min_face_conf = float(self.get_parameter('min_face_conf').value)
        self.n_far = 0
        self.n_noface = 0
        self.n_blur = 0
        self.switch_hold = float(self.get_parameter('switch_hold').value)
        self.last_tid = None
        self.pending_tid = None
        self.pending_since = 0.0
        self.ex_f = None
        self.ey_f = None
        self.last_tgt = None
        self.pub_ov = bool(self.get_parameter('publish_overlay').value)

        qr = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST)
        qb = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST,
                        durability=DurabilityPolicy.VOLATILE)
        qpub = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)

        self.img = None
        self.W = self.H = 0
        self.last_msg = None
        self.img_ts = 0.0
        self.dets = []
        self.det_stamp = time.time()
        self.lock_c = None
        self.last_box = None      # 上一帧选中框，用于 IoU 续跟
        self.miss = 0
        self.g_yaw = -0.21
        self.g_pitch = -0.18
        self.last_target = None
        self._last_dir = None
        self.seen_at = time.time()
        self._lost_spoken = False
        self.voice = voice_mod.Voice('face') if voice_mod else None
        self.base_busy_until = 0.0   # 车体动作期间冻结头部

        self.yaw_m = SmoothServo(CH_YAW, YAW_MID, YAW_RANGE[0], YAW_RANGE[1],
                                 self.max_speed)
        self.pitch_m = SmoothServo(CH_PITCH, PITCH_MID, PITCH_RANGE[0], PITCH_RANGE[1],
                                   self.max_speed)

        self.create_subscription(Image, '/perception/upright_image', self.on_img, qb)
        self.create_subscription(PerceptionTargets, '/hobot_mono2d_body_detection',
                                 self.on_det, qr)
        # 已解耦：不再订阅 /perception/body_turn（body_turn.py 已删除）。
        # 只有显式传 base_freeze:=true 才接，用于调试时观察车体动作冻结头部。
        self.declare_parameter('base_freeze', False)
        if self.get_parameter('base_freeze').value:
            from std_msgs.msg import String as _Str
            self.create_subscription(_Str, '/perception/body_turn', self.on_base, 10)
        self.pub = self.create_publisher(String, '/perception/face_center', qpub)
        # 广播层：追视事实 + 建议角，运动侧自行订阅，互不耦合
        self.pub_gaze = self.create_publisher(String, '/perception/gaze', qpub)
        self.pub_range = self.create_publisher(String, '/perception/range', qpub)
        self.pub_speech = self.create_publisher(String, '/perception/speech', qpub)
        if voice_mod:
            voice_mod.bind_sink(lambda t: self.pub_speech.publish(String(
                data=json.dumps({'stamp': round(time.time(), 3), 'tag': 'face',
                                 'text': t}, ensure_ascii=False))))
        qview = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST)
        self.pub_img = self.create_publisher(Image, '/perception/face_view', qview) \
            if self.pub_ov else None
        try:
            self.font = ImageFont.truetype(CJK_FONT, 17)
        except Exception:
            self.font = ImageFont.load_default()
        self._ov_last = 0.0
        self.create_timer(0.2, self.tick)
        self.get_logger().warn('face_center up  slow S-curve  max_speed=%.0fdeg/s  '
                               'deadband=%dpx  enable_base=%s'
                               % (self.max_speed, self.deadband, self.enable_base))

    # ---------- 输入 ----------
    def on_img(self, m):
        self.W, self.H = int(m.width), int(m.height)
        self.last_msg = m
        self.img_ts = time.time()
        self.img_n = getattr(self, 'img_n', 0) + 1

    def decode(self):
        """按需解码（只在出叠加图时调用，2Hz）。"""
        m = self.last_msg
        if m is None:
            return None
        w, h = int(m.width), int(m.height)
        b = np.frombuffer(m.data, np.uint8)
        return cv2.cvtColor(b[:w * h * 3 // 2].reshape(h * 3 // 2, w),
                            cv2.COLOR_YUV2BGR_NV12)

    def on_base(self, msg):
        """已解耦：默认不再订阅。保留函数是为了兼容旧启动参数 base_freeze:=true。"""
        try:
            d = json.loads(msg.data)
            if str(d.get('state','')) in ('ARMING','DRY_PULSE','TURNING'):
                self.base_busy_until = time.time() + 2.2
        except Exception:
            pass

    def on_det(self, m):
        """解析人形检测。

        关键点在 body_kps 里（COCO 17 点：0 鼻 1 左眼 2 右眼 3 左耳 4 右耳）。
        原来只用 bbox 中心，等于「身体居中」——实测同一帧 bbox 中心 x=110、
        眼睛中心 x=170，差 60px，根本不是人脸在中间。
        这里改成用头部关键点算真实头部位置，并顺便判断「看不看得见脸」。
        """
        out = []
        for tg in m.targets:
            if tg.type != 'person':
                continue
            kx, ky, kc = [], [], []
            for e in tg.points:
                if e.type != 'body_kps':
                    continue
                pts = list(e.point)
                conf = list(e.confidence)
                kx = [p.x for p in pts]
                ky = [p.y for p in pts]
                kc = [float(c) for c in conf]
                break
            for r in tg.rois:
                rc = r.rect
                if rc.height < 40:
                    continue
                bx = int(rc.x_offset)
                by = int(rc.y_offset)
                bw = int(rc.width)
                bh = int(rc.height)
                gx = lambda i, d=0.0: kx[i] if len(kx) > i else d
                gc = lambda i, d=0.0: kc[i] if len(kc) > i else d
                gy = lambda i, d=0.0: ky[i] if len(ky) > i else d

                c_nose, c_le, c_re = gc(0), gc(1), gc(2)
                c_le_ear, c_re_ear = gc(3), gc(4)
                eyes_ok = c_le >= 0.35 and c_re >= 0.35
                nose_ok = c_nose >= 0.40
                ears_ok = c_le_ear >= 0.35 or c_re_ear >= 0.35

                if eyes_ok:
                    hx = (gx(1) + gx(2)) / 2.0
                    hy = (gy(1) + gy(2)) / 2.0
                elif nose_ok:
                    hx, hy = gx(0), gy(0)
                elif ears_ok:
                    exs = [gx(i) for i, c in ((3, c_le_ear), (4, c_re_ear)) if c >= 0.35]
                    eys = [gy(i) for i, c in ((3, c_le_ear), (4, c_re_ear)) if c >= 0.35]
                    hx = sum(exs) / len(exs)
                    hy = sum(eys) / len(eys)
                else:
                    # 关键点全废（严重遮挡/背面）：退回身体框顶部中间
                    hx = bx + bw / 2.0
                    hy = by + bh * 0.12
                face_conf = (c_nose + c_le + c_re) / 3.0
                face_visible = bool(eyes_ok and face_conf >= 0.45)
                # 双眼间距 = 「五官清不清晰」的直接度量。人远、脸小、侧脸、
                # 都表现为这个值变小；糊掉的低分辨率脸它也会掉下来。
                eye_px = 0.0
                if eyes_ok:
                    ex_d = gx(1) - gx(2)
                    ey_d = gy(1) - gy(2)
                    eye_px = (ex_d * ex_d + ey_d * ey_d) ** 0.5
                face_ok = bool(face_visible
                               and face_conf >= self.min_face_conf
                               and eye_px >= self.min_eye_px)

                # 跟随场景人是背对的，脸上什么都看不见，这时候只能看人体。
                # 用肩(5/6)或髋(11/12)中点当躯干中心：比 bbox 中心稳
                # （手臂摆动、背包不会把重心拉偏），比头点稳（低头/抬头不跳）。
                c_ls, c_rs = gc(5), gc(6)
                c_lh, c_rh = gc(11), gc(12)
                sh_ok = c_ls >= 0.40 and c_rs >= 0.40
                hip_ok = c_lh >= 0.35 and c_rh >= 0.35
                if sh_ok:
                    body_x = (gx(5) + gx(6)) / 2.0
                    body_y = (gy(5) + gy(6)) / 2.0
                    body_conf = (c_ls + c_rs) / 2.0
                elif hip_ok:
                    body_x = (gx(11) + gx(12)) / 2.0
                    body_y = (gy(11) + gy(12)) / 2.0
                    body_conf = (c_lh + c_rh) / 2.0
                else:
                    body_x = bx + bw / 2.0
                    body_y = by + bh * 0.45
                    body_conf = 0.0
                # 躯干关键点置信是区分真人和毛绒的最好依据：
                # 毛绒玩具没有稳定的肩髋对，置信度掉得很低。
                body_ok = bool((sh_ok or hip_ok) and body_conf >= 0.40)
                out.append({'bbox': (bx, by, bw, bh),
                            'tid': int(getattr(tg, 'track_id', -1)),
                            'head': (float(hx), float(hy)),
                            'body': (float(body_x), float(body_y)),
                            'body_conf': float(body_conf),
                            'body_ok': body_ok,
                            'face_conf': float(face_conf),
                            'face': face_visible,
                            'eye_px': float(eye_px),
                            'face_ok': face_ok})
        self.dets = out
        self.det_stamp = time.time()

    # ---------- 自校准（慢速） ----------
    def calibrate(self):
        log = self.get_logger()
        self.yaw_m.set_goal(YAW_MID); self.pitch_m.set_goal(PITCH_MID)
        time.sleep(2.0)
        a = self._snap()
        if a is None:
            log.warn('校准跳过：无图像')
            return
        self.pitch_m.set_goal(PITCH_MID + 10)
        time.sleep(2.6)
        b = self._snap()
        if b is not None:
            r = orb_shift(a, b)
            if r and abs(r[1]) > 8:
                self.g_pitch = -10.0 / r[1]
                log.warn('校准俯仰: +10deg -> dy=%+.1fpx => g=%+.4f' % (r[1], self.g_pitch))
            else:
                log.warn('校准俯仰无位移，沿用默认 %+.3f' % self.g_pitch)
        self.pitch_m.set_goal(PITCH_MID)
        time.sleep(2.2)
        a = self._snap()
        self.yaw_m.set_goal(YAW_MID + 12)
        time.sleep(3.0)
        b = self._snap()
        if b is not None and a is not None:
            r = orb_shift(a, b)
            if r and abs(r[0]) > 8:
                self.g_yaw = -12.0 / r[0]
                log.warn('校准左右: +12deg -> dx=%+.1fpx => g=%+.4f' % (r[0], self.g_yaw))
            else:
                log.warn('校准左右无位移，沿用默认 %+.3f' % self.g_yaw)
        self.yaw_m.set_goal(YAW_MID)
        time.sleep(2.2)

    def _snap(self, timeout=5.0):
        self.img = None
        t0 = time.time()
        while rclpy.ok() and self.img is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.08)
        return self.img

    # ---------- 目标选择 ----------
    @staticmethod
    def _iou(a, b):
        ax0, ay0, aw, ah = a
        bx0, by0, bw, bh = b
        ix0, iy0 = max(ax0, bx0), max(ay0, by0)
        ix1, iy1 = min(ax0 + aw, bx0 + bw), min(ay0 + ah, by0 + bh)
        iw, ih = ix1 - ix0, iy1 - iy0
        if iw <= 0 or ih <= 0:
            return 0.0
        inter = iw * ih
        return inter / float(aw * ah + bw * bh - inter)

    def pick(self, W, H):
        if not self.dets:
            return None
        cands = []
        far = 0
        for d in self.dets:
            x, y, w, h = d['bbox']
            if w * h > 0.60 * W * H:      # 毛绒假检测（实测毛绒单片≤0.17，0.4 会误杀走近的人）
                continue
            # 距离（单目身高估算，只用来筛远近，不做安全判断）
            dist = FOCAL * PERSON_H / max(h, 1)
            # 人贴着镜头时只框得到上半身，h 偏小会把 1.2m 算成 2.5m，
            # 于是「该跟的人」被当成远处丢掉。bbox 底边被画面底边截断
            # 说明人已经近到出框了，这时直接按近处算。
            if y + h >= 0.90 * H:
                dist = min(dist, 1.6)
            if dist > self.max_distance:
                far += 1
                continue
            cands.append(d)
        self.n_far = far

        # 两类目标源，按质量择优：
        #   1) 五官清晰的正脸 -> 用头部点（对视/互动场景，最准）
        #   2) 只有人体（背影、侧身、远脸糊）-> 用躯干中心（跟随场景）
        # 之前这里只收第 1 类，结果人一转身背对就不跟了 —— 而实际跟随
        # 永远是跟在人背后，等于功能直接失效。躯干关键点置信度足够高时
        # 同样能排除毛绒假检测，所以放行是安全的。
        good, noface, blur = [], 0, 0
        n_face_t = n_body_t = 0
        for d in cands:
            if d.get('face_ok'):
                d['aim'] = d['head']
                d['src'] = 'face'
                good.append(d)
                n_face_t += 1
            elif d.get('body_ok'):
                d['aim'] = d['body']
                d['src'] = 'body'
                good.append(d)
                n_body_t += 1
            elif not d.get('face'):
                noface += 1
            else:
                blur += 1
        self.n_face_t, self.n_body_t = n_face_t, n_body_t
        self.n_noface, self.n_blur = noface, blur
        if not good:
            # 人脸短暂丢失（转身一瞬、低头）不立刻停，0.8 秒内沿用上一帧
            if getattr(self, 'last_tgt', None) is not None and time.time() - self.seen_at < 0.8:
                return self.last_tgt
            return None
        cands = good

        # 1) 同一个人：优先按 track_id 认人。
        #    IoU 在快速走动/侧身时会掉，track_id 是检测器给的身份，更稳。
        if self.last_tid is not None:
            for d in cands:
                if d['tid'] == self.last_tid:
                    self.miss = 0
                    self.pending_tid = None
                    return d

        # 2) 换人：「对视 switch_hold 秒」才允许切。
        #    新面孔必须连续出现满 2 秒、且旧目标这 2 秒一直不在，
        #    才把云台交出去。多人场景里（展厅一堆人走来走去）这一条
        #    直接消掉了「看到谁就甩过去」的猛动作。
        best, best_s = None, -1e9
        last_head = self.last_tgt.get('head') if self.last_tgt else None
        for d in cands:
            hx, hy = d['head'][0], d['head'][1]
            x, y, w, h = d['bbox']
            s = (w * h / float(W * H) * 10.0
                 - abs(hx - W / 2.0) / W * 2.0)
            # 连续性奖励：离上一帧锁定点越近越优先。
            # 展厅里两个人并排时，光看「谁大/谁靠中间」会左右横跳，
            # 加上这一项后除非新人明显更近更大，否则不换。
            if last_head:
                dd = ((hx - last_head[0]) ** 2 + (hy - last_head[1]) ** 2) ** 0.5
                s += max(0.0, 1.5 - dd / 200.0) * 2.0
            if s > best_s:
                best_s, best = s, d
        if best is None:
            return None

        if self.last_tid is None:
            # 第一次锁定：没有旧目标要对视，立刻跟
            self.last_tid = best['tid']
            self.pending_tid = None
            self.ex_f = self.ey_f = None       # 换人时清掉旧滤波状态
            return best

        now = time.time()
        # 旧目标连续消失 1.5 秒以上、画面里只剩一个候选：直接接管。
        # 原来的「必须对视 2 秒」在这种场景下会让云台僵在原地不动，
        # 看起来像跟丢了；剩一个人时不存在「选错人」的风险。
        if (len(cands) == 1 and self.last_tgt is not None
                and now - self.seen_at > 1.5):
            self.last_tid = best['tid']
            self.pending_tid = None
            self.ex_f = self.ey_f = None
            return best
        if self.pending_tid is not None and best['tid'] == self.pending_tid:
            held = now - self.pending_since
            if held >= self.switch_hold:
                self.get_logger().warn('对视 %.1fs 确认换人 %s -> %s'
                                       % (held, self.last_tid, best['tid']))
                self.last_tid = best['tid']
                self.pending_tid = None
                self.ex_f = self.ey_f = None   # 换人时清掉旧滤波状态
                return best
        else:
            self.pending_tid = best['tid']
            self.pending_since = now

        # 对视确认期内：钉住不甩头。超过窗口（新人也没留住）就交回上层的 LOST。
        if self.pending_since and time.time() - self.pending_since < self.switch_hold \
                and self.last_tgt is not None:
            return dict(self.last_tgt)
        return None

    # ---------- 主循环 ----------
    def tick(self):
        self.tick_ts = time.time()
        try:
            self._tick_body()
        except Exception as e:
            try:
                self.get_logger().error('tick 异常: %s' % e)
            except Exception:
                pass

    def _tick_body(self):
        # 心跳：即使文字没变也每 10 秒打一行，用来区分「真的在跑」
        # 和「执行器卡死但进程还在」——之前就是被日志去重骗了。
        if time.time() - getattr(self, '_hb', 0) > 10.0:
            self._hb = time.time()
            self.get_logger().warn(
                '心跳 yaw=%.1f/%.1f pitch=%.1f/%.1f dets=%d 距上次检测%.1fs'
                % (self.yaw_m.cur, self.yaw_m.goal,
                   self.pitch_m.cur, self.pitch_m.goal,
                   len(self.dets or []), time.time() - self.det_stamp))
        if time.time() < self.base_busy_until:
            return
        if self.last_msg is None or time.time() - self.det_stamp > 1.5:
            self._idle()
            return
        H, W = self.H, self.W
        tgt = self.pick(W, H)
        if tgt is None:
            # 检测只有 ~3.8fps，单帧漏检很常见：0.6s 内沿用上一帧的目标，避免换人甩头。
            # 注意必须用 last_tgt（带 head/face 的 dict），不能拿 last_box（纯 tuple），
            # 否则下面 tgt['bbox'] 直接抛 "tuple indices must be integers"。
            if getattr(self, 'last_tgt', None) is not None and time.time() - self.seen_at < 0.6:
                tgt = self.last_tgt
            else:
                self.lock_c = None
                self.last_box = None
                self._idle()
                return
        self.seen_at = time.time()
        self._lost_spoken = False
        self.last_tgt = tgt
        x, y, w, h = tgt['bbox']
        self.last_box = (x, y, w, h)
        # 用「头部关键点」而不是「身体框中心」算误差：
        # 身体框会被手臂、背包、侧身拉偏，头部点才是脸真正该去的位置。
        # 有清晰正脸就用头点，否则用躯干中心。
        # 躯干中心还能顺手解决「人贴近只框到上半身时头点跑到画面外、
        # 俯仰一路顶到 107° 对着天花板」的老问题。
        cx, cy = tgt.get('aim') or tgt['head']
        cx = min(max(cx, 0.0), float(W - 1))
        cy = min(max(cy, 0.0), float(H - 1))
        self.lock_c = (cx, cy)
        ex, ey = cx - W / 2.0, cy - H / 2.0
        # 关键点逐帧抖动很大（头顶/眼睛各点轮换会跳几像素），
        # 直接喂给云台就是持续的小猛抽。一阶低通压掉高频，保留趋势。
        a_sm = 0.45
        self.ex_f = ex if self.ex_f is None else a_sm * ex + (1 - a_sm) * self.ex_f
        self.ey_f = ey if self.ey_f is None else a_sm * ey + (1 - a_sm) * self.ey_f
        ex, ey = self.ex_f, self.ey_f

        # 检测只有 3~5Hz，误差天生滞后半帧。用误差变化率外推 0.25s，
        # 让「一次规划」的终点更接近人真正所在的角度，少走回头路。
        # 只在明显偏离时才预测，且限幅，避免人停住时冲过头。
        now_p = time.time()
        dt_p = now_p - getattr(self, '_ex_t', now_p)
        lead = 0.0
        if 0.05 < dt_p < 1.0 and getattr(self, '_ex_prev', None) is not None \
                and abs(ex) > self.deadband * 1.5:
            rate = (ex - self._ex_prev) / dt_p
            lead = max(-60.0, min(60.0, rate * 0.35))
        self._ex_prev, self._ex_t = ex, now_p

        # 迟滞带：进入要 > deadband，退出要 < deadband*0.5
        # 不然误差卡在临界值时，头会在两个目标之间来回摆
        if abs(ex) > self.deadband:
            self._yaw_act = True
        elif abs(ex) < self.deadband * 0.5:
            self._yaw_act = False
        self.deadband_y = int(self.deadband * 1.5)
        if abs(ey) > self.deadband_y:
            self._pitch_act = True
        elif abs(ey) < self.deadband_y * 0.5:
            self._pitch_act = False
        if getattr(self, '_yaw_act', False):
            self.yaw_m.set_goal(YAW_MID + (ex + lead) * self.g_yaw)
        if getattr(self, '_pitch_act', False):
            self.pitch_m.set_goal(PITCH_MID + ey * self.g_pitch)

        if not tgt.get('face', True):
            text_suffix = '·背影无面部'
        else:
            text_suffix = ''
        if abs(ex) <= self.deadband and abs(ey) <= self.deadband_y:
            direction, text = 'CENTER', '头部已居中' + text_suffix
        elif abs(ex) > abs(ey) * 0.8:
            direction = 'RIGHT' if ex > 0 else 'LEFT'
            s = '右' if ex > 0 else '左'
            text = '头偏%s → 颈向%s转 %.0f°%s' % (s, s, abs(ex) * abs(self.g_yaw),
                                                  text_suffix)
        else:
            direction = 'DOWN' if ey > 0 else 'UP'
            s = '下' if ey > 0 else '上'
            text = '头偏%s → 仰俯%s %.0f°%s' % (s, s, abs(ey) * abs(self.g_pitch),
                                               text_suffix)

        # 超出行程判定。
        # 关键：不能用「目标角度超限」触发 —— 目标角超限但头转到限位后剩下的误差
        # 如果还在死区内，根本不需要身体转。只有「行程用满 + 死区」还盖不住才转。
        # 精确算「头转到限位后还差多少像素」，不再拿「目标角超限」拍脑袋。
        # g_yaw 是负的（人脸偏右 ex>0 -> 目标角 < 90 -> 头向右转），
        # 因此 残差像素 = 角度残差 / g_yaw，符号与 ex 一致（正 = 人还在画面右边）。
        #
        # 原来这里方向是反的：人在右边、头已顶到右限位，却让车体左转，
        # 结果越转人越偏，直接跑出视野。
        # 距离先算出来，用于「太近不许叫车体」的门槛。
        # 人贴到 1.2m 内时，头到限位只是因为他站得太近/太偏，
        # 车体一转就会扫到人，且近距离下角度误差被放大，必须禁掉。
        dist = FOCAL * PERSON_H / max(1.0, h)

        need_base = None
        tgt_yaw = YAW_MID + ex * self.g_yaw
        clamped = max(YAW_RANGE[0], min(YAW_RANGE[1], tgt_yaw))
        gs = self.g_yaw if abs(self.g_yaw) > 1e-3 else -0.21
        resid_px = (tgt_yaw - clamped) / gs
        if dist >= 1.20 and resid_px > self.deadband:
            need_base = 'TURN_RIGHT'          # 人在右、头到右限位 -> 车体向右转
            text += '（右行程用满仍差 %.0fpx，需车体右转）' % resid_px
        elif dist >= 1.20 and resid_px < -self.deadband:
            need_base = 'TURN_LEFT'
            text += '（左行程用满仍差 %.0fpx，需车体左转）' % (-resid_px)

        # 距离：单目身高公式，只用于显示 / 日志（已在上面算过）。
        # 真正的安全判断用 body_turn 里的双目测距，别拿这个当依据。
        self._emit(direction, text, ex, ey, dist, (x, y, w, h), need_base, W, H,
                   head=tgt['head'], face=tgt.get('face'),
                   face_conf=tgt.get('face_conf'), eye_px=tgt.get('eye_px'),
                   src=tgt.get('src'), aim=tgt.get('aim'),
                   body_conf=tgt.get('body_conf'), tid=tgt.get('tid'))

    # 找人的扫描序列：右 -> 左 -> 右 -> 回中
    SCAN_AMP = 18.0       # 度，软限位 70~110，留 2° 余量
    SCAN_DWELL = 1.4      # 每个位置停 1.4 秒（检测 2.5fps，至少要 3 帧才能看准）

    def _idle(self):
        """没目标：先原地左右找，找完还找不到才回中。

        之前的做法是 3 秒后直接回中 —— 人只是转身或走过一根柱子，
        云台就自己放弃并把头摆正，看起来像「跟丢了就不管了」。
        改成：原地不动（车体不转），头在 ±18° 内扫三个位置，覆盖约 2 米宽。
        """
        lost = time.time() - self.seen_at
        if lost <= 1.5:
            return
        k = int((lost - 1.5) / self.SCAN_DWELL)
        seq = (1.0, -1.0, 1.0)          # 右、左、右
        if k < len(seq):
            ang = YAW_MID + seq[k] * self.SCAN_AMP
            if abs(self.yaw_m.goal - ang) > 0.5:
                self.yaw_m.set_goal(ang)
                self.get_logger().warn('找人：头扫向 %.0f°（第 %d 位）' % (ang, k + 1))
            if abs(self.pitch_m.goal - PITCH_MID) > 0.5:
                self.pitch_m.set_goal(PITCH_MID)
        else:
            if abs(self.yaw_m.goal - YAW_MID) > 0.5 or abs(self.pitch_m.goal - PITCH_MID) > 0.5:
                self.yaw_m.set_goal(YAW_MID)
                self.pitch_m.set_goal(PITCH_MID)
                self.get_logger().warn('找人结束，回中')
        if time.time() - getattr(self, '_lost_emit', 0) > 1.5:
            self._emit('LOST', '没看到人', 0, 0, 0, None, None)
            self._lost_emit = time.time()

    # ---------- 输出 ----------
    def _nearest_person(self, W=None, H=None):
        """画面里所有被检测到的人里，最近的那个有多远。

        为什么要单独算：追视是「锁定优先」，只跟锁定的那一个人；
        但安全闸必须看「最近的人」。两个人一起出现时，挡在机器人
        正前方的第三人可能不是被锁目标，只按目标测距会直接撞上去。
        这里包含被锁目标本人，所以取 min 即可。
        """
        W = W or self.W
        H = H or self.H
        if not W or not H or not self.dets:
            return None
        best = None
        for d in self.dets:
            try:
                bx, by, bw, bh = d['bbox']
            except Exception:
                continue
            if bh < 40:
                continue
            # 超大框通常是毛绒/背景误检，会把「最近距离」拉到 0.6m 以下，
            # 造成机器人永远不走。带可信躯干关键点的大框（人贴到镜头）例外。
            if bw * bh > 0.60 * W * H and not d.get('body_ok'):
                continue
            dd = FOCAL * PERSON_H / max(bh, 1)
            if by + bh >= 0.90 * H:
                dd = min(dd, 1.6)
            if best is None or dd < best:
                best = dd
        return best

    def _emit(self, direction, text, ex, ey, dist, bbox, need_base=None, W=0, H=0,
              head=None, face=None, face_conf=None, eye_px=None,
              src=None, aim=None, body_conf=None, tid=None):
        msg = {
            'stamp': round(time.time(), 3),
            # track_id 交给跟随层判断「锁的人换了」。
            # 追视是锁定优先，人走开后它会去锁背景里的别人，
            # 只看 direction 永远不会变成 LOST，跟随层就一直在跟别人走。
            'track_id': tid,
            'direction': direction,
            'text': text,
            'err_x_px': round(float(ex), 1),
            'err_y_px': round(float(ey), 1),
            'yaw_deg': round(self.yaw_m.cur, 1),
            'pitch_deg': round(self.pitch_m.cur, 1),
            'yaw_goal': round(self.yaw_m.goal, 1),
            'pitch_goal': round(self.pitch_m.goal, 1),
            'distance_m': round(dist, 2) if dist else None,
            'bbox': list(bbox) if bbox else None,
            'bbox_h_px': int(bbox[3]) if bbox else None,
            'bbox_bottom_px': int(bbox[1] + bbox[3]) if bbox else None,
            'need_base': need_base,
            'enable_base': self.enable_base,
            'head_px': [round(head[0], 1), round(head[1], 1)] if head else None,
            # face = 用清晰正脸锁定（对视场景）；body = 用躯干锁定（背影跟随）
            'target_src': src,
            'aim_px': [round(aim[0], 1), round(aim[1], 1)] if aim else None,
            'body_conf': round(body_conf, 3) if body_conf is not None else None,
            'n_face_targets': getattr(self, 'n_face_t', 0),
            'n_body_targets': getattr(self, 'n_body_t', 0),
            'face_visible': face,
            'dist_est_m': round(FOCAL * PERSON_H / max(bbox[3], 1), 2) if bbox else None,
            'n_far_ignored': getattr(self, 'n_far', 0),
            'n_noface': getattr(self, 'n_noface', 0),
            'n_blur': getattr(self, 'n_blur', 0),
            'eye_px': round(eye_px, 1) if eye_px else None,
            'face_conf': round(face_conf, 3) if face_conf is not None else None,
        }
        self.pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))
        # ---- 广播契约 /perception/gaze ----
        err_deg = round(math.degrees(math.atan2(float(ex), FOCAL)), 1)
        yaw_now = float(msg['yaw_deg'])
        gaze = {
            'stamp': msg['stamp'],
            'locked': direction != 'LOST',
            'src': src,
            'err_x': msg['err_x_px'],
            'err_y': msg['err_y_px'],
            # 角度：err_deg = 人偏离镜头光轴多少度（+ 右 / - 左），
            # yaw_* 是脖子舵机的绝对角度，room_* 是左右还能转多少度
            'err_deg': err_deg,
            'fov_h_deg': round(2.0 * math.degrees(math.atan2(W / 2.0, FOCAL)), 1) if W else None,
            'yaw_cmd': msg['yaw_goal'],      # 头部要转到的角度（绝对）
            'pitch_cmd': msg['pitch_goal'],
            'yaw_now': msg['yaw_deg'],
            'pitch_now': msg['pitch_deg'],
            'yaw_room_deg': [round(yaw_now - YAW_RANGE[0], 1), round(YAW_RANGE[1] - yaw_now, 1)],
            'at_yaw_limit': bool(yaw_now <= YAW_RANGE[0] + 1.0 or yaw_now >= YAW_RANGE[1] - 1.0),
            'dist_m': msg['distance_m'],
            'need_base': need_base,
        }
        self.pub_gaze.publish(String(data=json.dumps(gaze, ensure_ascii=False)))
        # ---- 广播契约 /perception/range ----
        # dist_m 是「被锁目标」的距离（跟随用）；
        # nearest_m 是「画面里最近的人」的距离（安全闸用，可能不是同一个人）。
        # 立体视差在本场地不可用，先如实标注 source=mono。
        rng = {
            'stamp': msg['stamp'],
            'dist_m': round(dist, 2) if dist else None,
            'nearest_m': (lambda v: round(v, 2) if v else None)(self._nearest_person(W, H)),
            'source': 'mono',
            'method': 'bbox_height',
            'valid': bool(dist) and 0.3 < dist < 6.0,
            'bbox_h_px': int(bbox[3]) if bbox else None,
            'src': src,
        }
        self.pub_range.publish(String(data=json.dumps(rng, ensure_ascii=False)))
        if direction != self._last_dir:
            self.get_logger().warn('%s | yaw %.0f→%.0f  pitch %.0f→%.0f  %.2fm'
                                   % (text, self.yaw_m.cur, self.yaw_m.goal,
                                      self.pitch_m.cur, self.pitch_m.goal, dist or 0))
            self._last_dir = direction
        self.last_target = msg
        if self.pub_img is not None and self.last_msg is not None and W and H:
            self._overlay(msg, W, H)

    def _overlay(self, msg, W, H):
        """2Hz 低开销叠加：0.65 缩略 + PIL 中文。"""
        now = time.time()
        if now - self._ov_last < 0.5:
            return
        self._ov_last = now
        src = self.decode()
        if src is None:
            return
        sc = 0.65
        im = cv2.resize(src, None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST)
        h, w = im.shape[:2]
        cx, cy = w // 2, h // 2
        cv2.line(im, (cx, 0), (cx, h), (0, 255, 255), 1)
        cv2.line(im, (0, cy), (w, cy), (0, 255, 255), 1)
        cv2.circle(im, (cx, cy), int(self.deadband * sc), (0, 255, 255), 1)
        if msg.get('bbox'):
            x, y, bw, bh = [int(v * sc) for v in msg['bbox']]
            if not msg.get('face_visible'):
                col = (0, 0, 255)          # 没有脸：红框，一眼看出不是人脸
            elif msg['direction'] == 'CENTER':
                col = (0, 255, 0)
            else:
                col = (0, 165, 255)
            cv2.rectangle(im, (x, y), (x + bw, y + bh), col, 2)
            hp = msg.get('head_px')
            if hp:
                hx, hy = int(hp[0] * sc), int(hp[1] * sc)
                hc = (0, 255, 0) if msg.get('face_visible') else (0, 0, 255)
                cv2.circle(im, (hx, hy), 7, hc, -1)
                cv2.circle(im, (hx, hy), 10, (255, 255, 255), 1)
                cv2.arrowedLine(im, (cx, cy), (hx, hy), (0, 0, 255), 2,
                                tipLength=0.18)
        bar = np.zeros((54, w, 3), np.uint8)
        pil = PILImage.fromarray(bar[:, :, ::-1])
        d = ImageDraw.Draw(pil)
        d.text((6, 4), msg['text'][:30], font=self.font, fill=(0, 255, 0))
        d.text((6, 28), 'yaw %.0f>%.0f  pitch %.0f>%.0f  %s' %
               (msg['yaw_deg'], msg['yaw_goal'], msg['pitch_deg'],
                msg['pitch_goal'], ('%.2fm' % msg['distance_m']) if msg['distance_m'] else '--'),
               font=self.font, fill=(230, 230, 230))
        bar = np.array(pil)[:, :, ::-1]
        im = np.vstack([im, bar])
        hh, ww = im.shape[:2]
        out = Image()
        out.height, out.width = hh, ww
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = ww * 3
        out.data = array('B', im.tobytes())
        self.pub_img.publish(out)


class StallWatchdog(threading.Thread):
    """盯 tick 心跳。卡住就先把所有线程栈打出来，再不恢复就自杀让 supervisor 重启。

    为什么要这个：实测 face_center 跑到 yaw 撞右限位(70°)之后，
    整个执行器主线程卡死在 futex 上，/perception/face_center 彻底停发，
    表现就是「头不动了、追视功能没了」，但进程还在、CPU 还在占。
    比赛现场没人有空 ssh 进来重启，所以让它自己发现、自己恢复。
    """

    def __init__(self, node, stall_s=4.0, kill_s=12.0):
        super().__init__(daemon=True)
        self.node = node
        self.stall_s = stall_s
        self.kill_s = kill_s
        self.dumped = False
        self.start()

    def run(self):
        while True:
            time.sleep(1.0)
            ts = getattr(self.node, 'tick_ts', 0.0)
            if ts <= 0:
                continue
            lag = time.time() - ts
            if lag < self.stall_s:
                self.dumped = False
                continue
            if not self.dumped:
                self.dumped = True
                try:
                    self.node.get_logger().error(
                        '!! tick 卡住 %.1fs，dump 所有线程栈' % lag)
                except Exception:
                    pass
                faulthandler.dump_traceback()
            if lag > self.kill_s:
                try:
                    self.node.get_logger().error(
                        '!! tick 卡死 %.1fs 无法恢复，主动退出等 supervisor 重启' % lag)
                except Exception:
                    pass
                os._exit(9)


def main():
    # SIGUSR1 手动 dump：kill -USR1 <pid> 就能看所有线程卡在哪
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    rclpy.init()
    n = FaceCenter()
    n.tick_ts = time.time()
    StallWatchdog(n)
    if bool(n.get_parameter('calibrate').value):
        n.calibrate()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.yaw_m.set_goal(YAW_MID)
        n.pitch_m.set_goal(PITCH_MID)
        time.sleep(3.0)
        n.yaw_m.stop(); n.pitch_m.stop()
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
