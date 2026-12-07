# -*- coding: utf-8 -*-
"""gesture_det.py —— 用自己的几何规则判 OK / 手掌，不依赖官方手势模型。

输入：/hobot_hand_lmk_detection（21 个手部关键点）
输出：/perception/gesture_event  {stamp,name,action,conf,cx,cy,w,h}

为什么自己判：官方 hand_gesture_detection 要额外加载两个模型、且在这块板子上
95°C 时抢算力，实测只出「hand lmk size: 1」不出类别。21 个点已经在手，
OK 手势就是「拇指尖贴食指尖 + 其余三指伸直」，几何判定足够稳。

判定规则（归一化到手掌尺度，抗远近）：
  scale = 最大边(bbox) 或 腕(0)到中指根(9)距离 ×2
  OK   : d(4,8)/scale < 0.42 且 中/无名/小指 至少两指伸直
  PALM : 食/中/无名/小指 至少三指伸直 且 d(4,8)/scale >= 0.45
  STOP : PALM 且 掌心 y < 肩线（肩线由脸框推算，手举过肩即可，不必过顶）
  注意：现场实测张开的手掌 gap 只有 0.27~0.45，阈值尚未用真人标定，测试时看日志。
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String

try:
    from ai_msgs.msg import PerceptionTargets
except Exception:
    PerceptionTargets = None

try:
    import voice as voice_mod
except Exception:
    voice_mod = None

# 21 点索引：0 腕；1-4 拇指；5-8 食指；9-12 中指；13-16 无名；17-20 小指
TIP = {'thumb': 4, 'index': 8, 'middle': 12, 'ring': 16, 'pinky': 20}
PIP = {'thumb': 3, 'index': 6, 'middle': 10, 'ring': 14, 'pinky': 18}


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


class GestureDet(Node):
    HOLD_N = 4          # 连续 4 帧才算数
    COOLDOWN = 2.0

    def __init__(self):
        super().__init__('gesture_det')
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(String, '/perception/gesture_event', qos)
        # 过肩阈值（兜底）：同一条消息里没有脸框时，才用画面高度比例硬判。
        # 正常情况用脸框推肩线：肩线 ≈ 脸框底 + 0.45 个脸高。
        self.declare_parameter('over_shoulder_y', 0.58)
        self.over_shoulder_y = float(self.get_parameter('over_shoulder_y').value)
        self.declare_parameter('shoulder_from_face', 1.45)   # 肩线 = face_y + k*face_h
        self.shoulder_k = float(self.get_parameter('shoulder_from_face').value)
        self.voice = voice_mod.Voice('gesture') if voice_mod else None
        if voice_mod:
            self.pub_speech = self.create_publisher(String, '/perception/speech', qos)
            voice_mod.bind_sink(lambda t: self.pub_speech.publish(String(
                data=json.dumps({'stamp': round(time.time(), 3), 'tag': 'gesture',
                                 'text': t}, ensure_ascii=False))))
        self.create_subscription(PerceptionTargets, '/hobot_hand_lmk_detection',
                                 self.on_msg, qos)
        self.last_raw = None
        self.cand = None
        self.cand_n = 0
        self.last_fire = {}
        self.n = 0
        self.get_logger().info('gesture_det up')

    # ---------- 取 21 点 ----------
    @staticmethod
    def _points(t):
        best = []
        for p in t.points:
            if len(p.point) >= 21 and len(p.point) > len(best):
                best = [(q.x, q.y) for q in p.point[:21]]
        return best

    @staticmethod
    def _bbox(t, pts):
        # 优先手部 ROI；同一条消息里还会带人脸 ROI，拿错了尺寸会差一倍
        for r in t.rois:
            if 'hand' in (r.type or '').lower() and r.rect.width > 0:
                return (r.rect.x_offset, r.rect.y_offset, r.rect.width, r.rect.height)
        for r in t.rois:
            if r.rect.width > 0 and r.rect.height > 0:
                return (r.rect.x_offset, r.rect.y_offset, r.rect.width, r.rect.height)
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        return (min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys))

    def classify(self, pts, bbox):
        """返回 (name, conf, info) 或 (None, 0.0, info)。"""
        w, h = bbox[2], bbox[3]
        scale = max(w, h, 20.0)
        wrist = pts[0]
        # 每根手指是否伸直：指尖离腕 > 指根离腕 * 1.15
        ext = {}
        for k in TIP:
            ext[k] = dist(pts[TIP[k]], wrist) > dist(pts[PIP[k]], wrist) * 1.15
        # 手掌张开尺度：拇指尖到小指尖
        palm_span = dist(pts[4], pts[20]) / scale
        ok_gap = dist(pts[4], pts[8]) / scale

        # 点塌陷检测：手太小或遮挡时 21 个点会挤成一团，
        # 这时 gap 会算成 0.00，误判成 OK 手势。要求点分布铺开。
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        spread = (max(xs) - min(xs) + max(ys) - min(ys)) / max(scale, 1.0)
        n_far = sum(1 for k in ('middle', 'ring', 'pinky') if ext[k])
        info = {'ok_gap': round(ok_gap, 2), 'span': round(palm_span, 2),
                'spread': round(spread, 2),
                'n_far': n_far, 'ext': ''.join('1' if ext[k] else '0'
                                               for k in ('thumb', 'index', 'middle', 'ring', 'pinky'))}
        if 0.05 <= ok_gap < 0.42 and n_far >= 2 and spread > 0.55:
            conf = max(0.0, min(1.0, (0.42 - ok_gap) / 0.42))
            return 'ok', round(0.55 + 0.45 * conf, 2), info
        four = sum(1 for k in ('index', 'middle', 'ring', 'pinky') if ext[k])
        # 手掌（停止手势）：至少三指伸直，且拇指与食指明显分开。
        # 原规则要求「四指全伸直 + 拇指尖到小指尖 > 0.90 倍 bbox 长边」，
        # 实测举高手时 bbox 把小臂一起框进去，这个比值最高只到 0.82，
        # 等于永远判不出来，手掌过肩停止因此一次都没触发过。
        # 改成：3 指以上伸直，且 ok_gap 明显大于 OK 手势的上限 0.42，
        # 这样张开的手掌能判出来，同时不会把 OK 手势误判成手掌。
        if four >= 3 and ok_gap >= 0.45:
            return 'palm', 0.8, info
        return None, 0.0, info

    def on_msg(self, msg):
        self.n += 1
        if not msg.targets:
            return
        # 一条消息里可能同时有 face / hand 多个 target，
        # 必须挑「带 21 个手部关键点」的那个，不能盲取 targets[0]
        pts, bbox = [], None
        face_box = None
        for t in msg.targets:
            # 顺手捞脸框：用来推肩线高度（过肩判定的参照物）
            if face_box is None:
                for r in t.rois:
                    if 'face' in (r.type or '').lower() and r.rect.width > 0:
                        face_box = (r.rect.x_offset, r.rect.y_offset,
                                    r.rect.width, r.rect.height)
                        break
            cand = self._points(t)
            if len(cand) < 21:
                continue
            box = self._bbox(t, cand)
            if box[2] < 46 or box[3] < 46:    # 手太小 = 太远，不判
                continue
            if len(cand) > len(pts):
                pts, bbox = cand, box
        if not pts:
            return
        H = 640.0                              # 正立图高
        # 肩线：0.7m 时人只到胸口，1.5m 时全身都在，硬比例必然两头错，
        # 所以优先用脸框推；没有脸框才退回画面高度比例
        if face_box and face_box[3] > 30:
            shoulder_y = face_box[1] + self.shoulder_k * face_box[3]
        else:
            shoulder_y = self.over_shoulder_y * H
        name, conf, info = self.classify(pts, bbox)
        now_dbg = time.time()
        if now_dbg - getattr(self, '_dbg_at', 0) > 2.0:
            self._dbg_at = now_dbg
            self.get_logger().warn(
                '手 bbox=%dx%d 掌心y=%.0f 腕y=%.0f 肩线=%.0f(%s) gap=%s span=%s ext=%s -> %s' % (
                    bbox[2], bbox[3],
                    sum(pts[i][1] for i in (0, 5, 9, 13, 17)) / 5.0, pts[0][1],
                    shoulder_y, 'face' if face_box else 'ratio',
                    info['ok_gap'], info['span'], info['ext'], name or '-'))
        key = name or ''
        if key == self.last_raw:
            self.cand = name
            self.cand_n += 1
        else:
            self.last_raw = key
            self.cand = name
            self.cand_n = 1
        if not name or self.cand_n < self.HOLD_N:
            return
        now = time.time()
        if now - self.last_fire.get(name, 0) < self.COOLDOWN:
            return
        self.last_fire[name] = now

        cx = bbox[0] + bbox[2] / 2.0
        cy = bbox[1] + bbox[3] / 2.0
        action = 'start' if name == 'ok' else 'stop'
        # 过肩判定：看掌心（腕 + 四个掌指关节的平均高度）是否高于肩线。
        # bbox 可能把小臂一起框进来，中心会被小臂拖到肩线以下，
        # 用关键点算掌心位置比 bbox 中心更准。
        palm_y = sum(pts[i][1] for i in (0, 5, 9, 13, 17)) / 5.0
        over_shoulder = bool(palm_y < shoulder_y)
        ev = {
            'stamp': round(now, 3),
            'name': name,
            'action': action,
            'conf': conf,
            'cx': round(cx, 1),
            'cy': round(cy, 1),
            'w': round(bbox[2], 1),
            'h': round(bbox[3], 1),
            'over_shoulder': bool(over_shoulder),
        }
        self.pub.publish(String(data=json.dumps(ev, ensure_ascii=False)))
        self.get_logger().warn(
            '手势 %s conf=%.2f 掌心y=%.0f 肩线=%.0f(%s) gap=%s ext=%s 过肩=%s' % (
                name, conf, palm_y, shoulder_y, 'face' if face_box else 'ratio',
                info['ok_gap'], info['ext'], over_shoulder))
        if self.voice and name == 'ok':
            self.voice.say_key('gesture_ok', dedup=4.0)


def main():
    rclpy.init()
    n = GestureDet()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
