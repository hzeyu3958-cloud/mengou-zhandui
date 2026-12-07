# -*- coding: utf-8 -*-
"""follow_cmd.py —— 跟随判定节点：只输出「前进 / 停止」+ 建议速度。

职责边界（重要）：
  * 本节点不直接控底盘，只往 /perception/follow_cmd 广播决定；
  * 真正动轮子的只有 action_bridge.py（且只调 custom/walk），出事好定位；
  * 追视（头部）完全由 face_center 负责，这里只读它的结果，不干预。

状态机：
  IDLE --OK手势--> FOLLOW --手掌过肩--> IDLE
                    |-- 距离 <1.0m --> STOP_NEAR（只停前进，追视继续）
                    |-- 丢人 >2.5s --> 停前进（原地不动，头自己扫）
                    |-- 锁定目标换人 --> 停止并退出 FOLLOW
                    |-- 距离 >3.2m --> 停前进（太远不追）

输出示例：
  {"mode":"FOLLOW","cmd":"forward","speed":0.32,"reason":"track","dist_m":1.82}
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

try:
    import voice as voice_mod
except Exception:
    voice_mod = None

NEAR_STOP_M = 1.00      # 近于此只停前进
FAR_STOP_M = 3.20       # 远于此放弃前进（人跑远了先不追）
LOST_STOP_S = 2.50      # 丢多久算丢
# 「我跟着你呢」原本 10 秒一次，实测 20 分钟刷了 170 次，
# 把「我们可以出发啦」「好，我停下了」这些关键台词全盖住，
# 听感上就是"手势没触发语音"。放宽到 25 秒。
KEEP_VOICE_S = 25.0
SPEED_MIN, SPEED_MAX = 0.25, 0.50
SWEET_M = 1.60          # 期望跟车距离


class FollowCmd(Node):
    def __init__(self):
        super().__init__('follow_cmd')
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(String, '/perception/follow_cmd', qos)
        self.create_subscription(String, '/perception/gesture_event', self.on_gesture, qos)
        self.create_subscription(String, '/perception/face_center', self.on_target, qos)

        self.voice = voice_mod.Voice('follow') if voice_mod else None
        if voice_mod:
            self.pub_speech = self.create_publisher(String, '/perception/speech', qos)
            voice_mod.bind_sink(lambda t: self.pub_speech.publish(String(
                data=json.dumps({'stamp': round(time.time(), 3), 'tag': 'follow',
                                 'text': t}, ensure_ascii=False))))
        self.mode = 'IDLE'
        self.target = None
        self.target_at = 0.0
        self.last_voice_keep = 0.0
        self.last_reason = None
        self.n_lost = 0
        self._lost_said = False
        self.lock_tid = None
        self.n_tid_change = 0
        self.create_timer(0.1, self.tick)
        self.get_logger().info('follow_cmd up  (只广播指令，不动底盘)')

    def on_gesture(self, msg):
        try:
            ev = json.loads(msg.data)
        except Exception:
            return
        name = ev.get('name')
        # 手掌举过肩 -> 停止跟随（只有真的举高才算，避免误触）
        if name == 'palm' and ev.get('over_shoulder') and self.mode == 'FOLLOW':
            self.mode = 'IDLE'
            self.get_logger().warn('手掌过肩 -> 退出 FOLLOW')
            if self.voice:
                self.voice.say_key('follow_stop', dedup=1.0)
            return
        if name != 'ok':
            return
        if self.mode == 'IDLE':
            # 进入跟随时认下当前锁的人；若刚丢过人（1 秒内没见过目标），
            # 就等下一帧出现的人作为跟随目标，避免拿旧身份去比对。
            if self.target is None or time.time() - self.target_at > 1.0:
                self.lock_tid = None
            self.n_tid_change = 0
            self._lost_said = False
            self.mode = 'FOLLOW'
            self.get_logger().warn('OK 手势 -> 进入 FOLLOW  跟踪号=%s' % self.lock_tid)
            if self.voice:
                self.voice.say_key('follow_start', dedup=1.0)
                self.last_voice_keep = time.time()

    def on_target(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if d.get('direction') == 'LOST':
            self.n_lost += 1
            return
        self.n_lost = 0
        tid = d.get('track_id')
        # 跟随时「锁的人换了」= 跟丢，必须停下并退出跟随。
        # 追视是锁定优先：人走开后它会转去锁背景里的别人，
        # 方向永远是 LOCK，靠 direction 判丢人永远判不出来。
        # 所以拿 track_id 认人：FOLLOW 期间 tid 变了就是原目标没了。
        if self.mode == 'FOLLOW':
            if (self.lock_tid is not None and tid is not None
                    and tid >= 0 and tid != self.lock_tid):
                self.n_tid_change += 1
                if self.n_tid_change >= 3:      # 连续 3 帧确认，避开单帧 track_id 抖动
                    self.get_logger().warn(
                        '锁定目标换人 %s -> %s，停止并退出 FOLLOW' % (self.lock_tid, tid))
                else:
                    return
                # 关键：不能把新人认成新目标接着走。
                # 画面里没有身份信息，分不清「原目标回来了」还是「换了个人」，
                # 所以只要换了人就停，想继续跟随必须重新比 OK 手势。
                self.mode = 'IDLE'
                self.lock_tid = tid
                self.n_tid_change = 0
                self.target = None
                self.target_at = 0.0
                self._lost_said = True
                if self.voice:
                    self.voice.say_key('follow_lost', dedup=2.0)
                return
            if self.n_tid_change:
                self.n_tid_change = 0
                return              # 单帧 tid 抖动，这帧不更新目标
        self.lock_tid = tid
        self._lost_said = False      # 重新看到人，允许下次丢人再播报
        self.target = d
        self.target_at = time.time()

    def tick(self):
        now = time.time()
        dist = None
        locked = (now - self.target_at) < 1.0 and self.target is not None
        if locked:
            dist = self.target.get('distance_m')

        cmd, speed, reason = 'stop', 0.0, 'idle'

        if self.mode == 'FOLLOW':
            if not locked and (now - self.target_at) > LOST_STOP_S:
                cmd, reason = 'stop', 'lost'
                # 只有「跟随模式下真的丢了」才说话；空闲时追视怎么丢都不出声
                if self.voice and not self._lost_said:
                    self._lost_said = True
                    self.voice.say_key('follow_lost', dedup=2.0)
            elif dist is not None and dist < NEAR_STOP_M:
                cmd, speed, reason = 'stop', 0.0, 'near'
                if self.voice:
                    self.voice.say_key('follow_near', dedup=8.0)
            elif dist is not None and dist > FAR_STOP_M:
                cmd, reason = 'stop', 'far'
            elif locked:
                self.mode = 'FOLLOW'
                speed = SPEED_MIN + (dist - SWEET_M) * 0.25
                speed = max(SPEED_MIN, min(SPEED_MAX, speed))
                cmd, reason = 'forward', 'track'
                if self.voice and now - self.last_voice_keep > KEEP_VOICE_S:
                    self.voice.say_key('follow_keep', dedup=6.0)
                    self.last_voice_keep = now
            else:
                cmd, reason = 'stop', 'waiting'

        if reason != self.last_reason:
            self.get_logger().warn('follow %s cmd=%s speed=%.2f dist=%s' % (
                self.mode, cmd, speed, ('%.2f' % dist) if dist else '-'))
            self.last_reason = reason

        out = {
            'stamp': round(now, 3),
            'mode': self.mode,
            'cmd': cmd,
            'speed': round(speed, 2),
            'reason': reason,
            'dist_m': round(dist, 2) if dist else None,
            'locked': bool(locked),
        }
        self.pub.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def stop_mode(self, why=''):
        if self.mode != 'IDLE':
            self.mode = 'IDLE'
            if self.voice:
                self.voice.say_key('follow_stop', dedup=1.0)


def main():
    rclpy.init()
    n = FollowCmd()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
