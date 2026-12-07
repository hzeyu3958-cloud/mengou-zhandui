# -*- coding: utf-8 -*-
"""sim_test.py —— 不依赖相机/真人的链路回归。

停掉 perception_stack（相机、检测、追视全部下线），只留广播节点，
然后直接灌数据，逐条断言三个决策出口和 follow_cmd 状态机。

跑法（干跑 + 静音，不会动底盘、不会出声）：
  sudo systemctl stop perception_stack
  PERCEPTION_MUTE=1 DRY_RUN=true bash bus_up.sh
  source /opt/tros/humble/setup.bash
  PERCEPTION_MUTE=1 python3 sim_test.py
  bash stop_all.sh
"""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

ok_n = 0
bad_n = 0


def check(name, cond, detail=''):
    global ok_n, bad_n
    if cond:
        ok_n += 1
        print('PASS  %-32s %s' % (name, detail), flush=True)
    else:
        bad_n += 1
        print('FAIL  %-32s %s' % (name, detail), flush=True)


class Sim(Node):
    def __init__(self):
        super().__init__('sim_test')
        q = 10
        self.p_face = self.create_publisher(String, '/perception/face_center', q)
        self.p_rng = self.create_publisher(String, '/perception/range', q)
        self.p_gest = self.create_publisher(String, '/perception/gesture_event', q)
        self.vf = None
        self.fs = None
        self.vl = None
        self.fc = None
        self.create_subscription(String, '/vision/follow',
                                 lambda m: setattr(self, 'vf', json.loads(m.data)), q)
        self.create_subscription(String, '/vision/front_safe',
                                 lambda m: setattr(self, 'fs', json.loads(m.data)), q)
        self.create_subscription(String, '/vision/face_location',
                                 lambda m: setattr(self, 'vl', json.loads(m.data)), q)
        self.create_subscription(String, '/perception/follow_cmd',
                                 lambda m: setattr(self, 'fc', json.loads(m.data)), q)

    def spin_for(self, sec, face=None, rng=None, rate=10.0):
        """边转边按固定频率灌数据，sec 秒。"""
        end = time.time() + sec
        dt = 1.0 / rate
        while time.time() < end:
            if face is not None:
                self.p_face.publish(String(data=json.dumps(face)))
            if rng is not None:
                self.p_rng.publish(String(data=json.dumps(rng)))
            rclpy.spin_once(self, timeout_sec=dt)

    def wait(self, fn, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            if fn():
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return fn()


def main():
    rclpy.init()
    n = Sim()
    n.spin_for(2.5)          # 空跑，等 vision_out 的定时器建立基线

    # A 失效兜底：没有相机/测距时三个出口必须是「停 / 不安全 / 没找到」
    check('A1 无数据 follow=stop', n.vf is not None and n.vf['cmd'] == 'stop',
          str(n.vf))
    check('A2 无数据 front_safe 不安全', n.fs is not None and n.fs['safe'] is False
          and n.fs['reason'] == 'unknown', str(n.fs))
    check('A3 无数据 face_location found=false',
          n.vl is not None and n.vl['found'] is False, str(n.vl))

    # B OK 手势 -> 进入 FOLLOW（距离还没给，应该是 waiting/stop，不能 forward）
    n.p_gest.publish(String(data=json.dumps(
        {'name': 'ok', 'action': 'start', 'conf': 0.9, 'cx': 270, 'cy': 300,
         'w': 100, 'h': 100, 'over_shoulder': False})))
    got = n.wait(lambda: n.fc is not None and n.fc.get('mode') == 'FOLLOW', 3.0)
    check('B1 OK 手势进入 FOLLOW', got, str(n.fc))
    n.spin_for(1.0)
    check('B2 无距离时不给 forward',
          n.vf is not None and n.vf['cmd'] == 'stop', str(n.vf))

    # C 1.8m 锁定 -> forward，速度 0.30，front_safe 安全
    face18 = {'stamp': 1, 'direction': 'CENTER', 'distance_m': 1.8, 'locked': True}
    rng18 = {'dist_m': 1.8, 'src': 'body', 'valid': True}
    n.spin_for(2.5, face=face18, rng=rng18)
    check('C1 follow=forward', n.vf is not None and n.vf['cmd'] == 'forward', str(n.vf))
    check('C2 speed≈0.30', n.vf is not None and abs(n.vf['speed'] - 0.30) < 0.03,
          'speed=%s' % (n.vf or {}).get('speed'))
    check('C3 front_safe=true', n.fs is not None and n.fs['safe'] is True, str(n.fs))

    # D 0.85m -> 近距：不安全 + 停止前进（reason=near）
    face085 = {'stamp': 2, 'direction': 'CENTER', 'distance_m': 0.85, 'locked': True}
    rng085 = {'dist_m': 0.85, 'src': 'body', 'valid': True}
    n.spin_for(2.0, face=face085, rng=rng085)
    check('D1 front_safe=false(near)', n.fs is not None and n.fs['safe'] is False
          and n.fs['reason'] == 'near', str(n.fs))
    check('D2 follow=stop(near)', n.vf is not None and n.vf['cmd'] == 'stop'
          and n.vf['reason'] == 'near', str(n.vf))

    # E 3.5m 超远 -> stop(far)，但 front_safe 仍算安全
    face35 = {'stamp': 3, 'direction': 'CENTER', 'distance_m': 3.5, 'locked': True}
    rng35 = {'dist_m': 3.5, 'src': 'body', 'valid': True}
    n.spin_for(2.0, face=face35, rng=rng35)
    check('E1 follow=stop(far)', n.vf is not None and n.vf['reason'] == 'far', str(n.vf))
    check('E2 远端 safe=true', n.fs is not None and n.fs['safe'] is True, str(n.fs))

    # F 手掌过肩 -> 退出 FOLLOW
    n.p_gest.publish(String(data=json.dumps(
        {'name': 'palm', 'action': 'stop', 'conf': 0.8, 'cx': 300, 'cy': 180,
         'w': 100, 'h': 100, 'over_shoulder': True})))
    got = n.wait(lambda: n.fc is not None and n.fc.get('mode') == 'IDLE', 3.0)
    check('F1 手掌过肩退出 FOLLOW', got, str(n.fc))
    n.spin_for(1.0, face=face18, rng=rng18)
    check('F2 空闲时不 forward', n.vf is not None and n.vf['cmd'] == 'stop', str(n.vf))

    # H 跟随时锁定目标换人 -> 停止并退出 FOLLOW，不跟着新人继续走
    face_a = dict(face18, track_id=7)
    face_b = dict(face18, track_id=9)
    n.p_gest.publish(String(data=json.dumps(
        {'name': 'ok', 'action': 'start', 'conf': 0.9, 'cx': 270, 'cy': 300,
         'w': 100, 'h': 100, 'over_shoulder': False})))
    n.spin_for(2.5, face=face_a, rng=rng18)
    check('H1 重新比 OK 后 forward', n.vf is not None and n.vf['cmd'] == 'forward', str(n.vf))
    n.p_face.publish(String(data=json.dumps(face_b)))   # 只发一帧跟踪号抖动
    rclpy.spin_once(n, timeout_sec=0.15)
    n.spin_for(1.0, face=face_a, rng=rng18)
    check('H2 单帧抖动不退出', n.fc is not None and n.fc.get('mode') == 'FOLLOW'
          and n.vf is not None and n.vf['cmd'] == 'forward', str(n.fc))
    n.spin_for(2.0, face=face_b, rng=rng18)     # 锁定目标换成了另一个人
    check('H3 换人后退出 FOLLOW', n.fc is not None and n.fc.get('mode') == 'IDLE', str(n.fc))
    n.spin_for(2.0, face=face_b, rng=rng18)
    check('H4 不跟着新人走', n.vf is not None and n.vf['cmd'] == 'stop', str(n.vf))

    # G 数据断流 -> 失效兜底（front_safe unknown / face 未找到）
    n.spin_for(3.0)
    check('G1 断流 front_safe=unknown', n.fs is not None and n.fs['safe'] is False
          and n.fs['reason'] == 'unknown', str(n.fs))
    check('G2 断流 face_location found=false',
          n.vl is not None and n.vl['found'] is False, str(n.vl))

    print('\n==== %d PASS / %d FAIL ====' % (ok_n, bad_n), flush=True)


if __name__ == '__main__':
    main()
