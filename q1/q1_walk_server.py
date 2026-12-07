#!/usr/bin/env python3
# Q1 走路控制服务：HTTP(8081) 收 走/停 → ROS2 发 /aima/mc/locomotion/velocity
# 适配 q1-sdk-v1.1.8.0/examples/python/mc_locomotion_velocity.py 的安全前置流程
import json
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node

from aimdk_msgs.msg import (CommonRequest, McLocomotionVelocity, MessageHeader,
                            RequestHeader, McPresetMotion)
from aimdk_msgs.srv import (GetCurrentInputSource, SetMcInputSource, SetMcMotion,
                            SetMcPresetMotion)

sys.path.insert(0, '/home/sunrise/doc/4-robot/q1-sdk-v1.1.8.0/examples/python')
try:
    from common.mc_action_switcher import McActionSwitchOptions, McActionSwitcher
    HAS_SWITCHER = True
except Exception as _e:
    HAS_SWITCHER = False
    SWITCHER_ERR = str(_e)

SERVICE_CALL_TIMEOUT_SEC = 3.0
MAX_RETRY_COUNT = 3
MIN_SPEED = 0.2
HTTP_PORT = 8081


class WalkControl(Node):
    def __init__(self):
        super().__init__('robot_head_walk_server')
        self.publisher = self.create_publisher(
            McLocomotionVelocity, '/aima/mc/locomotion/velocity', 10)
        self.set_client = self.create_client(
            SetMcInputSource, '/aimdk_5Fmsgs/srv/SetMcInputSource')
        self.get_client = self.create_client(
            GetCurrentInputSource, '/aimdk_5Fmsgs/srv/GetCurrentInputSource')
        self.motion_client = self.create_client(
            SetMcMotion, '/aimdk_5Fmsgs/srv/SetMcMotion')
        self.preset_client = self.create_client(
            SetMcPresetMotion, '/aimdk_5Fmsgs/srv/SetMcPresetMotion')
        self.forward_velocity = 0.0
        self.lateral_velocity = 0.0
        self.angular_velocity = 0.0
        self.timer = None
        self.command = None          # None / 'on' / 'off' / 'motion'
        self.pending = None          # ('on' 时待应用的速度三元组)
        self.pending_motion = None   # ('motion' 时待播放的动作名)
        self.pending_playfile = None # ('playfile' 时待播放的录制动作 .csv 路径)
        self.pending_preset = 0      # ('preset' 时待播放的预设动作编号)
        self.walking = False
        self.transitioning = False
        self.registered = False
        self.error = ''
        self.running = True
        self.estop = threading.Event()   # 紧急暂停闩锁：拒绝新指令，直到 /resume
        self.abort = threading.Event()   # 打断正在执行的服务调用/等待
        self.get_logger().info('Q1 walk server node started.')

    # ── SDK 例子的服务调用与前置流程 ──
    def call_service_with_retry(self, client, request, name, abortable=True):
        for i in range(MAX_RETRY_COUNT):
            if abortable and self.abort.is_set():
                self.get_logger().info('%s aborted by estop' % name)
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=SERVICE_CALL_TIMEOUT_SEC)
            if future.done():
                return future
            self.get_logger().info('%s attempt %d/%d timed out' % (name, i + 1, MAX_RETRY_COUNT))
            time.sleep(0.2)
        self.get_logger().error('%s failed after retries' % name)
        return None

    def services_ready(self) -> bool:
        return (self.set_client.service_is_ready
                and self.get_client.service_is_ready
                and self.motion_client.service_is_ready
                and self.preset_client.service_is_ready)

    def wait_services(self, seconds=10.0) -> bool:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and self.running and not self.abort.is_set():
            if self.services_ready():
                return True
            rclpy.spin_once(self, timeout_sec=0.5)
        return self.services_ready()

    def ensure_ready_state(self) -> bool:
        if not HAS_SWITCHER:
            self.error = 'SDK switcher 导入失败: %s' % SWITCHER_ERR
            return False
        switcher = McActionSwitcher(self)
        options = McActionSwitchOptions(source='locomotion_velocity_node', total_timeout=30.0)
        result = switcher.switch_to('BIPED_WALK_RUN', options)
        if not result.success:
            self.error = '切 BIPED_WALK_RUN 失败: %s' % result.message
        return result.success

    def register_input_source(self) -> bool:
        # 先清理残留的同名输入源
        del_request = SetMcInputSource.Request()
        del_request.action.value = 1003
        del_request.input_source.name = 'node'
        del_request.request.header.stamp = self.get_clock().now().to_msg()
        f = self.call_service_with_retry(self.set_client, del_request, 'SetMcInputSource(DELETE)')
        if f is not None:
            try:
                if f.result().response.header.code == 0:
                    self.get_logger().info("cleaned leftover input source 'node'")
            except Exception:
                pass
        request = SetMcInputSource.Request()
        request.action.value = 1001
        request.input_source.name = 'node'
        request.input_source.priority = 80
        request.input_source.timeout = 1000
        request.request.header.stamp = self.get_clock().now().to_msg()
        future = self.call_service_with_retry(self.set_client, request, 'SetMcInputSource(ADD)')
        if future is None:
            self.error = 'SetMcInputSource 调用失败'
            return False
        try:
            response = future.result()
        except Exception as exc:
            self.error = 'SetMcInputSource 异常: %s' % exc
            return False
        code = response.response.header.code
        if code == 0:
            self.registered = True
            return True
        self.error = 'SetMcInputSource code=%d' % code
        return False

    def release_input_source(self) -> bool:
        request = SetMcInputSource.Request()
        request.action.value = 1003
        request.input_source.name = 'node'
        request.request.header.stamp = self.get_clock().now().to_msg()
        future = self.call_service_with_retry(self.set_client, request, 'SetMcInputSource(REL)', abortable=False)
        self.registered = False
        if future is None:
            return False
        try:
            return future.result().response.header.code == 0
        except Exception:
            return False

    def publish_velocity(self):
        msg = McLocomotionVelocity()
        msg.header = MessageHeader()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.source = 'node'
        msg.forward_velocity = self.forward_velocity
        msg.lateral_velocity = self.lateral_velocity
        msg.angular_velocity = self.angular_velocity
        msg.level = 0.0
        self.publisher.publish(msg)

    def start_publish(self):
        if self.timer is None:
            self.timer = self.create_timer(0.02, self.publish_velocity)

    def stop_publish(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None

    @staticmethod
    def clamp_speed(v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            return 0.0
        if abs(v) < 0.005:
            return 0.0
        if abs(v) < MIN_SPEED:
            return MIN_SPEED if v > 0 else -MIN_SPEED
        return v

    # ── 启动/停止业务 ──
    def _do_start(self, fwd, lat, ang):
        self.transitioning = True
        self.error = ''
        try:
            if not self.wait_services():
                self.error = 'Q1 服务不可达（10 秒内没发现 SetMcInputSource）'
                return
            if self.abort.is_set():
                self.error = '已被紧急暂停打断'
                return
            if not self.walking:
                if not self.ensure_ready_state():
                    return
                if self.abort.is_set():
                    self.error = '已被紧急暂停打断'
                    return
                if not self.register_input_source():
                    return
            if self.abort.is_set():
                self.error = '已被紧急暂停打断'
                return
            self.forward_velocity = fwd
            self.lateral_velocity = lat
            self.angular_velocity = ang
            self.start_publish()
            self.walking = True
            self.get_logger().info('WALK on: fwd=%.2f lat=%.2f ang=%.2f' % (fwd, lat, ang))
        finally:
            self.transitioning = False

    def _do_stop(self):
        self.transitioning = True
        try:
            self.stop_publish()
            self.forward_velocity = 0.0
            self.lateral_velocity = 0.0
            self.angular_velocity = 0.0
            self.publish_velocity()          # 确保发出 0 速
            if self.registered:
                self.release_input_source()
            self.walking = False
            self.get_logger().info('WALK off: zero velocity published')
        finally:
            self.transitioning = False

    def worker(self):
        from rclpy.executors import ExternalShutdownException
        while self.running:
            try:
                cmd = self.command
                if cmd == 'on':
                    self.command = None
                    p = self.pending or (0.25, 0.0, 0.0)
                    try:
                        self._do_start(*p)
                    except Exception as exc:
                        self.error = '启动异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'off':
                    self.command = None
                    try:
                        self._do_stop()
                    except Exception as exc:
                        self.error = '停止异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'motion':
                    self.command = None
                    name = self.pending_motion or ''
                    try:
                        self._do_motion(name)
                    except Exception as exc:
                        self.error = '动作异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'wave':
                    self.command = None
                    try:
                        self._do_wave()
                    except Exception as exc:
                        self.error = '挥手异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'preset':
                    self.command = None
                    mid = self.pending_preset
                    self.pending_preset = 0
                    try:
                        self._do_preset(mid)
                    except Exception as exc:
                        self.error = '预设动作异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'playfile':
                    self.command = None
                    pth = self.pending_playfile or ''
                    self.pending_playfile = None
                    try:
                        self._do_playfile(pth)
                    except Exception as exc:
                        self.error = '播放录制动作异常: %s' % exc
                        self.transitioning = False
                elif cmd == 't180':
                    self.command = None
                    try:
                        self._do_turn180()
                    except Exception as exc:
                        self.error = '转身异常: %s' % exc
                        self.transitioning = False
                elif cmd == 'estop':
                    self.command = None
                    try:
                        self._do_estop()
                    except Exception as exc:
                        self.error = '紧急暂停异常: %s' % exc
                        self.transitioning = False
                else:
                    rclpy.spin_once(self, timeout_sec=0.05)
            except ExternalShutdownException:
                break
            except Exception as exc:
                self.error = 'worker: %s' % exc
                time.sleep(0.2)

    def _do_motion(self, name):
        self.transitioning = True
        self.error = ''
        try:
            # 播动作前先停走，避免动作结束后残留速度
            if self.walking:
                self.stop_publish()
                self.forward_velocity = 0.0
                self.lateral_velocity = 0.0
                self.angular_velocity = 0.0
                self.publish_velocity()
                self.walking = False
            if not self.wait_services():
                self.error = 'Q1 服务不可达（10 秒内没发现 SetMcMotion）'
                return
            if not self.ensure_ready_state():
                return
            if self.abort.is_set():
                self.error = '已被紧急暂停打断'
                return
            req = SetMcMotion.Request()
            req.header = RequestHeader()
            req.header.stamp = self.get_clock().now().to_msg()
            req.source = 'node'
            req.type = 1          # MIMIC_QY 内置模型
            req.operation = 2     # EXECUTION
            req.interrupt = True
            req.motion = name
            future = self.call_service_with_retry(
                self.motion_client, req, 'SetMcMotion(%s)' % name)
            if future is None:
                self.error = 'SetMcMotion 调用失败'
                return
            resp = future.result()
            code = resp.response.header.code
            if code == 0:
                self.get_logger().info(
                    'MOTION %s accepted, task_id=%s'
                    % (name, resp.response.task_id))
            else:
                self.error = '动作 %s 被拒 code=%d' % (name, code)
        finally:
            self.transitioning = False

    def _do_turn180(self):
        # 原地转 180°：角速度 0.6 rad/s，π/0.6 ≈ 5.3 秒
        self.transitioning = True
        self.error = ''
        try:
            self._do_start(0.0, 0.0, 0.6)
            if not self.walking:
                return
            deadline = time.monotonic() + 5.3
            while time.monotonic() < deadline and self.running and not self.abort.is_set():
                rclpy.spin_once(self, timeout_sec=0.05)
            self._do_stop()
            self.get_logger().info('TURN180 done')
        finally:
            self.transitioning = False

    def _do_estop(self):
        # 紧急暂停：零速 → 释放输入源 → 切回站立（打断跳舞等 SetMcMotion 动作）。
        # 不用 PASSIVE/DAMPING：零力矩会让机器人瘫倒，站立才是安全停。
        self.transitioning = True
        try:
            self.stop_publish()
            self.forward_velocity = 0.0
            self.lateral_velocity = 0.0
            self.angular_velocity = 0.0
            try:
                self.publish_velocity()
            except Exception:
                pass
            self.walking = False
            self.abort.clear()   # 清理流程本身不再被打断
            if self.registered:
                self.release_input_source()
            if HAS_SWITCHER and self.wait_services(5.0):
                try:
                    switcher = McActionSwitcher(self)
                    options = McActionSwitchOptions(
                        source='locomotion_velocity_node', total_timeout=10.0)
                    result = switcher.switch_to('BIPED_STAND_DEFAULT', options)
                    if not result.success:
                        self.error = '暂停后切站立失败: %s' % result.message
                except Exception as exc:
                    self.error = '暂停后切站立异常: %s' % exc
            self.get_logger().info('ESTOP done: zero velocity, source released, stand')
        finally:
            self.transitioning = False

    def ensure_whole_body_state(self) -> bool:
        if not HAS_SWITCHER:
            self.error = 'SDK switcher 导入失败: %s' % SWITCHER_ERR
            return False
        switcher = McActionSwitcher(self)
        options = McActionSwitchOptions(source='preset_motion_node', total_timeout=30.0)
        result = switcher.switch_to('BIPED_WHOLE_BODY_CTRL', options)
        if not result.success:
            self.error = '切 BIPED_WHOLE_BODY_CTRL 失败: %s' % result.message
        return result.success

    def _do_wave(self):
        # 预设动作：Q 系列 3001=wave 挥手
        self.transitioning = True
        self.error = ''
        try:
            if self.walking:
                self.stop_publish()
                self.forward_velocity = 0.0
                self.lateral_velocity = 0.0
                self.angular_velocity = 0.0
                self.publish_velocity()
                self.walking = False
            if not self.wait_services():
                self.error = 'Q1 服务不可达'
                return
            if not self.ensure_whole_body_state():
                return
            req = SetMcPresetMotion.Request()
            req.header = RequestHeader()
            req.header.stamp = self.get_clock().now().to_msg()
            req.source = 'node'
            req.motion = McPresetMotion()
            req.motion.value = 3001
            req.interrupt = True
            future = self.call_service_with_retry(
                self.preset_client, req, 'SetMcPresetMotion(wave)')
            if future is None:
                self.error = 'SetMcPresetMotion 调用失败'
                return
            resp = future.result()
            code = resp.response.header.code
            if code == 0:
                self.get_logger().info('WAVE accepted, task_id=%s' % resp.response.task_id)
            else:
                self.error = '挥手被拒 code=%d' % code
        finally:
            self.transitioning = False

    def _do_preset(self, mid):
        # Q 系列预设动作：0 恢复默认 / 3001 招手 / 3002 握手 / 3003 碰拳 /
        # 3004 挥手 / 3005 开心 / 3007 双手比心 / 3008 加油 / 3010 伸懒腰 /
        # 3012-3014 讲话A-C / 3018 拥抱 / 3021 拒绝 / 3046-3048 跳舞A-C
        self.transitioning = True
        self.error = ''
        try:
            if self.walking:
                self.stop_publish()
                self.forward_velocity = 0.0
                self.lateral_velocity = 0.0
                self.angular_velocity = 0.0
                self.publish_velocity()
                self.walking = False
            if not self.wait_services():
                self.error = 'Q1 服务不可达'
                return
            if not self.ensure_whole_body_state():
                return
            req = SetMcPresetMotion.Request()
            req.header = RequestHeader()
            req.header.stamp = self.get_clock().now().to_msg()
            req.source = 'node'
            req.motion = McPresetMotion()
            req.motion.value = int(mid)
            req.interrupt = True
            future = self.call_service_with_retry(
                self.preset_client, req, 'SetMcPresetMotion(%d)' % int(mid))
            if future is None:
                self.error = 'SetMcPresetMotion 调用失败'
                return
            resp = future.result()
            code = resp.response.header.code
            if code == 0:
                self.get_logger().info('PRESET %d accepted, task_id=%s' % (int(mid), resp.response.task_id))
            else:
                self.error = '预设动作被拒 code=%d id=%d' % (code, int(mid))
        finally:
            self.transitioning = False

    def _do_playfile(self, path):
        # 播放 APP 手把手教学录制的 .csv 轨迹（SetMcPresetMotion ani_path，120fps）
        self.transitioning = True
        self.error = ''
        try:
            if self.walking:
                self.stop_publish()
                self.forward_velocity = 0.0
                self.lateral_velocity = 0.0
                self.angular_velocity = 0.0
                self.publish_velocity()
                self.walking = False
            if not self.wait_services():
                self.error = 'Q1 服务不可达'
                return
            if not self.ensure_whole_body_state():
                return
            req = SetMcPresetMotion.Request()
            req.header = RequestHeader()
            req.header.stamp = self.get_clock().now().to_msg()
            req.source = 'node'
            req.motion = McPresetMotion()
            req.motion.value = 0  # 不用内置枚举，走 ani_path
            req.interrupt = True
            req.ani_path = path
            future = self.call_service_with_retry(
                self.preset_client, req, 'SetMcPresetMotion(%s)' % path)
            if future is None:
                self.error = 'SetMcPresetMotion 调用失败'
                return
            resp = future.result()
            code = resp.response.header.code
            if code == 0:
                self.get_logger().info('PLAYFILE accepted: %s task_id=%s' % (path, resp.response.task_id))
            else:
                self.error = '录制动作被拒 code=%d path=%s' % (code, path)
        finally:
            self.transitioning = False

    def status(self):
        return {'walking': self.walking, 'transitioning': self.transitioning,
                'registered': self.registered, 'error': self.error,
                'estopped': self.estop.is_set(),
                'forward': self.forward_velocity, 'switcher': HAS_SWITCHER}


NODE = None


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if urlparse(self.path).path == '/status':
            self._send(200, NODE.status())
        else:
            self._send(404, {'error': 'not found'})

    def do_POST(self):
        try:
            ln = int(self.headers.get('Content-Length', '0'))
            payload = json.loads(self.rfile.read(ln) or b'{}')
        except Exception:
            payload = {}
        path = urlparse(self.path).path
        if path == '/on':
            if not NODE.running:
                self._send(500, {'error': 'node shutting down'})
                return
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            fwd = NODE.clamp_speed(payload.get('forward', 0.25))
            lat = NODE.clamp_speed(payload.get('lateral', 0.0))
            ang = NODE.clamp_speed(payload.get('angular', 0.0))
            if fwd == 0 and lat == 0 and ang == 0:
                self._send(400, {'error': '速度全 0，至少一项 |v|>=0.2'})
                return
            NODE.pending = (fwd, lat, ang)
            NODE.command = 'on'
            self._send(202, {'ok': True, 'msg': '已受理，切换 BIPED_WALK_RUN 中（数秒）',
                             'forward': fwd, 'lateral': lat, 'angular': ang})
        elif path == '/motion':
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            name = str(payload.get('name', '')).strip()
            if not name:
                self._send(400, {'error': '缺少动作名'})
                return
            NODE.pending_motion = name
            NODE.command = 'motion'
            self._send(202, {'ok': True, 'msg': '动作 %s 已受理，切换中' % name})
        elif path == '/wave':
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            NODE.command = 'wave'
            self._send(202, {'ok': True, 'msg': '挥手打招呼已受理'})
        elif path == '/preset':
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            try:
                mid = int(payload.get('id', 0))
            except (TypeError, ValueError):
                mid = 0
            NODE.pending_preset = mid
            NODE.command = 'preset'
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                if NODE.error:
                    self._send(200, {'error': NODE.error})
                    return
                if NODE.command is None and not NODE.transitioning:
                    break
                time.sleep(0.15)
            if NODE.error:
                self._send(200, {'error': NODE.error})
            else:
                self._send(202, {'ok': True, 'msg': '预设动作 %d 已受理' % mid})
        elif path == '/playfile':
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            name = str(payload.get('name') or '').strip()
            if not name:
                self._send(400, {'error': '缺少动作文件名（如 名称_时间戳_编号.csv）'})
                return
            if '/' not in name:
                name = '/home/user/custom_motions/' + name
            if not name.endswith('.csv'):
                name += '.csv'
            NODE.pending_playfile = name
            NODE.command = 'playfile'
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                if NODE.error:
                    self._send(200, {'error': NODE.error})
                    return
                if NODE.command is None and not NODE.transitioning:
                    break
                time.sleep(0.15)
            if NODE.error:
                self._send(200, {'error': NODE.error})
            else:
                self._send(202, {'ok': True, 'msg': '播放录制动作已受理: %s' % name})
        elif path == '/t180':
            if NODE.estop.is_set():
                self._send(409, {'error': '紧急暂停中，先调用 /resume 恢复'})
                return
            NODE.command = 't180'
            self._send(202, {'ok': True, 'msg': '原地转 180° 中（数秒后自动停）'})
        elif path == '/estop':
            NODE.estop.set()
            NODE.abort.set()
            # 速度变量立即清零：若 50Hz 定时器还在跑，下一拍(≤20ms)就发零速，
            # 不用等 worker 从阻塞的 SDK 调用里返回。
            NODE.forward_velocity = 0.0
            NODE.lateral_velocity = 0.0
            NODE.angular_velocity = 0.0
            NODE.pending = None
            NODE.pending_motion = None
            NODE.command = 'estop'
            self._send(202, {'ok': True, 'estopped': True,
                             'msg': '紧急暂停：零速+释放输入源+切站立，新指令被拒绝直到 /resume'})
        elif path == '/resume':
            NODE.estop.clear()
            NODE.abort.clear()
            self._send(200, {'ok': True, 'estopped': False, 'msg': '已恢复，可重新下发指令'})
        elif path in ('/off', '/stop'):
            NODE.command = 'off'
            self._send(202, {'ok': True, 'msg': '停止中'})
        else:
            self._send(404, {'error': 'not found'})

    def log_message(self, *a):
        pass


def main():
    global NODE
    rclpy.init(args=None)

    def _sigint(sig, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _sigint)

    NODE = WalkControl()
    t = threading.Thread(target=NODE.worker, daemon=True)
    t.start()
    srv = ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), Handler)
    srv.daemon_threads = True

    def _term(sig, frame):
        raise SystemExit
    signal.signal(signal.SIGTERM, _term)
    try:
        srv.serve_forever()
    finally:
        NODE.running = False
        srv.shutdown()
        try:
            if NODE.walking:
                NODE._do_stop()
            elif NODE.registered:
                NODE.release_input_source()
        except Exception:
            pass
        srv.server_close()
        NODE.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
