#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""run_nodes.py —— 感知栈守护进程（给 systemd 用）

为什么需要它：
  比赛现场不可能每次断电/过温重启之后都 ssh 进去敲一遍 stack_up.sh。
  这个进程负责「开机把五个节点拉起来，然后一直盯着，谁挂了只重启谁」。

启动顺序（有依赖，不能并行）：
  相机 -> stereo_upright -> mono2d -> face_center -> web_monitor

配置写在同目录 boot.env，改完 systemctl restart perception_stack 即可。
"""
import os
import signal
import subprocess
import sys
import time

PKG = os.path.dirname(os.path.abspath(__file__))
LOG = '/home/sunrise/perception_logs'
SETUP = 'source /opt/tros/humble/setup.bash'

DEFAULTS = {
    'FACE_MAX_SPEED': '11.0',
    'FACE_DEADBAND': '16',
    'CAM_WIDTH': '640',
    'CAM_HEIGHT': '544',
}


def load_conf():
    conf = dict(DEFAULTS)
    p = os.path.join(PKG, 'boot.env')
    if os.path.exists(p):
        for ln in open(p):
            ln = ln.strip()
            if not ln or ln.startswith('#') or '=' not in ln:
                continue
            k, v = ln.split('=', 1)
            conf[k.strip()] = v.strip()
    return conf


CONF = load_conf()
PIDS = []
STOP = False


def sh(cmd, logname, wait=0.0):
    """后台起一个进程，输出进 logname。"""
    os.makedirs(LOG, exist_ok=True)
    path = os.path.join(LOG, logname)
    full = '%s && exec %s' % (SETUP, cmd)
    f = open(path, 'wb')
    p = subprocess.Popen(['/bin/bash', '-lc', full], stdout=f, stderr=f,
                         stdin=subprocess.DEVNULL, start_new_session=True)
    time.sleep(wait)
    return p


NODES = [
    dict(name='camera', log='cam.log', delay=9.0, cam=True,
         cmd=('ros2 launch mipi_cam mipi_cam_dual_channel.launch.py '
              'mipi_image_width:=%(CAM_WIDTH)s mipi_image_height:=%(CAM_HEIGHT)s '
              'mipi_sub_image_width:=%(CAM_WIDTH)s mipi_sub_image_height:=%(CAM_HEIGHT)s '
              'mipi_image_framerate:=5.0 mipi_channel:=2 mipi_channel2:=0 '
              'device_mode:=dual dual_combine:=1 mipi_out_format:=nv12 '
              'mipi_io_method:=ros mipi_rotation:=0.0 mipi_cal_rotation:=0.0 '
              'mipi_gdc_enable:=True mipi_frame_ts_type:=realtime')),
    dict(name='upright', log='upright.log', delay=5.0, cmd=(
        'python3 -u stereo_upright.py --ros-args '
        '-p publish_right:=false -p publish_small:=true -p max_fps:=2.5')),
    dict(name='mono2d', log='mono2d.log', delay=10.0, cmd=(
        'ros2 run mono2d_body_detection mono2d_body_detection --ros-args '
        '-p ai_msg_pub_topic_name:=/hobot_mono2d_body_detection '
        '-p is_shared_mem_sub:=0 '
        '-p ros_img_topic_name:=/perception/upright_image '
        '-p model_file_name:=/home/sunrise/doc/1-camera/config/'
        'multitask_body_head_face_hand_kps_960x544.hbm '
        '-p model_type:=0 --log-level warn')),
    dict(name='face_center', log='face.log', delay=6.0, cmd=(
        'python3 face_center.py --ros-args '
        '-p publish_overlay:=false -p max_speed:=%(FACE_MAX_SPEED)s '
        '-p deadband_px:=%(FACE_DEADBAND)s')),
    # 实时画面（MJPEG :8090）。跑在最后，不影响前四个节点的启动时序；
    # 挂了大不了看不到画面，不拖累跟踪。
    dict(name='web_monitor', log='monitor.log', delay=2.0, cmd=(
        'python3 -u web_monitor.py')),
]


def cam_ok():
    p = os.path.join(LOG, 'cam.log')
    try:
        return 'init success' in open(p, errors='ignore').read()
    except Exception:
        return False


def start(node, retry_cam=True):
    cmd = node['cmd'] % CONF
    p = sh(cmd, node['log'], node['delay'])
    if node.get('cam') and retry_cam and not cam_ok():
        print('[sup] 相机没 init success，重试一次', flush=True)
        kill(p)
        time.sleep(6)
        p = sh(cmd, node['log'], node['delay'])
    PIDS.append((node, p))
    print('[sup] started %-12s pid=%s' % (node['name'], p.pid), flush=True)
    return p


def kill(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
    except Exception:
        try:
            p.kill()
        except Exception:
            pass


def on_term(sig, frame):
    global STOP
    STOP = True
    print('[sup] 收到信号，清理子进程…', flush=True)
    for _, p in PIDS:
        kill(p)
    sys.exit(0)


def main():
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGINT, on_term)
    os.chdir(PKG)

    print('[sup] 感知栈守护启动  conf=%s' % CONF, flush=True)
    # 清掉可能残留的旧进程（上次 systemd 被 SIGKILL 时会留下）
    for pat in ('face_center.py', 'obstacle_sectors.py',
                'stereo_upright.py', 'mono2d_body_detection', 'web_monitor.py'):
        subprocess.call(['pkill', '-f', pat],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.call(['pkill', '-f', 'mipi_cam'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(6)

    procs = {}
    for node in NODES:
        procs[node['name']] = start(node)
        time.sleep(1)

    print('[sup] 全部启动，进入监控', flush=True)
    while not STOP:
        time.sleep(5)
        for node in NODES:
            p = procs.get(node['name'])
            if p is not None and p.poll() is None:
                continue
            print('[sup] %s 退出了(code=%s)，重启'
                  % (node['name'], None if p is None else p.returncode), flush=True)
            for i, (nd, pp) in enumerate(PIDS):
                if nd['name'] == node['name']:
                    PIDS[i] = (nd, None)
            procs[node['name']] = start(node, retry_cam=False)
            break   # 一次只重启一个，避免同时抢资源


if __name__ == '__main__':
    main()
