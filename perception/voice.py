"""语音播报：各节点共用的中文 TTS 队列。

设计要点：
- 单线程顺序播放，避免多节点抢声卡；
- 同一句话带冷却，防止高频刷屏；
- 播放失败不影响主流程（全部 try 掉）。
"""
import os
import queue
import subprocess
import threading
import time

# 静音开关：PERCEPTION_MUTE=1 时只写 /tmp/voice.log，不出声。
# 跑 sim_test 这类纯逻辑回归时用，避免在会场里反复播报。
MUTE = os.environ.get('PERCEPTION_MUTE', '') == '1'

# 各节点专属台词，方便现场靠耳朵定位是哪一环在工作
LINES = {
    'gesture_ok': '我们可以出发啦',
    'follow_start': '我跟在你后面',
    'follow_keep': '我跟着你呢',
    'follow_lost': '我看不到你了',
    'follow_near': '有点近了，我先停一下',
    'follow_stop': '好，我停下了',
    'turn': '我转个身',
    'find': '我找找你在哪',
}


_sink = None


def bind_sink(fn):
    """节点把自己的发布函数挂进来，语音出口同时广播到 /perception/speech。"""
    global _sink
    _sink = fn


class Voice(object):
    def __init__(self, tag='robot', enable=True):
        self.tag = tag
        self.enable = enable and not MUTE
        self.q = queue.Queue(maxsize=6)
        self._last = {}
        self._lock = threading.Lock()
        t = threading.Thread(target=self._worker, name='voice', daemon=True)
        t.start()

    def say(self, text, key=None, dedup=3.0):
        """播报一句话。key 用于冷却去重，dedup 为冷却秒数。"""
        if not self.enable or not text:
            return False
        k = key or text
        now = time.time()
        with self._lock:
            if now - self._last.get(k, 0.0) < dedup:
                return False
            self._last[k] = now
        try:
            self.q.put_nowait(text)
        except queue.Full:
            return False
        if _sink is not None:
            try:
                _sink(text)
            except Exception:
                pass
        return True

    def say_key(self, key, dedup=3.0):
        """按台词表播报。"""
        return self.say(LINES.get(key, key), key=key, dedup=dedup)

    def _worker(self):
        while True:
            text = self.q.get()
            try:
                with open('/tmp/voice.log', 'a') as f:
                    f.write('%s [%s] %s\n' % (time.strftime('%H:%M:%S'), self.tag, text))
            except Exception:
                pass
            try:
                subprocess.run(
                    ['espeak-ng', '-v', 'cmn', '-s', '165', '-a', '180', text],
                    timeout=15,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            except Exception:
                pass


if __name__ == '__main__':
    import sys
    v = Voice('test')
    msg = sys.argv[1] if len(sys.argv) > 1 else '语音模块自检'
    v.say(msg, dedup=0)
    time.sleep(6)
