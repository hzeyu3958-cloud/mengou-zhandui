#!/usr/bin/env python3
# RDK X5 面部舵机 Web 上位机：独占 /dev/ttyS1，表情按钮 + 11 路滑条实时拖动
import json
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import urllib.request
import urllib.error

PORT = '/dev/ttyS1'
EXPR_FILE = '/home/sunrise/expressions.sh'
CHANNELS = 'ABCDEFGHIJKLMNOPQRSTUVWX'
JOINTS = [1, 21, 13, 7, 19, 6, 23, 5, 24, 8, 16]
REST = {1: 100, 21: 100, 13: 135, 7: 100, 19: 100, 6: 100,
        23: 100, 5: 110, 24: 70, 8: 90, 16: 90}
LIMITS = {1: (60, 140), 21: (60, 140), 13: (40, 135), 7: (30, 170),
          19: (30, 170), 6: (50, 140), 23: (50, 140), 5: (0, 180),
          24: (0, 180), 8: (70, 110), 16: (50, 130)}
NAMES = {1: '左嘴角', 21: '右嘴角', 13: '嘴巴开合', 7: '左眉外侧',
         19: '右眉外侧', 6: '左眉内侧', 23: '右眉内侧', 5: '左耳朵',
         24: '右耳朵', 8: '颈部俯仰', 16: '颈部左右转'}
INTERF = {1: 'S1', 21: 'S21', 13: 'S13', 7: 'S7', 19: 'S19', 6: 'S6',
          23: 'S23', 5: 'S5', 24: 'S24', 8: 'S8', 16: 'S16'}

lock = threading.Lock()
ser = None


def open_port():
    global ser
    subprocess.run(['stty', '-F', PORT, '9600', 'raw', 'cs8', '-parenb',
                    '-cstopb', '-crtscts', '-ixon', '-ixoff', 'clocal',
                    '-echo'], check=True)
    ser = open(PORT, 'wb', buffering=0)


def load_presets():
    order, presets = [], {}
    try:
        with open(EXPR_FILE, encoding='utf-8') as f:
            txt = f.read()
    except FileNotFoundError:
        return order, presets
    m = re.search(r"<<'PRESETS'\n(.*?)\nPRESETS", txt, re.S)
    if not m:
        return order, presets
    for line in m.group(1).splitlines():
        line = line.strip()
        if not line:
            continue
        parts = line.split()
        presets[parts[0]] = parts[1:]
        order.append(parts[0])
    return order, presets


def build_frame(name):
    _, presets = load_presets()
    if name not in presets:
        return None, '没有这个表情'
    fields = presets[name]
    if not fields or not fields[0].isdigit():
        return None, '时长格式有误'
    duration = int(fields[0])
    if duration < 20 or duration > 60000:
        return None, '时长须为 20-60000 ms'
    if (len(fields) - 1) % 2 != 0:
        return None, '表情参数个数有误'
    targets = {i: REST[i] for i in JOINTS}
    for i in range(1, len(fields), 2):
        sid, ang = fields[i], fields[i + 1]
        if not sid.isdigit() or not ang.isdigit():
            return None, '无效通道或角度'
        sid, ang = int(sid), int(ang)
        if sid not in LIMITS:
            return None, '无效通道 %d' % sid
        lo, hi = LIMITS[sid]
        if ang < lo or ang > hi:
            return None, '通道 %d 角度 %d 超限' % (sid, ang)
        targets[sid] = ang
    frame = '!M,%d' % duration
    for sid in JOINTS:
        pulse = 1400 + (targets[sid] - 90) * 10
        frame += ',%s%04d' % (CHANNELS[sid - 1], pulse)
    return frame, None


def build_single(sid, angle, duration):
    if sid not in LIMITS:
        return None, '无效通道 %s' % sid
    if duration < 20 or duration > 60000:
        return None, '时长须为 20-60000 ms'
    lo, hi = LIMITS[sid]
    if angle < lo or angle > hi:
        return None, '通道 %d 角度 %d 超限(%d-%d)' % (sid, angle, lo, hi)
    pulse = 1400 + (angle - 90) * 10
    return '!M,%d,%s%04d' % (duration, CHANNELS[sid - 1], pulse), None


def send(frame):
    with lock:
        ser.write((frame + '\n').encode())


# ── 迈步走联动：微笑 + 脖子±6°点头 + 双耳交替甩20°，点一下循环、再点停 ──
walk_on = threading.Event()
WALK_STEP_MS = 260
WALK_PHASES = [
    {8: 96, 5: 130, 24: 90},   # 左脚：脖子点下 +6，左耳甩出
    {8: 90, 5: 110, 24: 70},   # 回中（左右耳都回静止位）
    {8: 96, 5: 90, 24: 50},    # 右脚：脖子点下 +6，右耳甩出
    {8: 90, 5: 110, 24: 70},   # 回中
]
# 走快：幅度 ×1.2（脖子 +7，双耳 ±24），节拍 200ms
WALK_PHASES_FAST = [
    {8: 97, 5: 134, 24: 94},
    {8: 90, 5: 110, 24: 70},
    {8: 97, 5: 86, 24: 46},
    {8: 90, 5: 110, 24: 70},
]
WALK_STEP_MS_FAST = 200
walk_mode = 'walk'


def walk_frame(targets, dur):
    frame = '!M,%d' % dur
    for sid, ang in targets.items():
        frame += ',%s%04d' % (CHANNELS[sid - 1], 1400 + (ang - 90) * 10)
    return frame


def walk_loop():
    i = 0
    while walk_on.is_set():
        if walk_mode == 'fast':
            phases, step = WALK_PHASES_FAST, WALK_STEP_MS_FAST
        else:
            phases, step = WALK_PHASES, WALK_STEP_MS
        send(walk_frame(phases[i % len(phases)], step))
        i += 1
        time.sleep(step / 1000.0)


# ── Q1 走路代理：转发到本机 8081 的 q1_walk_server ──
def q1_proxy(method, path, payload=None):
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request('http://127.0.0.1:8081' + path, data=data,
                                 method=method,
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=6) as r:
            return r.status, r.read().decode()
    except urllib.error.HTTPError as e:
        # 下游有响应但返回 4xx/5xx：透传状态码和错误原文（如 409 紧急暂停）
        body = e.read().decode(errors='replace')
        try:
            json.loads(body)
        except Exception:
            body = json.dumps({'error': body or str(e.reason)}, ensure_ascii=False)
        return e.code, body
    except Exception as e:
        return 502, json.dumps({'error': 'Q1 走路服务未响应: %s' % e,
                               'frame': 'Q1 walk proxy fail'}, ensure_ascii=False)


HTML = """<!doctype html><html lang=zh><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>面部舵机上位机</title><style>
body{font-family:system-ui,"Microsoft YaHei",sans-serif;margin:0;background:#0f1115;color:#e6e6e6}
.card{max-width:860px;margin:0 auto;padding:0 16px 48px}
h1{font-size:18px;padding:14px 4px;margin:0;border-bottom:1px solid #262a33}
h2{font-size:15px;margin:18px 4px 6px;color:#9aa4b2}
.wrap{padding:8px 4px;display:flex;flex-wrap:wrap;gap:10px}
button{padding:14px 18px;font-size:16px;border:0;border-radius:10px;background:#2b6cff;color:#fff;cursor:pointer}
button:active{transform:scale(.96)}
button.stop{background:#ff4d4d}
button.rest{background:#555}
.row{display:flex;align-items:center;gap:12px;padding:8px 4px}
.row .lab{width:150px;font-size:14px;color:#cfd6e0;flex:none}
.row .lab small{color:#7f8896}
.row .rg{flex:1;min-width:0}
.row .num{width:66px;flex:none;font-size:15px;background:#1b1f27;color:#8bd46f;border:1px solid #2a2f3a;border-radius:6px;padding:6px;text-align:right}
.row .deg{width:14px;flex:none;color:#8bd46f}
.ctrl{padding:8px 4px;display:flex;align-items:center;gap:12px;font-size:14px;color:#cfd6e0;flex-wrap:wrap}
#log{margin-top:12px;padding:12px;font-family:monospace;color:#8bd46f;white-space:pre-wrap;border-top:1px solid #262a33;min-height:20px;background:#12151b;border-radius:8px}
.err{color:#ff8080}
.hint{padding:6px 4px;font-size:12px;color:#7f8896;line-height:1.7}
</style></head><body><div class=card>
<h1>面部舵机上位机 · RDK X5</h1>
<h2>表情</h2>
<div class=wrap id=btns>加载表情中…</div>
<h2>实时拖动（单路）</h2>
<div id=sliders>加载舵机中…</div>
<div class=ctrl>过渡时长(ms) <input id=dur type=number value=150 min=20 max=60000 style="width:90px">
<button class=rest onclick="play('中性')">全部回静止</button>
<button title="Q1 前走 0.25m/s + 微笑 + 脖子每步轻点±6° + 双耳换脚交替甩±20°" id=walkbtn onclick="combo('walk')">▶ 迈步走</button>
<button title="Q1 前走 0.4m/s + 得意 + 点头和甩耳幅度×1.2（脖子±7°、双耳±24°）" id=fastbtn onclick="combo('fast')">▶ 走快</button>
<button id=q1walkbtn onclick="toggleQ1Walk()">▶ Q1走</button>
<button class=stop onclick="play('__STOP__')">■ STOP 急停</button>
<button class=stop id=estopbtn style="background:#c0182b;font-weight:700" onclick="estopAll()">⏸ 紧急暂停</button>
<button class=rest id=resumebtn style="display:none" onclick="resumeAll()">▶ 恢复</button></div>
<div class=hint>迈步走：变微笑，脖子随每一步轻点（±6°），两只耳朵跟着换脚交替甩（20°）<br>走快：变得意，点头和甩耳幅度放大 1.2 倍（Q1 0.25→0.4m/s）</div>
<h2>Q1 原地动作</h2>
<div class=ctrl>
<button id=turnl onclick="turn('l')">↺ 左转</button>
<button id=turnr onclick="turn('r')">↻ 右转</button>
<button onclick="turn180()">↻ 转到背面</button>
<button id=backbtn onclick="moveGo('back')">◀ 后退</button>
<button id=leftbtn onclick="moveGo('left')">◁ 左移</button>
<button id=rightbtn onclick="moveGo('right')">▷ 右移</button>
<button onclick="playWave()">▶ 挥手打招呼</button>
<select id=motsel style="padding:12px;font-size:15px;border-radius:10px;border:1px solid #2a2f3a;background:#1b1f27;color:#e6e6e6;max-width:260px"></select>
<button onclick="playMotion()">▶ 播放动作</button>
<button class=stop style="background:#c0182b;font-weight:700" onclick="estopAll()">⏸ 紧急暂停</button>
</div>
<div class=ctrl>
<select id=presel style="padding:12px;font-size:15px;border-radius:10px;border:1px solid #2a2f3a;background:#1b1f27;color:#e6e6e6;max-width:220px"></select>
<button onclick="playPreset()">▶ 播放预设</button>
<input id=cmfile placeholder="录制动作文件名（APP 手把手教学）" style="padding:12px;font-size:15px;border-radius:10px;border:1px solid #2a2f3a;background:#1b1f27;color:#e6e6e6;width:300px">
<button onclick="playFile()">▶ 播放录制</button>
</div>
<div class=hint>左转/右转：原地转身；转到背面：原地转 180°（约 5 秒自动停）；后退/左移/右移：倒走与侧移，再点一次停；预设/花哨动作来自 Q1 SDK 内置（播放会打断行走，播完自动站定）<br>播放预设：招手/握手/碰拳/开心/比心/加油/伸懒腰/拥抱/拒绝/跳舞等官方基础动作；播放录制：填 APP「手把手教学」录制的动作文件名（名称_时间戳_编号.csv，可只输名字，服务自动补全目录）<br>紧急暂停：面部动画+舵机立即停，Q1 零速、释放控制权并切回站立（可打断跳舞）；暂停期间走/转/跳被拒绝，点「恢复」后才能再动</div>
<div id=log>就绪</div>
</div>
<script>
function throttle(fn,ms){let last=0,t=null;return (...a)=>{const n=Date.now();
if(n-last>=ms){last=n;fn(...a);}else{clearTimeout(t);t=setTimeout(()=>{last=Date.now();fn(...a);},ms-(n-last));}};}
function dur(){return parseInt(document.getElementById('dur').value)||150;}
async function loadExpr(){const r=await fetch('/api/expressions');const d=await r.json();
const box=document.getElementById('btns');box.innerHTML='';
d.names.forEach(n=>{const b=document.createElement('button');b.textContent=n;b.onclick=()=>play(n);box.appendChild(b);});}
async function loadServos(){const r=await fetch('/api/servos');const d=await r.json();
const box=document.getElementById('sliders');box.innerHTML='';
d.servos.forEach(s=>{const row=document.createElement('div');row.className='row';
row.innerHTML='<div class=lab>'+s.name+'<br><small>'+s.if+' · 通道'+s.chan+' · '+s.low+'-'+s.high+'°</small></div>'+
'<input type=range class=rg min='+s.low+' max='+s.high+' value='+s.rest+' step=1>'+
'<input type=number class=num min='+s.low+' max='+s.high+' value='+s.rest+' step=1><span class=deg>°</span>';
box.appendChild(row);
const rg=row.querySelector('.rg'),num=row.querySelector('.num');
const th=throttle((id,a)=>setServo(id,a),80);
const apply=(v,from)=>{v=Math.max(s.low,Math.min(s.high,parseInt(v)||s.rest));
if(from!=='rg')rg.value=v;if(from!=='num')num.value=v;th(s.id,v);};
rg.addEventListener('input',()=>apply(rg.value,'rg'));
num.addEventListener('input',()=>apply(num.value,'num'));
rg.addEventListener('change',()=>setServo(s.id,parseInt(rg.value)));
num.addEventListener('change',()=>setServo(s.id,parseInt(num.value)));});}
async function setServo(id,a){const r=await fetch('/api/servo',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({id:id,angle:a,duration:dur()})});const d=await r.json();showLog(d);}
async function play(n){const log=document.getElementById('log');let r;
if(n==='__STOP__'){r=await fetch('/api/stop',{method:'POST'});}
else{r=await fetch('/api/play',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name:n})});}
const d=await r.json();if(d.error){log.textContent='[ERR] '+n+'：'+d.error;log.className='err';}
else{log.textContent=(n==='__STOP__'?'[STOP] 已停止':('[TX] '+d.name+' | '+d.frame));log.className='';}}
function showLog(d){const log=document.getElementById('log');
if(d.error){log.textContent='[ERR] '+d.error;log.className='err';}
else{log.textContent='[TX] '+d.frame;log.className='';}}
let paused=false;
function guardPaused(){if(!paused)return false;
const log=document.getElementById('log');log.textContent='[ESTOP] 紧急暂停中，先点「恢复」';log.className='err';return true;}
async function estopAll(){const r=await fetch('/api/estop',{method:'POST'});const d=await r.json();
paused=true;comboOn=null;turning=null;q1walking=false;syncBtns();
document.getElementById('q1walkbtn').textContent='▶ Q1走';
document.getElementById('resumebtn').style.display='';
const log=document.getElementById('log');
log.textContent='[ESTOP] 已紧急暂停：面部停止，Q1 零速+站定'+(d.q1&&d.q1.error?('（Q1 服务: '+d.q1.error+'）'):'');log.className='err';}
async function resumeAll(){const r=await fetch('/api/resume',{method:'POST'});const d=await r.json();
if(d.error){showLog(d);return;}
paused=false;document.getElementById('resumebtn').style.display='none';
const log=document.getElementById('log');log.textContent='[RESUME] 已恢复，可重新下发动作';log.className='';}
let comboOn=null;
async function combo(mode){if(guardPaused())return;
if(comboOn===mode){await stopCombo();return;}
if(comboOn){await stopCombo();}
await Promise.all([
fetch('/api/q1walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:true,forward:mode==='fast'?0.4:0.25})}),
fetch('/api/walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:true,mode:mode})})]);
comboOn=mode;syncBtns();}
async function stopCombo(){
await fetch('/api/q1walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:false})}).catch(()=>{});
await fetch('/api/walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:false})}).catch(()=>{});
comboOn=null;turning=null;moveOn=null;syncBtns();}
function syncBtns(){
document.getElementById('walkbtn').textContent=comboOn==='walk'?'■ 停止迈步走':'▶ 迈步走';
document.getElementById('fastbtn').textContent=comboOn==='fast'?'■ 停止走快':'▶ 走快';
document.getElementById('turnl').textContent=turning==='l'?'■ 停左转':'↺ 左转';
document.getElementById('turnr').textContent=turning==='r'?'■ 停右转':'↻ 右转';
document.getElementById('backbtn').textContent=moveOn==='back'?'■ 停后退':'◀ 后退';
document.getElementById('leftbtn').textContent=moveOn==='left'?'■ 停左移':'◁ 左移';
document.getElementById('rightbtn').textContent=moveOn==='right'?'■ 停右移':'▷ 右移';}
let turning=null;
const MOTIONS=[['INTRO_POSE7','亮相动作7'],['BOXING','拳击'],['DANCE_LOCKING','街舞-锁舞'],['DANCE_MJ','星际滑步'],['DANCE_GO','跃动时刻'],['HAPPY_PICK','元气蹦蹦'],['DANCE_Q','奇妙节拍'],['SHOW_ENTER','闪亮登场'],['SHOW_RETURN','潇洒退场'],['RUN_JUMP','欢乐巡游'],['SIUZHUAN','进球狂欢'],['DREAM_FLY','梦羽轻扬'],['DANCE_BABYQ','星际萌芽'],['TAIJI','行云太极'],['EXPLOSIVE_GUNFIRE','爆裂节拍'],['XINBAODAO','舞蹈-新宝岛']];
(function(){const s=document.getElementById('motsel');
MOTIONS.forEach(m=>{const o=document.createElement('option');o.value=m[0];o.textContent=m[1];s.appendChild(o);});})();
async function playMotion(){if(guardPaused())return;await stopCombo();
const name=document.getElementById('motsel').value;
const r=await fetch('/api/q1motion',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({name:name})});const d=await r.json();showLog(d);}
const PRESETS=[[0,'恢复默认姿态'],[3001,'招手'],[3002,'握手'],[3003,'碰拳'],[3004,'挥手'],[3005,'开心'],[3007,'双手比心'],[3008,'加油'],[3010,'伸懒腰'],[3012,'讲话A'],[3013,'讲话B'],[3014,'讲话C'],[3018,'拥抱'],[3021,'拒绝'],[3046,'跳舞A'],[3047,'跳舞B'],[3048,'跳舞C']];
(function(){const s=document.getElementById('presel');
PRESETS.forEach(m=>{const o=document.createElement('option');o.value=m[0];o.textContent=m[1];s.appendChild(o);});})();
async function pollResult(label){for(let i=0;i<18;i++){await new Promise(r=>setTimeout(r,1000));
try{const s=await (await fetch('/api/q1status')).json();
if(s.error){showLog({error:label+'失败：'+s.error});return;}}catch(e){}}
showLog({msg:label+'完成，Q1 未报错'});}
async function playPreset(){if(guardPaused())return;await stopCombo();
const id=Number(document.getElementById('presel').value);
const r=await fetch('/api/q1preset',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({id:id})});const d=await r.json();
if(d.error){showLog(d);return;}
showLog({msg:'预设动作已受理，执行中…'});await pollResult('播放预设');}
async function playFile(){if(guardPaused())return;await stopCombo();
const name=document.getElementById('cmfile').value.trim();
if(!name){showLog({error:'先填录制动作文件名（APP 录制列表里能看到）'});return;}
const r=await fetch('/api/q1playfile',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({name:name})});const d=await r.json();
if(d.error){showLog(d);return;}
showLog({msg:'已受理，执行中…'});await pollResult('播放录制');}
async function turn(dir){if(guardPaused())return;
if(turning===dir){await stopCombo();return;}
await stopCombo();
const r1=await fetch('/api/q1walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:true,forward:0,angular:dir==='l'?0.6:-0.6})});const d1=await r1.json();
if(d1.error){showLog(d1);return;}
await fetch('/api/walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:true,mode:'walk'})});
turning=dir;syncBtns();}
async function turn180(){if(guardPaused())return;await stopCombo();
const r=await fetch('/api/q1walk180',{method:'POST'});const d=await r.json();showLog(d);}
async function playWave(){if(guardPaused())return;await stopCombo();
const r=await fetch('/api/q1wave',{method:'POST'});const d=await r.json();showLog(d);}
let moveOn=null;
async function moveGo(name){if(guardPaused())return;
const vels={back:{forward:-0.25},left:{lateral:0.25},right:{lateral:-0.25}};
if(moveOn===name){await stopCombo();return;}
await stopCombo();
const r1=await fetch('/api/q1walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify(Object.assign({on:true},vels[name]))});const d1=await r1.json();
if(d1.error){showLog(d1);return;}
await fetch('/api/walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:true,mode:'walk'})});
moveOn=name;syncBtns();}
let q1walking=false;
async function toggleQ1Walk(){if(guardPaused())return;q1walking=!q1walking;
const r=await fetch('/api/q1walk',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({on:q1walking,forward:0.25})});const d=await r.json();showLog(d);
document.getElementById('q1walkbtn').textContent=q1walking?'■ Q1停':'▶ Q1走';}
loadExpr();loadServos();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype='application/json'):
        data = body.encode('utf-8') if isinstance(body, str) else body
        self.send_response(code)
        self.send_header('Content-Type', ctype + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ('/', '/index'):
            self._send(200, HTML, 'text/html')
        elif path == '/api/expressions':
            order, _ = load_presets()
            self._send(200, json.dumps({'names': order}, ensure_ascii=False))
        elif path == '/api/q1status':
            code, body = q1_proxy('GET', '/status')
            self._send(code, body)
        elif path == '/api/servos':
            lst = [{'id': i, 'name': NAMES[i], 'if': INTERF[i],
                    'chan': CHANNELS[i - 1], 'low': LIMITS[i][0],
                    'high': LIMITS[i][1], 'rest': REST[i]} for i in JOINTS]
            self._send(200, json.dumps({'servos': lst}, ensure_ascii=False))
        elif path == '/api/q1walk':
            code, body = q1_proxy('GET', '/status')
            self._send(code, body)
        elif path == '/api/preview':
            name = parse_qs(urlparse(self.path).query).get('name', [''])[0]
            frame, err = build_frame(name)
            self._send(200 if not err else 400, json.dumps(
                {'name': name, 'frame': frame, 'error': err}, ensure_ascii=False))
        else:
            self._send(404, json.dumps({'error': 'not found'}))

    def do_POST(self):
        global walk_mode
        try:
            ln = int(self.headers.get('Content-Length', '0'))
            payload = json.loads(self.rfile.read(ln) or b'{}')
        except Exception:
            payload = {}
        path = urlparse(self.path).path
        if path == '/api/play':
            frame, err = build_frame(payload.get('name', ''))
            if err:
                self._send(400, json.dumps({'error': err}, ensure_ascii=False))
                return
            try:
                send(frame)
            except Exception as e:
                self._send(500, json.dumps({'error': str(e)}))
                return
            self._send(200, json.dumps(
                {'name': payload.get('name'), 'frame': frame}, ensure_ascii=False))
        elif path == '/api/servo':
            try:
                sid = int(payload.get('id'))
                angle = int(payload.get('angle'))
                duration = int(payload.get('duration', 150))
            except (TypeError, ValueError):
                self._send(400, json.dumps({'error': '参数无效'}))
                return
            frame, err = build_single(sid, angle, duration)
            if err:
                self._send(400, json.dumps({'error': err}, ensure_ascii=False))
                return
            try:
                send(frame)
            except Exception as e:
                self._send(500, json.dumps({'error': str(e)}))
                return
            self._send(200, json.dumps({'frame': frame}, ensure_ascii=False))
        elif path == '/api/stop':
            try:
                send('!STOP')
            except Exception as e:
                self._send(500, json.dumps({'error': str(e)}))
                return
            self._send(200, json.dumps({'stopped': True}))
        elif path == '/api/walk':
            on = bool(payload.get('on'))
            mode = payload.get('mode', walk_mode)
            if mode not in ('walk', 'fast'):
                mode = 'walk'
            walk_mode = mode
            try:
                if on:
                    if not walk_on.is_set():
                        face, err = None, '表情未找到'
                        for name in (('得意', '微笑') if mode == 'fast' else ('微笑',)):
                            face, err = build_frame(name)
                            if not err:
                                break
                        if err:
                            self._send(400, json.dumps({'error': err}, ensure_ascii=False))
                            return
                        send(face)
                        walk_on.set()
                        threading.Thread(target=walk_loop, daemon=True).start()
                    self._send(200, json.dumps(
                        {'walk': True, 'mode': mode, 'frame': 'walk on'},
                        ensure_ascii=False))
                else:
                    walk_on.clear()
                    time.sleep(0.1)
                    face, err = build_frame('中性')
                    if not err:
                        send(face)
                    self._send(200, json.dumps({'walk': False, 'frame': 'walk off'}))
            except Exception as e:
                self._send(500, json.dumps({'error': str(e)}))
                return
        elif path == '/api/q1walk':
            on = bool(payload.get('on'))
            if on:
                try:
                    fwd = float(payload.get('forward', 0.25))
                except (TypeError, ValueError):
                    fwd = 0.25
                try:
                    lat = float(payload.get('lateral', 0.0))
                except (TypeError, ValueError):
                    lat = 0.0
                try:
                    ang = float(payload.get('angular', 0.0))
                except (TypeError, ValueError):
                    ang = 0.0
                code, body = q1_proxy('POST', '/on',
                                      {'forward': fwd, 'lateral': lat, 'angular': ang})
            else:
                code, body = q1_proxy('POST', '/off')
            self._send(code, body)
        elif path == '/api/q1walk180':
            code, body = q1_proxy('POST', '/t180')
            self._send(code, body)
        elif path == '/api/q1wave':
            code, body = q1_proxy('POST', '/wave')
            self._send(code, body)
        elif path == '/api/q1motion':
            name = str(payload.get('name', '')).strip()
            code, body = q1_proxy('POST', '/motion', {'name': name})
            self._send(code, body)
        elif path == '/api/q1preset':
            code, body = q1_proxy('POST', '/preset', {'id': payload.get('id', 0)})
            self._send(code, body)
        elif path == '/api/q1playfile':
            name = str(payload.get('name', '')).strip()
            code, body = q1_proxy('POST', '/playfile', {'name': name})
            self._send(code, body)
        elif path == '/api/estop':
            walk_on.clear()
            out = {'stopped': True}
            try:
                send('!STOP')
                out['servo'] = 'STOP sent'
            except Exception as e:
                out['servo'] = str(e)
            code, body = q1_proxy('POST', '/estop')
            try:
                out['q1'] = json.loads(body)
            except Exception:
                out['q1'] = {'error': body}
            out['q1_http'] = code
            self._send(200, json.dumps(out, ensure_ascii=False))
        elif path == '/api/resume':
            code, body = q1_proxy('POST', '/resume')
            self._send(code, body)
        else:
            self._send(404, json.dumps({'error': 'not found'}))

    def log_message(self, *a):
        pass


if __name__ == '__main__':
    open_port()
    ThreadingHTTPServer(('0.0.0.0', 8080), Handler).serve_forever()
