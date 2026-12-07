# 感知广播契约（解耦版 · 2026-12-07）

原则：**感知只广播事实，动作裁决权只在动作层一处**。
任何节点都不许绕过动作脚本直接给 Q1 发速度——那样会和 Q1 自己的状态机抢控制权，表现是「僵住」。

## 〇、本轮解耦清理

已删除（备份在 `pkg_bak_1207_0824` / `perception_pkg_bak_1207_0822`）：

- `body_turn.py` —— 曾是唯一直接 HTTP 转底盘的节点，与 `custom/` 抢控制权。已从 `run_nodes.py` 摘除。
- `follow_drive.py`、`follow_controller.py`、`follow_e2e_test.py`、`follow_monitor.py`
- `space_perception.py`、`rot_node.py`、`mode_scheduler.py`、`health_monitor.py`
- 一切一次性探针/标定/备份脚本（probe_*、snap_*、sector_*、track_audit*、test_* 等）

保留的运行时只有 14 个模块：`run_nodes / face_center / stereo_upright / stereo_range /
gesture_det / follow_cmd / vision_out / action_bridge / status_pub / voice / img_relay /
obstacle_sectors / thermal / web_monitor`。

`need_base` 字段仍然发，但现在**只是建议**，没有执行者。

## 一、素材话题（`/perception/*`，调试看这里）

| 话题 | 发布者 | 频率 | 字段 |
|---|---|---|---|
| `/perception/gaze` | face_center | ~5Hz | `locked, src(face/body), err_x, err_y, err_deg, fov_h_deg, yaw_cmd, pitch_cmd, yaw_now, pitch_now, yaw_room_deg, at_yaw_limit, dist_m, need_base` |
| `/perception/follow_cmd` | follow_cmd | 10Hz | `mode(IDLE/FOLLOW), cmd(forward/stop), speed, reason(track/near/far/lost/waiting/idle), dist_m, locked` |
| `/perception/gesture_event` | gesture_det | 事件 | `name(ok/palm), action, conf, cx, cy, w, h, over_shoulder` |
| `/perception/range` | face_center | ~5Hz | `dist_m`(被锁目标), `nearest_m`(画面里最近的人), `source(mono)`, `method`, `valid`, `bbox_h_px`, `src` |
| `/perception/obstacle` | status_pub | 2Hz | `min_m, blocked(<0.80m), sectors[], note(mono_only)` |
| `/perception/status` | status_pub | 2Hz | `temp_c, freq_mhz, motion_blocked, throttled, follow_mode, gaze_locked` |
| `/perception/speech` | voice 各节点 | 事件 | `{stamp, tag, text}` |
| `/perception/face_center` | face_center | ~5Hz | 全量原始状态（bbox/track_id/face_conf/eye_px…） |

## 二、出口话题（`/vision/*`，动作层只吃这三个）

| 话题 | 频率 | 字段 |
|---|---|---|
| `/vision/follow` | 10Hz | `cmd(forward/stop), speed, reason, dist_m, mode` |
| `/vision/front_safe` | 5Hz | `safe, dist_m(=min(目标,最近的人)), target_m, nearest_m, limit_m(1.0), reason(ok/near/unknown), src` |
| `/vision/face_location` | 5Hz | `found, src, cx, cy, err_deg, yaw_deg, pitch_deg, dist_m, need_base` |

**失效兜底**：`front_safe` 1 秒无测距 → `safe:false / unknown`；`follow` 1.5 秒无上游 → `cmd:stop / stale`。
动作层用 `follow.cmd==forward AND front_safe.safe` 取与。

## 三、触发条件

| 识别 | 条件 | 结果 |
|---|---|---|
| OK 手势 | 拇指-食指 <0.42×掌尺度、≥2 指伸直、spread>0.55、手框≥46px、连续 4 帧（≈1.6s） | 进 FOLLOW → `follow.cmd=forward` |
| 手掌过肩 | 食/中/无名/小指至少三指伸直、拇指-食指 ≥0.45×掌尺度（**此阈值尚未用真人标定**）、**掌心**高于肩线（脸框推：脸顶+1.45×脸高；无脸框时退回画面高度 58%）、连续 4 帧 | 退 FOLLOW → `stop` + 语音「好，我停下了」 |
| 跟随时锁定目标换人 | FOLLOW 期间 `track_id` 连续 3 帧变成另一个号 | **停止并退出 FOLLOW**（语音「我看不到你了」）；要继续跟随须重新比 OK |
| 人距 <1.0m | 单目身高估算，取「目标」与「画面里最近的人」较小值 | `front_safe.safe=false(near)` + `follow.stop(near)` + `action_bridge` 近距闸一格不走 |
| 1.0–3.2m 且锁定 | — | `forward`，`speed=0.25+(d-1.6)×0.25`，夹 0.25–0.50 |
| 人距 >3.2m | — | `stop(far)`，`safe` 仍 true |
| 丢人 >2.5s | — | `stop(lost)` + 语音（仅 FOLLOW） |
| 头到限位且残差>16px | 距离 ≥1.2m | `need_base` 建议（仅供参考） |

## 四、串口独占（重要）

`face_center`（追视）和 `custom/arm_look/curious_look.sh` **都写 `/dev/ttyS1`**，通道还会撞
（CH16 颈旋转 / CH8 俯仰）。追视开着时不要跑 curious_look.sh / arm_look，否则头会被两边抢，出现抽搐。

## 五、动作层

`action_bridge.py` 是唯一把广播变成动作的地方：

- `forward` → `custom/walk/start.sh --walk --forward <0.2~0.3> --seconds 1.0`，一次一格（20~25cm）；
- 节奏按**脉冲起点**计时：周期 = 走 1 秒 + 停 0.35 秒（真实模式已修正，不再因为 walk.py 耗时变成 2.4 秒）；
- 三道闸：温度 `>limit_motion_c`（`bus_up.sh` 默认传 96，本板满负载常态 93~95°C）拒绝、`near_blocked`（测距<1.0m）拒绝、1.5s 无 follow_cmd 停手；
- `stop` → 什么都不做，脉冲自己停；`dry_run` 由 `bus_up.sh` 的 `DRY_RUN` 环境变量控制，默认 `false`（真走）。只看广播不动：`DRY_RUN=true bash bus_up.sh`。

不用 `q1_walk_server` 的 `/on`：那会长期占输入源，Q1 内部状态机一切换就僵住。

## 六、启动与停止

```bash
bash /home/sunrise/perception_pkg/start_test.sh   # 内含 restart，不能只 start
bash /home/sunrise/perception_pkg/stop_all.sh
python3 /home/sunrise/perception_pkg/peek.py /vision/follow   # 单条看数据
# 纯逻辑回归（20 条断言，无需相机，不动底盘、不出声）
sudo systemctl stop perception_stack
PERCEPTION_MUTE=1 DRY_RUN=true bash bus_up.sh && sleep 3
source /opt/tros/humble/setup.bash && PERCEPTION_MUTE=1 python3 sim_test.py
bash stop_all.sh
```

## 七、现场测试条件

| 项目 | 距离 | 保持 | 判合格 |
|---|---|---|---|
| 追视正脸 | 0.8–1.2m | 站 2s | `gaze.locked=true`，`err_deg` 收到 ±8° 内，`yaw_now` 5s 内变化 <2° |
| 追视横移 | 同上 | 左右各 30cm，每步停 2s | 人往画面中间走时 `err_deg` 绝对值一路变小；**2 秒内 `yaw_now` 变化 ≥5°**（1 秒内 ≥3°） |
| 追视背影 | 1.2–2.5m | 左右各 40cm，每步停 2s | 背影无脸，只验 `dist_m` 在 1.2–2.5 之间持续刷新、`front_safe.safe=true`；**不验头部跟踪**（那是新功能） |
| OK 手势 | 手离镜头 0.4–0.6m | 2s | `gesture_event.name=ok`、`follow.mode` IDLE→FOLLOW；语音「我们可以出发啦」（gesture_det）+「我跟在你后面」（follow_cmd） |
| 跟随 | 1.6–2.0m 起步 | 走 1.5m | `follow.cmd=forward`、`0.25≤speed≤0.50`、`dist_m` 递减、`safe=true`；真走时每格约 20~25cm |
| 近距停 | 人停下转身，机器人自己走到 1.0m 内 | 观察 10–20s | `dist_m` 落到 0.75–1.00、`follow.reason=near`、`safe=false(near)`；语音「有点近了」；`gaze.locked` 仍 true |
| 手掌过肩 | 1.0–1.5m，手举到肩线以上（不必过顶） | 2s | `gesture_event.name=palm, over_shoulder=true`、`mode` 回 IDLE；语音「好，我停下了」 |
| 丢人 | 侧身走出画面 | 躲到画面外 3s | FOLLOW 下 2.5s 后 `follow.reason=lost`；语音「我看不到你了」只播一次 |

**阶段 0 起栈**：`systemctl is-active perception_stack` = active；温度 < 96°C；`/vision/follow` 10Hz。
**现场看板**：`python3 live_test.py 180 2>&1 | tee /tmp/live_$(date +%H%M).log`，自动记 OK/过肩/近距/丢人次数与角度范围。

手部框小于 46px（约 1.5m 外）不做判定；正脸锁定眼睛间距 ≥14px。
头部左右软限位 ±20°（70~110），俯仰 85~110；只够覆盖正前方，人站侧面 30° 以外头会顶到限位、`need_base` 发 TURN_* 建议但无人执行——**测试时人站机器人正前方**。

**追视闭环参数（2026-12-07 调优）**：左右转头峰值 11°/s、俯仰单独慢速 6°/s，全程 S 型缓动；死区 16px；人体框高先低通再算测距，压逐帧跳变。相机光轴相对机身的固定偏置由 `yaw_offset_px / pitch_offset_px` 补偿，默认 0，现场让人站机身正前方、读 `cx` 与画面中心差值后再填。

## 八、多人场景（重要）

**追视选人不是「只看最前面的」，是「锁定优先」：**

1. 首次锁定按打分选：`面积占比×13 − 偏离中心×2 −(距离−1.5)×1.2`，正脸额外 +0.6；连续性奖励只在近处（<2.5m）候选上给。面积大 ≈ 近、偏离小 ≈ 正对，距离近优先于背景远处的人。
2. 锁定之后按 `track_id` 认人：**被锁的人还在画面里、且没缩成远处小框（≤2.8m、框高≥80px）才续跟**；走远或被别人顶替就落到打分重选。
3. 被锁的人消失：只剩一个候选且消失 >1.5s → 直接接管；仍有多个候选 → 新面孔必须连续出现满 `switch_hold=2.0s` 才切，等待期内云台钉住不动。
4. 所以多人时表现是「跟定一个人」，不会在人群里来回甩；缺点是**一开始锁错人（比如工作人员）会一直跟到那个人出画 2 秒**。
5. **跟丢的判据是换人，不是画面里没人**：被锁的人出画后追视会去锁背景里的别人，`direction` 一直是 `LOCK`，
   所以跟随层按 `track_id` 认人——跟踪号连续 3 帧变了就停止并退出 FOLLOW。
   **代价：同一个人走开再回来也会拿到新跟踪号，同样算跟丢，需要重新比 OK。**
   **比 OK 时头部必须正对着你**（你在画面里最大、最居中），否则记下的就是别人的跟踪号。
   2026-12-07 实测：手掌过肩没反应，就是因为头锁着背景里坐在桌前的人（1.9–2.1m），操作者根本不在画面里。

**安全闸和追视是分开的**：`front_safe` 和 `action_bridge` 都取 `min(目标距离, 最近的人)`。
跟着 A 走时 B 横穿到机器人前面，即使 B 不是被锁目标，也会触发近距停。
日志会写成 `近距闸：目标 1.82m / 最近的人 0.86m，一格都不走`，一眼看出是谁挡的。

**已知局限**：`nearest_m` 是单目身高估算，误差可达 1.4 倍；蹲着的人会算远、贴到镜头出框的人会算近。
它只适合当「减速/停一下」的软闸，不能当急停。现场演示仍需人控急停。

## 九、节点负载分级（空闲可关）

**重负载（模型推理，发热主因）：**

| 节点 | 职责 | 空闲可否关 |
|---|---|---|
| `hand_lmk_detection` | 手部 21 点模型 | 不可关，OK / 手掌的触发源 |
| `mono2d_body_detection` | 人体检测模型 | 纯手势测试可关；追视 / 跟随离不开它 |
| `stereo_upright` / `stereo_range` | 双目处理 | 可关，本场地双目相关性 0.11，不可用 |

**轻负载（纯规则 / 状态机 / 广播，不吃模型）：**

| 节点 | 职责 | 说明 |
|---|---|---|
| `gesture_det` | 手势几何规则判定 | 轻，常驻即可 |
| `follow_cmd` | 跟随状态机 | 轻，常驻即可；IDLE 不出 forward |
| `action_bridge` | 脉冲调度，唯一调 walk 的地方 | 轻，没收到 forward 不调动作脚本 |
| `status_pub` / `vision_out` | 状态采集 / 三个出口聚合 | 轻 |
| `img_relay` / `thermal` | 图像转发 / 温度采集 | 轻 |
| `face_center` | 追视闭环 + 2Hz 叠加图 | 中等，不跑模型，只吃检测结果 |
| `servo_web` | 串口舵机服务 | 常驻，占 `/dev/ttyS1` |

结论：空闲时省算力应关重负载模型（尤其双目），不要为省算力去后启动
`follow_cmd` / `action_bridge` 这两个轻节点——冷启动延迟和事件丢包的代价
大于它们省下的那点负载。

## 十、已知限制

- 满负载常态 **93–95°C**。`bus_up.sh` 已默认传 `limit_motion_c:=96`，不再用 93 卡死真前进；要改回保守值：`LIMIT_C=93 bash bus_up.sh`。
- `custom/walk/walk.py` 2026-12-07 修了一个潜伏 bug：`Controller.__init__` 里 `self.clients = {...}` 撞上 rclpy `Node` 的只读属性 `clients`，链路一通就报 `can't set attribute 'clients'`。已改为 `svc_clients`，`./start.sh --check` 现返回 `CHECK PASSED`（原文件备份 `walk.py.bak_1207`）。
- 头部软限位 CH16 仅 70~110（±20°），1m 处只覆盖左右 ±36cm。
- 单目测距误差可达 1.4 倍；双目在本场地相关性 0.11，不可用。
- `/perception/body_turn` 这个历史话题现在没有发布者了，忽略即可。
