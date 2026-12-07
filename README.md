# 萌偶战队 · 表情机器人头（DDC 2026）

DDC 2026 参赛项目。一个 **11 自由度表情机器人头**：颈部 2（俯仰 / 左右转）+ 面部 8（左右眉内外侧、左右耳、左右嘴角）+ 下颌 1。
头部装在启元 Q1 人形机器人颈部，由 **RDK X5** 驱动，通过 24 路舵机控制板统一发 PWM。

核心能力：

| 能力 | 实现 |
|---|---|
| 面部表情 | 表情库（`face/expressions.sh`）+ 网页按钮一键播放 |
| 11 路单独微调 | 网页滑条实时拖动，附软限位保护 |
| 手动联动 | Q1 抬哪侧手，头就转向那侧并演一段"好奇"表情（眉/嘴/耳联动） |
| 待机表情 | `face/idle_face.sh` 循环小动作，脸不僵住 |
| Q1 动作控制 | 走 / 停 / 原地转身 / 挥手 / 预设动作 / 播放录制动作，网页一键触发 |
| 紧急暂停 | 一个按钮同时停面部舵机与 Q1 运动 |

---

## 1. 系统架构

```text
┌─────────────────────────── RDK X5（主控） ───────────────────────────┐
│                                                                      │
│  浏览器 ──HTTP:8080──▶ web/servo_web.py ──串口 /dev/ttyS1──▶ 24 路舵机板 ──▶ 11 路面部舵机
│                              │                    9600 8N1            │
│                              │  ▲ 实时读表情库 face/expressions.sh     │
│                              │                                         │
│                              └──HTTP:8081──▶ q1/q1_walk_server.py      │
│                                                   │ ROS2 / DDS         │
│  face/arm_look.py ──HTTP:8082──▶ joint-web（外部依赖）                  │
│        │                          ▲ 缓存 Q1 /upper_body_joint_states   │
│        └──▶ face/curious_look.sh ──串口 /dev/ttyS1──▶ 面部舵机          │
└──────────────────────────────────┬───────────────────────────────────┘
                                   │ RJ45 网线直连（10.1.1.0/24）
                            ┌──────▼──────┐
                            │  启元 Q1     │  10.1.1.100
                            └─────────────┘
```

**信号流要点**

- `servo_web.py` **独占** `/dev/ttyS1`，是面部舵机的唯一出口；`arm_look.py` 与表情脚本同样直接写这个串口，**彼此不互相通知**，所以不要让网页的"走路联动"与 `arm_look.py` 同时运行（帧会交错）。
- `q1_walk_server.py` 是唯一向 Q1 发指令的 ROS2 节点，`servo_web.py` 只做 HTTP 代理（`q1_proxy`），不碰 DDS。
- `arm_look.py` 对 Q1 **全程只读**：不 import rclpy、不发任何话题或服务，只轮询 joint-web 的 HTTP 缓存。

---

## 2. 目录结构

```text
.
├── web/servo_web.py            # 面部舵机网页上位机（8080），独占 /dev/ttyS1
├── q1/q1_walk_server.py        # Q1 运动控制服务（8081），ROS2 节点
├── face/
│   ├── arm_look.py             # 抬手检测 → 触发"看向人"编排
│   ├── curious_look.sh         # 转向 + 挑眉 + 嘴开合 + 甩耳 + 回中（5.6s）
│   ├── idle_face.sh            # 待机表情循环
│   ├── expressions.sh          # 表情库（CLI 交互 + 网页共用 PRESETS 段）
│   └── README_arm_look.md      # 抬手联动的完整设计说明与踩坑记录
├── servo/                      # 舵机抽象层（角度→脉宽映射、软限位）
│   ├── servo_driver.py / servo_demo.py / servo_map.yaml / README_接线.md
├── servo_agent_handoff/        # 24 路舵机板交付包：协议、接线、排障、零依赖示例
├── scripts/
│   ├── 01_setup_rdk_x5.sh      # 板端环境：升级 TROS、装依赖
│   ├── 02_clone_repos.sh       # 拉取 Model Zoo / mipi_cam / hobot_dnn
│   └── 03_servo_driver.py      # 24 路板串口驱动（move/multi/stop/sweep）
├── docs/
│   ├── 01_硬件与舵机分配.md     # 11 路通道、选型、供电、端口接线
│   ├── 02_RDK_X5环境配置.md     # 烧录、环境、相机、麦克风、验收清单
│   ├── 07_舵机选型与供电核算.md  # 电流/功率核算
│   ├── 09_舵机协议.md           # 24 路板 ASCII 指令集
│   ├── 接线图_revC.png / 电源树_revG.png
└── requirements.txt
```

---

## 3. 运行环境与版本

| 项 | 版本 |
|---|---|
| 主控板 | D-Robotics RDK X5 |
| 系统 | RDK OS **≥ 3.5.0**（Ubuntu 22.04 + TROS humble） |
| Python | 3.10（镜像自带） |
| pyserial | ≥ 3.5（镜像自带 3.5） |
| ROS2 | TROS humble，`source /opt/tros/humble/setup.bash` |
| Q1 SDK | **v1.1.8.0**（提供 `aimdk_msgs` 与 `examples/python`） |
| 机器人本体 | 启元 Q1 人形机器人 |
| 舵机控制板 | 众灵 ZL-IS2 24 路（24 PWM + 8 组总线口） |
| 舵机 | 颈部 TOP S55 ×2、眉/耳/脸颊 SERVOMY SDS2451 ×8、下颌 OCS-351BL ×1（全 HV 8.4V） |

依赖安装：

```bash
pip3 install -r requirements.txt     # 实际只装 pyserial
```

`rclpy`、`aimdk_msgs`、`common.mc_action_switcher` 不走 pip，需在板端各自 source（见 `requirements.txt` 注释）。

---

## 4. 硬件连接

### 4.1 面部舵机链路（本仓库 `web/` `face/` 实际使用）

```text
X5 40PIN UART1  →  24 路舵机板用户串口  →  板产生 PWM  →  11 路舵机
     /dev/ttyS1        TX/RX 交叉、GND 共地
```

| 参数 | 值 |
|---|---|
| 设备 | `/dev/ttyS1` |
| 波特率 | **9600**，8N1，raw，无流控 |
| 帧格式 | `!M,<过渡毫秒>,<通道字母><4位脉宽>,...` |
| 急停 | `!STOP` |
| 脉宽换算 | `pulse = 1400 + (角度 - 90) * 10`（µs） |

11 路通道映射（`servo_web.py` 的 `JOINTS` / `NAMES`；帧内通道字母 = `CHANNELS[id-1]`）：

| 舵机编号 | 通道字母 | 部位 | 中位角度 | 软限位（网页） |
|---|---|---|---|---|
| 1 | A | 左嘴角 | 100 | 60–140 |
| 21 | U | 右嘴角 | 100 | 60–140 |
| 13 | M | 嘴巴开合 | 135 | 40–135 |
| 7 | G | 左眉外侧 | 100 | 30–170 |
| 19 | S | 右眉外侧 | 100 | 30–170 |
| 6 | F | 左眉内侧 | 100 | 50–140 |
| 23 | W | 右眉内侧 | 100 | 50–140 |
| 5 | E | 左耳朵 | 110 | 0–180 |
| 24 | X | 右耳朵 | 70 | 0–180 |
| 8 | H | 颈部俯仰 | 90 | 70–110 |
| 16 | P | 颈部左右转 | 90 | 50–130 |

> 表情脚本（`curious_look.sh` / `idle_face.sh`）只发 8–9 个通道，耳朵限位取得更保守（左 70–130、右 50–110），以各脚本内的 `LIMITS` 为准。

### 4.2 X5 ↔ Q1

- RJ45 **网线直连**（不走路由器）：X5 `eth0` = `10.1.1.99/24`，Q1 = `10.1.1.100`。
- ROS2 DDS 同网段自动发现，无需额外配置；`q1_walk_server.py` 直接调用 Q1 的 `/aimdk_5Fmsgs/srv/*` 服务。

### 4.3 供电

- Q1 颈部 XT60 **24V** → 两片隆星 35V20A 降压：
  - **5V → X5 Type-C（PWR 口）**，官方 5V/5A，满载板端 ≥ 4.9V；
  - **8.4V → 舵机板电源端子**，舵机三线直插 CH1–CH11 取电。
- **11 个舵机绝不能从 RDK X5 取电。**
- 板电源端子并 470–1000µF/16V 低 ESR + 100nF 吸收启动浪涌。
- 上电顺序：先 X5 / 逻辑电 → 再舵机动力电。

详细核算见 `docs/07_舵机选型与供电核算.md`，接线图见 `docs/接线图_revC.png`、`docs/电源树_revG.png`。

---

## 5. 运行方法

### 5.1 板端环境（一次性）

```bash
bash scripts/01_setup_rdk_x5.sh      # 升级 TROS、装 pyserial、写 bashrc
bash scripts/02_clone_repos.sh      # 可选：Model Zoo / mipi_cam / hobot_dnn
```

> 板子无 RTC 电池，断电重启后时钟回到 2000 年，`apt` 会报 "Release file is not valid yet"。先 `sudo date -s "..."` 对时再 `apt`。

### 5.2 面部表情网页（8080）

```bash
python3 web/servo_web.py
# 浏览器打开 http://<板子IP>:8080
```

- 表情按钮：由 `face/expressions.sh` 的 `PRESETS` 段生成，**每次请求实时读文件**，改完刷新网页即可看到新按钮（无需重启）。
- 11 路滑条：实时拖动，角度受软限位保护。
- Q1 控制区：走 / 停 / 转身 / 挥手 / 预设动作 / 播放录制动作 / 紧急暂停。

### 5.3 Q1 运动控制服务（8081）

```bash
source /opt/tros/humble/setup.bash
source <Q1-SDK>/install/local_setup.bash     # 提供 aimdk_msgs
python3 q1/q1_walk_server.py
```

`q1_walk_server.py` 顶部把 Q1 SDK 的 `examples/python` 加进 `sys.path`，用于 `common.mc_action_switcher`（动作模式切换，切到 `BIPED_WHOLE_BODY_CTRL` 才能播预设/录制动作）。换 SDK 路径需改这一行。

接口一览：

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/status` | 节点状态、当前指令、错误信息 |
| POST | `/on` | 开始走，`{forward, lateral, angular}` |
| POST | `/off` `/stop` | 停止 |
| POST | `/t180` | 原地转身 180° |
| POST | `/wave` | 挥手 |
| POST | `/motion` | 按名字切动作 |
| POST | `/preset` | 播预设动作，`{id}` |
| POST | `/playfile` | 播录制动作，`{name}` |
| POST | `/estop` | 紧急暂停闩锁，拒绝后续新指令 |
| POST | `/resume` | 解除闩锁 |

> `/preset` 与 `/playfile` 受理后会**同步等待最多 4 秒**取 Q1 的真实结果，Q1 拒绝时直接返回 `error`（而不是只报"已受理"）。

### 5.4 抬手联动

```bash
python3 face/arm_look.py --dry-run          # 只检测打印，不动舵机
python3 face/arm_look.py --test-look left   # 单独演一次整段动作（标定用）
python3 face/arm_look.py                    # 正式运行
python3 face/arm_look.py --threshold 25     # 走路摆臂误触发时调大
python3 face/arm_look.py --flip-pan         # 转头方向反了，一键翻转
```

检测逻辑（详见 `face/README_arm_look.md`）：启动采 2 秒关节帧取中位数作"自然下垂"基线 → 某侧肩 pitch/roll 偏离基线 > `threshold`（默认 15°）且持续 0.4s 触发 → 触发 15° / 回位 8° 的回差死区 → 冷却 3s 从动作真正结束算起 → 脏基线自愈。

单独跑表情脚本：

```bash
bash face/curious_look.sh left        # DRY=1 只打印帧
bash face/idle_face.sh                # 待机循环；ROUNDS=1 只跑一轮
bash face/expressions.sh              # CLI 交互式点表情
```

### 5.5 开机自启（systemd）

```ini
# /etc/systemd/system/servo-web.service
[Unit]
After=network.target
[Service]
User=sunrise
ExecStart=/usr/bin/python3 /home/sunrise/servo_web.py
Restart=on-failure
[Install]
WantedBy=multi-user.target
```

```ini
# /etc/systemd/system/q1-walk.service
[Unit]
After=network.target
[Service]
User=sunrise
ExecStart=/bin/bash -c 'source /opt/tros/humble/setup.bash; source <Q1-SDK>/install/local_setup.bash; exec python3 /home/sunrise/q1_walk_server.py'
Restart=on-failure
[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now servo-web q1-walk
```

---

## 6. 表情库格式

`face/expressions.sh` 中 `<<'PRESETS' ... PRESETS` 段，每行一个表情：

```text
名称  过渡毫秒  [舵机编号 角度]...
```

```text
中性 1200
悲伤 1200 7 170 19 170 6 140 23 140
微笑 1200 1 120 21 80
惊讶 700 13 65 7 65 19 65 6 125 23 125
```

- 未写出的关节自动回到 `REST` 中位。
- 脚本会校验：通道号必须是 `JOINTS` 内的合法编号、角度不得超出 `LIMITS`，**任一项不合法则整条指令不发**（避免半截动作撞机构）。
- 同一段既被网页 `load_presets()` 解析成按钮，也被脚本自身的 CLI 使用。

---

## 7. 最小复现步骤

```bash
# 1. 板端起表情网页，浏览器点"微笑" → 嘴角上抬
python3 web/servo_web.py

# 2. 不接舵机先验帧（不会动）
DRY=1 bash face/curious_look.sh left

# 3. 起 Q1 控制服务，网页点"前进" → Q1 走起来
source /opt/tros/humble/setup.bash && source <Q1-SDK>/install/local_setup.bash
python3 q1/q1_walk_server.py

# 4. 抬手联动（需 joint-web 在 8082 提供 /api/joints）
python3 face/arm_look.py
```

---

## 8. 已知限制

1. **录制动作清单拿不到。** Q1 的 `/aimdk_5Fmsgs/srv/GetCustomMotionList` 在 SDK 里没有类型定义；抓 DDS 发现包只能拿到类型名与哈希，固件不发完整 TypeObject，字段名无法还原（按猜测定义编译的客户端调用会**静默超时**）。因此网页不提供录制列表，"播放录制动作"需手填完整文件名 `名称_<时间戳>_<编号>.csv`。
2. **joint-web（8082）不在本仓库。** 它负责把 Q1 的 `/upper_body_joint_states` 缓存成 `/api/joints`，是 `arm_look.py` 的前置依赖。复现时需自备等价服务，或改 `arm_look.py` 里的 `JOINTS_URL`。
3. **公开的表情库是 21 个表情的版本。** 板上运行版为 26 个（多出看向左 / 看向右 / 看向我等），待补。
4. **转头物理方向未最终确认。** 现场若发现反了，用 `--flip-pan`。
5. **Q1 走路摆臂可能误触发抬手检测**，调大 `--threshold` / `--sustain`。
6. **两套串口指令形态并存。** 面部表情链路用 `9600 + !M 帧`（`web/`、`face/`）；`servo_agent_handoff/`、`scripts/03_servo_driver.py`、`docs/09_舵机协议.md` 记录的是 24 路板的 `115200 + #000P1500T1000!` 单路/多路指令。换板或换固件时需同步修改，参数以各自代码为准。

---

## 9. 安全说明

本仓库**不含任何 API Key、访问令牌、私钥或个人凭据**。

- 文档中出现的 `root/root`、`sunrise/sunrise` 是 RDK 官方镜像的出厂默认凭据，非本项目密钥。
- 内网地址（`10.1.1.0/24`、`192.168.128.0/24`）与板上路径（`/home/sunrise/...`）为实验环境记录，复现时按实际环境调整。
- 第三方网盘提取码已从文档中移除，统一改为指向官方资料页。

---

## 10. 致谢

- D-Robotics RDK X5 / TROS humble 生态
- 启元 Q1 SDK v1.1.8.0
- 众灵 ZL-IS2 24 路舵机控制器
