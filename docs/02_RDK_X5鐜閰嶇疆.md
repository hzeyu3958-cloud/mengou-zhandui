# 02 RDK X5 环境配置

> 目标：板端跑最新 RDK OS（Ubuntu 22.04 + TROS humble），PC（Windows）只做烧录、SSH、看网页。
> 官方文档总入口：https://developer.d-robotics.cc/rdk_doc/

## 1. 板端系统（一次性）

1. 下载 RDK X5 最新镜像（**RDK OS ≥ 3.5.0**，Model Zoo 的 rdk_x5 分支要求）：
   - 官方资料页：https://developer.d-robotics.cc/information
   - 亚博配套教程/镜像：https://www.yahboom.com/study/RDK_X5
2. Windows 上用 **Rufus**（已装 `D:\Rufus\rufus-4.15.exe`，桌面有快捷方式）把 `.img` 烧进 ≥32GB 高速 TF 卡：选中 img 后若弹窗询问，选 **DD 镜像模式** 写入。（balenaEtcher 也可以，但体积大没必要。）
3. 插卡上电。首次配置 WiFi/有线网，让板子能上网。
4. 查 IP：路由器后台，或板上接 HDMI 看。默认用户/密码以镜像说明为准（官方镜像常见 `root/root` 或 `sunrise/sunrise`）。

> **Type-C 直连（实测 2026-11-21，镜像 3.5.0 desktop）**：用数据线把板子"闪连接口"（Type-C）接到电脑，系统启动后 PC 出现 RNDIS 网卡（设备管理器 "Remote NDIS Compatible Device"）。给该网卡静态配 `192.168.128.2/24`，然后 `ssh root@192.168.128.10`（密码 root）。注意官方文档的 `10.114.114.114` 对 X5 不适用；PC 侧 DHCP 拿不到地址，必须手动静态配。CDC ECM 接口在 Windows 上报错属正常（无驱动，不影响 RNDIS）。
> 前提：Windows 网络栈健康。本机曾因网络栈损坏导致所有新装网卡卡错误 56，用"网络重置"修复后才通（详见当天排障记录）。

## 2. PC 端工具（Windows）

| 工具 | 用途 |
|---|---|
| Windows Terminal / MobaXterm | `ssh 用户名@板子IP` |
| Rufus（D:\Rufus，已装） | 烧录镜像（DD 模式） |
| VS Code + Remote-SSH 插件（已装） | 直接在板上写代码（推荐主力方式） |
| Chrome/Edge | 看 `http://板子IP:8000` 的图像 Web 预览 |
| 串口助手（如 SSCOM） | 在 PC 上先测 24 路舵机板协议 |

Git 拉 GitHub 慢时（本机有 7980 代理）：
```bash
git config --global http.proxy http://127.0.0.1:7980
# 板端没有这个代理，板端拉不动就用 PC 拉完 scp 过去，或走 atomgit 镜像
```

## 3. 板端基础环境（SSH 上板后）

```bash
# 更新软件源并升级 TROS（源里已带 archive.d-robotics.cc）
sudo apt update
sudo apt upgrade -y

# ⚠️ 板子无 RTC 电池：每次断电重启后系统时钟会回到 2000 年，
#    apt 会报 "Release file is not valid yet" 拒绝所有源。
#    先对时再 apt（NTP 不可用时手动设）：
sudo timedatectl set-timezone Asia/Shanghai
sudo date -s "2026-11-21 18:00:00"   # 换成当前时间

# 确认 TROS humble 已装（官方镜像自带；缺了就装）
apt show tros-humble || sudo apt install -y tros-humble

# 每次开新终端都要 source（建议写进 ~/.bashrc）
source /opt/tros/humble/setup.bash
echo "source /opt/tros/humble/setup.bash" >> ~/.bashrc

# 常用工具
sudo apt install -y git python3-pip python3-serial
```

或直接执行本仓库 `scripts/01_setup_rdk_x5.sh`。

> 注意：TROS 大版本升级（如 humble 换版本）要靠**重烧新镜像**，不要 apt 跨版本硬升（官方 FAQ 明确）。

## 4. 跑通双目相机 GS130W

资料：https://www.yahboom.com/study_module/GS130W
官方手册：https://developer.d-robotics.cc/accessories_stereo_camera_doc/stereo_camera_gs130w/quick_start

```bash
# 断电插好两路 MIPI 排线后上电
source /opt/tros/humble/setup.bash

# 双目采集
ros2 launch mipi_cam mipi_cam_dual_channel.launch.py mipi_image_width:=1280 mipi_image_height:=1088

# 另开终端：带 Web 预览的启动方式
ros2 launch mipi_cam mipi_cam_dual_channel_websocket.launch.py
# PC 浏览器打开 http://板子IP:8000 → 左上方"Web 端展示"
```

看到双目实时画面 = 相机链路 OK。

## 5. 跑通 R1 麦克风阵列

资料：https://www.yahboom.com/study/R1_6_MIC

- **接两个 USB 口**：UAC 口（供电+降噪音频）→ USB3#2，串口控制线 → USB3#3（端口规划见 docs/01 / 接线图_revC）。
- 按亚博教程写 udev 规则绑别名 `lg_speech_uac`（2208:0001）/ `lg_speech_serial`（1a86:7523）；与舵机板 dongle 同 ID 时加 `ATTRS{devpath}` 区分。
- 出厂唤醒词 **"小飞小飞"**（教程里演示的"你好小亚"是改过的），可按教程换成自定义词（比如"小萌小萌"）。
- 验收：`arecord -l` 看到 ListenGo 设备；`arecord -D hw:X,0 -r 16000 -f S16_LE -t wav test.wav` 录一段能放；喊唤醒词 → 串口 JSON 出唤醒事件/角度。
- 喇叭是套餐另购的 USB 设备（占 #4），R1 本体不带喇叭；AEC 参考信号线可选。
- 后续对话链路可用 TROS 的 `hobot_audio` / `hobot_chatbot` / `hobot_tts`（见 docs/03），也可先用 R1 自带离线识别做最小闭环。

## 6. 舵机链路

1. 从亚博资料页/网盘下 16 路舵机板协议 + 上位机。
2. PC 串口助手发协议帧 → 单个舵机点动成功。
3. 驱动板 USB 接 X5 → `ls /dev/ttyUSB* /dev/ttyACM*` 确认设备号。
4. 板端 `pip3 install pyserial`，用 Python 复现同一帧 → 11 路逐个点动，记录每个舵机的**中位/上下限位脉宽**（装好机构后必做，防撞坏）。

## 7. 验收清单

- [ ] SSH / VS Code Remote 上板正常
- [ ] `tros-humble` 版本确认，`ros2 topic list` 可用
- [ ] 双目 Web 预览出图
- [ ] 唤醒词触发有输出
- [ ] 11 舵机逐个点动 + 限位已记录
- [ ] 独立舵机电源供电，长时间运行不掉电复位