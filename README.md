# Unitree R1 · 三球交叉杂耍

**Three-Ball Cascade Juggling in MuJoCo** · R1 EDU 26DoF · 双 Dex3-1 灵巧手

R1 在原地交替抛接红、黄、蓝三只球。34 秒演示中连续完成 **96 次有效接球**，每只球各 32 次。两分钟耐久测试完成 **341 次**。点击下图可下载带头部相机画面的 1080p 演示。

[![左侧是 R1 全身，右侧是随头部转动的相机画面，白圈与青色十字分别标出观测值和滤波估计](outputs/dual_cover.jpg)](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_dual_mild_1080p.mp4)

[轻度模拟视觉 · 34 秒](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_dual_mild_1080p.mp4) · [中度模拟视觉 · 34 秒](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_dual_moderate_1080p.mp4) · [连续杂耍 · 120 秒](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_endurance_120s.mp4) · [全部视频与耐久轨迹](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/tag/v1.0.0)

## 快速开始

已在 **Ubuntu 22.04.5、Python 3.13.9、MuJoCo 4.1.0** 上验证。需要 Git、Bash、支持 `venv` 的 Python 3.12–3.14，推荐 3.13。Ubuntu 22.04 默认的 Python 3.10 无法安装这组依赖。

```bash
git clone https://github.com/zhangyulai/R1-three-ball-cascade-judggling.git
cd R1-three-ball-cascade-judggling
./run.sh
```

第一次启动会在项目内创建 `.venv`，从 PyPI 安装[锁定版本的依赖](requirements.txt)。模型、网格和控制参数随仓库提供。物理仿真在 CPU 上运行，无需强化学习权重、ROS 或机器人 SDK。

- **有图形桌面**时，默认打开实时窗口，运行 34 秒三球杂耍。按空格暂停或继续，按 Esc 退出。
- **无图形桌面**时，默认执行物理测试。也可显式运行 `./run.sh --mode test --name first_run`。默认条件下应看到连续接球 96 次、分球计数 `[32, 32, 32]`、达到阶段门槛 `True`。
- **只想看视频**时，直接下载 [GitHub Releases](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/tag/v1.0.0) 中的 MP4 即可。

### 实时机位

| 快捷键 | 1 | 2 | 3 | 4 | 5 |
| --- | --- | --- | --- | --- | --- |
| 视角 | 正面 | 侧面 | 斜前方 | 主机位 | 头部相机 |
| `--camera` | `front` | `side` | `oblique` | `main` | `head` |

实时窗口每次显示一个机位。运行 `./run.sh --mode live --camera head` 可从机器人视角开始。分屏用于录像，左右两幅画面共用同一个仿真时刻。

## 从单球到三球

在项目根目录选择任一命令。各阶段可以独立启动，默认使用轻度模拟视觉。

| 任务 | 启动命令 | 时长 | 有效连续接球 | 演示 |
| --- | --- | ---: | ---: | --- |
| 单手单球 | `./run.sh --phase 2` | 22 s | 21 | [斜前方](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase2_oblique.mp4) |
| 双手单球 | `./run.sh --phase 3` | 23 s | 22 | [正面](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase3_front.mp4) |
| 双手双球 | `./run.sh --phase 4` | 34 s | 48 | [正面](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase4_front.mp4) |
| 三球交叉 | `./run.sh --phase 5` | 34 s | 96 | [正面](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase5_front.mp4) · [侧面](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase5_side.mp4) · [斜前方](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase5_oblique.mp4) |
| 三球耐久 | `./run.sh --mode test --seconds 120 --name endurance_demo` | 120 s | 341 | [连续录像](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_endurance_120s.mp4) |

**计数规则**　开场时红球在左手，黄球在右手，蓝球从离地约 1.448 m 处由静止自由下落。首次接住蓝球只用于启动，计分从机器人抛出的球开始。球必须落在正确的手中，并满足接触时长、相对速度和稳定性要求。片尾仍在飞行的球不计分。详见[阶段门槛与完整数据](EXPERIMENTS.md)。

## 视觉如何参与控制

默认 `mild` 模式在仿真中采样三维球心位置，加入延迟、噪声和丢测，用卡尔曼滤波估计飞行状态，再预测落点并修正手臂动作。球的身份已知。**头部相机 RGB 画面只用于观察，控制器不做图像识别。** 画面中的白圈表示最新送达的观测，青色十字表示滤波估计。

| `--vision` | 观测方式 | 延迟 | 单球丢测概率 | 三球实验 |
| --- | --- | ---: | ---: | --- |
| `mild` | 100 Hz，轻度噪声 | 16 ms | 2% | [10/10 通过](outputs/trials_mild.json) |
| `moderate` | 60 Hz，中度噪声 | 24 ms | 5% | [10/10 通过](outputs/trials_moderate.json) |
| `off` | 直接读取 MuJoCo 位置和速度 | 无 | 无 | [对照数据](outputs/trials.json) |

两档实验各用 100–109 共 10 个种子，每次运行 34 秒。初始球心水平位置各轴扰动 ±0.25 mm，掌中球初始高度增加 0.75 mm。通过率只代表该组仿真条件。[观测误差图](outputs/vision_comparison.svg) · [视觉独立复算](outputs/vision_audit.json)

## 录制 1080p 视频

录制使用 MuJoCo 离屏渲染，需要可用的 EGL、FFmpeg 和 ffprobe。以下命令每次运行一轮完整任务。

```bash
# 复现主片的外部机位与头部相机分屏
./run.sh --mode record --vision mild --fps 30 --name dual_mild

# 中度模拟视觉
./run.sh --mode record --vision moderate --fps 30 --name dual_moderate

# 仅录制斜前方全身视角
./run.sh --mode record --camera oblique --no-dual-view --fps 50 --name external
```

文件写入 `outputs/runs/`。同一名称对应事件报告 `.json`、逐毫秒轨迹 `.npz` 和录像 `.mp4`。默认名称为 `latest`，重复使用名称会覆盖同名文件。可用 `./run.sh --help` 查看全部选项。

## 验证物理结果

```bash
# 包含站姿截图、阶段 2–5 顺序验收和电机指令回放，需要 EGL
./run.sh --verify

# 无需重新渲染，直接对仓库中的参考轨迹进行独立复算
./run.sh --help >/dev/null
(
  source ./local.env
  python -m unittest discover -s tests -p 'test_*.py'
  python tools/audit.py outputs/phase{2,3,4,5}.npz
  python tools/audit_vision.py outputs/phase5.npz outputs/vision_moderate.npz
)
```

`--verify` 会刷新 `outputs/phase1.json` 和三张站姿截图，新轨迹写入 `outputs/recheck/`。普通 `--mode test` 请查看报告中的 `pass` 字段。若用于自动验收，请使用 `--verify`。

[物理复算](tools/audit.py)只使用初始化状态和后续电机指令重新积分，对比位置、速度、掌心、接触与法向力。两分钟测试的红、黄、蓝计数分别为 114、114、113。[耐久测试记录](outputs/runs/endurance_120s.json) · [复算报告](outputs/endurance_audit.json)

## 仿真边界与代码入口

- **站立**　基础模型为 R1 EDU 26DoF 和双 Dex3-1。运行时固定骨盆、双腿和腰部，保留双臂、头部和手指运动。此任务不验证动态平衡或行走。[站姿](outputs/stance_oblique.png) · [场景代码](cascade/scene.py)
- **交互**　球为直径 70 mm、质量 55 g 的自由体。重力、掌面和手指接触决定飞行与接球，未绑定小球或重置飞行轨迹。保留原机器人配色和 MuJoCo 棋盘地面。[配色核查](outputs/model_colors.json)
- **控制**　每臂 5 轴，阻尼最小二乘 IK 优先求解掌心位置和掌面法向，放松绕法向旋转。五次插值生成参考轨迹，关节 PD 和动力学补偿下发力矩。三球每 350 ms 交替出手。[轨迹规划](cascade/plan.py) · [在线修正](cascade/preview.py) · [关节控制](cascade/control.py)
- **参数**　[抛接时序与增益](configs/best.json) · [手型、IK 与限幅](configs/robot.json) · [视觉传感器](configs/vision.json)

若终端找不到合适的 Python，请先确认 `python3.13 --version` 和 `venv` 可用。没有图形桌面时用 `--mode test`。仅离屏录像失败时，请检查 EGL 驱动与 `ffmpeg -version`、`ffprobe -version`。

## 资料与署名

[完整实验文档](EXPERIMENTS.md)保留了控制细节、调参前的失败结果、压力测试、视频校验、耐久轨迹下载和上游版本。

项目使用 [G1 三球杂耍](https://github.com/shaoxiangm/g1-three-ball-cascade-juggling) 的部分轨迹算法、[Spur](https://github.com/cooplabs/spur) 的 R1 与双 Dex3-1 模型，以及 [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco) 的场景参考。相关许可与[署名说明](assets/Spur.NOTICE)随模型保留。项目仅用于仿真。
