# R1 三球杂耍 · 控制与实验记录

[返回项目首页](README.md) · [全部成片和耐久轨迹](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/tag/v1.0.0)

## 双视角画面怎么读

`./run.sh --mode record` 在 `mild` 和 `moderate` 下默认录制分屏。左边是所选外部机位，右边是安装在 R1 原始 `head_camera` 点位的 MuJoCo 虚拟相机，跟随头部俯仰和偏航，局部向下倾斜 10°，垂直视场角 125°。两个画面共用同一物理步。宽视角下，靠近画面边缘的球会显得较长。

**右侧画面用于展示和核对。** 控制器输入仍是延迟送达的三维球心观测，头部相机的 RGB 像素不参与识别或控制。[分屏录制代码](cascade/dual.py) 将以下两组数据投影到当前头部视角。

- **白色圆圈**表示最新送达的观测。该次丢测的球不补画上一帧的位置。右上角给出采样及送达时刻，右下角给出这一批有效球观测数，和视野内能看到的球数可能不同。
- **青色十字**表示不晚于画面时刻的最近一次飞行滤波估计，更新间隔 5 ms。接触后、观测不足或超时不显示。白圈与十字的间距能体现测量噪声以及延迟期间球的移动。

轻度与中度的两部分屏视频各连续 34 秒，共 1,020 帧。左侧逐帧核对了全部 3,060 个球位。右侧有 1,016 帧能同时确认三种球色，仅开场前 4 帧蓝球在视野外或可见面积不足，保留原始时间线。[查看双视角核验数据](outputs/dual_audit.json)

使用 `--no-dual-view` 保留单机位录制。使用 `--camera head` 可单独查看或录制头部画面。双视角只影响录制布局，实时窗口用数字键切换视角。

## 模拟视觉如何参与接球

默认的 `./run.sh` 与录制命令使用 `mild`。可用 `--vision moderate` 增大干扰，或用 `--vision off` 回到直接读取 MuJoCo 小球位置和速度的对照模式。改变 `--camera` 只改变观看角度。Python 的 `simulate(..., vision=...)` 接口保留默认值 `off`，便于复现实验基线。

[观测配置](configs/vision.json) 采用 G1 项目 [VisionChain 的两档球位置观测参数](https://github.com/shaoxiangm/g1-three-ball-cascade-juggling/blob/c86ba2443f3c28cd237a8e929a952fac6b3f462b/src/control/ball_estimator.py#L36-L39)。这是一种三维坐标传感器仿真。每个球的身份已知，未从 RGB 或深度图提取像素，未建模视场遮挡、球身份混淆、编码器误差或电机噪声，结果不代表 G1 完整 L3 测试。

| 档位 | 采样频率 | 固定延迟 | 各轴高斯噪声标准差 X / Y / Z | 每球独立丢测概率 |
|---|---:|---:|---:|---:|
| `mild` | 100 Hz | 16 ms | 1.5 / 1.5 / 2.5 mm | 2% |
| `moderate` | 60 Hz | 24 ms | 3 / 3 / 5 mm | 5% |

1. [模拟相机](cascade/vision.py) 只在曝光时刻采样球心位置，逐球随机丢测并加入噪声。60 Hz 的采样间隔按 17、17、16 ms 循环，取第一个不早于计划曝光时间的物理步。带时间戳的观测延迟送达，控制器不接收真实球速。
2. 卡尔曼滤波器在曝光时刻纠正状态，按重力模型外推至当前控制时刻。上一物理步的手球接触信号用于结束飞行段，上一段仍在队列里的观测会被丢弃。每个球至少需要 3 次本段有效测量。若最新有效样本距当前超过 120 ms，则暂停该球的在线修正并继续预定手臂动作，不回退读取球真值。
3. [预瞄控制器](cascade/preview.py) 只接收估计状态。第 65 ms 的右手收指判断也只看已送达的黄球位置与对应掌心位置之差，至少两次观测的均值超过 4 mm 才触发。精确的关节状态仍用于机器人自身伺服，真实球状态另行记录用于离线评分和复算。

### 两档实测对比

下表的丢测和落点误差取自种子 0 的 34 秒演示。每档有 97 次预瞄，含开场蓝球进球。落点误差按同一决策时刻的估计状态和真实状态分别外推至接球平面，比较两个水平交点。整局通过率另用种子 100–109 复测，每局在初始 X、Y 各轴施加 ±0.25 mm 扰动，掌中球初始高度抬高 0.75 mm。

| 视觉档位 | 丢失球观测数 / 总观测数 | 水平落点均方根误差 | 95% 分位误差 | 34 秒整局通过数 | 每局连续接球 |
|---|---:|---:|---:|---:|---:|
| [轻度](outputs/trials_mild.json) | 204 / 10,200 | 1.12 mm | 1.70 mm | 10 / 10 | 96 |
| [中度](outputs/trials_moderate.json) | 308 / 6,120 | 3.04 mm | 5.12 mm | 10 / 10 | 96 |

[查看观测与估计对比图](outputs/vision_comparison.svg) · [各阶段对照](outputs/vision_gates.json) · [视觉复算](outputs/vision_audit.json) · [中度接球明细](outputs/vision_moderate.json) · [中度物理复算](outputs/moderate_audit.json) · [双视角逐帧核验](outputs/dual_audit.json)

用相同初态对照 `off`，两档的电机指令均从第 205 ms 开始变化。两段演示在主镜头下的区别很小。视觉复算只使用当时可用的观测和接触历史，按每轴带速度先验的直线拟合独立重建滤波结果，重建后再与真实轨迹比较。

## 阶段验收

下表为轻度模拟视觉的默认运行。中度模式在相同种子下也依次通过各阶段。

| 阶段 | 视频或记录 | 实测时长 | 有效连续接球 | 首末接球间隔 | 判定 |
|---|---|---:|---:|---:|---|
| 1 · 站立及模型 | [站姿](outputs/stance_oblique.png) · [数据](outputs/phase1.json) | 1 s | — | — | 两脚底面与地面齐平，零异常接触 |
| 2 · 单手单球 | [视频](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase2_oblique.mp4) · [事件](outputs/phase2.json) | 22 s | 21 | 21.000 s | 通过 |
| 3 · 双手单球 | [视频](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase3_front.mp4) · [事件](outputs/phase3.json) | 23 s | 22 | 22.048 s | 通过 |
| 4 · 双手双球 | [视频](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase4_front.mp4) · [事件](outputs/phase4.json) | 34 s | 48，两个球各 24 | 32.215 s | 通过 |
| 5 · 三球循环 | [视频](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/phase5_front.mp4) · [事件](outputs/phase5.json) | 34 s | 96，三个球各 32 | 33.250 s | 通过 |
| 6 · 演示优化 | [分屏成片](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0/R1_dual_mild_1080p.mp4) · [逐帧检查](outputs/dual_audit.json) | 34 s | 同一条三球轨迹 | 33.250 s | 1,020 帧均能定位三球 |

三球在第 694 毫秒和第 33,944 毫秒完成首末两次计分接球。97 次有效出手中，第 97 次还在飞行。双球的 50 次出手有两次在片尾尚未接住。没有将未完成的飞行计为掉球或成功。三球全程最小球面间距 **34.23 毫米**，实测臂关节峰值速度 9.046 rad/s，单电机最大力矩 26.39 N·m。详见 [物理复算](outputs/audit.json) 和 [视频元数据及 SHA-256](outputs/media.json)。

两分钟测试的红、黄、蓝接球数分别为 114、114、113。前 34 秒与成片输入的每一步位置、速度及电机力矩完全一致。详见 [耐久测试事件](outputs/runs/endurance_120s.json) 和 [耐久测试复算](outputs/endurance_audit.json)。

### 成功判据与直接读取球状态的对照实验

- 从受力接触到至少 120 ms 无手部支撑，出手竖直速度大于 1 m/s，飞行上升超过 10 cm，才识别为一次抛球。独立复算还检查出手前的法向冲量和接触时长。
- 接球时球必须下降，竖直速度小于 −0.45 m/s，并落在正确的一只手。之后最多 240 ms 内要有至少 40 ms 有效受力接触，且某段 20 ms 内至少 18 个采样点同时满足有支撑、球心距目标小于 12 mm、相对速度低于 0.22 m/s。
- 球碰地、碰身体、球间相撞、球低于 0.5 m、接错手、次序错误或关节越限都记为异常。双球和三球还要求每球都有接球记录，首末计分间隔至少 30 秒，相邻有效接球间隔小于 1.5 秒。未剪掉失败尝试中的失误段。
- 下表为 `--vision off` 的初始扰动对照实验，统计整局达到阶段标准的比例。每个球初始 X、Y 坐标分别独立均匀扰动，掌中球初始高度额外增加扰动幅值的三倍。水平误差和高度变化同时施加。球的质量、摩擦、延迟以及重力不随机化。结果只适用于这些仿真条件。

| 条件 | 种子 | 整局通过数 | 连续接球 |
|---|---|---:|---|
| [每轴 ±0.25 mm，掌中抬高 0.75 mm](outputs/trials.json) | 100–109，各阶段独立运行 | 阶段 2 至 5 各 10/10 | 每局分别为 21、22、48、96 |
| [三球每轴 ±1 mm，抬高 3 mm](outputs/stress.json) | 100–109 | 10/10 | 每局 96 |
| [三球每轴 ±5 mm，抬高 15 mm，调参前](logs/development/stress5mm_before.json) | 100–109 | 5/10 | 失败局仅 1 次 |
| [同等扰动，增加右手回收动作后](outputs/stress5mm.json) | 100–109 | 10/10 | 每局 96 |
| [同等扰动，未参与调参的种子](outputs/holdout.json) | 200–219 | 20/20 | 每局 96 |

最初单手方案在第二次出手后掉球。早期双手交替方案在第二次接球时偏离约 17 mm，球未稳定。调节缓冲、接触参数和时序后，用四个额外圆形接触垫的基线曾达到 33 秒内三球 85 次。最终重新解算三指姿态并在出手时张指，**移除了全部附加接触垫**，再按顺序重跑阶段 1 至 5。调参前的失败数据保留在 [stress5mm_before.json](logs/development/stress5mm_before.json)。5 mm 压力测试中的失败集中在右手黄球首次出手，球向指尖偏移约 14 mm。现在仅在第 65 ms 检测到前向偏移超过 4 mm 时，才用两指近端关节收拢 0.07 rad 使球滚回掌中。这个动作在无扰动成片中没有触发。

## 模型和控制

1. **固定站姿。** [基础 MJCF](assets/r1_dex.xml) 是完整 R1 26 自由度和两只各 7 自由度的 Dex3-1。运行时通过 [scene.py](cascade/scene.py) 将浮动基座、12 个腿关节及两个腰关节固定，保留两侧各 5 个臂关节、两个头关节、14 个手指关节。骨盆高度 0.74256325 m。编译后有 26 个可驱动关节，三球模型另有 3 个自由关节。固定基座不评估平衡能力。
2. **真实接触。** 每球直径 70 mm，质量 55 g，独立自由体。重力为 9.81 m/s²，步长 1 ms，CPU 运行隐式快速积分、Newton 求解器和椭圆摩擦锥。沿用 Spur 的掌面、手指碰撞近似和触垫。球的接触参数为 `condim=6`、`friction=".12 .002 .001"`、`solref=".004 1.5"`。这些是仿真调参值。没有吸附、绑定、外加球力或飞行状态重置。
3. **轨迹和时序。** [ballistics.py](cascade/ballistics.py) 从目标落点和飞行时间计算初速。三球的名义飞行时间 F 为 590 ms，持球时间 D 为 460 ms，相邻出手间隔为 (F+D)/3 即 350 ms，同手周期为 700 ms。手在身体内侧出球，在外侧接球。双球左右出手间隔交替为 336 ms 和 1,050 ms。
4. **五自由度逆运动学。** [plan.py](cascade/plan.py) 使用三维掌内球心位置和掌面法向的两个分量，绕法向的旋转不约束。前后倾角受肘部和前臂高度耦合，降低对应法向分量的权重，并用肩滚转正则项抑制跳解。每 4 ms 做阻尼最小二乘求解，五次多项式连接抛球、随动、外摆、下沉和归位，关节样点再用样条重采样到 1 kHz。
5. **在线调整。** [preview.py](cascade/preview.py) 每 5 ms 检查球心位置和速度估计。预计距下降穿过接球平面还有 130–145 ms 时，按落点误差修正下一段机械臂轨迹。接球时沿外侧移动并以约 1.8 m/s 下沉，随后缓冲 120 ms。球在手上靠掌面和三指支撑，临近出手两指张开 0.22 rad。
6. **执行与限幅。** [control.py](cascade/control.py) 用质量矩阵、偏置力、被动力补偿和关节 PD 计算电机力矩。臂电机上限依次为 60、60、33、33、33 N·m，拇指首关节 2.45 N·m，其余手指 1.4 N·m。软件速度阈值是仿真设计值，接近上限时附加制动并在验收时检查越限。全程没有使用强化学习、视觉识别或真机接口。

[best.json](configs/best.json) 保存各阶段实测选用的 F、D、时序、出手补偿和预瞄增益。[robot.json](configs/robot.json) 保存手指碗形姿态、开闭时间、IK 权重、关节 PD 和速度阈值。它们是当前实测配置，没有声称全局最优。

## 从 GitHub 下载可选的原始录像和耐久轨迹

普通仿真、双视角录制与阶段 2–5 的复算均可直接运行。9 个原始视频和 120 秒的 NPZ 文件放在 [v1.0.0 发布页](https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/tag/v1.0.0)。也可以从项目根目录运行下列命令下载和校验。已有同名文件会跳过。

```bash
(
  set -e
  mkdir -p outputs/runs
  cd outputs
  release=https://github.com/zhangyulai/R1-three-ball-cascade-judggling/releases/download/v1.0.0
  curl -fL --retry 3 -o SHA256SUMS.txt "$release/SHA256SUMS.txt"
  for f in R1_dual_mild_1080p.mp4 R1_dual_moderate_1080p.mp4 R1_endurance_120s.mp4 \
           phase2_oblique.mp4 phase3_front.mp4 phase4_front.mp4 \
           phase5_front.mp4 phase5_side.mp4 phase5_oblique.mp4 runs/endurance_120s.npz; do
    if [ ! -e "$f" ]; then
      curl -fL --retry 3 -o "$f.part" "$release/${f##*/}"
      mv -n "$f.part" "$f"
    fi
  done
  sha256sum -c SHA256SUMS.txt
)
```

若只需要重新计算两分钟轨迹，可以执行 `./run.sh --phase 5 --mode test --seconds 120 --name endurance_120s`。此命令会写入同名 JSON 和 NPZ，已下载的原始文件需要保留时，请使用不同名称。

## 复现实验与审计

以下命令在项目根目录运行。新克隆的项目可先执行一次 `./run.sh --help` 安装依赖。请在子终端运行 `source local.env`，让项目环境设置仅对本次复核生效。

```bash
source local.env
python -m unittest discover -s tests -p "test_*.py"
python tests/live_smoke.py
python tools/audit.py outputs/phase{2,3,4,5}.npz
python tools/audit_vision.py outputs/phase5.npz outputs/vision_moderate.npz
# 以下耐久复算需要上面下载或生成的 120 秒轨迹
python tools/audit.py --phase 5 outputs/runs/endurance_120s.npz
python tools/audit_vision.py outputs/runs/endurance_120s.npz
python tools/vision_plot.py
python tools/evaluate.py --phases 5 --vision mild --jobs 5
python tools/evaluate.py --phases 5 --vision moderate --jobs 5
python tools/evaluate.py --jobs 6
python tools/evaluate.py --mm 1 --phases 5 --output outputs/stress.json
python tools/evaluate.py --mm 5 --phases 5 --output outputs/stress5mm.json
python tools/evaluate.py --mm 5 --phases 5 --seed 200 --runs 20 --output outputs/holdout.json

# 以下三项还需要已下载或重新渲染的 MP4
python tools/verify_native.py
python tools/check_dual.py
python tools/verify_media.py
```

`tests/live_smoke.py` 需要桌面，使用隐藏的 GLFW 窗口测试实际渲染与视角切换。每条 `phaseN.npz` 都包含每毫秒的 `q`、`v`、`torque`、`palms`、`touch`、`contact_force` 和预瞄记录。模拟视觉还记录 `captures`（曝光及计划送达的毫秒时间戳）、`measurements`（每球三维位置，丢测记作 NaN）和 `estimates`（每 5 ms 存一次位置和速度，未就绪记作 NaN）。接触位 1、2、4、8 分别表示左手、右手、其他物体、其他球。事件 JSON 中手编号 0 为左、1 为右，球编号 0、1、2 分别为红、黄、蓝。

[独立审计脚本](tools/audit.py) 只用首帧状态和后续电机指令重新积分，再逐步对比原记录。四个阶段的位置、速度、掌心、接触位和法向力最大复算误差均为 0。自由飞行加速度相对重力的最大数值误差约为 1.3×10⁻¹³ m/s²。

## 视频生成

准备好 `outputs/runs/endurance_120s.npz` 后，在项目根目录执行 `./tools/videos.sh` 可重新生成两档分屏主片、六段分阶段及多机位视频、两分钟耐久视频和封面，并自动检查视频。此操作会覆盖对应的演示文件。

- 主机位 `main` 位于正前方偏 19°，兼顾全身和球的最高点。另有正面 `front`、侧面 `side` 和偏 32° 的斜前方 `oblique`。侧面机位会有自然的前后遮挡。
- 录制器从初始状态和电机力矩重新运行 MuJoCo，每个 1 ms 仿真步都核对位置和速度，再通过原生 `mujoco.Renderer` 取帧。主片为 1,020 帧，按 30 fps 连续播放 34 秒。未循环拼接或后期替换背景。
- [双视角核验脚本](tools/check_dual.py) 读取主机位与头部相机参数和三球轨迹，逐帧比对解码画面中的球色与投影位置。[配色核验脚本](tools/verify_native.py) 对照源模型检查 51 个机器人几何件的原始颜色，其中 49 件在默认渲染组内，两个腕部转接件依上游默认设置隐藏。

只从已有记录重做两档分屏时，无需重新求解控制器。

```bash
source local.env
python -m cascade.video outputs/phase5.npz outputs/R1_dual_mild_1080p.mp4 --camera main --fps 30 --dual-view
python -m cascade.video outputs/vision_moderate.npz outputs/R1_dual_moderate_1080p.mp4 --camera main --fps 30 --dual-view
python tools/check_dual.py
```

录制图例使用随包提供的 Noto Sans CJK SC Medium 字体子集，见 [SIL 字体授权](assets/CameraLabels.LICENSE)。

## 上游来源

- [G1 三球杂耍](https://github.com/shaoxiangm/g1-three-ball-cascade-juggling/tree/c86ba2443f3c28cd237a8e929a952fac6b3f462b) 提供了抛物线预测、目标初速和五次多项式实现，同时作为延迟测量参数的来源。已保留 [MIT 授权](assets/G1.LICENSE)。
- [Spur](https://github.com/cooplabs/spur/tree/8f34f3a0b4d7251e114a4769a233b6a5244352b1) 提供 `real` 配置的 R1 本体、双 Dex3-1、连杆惯量、碰撞几何和电机限制。模型是仿真近似。授权及变更来源见 [Spur 声明](assets/Spur.NOTICE)、[Spur](assets/Spur.LICENSE)、[R1](assets/R1.LICENSE) 和 [Dex3](assets/Dex3.LICENSE)。
- [宇树官方 MuJoCo](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d) 提供 R1 场景的格子地板参数，也用于核对五轴手臂、关节范围和力矩上限。保留 [BSD 3-Clause 授权](assets/unitree_mujoco.LICENSE)。未使用其真机通信模块。

本项目保留运行所需模型、原始授权和署名，运行时无须下载三份上游源码。若要从上游重新导出模型，将对应版本的 Spur 放入 `refs/spur` 后运行 `python tools/import_model.py`。导入脚本保留原网格和材质。
