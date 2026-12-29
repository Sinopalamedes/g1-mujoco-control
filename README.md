# 从“能跑”，到“能稳住” · G1 × MuJoCo 运动质量

面向人形机器人具身运动的作品集 Demo：**在冻结的上游 Unitree G1 强化学习运动策略上，加入位置／航向参考与停止保持外环，用真实 MuJoCo 遥测展示从“能重复运行”到“能稳住”的迭代。**

[![Demo preview](docs/preview.png)](https://sinopalamedes.github.io/04-g1-mujoco-showcase/)

**在线交互演示：** <https://sinopalamedes.github.io/04-g1-mujoco-showcase/>

打开即可播放、暂停、拖动时间轴、跳转三个阶段，查看 G1 步态画面、12-DOF 关节力矩、速度／误差／姿态曲线、足端法向力，以及停止请求后的保持验证。

## 这是什么

项目 04 面向 Unitree G1 人形机器人的运动策略部署与工程化验证。当前主线不是从零训练策略，也不是已经完成的 Nav2 导航，而是：

- 将上游 G1 强化学习策略部署到 MuJoCo，建立 47 维本体观测 → 12 维腿部动作 → PD 力矩的闭环；
- 实现 500 Hz 物理步进与 50 Hz 名义策略控制，以及自动验收、保护、恢复和证据留存；
- 在 `baseline-v1-r3` 软件基线中发现零指令 30 秒约 0.726 m 平面漂移、16.2° 航向漂移后，进入 r4 运动质量迭代；
- r4 的 `motion_control.py` 不改策略与 PD，增加位置／航向参考、速度限幅、减速斜坡和停止保持外环。

本 Demo 回放 r4 的一次 **0.2 m/s 前进＋15 s 停止请求** run：真实遥测与真实 qpos 状态；机器人画面用同一 G1 MJCF 离线重渲染。

> **演示形态说明**：受 300 MB 附件限制，本 Demo 不携带 MuJoCo 运行时、模型权重与 `.venv`，也不是实时仿真；页面运行的是**真实遥测的离线交互回放**。`frames/` 是由记录 qpos 重渲染的 151 帧（每 0.2 s 一帧），不是原始实时视频或手工动画。源码与测试在 `source/`。

## Demo 里有什么

- 三阶段跳转：步态跟踪（0–15 s）→ 受控减速（15–17 s）→ 稳定保持（19.3 s 首次通过）；
- 真实遥测重渲染画面：151 帧、960×540、每 0.2 s 一帧；
- 实时遥测：前进速度、输入策略的目标速度、横向误差、航向误差、躯干倾角、计算耗时、左右脚法向力；
- 12-DOF 力矩条形遥测（`command_torque_nm`，当前采样）；
- 三张曲线：前进速度、横向误差、躯干倾角；标出 STOP 15 s 与 HOLD 19.3 s；
- r4 三次运动质量 run 与门槛对照；以及诚实保留的 compute_overruns 边界。

## 关键结果

本页回放的 run：`0.2 m/s 前进 + 15 s 停止请求`，30 s 仿真时长、1,500 条遥测。

| 指标 | 本次实测 | 预设门槛 |
|---|---:|---:|
| 位置误差峰值 | **7.93 cm** | ≤ 15 cm |
| 横向误差峰值 | **6.69 cm** | ≤ 20 cm |
| 航向误差峰值 | **1.24°** | ≤ 5° |
| 稳态平均速度误差 | **0.00195 m/s** | ≤ 0.05 m/s |
| 停止保持核验 | **PASS**（19.3 s 首次通过） | 请求后 5 s 内出现连续 3 s 保持窗口 |

r4 三次 `motion-quality/v1` 迭代均通过：

| 工况 | 位置误差峰值 | 横向误差峰值 | 航向误差峰值 |
|---|---:|---:|---:|
| 零指令 30 s | 7.43 cm | 6.69 cm | 0.84° |
| 0.2 m/s 30 s | 5.87 cm | 5.85 cm | 1.24° |
| 0.2 m/s + 15 s 停止 | 7.93 cm | 6.69 cm | 1.24° |

**边界与代价**：该 run 中无跌倒、扭矩限幅 0 次；但控制计算仍有 6 次 `compute_overruns`，单次最大约 91.6 ms，不能称为硬实时。r4 完整冻结自动验收尚未最终收口；目前页面是 r4 迭代的实测证据，不能外推为所有工况通过。

## 作品描述（可用于投递）

> 项目 04：基于 Unitree G1 与 MuJoCo 的人形机器人运动控制与仿真平台。复用上游强化学习策略，完成 47 维本体观测到 12 维腿部动作的闭环部署，实现 500 Hz 物理步进与 PD 力矩控制，并构建无界面运行、自动验收、保护恢复和浏览器观测。r3 软件基线发现零指令漂移问题后，r4 在冻结策略之上引入位置／航向反馈、速度限幅、减速斜坡和停止保持；在平地 30 秒固定初态下，位置误差峰值 7.93 cm、横向误差峰值 6.69 cm、航向误差峰值 1.24°，并在 15 s 停止请求后于 19.3 s 首次满足连续 3 秒保持窗口。后续将向多工况稳定运动、Nav2 任务与规划层接入和实机部署迁移推进。当前成果为仿真验证，策略并非本项目从零训练。

## 仓库结构

```text
docs/                       # GitHub Pages 交互 Demo（离线直接打开 docs/index.html 也可）
  index.html
  assets/app.css
  assets/app.js
  data/demo-data.js         # 从真实 telemetry.ndjson 提取的 1,500 个样本
  frames/                   # 由真实 qpos 离线重渲染的 151 张 G1 画面
  preview.png
  RESULTS.md
source/
  development/              # r4 基线运行器、motion_control、自动验收、浏览器演示、测试
  environment/              # 原环境边界说明
README.md
```

## 本地运行

**Windows：** 双击 `start-demo.bat`。  
**macOS / Linux：** 运行 `bash start-demo.sh`。  
**任何系统：** 直接用现代浏览器打开 [`docs/index.html`](docs/index.html)。

页面不需网络、CDN、Python、MuJoCo 或任何安装；所有数据、图像、样式和脚本都在本地。

## 数据来源

- 原项目：`04-nav2-mujoco`；当前回放 run_id：`20261119T160737-e6b172f9`
- 实验：`forward + stop`，0.2 m/s，30 s，仿真物理步长 2 ms，策略名义 50 Hz，遥测每 0.02 s 一条共 1,500 条
- `stop_requested_sim_s = 15.0`；`first_hold_verified_sim_s = 19.3`；`motion_quality.passed = true`、`stop_verified = true`
- 画面：由真实 `base_position_m + base_quaternion_wxyz + joint_position_rad` 组成 qpos，在同一 G1 MJCF、同一相机参数下离线渲染；不是修改关节或伪造动作。
- 数据字段：时间、世界位置、yaw、机体速度、目标速度、位置/横向/航向误差、躯干倾角、计算耗时、左右脚接触与法向力、12 维 `command_torque_nm`；仅做字段筛选与小数位处理。

## 边界与未验证

- **策略不是本项目自训**：上游预训练资产与 PD 未改；本项目的工程贡献是部署、观测/保护/证据与外环运动质量迭代。
- 只控制 G1 的 12 个腿部执行器；不是全身 WBC、上肢协调或完整接触力验证。
- 只验证平地、固定初态、有限速度；更高速、转向、侧向、多步态、摩擦/扰动、长时稳定与真实机器人未验收。
- **Nav2 任务/定位/规划层尚未接入**；“导航到运动策略”的分层链路是下一步目标。
- 停止保持是 MuJoCo 中基座保持判据通过，不等同于真实机器人物理停稳。
- 复现需要上游 [Unitree RL Gym](https://github.com/unitreerobotics/unitree_rl_gym) 的 G1 模型与策略权重；本仓库不携带 `.venv`、MuJoCo 运行时、权重和历史原始证据。

## 上游与归属

模型与强化学习策略来自 [Unitree RL Gym](https://github.com/unitreerobotics/unitree_rl_gym)；仿真依赖 [MuJoCo](https://github.com/google-deepmind/mujoco)。后续导航方向参考 [Nav2](https://github.com/ros-navigation/navigation2)。上游代码、模型与资产遵循其原始许可；本项目 04 的 G1 策略与项目 05 的 HALO 生成器/跟踪器权重不可互换。

