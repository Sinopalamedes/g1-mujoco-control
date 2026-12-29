# G1 无界面运动基线

适用模块为 g1_baseline.py，核验日期为 2026-11-18。设计与开发审查见 [MVP_DESIGN.md](docs/MVP_DESIGN.md)，验收结果见 [MVP_ACCEPTANCE.md](docs/MVP_ACCEPTANCE.md)。

## 浏览器实时演示

在项目根目录启动本地服务后，打开 http://127.0.0.1:8124 。页面提供工况选择、启动、停止、真实 MuJoCo 画面、物理状态、轨迹、曲线和任务结果。任务结束后保留末帧和结果，可再次启动。

```powershell
.\.venv\Scripts\python.exe development/demo_server.py
```

服务只监听本机。结束服务可在启动终端按 Ctrl+C，服务会先停止拥有的演示进程。画面标签区分实时、更新中与保留末帧。默认低速为 0.2 m/s，可选 30/60/120 秒。演示源码与证据详见 [排查及修复记录](docs/DEMO.md)。

## 冻结软件基线验收

当前优先完成稳定、可控、可复现的软件基线，验收契约见 [BASELINE.md](docs/BASELINE.md)。在项目根目录执行完整基线。

```powershell
.\.venv\Scripts\python.exe development/baseline_suite.py
```

验收器读取 baseline_profile.json，在开始和结束时核对 101 个冻结文件 SHA-256、Python 3.9.13 与完整依赖版本。独立子进程执行全部单元测试、离线检查、零指令及 0.2 m/s 各 3 次 30 秒运行、超时/严格倾角/缺配置案例和失败后恢复。相同指令的遥测在剔除墙钟耗时字段后计算物理序列哈希，重复和恢复必须一致。

每个子进程总墙钟预算为 120 秒，覆盖依赖加载、推理、仿真与收尾。超过预算终止并回收本次拥有的子进程，子运行原清单保留，父级记录真实超时及退出码。模拟进程退出与控制量清零分别记录。

每次在 evidence/baseline 下创建唯一目录，report.json 保存冻结清单副本、身份、全部案例、物理哈希、测试日志哈希、错误与未执行项。子案例在各自 runs 目录保存原有 experiment-evidence/v1 运行包。stdout 的 report 字段给出本次报告路径，整套通过退出 0，失败退出 1，捕获到用户取消退出 130，输出不可用退出 4。

重跑可显式关联前一套基线。

```powershell
.\.venv\Scripts\python.exe development/baseline_suite.py --parent-run-id <前一套基线run_id>
```

冻结文件变化会使验收失败。后续确需变更时，保留原 profile 与报告关联，记录变更理由后创建新版本，执行完整矩阵。冻结清单更新与结果审查属于同一批交付。当前物理参数和默认保护门槛沿用初版，性能和速度误差的改进以后续基线对照评估。

## 环境与运行

在项目根目录执行以下 PowerShell 命令。当前已建立项目自己的 .venv，Python 3.9.13、MuJoCo 3.2.3、Torch 2.5.1+cpu、NumPy 1.26.4、PyYAML 6.0.2。完整实际依赖见 requirements-lock.txt，顶层依赖见 requirements.txt。

```powershell
.\.venv\Scripts\python.exe development/g1_baseline.py check
.\.venv\Scripts\python.exe development/g1_baseline.py run --duration 5
.\.venv\Scripts\python.exe development/g1_baseline.py run --duration 5 --command 0.2 0 0
.\.venv\Scripts\python.exe -m unittest discover -s development/tests -v
```

新机器先使用本机已安装的 Python 3.9 创建环境，然后安装锁定依赖。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r development/requirements-lock.txt
.\.venv\Scripts\python.exe -m pip check
```

创建前用 `python --version` 确认解释器。此命令依赖执行者当前选中的 Python，不能直接用默认 Python 3.14 复现本次 3.9 环境。模型、网格和策略直接读取本项目 upstream/unitree_rl_gym。运行无需安装训练包或 ROS。

## 命令行与接口

入口为 `g1_baseline.py check|run`。check 加载配置/模型/策略，执行一次维度与有限值推理探测并清空记忆。run 在同样检查后运行固定仿真时长，无图形窗口、无实时节拍。

| 参数 | 默认与单位 | 语义 |
|---|---|---|
| --config | 本项目上游 g1.yaml | 相对模型/策略路径相对 YAML 目录，支持上游根占位符 |
| --duration | 5 秒 | 仿真预算，范围 (0,300]，物理步数向上取整 |
| --command VX VY YAW_RATE | 0 0 0 | 机体系 m/s、m/s、rad/s，绝对上限 0.5、0.3、0.5 |
| --wall-timeout | 60 秒 | 物理运行循环的墙钟预算，覆盖循环内推理与步进 |
| --min-height-ratio | 0.6 | 自由基座 z 相对初始高度的停止比例，范围 (0,1) |
| --max-tilt | 0.8 rad | 躯干相对直立的最大倾角，范围 (0,pi] |
| --max-samples | 20000 | 内存遥测记录上限，范围 [1,100000] |
| --output | 项目 evidence | 每次创建带 UTC 时间及随机后缀的新目录 |
| --parent-run-id | 空 | 关联重跑或变更前的原始 run |

配置中的 simulation_duration 作为资产参数记录，CLI 的 duration 是运行预算事实源。目标速度默认使用 CLI 零指令，上游 cmd_init 保留在原始配置中。命令在整个实验内恒定。

退出码 0 表示检查或预算运行完成，2 表示配置/加载/运行失败或阻断，3 表示墙钟预算超时，4 表示证据输出失败，130 表示捕获到 Ctrl+C。命令行非法参数由 argparse 以 2 退出，尚未分配 run ID。未知终态表示进程未正常收尾，必须保留目录并人工核查。

墙钟保护在 Python 控制权返回后检查。模型加载和底层推理若长期不返回，当前进程内保护无法抢占。强制终止/断电可能仅留下 unknown 初始清单，临时文件不代表已完成结果。

## 数据与物理语义

47 维观测沿用上游顺序，详见每次 manifest 的 observation_contract。四元数为 wxyz，机体系投影重力采用上游公式，关节角为 rad、速度为 rad/s、力矩为 N·m。动作输出形状必须为 [1,12]，目标关节角等于 default_angles 加 action_scale 乘动作。每个物理步更新 PD 力矩，并按 MJCF 关节执行器力范围限幅。

只接受当前 G1 12 个腿部执行器的关节名/顺序、19 qpos/18 qvel 映射及单位传动比。模型失配在运行前失败。每次初始化与探测后均重置 MJCF 状态、默认关节角、速度、控制量和 LSTM 隐藏状态。

正常每 10 个物理步记录一条区间结束状态，末尾不足 10 步时记录短区间。目标和动作对应刚执行的区间。command_torque_nm 为该区间最后一步控制力矩，actuator_force_nm 为该步 MuJoCo 执行器力，属于步进求解量。接触数量来自最后一次步进求解，完整接触力尚未采集。

躯干姿态和世界位置来自自由基座，世界线速度经当前四元数旋转至机体系。计算时间使用 perf_counter 高精度单调时钟，包含推理和物理子步，采样字段组装与最终写盘另有开销。名义策略频率 50 Hz，不等于实测端到端实时频率。

速度 RMSE 为采样时刻机体系平面实际速度与目标速度的二维误差模长均方根，包含初始暂态。偏航角速度 RMSE 单独计算。逐关节位置范围、速度与力矩绝对峰值、倾角/高度、计算耗时分位数和限幅次数均从保留样本计算。溢出样本不参与指标，清单标记 partial。

## 保护、证据与恢复

每个物理子步检查数值状态、MuJoCo 警告/时间连续性和高度/倾角门槛。失稳立即终止该实验，保留触发状态与错误。MuJoCo 自动重置或其他警告一律判失败。收尾清零模拟控制量并停止步进，物理停稳字段保持未知。

遥测在有界内存缓存，循环结束后落盘。每次生成 manifest.json、telemetry.ndjson、analysis.md，失败时增加 error.txt。清单先写 unknown 初态，采用临时文件替换更新，记录源码/配置/模型/策略及同目录资产 SHA-256、依赖版本、生效参数、UTC 与仿真时间、退出状态、完整性、终态状态与原始文件哈希。

manifest 的 complete 表示已实现采集范围内的证据完整。not_collected 列出接触力、视频、物理停稳。缓存溢出、控制区间中断尾段、输出失败标记 partial。中断尾段的最后有限 qpos/qvel 单列保存在 lifecycle。无法写输出目录时退出码为 4，控制台报告实际错误，不能保证该磁盘上有清单。

普通测试在临时目录执行并清理，持久测试命令与输出保存在 runtime/logs。测试内的超时、取消、磁盘失败注入用于验证生命周期，真实运行案例另见 evidence。

恢复时读取 execution、error.txt、首次异常样本与 lifecycle。保持原始门槛，用新命令和新 run ID 复现，并通过 --parent-run-id 指向原运行。运行器不自动重试失败实验，默认重新启动会重建完整物理与策略初态。
