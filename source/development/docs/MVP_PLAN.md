# G1 MVP Implementation Plan

> **For agentic workers:** 使用 superpowers:executing-plans，在本会话逐项实施并验证。

**Goal:** 完成可复现的 G1 运动与失败证据基线。

**Architecture:** 独立 Python 运行器读取本项目上游资产，检查契约，执行受保护的无界面仿真，导出有限缓存遥测和终态。

**Tech Stack:** Python 3.9、TorchScript、MuJoCo 3.2.3、NumPy、PyYAML、unittest。

**Spec:** MVP_DESIGN.md，用户于 2026-11-18 批准。

## Global Constraints

- 只改本项目，保留 upstream 基线。
- 12 action、47 obs，0.002 秒步长、decimation 10，实际配置须记录。
- 按 experiment-evidence/v1 保留失败、缺失与真实身份。
- 当前项目根无 Git，保留文件哈希，不自动初始化仓库或提交。

## Review Focus

- 非有限参数/状态/动作应失败并保留证据。
- 配置维度、关节顺序与实际模型不匹配应在运行前拒绝。
- LSTM 探测后与重置时清空隐藏状态，重复实验可比。
- 中断、超时和输出失败应有明确终态，日志缺失不能伪装成功。
- 缓存满时记录缺口，既有输出不能覆盖。

## Task 1 契约与测试

Files 为 development/g1_baseline.py、development/tests/test_g1_baseline.py。

- [x] 新增测试，验证配置非法值、47维观测顺序、重力方向、动作有限值、模型映射、失稳条件。
- [x] 执行 unittest，确认新模块缺失导致预期失败。
- [x] 实现 load_config(path)、observation(config, data, action, command)、check_state(data, initial_height, min_height_ratio, max_tilt)、reset(model, data, policy, config)。
- [x] 全部契约测试通过。

## Task 2 运行与证据

Files 为 development/g1_baseline.py、development/requirements.txt、development/tests/test_g1_baseline.py。

- [x] 添加 CLI 集成测试，覆盖检查/运行成功、配置或权重缺失、失稳、墙钟超时、取消、写盘失败和缓冲上限。
- [x] 实现 execute(args) 与 main()，初始清单先落盘，唯一运行目录，收尾记录 SHA-256 与指标。
- [x] 项目 .venv 安装推理依赖，执行全套测试。

## Task 3 真实验收与文档

Files 为 development/README.md、README.md、TECHNICAL_DESIGN.md、PHASE_SCHEDULE.md、environment/README.md。

- [x] 运行离线检查、零指令与低速短时仿真，各用独立 run ID，保留失败分母。
- [x] 核验清单路径/哈希、遥测步号及实际指标。
- [x] 更新接口、详设、依赖锁、状态和实际限制。
- [x] 完成独立代码审查，修复重要问题后重跑相关测试。

## Execution ledger

2026-11-18 回溯核验，Task 1—3 的初版运动基线交付已完成。此前台账保留“尚未实现”为文档遗漏，本次依据实际文件和原始日志修正。

- 测试命令为 `.venv/Scripts/python.exe -m unittest discover -s development/tests -v`，已保存日志记录 15 项通过、退出码 0，见 runtime/logs/mvp-unittest.txt。
- 最终版本零指令与 0.2 m/s 指令各 3 次、每次 5 仿真秒，6 次均完成。全部 20 个持久运行包的原核验记录错误为 0，见 runtime/logs/evidence-verification.json。
- 一次独立审查发现 MuJoCo 自动重置漏报、子步中断尾段完整性漏报、缺依赖时清单缺失，均已补失败回归测试并修复。Windows 计时分辨率问题另经实测发现，已改用 perf_counter。
- 项目根无 Git，采用运行器 SHA-256 和资产清单追溯。当前运行器哈希为 10d52afd2a23beeb469cb4c854cd04b79dd99a63289fbbe8d2dff6a4b051d8f0。
- 本轮采用 Python 3.9 项目独立环境。进程内墙钟预算无法抢占不返回的底层调用，长时稳定性、端到端实时性、完整接触力、视频、动态速度与 Nav2 接入仍待完成或验证。详见 MVP_ACCEPTANCE.md。
