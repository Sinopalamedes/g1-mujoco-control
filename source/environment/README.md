# 独立环境边界

更新于 2026-11-18。本项目已建立独立 Python 推理环境 .venv。实际版本为 Python 3.9.13、MuJoCo 3.2.3、Torch 2.5.1+cpu、NumPy 1.26.4、PyYAML 6.0.2。

环境由本机 D:/Anaconda/python.exe 创建，运行依赖独立安装到本项目 .venv，未启用 system-site-packages。安装锁见 [requirements-lock.txt](../development/requirements-lock.txt)，运行步骤见 [development/README.md](../development/README.md)。ROS、容器和训练环境尚未安装。

使用本项目源码中的依赖清单，安装到本项目内；需要ROS系统隔离时使用独立容器或独立环境，尚未生成未经验证的镜像配置。ROS域和Compose名称见isolation.json，仅预留，旧脚本覆盖时需显式适配后才能并行运行。运行前遵循副本内AGENTS。
