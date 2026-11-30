# 文件目录 / File guide

| 路径（相对tum_mujoco_v1） | 用途 |
|---|---|
| README.md / README.en.md | 当前中文/英文使用说明 |
| open_dashboard.sh / run_dashboard.py | 日常入口：3D、实时曲线、暂停/继续/重启按钮 |
| open_balance.sh / run_balance.py | 仅3D或headless运行，R/Space操作及CSV记录 |
| plot_signals.py | 通用CSV的roll/steer/实际torque PNG与PDF |
| balance_env.py | 外部控制器统一观测、step/reset接口 |
| roll_pid_controller.py / configs/roll_pid.json | 示例PID算法及配置 |
| ros2_example_controller.py | 零转向命令及空reset |
| build_model.py | 原TUM参数提取及完整MJCF生成链 |
| suspension.py / tire_contact.py / tire_forces.py | 生成和运行悬架、接触、轮胎力 |
| source_tire.py / tire_effects.py / crash_contact.py | 原轮胎公式、松弛/侧倾效应及倒地碰撞 |
| configs/ | SI参数、来源hash、悬架/转向/轮胎配置 |
| models/ | 运行用motorcycle_tire_forces.xml及生成链中间模型 |
| assets/ | 可视化网格等资源 |
| ros2/ | ROS节点、独立MuJoCo worker、实时面板、集成检查 |
| tests/ | 保留的关键模型及暂停/重启检查 |
| results/run_controls/ | 本次直接与ROS暂停/重启验证CSV、图及check.json |
| results/ros2_bridge / results/ros2_pid | 实际ROS链路及PID验证证据 |
| results/controller_feasibility / results/pid_visual_4mps | 控制可行性、4m/s响应曲线和动画 |
| results/recovery_map及其他验证目录 | 历史1–10m/s范围及轮胎、碰撞、控制接口报告 |
| results/runs/ | 当前用户试验，默认同名输出会被覆盖 |
| docs/cleanup_current.json | 本次删除23项、移动7项的明细 |
| docs/cleanup_2026-10-08.json | 前次清理记录 |
| docs/README_legacy_zh.md | 早期README，供历史追溯，命令可能已删除 |
| SOURCE_LICENSE.txt | 来源许可证 |

`.venv/` 是现有物理运行环境，不进入分发zip。Python缓存可自动重建。根目录的 `tum_mujoco_v1.zip` 是不包含虚拟环境的项目归档。

早期run_straight/run_disturbance/interactive和多套open入口已被统一运行器取代；早期临时diagnostic和步长benchmark已删除。保留生成链中间模型，避免破坏build_model依赖；原TUM源码工程没有改动。历史报告可能引用旧文件，当前操作以README为准。
