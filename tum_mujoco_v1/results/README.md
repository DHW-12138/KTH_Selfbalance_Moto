# 保留的测试结果 / Retained test results

| 目录 / Directory | 用途 / Purpose |
|---|---|
| `ros2_pid/` | 初始PID实际ROS接入及零控制对照 / PID ROS integration and zero-control reference |
| `ros2_bridge/` | ROS握手、力矩/角度入口与超时 / ROS handshake, actuation entry points and timeout |
| `balance_actuation/` | 前架连接与转向控制通道 / front-assembly topology and control authority |
| `balance_interface/` | 直接Python接口检查 / direct Python interface checks |
| `recovery_map/` | 当前1–10m/s被动恢复数据 / current 1–10m/s passive recovery data |
| `source_tire_crash/` | 原轮胎公式和倒地碰撞关键验证 / tire formulas and impact validation |
| `fall_behavior_audit/` | 倒地行为审查 / fall-behavior audit |
| `balance_stability_1ms/` | 保留1ms物理步长不适用的证据，不继续扫描 / retained rejection evidence for 1ms physics, no further sweep |

2026-10-08清理了过时开发阶段、重复输出和旧高速案例。清单见`../docs/cleanup_2026-10-08.json`。没有更改模型物理参数。CSV/JSON报告按所属工况解读，PID接入通过不代表完整闭环稳定性已验证。
Superseded stages, duplicate output and old high-speed cases were removed. Physical parameters were not changed. Successful PID integration does not establish full closed-loop stability.

`controller_feasibility/`：状态导数独立核对和修正后10s控制对照 / independent rate checks and corrected 10s control comparison。
