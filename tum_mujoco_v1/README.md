# 摩托车 MuJoCo 控制实验平台

[English](README.en.md) · [ROS2 使用说明](ros2/README.md) · [控制接口](BALANCE_INTERFACE.md) · [目录说明](docs/FILE_GUIDE.md)

本项目基于TUMFTM motorcycle_model，已应用下述TC Max近似质量与轮胎几何；目标是通过转向输入测试外部平衡算法。示例PID不代表已实现全速度范围自平衡。

## 当前参数修改记录（2026-10-25）

本项目已从原TUM模型建立无骑手的TC Max近似参数基线，**尚未完成实车标定**。以下是当前生效配置，不是厂家完整动力学参数。

### 骑手与质量

`configs/motorcycle.json` 最外层的 `rider_enable: false` 控制生成脚本；当前XML已移除骑手刚体、惯性、外观和倒地碰撞体。原骑手参数仍保留，可设为true并重新生成恢复原45.094 kg固定骑手。

车辆目标质量暂取101 kg，来自公开资料79 kg不含电池车重与另一地区资料22 kg电池的组合，尚未确认同一版本。下列部件分配是建模估计，不是厂家数据；电池已包含在车架聚合体内，不能再次相加。

| 部件 | JSON字段 | 原TUM质量 kg | 当前估计 kg |
|---|---|---:|---:|
| 车架聚合体，包含固定电池/电机等 | `m_Frame` | 153.716 | 70.5 |
| 前叉上部/转向组件 | `m_upper_fork` | 9.3 | 5 |
| 前叉下部 | `m_lower_fork` | 6.5 | 2.5 |
| 前轮总成 | `m_FW` | 11.9 | 8 |
| 后摇臂 | `m_swingarm` | 8 | 5 |
| 后轮总成 | `m_RW` | 14.7 | 10 |

六项合计101 kg；后连杆另有两个各0.001 kg的数值正则化质量，因此最终运行模型质量为 **101.002 kg**。正则化质量不是实测零件质量。

### 惯性矩阵

六个矩阵按 `新惯性 = 原TUM惯性 × 当前部件质量 / 原TUM部件质量` 缩放。单位kg·m²，JSON按行保存对称3×3矩阵；当前Ixy、Iyz均为0，Ixz在矩阵中对称出现两次。

| JSON field | Ixx | Iyy | Izz | Ixz |
|---|---:|---:|---:|---:|
| `T_Frame` | 4.254968253 | 8.722973861 | 6.269673294 | 1.039732364 |
| `T_upper_fork` | 0.268817204 | 0.215053763 | 0.069892473 | 0.000000000 |
| `T_lower_fork` | 0.115384615 | 0.096153846 | 0.034615385 | 0.000000000 |
| `T_FW` | 0.181512605 | 0.325378151 | 0.181512605 | 0.000000000 |
| `T_swingarm` | 0.012500000 | 0.161875000 | 0.161875000 | 0.000000000 |
| `T_RW` | 0.260544218 | 0.434013605 | 0.260544218 | 0.000000000 |

这些值保留原质量分布形状及质心，是第一版近似。车轮惯性此次仅按质量缩放，尚未按新轮胎尺寸或真实轮辋/轮胎/轮毂质量分布重新辨识。

### 轮胎几何

按当前官方TC Max前90/80-17、后120/70-17名义规格，外半径由 `轮辋直径/2 + 胎宽×扁平比` 得到。它不是加载滚动半径。

| 参数 | 原TUM值 m | 当前值 m |
|---|---:|---:|
| 前轮 `r_FW` | 0.282 | 0.2879 |
| 前轮 `rc_FW` | 0.060 | 0.045 |
| 后轮 `r_RW` | 0.297 | 0.2999 |
| 后轮 `rc_RW` | 0.095 | 0.060 |

最终椭球接触体采用 `(r, rc, r)`；rc暂取名义胎宽的一半，也参与可视化截面生成，无法精确表达真实胎冠。轮辋外观参数暂未修改。`rc`还参与原TUM气动拖曳距/回正力矩公式，因此本次几何修改也改变这些计算结果，不能把它理解为只改外观。

### 仍沿用TUM的部分

车架/前叉/摇臂坐标、质心位置、约1.409988 m轴距、转向几何、悬架刚度/预载/阻尼及后连杆机构仍来自TUM。轴距尚未调整到公开规格的1.347 m。Fx/Fy/Mz公式、经验系数、参考载荷Fz0及侧向松弛参数也未按TC Max标定；不能直接把Fz0改成静态轮载。

控制周期仍为1 ms、内部物理步长50 µs；本轮参数修改没有改变步长。轮胎侧倾/载荷敏感性和倒地碰撞仍有近似。模型可用于初步算法实验，不能据此声明实车一致性。

### 修改后的验证及复现

8个XML均可加载。平面悬架模型在5秒静置后：前轮支撑488.48 N、后轮502.35 N，合计990.83 N，与车重一致；前悬架距下限约7.44 mm，后悬架距下限约0.07839 rad，均未顶限位；后连杆闭合误差约3.07e-8 m，数值警告为0。54组轮胎公式输入测试结果有限，完整三维模型仅完成0.1秒短时运行检查。

静态结果来自圆柱接触的平面检查模型；运行模型使用椭球接触。以上不证明动态稳定性或轮胎标定正确。旧的有骑手/204.118 kg模型测试、PID结果和GIF只作历史记录，不代表当前101.002 kg模型。

证据：[骑手合并](results/rider_merge/check.json)、[惯性缩放明细](results/inertia_scaling/changes.json)、[惯性检查](results/inertia_scaling/check.json)、[轮胎修改明细](results/tire_geometry_update/changes.json)、[最新验证](results/tire_geometry_update/check.json)。备份位于项目上一级 `backups/`。

修改JSON后执行以下命令重新生成XML，再关闭旧窗口并重新启动；R键只重置现有模型，不重新加载配置：

```bash
.venv/bin/python build_model.py --steering
```

参数来源：[Vmoto全球规格](https://vmoto.com/models/tcmax)、[地区电池资料](https://vmotosoco.ro/product/super-soco-tc-max/)。地区/年份参数可能不同，当前101 kg为暂定组合值。

## 训练初始化修正（2026-10-25）

正式 `BalanceEnv.reset()` 已改为 `upright_preparation_v2`：仅在临时模型中限制侧倒/转向并稳定悬架，再将姿态按关节名称转移到原自由模型；准备约束不进入正式回合。直接运行器默认直立且转向为0。RL包装默认用种子控制横滚±2°、转向±0.5°的对称均匀采样，并调整高度/俯仰匹配双轮原始接触间隙，保持连杆闭合。奖励、动作映射、观测维度和物理步长没有改变。

64种种子重置、双轮承重、闭环一致性及左右镜像短时动力学检查通过，见[重置验证](results/rl_reset_v2/check.json)。精确对称、无扰动、零控制时暂时直立不是自稳定证明。旧策略可以加载，但默认初态已改变；历史评估不再能直接复现，也不能把新旧存活时间差都归因于策略。需要从新的初态分布重新做基线评估；本轮未训练。

## 增益调度 LQI 转向平衡 + 直线保持（2026-10-26）

`lqi/` 实现《Motorbike Dynamics and Steer-to-balance Control》的速度增益调度 LQI（输出转向角速度，经积分交给位置控制舵机），按速度在仿真中用 CMA-ES 调节 Q/R 权重，并以论文的 φ_ref 输入增加直线保持外环。当前默认配置已按实测车辆更新（含电池和骑手 175 kg、质心前轴后 0.80 m、离地 0.63 m，舵机按 20 Nm）：1.5–12.5 m/s 下 66 个扰动工况全部不倒并回到直线，78 个独立平衡工况全部回正；舵机只有 10 Nm 时会倒。方法、结果与限制见 [lqi/README.md](lqi/README.md)，视频见 `docs/lqi_videos/`。

```bash
./open_lqi.sh --speed 6 --roll-torque 40          # 3D + LQI 曲线面板
.venv/bin/python tests/check_lqi_controller.py
```

## 启动：三维车辆 + 实时曲线 + 按钮

在 Ubuntu 桌面终端运行：

```bash
cd "/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1"
./open_dashboard.sh
```

会打开两个窗口：MuJoCo 三维窗口，以及包含 **Pause / Resume / Restart test** 按钮的曲线面板。默认初速 4 m/s，仿真 10 s，1 s 时施加持续 0.2 s、峰值 20 Nm 的平滑横滚力矩扰动，并接入示例PID。

- **Pause**：停止推进物理状态和控制器，保留当前姿态。
- **Resume**：从暂停位置继续。
- **Restart test**：恢复预载平衡姿态、初速、扰动计时及PID状态；仿真时间归零，trial_id 加一，保留此前记录。
- 三维窗口获得键盘焦点后，**Space** 暂停/继续，**R** 重启。
- 到达设定时长后保持窗口；再次测试请点击 Restart test。此时 Resume 不会延长测试。
- 鼠标拖动旋转视角，滚轮缩放；镜头跟随车辆。关闭曲线面板会停止子进程；关闭三维窗口会结束仿真。

启动可能需要数秒进行悬架初始平衡。历史有骑手版本的4 m/s示例PID会跌倒；当前修改参数后的完整PID性能尚未重验。启动另一个速度或不接控制器：

```bash
./open_dashboard.sh --speed 8 --duration 10
./open_dashboard.sh --speed 4 --duration 10 --no-controller --roll-torque 20
./open_dashboard.sh --no-3d  # 只显示曲线及按钮
```

初速不是恒速指令，车辆会受阻力、轮胎力及运动状态影响。无控制器意味着转向控制命令为零，模型的被动力矩仍然存在。

## 环境

现有 `.venv` 提供 MuJoCo 物理环境；系统 `python3` 提供 Matplotlib 图形面板。面板会自行启动 `.venv/bin/python`，无需激活虚拟环境。新环境可执行：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

系统 Python 需要 Matplotlib 及可用图形后端；Ubuntu 可通过包管理器安装 `python3-matplotlib python3-tk`。`requirements-dashboard.txt` 列出面板依赖。Ubuntu 的系统 Python 如果启用 externally-managed 限制，请使用包管理器，不要强制覆盖系统包。

无桌面运行示例：

```bash
.venv/bin/python run_balance.py --headless --speed 8 --duration 10 \
  --controller roll_pid_controller:control --roll-torque 20 \
  --output results/runs/headless.csv
```

## 记录与绘图

曲线面板显示 **roll angle、steering angle、实际 steering torque**；每 200 ms 刷新一次。CSV 按 1 ms 控制周期记录全部样本，曲线显示可抽稀，不影响记录。默认文件为 `results/runs/dashboard.csv`；再次启动会覆盖同名文件，使用 `--output` 保留独立实验。

| CSV 字段 | 含义 / 单位 |
|---|---|
| time_s | 本次试验的仿真时间，s |
| trial_id | 重启后的试验编号，从 0 开始 |
| roll_rad | 车体横滚角，rad |
| steer_rad | 前架转向关节角，rad |
| applied_steering_torque_Nm | 实際施加、经限幅的转向力矩，Nm |
| steering_command | 控制器输出：torque 模式 Nm；angle 模式 rad |
| roll_rate_rad_s / steer_rate_rad_s | 横滚 / 转向角速度，rad/s |
| forward_speed_m_s | 当前纵向速度，m/s |
| body_ground_contacts | 车架/骑手倒地碰撞接触数量 |

图中角度换算为度，力矩为 Nm。实际力矩与角度目标、未限幅控制命令不同。离线导出全部 trial 的 PNG 和 PDF：

```bash
python3 plot_signals.py results/runs/dashboard.csv
```

## 当前模型及控制接口

模型包含自由车架、可选固定骑手（当前禁用）、倾斜转向轴、前叉/前轮、后摇臂/后轮、前后悬架弹簧预载及非对称阻尼、后连杆闭环、重力和倒地碰撞。轮胎使用原TUM的 Fx/Fy/Mz 公式，结合侧倾及侧向松弛；法向接触为MuJoCo椭球近似。它不是经过实车验证的完整轮胎变形模型。

`balance_env.py` 的 `BalanceEnv` 提供 `reset(speed)`、`observe()`、`step(torque_Nm)`、`step_angle(target_rad)`、`set_disturbance()`。前架转向关节及整个前轮组件均可运动；角度输入通过PD力矩伺服实现，默认限幅 ±10 Nm，不是强制修改关节角。详见控制接口文档。

控制周期固定默认 **1 ms**，内部物理步长保持 **50 µs**；本次整理没有改变步长。轮胎力默认每 0.2 ms 更新。模型没有内置恒速、路径或平衡控制器；启动器可加载外部模块。PID参数为 `configs/roll_pid.json`。

原始TUM工程保持不变。`configs/motorcycle.json` 保存提取参数，`configs/source_sha256.json` 保存来源校验，`build_model.py` 保留完整模型生成链及中间MJCF。重建会覆盖生成的模型/配置，日常运行不需要执行重建。

## ROS2

ROS2可使用同一个纯Python控制函数，通过 `/balance/state` 和 `/balance/command` 闭环运行。新增 `/balance/pause` 和 `/balance/reset` 服务，以及ROS三维窗口和曲线控制面板。详见 [ROS2中文文档](ros2/README.md)。

当前本机已检查 ROS2 **Lyrical + 系统Python3.14**；MuJoCo虚拟环境为Python3.12，因此通过独立物理进程通信。不要在MuJoCo虚拟环境中直接导入本机rclpy二进制模块。其他ROS发行版未在此机器验证。

## 验证及范围

本次真实进程测试通过：直接运行和ROS2的暂停/恢复/重启；ROS2 torque/angle命令链路、控制器缺失超时；PID/零控制器各2000个1ms周期及离线命令回放一致性。记录位于 `results/run_controls/`、`results/ros2_bridge/`、`results/ros2_pid/`。

本工具环境无法连接Ubuntu桌面，**按钮命令链路已测试，桌面窗口显示和鼠标交互需本机确认**。曲线已实际导出PNG/PDF。历史4 m/s、20 Nm扰动下PID与零控制器均会倒地；8 m/s小扰动例显示PID降低横滚响应。这些样例不证明所有速度及扰动均可稳定。

```bash
source /opt/ros/lyrical/setup.bash
python3 tests/check_run_controls.py
python3 ros2/check_ros2_bridge.py
python3 ros2/check_ros2_pid.py
.venv/bin/python tests/check_controller_feasibility.py
```

早期入口、临时诊断和步长基准已清理，关键检查集中到 `tests/`。清理记录见 `docs/cleanup_current.json`；历史报告中的旧命令仅供追溯，当前命令以本README为准。


## PPO 左右镜像训练与评估

训练入口 `rl/train_ppo.py` 现在将随机初始倾角、转向角与其左右镜像交替用于相邻回合。该机制只平衡初始条件，不强制动作或网络对称。奖励、七维观测、转向力矩接口和物理步长保持不变。

最佳策略按六个固定工况的平均存活时间、最短存活时间、平均奖励依次评选。工况为 `(roll_deg, steer_deg)`：`(1,0), (-1,0), (2,0.5), (-2,-0.5), (1,-0.5), (-1,0.5)`。输出包括逐工况 CSV、汇总，以及前 0.2 秒镜像工况力矩和的绝对值；该值越小表示这项初始响应越接近对称，不代表整体控制性能。

在项目根目录运行：
```bash
.venv/bin/python -u rl/train_ppo.py --steps 10240 --seed 0
.venv/bin/python -u rl/paired_evaluation.py "results/rl/<run>/best/best_model.zip"
```

六个工况用于诊断和策略选择，不是独立泛化验证。正式验证还需要其他初始条件、速度和扰动。`best/metrics.json` 的 `label=initial` 表示最佳文件仍是未训练网络，不能视为学习成功。原 `rl/evaluate.py` 保留单工况评估，不能替代本节的镜像评估。


## 局部线性反馈平衡基准

`rl/check_linear_balance.py` 对原非线性模型做小扰动辨识，生成四状态与八状态 LQR，并测试左右 ±1° 初始倾角。运行 `.venv/bin/python -u rl/check_linear_balance.py` 会创建独立结果目录，不修改物理参数。`rl/linear_controller.py` 提供已验证的四状态反馈，使用滚转角、滚转角速度、转向角及转向角速度，单位 rad / rad/s；每 10 ms 更新一次，力矩限制 ±10 Nm。该控制器只在初速 4 m/s 附近做过局部验证，不控制速度和路径，也未替换 PPO 或默认控制器。

本次结果：`results/linear_balance/20261025_231323_981269/report.md`。±1°、±2°组合状态及 ±5 Nm、0.1 s 滚转扰动测试均完成 5 s 并恢复直立；这些结果不能直接外推到实车或其他速度。


### 固定 LQR 增益的适用范围测试

运行 `.venv/bin/python -u rl/check_lqr_envelope.py`，可复现 26 组测试：4 m/s、±1° 初始倾角持续 20 s；4 m/s 下 ±2°、±3°、±5° 持续 10 s；其余整数初速 1～10 m/s 下 ±1° 持续 10 s。所有测试使用同一组增益，无外部扰动、速度或路径控制。恢复判据为末尾连续至少 1 s 满足 |roll|<0.1°、|roll rate|<0.5°/s。

结果目录：`results/lqr_envelope/20261026_075414_550614/`。4 m/s 的长时间与所列倾角测试均恢复；初速 2～10 m/s 的离散 ±1° 工况均恢复；初速 1 m/s 两侧均在约 2.08 s 达到跌倒终止条件，实际速度下降到约 0.677 m/s。该结果不代表整个连续速度/状态范围均稳定，也不代表低速无法使用其他增益控制。模型、轮胎、物理步长和控制器增益均保持不变。
