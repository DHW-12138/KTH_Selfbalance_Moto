# ROS2 接入

[English](README.en.md) · [项目README](../README.md)

本机验证环境为 ROS2 Lyrical、系统Python3.14；MuJoCo在Python3.12的 `.venv` 中运行。ROS节点与独立物理进程通过JSON管道通信，避免二进制ABI不兼容。以下三终端使用同一 `ROS_DOMAIN_ID`；未设置时均使用默认值。

## 三维可视化、曲线及控制按钮

每个终端先执行：

```bash
source /opt/ros/lyrical/setup.bash
cd "/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1"
```

终端1：启动PID控制节点。它不导入MuJoCo，可直接包装纯Python控制模块。

```bash
python3 ros2/run_controller.py --ros-args -p controller:=roll_pid_controller:control
```

终端2：启动仿真、三维窗口及CSV记录。

```bash
python3 ros2/run_sim.py --ros-args \
  -p speed:=4.0 -p duration:=10.0 -p roll_pulse_Nm:=20.0 \
  -p pulse_start_s:=1.0 -p pulse_duration_s:=0.2 \
  -p viewer:=true -p hold:=true \
  -p output:="$(pwd)/results/runs/ros.csv"
```

终端3：实时曲线和 **Pause / Resume / Restart test** 按钮。

```bash
python3 ros2/live_dashboard.py results/runs/ros.csv
```

三维窗口获得键盘焦点后 Space 暂停/继续、R重启。重启返回初始姿态/初速/扰动计时，更新run_id并清除PID历史；CSV的trial_id加一。到达时长后hold保持暂停，重启可重复试验。ROS曲线面板关闭不会停止ROS节点；关闭三维窗口或在仿真终端Ctrl+C停止仿真，在控制终端Ctrl+C停止控制器。无桌面时省略 `viewer:=true`；自动结束时省略 `hold:=true`。

4 m/s的示例PID不能保持平衡。可修改speed或用 `controller:=ros2_example_controller:control` 输入零转向命令进行对照。ROS仿真默认speed为8 m/s，扰动为0；请显式指定测试设置。

## 接口与服务

| 名称 | 类型 / 用途 |
|---|---|
| /balance/state | std_msgs/String，JSON观测及run_id、seq、input_mode、trial_id、paused、finished |
| /balance/command | std_msgs/String，JSON命令含schema=1、run_id、seq、mode、value |
| /clock | rosgraph_msgs/Clock，仿真时间，重启后归零 |
| /balance/pause | std_srvs/SetBool，true暂停、false继续 |
| /balance/reset | std_srvs/Trigger，排队重启并通知控制节点重置 |

服务返回表示请求已接受；reset完成后以新的state/run_id为准。已发出的一个物理周期可能在pause请求后完成。测试结束需reset，不能通过resume延长时长。

```bash
ros2 service call /balance/pause std_srvs/srv/SetBool '{data: true}'
ros2 service call /balance/pause std_srvs/srv/SetBool '{data: false}'
ros2 service call /balance/reset std_srvs/srv/Trigger '{}'
```

命令必须匹配当前run_id/seq/mode；每个状态只推进一次控制周期，不重用旧命令。默认control_dt=0.001 s、physics_dt=0.00005 s；锁步保证仿真周期，不保证墙钟实时性。控制器缺失超过command_timeout（默认5秒）会停止，暂停状态不触发该超时。

角度模式在仿真节点加入 `-p input_mode:=angle`；控制函数需返回rad而非Nm，并读取 `obs.input_mode`。角度目标允许±0.65rad，内部PD力矩受默认±10Nm限幅；不要将只支持力矩的示例PID直接用于角度模式。

自定义模块：`def control(obs): return torque_Nm`，以及 `def reset(): ...`。有状态算法必须用reset清除积分、滤波与历史；无状态算法也提供空reset以支持本桥接的重复试验。接口通过SimpleNamespace传入观测；可共用模拟和ROS代码，但真实车辆仍需传感器单位/坐标、执行器、延迟及安全停机适配。

## 记录和验证

CSV每1ms记录roll_rad、steer_rad、applied_steering_torque_Nm等字段。`steering_command`是输入目标，实际力矩以applied字段为准。重复启动覆盖同名输出；重启在同一文件追加新trial。导出角度（度）及力矩（Nm）曲线：

```bash
python3 plot_signals.py results/runs/ros.csv
python3 tests/check_run_controls.py
python3 ros2/check_ros2_bridge.py
python3 ros2/check_ros2_pid.py
```

本机真实进程测试通过暂停/重启/恢复、torque/angle/超时，以及PID和零控制器各2000步离线回放一致性。桌面窗口无法由当前工具环境实测。其他ROS发行版及实车部署未验证。

也可把 `ros2/tcmax_balance_bridge` 放入ROS工作空间src后用colcon构建；其入口为 `ros2 run tcmax_balance_bridge sim_node` 和 `controller_node`（以setup.py中的entry_points为准），跨目录安装需设置 `model_dir` 指向模型目录。当前验证使用上述直接Python入口。
