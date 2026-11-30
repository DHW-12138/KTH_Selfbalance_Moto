# 侧倾PID与ROS 2接入测试

控制算法：`../roll_pid_controller.py`。参数：`../configs/roll_pid.json`。

输入为侧倾角及侧倾角速度，输出为转向关节力矩N·m：

```text
e = target_roll - roll
u = output_sign * (Kp*e + Ki*integral(e) - Kd*filtered_roll_rate)
```

目标侧倾角为0，初始参数Kp=40Nm/rad、Ki=2Nm/(rad·s)、Kd=8Nm·s/rad。微分使用20Hz一阶滤波的测量角速度，避免目标跳变的微分冲击。力矩限幅±10Nm，积分限幅±0.5rad·s；饱和且积分会进一步推高输出时暂停积分。重复时间戳不重复积分，时间倒退时重置。参数是接入测试初值，未完成控制器调参；方向也应在后续全状态闭环测试中继续核对。

## 启动

两个终端都先执行：

```bash
source /opt/ros/lyrical/setup.bash
cd '/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1'
export ROS_LOG_DIR="$PWD/results/ros2_pid/ros_logs"
```

终端1：

```bash
python3 ros2/run_controller.py --ros-args -p controller:=roll_pid_controller:control
```

终端2：

```bash
python3 ros2/run_sim.py --ros-args -p speed:=8.0 -p duration:=2.0 \
  -p roll_pulse_Nm:=20.0 -p output:="$PWD/results/ros2_pid/manual.csv"
```

第0.5秒施加20Nm峰值、0.2秒半余弦翻滚力矩脉冲，促使模型产生可测侧倾响应。扰动是车架局部X方向的外部力矩，独立于PID输出的转向关节力矩。默认`roll_pulse_Nm=0`，不施加扰动。可修改`pulse_start_s`和`pulse_duration_s`。这两个ROS节点仍是逐步握手，1ms仿真控制周期、50µs物理子步，不保证墙钟1kHz。

同一份PID也可用于直接入口：

```bash
.venv/bin/python run_balance.py --controller roll_pid_controller:control --speed 8
```

该直接入口不自带上述ROS扰动。PID仅返回N·m，不能使用angle模式。修改JSON后重新启动控制节点才能加载参数。每次重启仿真也应重启控制节点，清除积分与滤波历史。

## 自动验证

```bash
python3 ros2/check_ros2_pid.py
```

在专用ROS_DOMAIN_ID=74下分别运行PID与零输出参考，各2秒、2000个控制周期。检查序号连续、每步时间0.001秒、指令到实际力矩一致、输出有限且限幅，并用另一份新建PID对象逐步重算，核对ROS控制节点的输出。相同工况的零输出轨迹用于初步比较，不作为完整性能验证。

结果在`results/ros2_pid/`：`pid.csv`、`zero.csv`、`check.json`及两节点日志。报告见`report.md`。测试未验证所有车速、大扰动或实车闭环稳定性。
