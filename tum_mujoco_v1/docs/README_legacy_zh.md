> 清理说明：2026-10-08已删除部分旧测试输出与对应后处理脚本。本文是清理前的开发历史，所述历史结果路径可能不再存在；当前操作以新版README为准。

# 历史开发说明（截至2026-10-08）

以下为原README存档，按开发阶段记录，部分结论已被后续版本替代。当前运行方式与限制以项目README及BALANCE_INTERFACE.md为准。文中的路径以tum_mujoco_v1目录为基准。

# 摩托车 MuJoCo 第一版：参数和可视化

本版使用原 TUM 参数，不是已标定的 Super Soco TC Max。原始 TUM 项目没有修改。

- 保留空间自由关节、转向、前悬架、后摇臂和两个车轮转动：nv=11，nq=12。
- 原车架、叉体、摇臂的弹性与骑手运动暂时固定，保留其物理质量与惯量。
- 总质量 249.21 kg；按源 frame 计算轮距 1.409988 m。
- 不设置初始速度，不包含 actuator、扰动、控制器或动力学循环。
- 查看器只调用 mj_forward 更新静态姿态，不调用 mj_step。
- 碰撞力全部禁用。本版不验证轮胎动力学、静态支撑或自平衡性能。
- 外观为展示用几何：轮胎截面取原参数，车架、座椅、辐条、骑手形状是示意外形，不是 CAD。
- 轮胎力、弹簧阻尼原参数仅保存，不在本版施加力。后减振器连杆和骑手柔性未重建。

## 打开

此工作区已经准备好独立环境。运行：

```bash
./open_viewer.sh
```

鼠标在 MuJoCo 窗口中旋转、平移和缩放视角。

| 键 | 静态姿态调整 |
|---|---|
| J / L | 左右转向 |
| I / K | 前悬架伸缩 |
| U / O | 后摇臂摆动 |
| N / M | 前轮 / 后轮转动 |
| R | 恢复打开时的姿态 |

键盘调整仅更新位置，不引入速度或控制器。关节范围是本版展示用限制，不是 TUM 或 TC Max 实测行程。

可指定打开时姿态：

```bash
./open_viewer.sh --steer-deg 15 --front-susp-mm 20 --rear-susp-deg 3
```

## 改参数

只修改 `configs/motorcycle.json`，再生成模型并重新打开：

```bash
.venv/bin/python build_model.py
./open_viewer.sh
```

参数分为 `geometry`（caster）、`groups`（五组源参数）和 `visual_limits`（展示限制）。向量为 x/y/z，惯量数组为 3×3 按行展开，单位 SI。`nominal_wheelbase_m` 是参考标量；真实轮距由转向头、前叉、后摇臂几何生成，修改它本身不会缩放车辆。轮径 r 与截面 rc 改动后重建轮胎 OBJ。

修改质量和完整惯量须保持物理一致，MuJoCo 会检查惯量。模型 body 的显式 inertial 与展示 geom 分开，改变外观不改变质量。

坐标处理：chassis 原点为原 point_for_kin，Frame 质心为其负偏移；转向关于倾斜的局部 z；前叉滑动沿局部 z；轮轴为局部 y。骑手上半身的 30° 姿态及 MTM_Trafo 惯量变换已处理。道路统一到 z=0，没有把源数据中的道路高度当作轮胎半径。

## 文件

- `models/motorcycle.xml`：可直接由 MuJoCo 加载的模型。
- `configs/motorcycle.json`：可编辑参数，含原五组 XML 数值。
- `configs/geometry_check.json`：生成时质量、轮轴位置和轮距记录。
- `configs/source_sha256.json`：原项目文件校验值。
- `build_model.py`：从参数生成 MJCF 和轮胎网格，不访问或修改原目录。
- `view_model.py` / `open_viewer.sh`：静态查看器。
- `preview.png`：经 MuJoCo 实际渲染的预览。
- `assets/`：生成的轮胎 OBJ。
- `SOURCE_LICENSE.txt`：原项目 LGPL v3 许可证。

## 复制到其他电脑

压缩包不包含独立环境。先安装 Python 3.12 或其他 MuJoCo 支持版本，再创建环境和安装依赖：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
./open_viewer.sh
```

Ubuntu 如果无法创建环境，需要安装对应 Python 版本的 venv 支持。交互窗口需要图形桌面和 OpenGL；已验证本环境可用 EGL 离屏渲染，尚未实际操作桌面交互窗口。

生成静态图片：

```bash
MUJOCO_GL=egl .venv/bin/python view_model.py --render preview.png
```

## 来源与验证

源项目：TUMFTM/motorcycle_model；作者 Francesco Passigato、Dirk Wisselmann，骑手模型部分 Michael Härtl，README 致谢 Martin Förg。参数参考 Sharp、Evangelou、Limebeer (2004)。保留来源与原许可证，不宣称新增示意外形属于原作者。

验证版本 MuJoCo 3.15.0。已核对加载、自由度、零 actuator、总质量、默认两轮中心位置、修改姿态后的前叉/后轮运动，以及源文件校验值。没有执行动力学仿真。

## 动态开发第一步：刚性接触测试模型

新增 `models/motorcycle_dynamic.xml`，保留原 `motorcycle.xml` 静态模型。

- 固定转向、前悬架和后摇臂的相对运动，保留其质量惯量。
- 车体空间运动 6 自由度，加两轮自转，共 nv=8，nq=9。
- 两轮各用沿轮轴的圆柱碰撞体；原轮胎网格只负责显示。
- 仅轮胎碰撞体与地面产生接触，其余展示几何不参与碰撞。
- 摩擦系数 1、接触时间常数 0.01 s 等为本阶段测试设置，不是已标定的 TUM 轮胎系数。
- 使用 MuJoCo 原生接触，不包含 TUM 侧偏、外倾、松弛及回正力矩公式。
- 无驱动、控制器、初始速度或侧倾约束。该模型的直立支撑检查不证明它能自动平衡。

重新生成两个模型：

```bash
.venv/bin/python build_model.py --dynamic
```

查看动态测试模型结构（窗口不推进时间）：

```bash
./open_dynamic.sh
```

运行 2 秒无初速的支撑检查（无窗口），结果写入 `dynamic_validation.json`：

```bash
.venv/bin/python check_dynamic.py
```

已验证两轮支撑力之和与重量一致、没有数值警告，原静态模型仍可正常加载。下一步才添加有初速的直线滑行程序；现在不提供 `run_straight.py`，避免把支撑检查当作行驶测试。

## 动态开发第二步：有初速的直线滑行

已新增 `run_straight.py`、`open_straight.sh` 及 `models/motorcycle_straight.xml`。前一阶段所述“尚无直行程序”现在已完成。

```bash
./open_straight.sh
```

默认初速 10 m/s（36 km/h），先无窗口静置 2 秒使接触支撑稳定，再设置车体速度与前后轮速，显示 5 秒滑行。相机跟随车体，运行结束窗口自动关闭。关闭窗口可提前结束。查看器键盘不控制转向或速度。

**默认是平面约束测试**：车体仅允许 x 前进、z 升降及俯仰；横移、侧倾、偏航不能运动。转向和悬架也固定。这是验证轮胎接触和滚动的机械限制，不是自平衡控制器。无驱动、无制动、无扰动。

指定速度和时长，速度单位 m/s：

```bash
./open_straight.sh --speed 5 --duration 10
```

去掉车体平面限制（仍固定转向和悬架）：

```bash
./open_straight.sh --free --speed 10 --duration 5
```

自由模式侧倾超过 45 度或车架原点高度低于 0.2 m 时停止。车架没有碰撞几何，因此不研究倒地之后的运动。理想对称初态不倒下，不证明抗扰或稳定性。

无窗口运行：

```bash
./open_straight.sh --headless
```

日志保存在 `results/straight_planar/` 或 `results/straight_free/`：`trajectory.csv` 记录位置、速度、侧倾、轮速和轮胎法向力；`summary.json` 记录距离、最终速度和模型限制。同一模式再次运行会覆盖该目录的日志，可用 `--output PATH` 指定不同目录保存。

本阶段没有空气阻力和滚阻模型，所以速度基本保持初速；这不表示真实摩托车可以无动力恒速行驶。摩擦主要用于滚动接触，不等于完整轮胎模型。已核验默认 5 秒前进约 49.99 m、两轮支撑为正、滚动速度误差小于 0.01 m/s、无数值警告。自由模式另完成理想初态 2 秒检查。桌面窗口交互尚未手动操作验证。

模型更新时执行 `.venv/bin/python build_model.py --dynamic`，会同时生成静态、自由车体接触和受约束直行三个 XML。

## 悬架版本：弹簧、预载、非对称阻尼及后连杆

运行新版本（原刚性滑行入口保持可用）：

```bash
./open_suspension.sh --speed 10 --duration 5
```

默认仍为平面约束直行，转向固定；前悬架和后摇臂现在参与动力学。使用 `--free` 解除车体平面限制；`--headless` 无窗口运行。程序先静置 5 秒，再设置车速与轮速。平路初态已经接近平衡，所以滑行时悬架变化很小，不会默认施加扰动。

本版保留已有 MuJoCo 原生圆柱轮胎接触，未加入 TUM 轮胎力公式；接触仍负责支撑，不能取消全部地面作用。

### 悬架作用

- 前悬架沿叉轴伸缩，用两端 site 的空间 tendon 表示弹簧和减振器。
- 前弹簧刚度 17000 N/m，基准长度 0.35 m，预载 906.30 N。
- 前压缩/回弹阻尼分别为 101.5 / 432.9 N·s/m，来自原 2 m/s 时 203 / 865.8 N 的力表。
- 后弹簧刚度 58570 N/m，基准长度 0.313521 m，预载 1946.22 N。
- 后压缩/回弹阻尼为 9600 / 13700 N·s/m，来自原 1 m/s 时的力表。
- 自由长度按原式 `L0 + preload/k` 定义。长度 L0 是原参考装配状态，不是零预载自由长度；`compression_m` 表示相对该装配状态的压缩，弹簧已在该状态预压。
- 后摇臂绕 y 轴运动，连杆 Rocker 绕车架 p19 转动，拉杆连接 Rocker/p20 与摇臂 p22；connect 约束闭合端点。减振器下端在 Rocker/p21，上端在车架 rear_suspension_top。
- Spring tendon 把力经实际几何和连杆传到摇臂，不直接给摇臂填一个等效常数刚度。
- 连杆有实际广义坐标、惯量和约束反力参与求解，不只是展示动画。

原 Rocker 和固定 Rocker_arm 的 0.0001 kg·m² 惯量合并为 0.0002；拉杆沿用 0.0001。原辅助连杆质量为零，MuJoCo 运动刚体需要正质量，因此摇臂连杆及拉杆各给 0.001 kg 数值正则化质量。这不是实测连杆质量，总质量变成 249.212 kg。后续若获得真实连杆质量惯量，应替换这些近零质量辅助值。

闭环是 MuJoCo 的软等式约束，允许微小误差。悬架版本时间步为 0.00005 s，约束时间常数为 0.0001 s；轻连杆与强阻尼下不能直接沿用旧刚性版本的 0.001 s。当前运动限位仍是示意值，未添加真实缓冲块、摩擦或实际触底力曲线。

### 参数与文件

- `configs/motorcycle.json`：前/后弹簧刚度、压缩/回弹力表参数及连杆几何。
- `configs/suspension.json`：预载、原模型硬编码拉杆尺寸和姿态、正则化质量、时间步和闭环设置。
- `suspension.py`：模型构建及根据伸缩方向选择阻尼支路。
- `models/motorcycle_suspension.xml`：平面约束版本。
- `models/motorcycle_suspension_free.xml`：自由车体版本。
- `results/suspension_planar/`、`results/suspension_free/`：滑行记录，新增减振器长度/速度/弹簧力/阻尼力、连杆角度和闭环误差。
- `preview_suspension.png`：绿色减振器、橙色摇臂连杆、青色拉杆。

改参数后重新生成：

```bash
.venv/bin/python build_model.py --suspension
```

压缩/回弹不对称阻尼由运行程序每步选择；直接用其他 MuJoCo 查看器加载 XML，只会使用 XML 中的压缩支路基准阻尼。要获得完整两支路行为，请使用本项目的 `open_suspension.sh` 或 `Suspension.step()`。

### 验证

```bash
.venv/bin/python check_suspension.py
```

验证初态预载、静态支撑、抬高车体 10 mm 后释放、阻尼耗能方向、连杆实际运动及时间步减半检查。释放测试只发生在此验证程序，不是滑行默认扰动。

已通过验证：无数值警告，振动恢复到平衡；释放过程中后连杆闭合误差峰值约 0.016 mm；平面模式 10 m/s 滑行 5 秒约 50 m，另完成自由车体模式 2 秒检查。尚未与原 MBSim 输出或实车实验对照，不证明自平衡性能。


## 动态转向实验

`models/motorcycle_steering.xml` 在自由车体悬架版本上恢复倾斜转向轴的 `steer` 关节，加入 6.944 N·m·s/rad 的粘性阻尼及 `steering_torque` 力矩执行器。前后悬架、预载、非对称阻尼和后连杆闭环继续由原悬架运行逻辑处理。车体横移、侧倾和偏航自由，不加自动平衡、驱动或制动控制器。

在 Ubuntu 终端运行：

```bash
cd "/home/hanswang/Data/Ubuntu files/Codex/tcmax_mujoco"
./tum_mujoco_v1/open_steering.sh --speed 10 --duration 5 --torque 1 --pulse-start 0.5 --pulse-duration 0.2
```

速度单位 m/s，时间单位 s，力矩单位 N·m。力矩在指定区间按半余弦平滑升降，区间外为零；输入的是力矩，转向角由动力学求解，没有直接覆盖关节角度。`--torque -1` 测试反向输入，`--torque 0` 测试无输入的被动转向。加入 `--headless` 可关闭窗口进行计算。默认力矩上限 ±10 N·m 是实验设置，参数在 `configs/steering.json`，不是实测转向能力。修改该配置后运行 `.venv/bin/python build_model.py --steering` 重新生成模型（在本目录内）。

结果默认写入 `results/steering/trajectory.csv` 和 `summary.json`，包含转向角、角速度、输入力矩、车体侧倾、偏航、轨迹及悬架状态。重复运行会覆盖默认结果；用 `--output` 指定其他目录保留各次实验。`check_steering.py` 检查零输入、正负脉冲的响应、数值警告及后连杆闭合误差。

这一步验证转向关节和力矩输入。圆柱轮地接触仍是简化模型，未加入 TUM 轮胎侧偏力和外倾力，不能用这些结果验证真实摩托车转弯半径或稳定性。默认小脉冲反应很小；车身超过 45° 侧倾或高度低于 0.2 m 时停止实验，并在结果中标记。直接用通用 XML 查看器不会执行悬架运行器中的非对称阻尼切换，建议使用上述脚本。


## 按键交互转向

在 Ubuntu 图形桌面的终端启动：

```bash
cd "/home/hanswang/Data/Ubuntu files/Codex/tcmax_mujoco"
./tum_mujoco_v1/open_interactive.sh --speed 10 --torque 1
```

点击模型窗口使其获得键盘焦点。按住 A / D 施加正 / 负转向力矩，松开后立即归零，两键同时按下也为零。失去窗口焦点时输入归零。R 恢复静载平衡姿态、指定初速和车轮转速；Esc 退出。滚轮缩放，摄像机自动跟随车体。窗口显示时间、车速（车体平移速度大小）、转向角、侧倾角、施加力矩及阻尼。超过侧倾/高度停止条件时画面暂停，按 R 重新开始。

`--speed` 单位 m/s；`--torque` 是按住按键时力矩大小，范围 0..10 N·m；`--damping` 可选，覆盖本次运行的转向阻尼，单位 N·m·s/rad，例如 `--damping 6.944`。这些选项不写回参数文件。该窗口专用于实时交互，不自动保存轨迹；要保存可复现实验请使用 `open_steering.sh` 的脉冲入口。按键正负方向以模型关节坐标为准，不能直接等同于行驶中的左转/右转。

`./tum_mujoco_v1/open_interactive.sh --headless --duration 2` 可从项目根目录验证计算和重置逻辑，不打开窗口。简化圆柱轮胎和无自动平衡控制器的限制继续适用。按键输入是力矩，不是指定转向角；默认小力矩产生的角度可能很小。


## 轮地接触与转向诊断：圆弧胎面对照

保留圆柱参考版本，新增 `models/motorcycle_steering_rounded.xml`。`--tire-contact rounded` 在交互和脉冲入口中选择实验版本；不指定时仍加载圆柱参考版本。新增 `--unloaded` 交互诊断：初速强制为零、车体整体升高 0.6 m、关闭重力和地面接触，不加支撑或指定转向角；该模式用于检查转向连接，不代表真实悬空悬架平衡。

从项目根目录运行，先检查静止接地时的前轮转向（短按 A / D）：

```bash
./tum_mujoco_v1/open_interactive.sh --tire-contact rounded --speed 0 --torque 1
```

再对比原接触和离地模式：

```bash
./tum_mujoco_v1/open_interactive.sh --tire-contact cylinder --speed 0 --torque 1
./tum_mujoco_v1/open_interactive.sh --unloaded --torque 1
```

行驶对照使用 `--tire-contact rounded --speed 10 --torque 1`。圆弧轮胎更容易激发侧倾，无自动平衡控制器，失稳停止后按 R 重置。无需增加力矩到上限来观察静止转向。

圆弧版本使用 TUM 的外半径 r 和断面半径 rc 生成环面网格，并由 MuJoCo 取凸包进行碰撞；轮孔会被凸包填充，外胎面保持圆弧近似。不是弹性胎面，也没有轮胎侧偏、外倾力模型。原圆柱半宽为 rc/2，新圆弧半宽为 rc。质量、惯量、摩擦、悬架和转向阻尼不变。额外的同宽圆柱实验用于排除单纯轮宽变化解释。128×32 网格是有限分辨率的近似，不能声称接触完全光滑。

`diagnose_contact.py --refine` 在本目录运行，生成离地无重力、静止接地和 10 m/s 行驶的接触诊断。所有主对照均施加 1 N·m，0.2–0.7 s 持续矩形输入，计算至 1 s。此处脉冲不是原运行器的半余弦脉冲，不能直接比较其角度数值。

| 模式 | 原圆柱最大转向角 | 圆弧近似最大转向角 |
|---|---:|---:|
| 离地无重力 | 4.118° | 4.118° |
| 静止接地 | 0.0768° | 9.600° |
| 10 m/s 行驶 | 0.0489° | 0.4350° |

行驶输入期间前轮接触投影到转向轴的平均反力矩：圆柱约 -0.923 N·m，圆弧约 -0.326 N·m；同宽圆柱约 -0.980 N·m，最大角度约 0.0144°。这些对照支持接触几何明显影响转向响应；静止圆弧角度大于离地值还包含载荷、几何与自由车身耦合，不能视作理想自由转向。

步长减半使圆弧行驶最大角度变化约 0.018%；网格增加到 256×64 后变化约 0.87%。零输入无明显侧倾/转向，正反输入峰值角度对称；全部测试无数值警告，后连杆闭合误差小于 0.1 mm。结果仅验证这组短时间数值实验，尚未对实测转向力矩或车辆稳定性标定。

数据在 `results/contact_diagnosis/`：各模式 CSV、`summary.json`、`additional_checks.json` 和 `validation.json`。CSV 的 `front_contact_Nm` 是前轮接触力/力矩通过接触点雅可比投影到转向自由度的广义力；`all_constraint_Nm` 还包含其他约束，二者不要混淆。`build_model.py --steering` 会同时重建圆柱与圆弧模型，单独运行 `tire_contact.py` 也可从现有圆柱模型重建实验版本。

碰撞凸包机制见 MuJoCo 官方说明：https://mujoco.readthedocs.io/en/stable/computation/


## 简化轮胎侧向力版本

在项目根目录启动交互窗口：

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --speed 10 --torque 1
```

A/D 仍是转向力矩，R 重置。窗口额外显示 `Front Fy (N)` / `Rear Fy (N)`，分别为前后轮在各自轮胎坐标系中的侧向力；正号沿轮轴投影到地面的正向。保留悬架、后连杆及转向阻尼，没有自动平衡、驱动或制动控制器。第一版先不包含外倾力。

保存可重复的脉冲实验：

```bash
./tum_mujoco_v1/open_steering.sh --tire-forces --speed 10 --duration 2 --torque 1 --headless
```

新模型在 `models/motorcycle_tire_forces.xml`，运行逻辑在 `tire_forces.py`，数值设置在 `configs/tire_forces.json`。`--tire-forces` 自动选择自由车身转向模型，优先于 `--tire-contact`。普通圆柱和圆弧网格版本仍保留。重建 `build_model.py --steering` 会生成所有版本。**仅加载 XML 不会执行 Python 中的轮胎力，必须使用上述运行器。**

### 力模型与参数来源

原项目 `Motorcycle.mbsx` 的 `Kyal_f` / `Kyal_r` 和纵向力公式提供载荷相关的小侧偏刚度与纵向滑移刚度。此处取外倾角为零的刚度表达式：

- `C_alpha = pKy1 * Fz0 * sin(pKy2 * atan(Fz/(pKy3*Fz0)))`，单位 N/rad。
- `C_kappa = Fz*(pKx1+pKx2*dfz)*exp(pKx3*dfz)`，其中 `dfz=(Fz-Fz0)/Fz0`，单位 N。
- 正向轮胎坐标由轮轴及地面法向构造，后轮和前轮自转不会改变该朝向。接地点速度包含车体运动和车轮旋转。
- `alpha = atan2(v_lateral, sqrt(v_axle_longitudinal^2+v_regularization^2))`；`Fy=-C_alpha*alpha`，与接地点侧向滑动相反。反向行驶时同样抵抗滑动。
- `kappa=-v_contact_longitudinal/sqrt(v_axle_longitudinal^2+v_regularization^2)`，`Fx=C_kappa*kappa`。
- Fx/Fy 联合缩放，使 `sqrt(Fx^2+Fy^2)<=mu*Fz`；此为简化摩擦圆饱和，不是 TUM 的完整组合滑移 Magic Formula。

Fz0 前轮 1100 N、后轮 1600 N，pKy/pKx 来自本项目 `configs/motorcycle.json` 中保存的 TUM 参数。mu=1.0、低速正则化 0.5 m/s、忽略载荷阈值 1 N 是未标定的建模/数值选项；没有把它们当作 TC Max 实测值。低速响应是正则化阻力近似，不是静摩擦模型。完整轮胎松弛、外倾推力、回正力矩、滚阻和空气阻力尚未实现。

### 接触与计算方法

为了避免新增侧向力与 MuJoCo 原有摩擦重复，轮胎力版本的显式接触对设为 `condim=1`，由原生接触只计算法向力。纵向和侧向切向力全部由轮胎模块计算，施加于轮体上的胎面支撑点；对应的轮轴和转向轴力矩由力的作用位置自然产生。

法向载荷先在当前状态下不含切向力求解，再计算切向力并积分；这是显式单次估计，未做法向/切向耦合迭代。轮胎模块拥有并清空 `qfrc_applied`，以后若加入其他外力必须统一组合，不能从另一个模块同时写入同一数组。

圆弧网格配合显式轮胎力时出现零输入偏移，因此本版本改用平滑椭球作为法向碰撞近似。椭球半轴为 `(r,rc,r)`，保持外半径及半宽，质量/惯量仍取源文件显式值；**椭球胎肩和断面曲率与 TUM 环面不同**。显示外形仍是原轮胎网格，倾斜时接触外形与显示外形存在差异。这是第一版平滑接触近似，不是已经标定的轮胎几何。切向力施加点由同一椭球的解析支撑点计算。

### 结果和验证

默认输出在 `results/tire_forces/`。轨迹 CSV 额外记录前后轮法向载荷、侧偏角、纵向滑移率、Fx/Fy、侧偏刚度和接触滑移功率。轮胎力列是各积分步开始时计算的值，与步后姿态差一个极小步长。

`check_tire_forces.py` 检查正反/零侧滑力方向、摩擦圆、滑移耗散、无接触无力、零输入及正负脉冲响应；加 `--refine` 可重做半步长对照。结果在 `results/tire_force_validation/`，不等于真实车辆验证。无平衡控制时长期可能侧倾倒下，安全停止逻辑保持不变。


本次 10 m/s、2 s、1 N·m 半余弦短脉冲验证：正向输入末端横向位移 -0.05010 m、偏航 -0.48243°；反向输入 +0.04940 m、+0.47868°；零输入横向偏移 -0.000348 m。正向输入前后轮侧向力峰值约 9.87 N / 10.97 N。步长减半后末端横向位移差 0.000276 m、偏航差 0.00148°。全部无数值警告。结果受自由车身侧倾耦合影响，正转向力矩不意味着最终轨迹一定向正侧转弯。

轮胎力在 Python 中逐步计算，当前交互运行可能慢于实时；以窗口显示的模拟时间为准。GUI 键盘事件未自动实测，模型、力计算、状态输出和重置已通过无窗口测试。


## 轮胎力计算优化与窗口响应

默认轮胎力每 4 个物理步更新一次，即 0.2 ms；物理积分仍为 0.05 ms。两次轮胎更新间保持上次的广义切向力，不跳过积分。轮速方向的轮轴平移速度低于 1 m/s 时自动改为每步更新，避免低速纵向滑移力的刚性造成数值问题；接触丢失时提前刷新。模型刚体、悬架、后连杆及力模型参数不变。

缓存了轮体/碰撞体/弹簧阻尼编号，复用了接触力和雅可比数组，避免每步重新建立诊断字典；用接触点雅可比直接投影力，替代重复的通用力投影调用。完整法向载荷求解仍保留，尚未用上一帧载荷替代它。

保持现有启动方式即可使用优化后的默认设置：

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --speed 10 --torque 1
```

精细对照可以选择每步更新，或折中每两步更新：

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --tire-update-steps 1
./tum_mujoco_v1/open_interactive.sh --tire-forces --tire-update-steps 2
```

`configs/tire_forces.json` 的 `update_steps` 保存默认值，启动参数只覆盖本次运行。更新间隔为 `update_steps*timestep`；改变物理步长时要重新验证。

窗口每次刷新前按测得的每步耗时分配约 10 ms 的物理计算预算，避免一帧等待上千步。不能跟上实时速度时舍弃多余的墙钟追赶量，模拟仍逐步积分，以慢速运行；`Sim rate (x)` 显示从重置开始的平均模拟速度，1.0 表示实时、0.5 表示半速。这改善输入和刷新响应，不意味着计算机一定能实时运行。图形窗口帧率受渲染、系统调度影响，尚未自动测量。

`check_tire_performance.py` 使用 `benchmarks/tire_forces_reference.py` 中保存的优化前轮胎模块作对照，计算 2 s、10 m/s、1 N·m 短脉冲，不含图形渲染及初始静载平衡时间。本次测得原模块 7.76 s、缓存优化且每步更新 6.76 s、每两步更新 4.38 s、每四步更新 3.08 s（约 2.52 倍提速）。这些耗时是一次测试，随设备和系统负载变化。

每四步更新相对原模块：末端横向位移差约 0.000000286 m、偏航差约 0.00000267°，最大侧倾差约 0.00000653°；静止/低速测试也无数值警告。只是这组短时间对照，不能推及所有工况或任意更长的更新间隔。结果在 `results/tire_performance.json`。切向力诊断在保持区间沿用最近更新值，其滑移耗散数值对应更新时刻，不是每个保持步的瞬时功率。


## 转向观察：俯视、方向箭头与轨迹

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --speed 10 --torque 1 --view top
```

V 在俯视/斜视之间切换；镜头跟随车体位置，但相机朝向固定于世界坐标，不随偏航旋转。黄色箭头表示前轮朝向，青色表示车架朝向，橙色线表示车架位置在地面的投影轨迹。方向箭头位于车体上方，显示实际朝向，不放大转向角。轨迹每 0.05 s 采样、最多保留 300 点（约最近 15 s），重置时清空，以限制渲染开销。轨迹只绘制、不自动导出。

HUD 新增 `Wheel/body heading (deg)`（前轮和车架在水平面的朝向差）和 `Yaw (deg)`（车体世界偏航）。转向轴有倾角，因此水平朝向差不等于 `Steer (deg)`。`visual_guides.py` 只添加渲染图元，不参与碰撞或动力学。

检查确认车把和上前叉属于 `fork_upper`，下前叉属于它的子体，前轮属于下前叉的子体，全部随 `steer` 转动。运动学检查中转向轴 ±10° 对应前轮与车架水平朝向差约 ±9.15°（见 `visual_guides_validation.json`）；车轮自转不改变方向箭头。俯视渲染与轨迹重置、无窗口运行已检查，GUI 的 V 按键事件未自动实测。


## 持续转向与握把运动检查

`inspect_steering_motion.py` 复现 10 m/s 初速、0.5 s 后持续施加 1 N·m、直到相同侧倾停止条件。结果在 `results/steering_inspection/`。本次约 8.10 s 达到侧倾 45.05°，转向轴角度 -5.69°，最大绝对转向角 5.69°；不是转向关节锁死，也不是没有力矩输入。车把胶囊几何在车架坐标中的轴向确实变化，握把端点相对零转向位置位移约 23.7 mm。

`grip_comparison.png` 左为零转向、右为最终实际转向角。为了单独检查相对车架的车把旋转，图中把车架平移和旋转归一化；这张图片是运动学对照，不是重新模拟的动态状态。原动态状态保存在 `final_state.npz`，完整采样含侧倾、转向速度、接触和外加广义力矩。

观察入口新增 C 切换握把近景，V 仍切换俯视/斜视；红/绿小球标记握把真实端点，只是绘制标记，不改变质量、接触或动力学。停止后也可 V/C 观察。此次检查看到的是小幅转向伴随逐渐失稳，不等于稳定转弯验证；当前轮胎简化和缺少外倾力/主动平衡仍限制真实稳定性判断。


## 无控制器直线扰动实验

从项目根目录运行标准测试（不打开窗口，生成 CSV 与 summary）：

```bash
./tum_mujoco_v1/open_disturbance.sh
```

默认初速 10 m/s，观察 10 s，转向执行器输入始终为零，转向关节自由、保留被动阻尼。骑手固定，无自动平衡、速度保持或路径控制。先静载平衡，再给车体和车轮赋初速。轮胎、前后悬架和后连杆与当前版本相同。

五个实验分别为无扰动、正/负侧倾力矩、正/负侧向力。扰动从 1 s 开始，持续 0.2 s，以半余弦平滑升降，随后完全撤去。侧倾力矩峰值 ±5 N·m，沿车体纵向轴施加，脉冲角冲量大小 0.5 N·m·s；侧向力峰值 ±20 N，沿世界 Y 方向施加于主车架质心，脉冲冲量大小 2 N·s。它们是诊断输入，不是实测路面扰动。

输入通过 `xfrc_applied` 施加，与轮胎模块拥有的 `qfrc_applied` 分开，避免被轮胎模块清零。只在扰动区间施力，不在结束后扶车或强制回正。达到 45° 侧倾或车架高度低于 0.2 m 时终止，说明到达保护停止阈值，不模拟摔车碰撞。

例如单独测试及修改初速、扰动幅值：

```bash
./tum_mujoco_v1/open_disturbance.sh --case roll_positive --speed 10 --roll-torque 5 --duration 10
./tum_mujoco_v1/open_disturbance.sh --case lateral_positive --lateral-force 20
./tum_mujoco_v1/open_disturbance.sh --case screening --speed 5 --duration 8 --output tum_mujoco_v1/results/passive_speed5
```

单次默认输出会覆盖同名结果，保留对照请用 `--output` 指定其他目录。`screening` 只运行零输入和正侧倾力矩两组。CSV 记录侧倾、车体纵向轴角速度（不是一般姿态下的 Euler roll 导数）、转向角/速度、偏航、轨迹、速度、扰动和轮胎力。只有初速，不施加持续驱动力。

本次测试结果：5 m/s 时，正侧倾脉冲后约 7.28 s 触发 45°停止；10 m/s 时侧倾幅值在扰动后从约 0.189°缓慢增到 0.253°（10 s），没有恢复到无扰动基线，横向位移约 -1.227 m；20 m/s 时从约 0.082°增到 0.168°（8 s）。10 m/s 的 ±20 N 侧向扰动后末端侧倾分别约 +0.096°和 -0.093°，同样缓慢增长。10/20 m/s 无扰动时近似直立；5 m/s 无人为扰动的基线也会放大初始微小偏差，到 8 s 约 -2.45°。

因此这些测试未证实当前模型可被动恢复平衡；短时间不倒车不代表渐近稳定，更不等于沿原直线恢复。观察结论只限当前模型及测试速度/输入，不是对真实 TUM 或 TC Max 的稳定性结论。缺少外倾推力、回正力矩、轮胎松弛，椭球接触及固定骑手等近似仍限制物理准确性。

完整记录：`results/passive_disturbance/`；速度对照：`results/passive_speed5/`、`results/passive_speed20/`。半步长对照保留相同轮胎更新时间 0.2 ms，即 `--timestep-scale .5 --tire-update-steps 8`，结果在 `results/passive_refined/` 和 `results/passive_speed5_refined/`。10 m/s 末端侧倾差约 0.0012°、横向位移差约 7 mm。数值收敛检查支持该模型的测试趋势，不代替实车验证。

`check_disturbance_results.py` 检查输入撤除、状态有限性、数值警告、正负输入相对基线的对称性和半步长对照。`plot_disturbance.py` 可用装有 Matplotlib 的 Python 重新绘图，当前已输出 PNG/PDF。分类文字仅描述观察窗口内幅值增减，不是特征值稳定性分析。

低速半步长测试也在约 7.28 s 达到停止阈值，趋势一致、无数值警告。停止条件按 0.02 s 采样检查，不能把两个记录停止时间的微小差值当作同等精度的物理验证。


## 等效轮胎变形：外倾推力、气动回正力矩、侧偏松弛

当前 `--tire-forces` 默认开启这三项等效效应。轮胎仍是刚体，法向接触仍是平滑椭球，没有柔性网格、增加胎体自由度，也未加入 TUM 的竖向轮胎弹簧/阻尼。使用少量公式和前后轮各一个侧偏松弛状态，保留优化后的 0.2 ms 轮胎更新周期。

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --speed 10 --torque 1 --view top
./tum_mujoco_v1/open_disturbance.sh
```

`--basic-tires` 在交互、滑行和扰动入口中关闭新增效应，恢复此前基本轮胎力模型；原对照记录已保留在 `results/passive_before_deformation/`，不会用新结果覆盖该历史记录。XML 单独运行仍不包含这些 Python 力模型。

实现 `tire_effects.py` 核对了原 TUM `Motorcycle.mbsx` 的 `Kyal_f/r`、`Fy_Tyre_f/r_C`、`Mz_Tyre_f/r_C`、`s_relax_f/r` 和 `Slipangle_f/r_pt1`：

- 外倾角由轮轴与地面法向夹角计算：`gamma=asin(axle.dot(normal))`。当前坐标中正 gamma 表示轮体顶部向轮胎负侧向倾斜，外倾推力符号相应为负。侧偏刚度改用源文件的 gamma 依赖形式，包含 pKy4/pKy5。
- 独立的非线性外倾推力采用源参数 pKy6/pKy7、Cga/Ega、pDy 系数，并保留源文件 0.8 的外倾刚度缩放。原小侧偏线性力继续保留，因此这是加性等效模型，**不是完整 TUM 的耦合 Magic Formula**。
- 气动拖曳距采用源 qBz/qDz/qEz/Ct 形式，对侧偏侧向力生成 `Mz=-trail*Fy_slip`；加入源参数的外倾残余力矩。Mz 绕地面法向施加，使用旋转雅可比映射。接地点侧向力已经生成机械拖曳距作用，不额外添加机械拖曳力矩，也不重复添加源 Mx_Fy/Mx_Fz 的几何力臂项。组合滑移的全部源回正公式未完整迁移。
- 前轮松弛长度 `sigma=K_alpha*(8.633e-6+3.725e-8*|vx|+8.398e-10*vx^2)`；后轮 `sigma=K_alpha*(9.694e-6-1.333e-8*|vx|+1.898e-9*vx^2)`。状态按 `d alpha_relaxed/dt=|vx|/sigma*(alpha-alpha_relaxed)` 更新，用常值输入的精确指数解。实际更新间隔跟随每轮胎刷新时刻，不把 0.2 ms 错当成一个物理步。接触丢失和 R 重置时清空状态。

低速数值处理包括 sigma 下限 0.02 m、速度正则化 0.5 m/s、外倾推力及气动力矩的低速淡出，以及低速下把松弛侧偏与瞬时侧偏混合。这些是本次实现的数值/建模选择，非 TUM 或 TC Max 实测参数。倒车时使用滚动速度绝对值建立松弛，并扩展气动拖曳方向符号；倒车性能未标定。Fx/Fy 总量仍受摩擦圆限制，气动力矩也按同一力饱和比例缩放。

滑移瞬时功率不再要求逐时刻非正：松弛状态代表胎面储能延迟，外倾推力和残余力矩也会耦合运动。本版没有完整弹性储能函数，不能宣称严格的能量被动性；此前纯侧滑耗散测试通过 `--basic-tires` 单独保留。

HUD 新增前轮 `Front Mz (Nm)`。扰动 CSV 额外记录外倾角、外倾推力、回正力矩、松弛侧偏与松弛长度，完整力日志也在滑行运行器中。所有这些力均是被动力模型，不是平衡反馈控制；转向执行器输入在扰动实验里始终为零。

### 新的被动扰动对照

沿用此前 1 s 开始、持续 0.2 s、峰值 5 N·m 的半余弦侧倾力矩，随后完全撤去：

| 初速 | 新等效模型中的观察 |
|---|---|
| 5 m/s | 振荡仍增长，约 5.74 s 触发 45°侧倾停止；未通过被动恢复 |
| 10 m/s | 最大侧倾约 0.165°，随后衰减，10 s 时接近零；前后轮转向相关响应也衰减 |
| 20 m/s | 最大侧倾约 0.079°，8 s 时约 0.00185°，仍在衰减 |

10 m/s 的反向侧倾输入和 ±20 N 侧向力输入也衰减回近似直立。正侧倾脉冲后 10 s 横向偏移约 -0.186 m，因此侧倾恢复不等于返回原线路，不包含路径控制。以上输入强度和时长很小，不能推及大扰动、所有车速、真实 TUM 或 TC Max 自稳定范围。

数据分别在 `results/deformation_speed5/`、`deformation_speed10/`、`deformation_speed20/`；此前基本模型结果仍保留。对比曲线 PNG/PDF 在 `results/deformation_comparison/`。半步长（同时保持 0.2 ms 力更新时间）对照在 `deformation_refined/` 和 `deformation_speed5_refined/`。10 m/s 峰值侧倾差约 0.000048°、末端横向位移差约 0.00087 m；5 m/s 两种步长都在约 5.74 s 达到侧倾停止，停止时间采样分辨率为 0.02 s，不把微小时间差当作高精度物理验证。

`check_tire_effects.py` 检查力矩/外倾力方向、零输入、低速淡出、精确松弛更新、重置和无接触无力；`check_deformation_results.py` 检查新被动实验的控制器零输入、扰动撤除、正反对照与步长趋势。测试均无数值警告；模型缺少完整源组合滑移、竖向轮胎变形和弹性胎体，仍需物理标定。

默认 `results/passive_disturbance/` 已更新为新的 10 m/s 五组结果。要复现此前基本模型，请添加 `--basic-tires`；其默认输出改为 `results/passive_disturbance_basic/`，避免覆盖新版本记录。前述没有外倾/回正/松弛的结果属于历史对照。

新增效应的本机单次短计算对照：模拟 0.5 s，基本轮胎约 0.805 s，新等效轮胎约 0.869 s；开销略有增加，数字会受系统负载和运动状态影响。仍不保证实时运行。


## 2026-10-08：原TUM非线性轮胎公式与倒地碰撞

当前 `configs/tire_forces.json` 的 `constitutive_model: tum_source` 使用 `source_tire.py`：按原 Motorcycle.mbsx 迁移 Fx/Fy/Mz 的纯滑移、结合滑移、外倾及残余回正力矩公式，保留侧偏松弛。原前轮Fy的外倾刚度乘0.8，后轮为1.0；原Mz先以零外倾计算基础Fy，再以实际外倾计算力矩参数。此前“原Mz应直接乘完整外倾侧向力”的判断不准确，历史对照只是敏感性试验，不是源公式修正。600组状态与直接解析原XML公式对照，误差约8.6e-14。

这不是完整MBSim复制：竖向力仍用MuJoCo原生接触，轮胎仍为椭球；低速正则化、反向扩展、摩擦圆mu=1及松弛长度下限为适配选择。轮胎接触点力已产生几何力矩，不能再重复添加原MBSim在轮心施力时使用的Mx_Fz/Mx_Fy/M_Fx几何力矩。新增Mz为独立内禀轮胎力矩。

`crash_contact.py` 为已有车架、座椅、车把、前叉、摇臂和固定骑手外形生成透明碰撞代理。仅与地面接触，没有车辆内部自碰撞；质量和惯量不变。地面摩擦0.6和接触软度为未校准近似，不能预测真实碰撞伤害或零件损坏。固定骑手会随车一起倒地。

轮胎模式交互窗口和扰动测试默认继续模拟倒地，不再在45度冻结。非轮胎参考窗口仍保留旧停止方式。`run_straight.py`仍用于旧的倾角阈值筛选；查看完整倒地使用以下命令。

```bash
./tum_mujoco_v1/open_interactive.sh --tire-forces --speed 10 --torque 0 --roll-torque 1500 --pulse-start 1 --pulse-duration 0.2
```

该窗口第1秒施加翻滚脉冲，R重置后重新施加；A/D转向力度由`--torque`决定，此命令设为0。超过45度后关闭手动转向输入，物理继续运行，HUD显示车体地面接触数。未自动验证实际桌面按键操作。

```bash
./tum_mujoco_v1/open_disturbance.sh --case roll_positive --roll-torque 1500 --duration 6 --output tum_mujoco_v1/results/source_tire_crash/roll_1500
```

批量测试默认结果目录现为`results/source_tire_crash`，旧结果保留。CSV新增车体接触数和侵入深度，summary包含首次45度越界、首次车体触地、最大侵入深度和轮胎模型版本。需要旧筛选行为可加`--stop-at-lean 45`。`--basic-tires`保留简单轮胎对照，车体碰撞仍开启。

验证：`.venv/bin/python check_source_tire.py`对照原公式；源TUM文件只读。重建入口`build_model.py --steering`会生成带倒地碰撞的轮胎模型。


## 2026-10-08：继续验证结果

最新12组源轮胎模型被动验证见`results/passive_validation_v2/report.md`及`speed_response.png`。自动检查入口`check_passive_validation.py`读取本次保存的轨迹，核对有限状态、零输入、轮胎力限幅、左右对称和时间步长/刷新间隔敏感性。5m/s失稳；10/20m/s小扰动衰减，轨迹不回归原直线。内部检查通过不等于实车或原MBSim整车验证。30度倾角下椭球与原圆环支撑点横向差前22.6mm、后30.1mm，仍是待处理的物理差异。


## 2026-10-08：1–10 m/s 无控制器恢复范围测试

已完成217个条件，包括逐整数初速、翻滚力矩/横向推力脉冲、0.2/0.5秒持续时间，以及部分双向和步长复查。本次没有修改物理参数。1–6m/s无扰动基线触地，7m/s未建立稳定恢复，8–10m/s存在被动恢复样本。接近边界时部分结果随方向/步长改变，不能把窄区间作为实车临界值。恢复指重新近乎直立，不要求回到原直线。

完整判据、范围表和限制见 [测试报告](results/recovery_map/report_1_to_10.md)，范围图见 `results/recovery_map/recovery_map_0.2s.png` 和 `recovery_map_0.5s.png`。`all_cases.csv`为1–10m/s汇总。旧高速记录保留但不纳入本报告。

复现入口：`.venv/bin/python map_recovery_range.py --phase grid --workers 3`，其他阶段为`duration`、`boundary`、`checks`；完成案例按物理文件哈希复用。运行`summarize_recovery_range.py`检查并汇总；系统Python带matplotlib时运行`plot_recovery_range.py`绘图。


## 平衡控制器接入

新增`balance_env.py`与`run_balance.py`，提供固定1毫秒控制周期的状态/转向力矩接口，默认零控制输入。内部物理子步与控制周期分开；允许显式指定物理步长。运行和接入方法见 [BALANCE_INTERFACE.md](BALANCE_INTERFACE.md)。
