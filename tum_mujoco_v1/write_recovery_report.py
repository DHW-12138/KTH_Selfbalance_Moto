"""Write the completed 1–10 m/s current-model recovery study report."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parent;P=ROOT/'results/recovery_map'
s=json.loads((P/'range_summary.json').read_text())
rows=[json.loads(f.read_text()) for f in P.glob('*/summary.json') if 1<=json.loads(f.read_text())['speed']<=10]
for v in range(1,11):
 required=[('baseline',0)]+[('roll',a) for a in [20,200,1000,1500,3000]]+[('lateral',a) for a in [100,1000,4000,8000,16000]]
 for kind,amp in required:assert any(r['speed']==v and r['kind']==kind and r['amplitude']==amp and r['width']==.2 and r.get('scale',1)==1 for r in rows)
assert not s['numerical_errors']
lookup={(r['speed_m_s'],r['kind'],r['pulse_duration_s']):r for r in s['ranges']}
def interval(v,kind,width):
 r=lookup.get((v,kind,width))
 if r is None:return '未测试'
 transitions=r['local_transition_brackets']
 if transitions:return '；'.join(f"{t['recovered']:g}–{t['ground_contact']:g}" for t in transitions)
 if r['tested_recovered_peaks']:return f"已恢复至{max(r['tested_recovered_peaks']):g}；另有未恢复测试点"
 return '未找到恢复点'
lines=['# 当前模型被动恢复范围：1–10 m/s','',f"2026-10-08。纳入{s['completed_cases']}个独立测试条件，历史大于10m/s的数据不纳入。本次未改变车辆、轮胎或碰撞物理参数。无平衡、速度或路径控制器。模型仍采用原TUM参数与固定骑手。",'', '## 判据和条件','', '- 初速逐点为1、2、3、4、5、6、7、8、9、10m/s。无扰动基线观察24s。','- 第1秒施加半余弦脉冲。翻滚力矩沿车架局部X，横向推力沿世界Y，作用于车架质心；两者单独测试。主脉冲宽度0.2s，8/9/10m/s另测0.5s。','- 恢复：无车体或骑手触地，最后2s的倾角、倾斜角速度、转向角、航向角速度绝对值均不超过0.5度或0.5度/秒。默认观察12s，未满足则延长到24s。','- 基线另外检查初始微小误差是否持续放大；7m/s基线虽仅约0.026度，但增长超过初始误差的5倍，被标为未建立稳定。','- 触地即结束该筛选案例；倒地全过程已由此前source_tire_crash测试验证。触地/越界按20ms采样，记录精度不代表物理时间精度。','- 恢复允许航向及横向位置改变，不要求回原直线，也不要求速度保持初值。实际速度随滑行和扰动变化。','', '## 无扰动基线','', '| 初速m/s | 观察结果 |','|---:|---|']
for v in range(1,11):
 r=next(x for x in rows if x['speed']==v and x['kind']=='baseline')
 label=f"约{r['first_ground_contact_s']:.2f}s触地" if r['status']=='ground_contact' else '24s内保持近乎直立' if r['status']=='baseline_upright' else '24s内微小误差放大，未建立稳定'
 lines.append(f'| {v} | {label} |')
lines += ['', '## 正向基准步长下的相邻恢复/未恢复点','', '以下是50微秒步长、正向脉冲的有限时间相邻测试点。下端满足恢复判据，上端触地或24s仍未满足判据；不是所有方向/步长都适用的临界值，也不保证未测点单调。', '', '| 初速m/s | 0.2s翻滚力矩区间Nm | 0.2s横向力区间N |','|---:|---:|---:|']
for v in [8,9,10]:lines.append(f"| {v} | {interval(v,'roll',.2)} | {interval(v,'lateral',.2)} |")
lines += ['', '| 初速m/s | 0.5s翻滚力矩区间Nm | 0.5s横向力区间N |','|---:|---:|---:|']
for v in [8,9,10]:lines.append(f"| {v} | {interval(v,'roll',.5)} | {interval(v,'lateral',.5)} |")
lines += ['', '1–6m/s基线及本次测试的扰动均未建立稳定恢复范围。7m/s小扰动在24s内未恢复，大扰动触地。这里只能报告本次观察，不能证明任何人为输入都不可能短暂扶正。8m/s部分中大扰动需要延长到24s才能满足判据。','', '半余弦冲量=峰值×持续时间÷2；Nm对应角冲量Nm·s，N对应线冲量N·s。因此同一峰值不能跨持续时间直接比较。','', '## 数值和方向复查','', '| 初速m/s | 双向细步长复查通过的代表性0.2s脉冲 |','|---:|---|','| 8 | ±200Nm翻滚力矩，±1000N横向力 |','| 9 | ±200Nm翻滚力矩，±1000N横向力 |','| 10 | ±1000Nm翻滚力矩，±9000N横向力 |','', '上述为25微秒步长双向已测通过点，同时有50微秒正向参考；不意味着它们是最大可恢复幅值。接近边界的更大输入需单独看以下复查。','']
for c in s['sensitivity_checks']:
 if not c['status_agrees']:lines.append(f"- `{c['base']}`：基准为{c['base_status']}，`{c['test']}`为{c['test_status']}，结局不一致。")
lines += ['', f"结果敏感幅值共{len(s['outcome_sensitive_amplitudes'])}组，详细条件见range_summary.json的outcome_sensitive_amplitudes。10m/s的1187.5Nm：50微秒恢复，25及12.5微秒触地；10000N横向力：正向50微秒恢复，反向50微秒触地。1100Nm的正向50/25微秒均恢复，1150Nm的25微秒触地。不能把原50微秒窄区间当成收敛后的门槛。",'', '## 内部检查与限制','', '- 全部纳入轨迹有限，无MuJoCo数值警告，转向控制输入为零，脉冲结束后外部力/力矩为零。采样轮胎力均遵守当前mu=1摩擦圆。','- 已有600组源Fx/Fy/Mz构成公式验证；本次未运行原MBSim整车对照或实车对照。',f"- {len(s['cases_above_original_5000N_normal_force_bound'])}个案例曾超出原TUM设置的5000N单轮法向力上限，{len(s['cases_with_soft_steering_limit_exceedance'])}个案例出现转向软限位越界；列表在range_summary.json。超过原上限意味着对照条件不等价，并不单独证明实际载荷不可能。",'- 椭球轮胎仍与原圆环曲率不同，竖向法向接触、碰撞摩擦与软度、转向/悬架止挡仍未标定。步长与方向导致边界变化的具体原因，本次没有完全归因。','- 这些是当前模型、固定姿态/质量、特定脉冲和12–24s判据的样本范围，不能作为真实摩托车或TC Max安全阈值。','', '## 文件与复现','', '- recovery_map_0.2s.png/pdf和recovery_map_0.5s.png/pdf：恢复图，紫色表示改变方向/步长后结局变化。','- all_cases.csv：1–10m/s汇总；每个案例目录含trajectory.csv和summary.json。','- range_summary.json：检查、条件区间和敏感案例；manifest.json记录物理模型哈希。','- map_recovery_range.py阶段grid、duration、boundary、checks；已完成案例自动复用。summarize_recovery_range.py核对并汇总；plot_recovery_range.py生成图。','- 历史大于10m/s结果和提前按大倾角筛选的旧结果已在2026-10-08目录清理中删除，当前1–10m/s案例保留。','', '建议先改善法向力/接触几何的数值收敛，再用一致的步长、双向输入和同一观察窗重扫边界。现有可靠内部代表点可用于后续控制器对照测试，但不能用敏感窄区间设定实车控制规格。']
(P/'report_1_to_10.md').write_text('\n'.join(lines)+'\n')
print('Completed recovery report written.')
