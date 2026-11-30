"""Scientific figures from corrected 10-second PID/reference test data."""
import csv,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/controller_feasibility'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
COLORS={'zero':'#71717A','pid':'#1976D2'}
LABELS={'zero':'无控制器','pid':'侧倾 PID'}


def load(name):
    with (OUT/f'{name}.csv').open() as f:
        rows=list(csv.DictReader(f))
    values={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    assert all(np.isfinite(v).all() for v in values.values())
    return values


def mark(ax):
    ax.axvspan(.5,.7,color='#F0AB3D',alpha=.19,zorder=0)
    ax.axhline(0,color='#D4D4D8',lw=.7,zorder=0)
    ax.grid(alpha=.2)


def draw(ax,data,key,factor=1):
    for name,d in data.items():ax.plot(d['time_s'],d[key]*factor,color=COLORS[name],label=LABELS[name],lw=1.7)
    mark(ax)


def save(fig,name):
    fig.savefig(OUT/f'{name}.png',dpi=170,bbox_inches='tight',facecolor='white')
    fig.savefig(OUT/f'{name}.pdf',bbox_inches='tight',facecolor='white')
    plt.close(fig)


def main():
    data={name:load(name) for name in ['zero','pid']}
    summary=json.loads((OUT/'check.json').read_text())
    deg=180/math.pi
    fig,axs=plt.subplots(2,2,figsize=(12,7),sharex=True)
    items=[('roll_rad',deg,'侧倾角（°）'),('roll_rate_rad_s',deg,'侧倾角速度（°/s）'),
           ('steer_rad',deg,'实际转向角（°）'),('applied_steering_torque_Nm',1,'转向控制力矩（N·m）')]
    for ax,(key,scale,label) in zip(axs.flat,items):
        draw(ax,data,key,scale);ax.set_ylabel(label);ax.set_xlim(0,10)
    axs[0,0].legend(frameon=False,loc='upper right')
    for name in ['zero','pid']:
        d=data[name];index=int(np.argmax(abs(d['roll_rad'])))
        axs[0,0].scatter(d['time_s'][index],d['roll_rad'][index]*deg,color=COLORS[name],s=20)
    peaks={r['case']:r['max_roll_deg'] for r in summary['trials']}
    axs[0,0].text(.98,.05,f"峰值 |侧倾|：无控制 {peaks['zero']:.3f}° / PID {peaks['pid']:.3f}°",
                  transform=axs[0,0].transAxes,ha='right',fontsize=9)
    for ax in axs[-1]:ax.set_xlabel('仿真时间（s）')
    fig.suptitle('8 m/s · 10秒对照：侧倾与转向控制响应',fontsize=15,y=.99)
    fig.text(.5,.01,'黄色区域：0.5–0.7秒，20 N·m峰值半余弦翻滚扰动；PID输出为转向力矩。物理步长50 µs，控制周期1 ms。',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.04,1,.96));save(fig,'control_response_10s')

    fig,axs=plt.subplots(3,1,figsize=(10,8),sharex=True)
    for ax,(key,scale,label) in zip(axs,[('roll_rad',deg,'侧倾角（°）'),
                                    ('applied_steering_torque_Nm',1,'转向控制力矩（N·m）'),
                                    ('roll_disturbance_Nm',1,'外部翻滚力矩（N·m）')]):
        if key=='roll_disturbance_Nm':
            d=data['zero'];ax.plot(d['time_s'],d[key],color='#C07800',lw=2,label='两工况相同扰动')
        else:draw(ax,data,key,scale)
        mark(ax);ax.set_ylabel(label);ax.set_xlim(0,2);ax.legend(frameon=False,loc='upper right')
    axs[-1].set_xlabel('仿真时间（s）')
    fig.suptitle('前2秒放大：扰动输入与PID反馈',fontsize=15,y=.99)
    fig.text(.5,.01,'外部翻滚扰动与转向控制力矩作用于不同轴；二者数值不能直接比较。PID初始参数P=40、I=2、D=8。',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.04,1,.96));save(fig,'control_response_zoom')

    fig,axs=plt.subplots(1,2,figsize=(12,4.5))
    draw(axs[0],data,'y_m');axs[0].set(xlabel='仿真时间（s）',ylabel='车架横向位置 y（m）',title='恢复直立不等于回到原直线',xlim=(0,10))
    draw(axs[1],data,'forward_speed_m_s');axs[1].set(xlabel='仿真时间（s）',ylabel='车架前向速度（m/s）',title='未安装速度控制器',xlim=(0,10))
    # A zero reference is unnecessary for the nearly constant forward speed.
    axs[1].set_ylim(7.99,8.005)
    axs[0].legend(frameon=False)
    fig.suptitle('运动状态：横向偏移与车速',fontsize=15,y=1.02)
    fig.tight_layout();save(fig,'motion_state_10s')
    print('Generated 3 PNG figures and matching PDF exports in',OUT)


if __name__=='__main__':main()
