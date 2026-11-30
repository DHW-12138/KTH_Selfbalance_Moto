"""Slide-sized figure for the LQI slides (larger fonts than docs/lqi_figures).

Usage: python docs/slides/make_figures.py [results/lqi_validation/<run>]
Without a run only the equation images are rebuilt.
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
BLUE, ORANGE, INK, MUTED, GRID = '#2a78d6', '#eb6834', '#0b0b0b', '#6b6a66', '#e1e0d9'


def read(path):
    with open(path) as stream:
        rows = list(csv.DictReader(stream))
    return {k: np.array([float(r[k]) for r in rows]) for k in ['time_s', 'roll_rad', 'applied_steering_torque_Nm']}


def main():
    run = Path(sys.argv[1]) / 'trajectories'
    untuned, tuned = read(run / 'lqi_untuned_v4_roll+3.csv'), read(run / 'lqi_tuned_v4_roll+3.csv')
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 15, 'axes.edgecolor': '#c3c2b7',
                         'axes.labelcolor': '#52514e', 'xtick.color': MUTED, 'ytick.color': MUTED,
                         'axes.spines.top': False, 'axes.spines.right': False})
    fig, axs = plt.subplots(2, 1, figsize=(7.4, 4.9), dpi=200, sharex=True)
    for d, color, label, width in [(untuned, ORANGE, 'Gains from paper model (untuned)', 1.6),
                                   (tuned, BLUE, 'Tuned per speed', 2.6)]:
        keep = d['time_s'] <= 6
        axs[0].plot(d['time_s'][keep], np.degrees(d['roll_rad'][keep]), color=color, lw=width, label=label)
        axs[1].plot(d['time_s'][keep], d['applied_steering_torque_Nm'][keep], color=color, lw=width * .7)
    axs[0].set_ylabel('Roll (deg)')
    axs[1].set_ylabel('Servo torque (Nm)')
    axs[1].set_xlabel('Time (s)')
    axs[1].set_ylim(-11.5, 11.5)
    axs[1].axhline(10, color=MUTED, lw=1, ls=':')
    axs[1].axhline(-10, color=MUTED, lw=1, ls=':')
    axs[1].text(6, 10.4, '±10 Nm limit', ha='right', va='bottom', fontsize=12, color=MUTED)
    for ax in axs:
        ax.grid(color=GRID, lw=.7)
        ax.set_xlim(0, 6)
    axs[0].legend(loc='upper right', fontsize=13, frameon=False)
    fig.tight_layout(pad=.4)
    fig.savefig(HERE / 'fig_untuned_vs_tuned.png', facecolor='white')
    print('wrote', HERE / 'fig_untuned_vs_tuned.png')




# LaTeX-style equation images (matplotlib mathtext, Computer Modern), rendered at
# their natural size so 1 pt of font here is 1 pt on the slide.
EQUATIONS = {
    'eq_outer': (r'$\varphi_{\mathrm{ref}}=\dfrac{\omega^{2}\,e_{y}+2\zeta\omega\,v\,\sin e_{\psi}}{g}$', 17, '#0b0b0b'),
    'eq_omega': (r'$\omega:\ 0.1\rightarrow 0.5\ \mathrm{rad/s,\ scheduled\ in}\ v$', 13, '#1f2a37'),
    'eq_state': (r'$x=\left[\varphi-\varphi_{\mathrm{ref}},\ \dot{\varphi},\ \delta,\ \int(\varphi-\varphi_{\mathrm{ref}})\,dt\right]^{T}$', 15, '#ffffff'),
    'eq_law': (r'$\dot{\delta}=K(v)\,x$', 15, '#ffffff'),
    'eq_servo': (r'$\delta_{\mathrm{cmd}}=\int\dot{\delta}\,dt,\quad \tau=k_{p}(\delta_{\mathrm{cmd}}-\delta)-k_{d}\,\dot{\delta},\ \ |\tau|\leq 10\ \mathrm{Nm}$', 13, '#1f2a37'),
    'lbl_phiref': (r'$\varphi_{\mathrm{ref}}$', 15, '#6b6a66'),
    'lbl_rate': (r'$\dot{\delta}\ \ (|\dot{\delta}|\leq 5\ \mathrm{rad/s})$', 14, '#6b6a66'),
    'lbl_tau': (r'$\tau$', 15, '#6b6a66'),
    'lbl_feedback': (r'$\mathrm{measured}\ \ \varphi,\ \dot{\varphi},\ \delta,\ v,\ y,\ \psi$', 14, '#6b6a66'),
    'sym_m': (r'$m$', 16, '#1f2a37'),
    'sym_h': (r'$h$', 16, '#1f2a37'),
    'sym_L': (r'$L$', 16, '#1f2a37'),
    'sym_b': (r'$b$', 16, '#1f2a37'),
    'sym_Ixx': (r'$I_{xx}$', 16, '#1f2a37'),
}


def equations():
    import json
    from PIL import Image
    plt.rcParams.update({'mathtext.fontset': 'cm', 'font.family': 'serif'})
    sizes = {}
    for name, (tex, size, color) in EQUATIONS.items():
        fig = plt.figure(figsize=(12, 2), dpi=300)
        fig.text(0, .5, tex, fontsize=size, color=color, va='center')
        out = HERE / f'{name}.png'
        fig.savefig(out, transparent=True, bbox_inches='tight', pad_inches=.02)
        plt.close(fig)
        if name == 'lbl_feedback':
            Image.open(out).rotate(90, expand=True).save(out)
        w, h = Image.open(out).size
        sizes[name] = [round(w / 300, 4), round(h / 300, 4)]
    (HERE / 'equations.json').write_text(json.dumps(sizes, indent=2))
    print('equations', sizes)


def offset_chart():
    """Final lateral offset after the combined disturbance, log scale (docs/lqi_results/path.json)."""
    import json
    from matplotlib.ticker import FixedLocator, NullLocator
    results = json.loads((HERE.parent / 'lqi_results/path.json').read_text())
    final = lambda name: {r['case']['speed']: abs(r['final_y_m']) for r in results
                          if r['controller'] == name and r['case']['name'] == 'combined'}
    free, hold = final('lqi_tuned'), final('lqi_path')
    speeds = sorted(hold)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 12, 'mathtext.fontset': 'dejavusans',
                         'legend.frameon': False, 'axes.edgecolor': '#c3c2b7', 'axes.labelcolor': MUTED,
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.spines.top': False,
                         'axes.spines.right': False})
    fig, ax = plt.subplots(figsize=(4.95, 2.6))
    x = np.arange(len(speeds))
    ax.bar(x - .2, [free[v] for v in speeds], .38, color='#898781', label='Balance only')
    ax.bar(x + .2, [hold[v] for v in speeds], .38, color=BLUE, label='With line hold')
    ax.set_yscale('log')
    ax.set_ylim(2e-4, 40)
    ax.yaxis.set_major_locator(FixedLocator([1e-3, 1e-2, 1e-1, 1, 10]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_yticklabels(['1 mm', '1 cm', '10 cm', '1 m', '10 m'])
    label = lambda v: f'{v * 100:.0f} cm' if v >= .1 else (f'{v * 100:.1f} cm' if v >= .01 else f'{v * 1000:.1f} mm')
    for xi, v in zip(x, speeds):
        ax.text(xi + .2, hold[v] * 1.35, label(hold[v]), rotation=90, ha='center', va='bottom', fontsize=8.5, color=BLUE)
    ax.set_xticks(x, [f'{v:g}' for v in speeds])
    ax.set_xlabel('Speed (m/s)')
    ax.legend(loc='upper right', ncol=2, fontsize=10.5)
    ax.grid(axis='y', color=GRID, lw=.8)
    ax.set_axisbelow(True)
    fig.tight_layout(pad=.3)
    fig.savefig(HERE / 'chart_offset_log.png', dpi=288, transparent=True)
    plt.close(fig)
    print('wrote', HERE / 'chart_offset_log.png')


if __name__ == '__main__':
    if len(sys.argv) > 1:
        main()
    offset_chart()
    equations()
