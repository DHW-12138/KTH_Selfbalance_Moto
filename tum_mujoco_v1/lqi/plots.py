"""Static figures for the LQI design, tuning and validation (PNG + PDF).

Usage: python -m lqi.plots [--tuning DIR] [--validation DIR] [--output DIR]
Defaults pick the newest results/lqi_tuning and results/lqi_validation runs.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from lqi.controller import load_config  # noqa: E402
from lqi.design import design_table  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
# Fixed controller identities (validated categorical order, light surface).
STYLE = {'lqi_tuned': ('#2a78d6', '-', 'LQI tuned'),
         'lqi_untuned': ('#eb6834', '-', 'LQI from paper model (untuned)'),
         'lqr_existing': ('#1baf7a', '-', 'Existing 4-state LQR (torque)'),
         'zero': ('#898781', '--', 'Zero steering command')}
INK, MUTED, GRID = '#0b0b0b', '#898781', '#e1e0d9'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.edgecolor': '#c3c2b7',
                     'axes.labelcolor': '#52514e', 'xtick.color': MUTED, 'ytick.color': MUTED,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': .6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2,
                     'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb', 'legend.frameon': False})


def newest(kind):
    runs = sorted((ROOT / 'results' / kind).glob('2*'))
    return runs[-1] if runs else None


def save(fig, folder, name):
    fig.savefig(folder / f'{name}.png', dpi=160, bbox_inches='tight')
    fig.savefig(folder / f'{name}.pdf', bbox_inches='tight')
    plt.close(fig)
    print('wrote', folder / f'{name}.png')


def gains(folder):
    tuned = load_config()
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    untuned = design_table(params, tuned['control_period_s'], tuned['bryson_scales'])
    labels = ['K_phi (rad/s per rad)', 'K_phi_dot (per rad/s)', 'K_delta (per rad)', 'K_int (per rad s)']
    fig, axs = plt.subplots(2, 2, figsize=(9, 5.6), sharex=True)
    for i, ax in enumerate(axs.flat):
        for name, table in [('lqi_untuned', untuned), ('lqi_tuned', tuned)]:
            color, style, label = STYLE[name]
            ax.plot(table['breakpoints_m_s'], np.asarray(table['gains'])[:, i], style, color=color,
                    marker='o', markersize=4, label=label)
        ax.set_title(labels[i], fontsize=9, color=INK, loc='left')
    for ax in axs[1]:
        ax.set_xlabel('Speed v (m/s)')
    axs[0, 0].legend(fontsize=8)
    fig.suptitle('LQI gain look-up table K(v): paper-model design vs tuned', x=.01, ha='left', color=INK)
    fig.tight_layout()
    save(fig, folder, 'lqi_gains_vs_speed')


def tuning(folder, run, baseline=None):
    files = sorted(run.glob('v*.json'), key=lambda f: float(f.stem[1:]))
    if not files:
        return
    data = [(float(f.stem[1:]), json.loads(f.read_text())) for f in files]
    untuned = json.loads(baseline.read_text()) if baseline and baseline.exists() else None
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 4))
    cmap = plt.get_cmap('Blues')
    speeds = [v for v, _ in data]
    for v, d in data:
        shade = cmap(.35 + .6 * (v - min(speeds)) / max(1e-9, max(speeds) - min(speeds)))
        history = [d['start_cost']] + [h['best_cost'] for h in d['history']]
        left.plot(range(len(history)), history, color=shade, lw=1.5)
    scale = plt.cm.ScalarMappable(cmap=matplotlib.colors.LinearSegmentedColormap.from_list(
        'speed', [cmap(.35), cmap(.95)]), norm=plt.Normalize(min(speeds), max(speeds)))
    fig.colorbar(scale, ax=left, label='Speed (m/s)', fraction=.05)
    left.set(xlabel='CMA-ES generation', ylabel='Best scenario cost', yscale='log')
    left.set_title('Convergence per speed (generation 0 = warm start)', fontsize=9, loc='left', color=INK)
    x = np.arange(len(data))
    if untuned:
        before, label = [untuned[f'{v:g}']['cost'] for v, _ in data], 'Untuned paper design'
    else:
        before, label = [d['start_cost'] for _, d in data], 'Warm start'
    right.bar(x - .2, before, .38, color=STYLE['lqi_untuned'][0], label=label)
    right.bar(x + .2, [d['cost'] for _, d in data], .38, color=STYLE['lqi_tuned'][0], label='Tuned')
    right.set_xticks(x, [f'{v:g}' for v in speeds])
    right.set(xlabel='Speed (m/s)', ylabel='Training cost (lower is better)', yscale='log')
    right.set_title('Training cost before / after', fontsize=9, loc='left', color=INK)
    right.legend(fontsize=8)
    fig.tight_layout()
    save(fig, folder, 'lqi_tuning')


def read_rows(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    return {k: np.array([float(r[k]) if r[k] not in ('', 'False', 'True') else float(r[k] == 'True')
                         for r in rows]) for k in rows[0]}


def timeseries(folder, run):
    trajectories = run / 'trajectories'
    if not trajectories.exists():
        return
    for case in ['roll+3', 'pulse+40']:
        speeds = sorted({float(p.name.split('_v')[1].split('_')[0]) for p in trajectories.glob(f'*_{case}.csv')})
        if not speeds:
            continue
        fig, axs = plt.subplots(3, len(speeds), figsize=(3.2 * len(speeds), 6.4), sharex=True, squeeze=False)
        for column, speed in enumerate(speeds):
            for name, (color, style, label) in STYLE.items():
                path = trajectories / f'{name}_v{speed:g}_{case}.csv'
                if not path.exists():
                    continue
                d = read_rows(path)
                for row, (key, scale) in enumerate([('roll_rad', 180 / math.pi), ('steer_rad', 180 / math.pi),
                                                     ('applied_steering_torque_Nm', 1.)]):
                    axs[row, column].plot(d['time_s'], d[key] * scale, style, color=color, lw=1.4, label=label)
            axs[0, column].set_title(f'{speed:g} m/s', fontsize=9, color=INK)
            axs[0, column].set_ylim(-35, 35)
            axs[2, column].set_xlabel('Time (s)')
        for row, label in enumerate(['Roll (deg)', 'Steer (deg)', 'Steer torque (Nm)']):
            axs[row, 0].set_ylabel(label)
        handles, labels = axs[0, 0].get_legend_handles_labels()
        fig.legend(handles, labels, loc='lower center', ncol=4, fontsize=8, bbox_to_anchor=(.5, -.02))
        title = '3 deg initial roll' if case == 'roll+3' else '40 Nm, 0.2 s roll-torque pulse at 1 s'
        fig.suptitle(f'Held-out response: {title} (fall stops at 30 deg)', x=.01, ha='left', color=INK)
        fig.tight_layout(rect=(0, .04, 1, 1))
        save(fig, folder, f'lqi_timeseries_{case.replace("+", "p")}')


def tracking(folder, run):
    paths = sorted((run / 'trajectories').glob('lqi_tuned_v*_ref+3.csv'),
                   key=lambda p: float(p.name.split('_v')[1].split('_')[0]))
    if not paths:
        return
    fig, axs = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    cmap = plt.get_cmap('Blues')
    for i, path in enumerate(paths):
        d = read_rows(path)
        speed = path.name.split('_v')[1].split('_')[0]
        shade = cmap(.4 + .55 * i / max(1, len(paths) - 1))
        axs[0].plot(d['time_s'], np.degrees(d['roll_rad']), color=shade, lw=1.5, label=f'{speed} m/s')
        axs[1].plot(d['time_s'], np.degrees(d['steer_rad']), color=shade, lw=1.5)
    axs[0].plot(d['time_s'], np.degrees(d['lqi_phi_ref_rad']), '--', color=INK, lw=1, label='phi_ref')
    axs[0].set_ylabel('Roll (deg)')
    axs[1].set(ylabel='Steer (deg)', xlabel='Time (s)')
    axs[0].legend(fontsize=8, ncol=5)
    fig.suptitle('Tuned LQI roll-reference tracking: 3 deg step at 1 s', x=.01, ha='left', color=INK)
    fig.tight_layout()
    save(fig, folder, 'lqi_tracking')


def matrix(folder, run):
    path = run / 'cases.json'
    if not path.exists():
        return
    results = [r for r in json.loads(path.read_text()) if r['controller'] == 'lqi_tuned']
    speeds = sorted({r['case']['speed'] for r in results})
    cases = ['roll+3', 'roll-3', 'pulse+40', 'pulse-40', 'ref+3', 'ref-3']
    grid = np.full((len(cases), len(speeds)), np.nan)
    failed = []
    for r in results:
        i, j = cases.index(r['case']['name']), speeds.index(r['case']['speed'])
        if r['recovered']:
            grid[i, j] = r['settling_s']
        else:
            failed.append((i, j, r['status']))
    fig, ax = plt.subplots(figsize=(9, 3.4))
    image = ax.imshow(grid, cmap='Blues', aspect='auto', vmin=0, vmax=np.nanmax(grid) if np.isfinite(grid).any() else 1)
    for i, j, status in failed:
        ax.text(j, i, 'FALL' if status == 'fall' else 'NO\nSETTLE', ha='center', va='center',
                fontsize=7, color='#d03b3b', fontweight='bold')
    for i in range(len(cases)):
        for j in range(len(speeds)):
            if np.isfinite(grid[i, j]):
                ax.text(j, i, f'{grid[i, j]:.1f}', ha='center', va='center', fontsize=7,
                        color='#ffffff' if grid[i, j] > .55 * np.nanmax(grid) else INK)
    ax.set_xticks(range(len(speeds)), [f'{v:g}' for v in speeds])
    ax.set_yticks(range(len(cases)), cases)
    ax.grid(False)
    ax.set_xlabel('Speed (m/s)')
    fig.colorbar(image, ax=ax, label='Settling time (s)', fraction=.03)
    fig.suptitle('Tuned LQI on held-out mirrored cases (8 s): settling time after excitation',
                 x=.01, ha='left', color=INK)
    fig.tight_layout()
    save(fig, folder, 'lqi_validation_matrix')


def envelope_plot(folder, run):
    path = run / 'envelope.json'
    if not path.exists():
        return
    results = json.loads(path.read_text())
    fig, ax = plt.subplots(figsize=(8, 4))
    for name, (color, style, label) in STYLE.items():
        rows = sorted([r for r in results if r['controller'] == name], key=lambda r: r['speed'])
        if rows:
            ax.plot([r['speed'] for r in rows], [r['max_recovered_Nm'] for r in rows], style, color=color,
                    marker='o', markersize=5, label=label)
            censored = [r for r in rows if r['censored']]
            if censored:
                ax.scatter([r['speed'] for r in censored], [r['max_recovered_Nm'] for r in censored],
                           marker='^', s=60, color=color, zorder=5)
    ax.set(xlabel='Speed (m/s)', ylabel='Largest recovered pulse peak (Nm)')
    ax.legend(fontsize=8)
    fig.suptitle('Recovery envelope: 0.2 s half-cosine roll-torque pulse, 6 s run, bisection (triangle = >= 400 Nm)',
                 x=.01, ha='left', color=INK, fontsize=10)
    fig.tight_layout()
    save(fig, folder, 'lqi_envelope')


def path_plots(folder, run):
    """Straight-line hold: lateral offset and heading after the combined disturbance."""
    trajectories = run / 'trajectories'
    files = sorted(trajectories.glob('lqi_path_v*_combined.csv'),
                   key=lambda p: float(p.name.split('_v')[1].split('_')[0]))
    if files:
        fig, axs = plt.subplots(len(files), 3, figsize=(11, 2.3 * len(files)), squeeze=False)
        for row, path in enumerate(files):
            speed = path.name.split('_v')[1].split('_')[0]
            hold = read_rows(path)
            free_path = trajectories / f'lqi_tuned_v{speed}_combined.csv'
            free = read_rows(free_path) if free_path.exists() else None
            for column, (key, scale, label) in enumerate([('y_m', 1., 'Lateral offset y (m)'),
                                                          ('yaw_rad', 180 / math.pi, 'Heading (deg)'),
                                                          ('roll_rad', 180 / math.pi, 'Roll (deg)')]):
                ax = axs[row, column]
                if free is not None:
                    ax.plot(free['time_s'], free[key] * scale, color=MUTED, lw=1.2, label='balance only')
                ax.plot(hold['time_s'], hold[key] * scale, color=STYLE['lqi_tuned'][0], lw=1.6,
                        label='LQI + straight-line hold')
                if key == 'roll_rad':
                    ax.plot(hold['time_s'], hold['lqi_phi_ref_rad'] * scale, '--', color=STYLE['lqi_untuned'][0],
                            lw=1.1, label='phi_ref')
                ax.set_title(f'{speed} m/s - {label}', fontsize=8, loc='left', color=INK)
            axs[row, 0].legend(fontsize=7)
        for ax in axs[-1]:
            ax.set_xlabel('Time (s)')
        fig.suptitle('Straight-line hold after a 40 Nm roll pulse + 200 N side push at 2 s', x=.01, ha='left', color=INK)
        fig.tight_layout()
        save(fig, folder, 'lqi_straight_line')
    summary = run / 'path.json'
    if summary.exists():
        results = [r for r in json.loads(summary.read_text()) if r['controller'] == 'lqi_path']
        speeds = sorted({r['case']['speed'] for r in results})
        cases = ['roll3', 'pulse+40', 'pulse-40', 'push+200', 'push-200', 'combined']
        fig, axs = plt.subplots(1, 2, figsize=(11, 3.4))
        for ax, key, label in [(axs[0], 'max_abs_y_m', 'Largest lateral offset (m)'),
                               (axs[1], 'final_y_m', 'Final lateral offset |y| (m)')]:
            grid = np.full((len(cases), len(speeds)), np.nan)
            for r in results:
                grid[cases.index(r['case']['name']), speeds.index(r['case']['speed'])] = (
                    abs(r[key]) if r['status'] != 'fall' else np.nan)
            image = ax.imshow(grid, cmap='Blues', aspect='auto', vmin=0)
            for i in range(len(cases)):
                for j in range(len(speeds)):
                    text = 'FALL' if np.isnan(grid[i, j]) else f'{grid[i, j]:.2f}'
                    ax.text(j, i, text, ha='center', va='center', fontsize=6.5,
                            color='#d03b3b' if text == 'FALL' else
                            ('#ffffff' if grid[i, j] > .55 * np.nanmax(grid) else INK))
            ax.set_xticks(range(len(speeds)), [f'{v:g}' for v in speeds], fontsize=7)
            ax.set_yticks(range(len(cases)), cases, fontsize=7)
            ax.grid(False)
            ax.set_xlabel('Speed (m/s)')
            ax.set_title(label, fontsize=9, loc='left', color=INK)
            fig.colorbar(image, ax=ax, fraction=.03)
        fig.suptitle('Straight-line hold on all disturbance cases (30 s at <=2 m/s, 20 s at <=3 m/s, else 15 s)',
                     x=.01, ha='left', color=INK)
        fig.tight_layout()
        save(fig, folder, 'lqi_straight_line_matrix')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tuning', type=Path, default=newest('lqi_tuning'))
    parser.add_argument('--validation', type=Path, default=newest('lqi_validation'))
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/lqi_figures')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    gains(args.output)
    if args.tuning:
        tuning(args.output, args.tuning, args.validation / 'training_baseline.json' if args.validation else None)
    if args.validation:
        timeseries(args.output, args.validation)
        tracking(args.output, args.validation)
        matrix(args.output, args.validation)
        envelope_plot(args.output, args.validation)
        path_plots(args.output, args.validation)


if __name__ == '__main__':
    main()
