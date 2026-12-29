"""Produce a summary from complete experiment logs, without driving the solver."""
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from .data import ROOT, Track


def draw(track, runs, target):
    fig, axes = plt.subplots(2, len(runs), figsize=(12, 6.6), squeeze=False,
                             gridspec_kw={'height_ratios': [2, 1]})
    theta = np.arange(0, track.length, .005)
    coords = track.reference(theta)
    normals = np.column_stack((-np.sin(coords[:, 2]), np.cos(coords[:, 2])))
    for (top, bottom), (mode, data, stats) in zip(axes.T, runs):
        for sign in (-1, 1):
            boundary = coords[:, :2]+sign*track.limit*normals
            top.plot(*boundary.T, c='#acb7c5', lw=.9)
        top.plot(*coords[:, :2].T, c='#91a4ae', ls='--', lw=.7)
        top.plot(data['x'], data['y'], color='#007a74', lw=.65, alpha=.72)
        top.set_aspect('equal')
        top.axis('off')
        top.set_title(f"{mode.upper()}    /    {stats['laps']:.2f} laps", loc='left', fontsize=11)
        t = stats['dt']*np.arange(1, len(data)+1)
        bottom.plot(t, data['distance_m']*100, lw=.8, c='#007a74')
        bottom.axhline(track.limit*100, lw=1, c='#ca541f', ls='--')
        bottom.set(xlim=(0, t[-1]), ylim=(0, max(18, stats['max_error_m']*105)),
                   xlabel='Simulation time (s)', ylabel='Center offset (cm)')
        bottom.spines[['right', 'top']].set_visible(False)
        bottom.grid(axis='y', alpha=.18)
        bottom.set_title(f"Peak {stats['max_error_m']*100:.1f} cm    /    p99 {stats['p99_ms']:.2f} ms",
                         loc='left', fontsize=10)
    fig.subplots_adjust(top=.83, left=.07, right=.97, bottom=.1, wspace=.24, hspace=.25)
    fig.text(.07, .93, 'L4acados   /   CRS 1:24 simulation', fontsize=17, weight='bold')
    fig.text(.07, .88, f"{stats['track']}    |    40 steps x 33 ms    |    "
             f"vx bound {stats.get('vx_max', 3.2):.1f} m/s    |    dashed orange = soft limit",
             fontsize=10, color='#42566b')
    fig.savefig(target, dpi=150)
    plt.close(fig)
    print(target)


def main():
    folder = ROOT/'log/paper'
    for name, modes, suffix in [('eth', ('prior', 'offline', 'online'), ''),
                                ('12_29_3', ('offline', 'online'), '_vx1p6')]:
        runs = []
        for mode in modes:
            path = folder/f'{name}_{mode}_paper_3000{suffix}'
            if path.with_suffix('.json').exists():
                stats = json.loads(path.with_suffix('.json').read_text())
                data = np.genfromtxt(path.with_suffix('.csv'), delimiter=',', names=True)
                runs.append((mode, data, stats))
        if runs:
            draw(Track(name, .12), runs, folder/f'{name}_comparison.png')


if __name__ == '__main__':
    main()
