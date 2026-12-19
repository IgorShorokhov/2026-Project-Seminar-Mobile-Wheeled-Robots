import argparse
import glob
import json
import os

import matplotlib
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

matplotlib.use('Agg')
import matplotlib.pyplot as plt

FREQ_WINDOW = 20


def load_map(yaml_path):
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    with open(pgm_path, 'rb') as f:
        magic = f.readline().strip()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        raw = f.read()
    if magic == b'P5':
        img = np.frombuffer(raw, dtype=np.uint8).reshape((h, w))
    else:
        img = np.array([int(x) for x in raw.split()], dtype=np.uint8).reshape((h, w))
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    return img, [ox, ox + w * res, oy, oy + h * res]


def command_rate(cmd_times):
    t = np.sort(np.asarray(cmd_times, dtype=float))
    dt = np.diff(t)
    dt = dt[dt > 0.0]
    if len(dt) == 0:
        return None
    if len(dt) <= FREQ_WINDOW:
        return float(1.0 / dt.mean())
    kernel = np.ones(FREQ_WINDOW) / FREQ_WINDOW
    window_means = np.convolve(dt, kernel, mode='valid')
    return float(np.mean(1.0 / window_means))


def load_series(series_dir):
    files = sorted(
        glob.glob(os.path.join(series_dir, 'run_*.json')),
        key=lambda p: int(os.path.basename(p)[4:-5]),
    )
    runs = []
    for path in files:
        with open(path, 'r', encoding='utf-8') as f:
            runs.append(json.load(f))
    return runs


def plot_series(runs, batch_size, img, extent, out_path):
    fig, ax = plt.subplots(figsize=(9, 9), dpi=150)
    ax.imshow(img, cmap='gray', origin='upper', extent=extent)
    wps = np.array(runs[0]['waypoints'], dtype=float)
    ax.plot(wps[:, 0], wps[:, 1], linestyle='--', color='tab:orange', marker='o',
            markersize=5, linewidth=1.2, label='Цели и отрезки между ними')
    for j, (wx, wy) in enumerate(wps, start=1):
        ax.annotate(str(j), (wx, wy), textcoords='offset points', xytext=(5, 5),
                    fontsize=8, fontweight='bold', color='darkorange')
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    for i, d in enumerate(runs):
        status = 'успех' if d['success'] else 'неудача'
        ax.plot(d['gt_x'], d['gt_y'], color=colors[i % 10], linewidth=1.6,
                label=f"Запуск {i + 1}: {status}, {d['total_time']:.1f} с")
        if d['gt_x']:
            ax.plot(d['gt_x'][-1], d['gt_y'][-1], marker='x', color=colors[i % 10], markersize=8)
    ax.plot(runs[0]['gt_x'][0], runs[0]['gt_y'][0], marker='s', color='tab:green',
            markersize=8, linestyle='None', label='Старт')
    ax.set_title(f'GT-траектории, batch_size = {batch_size}')
    ax.set_xlabel('X, м')
    ax.set_ylabel('Y, м')
    ax.set_xlim(-3.5, 4.5)
    ax.set_ylim(-3.5, 3.5)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='center', fontsize=8)
    plt.tight_layout()
    plt.savefig(out_path, bbox_inches='tight')
    plt.close(fig)


def fmt(v):
    return '—' if v is None else f'{v:.1f}'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--results-dir', default='results')
    parser.add_argument('--batch-sizes', type=int, nargs='+', default=[250, 500, 1000, 2000])
    args = parser.parse_args()

    root = os.path.abspath(args.results_dir)
    pkg_dir = get_package_share_directory('practice_webots_nav2')
    img, extent = load_map(os.path.join(pkg_dir, 'maps', 'my_world.yaml'))

    rows = []
    n_wp = None
    for bs in args.batch_sizes:
        series_dir = os.path.join(root, f'batch_{bs}')
        runs = load_series(series_dir)
        if not runs:
            print(f'batch_{bs}: no runs found, skipped')
            continue
        n_wp = len(runs[0]['waypoints'])
        plot_series(runs, bs, img, extent, os.path.join(root, f'trajectories_batch_{bs}.png'))
        n = len(runs)
        all_ok = all(d['success'] for d in runs)
        rates = [command_rate(d.get('cmd_times', [])) for d in runs]
        rates = [r for r in rates if r is not None]
        row = {
            'batch_size': bs,
            'runs': n,
            'success_share': sum(d['success'] for d in runs) / n,
            'collision_share': sum(bool(d['collision_detected']) for d in runs) / n,
            'mean_total': float(np.mean([d['total_time'] for d in runs])) if all_ok else None,
            'mean_reach': [float(np.mean([d['reach_times'][j] for d in runs])) if all_ok else None
                           for j in range(n_wp)],
            'mean_rate': float(np.mean(rates)) if rates else None,
        }
        rows.append(row)

    lines = ['| batch_size | Запусков | Доля успешных | Доля со столкновением | '
             'Среднее время маршрута, с | Средняя частота команд, Гц |',
             '|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        lines.append(f"| {r['batch_size']} | {r['runs']} | {r['success_share']:.1f} | "
                     f"{r['collision_share']:.1f} | {fmt(r['mean_total'])} | {fmt(r['mean_rate'])} |")
    lines.append('')
    if rows:
        lines.append('| Точка | ' + ' | '.join(f"bs={r['batch_size']}, с" for r in rows) + ' |')
        lines.append('|---:|' + '---:|' * len(rows))
        for j in range(n_wp):
            lines.append(f'| {j + 1} | ' + ' | '.join(fmt(r['mean_reach'][j]) for r in rows) + ' |')
    table = '\n'.join(lines)
    with open(os.path.join(root, 'summary.md'), 'w', encoding='utf-8') as f:
        f.write(table + '\n')
    with open(os.path.join(root, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(rows, f, indent=2, ensure_ascii=False)
    print(table)


if __name__ == '__main__':
    main()
