import argparse
import json
import os

import matplotlib
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

matplotlib.use('Agg')
import matplotlib.pyplot as plt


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
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, extent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--results-dir', default='results')
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--out', default=None)
    args = parser.parse_args()

    results_dir = os.path.abspath(args.results_dir)
    out_path = args.out or os.path.join(results_dir, 'trajectories.png')

    pkg_dir = get_package_share_directory('practice_webots_nav2')
    img, extent = load_map(os.path.join(pkg_dir, 'maps', 'my_world.yaml'))

    runs_data = []
    for i in range(1, args.runs + 1):
        path = os.path.join(results_dir, f'run_{i}.json')
        with open(path, 'r', encoding='utf-8') as f:
            runs_data.append(json.load(f))

    fig, axes = plt.subplots(2, 3, figsize=(16, 10), dpi=150)
    axes_flat = axes.flatten()

    for idx, data in enumerate(runs_data):
        ax = axes_flat[idx]
        ax.imshow(img, cmap='gray', origin='upper', extent=extent)

        wps = np.array(data['waypoints'], dtype=float)
        ax.plot(
            wps[:, 0],
            wps[:, 1],
            linestyle='--',
            color='tab:orange',
            marker='o',
            markersize=6,
            linewidth=1.5,
            label='Целевой маршрут',
        )
        for j, (wx, wy) in enumerate(wps, start=1):
            ax.annotate(
                str(j),
                (wx, wy),
                textcoords='offset points',
                xytext=(6, 6),
                fontsize=9,
                fontweight='bold',
                color='darkorange',
            )

        ax.plot(
            data['gt_x'],
            data['gt_y'],
            color='tab:blue',
            linewidth=2.0,
            label='Истинная траектория',
        )
        ax.plot(
            data['gt_x'][0],
            data['gt_y'][0],
            marker='s',
            color='tab:green',
            markersize=7,
            linestyle='None',
            label='Старт',
        )

        status_text = 'OK' if data['success'] else 'FAIL'
        ax.set_title(f"Запуск {idx + 1} ({status_text}, {data['total_time']:.1f} с)")
        ax.set_xlabel('X, м')
        ax.set_ylabel('Y, м')
        ax.set_xlim(-6.0, 6.0)
        ax.set_ylim(-6.0, 6.0)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.25)
        ax.legend(loc='upper right', fontsize=8)

    for idx in range(len(runs_data), len(axes_flat)):
        axes_flat[idx].axis('off')

    summary_ax = axes_flat[-1]
    n_wp = len(runs_data[0]['waypoints'])
    mean_wp_times = []
    for j in range(n_wp):
        vals = [d['reach_times'][j] for d in runs_data if d['reach_times'][j] is not None]
        mean_wp_times.append(sum(vals) / len(vals) if vals else None)

    lines = ['Сводка по 5 запускам:', '']
    for i, d in enumerate(runs_data, start=1):
        lines.append(
            f"Запуск {i}: {'успех' if d['success'] else 'неудача'}, "
            f"время={d['total_time']:.2f} с, столкн.={'да' if d['collision_detected'] else 'нет'}"
        )
    lines.append('')
    lines.append('Среднее время достижения точек:')
    for j, mt in enumerate(mean_wp_times, start=1):
        lines.append(f"Точка {j}: {mt:.2f} с" if mt is not None else f"Точка {j}: -")

    summary_ax.text(
        0.05,
        0.95,
        '\n'.join(lines),
        va='top',
        ha='left',
        fontsize=11,
        family='monospace',
        transform=summary_ax.transAxes,
    )

    plt.tight_layout()
    plt.savefig(out_path, bbox_inches='tight')
    plt.close(fig)
    print(f'Saved plot to {out_path}')

    print('\n| Запуск | Статус | Столкновения | Время, с |')
    print('|---|---|---|---:|')
    for i, d in enumerate(runs_data, start=1):
        st = 'Успех' if d['success'] else 'Неудача'
        col = 'Да' if d['collision_detected'] else 'Нет'
        print(f"| {i} | {st} | {col} | {d['total_time']:.2f} |")

    print('\n| Точка | Координаты (x, y) | Среднее время достижения, с |')
    print('|---|---|---:|')
    for j, (wp, mt) in enumerate(zip(runs_data[0]['waypoints'], mean_wp_times), start=1):
        mt_str = f'{mt:.2f}' if mt is not None else '—'
        print(f'| {j} | ({wp[0]:.2f}, {wp[1]:.2f}) | {mt_str} |')


if __name__ == '__main__':
    main()
