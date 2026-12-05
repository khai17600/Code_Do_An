"""Vẽ đường tham chiếu từ cấu hình; không chạy ROS hoặc điều khiển robot."""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/thesis-matplotlib')
from pathlib import Path
import math
import yaml
import numpy as np
from scipy.interpolate import CubicSpline
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parents[1]
config_dir = Path('/home/khai/elevator_robot/config')
config = yaml.safe_load((config_dir / 'elevator.yaml').read_text())
paths = yaml.safe_load((config_dir / 'elevator_waypoints.yaml').read_text())['elevator']['maps']
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
fig, axes = plt.subplots(1, 2, figsize=(8, 5), constrained_layout=True)
for ax, floor, map_id in zip(axes, (1, 2), ('map4', 'map5')):
    approach = config[f'floor_{floor}']['approach_pose']
    for name, color, style in [('entry', '#1467a0', '-'), ('exit', '#bb5b16', '--')]:
        raw = paths[map_id][f'{name}_waypoints']
        if name == 'entry':
            raw = [(approach['x'], approach['y'], 0, 1)] + raw
        xy = np.array(raw)[:, :2]
        dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        t = np.linspace(0, dist[-1], 50)
        x = CubicSpline(dist, xy[:, 0], bc_type='natural')(t)
        y = CubicSpline(dist, xy[:, 1], bc_type='natural')(t)
        ax.plot(x, y, style, color=color, label='Đường vào' if name == 'entry' else 'Đường ra', lw=1.8)
        ax.plot(xy[:, 0], xy[:, 1], 'o', color=color, ms=4)
    end = paths[map_id]['entry_waypoints'][-1]
    ax.annotate('Điểm chờ', (approach['x'], approach['y']), xytext=(8, 5), textcoords='offset points', fontsize=9)
    ax.annotate('Điểm đỗ', end[:2], xytext=(8, -12), textcoords='offset points', fontsize=9)
    ax.set_title(f'Tầng {floor} — {map_id}')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_aspect('equal', adjustable='datalim'); ax.grid(alpha=.25)
    ax.margins(x=.8, y=.15)
    ax.legend(loc='upper left', fontsize=9)
fig.savefig(root / 'figures/cabin-reference-paths.pdf', bbox_inches='tight')
fig.savefig(root / 'figures/cabin-reference-paths.png', dpi=150, bbox_inches='tight')
