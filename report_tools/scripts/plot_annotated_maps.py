"""Render report figures from original occupancy maps and robot configuration."""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/thesis-matplotlib')
from pathlib import Path
import math
import yaml
import numpy as np
from PIL import Image
from scipy.interpolate import CubicSpline
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib.lines import Line2D

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'figures'
MAP_DIR = Path('/home/khai/Map_turtlebot')
CONFIG_DIR = Path('/home/khai/elevator_robot/config')
config = yaml.safe_load((CONFIG_DIR/'elevator.yaml').read_text())
paths = yaml.safe_load((CONFIG_DIR/'elevator_waypoints.yaml').read_text())['elevator']['maps']
BLUE, ORANGE, PURPLE, GREEN = '#176bb0', '#bf5418', '#70419a', '#147b65'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'savefig.facecolor': 'white'})
data = []
for floor, name in ((1, 'map4'), (2, 'map5')):
    meta = yaml.safe_load((MAP_DIR/(name+'.yaml')).read_text())
    arr = np.asarray(Image.open(MAP_DIR/meta['image']))
    h, w = arr.shape
    ox, oy, rotation = meta['origin']
    if rotation != 0:
        raise ValueError('Map origin rotation requires explicit transformation')
    resolution = meta['resolution']
    cfg = config[f'floor_{floor}']
    a = (cfg['approach_pose']['x'], cfg['approach_pose']['y'])
    b = tuple(paths[name]['entry_waypoints'][-1][:2])
    data.append(dict(floor=floor, name=name, arr=arr, extent=(ox, ox+w*resolution, oy, oy+h*resolution), a=a, b=b, path=paths[name]))
    W, H = w+285, h+122
    fig = plt.figure(figsize=(W/100, H/100), dpi=220)
    ax = fig.add_axes([58/W, 65/H, w/W, h/H])
    extent = data[-1]['extent']
    ax.imshow(arr, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
              origin='upper', extent=extent)
    ax.set_xlabel('x (m)', labelpad=3)
    ax.set_ylabel('y (m)', labelpad=3)
    ax.set_xticks(np.arange(math.ceil(extent[0]/2)*2, extent[1], 2))
    ax.set_yticks(np.arange(math.ceil(extent[2]/5)*5, extent[3], 5))
    ax.tick_params(labelsize=9, length=3)
    points = [('Điểm đỗ\ntrong thang', b, PURPLE, 'D'), ('Điểm chờ', a, BLUE, 's')]
    for room, pose in cfg['rooms'].items():
        points.append(('Đích phòng '+str(room), (pose['x'], pose['y']), GREEN, 'o'))
    target_y = [42, 145, 88, 225] if floor == 1 else [100, 160, 330, 410]
    for (text, xy, color, marker), ty in zip(points, target_y):
        ax.scatter(*xy, s=38, marker=marker, facecolor=color, edgecolor='white', linewidth=.7, zorder=5)
        ax.annotate(text, xy=xy, xytext=(extent[1]+20*resolution, extent[3]-(ty+.5)*resolution), textcoords='data', ha='left', va='center',
                    fontsize=10, color=color, fontweight='bold',
                    bbox=dict(boxstyle='round,pad=.35', fc='white', ec=color, lw=.8),
                    arrowprops=dict(arrowstyle='-', color=color, lw=.8), annotation_clip=False, zorder=6)
    fig.text(58/W, (H-20)/H, f'TẦNG {floor} — {name}', fontsize=14, fontweight='bold', va='center')
    fig.text(58/W, (H-40)/H, 'Bản đồ gốc và các điểm mục tiêu', fontsize=9, color='#555', va='center')
    fig.text(58/W, 10/H, 'Điểm đánh dấu theo tọa độ cấu hình robot.', fontsize=8, color='#666')
    fig.savefig(OUT/(name+'-annotated.png'), dpi=220)
    Image.open(OUT/(name+'-annotated.png')).convert('RGB').save(OUT/(name+'-annotated.pdf'), resolution=220)
    plt.close(fig)

def interpolate(raw):
    xy = np.asarray(raw)[:, :2]
    distances = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    sample = np.linspace(0, distances[-1], 50)
    return np.c_[CubicSpline(distances, xy[:, 0], bc_type='natural')(sample),
                 CubicSpline(distances, xy[:, 1], bc_type='natural')(sample)]

fig, axes = plt.subplots(1, 2, figsize=(12, 8))
fig.subplots_adjust(left=.08, right=.96, top=.83, bottom=.2, wspace=.25)
fig.suptitle('CHI TIẾT ĐƯỜNG VÀO / RA THANG', y=.955, fontsize=19, fontweight='bold')
fig.text(.5, .9, 'Đường tham chiếu từ waypoint và nội suy trong cấu hình robot', ha='center', fontsize=12, color='#555')
for ax, d in zip(axes, data):
    ax.imshow(d['arr'], origin='upper', extent=d['extent'], cmap='gray', vmin=0, vmax=255, interpolation='nearest')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    a, b = d['a'], d['b']
    entry = interpolate([(*a, 0, 1)]+d['path']['entry_waypoints'])
    exit_path = interpolate(d['path']['exit_waypoints'])
    ax.plot(entry[:, 0], entry[:, 1], color=BLUE, lw=3.7, zorder=5)
    ax.plot(exit_path[:, 0], exit_path[:, 1], color=ORANGE, lw=2.2, ls=(0, (5, 4)), zorder=6)
    for curve, color, index in ((entry, BLUE, 13), (exit_path, ORANGE, 11)):
        ax.annotate('', curve[index+4], xytext=curve[index-1],
                    arrowprops=dict(arrowstyle='-|>', color=color, lw=2.6, mutation_scale=19), zorder=9)
    for index, (x, y, *_) in enumerate(d['path']['entry_waypoints']):
        ax.scatter(x, y, s=32, c='white', edgecolors=BLUE, zorder=8)
        if index < 3:
            text = ax.text(x+.12, y-.04, str(index+1), color=BLUE, fontsize=10, zorder=11)
            text.set_path_effects([pe.withStroke(linewidth=3, foreground='white')])
    for xy, label, color, marker, offset in ((a, 'Điểm chờ', BLUE, 's', (-38, -32)),
                                           (b, 'Điểm đỗ\ntrong thang', PURPLE, 'D', (30, 10))):
        ax.scatter(*xy, c=color, s=120, marker=marker, edgecolors='white', linewidths=1.3, zorder=10)
        ax.annotate(label, xy, xytext=offset, textcoords='offset points', fontsize=11,
                    color=color, fontweight='bold', bbox=dict(boxstyle='round,pad=.38', fc='white', ec=color, lw=1, alpha=.96),
                    arrowprops=dict(arrowstyle='-', color=color, lw=1.1), zorder=12)
    _, _, qz, qw = d['path']['entry_waypoints'][-1]
    yaw = 2*math.atan2(qz, qw)
    ax.annotate('', (b[0]+.26*math.cos(yaw), b[1]+.26*math.sin(yaw)), xytext=b,
                arrowprops=dict(arrowstyle='-|>', color=PURPLE, lw=1.8), zorder=11)
    ax.set_xlim(min(entry[:, 0].min(), exit_path[:, 0].min())-.85, max(entry[:, 0].max(), exit_path[:, 0].max())+1.05)
    ax.set_ylim(min(a[1], b[1])-.5, max(a[1], b[1])+.5)
    ax.set_title(f'Tầng {d["floor"]} · {d["name"]}', fontsize=16, fontweight='bold', pad=12)
    ax.tick_params(labelsize=9)
handles = [Line2D([], [], color=BLUE, lw=3, label='Vào thang'),
           Line2D([], [], color=ORANGE, ls='--', lw=2.2, label='Ra thang'),
           Line2D([], [], color='none', marker='o', markerfacecolor='white', markeredgecolor=BLUE, label='Waypoint cấu hình'),
           Line2D([], [], color=PURPLE, marker='v', lw=1.5, label='Hướng đỗ robot')]
fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .085), ncol=4, frameon=False)
fig.text(.5, .043, 'Hai chiều bám cùng đường hình học nên có đoạn chồng nhau. Đây chưa phải quỹ đạo đo thực tế.', ha='center', fontsize=10, color='#555')
fig.savefig(OUT/'elevator-paths-on-map.png', dpi=170)
Image.open(OUT/'elevator-paths-on-map.png').convert('RGB').save(OUT/'elevator-paths-on-map.pdf', resolution=170)
plt.close(fig)
print('Rendered two original-map views and cabin detail in figures/.')
