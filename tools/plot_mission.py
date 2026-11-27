#!/usr/bin/env python3
"""Trajectoire vue du dessus sur fond clair, à partir de mission_log.csv."""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, FancyArrow, Polygon
from matplotlib.collections import LineCollection
import numpy as np

RIDGE_Y = (-2.375, -1.425, -0.475, 0.475, 1.425, 2.375)
FOOT_HALF = 0.145
TOP_HALF = 0.125
RIDGE_X0, RIDGE_X1 = -3.20, 3.20
FENCE = dict(x0=-8.0, x1=6.5, y0=-4.8, y1=4.8)
DOCK = dict(x=-7.0, y=0.0, sx=1.6, sy=3.6, cy=-0.2)  # slab centre relative

PASS_COLOR = {
    'A': '#1f4e79',
    'B': '#2e7d32',
    'C': '#c77800',
    'D': '#6a1b9a',
    'E': '#b71c1c',
    '': '#546e7a',
}
PHASE_DASH = {
    'undock': '#1565c0',
    'alley': None,  # use pass color
    'to_headland': '#455a64',
    'spin': '#455a64',
    'shift': '#455a64',
    'spin2': '#455a64',
    'return': '#1565c0',
    'dock_spin': '#1565c0',
    'dock_align': '#1565c0',
    'done': '#1565c0',
}


def load(path):
    rows = []
    with open(path, newline='', encoding='utf-8') as handle:
        for row in csv.DictReader(handle):
            rows.append({
                't': float(row['t']),
                'phase': row['phase'],
                'pass': row['pass'],
                'x': float(row['gt_x']),
                'y': float(row['gt_y']),
                'yaw': float(row['gt_yaw']),
            })
    return rows


def load_weeds(world_path):
    import re
    text = open(world_path, encoding='utf-8').read()
    weeds = []
    for m in re.finditer(
        r'Weed\w+\s*\{\s*translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)[^}]*name\s+"([^"]+)"',
        text,
    ):
        name = m.group(4)
        # La benne s'appelle weed_disposal_bin et matchait Weed\w+ — ce n'est pas une adventice.
        if not name.startswith('weed_') or 'disposal' in name:
            continue
        weeds.append((name, float(m.group(1)), float(m.group(2))))
    plants = []
    for m in re.finditer(
        r'CornPlant\s*\{\s*translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)',
        text,
    ):
        plants.append((float(m.group(1)), float(m.group(2))))
    return weeds, plants


def picked_names(results_path):
    names = set()
    if not results_path or not os.path.isfile(results_path):
        return names
    import json
    with open(results_path, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            if rec.get('landed_in_bin'):
                names.add(rec.get('name'))
    return names


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/workspace/agribot/sim/captures_mission'
    csv_path = os.path.join(out, 'mission_log.csv')
    world = sys.argv[2] if len(sys.argv) > 2 else '/workspace/agribot/sim/agribot-corn-sim/worlds/agribot_parcelle.wbt'
    results = os.path.join(out, 'results.jsonl')
    rows = load(csv_path)
    weeds, plants = load_weeds(world)
    done = picked_names(results)

    fig, ax = plt.subplots(figsize=(11.5, 8.2), facecolor='#f7f4ee')
    ax.set_facecolor('#f7f4ee')

    # Fence
    ax.add_patch(Rectangle(
        (FENCE['x0'], FENCE['y0']),
        FENCE['x1'] - FENCE['x0'],
        FENCE['y1'] - FENCE['y0'],
        fill=False, edgecolor='#6d4c41', linewidth=1.4, zorder=2,
    ))
    # Soil inside fence
    ax.add_patch(Rectangle(
        (FENCE['x0'], FENCE['y0']),
        FENCE['x1'] - FENCE['x0'],
        FENCE['y1'] - FENCE['y0'],
        facecolor='#efe6d6', edgecolor='none', zorder=0,
    ))

    # Ridges
    for y in RIDGE_Y:
        ax.add_patch(Rectangle(
            (RIDGE_X0, y - FOOT_HALF), RIDGE_X1 - RIDGE_X0, 2 * FOOT_HALF,
            facecolor='#d7bfa3', edgecolor='#b08968', linewidth=0.4, zorder=1,
        ))
        ax.add_patch(Rectangle(
            (RIDGE_X0, y - TOP_HALF), RIDGE_X1 - RIDGE_X0, 2 * TOP_HALF,
            facecolor='#c8a882', edgecolor='none', zorder=1,
        ))

    # Alleys as dashed centre lines
    for y, lab in ((0.0, 'y=0'), (0.95, '+0.95'), (1.90, '+1.90'), (-0.95, '−0.95'), (-1.90, '−1.90')):
        ax.plot([RIDGE_X0, RIDGE_X1], [y, y], color='#90a4ae', ls='--', lw=0.7, zorder=2)
        ax.text(RIDGE_X1 + 0.15, y, lab, color='#546e7a', fontsize=7, va='center')

    # Dock slab (local centre (0,-0.2), size 1.6 x 3.6) at (-7,0)
    ax.add_patch(Rectangle(
        (DOCK['x'] - 0.80, DOCK['y'] + DOCK['cy'] - 1.80),
        1.6, 3.6,
        facecolor='#fff8e1', edgecolor='#f9a825', linewidth=1.2, zorder=2, label='Dalle dock',
    ))
    ax.plot(DOCK['x'], DOCK['y'], marker='P', color='#f9a825', markersize=9, zorder=5)

    # Plants and weeds
    if plants:
        px, py = zip(*plants)
        ax.scatter(px, py, s=8, c='#2e7d32', marker='o', linewidths=0, zorder=3, label='Maïs')
    if weeds:
        for name, x, y in weeds:
            if name in done:
                ax.scatter([x], [y], s=28, c='#c62828', marker='x', linewidths=1.1, zorder=4)
            else:
                ax.scatter([x], [y], s=18, c='#ef6c00', marker='o', linewidths=0.4, edgecolors='#e65100', zorder=4)

    # Trajectory
    if rows:
        xs = [r['x'] for r in rows]
        ys = [r['y'] for r in rows]
        colors = []
        for r in rows:
            if r['phase'] == 'alley' and r['pass'] in PASS_COLOR:
                colors.append(PASS_COLOR[r['pass']])
            else:
                colors.append(PHASE_DASH.get(r['phase'], '#546e7a'))
        pts = np.array([xs, ys]).T.reshape(-1, 1, 2)
        segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(segs, colors=colors[:-1] if len(colors) > 1 else colors, linewidths=1.6, zorder=6)
        ax.add_collection(lc)
        # start / end
        ax.scatter(xs[0], ys[0], s=40, c='#0d47a1', marker='o', zorder=7, label='Départ')
        ax.scatter(xs[-1], ys[-1], s=40, c='#b71c1c', marker='s', zorder=7, label='Arrivée')
        yaw = rows[-1]['yaw']
        ax.annotate(
            '',
            xy=(xs[-1] + 0.45 * math.cos(yaw), ys[-1] + 0.45 * math.sin(yaw)),
            xytext=(xs[-1], ys[-1]),
            arrowprops=dict(arrowstyle='->', color='#b71c1c', lw=1.4),
            zorder=8,
        )

    # Legend entries for passes
    for pid, col in PASS_COLOR.items():
        if pid:
            ax.plot([], [], color=col, lw=2.0, label='Passage ' + pid)
    ax.scatter([], [], s=28, c='#c62828', marker='x', label='Adventice enlevée')
    ax.scatter([], [], s=18, c='#ef6c00', marker='o', label='Adventice restante')
    ax.plot([], [], color='#455a64', lw=2.0, label='Fourrière / transits')

    ax.set_aspect('equal')
    ax.set_xlim(FENCE['x0'] - 0.4, FENCE['x1'] + 1.1)
    ax.set_ylim(FENCE['y0'] - 0.4, FENCE['y1'] + 0.4)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Mission parcelle — trajectoire (vue du dessus)')
    ax.grid(True, color='#e0d6c8', linewidth=0.6)
    ax.legend(loc='upper right', fontsize=7, frameon=True, fancybox=False, framealpha=0.92)
    fig.tight_layout()
    dest = os.path.join(out, 'trajectoire.png')
    fig.savefig(dest, dpi=140, facecolor=fig.get_facecolor())
    print('wrote', dest)


if __name__ == '__main__':
    main()
