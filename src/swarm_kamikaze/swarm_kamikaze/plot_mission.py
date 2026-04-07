#!/usr/bin/env python3
"""
Mission Post-Analysis & Trajectory Plotter
==========================================
Run AFTER a mission to generate publication-quality plots from the CSV log.

Usage:
    python3 plot_mission.py [path/to/mission_YYYYMMDD_HHMMSS.csv]
    # or auto-detects latest log:
    python3 plot_mission.py

Outputs:
    • 3D trajectory plot
    • Speed vs time per drone
    • Distance to target vs time
    • Saved PNGs alongside the CSV
"""

import os
import sys
import glob
import csv
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use('Agg')          # works even without a display
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D   # noqa: F401

# ─── Colour palette ───────────────────────────────────────────────────────────
COLOURS = {
    'drone0': '#e74c3c',   # red    – leader
    'drone1': '#3498db',   # blue   – left wing
    'drone2': '#2ecc71',   # green  – right wing
    'drone3': '#f39c12',   # orange – tail
}

MARKERS = {'drone0': 'o', 'drone1': 's', 'drone2': '^', 'drone3': 'D'}


# ─── Helpers ─────────────────────────────────────────────────────────────────

def load_csv(path: str):
    data = defaultdict(lambda: defaultdict(list))
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            n = row['drone']
            data[n]['t'].append(float(row['t_s']))
            data[n]['x'].append(float(row['x']))
            data[n]['y'].append(float(row['y']))
            data[n]['z'].append(float(row['z']))
            data[n]['spd'].append(float(row['speed_mps']))
            data[n]['dist'].append(float(row['dist_to_target_m']))
    # Convert to numpy
    for n in data:
        for k in data[n]:
            data[n][k] = np.array(data[n][k])
    return data


def find_latest_log() -> str:
    log_dir = os.path.expanduser('~/drone_swarm_logs')
    files   = sorted(glob.glob(os.path.join(log_dir, 'mission_*.csv')))
    if not files:
        raise FileNotFoundError(f"No log files found in {log_dir}")
    return files[-1]


# ─── Plots ────────────────────────────────────────────────────────────────────

def plot_3d_trajectory(data, out_dir):
    fig = plt.figure(figsize=(12, 9))
    ax  = fig.add_subplot(111, projection='3d')

    for name, d in data.items():
        c = COLOURS.get(name, 'grey')
        ax.plot(d['x'], d['y'], d['z'],
                color=c, lw=1.6, label=name, alpha=0.85)
        # Start marker
        ax.scatter(d['x'][0], d['y'][0], d['z'][0],
                   color=c, s=60, marker='o', zorder=5)
        # End marker (impact)
        ax.scatter(d['x'][-1], d['y'][-1], d['z'][-1],
                   color=c, s=140, marker='X', zorder=6)

    # Target position (approx last point)
    if data:
        sample = next(iter(data.values()))
        tgt_x  = sample['x'][-1] + sample['dist'][-1]   # rough
        ax.scatter([80], [0], [0.5],
                   color='red', s=300, marker='*', label='Target (SUV)', zorder=7)

    ax.set_xlabel('X [m]', fontsize=10)
    ax.set_ylabel('Y [m]', fontsize=10)
    ax.set_zlabel('Z [m]', fontsize=10)
    ax.set_title('Drone Swarm — 3D Trajectory', fontsize=14, fontweight='bold')
    ax.legend(loc='upper left', fontsize=9)

    plt.tight_layout()
    path = os.path.join(out_dir, 'trajectory_3d.png')
    plt.savefig(path, dpi=150)
    plt.close()
    print(f"  ✅  {path}")


def plot_speed(data, out_dir):
    fig, ax = plt.subplots(figsize=(11, 5))
    for name, d in data.items():
        c = COLOURS.get(name, 'grey')
        ax.plot(d['t'], d['spd'], color=c, lw=1.5, label=name)

    ax.set_xlabel('Mission Time [s]', fontsize=11)
    ax.set_ylabel('Speed [m/s]',       fontsize=11)
    ax.set_title('Drone Speed vs Time',fontsize=13, fontweight='bold')
    ax.axhline(14, color='grey', ls='--', lw=0.8, label='cruise_speed=14')
    ax.axhline(30, color='black', ls=':', lw=0.8, label='terminal_speed=30')
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    path = os.path.join(out_dir, 'speed_vs_time.png')
    plt.savefig(path, dpi=150)
    plt.close()
    print(f"  ✅  {path}")


def plot_distance(data, out_dir):
    fig, ax = plt.subplots(figsize=(11, 5))
    for name, d in data.items():
        c = COLOURS.get(name, 'grey')
        ax.plot(d['t'], d['dist'], color=c, lw=1.5, label=name)

    ax.set_xlabel('Mission Time [s]', fontsize=11)
    ax.set_ylabel('Distance to Target [m]', fontsize=11)
    ax.set_title('Distance to Target vs Time', fontsize=13, fontweight='bold')
    ax.axhline(20, color='orange', ls='--', lw=0.8, label='TERMINAL threshold (20 m)')
    ax.axhline(2,  color='red',    ls=':',  lw=0.8, label='IMPACT threshold (2 m)')
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    path = os.path.join(out_dir, 'dist_vs_time.png')
    plt.savefig(path, dpi=150)
    plt.close()
    print(f"  ✅  {path}")


def print_statistics(data):
    print("\n╔══════════════  MISSION STATISTICS  ══════════════╗")
    for name, d in data.items():
        peak_spd  = float(np.max(d['spd']))
        avg_spd   = float(np.mean(d['spd']))
        total_t   = float(d['t'][-1] - d['t'][0]) if len(d['t']) > 1 else 0
        dist_cov  = float(np.trapz(d['spd'], d['t']))
        final_d   = float(d['dist'][-1])
        print(f"  {name:<7}  peak={peak_spd:5.1f} m/s  avg={avg_spd:5.1f} m/s  "
              f"dist_cov={dist_cov:.0f} m  final_dist={final_d:.1f} m  time={total_t:.1f}s")
    print("╚═══════════════════════════════════════════════════╝\n")


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    if len(sys.argv) > 1:
        csv_path = sys.argv[1]
    else:
        csv_path = find_latest_log()

    print(f"\n📂 Loading log: {csv_path}")
    data    = load_csv(csv_path)
    out_dir = os.path.dirname(csv_path)

    print("📊 Generating plots …")
    plot_3d_trajectory(data, out_dir)
    plot_speed(data, out_dir)
    plot_distance(data, out_dir)
    print_statistics(data)
    print(f"All plots saved to: {out_dir}\n")


if __name__ == '__main__':
    main()
