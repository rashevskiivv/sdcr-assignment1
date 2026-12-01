#!/usr/bin/env python3
"""Plots a result folder of run_test.py into PNG files in the same folder.

Usage: ros2 run sdcr_assignment1 plot_test.py results/<test>_<date-time> [more folders...]
  positions.png   measured position of every arm joint (rad), events as vertical lines
  velocities.png  measured velocity of every arm joint (rad/s)
  tracking.png    JTC desired vs measured and the error, per joint (only if controller_state.csv has data)
"""
# Python notes: csv.DictReader yields one dict per row, keyed by the header names;
# matplotlib.pyplot (plt) draws figures; plt.subplots(rows, cols) returns a figure and a grid of axes.
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')   # draw to files, no window needed
import matplotlib.pyplot as plt  # noqa: E402  (import after choosing the backend)

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
       'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


def read_csv(path):
    """-> dict {column name: list of values}; text columns stay text, the others become floats."""
    if not os.path.exists(path):
        return {}
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    columns = {}
    for key in rows[0]:
        values = [r[key] for r in rows]
        try:
            columns[key] = [float(v) for v in values]
        except ValueError:
            columns[key] = values
    return columns


def mark_events(ax, events):
    for t, text in zip(events.get('t', []), events.get('event', [])):
        ax.axvline(t, color='grey', linewidth=0.6, linestyle='--')


def plot_series(folder, joints, events, prefix, unit, filename):
    fig, axes = plt.subplots(len(ARM), 1, figsize=(10, 12), sharex=True)
    for ax, name in zip(axes, ARM):
        ax.plot(joints['t'], joints[f'{prefix}_{name}'], linewidth=1.0)
        ax.set_ylabel(f'{name}\n[{unit}]', fontsize=8)
        ax.grid(True, linewidth=0.3)
        mark_events(ax, events)
    axes[-1].set_xlabel('time [s]')
    fig.suptitle(f'{os.path.basename(folder)}: measured {"position" if prefix == "pos" else "velocity"}'
                 ' (dashed lines = script events, see events.csv)')
    fig.tight_layout()
    fig.savefig(os.path.join(folder, filename), dpi=120)
    plt.close(fig)


def plot_tracking(folder, state, events):
    fig, axes = plt.subplots(len(ARM), 2, figsize=(14, 12), sharex=True)
    for k, name in enumerate(ARM):
        ref, fb = state[f'ref_{name}'], state[f'fb_{name}']
        axes[k][0].plot(state['t'], ref, label='desired', linewidth=1.0)
        axes[k][0].plot(state['t'], fb, label='measured', linewidth=1.0, linestyle='--')
        axes[k][0].set_ylabel(f'{name}\n[rad]', fontsize=8)
        axes[k][1].plot(state['t'], [r - m for r, m in zip(ref, fb)], linewidth=1.0, color='tab:red')
        axes[k][1].set_ylabel('error [rad]', fontsize=8)
        for ax in axes[k]:
            ax.grid(True, linewidth=0.3)
            mark_events(ax, events)
    axes[0][0].legend(fontsize=8)
    axes[-1][0].set_xlabel('time [s]')
    axes[-1][1].set_xlabel('time [s]')
    fig.suptitle(f'{os.path.basename(folder)}: JTC desired vs measured (left), error desired - measured (right)')
    fig.tight_layout()
    fig.savefig(os.path.join(folder, 'tracking.png'), dpi=120)
    plt.close(fig)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for folder in sys.argv[1:]:
        joints = read_csv(os.path.join(folder, 'joint_states.csv'))
        state = read_csv(os.path.join(folder, 'controller_state.csv'))
        events = read_csv(os.path.join(folder, 'events.csv'))
        if not joints:
            print(f'{folder}: no joint_states.csv data')
            continue
        plot_series(folder, joints, events, 'pos', 'rad', 'positions.png')
        plot_series(folder, joints, events, 'vel', 'rad/s', 'velocities.png')
        if state:
            plot_tracking(folder, state, events)
        print(f'{folder}: plots written')


if __name__ == '__main__':
    main()
