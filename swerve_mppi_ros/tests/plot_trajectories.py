# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Render recorded observations, never simulated or reconstructed trajectories."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
from matplotlib.cm import ScalarMappable
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize
from matplotlib.lines import Line2D
import matplotlib.pyplot as plt
from tracking_quality import TRACKING_LIMITS
from trajectory_scenarios import TITLES
from trajectory_speed import observed_speeds

matplotlib.use('Agg')


def plot_round(directory, output=None, case_names=None):
    directory = Path(directory)
    manifest = json.loads((directory / 'round.json').read_text())
    names = manifest['cases'] if case_names is None else case_names
    columns = 4
    rows = math.ceil(len(names) / columns)
    plt.rcParams.update(
        {
            'font.family': 'DejaVu Sans',
            'font.size': 10,
            'axes.spines.top': False,
            'axes.spines.right': False,
        }
    )
    height = rows * 4.6 + 2.8
    fig, axes = plt.subplots(rows, columns, figsize=(19.2, height), squeeze=False)
    summaries = []
    speed_norm = Normalize(0, 1.1)
    for ax, name in zip(axes.flat, names):
        case = directory / name
        metadata_path = case / 'result.json'
        if not metadata_path.exists():
            ax.set_title(TITLES.get(name, name), loc='left', weight='bold')
            ax.text(
                0.5,
                0.5,
                'FAILED / no recording',
                ha='center',
                transform=ax.transAxes,
                color='#c03221',
            )
            summaries.append({'scenario': name, 'status': 'failed', 'reason': 'no recording'})
            continue
        data = json.loads(metadata_path.read_text())
        with (case / 'trajectory.csv').open() as file:
            samples = list(csv.DictReader(file))
        points = data['reference']
        rx, ry = [p[0] for p in points], [p[1] for p in points]
        ax.plot(rx, ry, '--', color='#2563b9', linewidth=2, zorder=2)
        if samples:
            tx = [float(p['truth_x_m']) for p in samples]
            ty = [float(p['truth_y_m']) for p in samples]
            ox = [float(p['odom_x_m']) for p in samples]
            oy = [float(p['odom_y_m']) for p in samples]
            ax.plot(ox, oy, ':', color='#64748b', linewidth=1.3, alpha=0.8, zorder=3)
            speeds, mean_speed, travelled, duration = observed_speeds(samples)
            segments = [[(tx[i], ty[i]), (tx[i + 1], ty[i + 1])] for i in range(len(tx) - 1)]
            lines = LineCollection(
                segments, cmap='plasma', norm=speed_norm, linewidths=2.5, zorder=4
            )
            lines.set_array([(a + b) / 2 for a, b in zip(speeds, speeds[1:])])
            ax.add_collection(lines)
            ax.update_datalim(list(zip(tx, ty)))
            ax.autoscale_view()
            data.update(
                mean_truth_speed_m_s=mean_speed,
                observed_distance_m=travelled,
                observed_duration_s=duration,
            )
            # Arrows show measured body yaw, not travel direction (crab/reverse differ).
            for i in sorted({0, len(samples) // 3, 2 * len(samples) // 3, len(samples) - 1}):
                angle = float(samples[i]['truth_yaw_rad'])
                ax.arrow(
                    tx[i],
                    ty[i],
                    0.12 * math.cos(angle),
                    0.12 * math.sin(angle),
                    width=0.004,
                    head_width=0.035,
                    length_includes_head=True,
                    color='#de6b24',
                    alpha=0.65,
                    zorder=5,
                )
            ax.scatter(tx[-1], ty[-1], s=24, color='#de6b24', zorder=6)
        ax.scatter([0], [0], marker='o', s=34, color='#111827', zorder=7)
        ax.arrow(
            0,
            0,
            0.2,
            0,
            head_width=0.045,
            width=0.006,
            color='#111827',
            length_includes_head=True,
            zorder=7,
        )
        ax.scatter(rx[-1], ry[-1], marker='*', s=110, color='#2563b9', zorder=6)
        ga = points[-1][2]
        ax.arrow(
            rx[-1],
            ry[-1],
            0.18 * math.cos(ga),
            0.18 * math.sin(ga),
            width=0.004,
            head_width=0.035,
            color='#2563b9',
            zorder=3,
        )
        # Keep tiny in-place motions readable and do not distort lateral movement.
        xlim, ylim = ax.get_xlim(), ax.get_ylim()
        span = max(0.7, xlim[1] - xlim[0], ylim[1] - ylim[0]) * 1.15
        mx, my = sum(xlim) / 2, sum(ylim) / 2
        ax.set(
            xlim=(mx - span / 2, mx + span / 2),
            ylim=(my - span / 2, my + span / 2),
            xlabel='Initial-body x [m]',
            ylabel='Initial-body y [m]',
        )
        ax.set_aspect('equal', adjustable='box')
        ax.grid(alpha=0.18)
        passed = (
            data['goal_success']
            and data.get('nav2_goal_success', True)
            and all(data.get(k, float('inf')) <= bound for k, bound in TRACKING_LIMITS.items())
        )
        data['tracking_passed'] = bool(passed)
        number = manifest['cases'].index(name) + 1
        ax.set_title(
            f'{number:02d}. {TITLES.get(name, name)}', loc='left', weight='bold', fontsize=10
        )
        ax.text(
            0.98,
            0.98,
            'TRACK OK' if passed else 'FAIL',
            transform=ax.transAxes,
            ha='right',
            va='top',
            color='#15803d' if passed else '#c03221',
            weight='bold',
            bbox={'facecolor': 'white', 'alpha': 0.9, 'edgecolor': 'none'},
        )
        if samples:
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
            caption = (
                f'Avg speed {mean_speed:.2f} m/s (incl. stops)\n'
                f'L {length:.1f} m | peak {data["path_peak_m"] * 100:.1f} cm\n'
                f'RMS {data["path_rms_m"] * 100:.1f} cm | '
                f'final {data["final_position_error_m"] * 100:.1f} cm\n'
                f'yaw {math.degrees(data["final_yaw_error_rad"]):.1f} deg | '
                f'wall {data["wall_duration_s"]:.1f} s | {len(samples)} observations'
            )
            ax.text(
                0.02,
                0.02,
                caption,
                transform=ax.transAxes,
                fontsize=8,
                bbox={'facecolor': 'white', 'alpha': 0.85, 'edgecolor': 'none'},
                zorder=9,
            )
        summaries.append({k: v for k, v in data.items() if k != 'reference'})
    for ax in list(axes.flat)[len(names):]:
        ax.set_visible(False)
    passed = sum(item.get('tracking_passed', False) for item in summaries)
    fig.suptitle(
        f'MPPI / Gazebo physical trajectories — Round {manifest["round"]:02d}\n'
        f'Path: {manifest.get("path_frame", "odom")} / control: odom | '
        f'Speed limit {manifest.get("max_speed_m_s") or 0.8:g} m/s | Seed {manifest["seed"]}  |  '
        f'{passed}/{len(names)} tracking checks passed  |  '
        f'ROS 2 Jazzy + Gazebo Harmonic  |  commit {manifest["commit"][:8]}',
        fontsize=17,
        weight='bold',
        y=1 - 0.08 / height,
    )
    handles = [
        Line2D([0], [0], color='#2563b9', linestyle='--', label='Reference path / goal ★'),
        Line2D([0], [0], color='#b63679', label='Gazebo truth: colour = observed speed'),
        Line2D([0], [0], color='#64748b', linestyle=':', label='Wheel odometry'),
        Line2D([0], [0], color='#111827', marker='o', label='Start / initial body +x'),
    ]
    fig.legend(
        handles=handles,
        loc='upper center',
        bbox_to_anchor=(0.5, 1 - 0.62 / height),
        ncol=4,
        frameon=False,
        fontsize=10,
    )
    # Fixed physical margins work for both the eight-row overview and two-row
    # detail pages; equal-aspect axes must leave room for neighbouring labels.
    fig.subplots_adjust(
        left=0.055,
        right=0.985,
        bottom=1.45 / height,
        top=1 - 1.35 / height,
        wspace=0.30,
        hspace=0.25,
    )
    color_axis = fig.add_axes([0.32, 0.90 / height, 0.36, 0.12 / height])
    bar = fig.colorbar(
        ScalarMappable(norm=speed_norm, cmap='plasma'),
        cax=color_axis,
        orientation='horizontal',
        extend='max',
    )
    bar.set_label('Truth-derived linear speed [m/s], centred 0.2 s window', fontsize=9)
    fig.text(
        0.5,
        0.10 / height,
        'Fresh simulation per case; axes aligned with initial body; arrows show body yaw. '
        'Failed cases retain partial recordings. '
        'Ideal truth localization when map paths are enabled.\n'
        'TRACK OK: completed + path peak <= 10 cm, endpoint <= 5 cm, final yaw <= 5 deg. '
        'Other engineering checks remain in JSON. '
        'See result.json for every limit and failure.',
        ha='center',
        fontsize=9,
        color='#475569',
    )
    output = Path(output) if output else directory / f'round_{manifest["round"]:02d}.png'
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.stem + '.tmp.png')
    fig.savefig(temporary, format='png', dpi=160, facecolor='white')
    temporary.replace(output)
    plt.close(fig)
    if case_names is None:
        (directory / 'summary.json').write_text(
            json.dumps(dict(**manifest, results=summaries), indent=2) + '\n'
        )
        # Retain the single full-round montage and provide readable detail pages.
        if len(names) > 12:
            for start in range(0, len(names), 8):
                end = min(start + 8, len(names))
                name = f'round_{manifest["round"]:02d}_cases_{start + 1:02d}_{end:02d}.png'
                page = directory / name
                plot_round(directory, page, names[start:start + 8])
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    print(plot_round(args.directory, args.output))
