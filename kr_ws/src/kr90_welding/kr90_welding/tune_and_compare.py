"""Gain sweep and comparison plots for controllers (a) and (b)."""

import argparse
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from kr90_welding.controllers import MAX_JOINT_VELOCITY, run_simulation
from kr90_welding.kinematics import WorkcellKinematics
from kr90_welding.trajectory import WAYPOINTS_DE, ZigzagTrajectory


def main():
    parser = argparse.ArgumentParser(description='Gain sweep and plots for controllers (a) and (b).')
    parser.add_argument('--out-dir', default='results', help='Output directory for PNG plots')
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument('--k-tuned', type=float, default=80.0)
    parser.add_argument('--k-ref', type=float, default=10.0)
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    kin = WorkcellKinematics()
    traj = ZigzagTrajectory()

    k_values = [1.0, 2.0, 5.0, 10.0, 20.0, 40.0, 60.0, 80.0, 100.0, 120.0, 150.0, 180.0]
    sweep = {'a': [], 'b': []}

    for mode in ('a', 'b'):
        print(f'\nController ({mode}) [dt={args.dt}s]:')
        for k_val in k_values:
            res = run_simulation(kin, traj, mode=mode, K=k_val, dt=args.dt)
            sweep[mode].append(res)
            ok = res['max_u'] <= MAX_JOINT_VELOCITY
            print(
                f"  K={k_val:5.1f} | max|u|={res['max_u']:.5f} rad/s (ok={ok}) | "
                f"max|e_p|={res['max_pos_err'] * 1e3:7.4f} mm | "
                f"rms|e_p|={res['rms_pos_err'] * 1e3:7.4f} mm"
            )

    res_a_tuned = run_simulation(kin, traj, mode='a', K=args.k_tuned, dt=args.dt)
    res_b_tuned = run_simulation(kin, traj, mode='b', K=args.k_tuned, dt=args.dt)
    res_a_ref = run_simulation(kin, traj, mode='a', K=args.k_ref, dt=args.dt)
    res_b_ref = run_simulation(kin, traj, mode='b', K=args.k_ref, dt=args.dt)

    # 1. XY zigzag path in F_de (full + corner zoom)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    wps = np.array(WAYPOINTS_DE) * 1e3

    for ax in (ax1, ax2):
        ax.plot(res_b_tuned['p_des_de'][:, 0] * 1e3, res_b_tuned['p_des_de'][:, 1] * 1e3, 'k--', label='Desired')
        ax.plot(res_a_ref['p_actual_de'][:, 0] * 1e3, res_a_ref['p_actual_de'][:, 1] * 1e3, label=f'Ctrl (a) K={args.k_ref:g}')
        ax.plot(res_a_tuned['p_actual_de'][:, 0] * 1e3, res_a_tuned['p_actual_de'][:, 1] * 1e3, label=f'Ctrl (a) K={args.k_tuned:g}')
        ax.plot(res_b_tuned['p_actual_de'][:, 0] * 1e3, res_b_tuned['p_actual_de'][:, 1] * 1e3, ':', label=f'Ctrl (b) K={args.k_tuned:g}')
        ax.scatter(wps[:, 0], wps[:, 1], c='k', s=25, zorder=5)
        ax.set_xlabel('x in F_de (mm)')
        ax.set_ylabel('y in F_de (mm)')
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.35)

    for i, (wx, wy, _) in enumerate(wps, start=1):
        ax1.annotate(f'WP{i}', (wx, wy), textcoords='offset points', xytext=(4, 4), fontsize=8)
    ax1.set_title('Zigzag Path in Deposition Frame')
    ax1.set_xlim(-46, 50)
    ax1.set_ylim(-5, 54)
    ax1.legend(loc='upper center', ncol=2, fontsize=8)

    ax2.set_title('Corner Zoom at WP2 (-40, 0 mm)')
    ax2.set_xlim(-41.5, -35.0)
    ax2.set_ylim(-1.0, 5.5)
    ax2.legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(os.path.join(args.out_dir, 'zigzag_xy_comparison.png'), dpi=150)
    plt.close(fig)

    # 2. Tracking error over time (linear + log)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    runs = [
        (res_a_ref, f"Ctrl (a) K={args.k_ref:g} (max={res_a_ref['max_pos_err'] * 1e3:.3f} mm)", '-'),
        (res_a_tuned, f"Ctrl (a) K={args.k_tuned:g} (max={res_a_tuned['max_pos_err'] * 1e3:.3f} mm)", '-'),
        (res_b_ref, f"Ctrl (b) K={args.k_ref:g} (max={res_b_ref['max_pos_err'] * 1e3:.4f} mm)", '--'),
        (res_b_tuned, f"Ctrl (b) K={args.k_tuned:g} (max={res_b_tuned['max_pos_err'] * 1e3:.4f} mm)", '-'),
    ]
    for res, lbl, ls in runs:
        ax1.plot(res['t'], res['pos_err'] * 1e3, ls=ls, label=lbl)
        ax2.semilogy(res['t'], np.maximum(res['pos_err'] * 1e3, 1e-6), ls=ls, label=lbl.split(' (max')[0])

    ax1.set_ylabel('Position error (mm)')
    ax1.set_title('Cartesian Tracking Error: Controller (a) vs (b)')
    ax1.grid(True, alpha=0.35)
    ax1.legend(fontsize=8, loc='upper right')

    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Position error (mm, log)')
    ax2.set_ylim(1e-5, 10.0)
    ax2.grid(True, which='both', alpha=0.3)
    ax2.legend(fontsize=8, loc='lower right')

    plt.tight_layout()
    plt.savefig(os.path.join(args.out_dir, 'tracking_error_comparison.png'), dpi=150)
    plt.close(fig)

    # 3. Joint velocities u_1..u_6 vs +/- 0.1 rad/s limit
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    for ax, res, title in [
        (axes[0], res_a_tuned, f"Controller (a), K={args.k_tuned:g} (max|u|={res_a_tuned['max_u']:.4f} rad/s)"),
        (axes[1], res_b_tuned, f"Controller (b), K={args.k_tuned:g} (max|u|={res_b_tuned['max_u']:.4f} rad/s)"),
    ]:
        for j in range(6):
            ax.plot(res['t'], res['u'][:, j], label=f'u{j + 1}')
        ax.axhline(MAX_JOINT_VELOCITY, color='k', ls='--', label='Limit +/- 0.1 rad/s')
        ax.axhline(-MAX_JOINT_VELOCITY, color='k', ls='--')
        ax.set_ylim(-0.115, 0.115)
        ax.set_ylabel('Joint velocity (rad/s)')
        ax.set_title(title)
        ax.grid(True, alpha=0.35)
        ax.legend(ncol=4, fontsize=8, loc='upper right')
    axes[1].set_xlabel('Time (s)')

    plt.tight_layout()
    plt.savefig(os.path.join(args.out_dir, 'joint_velocities_comparison.png'), dpi=150)
    plt.close(fig)

    # 4. Gain sweep
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.5))
    ax1.semilogy(k_values, [r['max_pos_err'] * 1e3 for r in sweep['a']], 'o-', label='Controller (a)')
    ax1.semilogy(k_values, [r['max_pos_err'] * 1e3 for r in sweep['b']], 's-', label='Controller (b)')
    ax1.axvline(args.k_tuned, color='r', ls='--', label=f'K = {args.k_tuned:g}')
    ax1.axvline(1.0 / args.dt, color='gray', ls=':', label=f'1/dt = {1.0 / args.dt:g}')
    ax1.set_xlabel('Gain K (1/s)')
    ax1.set_ylabel('Max position error (mm, log)')
    ax1.set_title('Max Tracking Error vs Gain K')
    ax1.grid(True, which='both', alpha=0.3)
    ax1.legend(fontsize=8)

    ax2.plot(k_values, [r['max_u'] for r in sweep['a']], 'o-', label='Controller (a)')
    ax2.plot(k_values, [r['max_u'] for r in sweep['b']], 's-', label='Controller (b)')
    ax2.axhline(MAX_JOINT_VELOCITY, color='k', ls='--', label='Limit 0.1 rad/s')
    ax2.axvline(args.k_tuned, color='r', ls='--', label=f'K = {args.k_tuned:g}')
    ax2.set_xlabel('Gain K (1/s)')
    ax2.set_ylabel('Peak |u_i| (rad/s)')
    ax2.set_ylim(0.0, 0.115)
    ax2.set_title('Peak Joint Velocity vs Gain K')
    ax2.grid(True, alpha=0.35)
    ax2.legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(os.path.join(args.out_dir, 'gain_sweep_study.png'), dpi=150)
    plt.close(fig)

    print(f'\nPlots saved to: {os.path.abspath(args.out_dir)}')


if __name__ == '__main__':
    main()
