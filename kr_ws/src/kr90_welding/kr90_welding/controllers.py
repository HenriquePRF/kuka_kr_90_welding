"""Kinematic controllers (a) and (b) and offline simulation runner."""

import numpy as np

from kr90_welding.kinematics import pose_error

MAX_JOINT_VELOCITY = 0.1  # rad/s


class KinematicController:
    """Velocity controller for the 6R manipulator (no saturation, no numerical d/dt).

    mode 'a': u = J(q)^+ * K * (x_d - x)
    mode 'b': u = J(q)^+ * (x_dot_d + K * (x_d - x))
    """

    def __init__(self, kinematics, mode='b', K=80.0):
        if mode not in ('a', 'b'):
            raise ValueError(f"mode must be 'a' or 'b', got {mode!r}")
        self.kin = kinematics
        self.mode = mode
        self.K = float(K)

    def compute(self, q_arm, f_des_in_base, xd_dot_in_base):
        f_actual = self.kin.fk_arm(q_arm)
        err = pose_error(f_actual, f_des_in_base)
        j_pinv = np.linalg.pinv(self.kin.jacobian_arm(q_arm))

        if self.mode == 'a':
            u = j_pinv @ (self.K * err)
        else:
            u = j_pinv @ (xd_dot_in_base + self.K * err)

        return u, err, f_actual


def run_simulation(kin, traj, mode='b', K=80.0, dt=0.01, hold_end=0.5):
    """Run closed-loop Euler integration of q_dot = u starting at Waypoint 1."""
    f_ab_de = kin.fk_table_deposition()
    f_de_ab = f_ab_de.Inverse()
    ctrl = KinematicController(kin, mode=mode, K=K)

    f_wp1, _, _ = traj.sample_in_base(0.0, f_ab_de)
    q = kin.ik_arm(f_wp1)

    n_steps = int(round((traj.total_duration + hold_end) / dt)) + 1
    t = np.linspace(0.0, (n_steps - 1) * dt, n_steps)

    q_log = np.zeros((n_steps, 6))
    u_log = np.zeros((n_steps, 6))
    p_act_de = np.zeros((n_steps, 3))
    p_des_de = np.zeros((n_steps, 3))
    err_log = np.zeros((n_steps, 6))

    for k, t_now in enumerate(t):
        f_des, xd_dot, p_des = traj.sample_in_base(float(t_now), f_ab_de)
        u, err, f_act = ctrl.compute(q, f_des, xd_dot)

        f_de_t = f_de_ab * f_act
        q_log[k] = q
        u_log[k] = u
        p_act_de[k] = [f_de_t.p.x(), f_de_t.p.y(), f_de_t.p.z()]
        p_des_de[k] = p_des
        err_log[k] = err

        if k < n_steps - 1:
            q = q + dt * u

    pos_err = np.linalg.norm(err_log[:, :3], axis=1)
    ori_err = np.linalg.norm(err_log[:, 3:], axis=1)

    return {
        'mode': mode,
        'K': K,
        'dt': dt,
        't': t,
        'q': q_log,
        'u': u_log,
        'p_actual_de': p_act_de,
        'p_des_de': p_des_de,
        'pos_err': pos_err,
        'ori_err': ori_err,
        'max_u': float(np.max(np.abs(u_log))),
        'max_pos_err': float(np.max(pos_err)),
        'rms_pos_err': float(np.sqrt(np.mean(pos_err ** 2))),
        'max_ori_err': float(np.max(ori_err)),
    }
