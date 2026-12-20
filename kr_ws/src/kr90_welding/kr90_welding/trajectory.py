"""Rest-to-rest trapezoidal zigzag trajectory in F_de and F_ab."""

import math

import numpy as np
import PyKDL as kdl

WAYPOINTS_DE = [
    np.array([ 0.04, 0.00, 0.0]),
    np.array([-0.04, 0.00, 0.0]),
    np.array([-0.04, 0.01, 0.0]),
    np.array([ 0.04, 0.01, 0.0]),
    np.array([ 0.04, 0.02, 0.0]),
    np.array([-0.04, 0.02, 0.0]),
    np.array([-0.04, 0.03, 0.0]),
    np.array([ 0.04, 0.03, 0.0]),
    np.array([ 0.04, 0.04, 0.0]),
    np.array([-0.04, 0.04, 0.0]),
]

DESIRED_RPY_DE = (math.pi, 0.0, math.pi / 2.0)
V_MAX = 0.02  # m/s
A_MAX = 0.10  # m/s^2 (t_c = V_MAX / A_MAX = 0.2 s)


class TrapezoidalSegment:
    def __init__(self, p_start, p_end, v_max, a_max, t_start=0.0):
        self.p_start = np.asarray(p_start, dtype=float)
        self.p_end = np.asarray(p_end, dtype=float)
        self.a_max = float(a_max)
        self.t_start = float(t_start)

        diff = self.p_end - self.p_start
        self.length = float(np.linalg.norm(diff))
        self.direction = diff / self.length if self.length > 0.0 else np.zeros(3)

        t_c = v_max / a_max
        if self.length >= v_max * t_c:
            self.t_accel = t_c
            self.v_peak = v_max
            self.duration = self.length / v_max + t_c
        else:
            self.t_accel = math.sqrt(self.length / a_max)
            self.v_peak = a_max * self.t_accel
            self.duration = 2.0 * self.t_accel

        self.t_end = self.t_start + self.duration

    def sample(self, tau):
        """Return (position, linear_velocity) at local time tau in [0, duration]."""
        if tau <= 0.0 or self.length == 0.0:
            return self.p_start.copy(), np.zeros(3)
        if tau >= self.duration:
            return self.p_end.copy(), np.zeros(3)

        ta = self.t_accel
        a = self.a_max
        if tau < ta:
            s = 0.5 * a * tau * tau
            sd = a * tau
        elif tau <= self.duration - ta:
            s = 0.5 * a * ta * ta + self.v_peak * (tau - ta)
            sd = self.v_peak
        else:
            rem = self.duration - tau
            s = self.length - 0.5 * a * rem * rem
            sd = a * rem

        return self.p_start + s * self.direction, sd * self.direction


class ZigzagTrajectory:
    def __init__(self, waypoints_de=None, rpy_de=DESIRED_RPY_DE, v_max=V_MAX, a_max=A_MAX):
        self.waypoints_de = (
            [np.asarray(wp, dtype=float) for wp in waypoints_de]
            if waypoints_de is not None
            else [wp.copy() for wp in WAYPOINTS_DE]
        )
        self.rpy_de = rpy_de
        self.rot_de = kdl.Rotation.RPY(*rpy_de)
        self.v_max = float(v_max)
        self.a_max = float(a_max)

        self.segments = []
        t = 0.0
        for i in range(len(self.waypoints_de) - 1):
            seg = TrapezoidalSegment(self.waypoints_de[i], self.waypoints_de[i + 1], v_max, a_max, t)
            self.segments.append(seg)
            t = seg.t_end
        self.total_duration = t

    def sample_de(self, t):
        if t <= 0.0:
            return self.waypoints_de[0].copy(), np.zeros(3)
        if t >= self.total_duration:
            return self.waypoints_de[-1].copy(), np.zeros(3)

        for seg in self.segments:
            if t <= seg.t_end:
                return seg.sample(t - seg.t_start)
        return self.waypoints_de[-1].copy(), np.zeros(3)

    def sample_in_base(self, t, f_ab_de):
        """Return (desired Frame in base_link, analytical 6D velocity, desired p in F_de)."""
        p_de, v_de = self.sample_de(t)
        f_ab_t = f_ab_de * kdl.Frame(self.rot_de, kdl.Vector(*p_de))

        # Desired orientation is constant, so angular velocity is zero
        v_ab = f_ab_de.M * kdl.Vector(*v_de)
        xd_dot = np.array([v_ab.x(), v_ab.y(), v_ab.z(), 0.0, 0.0, 0.0])
        return f_ab_t, xd_dot, p_de
