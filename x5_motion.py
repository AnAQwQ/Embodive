"""Offline ARX X5 kinematics and 25 Hz joint targets for RoboDojo dual_x5.

    model = X5Model("RoboDojo/Assets/Robots/x5/X5A.urdf", arm="left")
    path = model.plan(q_left, x, y, z, yaw)
    commands = [s.action(q_right, other_grip=1.) for s in path]

Inputs are metres in the world frame, radians, and normalized jaw openness.
The local link6 +X axis points into the grasp. Local +Y is the closing line.
Yaw 0 aligns that line with world X, modulo pi for symmetric parallel jaws.
z denotes the jaw centre, not the top surface of the object. The default
centre offset is the gripper_bias in the official X5 robot_config.yml.

This module never reads scene state, starts a simulator or sends actions.
The caller owns collision checks, observation updates, stopping and retries.
In particular, inspect new observations after test_lift before using lift.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import acos, asin, atan2, ceil, cos, hypot, isfinite, pi, sin, sqrt
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


HZ = 25
TABLE_Z = .765


class Unreachable(ValueError):
    """No bounded continuous elbow-up solution for this requested motion."""


def _joints(q):
    v = np.asarray(q, dtype=float)
    if v.shape != (6,) or not np.isfinite(v).all():
        raise ValueError("expected six finite joint angles in radians")
    return v


def _grip(g):
    if not 0. <= g <= 1.:
        raise ValueError("normalized gripper openness must be in [0, 1]")
    return float(g)


@dataclass(frozen=True)
class Step:
    phase: str
    arm: str
    q: tuple[float, ...]
    grip: float

    def vector(self, other_q, other_grip=1.):
        """Return left joints + opening, right joints + opening as 14 float64s."""
        if self.arm not in ("left", "right"):
            raise ValueError("arm must be left or right")
        active = np.r_[_joints(self.q), _grip(self.grip)]
        other = np.r_[_joints(other_q), _grip(other_grip)]
        return np.r_[active, other] if self.arm == "left" else np.r_[other, active]

    def action(self, other_q, other_grip=1.):
        """Complete four-key dictionary for RoboDojo EvalEnv.take_action."""
        a = self.vector(other_q, other_grip)
        return {"left_arm_joint_state": a[:6], "left_ee_joint_state": a[6:7],
                "right_arm_joint_state": a[7:13], "right_ee_joint_state": a[13:]}


def _xyz(text):
    a = np.array([float(n) for n in text.split()])
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError("invalid URDF vector")
    return a


def _smooth(t):
    return .5 - .5 * cos(pi * t)


class X5Model:
    """X5A arm only. The sibling arm remains at the caller's explicit targets."""

    def __init__(self, urdf_path, arm="left", *, tcp=.145, base_xyz=None, base_yaw=pi/2):
        if arm not in ("left", "right"):
            raise ValueError("arm must be left or right")
        self.arm = arm
        if base_xyz is None:
            base_xyz = (-.3 if arm == "left" else .3, -.45, TABLE_Z)
        self.base_xyz = np.array(base_xyz, dtype=float)
        if self.base_xyz.shape != (3,) or not np.isfinite(self.base_xyz).all():
            raise ValueError("invalid base translation")
        if not isfinite(base_yaw) or not isfinite(tcp) or tcp <= 0:
            raise ValueError("invalid base angle or tcp")
        self.base_yaw, self.tcp = float(base_yaw), float(tcp)
        self._base = Rotation.from_euler("z", self.base_yaw).as_matrix()
        root = ET.parse(urdf_path).getroot()
        offsets, rpy, axes, limits = [], [], [], []
        for i in range(1, 7):
            j = root.find(f"./joint[@name='joint{i}']")
            parent = "base_link" if i == 1 else f"link{i-1}"
            if (j is None or j.get("type") != "revolute" or
                    j.find("parent").get("link") != parent or j.find("child").get("link") != f"link{i}"):
                raise ValueError(f"not the expected X5 chain at joint{i}")
            offsets.append(_xyz(j.find("origin").get("xyz")))
            rpy.append(_xyz(j.find("origin").get("rpy", "0 0 0")))
            axes.append(_xyz(j.find("axis").get("xyz")))
            limits.append([float(j.find("limit").get(k)) for k in ("lower", "upper")])
        self._p = p = np.array(offsets)
        self._r = Rotation.from_euler("xyz", rpy).as_matrix()
        self._axis = np.array(axes)
        self.lower, self.upper = np.array(limits).T
        if not np.isfinite(limits).all() or np.any(self.lower >= self.upper):
            raise ValueError("invalid joint limits")
        # The closed form below requires this topology. FK retains the actual
        # URDF rotations, including the small rounding of pi in X5A.urdf.
        expected = np.zeros((6, 3))
        expected[2, 0], expected[5, 0] = pi, -pi
        if (not np.allclose(self._axis, np.eye(3)[[2, 1, 1, 1, 2, 0]]) or
                not np.allclose(self._r, Rotation.from_euler("xyz", expected).as_matrix(), atol=1e-5) or
                not np.allclose([*p[0, :2], p[1, 1], *p[2, 1:], p[3, 1], p[5, 1], p[4, 2]+p[5, 2]], 0) or
                not (p[2, 0] < 0 < p[3, 0])):
            raise ValueError("unsupported X5 joint geometry")

    def _bounded(self, q):
        q = _joints(q)
        if np.any(q < self.lower) or np.any(q > self.upper):
            raise Unreachable("X5 arm joint limit exceeded")
        return q

    def fk(self, q):
        """World transform of the jaw centre. Columns 0 and 1 are approach and jaw."""
        q = self._bounded(q)
        local_r = self._r @ Rotation.from_rotvec(self._axis * q[:, None]).as_matrix()
        r, p = self._base, self.base_xyz
        for t, dr in zip(self._p, local_r):
            p = p + r @ t
            r = r @ dr
        result = np.eye(4)
        result[:3, :3] = r
        result[:3, 3] = p + r[:, 0] * self.tcp
        return result

    def ik(self, q, x, y, z, yaw, *, tilt=0.):
        """Elbow-up grasp IK. Signed tilt is about the horizontal jaw line.

        Positive tilt at yaw 0 points the approach toward world +Y.
        The closing axis remains horizontal even for a tilted approach.
        """
        q = self._bounded(q)
        if not all(map(isfinite, (x, y, z, yaw, tilt))) or abs(tilt) > pi/3:
            raise ValueError("invalid target pose")
        jaw = np.array([cos(yaw), sin(yaw), 0.])
        approach = np.array([-sin(yaw)*sin(tilt), cos(yaw)*sin(tilt), -cos(tilt)])
        target = np.array([x, y, z])
        p = self._p
        d = target - self.base_xyz - (self.tcp + p[5, 0]) * approach
        # The two opposite wrist Z offsets cancel. The wrist has a small
        # fixed lateral offset, so the shoulder azimuth is not atan2 alone.
        radial = hypot(d[0], d[1])
        lateral = -p[4, 1]
        if radial <= abs(lateral):
            raise Unreachable("shoulder singularity")
        phi = atan2(d[1], d[0]) - asin(lateral / radial)
        a = cos(phi)*approach[0] + sin(phi)*approach[1]
        b = -sin(phi)*approach[0] + cos(phi)*approach[1]
        theta = atan2(-approach[2], a)
        q5 = -asin(b)
        u = sqrt(radial**2 - lateral**2) - p[1, 0] - p[4, 0]*cos(theta)
        v = d[2] - p[0, 2] - p[1, 2] + p[4, 0]*sin(theta)
        upper = -p[2, 0]
        fore = hypot(p[3, 0], p[3, 2])
        beta = atan2(-p[3, 2], p[3, 0])
        bend_cos = (u*u + v*v - upper**2 - fore**2)/(2*upper*fore)
        if not -1. < bend_cos < 1.:
            raise Unreachable("outside X5 reach or at full extension")
        bend = acos(bend_cos)
        q2 = pi - atan2(v, u) - atan2(fore*sin(bend), upper + fore*cos(bend))
        q3 = pi - beta - bend
        q4 = q2 - q3 - theta
        wrist = Rotation.from_euler("ZYZ", [phi, theta, -q5]).as_matrix()
        local = wrist.T @ jaw
        q6 = atan2(local[2], local[1])
        # Symmetric jaw line: choose the nearest equivalent roll within limits.
        choices = [q6 + k*pi for k in range(-2, 3) if self.lower[5] <= q6 + k*pi <= self.upper[5]]
        if not choices:
            raise Unreachable("no admissible jaw roll")
        q1 = phi - self.base_yaw
        q1 += 2*pi*round((q[0] - q1)/(2*pi))
        result = self._bounded([q1, q2, q3, q4, q5, min(choices, key=lambda r: abs(q[5] - r))])
        actual = self.fk(result)
        if (np.linalg.norm(actual[:3, 3] - target) > 3e-5 or
                np.linalg.norm(actual[:3, 0] - approach) > 4e-5 or
                np.linalg.norm(np.cross(actual[:3, 1], jaw)) > 4e-5):
            raise Unreachable("URDF forward check disagrees with grasp IK")
        return result

    def plan(self, q_current, x, y, z, yaw, *, grip_start=1., grip_close=0.,
             lift=.16, clearance=.105, probe=.03, max_tilt=pi/5,
             max_rad_s=2.4, hold_steps=8, tilt=None):
        """Return 25 Hz joint targets. No unverified state is reused after a replan.

        A single approach angle is used throughout the descent and vertical
        lift. By default try vertical first, then progressively larger tilts.
        Set max_tilt=0 for top-down only, or tilt to request one signed angle.
        """
        start = self._bounded(q_current)
        grip_start, grip_close = _grip(grip_start), _grip(grip_close)
        if (not all(map(isfinite, (x, y, z, yaw, lift, clearance, probe, max_tilt, max_rad_s)))
                or not 0 < probe < lift or not 0 < clearance <= .5 or not 0 < max_rad_s <= 5.
                or not 0 <= max_tilt <= pi/3 or type(hold_steps) is not int or hold_steps < 1):
            raise ValueError("invalid motion parameters")
        if z <= TABLE_Z:
            raise Unreachable("jaw centre at or below table")
        direction = (y - self.base_xyz[1])*cos(yaw) - (x - self.base_xyz[0])*sin(yaw)
        sign = 1 if direction >= 0 else -1
        if tilt is None:
            angles = [0.] + [sign*t for t in np.linspace(0., max_tilt, ceil(max_tilt/(pi/36))+1)[1:]]
        else:
            if not isfinite(tilt) or abs(tilt) > max_tilt:
                raise ValueError("tilt exceeds max_tilt")
            angles = [tilt]
        last_error = "no candidate"
        for angle in angles:
            try:
                def solve(q, level):
                    return self.ik(q, x, y, z + level, yaw, tilt=angle)
                approach = solve(start, clearance)
                solve(approach, 0.)
                solve(approach, lift)
                path = []

                def append(phase, q, grip):
                    path.append(Step(phase, self.arm, tuple(map(float, q)), float(grip)))

                def vertical(phase, q, h0, h1, grip, speed):
                    steps = max(5, ceil(HZ * abs(h1-h0) * pi/(2*speed)))
                    for _ in range(4):
                        segment = []
                        prev = q
                        peak = 0.
                        for k in range(1, steps + 1):
                            new = solve(prev, h0 + (h1-h0)*_smooth(k/steps))
                            peak = max(peak, np.max(abs(new - prev))*HZ)
                            segment.append(new)
                            prev = new
                        if peak <= max_rad_s + 1e-9:
                            for new in segment:
                                append(phase, new, grip)
                            return prev
                        if peak > 12.:
                            break
                        steps = ceil(steps * peak / max_rad_s * 1.02)
                    raise Unreachable("discontinuous IK or excessive speed")

                n = max(12, ceil(HZ * np.max(abs(approach-start)) * pi/(2*max_rad_s)))
                for i in range(1, n+1):
                    q = start + (approach-start)*_smooth(i/n)
                    if self.fk(q)[2, 3] <= TABLE_Z:
                        raise Unreachable("approach crosses the tabletop")
                    append("approach", q, grip_start + (1-grip_start)*_smooth(i/n))
                q = vertical("descend", approach, clearance, 0., 1., .19)
                for _ in range(3):
                    append("descend", q, 1.)
                for k in range(1, 13):
                    append("close", q, 1. + (grip_close-1.)*_smooth(k/12))
                for _ in range(5):
                    append("close", q, grip_close)
                q = vertical("test_lift", q, 0., probe, grip_close, .10)
                for _ in range(4):
                    append("test_lift", q, grip_close)
                q = vertical("lift", q, probe, lift, grip_close, .19)
                for _ in range(hold_steps):
                    append("hold", q, grip_close)
                return path
            except Unreachable as exc:
                last_error = str(exc)
        raise Unreachable(f"{self.arm} grasp has no admissible approach: {last_error}")
