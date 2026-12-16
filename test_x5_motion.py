"""X5 kinematics regression tests, no simulator/assets/network required.
Run with python -B test_x5_motion.py
"""
from io import StringIO
import math
import unittest

import numpy as np

if __package__:
    from .x5_motion import HZ, Step, Unreachable, X5Model
else:
    from x5_motion import HZ, Step, Unreachable, X5Model


def fixture():
    # Minimal joint-only chain, expressed in metres. Tests retain the rounded
    # roll angles used by the X5A robot so FK and the analytic IK are independent.
    origins = ((0, 0, .0605), (.02, 0, .04), (-.264, 0, 0), (.245, 0, -.056),
               (.06775, .0005, -.0865), (.02895, 0, .0865))
    axis = ("0 0 1", "0 1 0", "0 1 0", "0 1 0", "0 0 1", "1 0 0")
    joints = []
    for i, (p, a) in enumerate(zip(origins, axis), 1):
        roll = {3: 3.1416, 6: -3.1416}.get(i, 0.)
        parent = "base_link" if i == 1 else f"link{i-1}"
        lim = 3.14 if i == 6 else 10.
        joints.append(f'<joint name="joint{i}" type="revolute">'
                      f'<parent link="{parent}"/><child link="link{i}"/>'
                      f'<origin xyz="{" ".join(map(str,p))}" rpy="{roll} 0 0"/>'
                      f'<axis xyz="{a}"/><limit lower="{-lim}" upper="{lim}"/></joint>')
    return StringIO("<robot>" + "".join(joints) + "</robot>")

class MotionTests(unittest.TestCase):
    def setUp(self):
        self.arm = X5Model(fixture())
        self.home = np.zeros(6)

    def test_zero_joints_and_bias(self):
        left = self.arm.fk(self.home)
        right = X5Model(fixture(), "right").fk(self.home)
        np.testing.assert_allclose(left[:3, 3], [-.2995, -.2073, .9215], atol=2e-6)
        np.testing.assert_allclose(right[:3, 3]-left[:3, 3], [.6, 0, 0], atol=1e-8)
        np.testing.assert_allclose(left[:3, 0], [0, 1, 0], atol=1e-8)
        shorter = X5Model(fixture(), tcp=.135).fk(self.home)
        np.testing.assert_allclose(left[:3, 3]-shorter[:3, 3], [0, .01, 0], atol=1e-8)

    def test_ik_with_yaw_and_signed_tilt(self):
        for side, x in (("left", -.22), ("right", .22)):
            arm = X5Model(fixture(), arm=side)
            for yaw in (0., .75, -1.35, math.pi/2, math.pi):
                for tilt in (0., .17, -.12):
                    pos = [x, -.14, .804]
                    with self.subTest(side=side, yaw=yaw, tilt=tilt):
                        q = arm.ik(self.home, *pos, yaw, tilt=tilt)
                        f = arm.fk(q)
                        np.testing.assert_allclose(f[:3, 3], pos, atol=2e-5)
                        jaw = [math.cos(yaw), math.sin(yaw), 0]
                        self.assertGreater(abs(f[:3, 1] @ jaw), 1-1e-8)
                        np.testing.assert_allclose(f[:3, 0], [-math.sin(yaw)*math.sin(tilt),
                            math.cos(yaw)*math.sin(tilt), -math.cos(tilt)], atol=2e-5)

    def test_yaw_is_modulo_pi(self):
        q1 = self.arm.ik(self.home, -.22, -.08, .8, .32)
        q2 = self.arm.ik(self.home, -.22, -.08, .8, .32 + math.pi)
        np.testing.assert_allclose(q1, q2, atol=1e-8)

    def test_grasp_and_lift_six_phases_and_bounds(self):
        for side, x in (("left", -.16), ("right", .16)):
            arm = X5Model(fixture(), arm=side)
            y, z, yaw = -.11, .803, .6
            start = np.array([.03, .02, .01, -.01, .03, .02])
            path = arm.plan(start, x, y, z, yaw, grip_start=.32, grip_close=.11)
            self.assertEqual(HZ, 25)
            self.assertLess(len(path), 200)
            phases = list(dict.fromkeys(s.phase for s in path))
            self.assertEqual(phases, ["approach", "descend", "close", "test_lift", "lift", "hold"])
            self.assertTrue(all(s.arm == side and 0 <= s.grip <= 1 for s in path))
            q = np.array([start]+[s.q for s in path])
            self.assertTrue(np.all((arm.lower <= q) & (q <= arm.upper)))
            self.assertLessEqual(HZ*np.max(abs(np.diff(q, axis=0))), 2.4+1e-8)
            poses = [arm.fk(s.q) for s in path]
            self.assertTrue(all(p[2, 3] > .765 for p in poses))
            for phase, dz, g in zip(phases, (.105, 0, 0, .03, .16, .16), (1, 1, .11, .11, .11, .11)):
                last = [i for i,s in enumerate(path) if s.phase == phase][-1]
                np.testing.assert_allclose(poses[last][:3, 3], [x,y,z+dz], atol=2e-5)
                self.assertAlmostEqual(path[last].grip, g)
            for phase in ("descend", "test_lift", "lift", "hold"):
                stripe = [p[:3, 3] for p,s in zip(poses, path) if s.phase == phase]
                self.assertTrue(np.max(abs(np.array(stripe)[:,:2]-[x,y])) < 2e-5)
            self.assertEqual(len([s for s in path if s.phase == "hold"]), 8)
            closing = [s.grip for s in path if s.phase == "close"]
            self.assertTrue(np.all(np.diff(closing) <= 1e-8))

    def test_longer_reach_uses_a_constant_tilt_without_lateral_drift(self):
        goal = (-.3, .035, .805, 0.)
        with self.assertRaises(Unreachable):
            self.arm.plan(self.home, *goal, max_tilt=0)
        path = self.arm.plan(self.home, *goal)
        f = self.arm.fk(path[-1].q)
        self.assertGreater(f[1, 0], .05)
        for s in path:
            if s.phase == "approach":
                continue
            g = self.arm.fk(s.q)
            np.testing.assert_allclose(f[:3, :3], g[:3, :3], atol=2e-5)
            np.testing.assert_allclose(g[:2, 3], goal[:2], atol=2e-5)
        np.testing.assert_allclose(f[2, 3], .965, atol=2e-5)

    def test_explicit_tilt_and_revised_height(self):
        path = self.arm.plan(self.home, -.24, -.14, .802, .45,
                             tilt=.14, lift=.13, probe=.02, max_rad_s=1.1, hold_steps=4)
        q = np.array([self.home] + [s.q for s in path])
        self.assertLessEqual(HZ*np.max(abs(np.diff(q, axis=0))), 1.1+1e-8)
        self.assertEqual(sum(s.phase == "hold" for s in path), 4)
        self.assertAlmostEqual(self.arm.fk(path[-1].q)[2,3], .932, places=5)

    def test_dual_action_and_vector_preserve_passive_arm(self):
        for arm in ("left", "right"):
            step = Step("lift", arm, tuple(np.arange(6)*.1), .16)
            other = np.arange(6)*.03
            passive = "right" if arm == "left" else "left"
            v = step.vector(other, .74)
            self.assertEqual(v.shape, (14,))
            self.assertEqual(v.dtype, np.float64)
            action = step.action(other, .74)
            self.assertEqual(len(action), 4)
            np.testing.assert_allclose(action[arm+"_arm_joint_state"], step.q)
            np.testing.assert_allclose(action[arm+"_ee_joint_state"], [.16])
            np.testing.assert_allclose(action[passive+"_arm_joint_state"], other)
            np.testing.assert_allclose(action[passive+"_ee_joint_state"], [.74])
            np.testing.assert_allclose(v, np.concatenate(list(action.values())))

    def test_fail_closed_on_bad_pose_joint_or_gripper(self):
        for pos in ((2., 2., .81, 0.), (-.2, -.16, .765, 0.), (-.2, -.1, .2, 0.)):
            with self.assertRaises(Unreachable):
                self.arm.plan(self.home, *pos)
        for v in ([.5]*7, [0]*5, [0]*5+[math.inf], [0]*5+[3.14159]):
            with self.assertRaises(ValueError):
                self.arm.fk(v)
        for opts in (dict(max_rad_s=0), dict(lift=.02), dict(tilt=1.), dict(hold_steps=0),
                     dict(grip_start=1.1), dict(grip_close=math.nan)):
            with self.assertRaises(ValueError):
                self.arm.plan(self.home, -.2, -.1, .81, .5, **opts)
        step = Step("hold", "right", tuple(self.home), .2)
        for params in (([0]*7, 1.), (self.home, -1.), (self.home, math.inf)):
            with self.assertRaises(ValueError):
                step.vector(*params)

    def test_incompatible_robot_geometry_is_rejected(self):
        altered = fixture().getvalue().replace('axis xyz="0 1 0"', 'axis xyz="1 0 0"')
        with self.assertRaises(ValueError):
            X5Model(StringIO(altered))
        with self.assertRaises(ValueError):
            X5Model(fixture(), "up")


if __name__ == "__main__":
    unittest.main()
