"""Unit checks on synthetic records and an analytic test double. No Isaac run."""
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from . import g1_bins as bins
    from . import g1_bins_sim as sim
else:
    import g1_bins as bins
    import g1_bins_sim as sim


class _Solver:
    """Toy Cartesian coordinates plus a rotation vector, used only in this test."""
    joint_names = [f"j{i}" for i in range(14)]
    lower = np.full(14, -10.)
    upper = np.full(14, 10.)

    def _fk(self, side, q):
        result = np.eye(4)
        result[:3, 3] = q[:3]
        result[:3, :3] = Rotation.from_rotvec(q[3:6]).as_matrix()
        return result


def fake_robot():
    solver = _Solver()
    return SimpleNamespace(root=np.eye(4), solver=solver, j=dict.fromkeys(solver.joint_names, 0.))


class TestBins(TestCase):
    def setUp(self):
        raw = json.dumps({"ids": ["3", "2", "1", "4"]}).encode()
        verdict = {"decision": "24|3|1", "precommit_sha256": hashlib.sha256(raw).hexdigest()}
        self.logs = {"precommit.json": raw, "summary.json": json.dumps(verdict).encode()}
        for name, side in [("read_bytes", lambda p: self.logs[p.name]),
                           ("read_text", lambda p: self.logs[p.name].decode())]:
            handle = patch.object(Path, name, autospec=True, side_effect=side)
            handle.start()
            self.addCleanup(handle.stop)

    def test_binding_ignores_answer_key_and_rejects_changed_precommit(self):
        plan = bins.bind(Path("mock"))
        self.assertEqual([j["bin"] for j in plan["jobs"]], ["watch", "car", "camera", "car"])
        self.logs["precommit.json"] += b" "
        with self.assertRaises(ValueError):
            bins.bind(Path("mock"))

    def test_invalid_partition(self):
        for text in ("1|2|4", "12|2|4", "3|4|15", "23||14", "24|3|1\n", None):
            with self.assertRaises(ValueError):
                bins.mapping(text)

    def test_counterfactual_changes_transfer_waypoints_only_after_grasp(self):
        a = bins.bind(Path("mock"))
        b = bins.bind(Path("mock"), "34|2|1")
        self.assertTrue(b["counterfactual"])
        robot = fake_robot()
        for x, y in zip(a["jobs"], b["jobs"]):
            self.assertEqual(x["source"], y["source"])
            p = bins.plan_one(x, robot, False)
            q = bins.plan_one(y, robot, False)
            before = next(i for i, row in enumerate(p["path"]) if row[0] == "transfer")
            self.assertEqual(p["path"][:before], q["path"][:before])
            self.assertEqual(p["path"] == q["path"], x["id"] in ("1","4"))
            for job, curve in ((x, p), (y, q)):
                at_bin = next(r[2] for r in curve["path"] if r[0] == "over_bin")
                base = 0 if job["arm"] == "left" else 7
                angles = [at_bin[f"j{i}"] for i in range(base,base+7)]
                matrix = robot.solver._fk(job["arm"], angles)
                tcp = matrix[:3, 3] + bins.OFFSET * matrix[:3, 2]
                np.testing.assert_allclose(tcp, [*job["destination"], bins.RELEASE_Z], atol=2e-5)

    def test_negative_control_retains_arm_targets(self):
        robot = fake_robot()
        job = bins.bind(Path("mock"))["jobs"][0]
        a, b = [bins.plan_one(job, robot, control) for control in (False, True)]
        self.assertEqual(len(a["path"]), len(b["path"]))
        self.assertTrue(any(s[2][a["jaw"]] < bins.OPEN for s in a["path"]))
        for (name, t, cmd), (n2, t2, other) in zip(a["path"], b["path"]):
            self.assertEqual((name,t), (n2,t2))
            self.assertEqual(other, {**cmd, a["jaw"]: bins.OPEN})

    def test_full_footprint_stability_and_release(self):
        plan = bins.bind(Path("mock"))
        job = plan["jobs"][0]
        x, y = job["destination"]
        floor = bins.DECK + sim.FLOOR + bins.SIZE[2]/2
        def row(dx=0., rot=0., height=floor, touch=False):
            return dict(scene={"3": [x+dx,y,height,0.,0.,math.sin(rot/2),math.cos(rot/2)]},
                        touching_robot=["3"] if touch else [])
        self.assertTrue(sim.landing(plan,job,[row(), row()])["placed"])
        for hist in ([row(.058, math.pi/4)], [row(height=floor+.02)], [row(touch=True)],
                     [row(),row(.01)], [row(.13)]):
            self.assertFalse(sim.landing(plan,job,hist)["placed"])

    def test_bilateral_lift_requires_consecutive_steps_and_held_transfer(self):
        def row(both=True):
            return dict(obj=[0,0,.82], phase="over_bin", both=both)
        result = sim._probe([row()]*72, .76, 240)
        self.assertTrue(result["measured_pick"] and result["held_to_bin"])
        self.assertFalse(sim._probe([row()]*71+[row(False),row()], .76, 240)["measured_pick"])
        self.assertFalse(sim._probe([row(False)]*100, .76, 240)["held_to_bin"])


if __name__ == "__main__":
    main()
