import unittest

from embodive.control_envelope import JointEnvelope


def env():
    return JointEnvelope(("j1", "j2"), (-1.0, -2.0), (1.0, 2.0),
                         (0.1, 0.2), 0.5, 1.0)


class ControlEnvelopeTests(unittest.TestCase):
    def test_targets_are_clipped_and_chunk_is_bounded(self):
        rows = env().interpolate({"j1": 0.0, "j2": 0.0},
                                 {"j1": 2.0, "j2": -3.0}, 12)
        self.assertEqual(len(rows), 12)
        self.assertLessEqual(rows[-1]["j1"], 0.1)
        self.assertGreaterEqual(rows[-1]["j2"], -0.2)

    def test_joint_set_and_horizon_are_strict(self):
        with self.assertRaises(ValueError):
            env().interpolate({"j1": 0.0}, {"j1": 0.0, "j2": 0.0})
        with self.assertRaises(ValueError):
            env().interpolate({"j1": 0.0, "j2": 0.0},
                              {"j1": 0.0, "j2": 0.0}, 13)
