"""Exercise evidence rejection without touching any files or starting a simulator."""
from unittest import TestCase
from unittest.mock import patch
from tools import verify_reference as vr


class ReleaseChecks(TestCase):
    def corrupt(self, path, edit, check, error):
        read = vr.read

        def altered(file):
            data = read(file)
            if file == vr.E / path:
                edit(data)
            return data

        with patch.object(vr, "read", side_effect=altered):
            with self.assertRaisesRegex(ValueError, error):
                check()

    def test_registered_episode_cannot_disappear(self):
        self.corrupt("validation_a/results.json", lambda doc: doc["rows"].pop(),
                     vr.verify_validation, "missing validation episode")

    def test_screen_selection_cannot_grow(self):
        self.corrupt("revision_a/started.json", lambda doc: doc["ids"].append(12),
                     vr.verify_revision, "changed selection")

    def test_reward_must_match_terminal_record(self):
        self.corrupt("revision_a/results.json", lambda doc: doc["rows"][0].update(reward=0.0),
                     vr.verify_revision, "wrong revision summary")

    def test_height_correction_is_limited(self):
        self.corrupt("revision_a/trial_13/x5_d13/review.json",
                     lambda doc: doc["revised"].update(grasp_height_m=.002),
                     vr.verify_revision, "wrong thin handle correction")

    def test_fresh_image_does_not_waive_pre_roll_check(self):
        self.corrupt("revision_a/trial_13/x5_d13/warmup.json",
                     lambda doc: doc["rows"][0]["clock"].update(commands=1),
                     vr.verify_revision, "revision pre-roll drift")
