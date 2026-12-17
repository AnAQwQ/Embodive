"""Audit the archived RoboDojo development run, offline.

Run with Python 3.10+ from any directory. Validate the lossless images with
Pillow and recompute the three registrations with NumPy and OpenCV.
No simulator, network, model, or authentication is involved.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import re

import cv2
import numpy as np
from PIL import Image


PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT / "experiments" / "x5"
E = PROJECT / "evidence"
TASK = "x5_d7"
INSTRUCTION = "Pick up the black power bank by 10 cm."
# Snapshot checksums bind otherwise unsigned values such as the recorded
# transfer statistics. They protect against accidental changes to both JSON
# copies together. They do not authenticate a service or reproduce physics.
SOURCE = "920c5c8caa0993cfea9fb85d0f646d47b2d02c1b278941c820b9108552f8a57b"
# Acquisition order, planned commands, executed commands, outcome, record checksum.
RUNS = (
    ("x5_delayed7_cloud", 129, 129, False, "cc1d57350f5b21ce492698060086daf0a8fa458a2564f8df3eaaf1e54c97ecd4"),
    ("x5_delayed7_dino", 0, 0, False, "c1dfb306306df2fc532e0e711aefea168c1da8faf4359834d6bd937c121c758e"),
    ("x5_anchor1", 129, 129, False, "c17048168094dd4773e1ee2866b88fdc07d29dd9be94060c66a3a28a798754c5"),
    ("x5_anchor2", 128, 110, True, "b9f8cd843c0ccc27067cf2453dcf14f2603d73991fcb2a2840104118a936c3a0"),
)


def _check(condition, message):
    if not condition:
        raise ValueError(message)


def _unique(pairs):
    obj = dict(pairs)
    _check(len(obj) == len(pairs), "duplicate JSON key")
    return obj


def _read(path):
    try:
        data = json.loads(path.read_bytes(), object_pairs_hook=_unique)
        json.dumps(data, allow_nan=False)
        return data
    except (OSError, ValueError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _snapshot(files, expected):
    parts = b"".join(bytes.fromhex(_sha(p)) for p in files)
    _check(hashlib.sha256(parts).hexdigest() == expected, f"changed snapshot in {files[0].parent}")


def _same(x, y):
    # Python equality alone accepts True in place of 1, including in nested records.
    return json.dumps(x, sort_keys=True, allow_nan=False) == json.dumps(y, sort_keys=True, allow_nan=False)


def _vector(v, n):
    return (isinstance(v, list) and len(v) == n
            and all(type(x) in (int, float) and math.isfinite(x) for x in v))


def _read_png(path, size):
    with Image.open(path) as image:
        _check(image.format == "PNG" and image.size == size, f"unexpected image format or size: {path}")
        return image.convert("RGB")


def _source():
    live, original = E / "live_x5_d7", E / TASK
    files = [live / f"{k}.json" for k in ("precommit", "started", "summary")]
    files += [original / "camera.json", original / "obs.json"]
    pre, start, reply, cameras, obs = map(_read, files)
    _snapshot(files, SOURCE)
    campaign = _read(E / "campaign_02.json")
    binding = _sha(files[0])
    _check(binding == start["precommit_sha256"] == reply["precommit_sha256"]
           and type(campaign["index"]) is int and campaign["index"] == start["sequence"] == 2
           and campaign["trials"] == [dict(name=TASK, precommit_sha256=binding)],
           "input precommit or launch order changed")
    _check(pre["task"] == reply["task"] == TASK and pre["mode"] == "point"
           and obs["instruction"] == INSTRUCTION and INSTRUCTION in pre["prompt"]
           and pre["original_size"] == cameras["head"]["resolution"] == [640, 480]
           and _vector(obs["q"], 14), "source view, task or initial state mismatch")
    _check(reply["attempts"] == 1 and reply["hardware_commands"] == 0 and reply["valid"] is True
           and reply["status"] == "received" and 0 <= reply["first_rgb_to_response_s"] <= 25
           and 0 <= reply["first_text_from_launch_s"] <= reply["elapsed_s"], "invalid first response")
    text = reply["raw_action"]
    _check(re.fullmatch(r"[0-9]{1,3},[0-9]{1,3}", text)
           and list(map(int, text.split(","))) == reply["decision"] == [418, 391], "point parser mismatch")
    point = [round(x * (n - 1) / 999) for x, n in zip(reply["decision"], pre["original_size"])]
    _check(point == [267, 187], "pixel conversion changed")
    raw, sent = original / "head.png", live / "input.png"
    _check(_sha(raw) == pre["image_sha256"], "source PNG digest mismatch")
    image = _read_png(raw, (640, 480))
    resized = image.resize((1280, 720), Image.Resampling.LANCZOS)
    received = _read_png(sent, (1280, 720))
    _check(received.tobytes() == resized.tobytes()
           and hashlib.sha256(received.tobytes()).hexdigest() == pre["rgb_sha256"],
           "resampled image or submitted RGB changed")
    return reply, point, cameras["head"], obs, np.asarray(image)


def _reset(case, summary, source_camera, initial):
    head = case / "head.png"
    _check(_sha(head) == summary["head_sha256"], f"{case}: reset image digest mismatch")
    obs, camera = _read(case / "obs.json"), _read(case / "camera.json")
    _check(_vector(obs["q"], 14) and obs["instruction"] == initial["instruction"]
           and camera["resolution"] == [640, 480] and camera["name"] == source_camera["name"],
           f"{case}: reset state or camera mismatch")
    for key, n in (("K", 3), ("T_world_cv", 4)):
        _check(len(camera[key]) == n and all(_vector(row, n) for row in camera[key])
               and all(abs(a-b) <= 1e-6 for x, y in zip(camera[key], source_camera[key])
                       for a, b in zip(x, y)), f"{case}: reset calibration mismatch")
    delta = max(abs(a-b) for a, b in zip(obs["q"], initial["q"]))
    return np.asarray(_read_png(head, (640, 480))), delta


def _gate(case, summary, point, before, after, joint_delta):
    t = _read(case / "transfer.json")
    _check(_same(t, summary["transfer"]) and t["point"] == point, "transfer record mismatch")
    # These three resets all produced slightly different frames. Eligibility
    # therefore requires the full 64x64 ROI and phase-correlation checks.
    u, v = point
    accepted = (32 <= u <= 640 - 32 and 32 <= v <= 480 - 32
                and all(t[k] is True for k in ("intrinsics", "extrinsics", "same_task"))
                and joint_delta == t["max_joint_delta"] <= .02 and t["exact_pixels"] is False
                and 0 < t["mean_rgb_delta"] <= 3 and 0 <= t["roi_mean_rgb_delta"] <= 5
                and _vector(t["offset_px"], 2) and math.hypot(*t["offset_px"]) <= 3
                and math.isfinite(t["response"]) and t["response"] >= .5)
    _check(accepted and t["eligible"] is True, "ineligible point transferred")
    delta = np.abs(before.astype(np.float32) - after)
    roi = np.s_[v-32:v+32, u-32:u+32]
    gray = [cv2.cvtColor(x[roi], cv2.COLOR_RGB2GRAY).astype(np.float32) for x in (before, after)]
    shift, response = cv2.phaseCorrelate(*gray, cv2.createHanningWindow((64, 64), cv2.CV_32F))
    _check(0 < delta.mean() <= 3 and delta[roi].mean() <= 5 and response >= .5 and math.hypot(*shift) <= 3
           and abs(float(delta.mean()) - t["mean_rgb_delta"]) <= 1e-5
           and abs(float(delta[roi].mean()) - t["roi_mean_rgb_delta"]) <= 1e-5
           and math.dist(shift, t["offset_px"]) <= 1e-3 and abs(response - t["response"]) <= 1e-4,
           "registration does not reproduce from original PNGs")
    return True


def _tracking(case, plan, steps, success):
    samples = _read(case / "tracking.json")
    phases, commands = plan["proposal"]["phases"], plan["actions"]
    events = [(phase, i) for i, phase in enumerate(phases[:steps], 1)
              if phase in ("descend", "close", "test_lift", "hold")
              and (i == len(phases) or phases[i] != phase)]
    if success:
        events.append(("finished", steps))
    _check([(s["stage"], s["step"]) for s in samples] == events, "invalid tracking boundaries")
    for s in samples:
        _check(s["target"] == commands[s["step"]-1] and _vector(s["observed"], 14)
               and len(s["ee"]) == 2 and all(_vector(a, 7) for a in s["ee"]), "bad tracking sample")
    if not success:
        return
    rows = _read(case / "proprio.json")
    _check(len(rows) == steps, "proprio length differs from executed prefix")
    for i, r in enumerate(rows):
        _check(r["step"] == i + 1 and r["phase"] == phases[i] and r["target"] == commands[i][:7]
               and _vector(r["arm_rad"], 6) and _vector(r["tcp"], 3)
               and abs((r["finger"] + .010) / .054 - r["opening"]) < 1e-8,
               f"proprio mismatch at step {i+1}")
    for s in samples:
        _check(rows[s["step"]-1]["arm_rad"] == s["observed"][:6], "tracking and proprio disagree")
    close = next(i for name, i in events if name == "close")
    _check(rows[-1]["phase"] == "lift" and rows[-1]["tcp"][2] - rows[close-1]["tcp"][2] >= .1,
           "insufficient tool motion in the measured prefix")


def _verify():
    required = [E / "campaign_02.json", E / "live_x5_d7" / "input.png", E / TASK / "head.png"]
    for tag, *_ in RUNS:
        required.extend(E / tag / TASK / filename for filename in ("head.png", "obs.json", "camera.json"))
    absent = [p.relative_to(E).as_posix() for p in required if not p.is_file()]
    _check(not absent, "missing X5 attachments: " + ", ".join(absent))
    missing = []
    reply, point, camera, obs, source = _source()
    results, changed, start = [], set(), 0
    for tag, planned, steps, success, checksum in RUNS:
        folder = E / tag
        case = folder / TASK
        files = [folder / "protocol.json", case / "summary.json"]
        protocol, summary = map(_read, files)
        options = protocol["options"]
        dino = tag == "x5_delayed7_dino"
        mode = "dino" if dino else "cloud"
        _check(options["tag"] == tag and options["layouts"] == [7] and protocol["start"] > start
               and summary["layout"] == 7 and summary["mode"] == options["mode"] == mode
               and summary["instruction"] == INSTRUCTION and summary["task"] == "general_pickup"
               and summary["paused"] is True and summary["native_limit"] == 200, f"{tag}: wrong run")
        start = protocol["start"]
        _check(_same(_read(folder / "results.json"),
                     dict(attempts=[summary], successes=int(success), not_started=[])),
               f"{tag}: attempt list differs from the single recorded result")
        current, joint_delta = _reset(case, summary, camera, obs)
        plan = _read(case / "plan.json")
        _check(_sha(case / "plan.json") == summary["plan_sha256"], f"{tag}: wrong plan digest")
        proposal, actions = plan["proposal"], plan["actions"]
        lift = summary["target_lift_m"]
        _check(planned == len(actions) == summary["planned"] and steps == summary["steps"]
               and steps <= planned <= 200 and summary["simulation_s"] == steps / 25
               and proposal["hz"] == 25 and proposal["K"] == camera["K"], f"{tag}: clock or K mismatch")
        _check(summary["success"] is success and summary["score"] == 100 * int(success)
               and summary["reward"] == int(success) and (lift >= .10) == success
               and (abs(lift) < 1e-6 or success), f"{tag}: native score and measured lift disagree")
        row = dict(tag=tag, success=success, planned=planned, steps=steps, target_lift_m=lift,
                   plan_sha256=summary["plan_sha256"])
        if dino:
            detector = _read(case / "dino.json")
            box = detector["candidates"][0]["box"]
            _check(_same(detector, summary["detection"]) and proposal["ok"] is False
                   and detector["candidates"][0]["score"] == max(c["score"] for c in detector["candidates"])
                   and summary["failure"] == proposal["reason"] == "no_opposing_contacts"
                   and proposal["point"] is None and summary["first_action_s"] is None
                   and proposal["box"] == [math.floor(box[0]), math.floor(box[1]),
                                          math.ceil(box[2]), math.ceil(box[3])], "DINO failure changed")
            row["failure"] = summary["failure"]
        else:
            _check(summary["cloud_replay"] is True and _same(summary["report"], reply),
                   f"{tag}: changed first response")
            row["registration_recomputed"] = _gate(case, summary, point, source, current, joint_delta)
            phases = proposal["phases"]
            _check(proposal["ok"] is True and proposal["point"] == point and proposal["arm"] == "left"
                   and len(phases) == proposal["steps"] == planned and summary["first_action_s"] > 0
                   and phases[proposal["probe_end"]-1] == "test_lift"
                   and phases[proposal["probe_end"]] == "lift", f"{tag}: plan handoff changed")
            _check(all(_vector(a, 14) and a[7:] == obs["q"][7:] and 0 <= a[6] <= 1 for a in actions),
                   f"{tag}: invalid action vector or passive arm")
            if options.get("diagnostics"):
                _tracking(case, plan, steps, success)
                files.append(case / "tracking.json")
            if success:
                files.append(case / "proprio.json")
                row["proprio_steps"] = steps
            elif not (case / "proprio.json").exists():
                missing.append((case / "proprio.json").relative_to(E).as_posix())
        _snapshot(files, checksum)
        for name, sha in protocol["hashes"].items():
            if not (ROOT / name).is_file() or _sha(ROOT / name) != sha:
                changed.add(name)
        results.append(row)
    return dict(layout=7, first_answer=reply["raw_action"], pixel=point, cloud_calls=1,
                runs=results, unavailable_attachments=missing, historical_code_differs=sorted(changed),
                scope="Archived development records only. No independent replay of cloud events or physics.")


def verify_transfer():
    """Return a JSON-serializable audit. Fail closed when a required record is inconsistent."""
    try:
        return _verify()
    except (KeyError, TypeError, IndexError, OSError, OverflowError) as exc:
        raise ValueError(f"Invalid X5 transfer evidence: {exc}") from exc


if __name__ == "__main__":
    print(json.dumps(verify_transfer(), indent=2))
