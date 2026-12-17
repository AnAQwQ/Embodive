"""Check the archived G1 head image, replies, plans and scores without a simulator."""
import hashlib
import json
from pathlib import Path

from experiments.cloud import contract, parse_partition
from experiments.g1.g1_bins import bind, digest
from experiments.head_camera import handoff


ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "experiments"
ARCHIVE = ROOT / "evidence" / "g1_head01"
SCORES = {
    "g1_color_a": "3fcba95a4a49b46291235beda9c36084b4e212a47019e3c033ec082c8dfdffca",
    "g1_color_b": "9696145aa895af9828a1552296682cc2bd59e074a12a6e4d45d3d44cd048a97f",
}


def read(file):
    return json.loads(file.read_bytes())


def check(condition, message):
    if not condition:
        raise ValueError(message)


def verify_capture(folder):
    frame = handoff.canvas(folder)
    meta = read(folder / "summary.json")
    check(meta["clock"]["physics_steps"] == 242 and
          [r["rgb_shape"] for r in meta["captures"]] == [[0], [800, 1280, 4], [800, 1280, 4]],
          "Unexpected camera warmup")
    for name in ("camera_params.json", "camera_authored.json", "preview.jpg"):
        check(digest(folder / name) == meta["files"][name], "Changed camera artifact")
    check(digest(SRC / "head_camera/native_probe.py") == meta["script_sha256"] and
          digest(SRC / "fixture/stage_g1.py") == meta["head_stage_sha256"] and
          digest(SRC / "g1/g1_bins_sim.py") == meta["scene_builder_sha256"], "Capture code changed")
    visibility = folder / "visibility.json"
    check(digest(visibility) == "e76321358d9ef8f572ffa1fbb1a6b08d704cd086375818bc7e80fb74472557e0",
          "Visibility record changed")
    rows = read(visibility)["rows"]
    check([row["kind"] for row in rows] == ["block"] * 4 + ["bin"] * 3 and
          all(row["support"] > .95 for row in rows), "Missing depth support")
    return hashlib.sha256(frame.tobytes()).hexdigest()


def verify_trial(root, task, rgb):
    cloud = root / "native_live" / task
    trial = root / "native_physics" / task
    episode = trial / "episode"
    pre = read(cloud / "precommit.json")
    reply = read(cloud / "summary.json")
    score = read(trial / "physics.json")
    check(digest(trial / "physics.json") == SCORES[task], "Physics record changed")
    head = root / "run03/summary.json"
    check(score["head_summary_sha256"] == digest(head) and
          score["script_sha256"] == digest(SRC / "head_camera/execute_native.py") and
          score["fixture_sha256"] == digest(SRC / "head_camera/fixture/plan.json") and
          score["app_sha256"] == digest(SRC / "fixture/run_isaac.py") and
          score["original_planner_sha256"] == digest(SRC / "g1/g1_bins.py"), "Changed source")
    _, instruction = contract(task)
    check(all(pre[k] == v for k, v in json.loads(json.dumps(instruction)).items()) and
          pre["image_sha256"] == score["image_sha256"] == handoff.PNG and
          pre["native_rgb_sha256"] == score["native_rgb_sha256"] == handoff.RGB and
          pre["rgb_sha256"] == score["rgb_sha256"] == rgb, "Changed instruction or frame")
    check(reply["precommit_sha256"] == digest(cloud / "precommit.json") ==
          read(cloud / "started.json")["precommit_sha256"] == score["precommit_sha256"] and
          digest(cloud / "summary.json") == score["source_summary_sha256"] and
          reply["task"] == score["task"] == task and reply["attempts"] == 1 and
          reply["status"] == "received" and reply["valid"] and
          0 < reply["first_rgb_to_response_s"] <= reply["first_text_from_launch_s"], "Changed first reply")
    decision = parse_partition(reply["raw_action"])
    check(decision and decision == score["decision"] == reply["decision"] and
          all(sorted(g) == pre["expected"][s] for s, g in zip(pre["slots"], decision.split("|"))),
          "Wrong visual mapping")
    started = read(trial / "started.json")
    check(started["status"] == "started" and all(score[k] == v for k, v in started.items()
          if k != "status"), "Execution changed after dispatch")
    request = read(episode / "request.json")
    plan = read(episode / "plan.json")
    result = read(episode / "summary.json")
    check(all(request[k] == v for k, v in bind(cloud).items()) and
          digest(episode / "request.json") == plan["request_sha256"] and
          digest(episode / "plan.json") == score["plan_sha256"] == result["plan_sha256"] ==
          read(episode / "started.json")["plan_sha256"] and
          digest(episode / "summary.json") == score["summary_sha256"], "Broken plan binding")
    check(plan["decision"] == result["decision"] == decision and
          plan["observation"] == result["observation"] and
          plan["observation"]["joint_overrides"] == read(head)["initial_joint_overrides"] and
          result["executor_sha256"] == plan["executor_sha256"] == score["executor_sha256"],
          "Execution differs from plan")
    check(len(result["items"]) == 4 and len(plan["jobs"]) == 4, "Missing block")
    for job, expected in zip(plan["jobs"], request["jobs"]):
        item = result["items"][job["id"]]
        check(all(job[k] == v for k, v in expected.items()) and
              item["requested_bin"] == item["landed_bin"] == job["bin"] and
              all(item[k] for k in ("measured_pick", "held_to_bin", "stable", "on_floor",
                                    "released", "placed", "transported")), "Invalid block transfer")
    restore = result["restoration"]
    check(restore["at_home_step"] == 602 and not restore["block_contact"] and
          max(restore["max_xyz_error_m"], result["initial_xyz_error_m"]) <= .001 and
          result["steps"] == score["steps"] == 14120 and result["hz"] == score["hz"] == 240 and
          result["simulation_s"] == result["steps"] / result["hz"] and
          score["task_success"] and result["home"] and result["passed"] and
          result["physical_robot_commands"] == reply["hardware_commands"] == 0 and
          not result["visual_closed_loop"], "Invalid reset, timing or completion")
    return decision


def verify_native(root=ARCHIVE):
    rgb = verify_capture(root / "run03")
    return {task: verify_trial(root, task, rgb) for task in handoff.TASKS}
