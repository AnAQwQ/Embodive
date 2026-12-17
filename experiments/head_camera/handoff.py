"""Bind one fixed native RTX capture to two scoped, text-only simulation tasks."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal

from PIL import Image


PNG = "5da19ca1631da54f4a5eeec7200e3196c084badc496c79427351078247d595bf"
RGB = "084f6782fd3a6037c9b4ba90d01702251da750cded113ad111e3de61d202ee7c"
TASKS = ("g1_color_a", "g1_color_b")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def canvas(capture):
    meta = json.loads((capture / "summary.json").read_bytes())
    path = capture / "head.png"
    if (not meta["simulation_only"] or not meta["success"] or
            meta["camera_path"] != "/G1/head_link2/Head_Camera" or
            meta["files"]["head.png"] != PNG or meta["stats"]["rgb_sha256"] != RGB or
            digest(path.read_bytes()) != PNG):
        raise ValueError("Expected the reviewed G1 RTX capture")
    if not meta["captures"] or any(
            cap[edge][key] != meta["clock"][key] for cap in meta["captures"]
            for edge in ("before", "after") for key in ("physics_s", "timeline_s", "physics_steps")):
        raise ValueError("The simulation clock advanced during capture")
    with Image.open(path) as image:
        if image.size != (1280, 800) or image.mode != "RGB" or digest(image.tobytes()) != RGB:
            raise ValueError("RGB mismatch")
        result = Image.new("RGB", (1280, 720))
        result.paste(image.resize((1152, 720), Image.Resampling.LANCZOS), (64, 0))
    return result


def freeze(capture, dest):
    from real_batch import contract, dump
    image = canvas(capture)
    dest.mkdir(exist_ok=False)
    records = []
    for task in TASKS:
        out = dest / task
        out.mkdir()
        _, pre = contract(task)
        pre.update(original_size=[1280, 800], image_sha256=PNG, native_rgb_sha256=RGB,
                   rgb_sha256=digest(image.tobytes()), transform="1152x720, black 64px sides",
                   scoring="Single RTX still, first ready text, no retries.")
        image.save(out / "input.png")
        records.append((out, dump(out / "precommit.json", pre)))
    return records


def run(home, capture, records):
    from real_batch import receive, dump, parse_partition
    from run_cloud import workspace
    for out, binding in records:
        body = (out / "precommit.json").read_bytes()
        pre = json.loads(body)
        image = canvas(capture)
        if digest(body) != binding or digest(image.tobytes()) != pre["rgb_sha256"]:
            raise ValueError("Trial changed")
        dump(out / "started.json", dict(precommit_sha256=binding))
        with workspace(home) as work:
            text, result = receive(home, Path(work), image, pre)
        decision = parse_partition(text)
        result.update(task=pre["task"], precommit_sha256=binding, transport="Freefall v0.7.0",
                      attempts=1, hardware_commands=0, decision=decision,
                      valid=decision is not None, raw_action=text if decision else None)
        if decision:
            result["semantically_correct"] = all(
                sorted(g) == pre["expected"][s] for s, g in zip(pre["slots"], decision.split("|")))
        dump(out / "summary.json", result)
        print("RESULT", pre["task"], result["status"], result.get("semantically_correct"), flush=True)


def main():
    import run_cloud
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("capture", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--live", action="store_true")
    args = ap.parse_args()
    os.umask(0o077)
    records = freeze(args.capture, args.output)
    if not args.live:
        return

    def interrupt(*_):
        raise TimeoutError("Temporary session closed")

    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM, signal.SIGALRM):
        signal.signal(sig, interrupt)
    with run_cloud.workspace("/dev/shm") as home:
        run_cloud.preflight(home)
        signal.alarm(600)
        try:
            run_cloud.login(home)
            print("LOGIN_VERIFIED", flush=True)
            signal.alarm(120)
            run(home, args.capture, records)
        finally:
            signal.alarm(0)
    print("SESSION_CLOSED", flush=True)


if __name__ == "__main__":
    main()
