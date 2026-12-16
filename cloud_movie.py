"""Offline comparison of two recorded cloud assignments and G1 simulation traces.

Run from G1-Bridge using ../G1-GenieSim/.probe/bin/python -B cloud_movie.py.
Use --ends-only for three clean final RGB frames. No model or simulator calls.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import zlib

from PIL import Image, ImageDraw

if __package__:
    from .g1_movie import Scene, read_run, require, font, FPS, INK, MINT, MUTED, PAPER
else:
    from g1_movie import Scene, read_run, require, font, FPS, INK, MINT, MUTED, PAPER


RUNS = {"a": "exec_g1_color_a", "b": "exec_g1_color_b", "open": "bins_open"}
WIDTH, HEIGHT = 1280, 720
PANEL = (608, 342)
SPEED = 3
INTRO, HOLD = FPS, int(1.7*FPS)
COLOURS = {"teal": "#36b4cb", "purple": "#ab87ef", "yellow": "#ffd448", "orange": "#ff804a"}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_trial(results, name):
    """Verify the image, raw response, ID mapping, plan and executed trace."""
    task = "g1_color_" + name
    cloud, run = results / ("live_" + task), results / RUNS[name]
    pre = json.loads((cloud / "precommit.json").read_bytes())
    reply = json.loads((cloud / "summary.json").read_bytes())
    report = json.loads((cloud / "physics.json").read_bytes())
    require(pre["task"] == reply["task"] == report["task"] == task, "Trial ID mismatch")
    require(report["task_success"] and report["physical"] and report["semantic"]
            and report["transported"] == 4 and report["max_reset_error_m"] <= .001,
            f"{task} did not meet the predeclared checks")
    require(reply["attempts"] == 1 and reply["hardware_commands"] == 0 and reply["valid"]
            and reply["status"] == "received" and reply["semantically_correct"], "Unverified first reply")
    for key, file in (("plan_sha256", "plan.json"), ("summary_sha256", "summary.json"),
                      ("trace_sha256", "steps.jsonl")):
        require(report[key] == digest(run / file), f"{task} {file} changed")
    plan, summary, rows, _ = read_run(run)
    require(plan["source_summary_sha256"] == digest(cloud / "summary.json") and
            plan["precommit_sha256"] == reply["precommit_sha256"] == digest(cloud / "precommit.json"),
            f"{task} preparation or response changed")
    require(summary["physical_completed"] and summary["home"] and summary["transported"] == 4
            and not plan["counterfactual"] and not plan["open_control"], "Incomplete motion or control run")
    with Image.open(cloud / "input.png") as source:
        rgb = source.convert("RGB")
    require(hashlib.sha256(rgb.tobytes()).hexdigest() == pre["rgb_sha256"], "Input RGB changed")
    raw = reply["raw_action"]
    require(sorted(raw.replace("|", "")) == list("1234") and len(raw.split("|")) == 3,
            "Unexpected first response")
    decoded = "|".join("".join(pre["view"][int(i)-1] for i in group) for group in raw.split("|"))
    require(decoded == plan["decision"] == reply["decision"] == report["decision"], "Response mapping mismatch")
    # These are semantic slot aliases. The first group lands in the centre
    # (blue), the second on the left (green), the third on the right (orange).
    spatial = [slot for _, slot in sorted(zip(plan["bin_centers"], plan["labels"]), key=lambda p: -p[0][1])]
    require(spatial == [pre["slots"][i] for i in (1, 0, 2)], "Bin order changed")
    groups = []
    for slot, ids in zip(pre["slots"], decoded.split("|")):
        require(sorted(ids) == pre["expected"][slot] and
                all(summary["items"][k]["transported"] and summary["items"][k]["landed_bin"] == slot for k in ids),
                "Assignment disagrees with measured bin")
        groups.append(set(pre["colors"][k] for k in ids))
    prefix = "Sort the blocks into three groups in this exact color order: "
    instruction = pre["prompt"].split(prefix, 1)[1].split(".", 1)[0]
    require([set(g.split(" and ")) for g in instruction.split(" / ")] == groups, "Prompt mismatch")
    print(name, instruction, raw, "transported", summary["transported"], "home", summary["home"], flush=True)
    return dict(name=name.upper(), path=run, plan=plan, rows=rows, raw=raw, instruction=instruction,
                view=[pre["colors"][k] for k in pre["view"]], colors=pre["colors"], summary=summary,
                reply_s=reply["first_rgb_to_response_s"],
                rgb_sha256=pre["rgb_sha256"], input=rgb.resize(PANEL, Image.Resampling.LANCZOS))


def export_ends(results, destination):
    """Use the last sampled USD transform and its exact matching physics row."""
    destination.mkdir(parents=True, exist_ok=True)
    for name, folder in RUNS.items():
        run = results / folder
        plan, summary, rows, _ = read_run(run)
        require(plan["open_control"] == (name == "open"), f"Unexpected control mode: {folder}")
        scene = Scene(run, plan, rows, 1.)
        try:
            rgb = scene.render(len(rows)-1, rows[-1], clean=True)
            require(rgb.mode == "RGB" and rgb.size == (960, 540), "Unexpected clean camera frame")
            output = destination / f"end_{name}.jpg"
            rgb.save(output, quality=95, subsampling=0)
            print(output, digest(output), f'capture {rows[-1]["t"]:.5f}/{summary["simulation_s"]:.5f} s',
                  flush=True)
        finally:
            scene.ctx.release()


def frames(trial, count):
    """Render at 3x. Clamp only the shorter run at its last captured pose."""
    scene = Scene(trial["path"], trial["plan"], trial["rows"], 1.)
    try:
        for i in range(count):
            index = min(SPEED*i, len(trial["rows"])-1)
            row = trial["rows"][index]
            frame = scene.render(index, row, clean=True)
            if i % 150 == 0:
                print(trial["name"], i, "/", count, flush=True)
            yield frame.resize(PANEL, Image.Resampling.LANCZOS)
    finally:
        scene.ctx.release()


def _text(draw, x, y, caption, size=18, colour=INK, face="regular", anchor="lm"):
    draw.text((x, y), caption, fill=colour, font=font(size, face), anchor=anchor)


def _label(draw, x, y, caption, colour=MUTED):
    _text(draw, x, y, caption, 15, colour, "mono")


def template(trials):
    """Shared captions keep the two commands and verbatim replies in view."""
    image = Image.new("RGB", (WIDTH, HEIGHT), INK)
    d = ImageDraw.Draw(image)
    _text(d, 24, 37, "Embodive", 26, MINT, "bold")
    d.line((186, 20, 186, 54), fill="#557878", width=2)
    _text(d, 209, 37, "Same image, different instructions", 28, PAPER, "bold")
    _text(d, 1255, 37, "AGIBOT G1   /   PHYSX SIMULATION   /   3×", 17, MINT, "mono", "rm")
    d.line((24, 71, 1256, 71), fill="#3b595c")
    _label(d, 24, 98, "LEFT TO RIGHT")
    for i, colour in enumerate(trials[0]["view"]):
        x = 169 + i*119
        d.ellipse((x, 90, x+15, 105), fill=COLOURS[colour])
        _text(d, x+24, 98, f"{i+1} {colour}", 17, PAPER)
    _label(d, 692, 98, "GROUP ORDER")
    _text(d, 819, 98, "Centre (blue)  /  Left (green)  /  Right (orange)", 18, PAPER)
    for x, trial in zip((24, 648), trials):
        d.rounded_rectangle((x, 129, x+607, 626), radius=12, fill=PAPER)
        d.rounded_rectangle((x+15, 144, x+49, 178), radius=6, fill=INK)
        _text(d, x+32, 161, trial["name"], 21, MINT, "bold", "mm")
        _text(d, x+65, 160, trial["instruction"].capitalize(), 23, INK, "bold")
        _text(d, x+16, 203, "Skydive first reply", 17, "#385858")
        _text(d, x+199, 202, trial["raw"], 23, "#00675e", "mono")
        _text(d, x+592, 202, f'{trial["reply_s"]:.3f} s from RGB', 16, "#466562", "mono", "rm")
    _text(d, 24, 661, "One cloud prompt per run", 20, MINT, "bold")
    _text(d, 352, 661, "Skydive selected the groups. Local IK used calibrated pick and bin locations.",
          19, PAPER)
    _text(d, 24, 695, "Recorded simulation   ·   No hardware commands", 16, MUTED)
    _text(d, 1255, 695, "240 Hz physics   /   30 fps replay", 16, MUTED, "mono", "rm")
    return image


def compose(base, trials, images, number=None, final=False):
    frame = base.copy()
    draw = ImageDraw.Draw(frame)
    for x, trial, rgb in zip((24, 648), trials, images):
        frame.paste(rgb, (x, 226))
        rows = trial["rows"]
        if number is None:
            status, clock, progress = "Same input image sent to Skydive", "INPUT", 0.
        elif final:
            status = "4 of 4 placed   ·   Both arms home"
            clock, progress = "FINAL", 1.
        else:
            row = rows[min(number*SPEED, len(rows)-1)]
            colour = trial["colors"][row["item"]]
            position = trial["view"].index(colour)+1
            hand = {"l": "Left", "r": "Right"}[row["hand"]]
            phase = row["phase"].replace("_", " ")
            status = f"{hand} arm   /   {position} {colour}   /   {phase}"
            if phase in ("initial settle", "final settle"):
                status = "Scene settling" if phase == "initial settle" else "Final settling"
            clock = f'{row["t"]:.2f} s'
            progress = row["t"]/trial["summary"]["simulation_s"]
        draw.rectangle((x, 568, x+607, 572), fill="#cfddda")
        if progress:
            draw.rectangle((x, 568, x+round(progress*607), 572), fill="#008573")
        _text(draw, x+16, 599, status, 18, INK, "bold" if final else "regular")
        _text(draw, x+592, 599, clock, 17, "#007368", "mono", "rm")
    return frame.tobytes()


def render_movie(results, destination):
    trials = [load_trial(results, name) for name in ("a", "b")]
    a, b = trials
    require(a["rgb_sha256"] == b["rgb_sha256"] and a["view"] == b["view"] and
            a["instruction"] != b["instruction"] and a["raw"] != b["raw"], "Bad comparison pair")
    require(all(t["summary"]["hz"] == 240 for t in trials), "Unexpected physics rate")
    require(a["view"] == ["teal", "purple", "yellow", "orange"], "Unexpected input order")
    count = (max(len(t["rows"]) for t in trials)-2)//SPEED + 2
    seconds = (INTRO + count + HOLD)/FPS
    # Keep only one active EGL context. Cache the first panel losslessly,
    # and stream the second straight to ffmpeg with its time-matched partner.
    first = [zlib.compress(im.tobytes(), 1) for im in frames(a, count)]
    base = template(trials)
    destination.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination) as temp:
        target = Path(temp) / "cloud_g1.mp4"
        rate = int(8*1880/(seconds+2))
        command = [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
            "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", "1280x720",
            "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264", "-threads", "4",
            "-preset", "medium", "-crf", "17", "-maxrate", f"{rate}k", "-bufsize", f"{2*rate}k",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(target),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as ff:
            still = compose(base, trials, (a["input"], b["input"]))
            for _ in range(INTRO):
                ff.stdin.write(still)
            for number, second in enumerate(frames(b, count)):
                pair = (Image.frombytes("RGB", PANEL, zlib.decompress(first[number])), second)
                ff.stdin.write(compose(base, trials, pair, number))
            still = compose(base, trials, pair, count-1, final=True)
            for _ in range(HOLD):
                ff.stdin.write(still)
            ff.stdin.close()
        if ff.returncode:
            raise subprocess.CalledProcessError(ff.returncode, command)
        output = target.replace(destination / target.name)
        print(output, output.stat().st_size, digest(output), f"{seconds:.3f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=Path("results"))
    parser.add_argument("--output", type=Path, default=Path("media"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--ends-only", action="store_true")
    mode.add_argument("--video-only", action="store_true")
    args = parser.parse_args()
    if not args.video_only:
        export_ends(args.results, args.output)
    if not args.ends_only:
        render_movie(args.results, args.output)


if __name__ == "__main__":
    main()
