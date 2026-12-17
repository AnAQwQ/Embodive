"""Render the original G1 A trace and offset pair 00 from the Linux archive.

Uses g1_movie.Scene for measured USD transforms, not an online sensor.
No commands are sent to a simulator, model or robot. Requires the full
results tree, not just the portable summaries in evidence/.
"""
import argparse
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image, ImageDraw

from .cloud_movie import COLOURS, digest, load_trial
from experiments.g1.g1_movie import Scene, read_run, require, FPS, INK, MINT, MUTED, PAPER, font, ortho

SIZE = (1280, 720)
BRIGHT = "#ffffff"
DIVIDER = "#426163"
HEAD = "/G1/head_link2/Head_Camera"
WRISTS = {"l": "/G1/gripper_l_base_link/Left_Camera",
          "r": "/G1/gripper_r_base_link/Right_Camera"}


def write(d, x, y, text, size=17, fill=PAPER, face="regular", right=False):
    d.text((x, y), text, fill=fill, font=font(size, face), anchor="rm" if right else "lm")


def title(d, name, caption):
    write(d, 24, 33, "Embodive", 27, MINT, "bold")
    d.line((203, 20, 203, 47), DIVIDER, width=2)
    write(d, 227, 33, name, 24, PAPER, "bold")
    write(d, 1256, 33, caption, 17, MINT, "mono", True)


def encode(frames, dest):
    dest.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=dest.parent) as tmp:
        out = Path(tmp) / dest.name
        cmd = ["ffmpeg", "-nostdin", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", "1280x720", "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v",
               "libx264", "-preset", "medium", "-threads", "4", "-g", "60", "-crf", "18",
               "-maxrate", "1100k", "-bufsize", "2200k", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(out)]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i, image in enumerate(frames, 1):
                require(image.size == SIZE and image.mode == "RGB", "invalid frame")
                proc.stdin.write(image.tobytes())
                if i % 240 == 0:
                    print(dest.name, i, flush=True)
        require(proc.returncode == 0, "video encoding failed")
        out.replace(dest)
    print(dest, i, "frames", digest(dest), flush=True)


def mounted(scene, path, index, rect):
    camera = scene.geom.Camera(scene.stage.GetPrimAtPath(path)).GetCamera(index)
    require(abs(camera.aspectRatio - rect[2] / rect[3]) < .003, "camera aperture changed")
    frustum = camera.frustum
    # Gf operates on row vectors. The OpenGL shader uses column vectors.
    vp = np.asarray(frustum.ComputeViewMatrix() * frustum.ComputeProjectionMatrix()).T
    return vp, tuple(frustum.GetPosition()), rect


def head_frames(results):
    trial = load_trial(results, "a")
    rows, plan, summary = trial["rows"], trial["plan"], trial["summary"]
    require(summary["hz"] == 240 and abs(len(rows)/FPS-summary["simulation_s"]) < 1/FPS,
            "unexpected clock")
    settled = next(r for r in reversed(rows) if r["phase"] == "initial_settle")
    scene = Scene(trial["path"], plan, rows, 1.)
    overview = scene.cameras[0]
    head, wrist, full = (24, 66, 804, 506), (840, 66, 416, 236), (840, 312, 416, 260)
    view, eye, (_, _, w, h) = overview
    view = view.copy()
    view[0] *= (w / h) / (full[2] / full[3])
    bins = dict(zip(plan["labels"], ("Center", "Left", "Right")))
    base = Image.new("RGB", SIZE, INK)
    title(ImageDraw.Draw(base), "G1   /   Four blocks, three bins", "USD REPLAY   /   240 Hz PHYSX   /   1×")
    try:
        for i, row in enumerate(rows):
            hand, item = row["hand"], row["item"]
            scene.cameras = [mounted(scene, HEAD, i, head), mounted(scene, WRISTS[hand], i, wrist),
                             (view, eye, full)]
            render = scene.render(i, row)
            image = base.copy()
            d = ImageDraw.Draw(image)
            arm = "Left" if hand == "l" else "Right"
            for rect, label in ((head, "Head"), (wrist, arm+" wrist"), (full, "External")):
                x, y, w, h = rect
                image.paste(render.crop((x, y, x+w, y+h)), (x, y))
                width = d.textlength(label, font=font(16, "bold"))
                d.rounded_rectangle((x+10, y+10, x+width+30, y+39), 5, fill=INK)
                write(d, x+20, y+24, label, 16, BRIGHT, "bold")
            color = trial["colors"][item]
            target = bins[summary["items"][item]["requested_bin"]]
            lift = 1000 * (row["scene"][item][2] - settled["scene"][item][2])
            d.rectangle((24, 584, 1255, 587), DIVIDER)
            d.rectangle((24, 584, 24+round(1231*(i+1)/len(rows)), 587), MINT)
            stats = [(24, "BLOCK / BIN", color.title()+"  →  "+target),
                     (333, "PHASE", row["phase"].replace("_", " ").capitalize()),
                     (601, "TWO-PAD CONTACT", "Yes" if row["both"] else "No"),
                     (860, "LIFT FROM REST", f"{lift:+.1f} mm"),
                     (1090, "SIM CLOCK", f"{row['t']:.2f} s")]
            for x, key, value in stats:
                write(d, x, 612, key, 15, MUTED, "mono")
                if x == 24:
                    d.rounded_rectangle((x, 632, x+20, 652), 4, fill=COLOURS[color])
                    x += 31
                write(d, x, 642, value, 22, MINT if value == "Yes" else BRIGHT, "bold")
            d.line((24, 669, 1255, 669), DIVIDER)
            write(d, 24, 694, f"Rule A    /    Skydive   {trial['raw']}    /    {trial['reply_s']:.3f} s to reply",
                  16, MINT, "mono")
            write(d, 1256, 694, "Offline views of the recorded motion   ·   4/4 placed", 17, PAPER, right=True)
            yield image
    finally:
        scene.ctx.release()


def offset_frames(results):
    root = results / "offset_eval01"
    records = json.loads((root / "results.json").read_bytes())["records"][0]
    require(json.loads((root / "protocol.json").read_bytes())["shifts_mm"][0] == [16]*4,
            "expected the +16 mm case")
    runs = []
    for j, mode in enumerate(("fixed", "rgb")):
        path = root / "pair_00" / mode / "results" / "episode"
        for name, key in (("plan.json", "plan_sha256"), ("steps.jsonl", "trace_sha256")):
            require(digest(path / name) == records[j][key], "offset evidence changed")
        plan, summary, rows, _ = read_run(path)
        require(summary["transported"] == records[j]["transported"] == 3+j and
                summary["items"]["4"]["on_floor"] == bool(j) and
                summary["items"]["4"]["held_to_bin"] and summary["home"], "unexpected outcome")
        runs.append((path, plan, summary, rows))
    left, right = [run[3] for run in runs]
    first = next(i for i, row in enumerate(left) if row["item"] == "4")
    require(len(left) == len(right) and all(a["t"] == b["t"] and
            a["item"] == b["item"] == "4" for a, b in zip(left[first:], right[first:])),
            "unaligned final transfers")
    size = (608, 394)
    center = np.array([.012, -.115, .838])
    eye = center + [1., -.07, .54]
    camera = ortho(eye, center, .335, size[0]/size[1]), tuple(eye), (0, 0, *size)
    # Release one EGL context before starting the next. Save the left
    # panels losslessly so both sides have exactly the same timestamps.
    with TemporaryDirectory() as tmp:
        for j, (path, plan, summary, rows) in enumerate(runs):
            scene = Scene(path, plan, rows, 1.)
            scene.cameras = [camera]
            try:
                for i in range(first, len(rows)):
                    crop = scene.render(i, rows[i]).crop((0, 0, *size))
                    p = Path(tmp) / f"{i}.bmp"
                    if not j:
                        crop.save(p)
                        continue
                    with Image.open(p) as fixed:
                        last = fixed.copy(), crop
                    yield comparison(last, [left[i], right[i]], runs, False)
            finally:
                scene.ctx.release()
        final = comparison(last, [left[-1], right[-1]], runs, True)
        for _ in range(3*FPS):
            yield final


def comparison(views, rows, runs, hold):
    frame = Image.new("RGB", SIZE, INK)
    d = ImageDraw.Draw(frame)
    title(d, "G1   /   A 16 mm shift", "OFFSET 00   /   SIMULATION REPLAY   /   1×")
    write(d, 24, 85, "Both grasps lift the yellow block. Watch where it lands in the blue bin.", 22)
    for j, (view, row, run) in enumerate(zip(views, rows, runs)):
        x = (24, 648)[j]
        d.rectangle((x, 120, x+607, 622), PAPER)
        write(d, x+15, 146, ("Fixed grasp", "Single-frame RGB correction")[j], 22, INK, "bold")
        frame.paste(view, (x, 170))
        value = ("Stacked on teal", "On the bin floor")[j] if hold else row["phase"].replace("_", " ").capitalize()
        floor_z = run[1]["deck_z"] + .005 + run[1]["size_m"][2]/2
        delta = 1000*(row["scene"]["4"][2]-floor_z)
        write(d, x+15, 593, value, 20, INK, "bold")
        write(d, x+591, 593, f"{delta:+.1f} mm", 20, INK, "mono", True)
        if hold:
            write(d, x+588, 146, f"{run[2]['transported']}/4 placed", 19, INK, right=True)
    stamp = "FINAL HOLD" if hold else f"SIM {rows[0]['t']:.2f} s"
    write(d, 24, 651, stamp+"    /    PICK 4 OF 4", 17, MINT, "mono")
    write(d, 1256, 651, "Height relative to the target resting position", 17, MUTED, right=True)
    d.line((24, 673, 1255, 673), DIVIDER)
    write(d, 24, 695, "The block must rest within 4 mm of the bin floor. A stack fails the test.", 17)
    write(d, 1256, 695, "AGIBOT G1  /  ISAAC SIM 6.2", 16, MUTED, "mono", True)
    return frame


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["head", "offset"])
    parser.add_argument("--results", type=Path, default=Path("results"))
    parser.add_argument("--output", type=Path, default=Path("media"))
    args = parser.parse_args()
    producer = head_frames if args.mode == "head" else offset_frames
    encode(producer(args.results), args.output / f"g1_{args.mode}.mp4")
