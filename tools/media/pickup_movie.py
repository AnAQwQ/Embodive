"""Offline X5 development trial. Run python -m tools.media.pickup_movie with Pillow and ffmpeg.

Only four head images were archived. The photographs change by hard cut.
The 25 Hz traces are recorded feedback, never planned or interpolated motion.
"""

from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import subprocess

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / "evidence"
TRIAL = EVIDENCE / "x5_anchor2" / "x5_d7"
OUTPUT = ROOT / "media" / "x5_pickup.mp4"
SIZE, HZ = (1280, 720), 25
INK, PAPER, MINT, MUTED = "#102e32", "#f7faf6", "#91e6cb", "#bdd5cf"
TEAL, RUST, RULE, SLATE = "#007868", "#b04d1d", "#d5e0dc", "#42615f"
PHOTOS = ("head.png", "close_head.jpg", "test_lift_head.jpg", "end.jpg")
CAPTIONS = ("Reset view", "Gripper closed", "Test lift", "Lift complete")


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(file):
    return json.loads(file.read_bytes())


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def records():
    summary = read(TRIAL / "summary.json")
    reply = read(EVIDENCE / "live_x5_d7" / "summary.json")
    transfer = read(TRIAL / "transfer.json")
    check(summary["layout"] == 7 and summary["task"] == "general_pickup"
          and summary["cloud_replay"] and summary["report"] == reply
          and reply["valid"] and reply["attempts"] == 1 and not reply["hardware_commands"]
          and summary["transfer"] == transfer and transfer["eligible"], "Unexpected trial or response")
    point = [round(v * limit / 999) for v, limit in zip(reply["decision"], (639, 479))]
    check(point == transfer["point"] and summary["head_sha256"] == digest(TRIAL / PHOTOS[0]),
          "Reset image or point mismatch")
    check(summary["success"] and summary["reward"] > .999 and summary["score"] == 100
          and summary["target_lift_m"] > .10, "Unexpected native outcome")
    trace = read(TRIAL / "proprio.json")
    n = len(trace)
    check(n == summary["steps"] and n / HZ == summary["simulation_s"]
          and [r["step"] for r in trace] == list(range(1, n + 1)), "Incomplete feedback")
    stages = {sample["stage"]: sample["step"] for sample in read(TRIAL / "tracking.json")}
    steps = [0, stages["close"], stages["test_lift"], stages["finished"]]
    check(0 < steps[1] < steps[2] < steps[3] == n
          and trace[steps[1]-1]["phase"] == "close"
          and trace[steps[2]-1]["phase"] == "test_lift", "Inconsistent snapshot times")
    heights = [r["tcp"][2] * 1000 for r in trace]
    openings = [r["opening"] for r in trace]
    check(all(760 <= h <= 1040 for h in heights) and all(.75 <= x <= 1.05 for x in openings),
          "Feedback outside the chart limits")
    pictures = []
    for name in PHOTOS:
        with Image.open(TRIAL / name) as im:
            check(im.size == (640, 480), f"Wrong image size for {name}")
            pictures.append(im.convert("RGB"))
    return summary, steps, pictures, heights, openings


@lru_cache(None)
def font(size, face):
    """Use fonts shipped with Windows, Linux or macOS. Never fetch a font."""
    choices = {
        "regular": ("segoeui.ttf", "DejaVuSans.ttf", "Arial.ttf"),
        "bold": ("segoeuib.ttf", "DejaVuSans-Bold.ttf", "Arial Bold.ttf"),
        "mono": ("consola.ttf", "DejaVuSansMono.ttf", "Courier New.ttf"),
    }[face]
    folders = (Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts",
               Path("/usr/share/fonts/truetype/dejavu"), Path("/System/Library/Fonts/Supplemental"),
               Path("/Library/Fonts"))
    for folder in folders:
        for name in choices:
            path = folder / name
            if path.is_file():
                return ImageFont.truetype(str(path), size)
    return ImageFont.load_default(size=size)


def text(d, x, y, label, size, color=INK, face="regular", anchor="lm", width=None):
    if width:
        while size > 12 and d.textlength(label, font=font(size, face)) > width:
            size -= 1
    d.text((x, y), label, fill=color, font=font(size, face), anchor=anchor)


def template(summary):
    im = Image.new("RGB", SIZE, INK)
    d = ImageDraw.Draw(im)
    d.rectangle((27, 25, 56, 30), fill=MINT)
    d.polygon([(27, 35), (33, 35), (33, 41), (42, 48), (50, 41), (50, 35),
               (56, 35), (56, 44), (42, 55), (27, 44)], fill=MINT)
    d.ellipse((39, 35, 45, 41), fill="#ffae84")
    text(d, 70, 39, "Embodive", 26, MINT, "bold", width=147)
    d.line((227, 22, 227, 56), fill="#496968", width=2)
    text(d, 250, 39, "ARX X5   /   Power bank pickup", 29, PAPER, "bold", width=520)
    text(d, 1252, 39, "SIMULATION   /   DEVELOPMENT TRIAL", 19, MINT, "mono", "rm")
    d.line((28, 71, 1252, 71), fill="#496968")
    text(d, 28, 95, summary["instruction"], 21, PAPER, width=730)
    text(d, 1252, 95, "RoboDojo   /   General Pickup   /   Layout 7", 18, MUTED, anchor="rm")
    d.rounded_rectangle((28, 122, 667, 655), 11, fill="#204349")
    d.rounded_rectangle((688, 122, 1251, 655), 11, fill=PAPER)
    text(d, 710, 151, "ARM FEEDBACK   /   25 Hz", 18, TEAL, "mono")
    d.line((710, 176, 1229, 176), fill=RULE)
    text(d, 710, 201, "Tool center height", 21, INK, "bold")
    text(d, 710, 350, "Gripper opening", 21, INK, "bold")
    text(d, 710, 505, "Normalized opening", 15, SLATE)
    text(d, 1229, 505, "Simulation time (s)", 15, SLATE, anchor="rm")
    d.line((710, 524, 1229, 524), fill=RULE)
    text(d, 28, 687, "Four snapshots only   ·   No continuous RGB video", 18, MINT, "bold", width=584)
    text(d, 1252, 687, "One Skydive point from a prior run   ·   Local motion control", 18,
         MUTED, anchor="rm", width=620)
    return im


class Plot:
    """Static context in gray, with a solid trace through the current sample."""

    def __init__(self, base, values, top, limits, labels, color, decimals):
        self.color, self.y, self.n = color, top, len(values)
        self.w, self.h = 463, 102
        low, high = limits
        def xy(index, value):
            return (4 + self.w*index/self.n, 4 + self.h*(high-value)/(high-low))
        self.points = [xy(i, v) for i, v in enumerate(values, start=1)]
        self.chart = Image.new("RGB", (3*(self.w+9), 3*(self.h+9)), PAPER)
        d, canvas = ImageDraw.Draw(self.chart), ImageDraw.Draw(base)
        for tick in labels:
            _, y = xy(0, tick)
            d.line((12, 3*y, 3*(self.w+4), 3*y), fill=RULE, width=3)
            text(canvas, 747, top+y, f"{tick:.{decimals}f}", 15, SLATE, "mono", "rm")
        for tick in (0, 1, 2, 3, self.n/HZ):
            x, _ = xy(tick*HZ, low)
            d.line((3*x, 12, 3*x, 3*(self.h+4)), fill="#e4ebe6", width=3)
            if decimals:
                text(canvas, 758+x, 483, f"{tick:g}", 15, SLATE, "mono", "mm")
        self.path = [(round(3*x), round(3*y)) for x, y in self.points]
        d.line(self.path, fill="#aebfbb", width=8, joint="curve")

    def draw(self, image, step):
        graph = self.chart.copy()
        if step:
            d = ImageDraw.Draw(graph)
            x, y = self.path[step-1]
            d.line((x, 12, x, 3*(self.h+4)), fill="#879c98", width=4)
            d.line(self.path[:step], fill=self.color, width=11, joint="curve")
            d.ellipse((x-12, y-12, x+12, y+12), fill=self.color, outline=PAPER, width=3)
        image.paste(graph.resize((self.w+9, self.h+9), Image.Resampling.LANCZOS), (758, self.y))


def draw_point(d, point):
    # Annotate only the reset view. The target pixel is not tracked in later images.
    x, y = 28 + point[0], 122 + point[1]
    for r, shade, width in ((25, INK, 5), (25, MINT, 3), (3, MINT, 3)):
        d.ellipse((x-r, y-r, x+r, y+r), outline=shade, width=width)
    d.line([(x-18, y-18), (x-70, y-70)], fill=MINT, width=2)
    d.rounded_rectangle((x-207, y-107, x-39, y-68), 6, fill=INK)
    text(d, x-123, y-88, "Reused point", 18, MINT, "bold", "mm")


def notes(d, stage, summary, heights, steps):
    if stage == 3:
        for x, label, value in (
            (710, "OBJECT LIFT", f'{summary["target_lift_m"]*1000:.1f} mm'),
            (905, "SIM TIME", f'{summary["simulation_s"]:.2f} s'),
            (1064, "NATIVE SCORE", f'{summary["score"]:g} / 100'),
        ):
            text(d, x, 553, label, 17, SLATE, "mono")
            text(d, x, 597, value, 28, TEAL, "bold", width=162)
        text(d, 710, 633, "The power bank cleared the 100 mm goal.", 18, INK, width=515)
        return
    u, v = summary["transfer"]["point"]
    dz = heights[steps[2]-1] - heights[steps[1]-1]
    a, b = summary["report"]["decision"]
    story = (
        ("Locating the power bank", f"Skydive returned ({a}, {b}) on a 0–999 scale.",
         f"The controller reused pixel ({u}, {v}) after reset."),
        ("Grasping the target", "The left gripper closed around the power bank.",
         "The controller then commanded a short test lift."),
        ("Checking the lift", f"The tool center rose {dz:.1f} mm from the closed position.",
         "Object lift was scored at the end of the trial."),
    )
    heading, line1, line2 = story[stage]
    text(d, 710, 557, heading, 23, TEAL, "bold", width=515)
    text(d, 710, 595, line1, 18, INK, width=515)
    text(d, 710, 625, line2, 18, INK, width=515)


def frames(record):
    summary, steps, photos, heights, openings = record
    base = template(summary)
    tool = Plot(base, heights, 217, (760, 1040), (780, 900, 1020), TEAL, 0)
    grip = Plot(base, openings, 362, (.75, 1.05), (.8, .9, 1.), RUST, 2)
    for step in range(len(heights)+1):
        stage = max(i for i, s in enumerate(steps) if s <= step)
        image = base.copy()
        image.paste(photos[stage], (28, 122))
        d = ImageDraw.Draw(image)
        if stage == 0:
            draw_point(d, summary["transfer"]["point"])
        text(d, 46, 628, f"SNAPSHOT {stage+1}/4", 17, MINT, "mono")
        text(d, 210, 628, CAPTIONS[stage], 20, PAPER, "bold")
        text(d, 648, 628, f"{steps[stage]/HZ:.2f} s", 19, PAPER, "mono", "rm")
        text(d, 1229, 151, f"Step {step:03d}   /   {step/HZ:.2f} s", 18, INK, "mono", "rm")
        tool.draw(image, step)
        grip.draw(image, step)
        height = f"{heights[step-1]:.1f} mm" if step else "World Z (mm)"
        opening = f"{openings[step-1]:.3f}" if step else "0 to 1"
        text(d, 1229, 201, height, 20, TEAL, "mono", "rm")
        text(d, 1229, 350, opening, 20, RUST, "mono", "rm")
        notes(d, stage, summary, heights, steps)
        # The trace advances at 25 samples per second with reading pauses at
        # the four captures. No fake telemetry sample is inserted at step 0.
        count = 1
        if step in steps:
            start = step/HZ + stage*2
            print(f"Snapshot {stage+1}   video {start:.2f} s   simulation {step/HZ:.2f} s")
            count = 90 if stage == 3 else 1 + 2*HZ
        data = image.tobytes()
        for _ in range(count):
            yield data


def main():
    record = records()
    keyframes = ",".join(f"{step/HZ + i*2:.2f}" for i, step in enumerate(record[1]))
    stream = frames(record)
    first = next(stream)  # Validate the archive before opening the destination.
    cmd = [
        "ffmpeg", "-v", "error", "-nostdin", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", "1280x720", "-framerate", str(HZ), "-i", "pipe:0", "-an", "-c:v", "libx264",
        "-threads", "4", "-preset", "medium", "-crf", "17", "-maxrate", "920k",
        "-bufsize", "1300k", "-force_key_frames", keyframes, "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(OUTPUT),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:
        ff.stdin.write(first)
        for frame in stream:
            ff.stdin.write(frame)
        ff.stdin.close()
    if ff.returncode:
        raise subprocess.CalledProcessError(ff.returncode, cmd)
    print(OUTPUT, OUTPUT.stat().st_size, digest(OUTPUT))


if __name__ == "__main__":
    main()
