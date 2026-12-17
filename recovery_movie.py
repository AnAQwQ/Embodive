"""Render one paired G1 retry from recorded USD and PhysX data only.

    python -B recovery_movie.py results/recovery_eval1 0 2 media/retry.mp4

The two clocks start at the first command for the selected block. Planning
pauses are absent from simulation time. No poses or contact states are interpolated.
"""

import argparse
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import zlib

from PIL import Image, ImageDraw

if __package__:
    from .g1_movie import Scene, read_run, require, font, FPS as CAPTURE_FPS, INK, MINT, PAPER, MUTED
    from .g1_offset import SWATCHES
else:
    from g1_movie import Scene, read_run, require, font, FPS as CAPTURE_FPS, INK, MINT, PAPER, MUTED
    from g1_offset import SWATCHES


HZ, FPS, SPEED = 240, 15, 2
STRIDE = HZ // CAPTURE_FPS
PER_FRAME = HZ * SPEED // FPS
SIZE, PANEL = (1280, 720), (608, 342)
COLOUR = {"1": "Orange", "2": "Teal", "3": "Purple", "4": "Yellow"}


class Track:
    def __init__(self, suite, pair, mode, key):
        work = suite / f"{pair}_{mode}"
        self.folder = work / "results" / "episode"
        self.plan, report, self.rows, rest = read_run(self.folder)
        self.key, self.rest = key, rest[key]
        self.events = report["attempts"][key]
        self.moved = report["items"][key]["transported"]
        self.total = report["transported"]
        require(report["hz"] == HZ and STRIDE == 8, "Expected 240 Hz physics and 30 Hz captures")
        require(self.total == sum(item["transported"] for item in report["items"].values()),
                "Final transport count disagrees with the per-object scores")
        if (work / "mode.json").exists():
            require(json.loads((work / "mode.json").read_bytes()) == mode, "Incorrect retry policy")
        require(len(self.events) in (1, 2), "Expected one or two attempts")
        self.start, self.stop = self.events[0]["start"], self.events[-1]["stop"]
        for i, event in enumerate(self.events):
            require(0 <= event["start"] < event["check"] <= event["stop"] <= report["steps"]
                    and type(event["transfer"]) is bool, "Invalid grasp-check record")
            if i:
                require(not self.events[0]["transfer"] and self.events[0]["stop"] == event["start"],
                        "Unexpected gap or transfer before retry")
        # Event boundaries count completed physics steps. Capture j is the
        # result of step 8*j+1, so a valid capture has start <= 8*j < stop.
        self.first = (self.start + STRIDE - 1) // STRIDE
        self.last = (self.stop - 1) // STRIDE
        require(self.first <= self.last < len(self.rows) and
                all(self.rows[j]["item"] == key for j in range(self.first, self.last + 1)),
                "Attempt interval includes a different block or lacks USD samples")
        self.duration = self.stop - self.start
        self.frames = {}

    def index(self, elapsed):
        # Nearest recorded sample at this relative time, bounded to this item.
        j = (self.start + elapsed - 1 + STRIDE // 2) // STRIDE
        return min(self.last, max(self.first, j))

    def render(self, ticks):
        # 0.75 gives the clean view's native 960 x 540 output. Finish and
        # release this EGL context before opening the other measured stage.
        scene = Scene(self.folder, self.plan, self.rows, .75)
        try:
            for j in sorted({self.index(t) for t in ticks}):
                rgb = scene.render(j, self.rows[j], clean=True)
                panel = rgb.resize(PANEL, Image.Resampling.LANCZOS)
                self.frames[j] = zlib.compress(panel.tobytes(), 1)
        finally:
            scene.ctx.release()
        print(self.folder, len(self.frames), "measured frames", flush=True)


def text(draw, x, y, value, size, colour=INK, face="regular", anchor="lm"):
    draw.text((x, y), value, font=font(size, face), fill=colour, anchor=anchor)


def backdrop(key):
    image = Image.new("RGB", SIZE, INK)
    d = ImageDraw.Draw(image)
    text(d, 24, 39, "Embodive", 26, MINT, "bold")
    d.line((185, 22, 185, 56), fill="#547476", width=2)
    text(d, 207, 39, "Retry after a missed grasp", 29, PAPER, "bold")
    text(d, 1255, 39, "AGIBOT G1   /   SIMULATION REPLAY   /   2×", 17, MINT, "mono", "rm")
    d.line((24, 73, 1255, 73), fill="#436164")
    d.rounded_rectangle((25, 92, 44, 111), 4, fill=SWATCHES[key])
    text(d, 58, 102, f"{COLOUR[key]} block   /   ID {key}", 19, PAPER, "bold")
    text(d, 1255, 102, "The target starts away from its planned pickup position.", 19, PAPER, anchor="rm")
    for x, tag, title in ((24, "A", "Repeat the original grasp"), (648, "B", "Reobserve and replan")):
        d.rounded_rectangle((x, 133, x+607, 652), 12, fill=PAPER)
        d.rounded_rectangle((x+16, 148, x+51, 182), 6, fill=INK)
        text(d, x+33, 165, tag, 21, MINT, "bold", "mm")
        text(d, x+65, 165, title, 22, INK, "bold")
    text(d, 24, 686, "Recorded physics   ·   No live cloud or hardware commands", 17, MUTED)
    text(d, 1255, 686, "Simulation time from first attempt   /   15 fps", 16, MINT, "mono", "rm")
    return image


def compose(base, tracks, elapsed):
    image = base.copy()
    d = ImageDraw.Draw(image)
    for x, track in zip((24, 648), tracks):
        j = track.index(elapsed)
        row = track.rows[j]
        step = j * STRIDE + 1
        image.paste(Image.frombytes("RGB", PANEL, zlib.decompress(track.frames[j])), (x, 197))
        holding = elapsed >= track.duration
        clock = ("HOLD  " if holding else "") + f'{row["t"] - track.start/HZ:.2f} s'
        text(d, x+591, 165, clock, 17, "#305759", "mono", "rm")
        d.rectangle((x, 539, x+607, 543), fill="#cfddda")
        d.rectangle((x, 539, x+round(607*min(1., elapsed/track.duration)), 543), fill="#008573")

        retry = step > track.events[0]["stop"]
        event = track.events[int(retry)]
        phase = row["phase"].replace("_", " ").capitalize()
        stage = f'Attempt {1+int(retry)}   /   {phase}'
        badge, colour = "", "#456663"
        if holding:
            stage = "Target transported" if track.moved else "Target not transported"
            if len(track.events) == 1 and not event["transfer"] and not track.moved:
                stage = "No retry · Transfer failed"
            badge = f"Full run   {track.total}/4 transported"
            colour = "#006959" if track.moved else "#93451e"
        elif step >= event["check"]:
            badge = "Transfer enabled" if event["transfer"] else "Grasp check failed"
            colour = "#006959" if event["transfer"] else "#93451e"
        elif retry:
            badge = "Updated from RGB" if "estimate" in track.events[0] else "Original plan"
        text(d, x+16, 573, stage, 19, colour if holding else INK, "bold")
        text(d, x+591, 573, badge, 17, colour, "bold", "rm")
        d.line((x+16, 597, x+591, 597), fill="#dae5e2")
        lift = 1000 * (row["scene"][track.key][2] - track.rest)
        text(d, x+16, 624, f"Lift   {0. if abs(lift)<.05 else lift:.1f} mm", 17, INK, "mono")
        contact = "YES" if row["both"] else "NO"
        text(d, x+591, 624, f"Both pads in contact   {contact}", 17,
             "#006959" if row["both"] else "#456663", "mono", "rm")
    return image.tobytes()


def movie(suite, pair, key, output):
    require(pair >= 0 and output.suffix.lower() == ".mp4", "Expected pair >= 0 and an MP4 destination")
    tracks = [Track(suite, pair, mode, key) for mode in ("repeat", "rgb")]
    left, right = tracks
    require(left.plan["decision"] == right.plan["decision"], "The assignments do not match")
    if (suite / "protocol.json").exists():
        trial = json.loads((suite / "protocol.json").read_bytes())["trials"][pair]
        require(trial["target"] == key and trial["decision"] == left.plan["decision"],
                "Target or assignment differs from the registered pair")
    stop = max(t.duration for t in tracks)
    ticks = list(range(0, stop, PER_FRAME)) + [stop]
    for track in tracks:
        track.render(ticks)
    base = backdrop(key)
    hold_frames = 2 * FPS
    duration = (len(ticks) + hold_frames) / FPS
    rate = int(8 * 920 / (duration + 2))
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        target = Path(tmp) / "retry.mp4"
        command = [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
            "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(FPS), "-i", "pipe:0",
            "-an", "-c:v", "libx264", "-threads", "4", "-preset", "medium", "-crf", "25",
            "-maxrate", f"{rate}k", "-bufsize", f"{2*rate}k", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(target),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as ff:
            for tick in ticks:
                frame = compose(base, tracks, tick)
                ff.stdin.write(frame)
            for _ in range(hold_frames):
                ff.stdin.write(frame)
            ff.stdin.close()
        if ff.returncode:
            raise subprocess.CalledProcessError(ff.returncode, command)
        target.replace(output)
    print(f"{output}   {duration:.2f} s   {output.stat().st_size:,} bytes", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", type=Path)
    parser.add_argument("pair", type=int)
    parser.add_argument("key", choices=tuple(COLOUR))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    movie(args.suite, args.pair, args.key, args.output)
