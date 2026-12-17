"""Create the Embodive research page assets from one archived sorting trial.

python -m tools.media.make_media results/sort_20261217_014402 media

Offline only. The sorting replay uses draw._view on recorded snapshots.
The independent cup timings are fixed measurements from another experiment.
"""

import argparse
import base64
import hashlib
import io
import json
import math
import subprocess
from bisect import bisect_right
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw, ImageFont

from embodive.draw import _view


SIZE = (1280, 720)
FPS = 30
MAX_BYTES = 10_000_000
FONTS = Path("/usr/share/fonts/truetype/dejavu")
INK, PANEL, LINE = "#102e32", "#183e41", "#416064"
PAPER, MUTED, MINT, ORANGE = "#f8f8f3", "#c0d4d2", "#96e7cd", "#ff9468"
NAMES = ("cover.png", "sort.mp4", "timing.svg")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def load_trial(folder):
    raw = (folder / "precommit.json").read_bytes()
    pre = json.loads(raw)
    info = json.loads((folder / "summary.json").read_bytes())
    with Image.open(folder / "input.png") as source:
        before = source.convert("RGB")
    with Image.open(folder / "result.png") as source:
        after = source.convert("RGB")
    require(before.size == SIZE, "Expected a 1280 x 720 model input")
    require(hashlib.sha256(before.tobytes()).hexdigest() == pre["rgb_sha256"],
            "Input pixels differ from the committed RGB image")
    require(hashlib.sha256(raw).hexdigest() == info["precommit_sha256"], "Precommit SHA-256 mismatch")
    require(info["connected"] is True and info["verified_input"] is True and info["attempts"]==1,
            "Missing single-session input and connection checks")

    rows = [json.loads(line) for line in (folder / "executed.jsonl").read_bytes().splitlines()
            if line.strip()]
    ticks = [row["tick"] for row in rows]
    require(len(ticks) > 1 and ticks[0] < ticks[-1] and ticks == sorted(ticks),
            "Expected a chronological execution trace")
    kinds = {str(uid): kind for kind, ids in pre["expected"].items() for uid in ids}
    groups = info["decision"].split("|")
    require(len(groups) == 3 and all(groups) and sorted("".join(groups)) == sorted(kinds)
            and sorted(kinds) == list("1234"), "Unexpected four-object decision")
    require(sorted(map(str, pre["ids"])) == sorted(kinds), "Missing precommitted object IDs")
    for key,group in zip(("car","watch","camera"),groups):
        require(sorted(group)==sorted(pre["expected"][key]),"Decision differs from the frozen labels")
    from embodive.motion import HOME
    from embodive.table import inside
    end, hands, held = rows[-1]["snapshot"]
    require(rows[-1]["stage"]=="complete" and ticks[-1]==info["ticks"] and held is None,
            "Expected a terminal, released snapshot")
    require(all(math.dist(hands[side],(*pose,1.))<.001 for side,pose in HOME.items()), "Arms not at home")
    destinations={uid:name for name,group in zip("LMR",groups) for uid in group}
    require(len(end)==4 and all(inside((o["x"],o["y"],o["z"]))==destinations[o["id"]] for o in end),
            "Incorrect terminal position")
    for row in rows:
        objects, hands, holding = row["snapshot"]
        require({o["id"]: o["kind"] for o in objects} == kinds, "Trace object mismatch")
        require(set(hands) == {"left", "right"} and all(len(h) == 4 for h in hands.values()),
                "Expected two recorded grippers with XYZ and opening")
        require(holding is None or holding in kinds, "Unknown held object")
    require(info["hardware_commands"] == 0, "This video is only for a synthetic trial")
    require(info["success"] is True and info["home_and_grouped"] is True
            and sorted(info["correct_by_id"]) == sorted(kinds)
            and all(value is True for value in info["correct_by_id"].values()),
            "Result does not match this successful trial's end card")
    for key in ("first_rgb_to_response_s", "first_text_from_launch_s", "local_playback_s"):
        require(math.isfinite(info[key]) and info[key] > 0, "Bad timing field: " + key)
    return info, before, after, rows, ticks


@lru_cache(maxsize=32)
def font(size, face):
    suffix = {"regular": "", "bold": "-Bold", "mono": "Mono"}[face]
    return ImageFont.truetype(str(FONTS / ("DejaVuSans" + suffix + ".ttf")), size)


def text(d, x, y, message, size=21, color=PAPER, face="regular", anchor="lm"):
    d.text((x, y), message, fill=color, font=font(size, face), anchor=anchor)


def label(d, x, y, message, color=MINT, anchor="lm"):
    text(d, x, y, message, 17, color, "mono", anchor)


def panel(image, source, rect):
    """Show the complete frame, preserving aspect ratio, without annotation overlays."""
    x, y, w, h = rect
    scale = min(w / source.width, h / source.height)
    width, height = round(scale * source.width), round(scale * source.height)
    if source.size != (width, height):
        source = source.resize((width, height), Image.Resampling.LANCZOS)
    image.paste(source, (x + (w - width) // 2, y + (h - height) // 2))


def slide(title, note):
    image = Image.new("RGB", SIZE, INK)
    d = ImageDraw.Draw(image)
    d.rectangle((40, 29, 70, 34), fill=MINT)
    d.polygon([(40, 39), (46, 39), (46, 44), (55, 52), (64, 44),
               (64, 39), (70, 39), (70, 47), (55, 60), (40, 47)], fill=MINT)
    d.ellipse((52, 39, 58, 45), fill=ORANGE)
    text(d, 84, 44, "Embodive", 26, PAPER, "bold")
    d.line((248, 28, 248, 59), fill=LINE)
    text(d, 275, 44, title, 23)
    label(d, 1240, 44, note, MINT, "rm")
    d.line((40, 84, 1240, 84), fill=LINE)
    return image, d


def cover(info, before):
    image, d = slide("Hierarchical robot control", "SYNTHETIC SORTING   /   ONE TRIAL")
    label(d, 44, 164, "SKYDIVE   /   CLOUD DECISION", ORANGE)
    text(d, 40, 240, "Four objects.", 59, PAPER, "bold")
    text(d, 40, 314, "One plan.", 59, MINT, "bold")
    text(d, 44, 403, "A cloud model selects the bins.", 24)
    text(d, 44, 443, "A local controller moves the grippers.", 23, MUTED)
    panel(image, before, (548, 123, 692, 390))
    d.line((40, 551, 1240, 551), fill=LINE)
    for x, name, key in (
        (44, "FIRST RGB TO REPLY", "first_rgb_to_response_s"),
        (448, "LAUNCH TO FIRST TEXT", "first_text_from_launch_s"),
        (855, "LOCAL PLAYBACK", "local_playback_s"),
    ):
        label(d, x, 590, name, MUTED)
        text(d, x, 641, f"{info[key]:.3f} s", 38, PAPER, "mono")
    text(d, 44, 691, "The first two intervals overlap.   /   Kinematic simulation only.   /   No hardware commands.", 17, MUTED)
    return image


def input_slide(before):
    image, d = slide("01  /  Visual input", "RECORDED RGB   /   1280 × 720")
    panel(image, before, (160, 106, 960, 540))
    text(d, 640, 683, "The complete frame sent to Skydive, scaled to fit. The task is to group objects by kind.",
         21, PAPER, anchor="mm")
    return image


def reply_slide(info, before):
    image, d = slide("02  /  Cloud response", "SKYDIVE   /   RECORDED REPLY")
    panel(image, before, (40, 145, 736, 414))
    label(d, 820, 169, "RETURNED BIN ASSIGNMENT")
    text(d, 815, 238, info["decision"], 65, PAPER, "mono")
    for i, (name, ids) in enumerate(zip(("Left", "Middle", "Right"), info["decision"].split("|"))):
        y = 306 + 76 * i
        d.line((820, y, 1238, y), fill=LINE)
        text(d, 820, y + 37, name + " bin", 23, MUTED)
        for j, uid in enumerate(ids):
            x = 1208 - (len(ids) - 1 - j) * 54
            d.ellipse((x-21, y+16, x+21, y+58), fill=MINT)
            text(d, x, y+37, uid, 23, INK, "bold", "mm")
    d.line((40, 600, 1240, 600), fill=LINE)
    text(d, 40, 640, f'{info["first_rgb_to_response_s"]:.3f} s from first RGB to reply', 25, MINT, "bold")
    text(d, 40, 683, "Each digit identifies one object. The two separators divide the left, middle and right bins.", 20, MUTED)
    return image


def sample(rows, ticks, fraction):
    """Interpolate poses between logged ticks. Grasp and release switch on logged events."""
    t = ticks[0] + (ticks[-1] - ticks[0]) * fraction
    i = bisect_right(ticks, t) - 1
    objects, hands, held = rows[i]["snapshot"]
    if i == len(rows)-1 or t == ticks[i]:
        return ticks[i], (objects, hands, held)
    other, following, next_held = rows[i+1]["snapshot"]
    a = (t - ticks[i]) / (ticks[i+1] - ticks[i])
    blended = {side: [x + (y-x)*a for x, y in zip(pose, following[side])]
               for side, pose in hands.items()}
    if held is not None and held == next_held:
        destination = next(o for o in other if o["id"] == held)
        objects = [o.copy() for o in objects]
        item = next(o for o in objects if o["id"] == held)
        for axis in ("x", "y", "z"):
            item[axis] += (destination[axis] - item[axis]) * a
    return ticks[i], (objects, blended, held)


def view(name, snapshot):
    url = _view(name, *snapshot)
    with Image.open(io.BytesIO(base64.b64decode(url.split(",", 1)[1]))) as image:
        return image.convert("RGB")


def replay(info, rows, ticks):
    duration = info["local_playback_s"]
    frames = max(2, round(FPS * duration))
    base, d = slide("03  /  Local execution", f'{info["ticks"]} TICKS   /   {duration:.3f} s PLAYBACK')
    label(d, 40, 107, "HEAD VIEW", MUTED)
    label(d, 872, 107, "LEFT WRIST", MUTED)
    label(d, 872, 366, "RIGHT WRIST", MUTED)
    text(d, 40, 691, "Synthetic views re-rendered from logged poses. Motion is interpolated by tick. No dynamics or hardware.", 18, MUTED)
    for frame in range(frames):
        progress = frame / (frames-1)
        tick, snapshot = sample(rows, ticks, progress)
        image = base.copy()
        panel(image, view("head", snapshot), (40, 128, 784, 490))
        panel(image, view("left", snapshot), (872, 128, 368, 230))
        panel(image, view("right", snapshot), (872, 388, 368, 230))
        d = ImageDraw.Draw(image)
        label(d, 40, 650, f"TICK {tick:03d}")
        d.rounded_rectangle((170, 646, 965, 653), 3, fill=LINE)
        if progress:
            d.rounded_rectangle((170, 646, 170 + round(795*progress), 653), 3, fill=MINT)
        held = snapshot[2]
        label(d, 1240, 650, "HOLDING OBJECT " + held if held else "GRIPPERS EMPTY",
              ORANGE if held else MUTED, "rm")
        yield image


def result_slide(info, after):
    image, d = slide("04  /  Recorded result", "ONE TRIAL   /   KINEMATIC SIMULATION")
    panel(image, after, (40, 136, 736, 414))
    label(d, 817, 157, "OBJECTS CORRECTLY GROUPED")
    text(d, 812, 241, f'{sum(info["correct_by_id"].values())} / {len(info["correct_by_id"])}', 80, PAPER, "bold")
    text(d, 817, 336, "Both grippers home", 28, MINT, "bold")
    d.line((817, 382, 1240, 382), fill=LINE)
    text(d, 817, 430, "Local playback", 21, MUTED)
    text(d, 1240, 430, f'{info["local_playback_s"]:.3f} s', 22, PAPER, "mono", "rm")
    text(d, 817, 480, "Hardware commands", 21, MUTED)
    text(d, 1240, 480, str(info["hardware_commands"]), 22, PAPER, "mono", "rm")
    d.line((40, 594, 1240, 594), fill=LINE)
    text(d, 40, 635, "A recorded cloud decision with local kinematic execution.", 25, MINT, "bold")
    text(d, 40, 679, "This single scene does not establish a success rate or performance on a physical robot.", 20, MUTED)
    return image


def encode(path, trial, poster):
    info, before, after, rows, ticks = trial
    command = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
        "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", "1280x720",
        "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
        "-threads", "4", "-preset", "fast", "-crf", "17", "-maxrate", "2500k",
        "-bufsize", "3000k", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        def still(image, seconds):
            pixels = image.tobytes()
            for _ in range(round(seconds * FPS)):
                encoder.stdin.write(pixels)

        still(poster, 4.5)
        still(input_slide(before), 3.5)
        still(reply_slide(info, before), 4.5)
        for frame in replay(info, rows, ticks):
            encoder.stdin.write(frame.tobytes())
        still(result_slide(info, after), 5.0)
        encoder.stdin.close()
    if encoder.returncode:
        raise subprocess.CalledProcessError(encoder.returncode, command)


def timing_svg(timing_file):
    """Independent fixed-script experiment. Values are wall seconds, one run per mode."""
    stats = json.loads(timing_file.read_text())
    require(len({s["cmd_sha256"] for s in stats.values()})==1, "Command mismatch")
    require(all(s["steps"]==2245 and s["measured_pick"] and abs(s["max_lift_mm"]-83.37)<.01
                for s in stats.values()), "Incorrect script or result")
    data = [(name,stats[name]["loop_wall_s"],color) for name,color in
            zip(("zero","single","sync8","prefetch8"),("#95a9ad","#33565b","#007366","#478c87"))]
    parts = ['''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 550"
  width="960" height="550" role="img" aria-labelledby="title description">
<title id="title">Wall time for a scripted cup lift</title>
<desc id="description">One run per mode, one zero-delay reference. Each control window retains twelve physics samples except the tail.</desc>
<rect width="960" height="550" fill="#fff"/>
<g font-family="DejaVu Sans, Arial, sans-serif" fill="#102e32">
<text x="40" y="57" font-size="33" font-weight="700">Scripted cup lift</text>
<text x="920" y="54" font-size="19" fill="#00675e" text-anchor="end">Wall time in seconds</text>
<text x="40" y="99" font-size="21" fill="#466062">Worker delay 150 ms except zero · Same script and layout · One run per mode</text>
<path d="M40 122H920" stroke="#cbd7d2"/>''']
    for second in (0, 10, 20, 30):
        x = 190 + second * 17
        parts.append(f'<path d="M{x} 176V407" stroke="#cbd7d2"/>'
                     f'<text x="{x}" y="160" text-anchor="middle" fill="#506969" font-size="19">{second}</text>')
    for i, (name, seconds, color) in enumerate(data):
        y = 201 + i*61
        parts.append(f'<text x="40" y="{y+8}" font-family="DejaVu Sans Mono, monospace" font-size="22">{name}</text>'
                     f'<rect x="190" y="{y-19}" width="{17*seconds:.3f}" height="38" rx="4" fill="{color}"/>'
                     f'<text x="920" y="{y+8}" font-size="25" text-anchor="end" font-weight="700">{seconds:.3f} s</text>')
    parts.append('''<path d="M40 428H920" stroke="#cbd7d2"/>
<text x="40" y="473" font-size="21">AgiBot G1_omnipicker · Isaac Sim 6.2 · CPU PhysX at 240 Hz</text>
<text x="40" y="511" font-size="20" fill="#466062">2,245 steps · 9.354 s simulated · 83.37 mm peak cup lift</text>
</g></svg>''')
    return "\n".join(parts) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    trial = load_trial(args.trial)
    args.output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output) as temp:
        work = Path(temp)
        poster = cover(trial[0], trial[1])
        poster.save(work / "cover.png", optimize=True)
        (work / "timing.svg").write_text(timing_svg(Path(__file__).resolve().parents[2]/"evidence"/"cup.json"), encoding="utf-8")
        encode(work / "sort.mp4", trial, poster)
        for name in NAMES:
            size = (work / name).stat().st_size
            require(0 < size <= MAX_BYTES, f"{name} has unexpected size {size} bytes")
        for name in NAMES:
            path = (work / name).replace(args.output / name)
            print(f"{path}: {path.stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
