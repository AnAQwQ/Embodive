"""Smoke test for RoboDojo X5. Only development layouts 6 through 11."""

import faulthandler
import json
from pathlib import Path
import sys
import time
import traceback

from PIL import Image
from x5_env import X5Env

args = ("--enable isaacsim.replicator.behavior --enable isaacsim.sensors.camera "
        "--/app/extensions/registryEnabled=false --/rtx/rendermode=RaytracedLighting")


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                    encoding="utf-8")


def main():
    # Kit may edit sys.argv while loading extensions.
    layouts = [int(value) for value in sys.argv[1:]] or [7]
    if not set(layouts).issubset(range(6, 12)) or len(layouts) != len(set(layouts)):
        raise SystemExit("Choose distinct development layout IDs from 6 through 11.")
    t0 = time.monotonic()
    e = X5Env(fast_reset=True, kit_args=args)
    try:
        print("LAUNCHED", time.monotonic() - t0, flush=True)
        for layout in layouts:
            t = time.monotonic()
            print("RESET", layout, flush=True)
            # A stalled headless renderer cannot show Kit's warning dialog.
            faulthandler.dump_traceback_later(100, repeat=False)
            try:
                o = e.reset(layout)
            finally:
                faulthandler.cancel_dump_traceback_later()
            reset_s = time.monotonic() - t
            print("INITIAL", layout, reset_s, o["q"], o["instruction"], flush=True)
            folder = Path(__file__).resolve().parent / "results" / f"x5_d{layout}"
            folder.mkdir(parents=True, exist_ok=False)
            for name, image in o["rgb"].items():
                print("RGB", name, image.shape, round(float(image.std()), 2), flush=True)
                if image.max() == image.min():
                    raise RuntimeError(f"Blank frame for {name} camera")
                Image.fromarray(image).save(folder / f"{name}.png")
            save(folder / "obs.json", dict(q=o["q"].tolist(), ee=o["ee"].tolist(),
                                           instruction=o["instruction"]))
            if hasattr(e, "calibration"):
                calibration = e.calibration()
                save(folder / "camera.json", calibration)
                print("HEAD", calibration["head"], flush=True)
            t = time.monotonic()
            count = e.step(o["q"])
            step_s = time.monotonic() - t
            result = e.judge()
            if count != 1 or result["steps"] != 1:
                raise RuntimeError("Hold command did not execute exactly once")
            # Keep evaluation separate from the observation. No per-object traces.
            summary = {k: result[k] for k in ("score", "success", "reward", "steps")}
            print("HELD", layout, summary, flush=True)
            save(folder / "hold.json", dict(layout=layout, reset_s=reset_s, step_s=step_s,
                                            **summary))
        print("DONE", time.monotonic() - t0, flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        e.close()


if __name__ == "__main__":
    main()
