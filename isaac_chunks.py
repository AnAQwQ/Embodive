"""Controlled delay experiment. Run beside the existing G1-GenieSim fixture."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from trace_chunks import ActionChunkQueue, Window, MODES, WINDOW_STEPS

DELAY = .150


def run(sim, mode, dest, **kw):
    import trial
    original = trial.samples
    assert mode in ("cup_batch", "cup_batch_control")
    conditions = ["zero", "single", "sync8", "prefetch8"] if mode == "cup_batch" else ["prefetch8"]
    results = {}
    for condition in conditions:
        metrics = {"requests": 0, "blocked_s": 0., "injected_s": 0 if condition == "zero" else DELAY}
        def samples(path, joints):
            raw = list(original(path, joints))
            cmds = tuple(tuple(sorted(c.items())) for _, c in raw)
            chunks = tuple(Window(i//WINDOW_STEPS, cmds[i:i+WINDOW_STEPS])
                           for i in range(0, len(raw), WINDOW_STEPS))
            queue = ActionChunkQueue(len(chunks), *MODES.get(condition, (1, 0)))
            def fetch(r):
                if metrics["injected_s"]:
                    time.sleep(metrics["injected_s"])
                return chunks[r.start:r.start+r.count]
            start = time.perf_counter()
            offset = 0
            future = None
            in_flight = None
            with ThreadPoolExecutor(max_workers=1) as pool:
                while not queue.done:
                    if future is not None and (future.done() or not queue.ready):
                        t = time.perf_counter()
                        reply = future.result(timeout=5)
                        metrics["blocked_s"] += time.perf_counter() - t
                        if not queue.submit(in_flight, reply):
                            raise RuntimeError("stale queue response")
                        future = None
                    r = queue.request()
                    if r:
                        in_flight = r
                        metrics["requests"] += 1
                        future = pool.submit(fetch, r)
                    w = queue.pop()
                    if w is None:
                        if future is None:
                            raise RuntimeError("stall")
                        continue
                    for cmd in w.commands:
                        if cmd != cmds[offset]:
                            raise RuntimeError("command mismatch")
                        yield raw[offset][0], dict(cmd)
                        offset += 1
            if offset != len(raw):
                raise RuntimeError("missing steps")
            metrics["loop_wall_s"] = time.perf_counter()-start
            metrics["cmd_sha256"] = hashlib.sha256(json.dumps(cmds).encode()).hexdigest()
        # Scope the hook to this one process, restoring it even on an error.
        trial.samples = samples
        try:
            current = trial.run(sim, mode, dest / condition, **kw)
        finally:
            trial.samples = original
        metrics.update({k:current[k] for k in ("simulation_s","steps","max_lift_mm","measured_pick",
                        "longest_bilateral_lift_s","step_wall_s","scene_setup_s","elapsed_s")})
        results[condition] = metrics
        print("QUEUE",mode,condition,json.dumps(metrics),flush=True)
        (dest / "queue.json").write_text(json.dumps(results,indent=2))
    if len({r["cmd_sha256"] for r in results.values()}) != 1:
        raise RuntimeError("trajectory differs between conditions")
    current["queue_conditions"] = results
    current["measured_pick"] = (all(r["measured_pick"] for r in results.values()) if mode=="cup_batch"
                                else any(r["measured_pick"] for r in results.values()))
    return current


def main(tag):
    here = Path(__file__).resolve().parent
    root = here.parent / "G1-GenieSim"
    pins = {"launch.sh":"3102aa13c266a88919033b10c1d9bf93a3d1c44f4294466c39af233e2ccf4321",
            "run_isaac.py":"8f4dd68e640534cb5fff2484921e8af3aafeed4297b42007ce28aa03cc084d16",
            "trial.py":"43d232a5e142e19baa4016beac286b53be0ca82df3cf793da67996e2a4770bb5",
            "stage_g1.py":"0dc2063b36c7bf5cda8854852940dada2779016836b83ee628cb25e33dc9ff7e"}
    for name, expected in pins.items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest()!=expected:
            raise ValueError(f"Review integration before using a changed {name}")
    with tempfile.TemporaryDirectory(dir=here) as d:
        entry = Path(d)/"probe_queue.py"
        entry.write_text((root/"run_isaac.py").read_text().replace("from trial import run","from isaac_chunks import run"))
        launcher = (root/"launch.sh").read_text().replace("run_isaac.py", '"'+str(entry)+'"')
        launcher = launcher.replace('PYTHONPATH="$PWD:', 'PYTHONPATH="$PWD/../Embodive:$PWD:')
        script = Path(d)/"launch_queue.sh"
        script.write_text(launcher)
        subprocess.run(["bash",str(script),"--tag",tag,"--modes","cup_batch","cup_batch_control","--background"],
                       cwd=root,check=True)


if __name__ == "__main__":
    if len(sys.argv)!=2 or not sys.argv[1].replace("_","").isalnum():
        sys.exit("python3 -B isaac_chunks.py NEW_TAG")
    main(sys.argv[1])
