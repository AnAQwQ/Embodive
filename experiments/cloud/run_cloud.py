"""Finite, simulation-only Linux session. No cloud login unless --live is explicit."""
import argparse
from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import platform
import signal
import sys
import tempfile
import time

from real_batch import G1, freeze, run_once, dump, kill_group

MAX_TRIALS=12
BUDGET=1800


def trial_list(names):
    import re
    if not 1<=len(names)<=MAX_TRIALS or len(names)!=len(set(names)):
        raise ValueError("Expected 1 to 12 distinct observations")
    if any(n not in G1 and not re.fullmatch(r"x5_d(?:[0-9]|1[0-4])",n) for n in names):
        raise ValueError("Only G1 fixtures and RoboDojo images are allowed")
    return names


@contextmanager
def workspace(parent):
    with tempfile.TemporaryDirectory(dir=parent,prefix="embodive-") as folder:
        yield folder


def batch(home,records,*,runner=run_once,clock=time.monotonic):
    trial_list([r["name"] for r in records])
    deadline=clock()+BUDGET
    completed=0
    for i,record in enumerate(records):
        if deadline-clock()<60:raise TimeoutError("no time for another observation")
        with workspace(home) as trial:
            request=Path(trial)/"request.json"
            dump(request,record)
            if not runner(home,trial,request,i):break
        completed+=1
    return completed


def preflight(home):
    from sandbox_check import BIN,HASH,check
    for f,digest in HASH.items():
        file=BIN/f
        if file.is_symlink() or hashlib.sha256(file.read_bytes()).hexdigest()!=digest:
            raise ValueError("Client integrity check failed")
    check(home)


def login(home):
    if not sys.stdout.isatty():raise RuntimeError("Interactive terminal required")
    from sandbox_check import start
    proc=start(home,["--login"])
    verified=False
    try:
        for line in proc.stdout:
            if line.strip().startswith("https://auth.openai.com/oauth/authorize?"):
                print(line.strip(),flush=True)
            elif "Login verified." in line:verified=True
        if proc.wait(timeout=5)!=0 or not verified:
            raise RuntimeError("Authorization was not verified")
    finally:
        kill_group(proc)
        proc.stdout.close()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--live",action="store_true",help="one interactive login, simulation only")
    ap.add_argument("names",nargs="*")
    args=ap.parse_args()
    if platform.system()!="Linux" or platform.machine()!="x86_64":
        ap.error("Linux x86_64 with Landlock ABI 3 required")
    os.umask(0o077)
    def cancel(*_):
        raise TimeoutError("session ended")
    for sig in (signal.SIGTERM,signal.SIGALRM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,cancel)
    with workspace("/dev/shm") as home:
        preflight(home)
        if not args.live:return
        trials=freeze(trial_list(args.names))
        signal.alarm(600)
        try:
            login(home)
            signal.alarm(BUDGET)
            completed=batch(home,trials)
            print(f"{completed} / {len(trials)} valid responses. See results for scores.")
            if completed!=len(trials):raise SystemExit(1)
        finally:
            signal.alarm(0)


if __name__=="__main__":
    main()
