"""One isolated cloud observation. Only precommitted simulation inputs are accepted."""
from __future__ import annotations
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import time
from channel import FirstText

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "results"
G1 = {
    "g1_color_a": (("teal","yellow"), ("purple",), ("orange",)),
    "g1_color_b": (("purple","yellow"), ("teal",), ("orange",)),
}
# Known fixture. Physical IDs follow the planning file, view order follows descending Y.
FIXTURE_IDS = ["3","2","1","4"]
VIEW = ["2","3","4","1"]
COLORS = {"1":"orange","2":"teal","3":"purple","4":"yellow"}
SLOTS = ("car","watch","camera")  # fixture aliases for bins A/B/C

def sha(data):
    return hashlib.sha256(data).hexdigest()

def dump(path,obj):
    raw = json.dumps(obj,ensure_ascii=True,allow_nan=False,indent=2,sort_keys=True).encode()
    with path.open("xb") as f:
        f.write(raw)
    return sha(raw)

def parse_partition(text):
    if not isinstance(text,str) or not re.fullmatch(r"[1-4]{2}\|[1-4]\|[1-4]",text):
        return None
    if sorted(text.replace("|",""))!=list("1234"):
        return None
    return "".join(VIEW[int(c)-1] if c!="|" else c for c in text)

def parse_point(text):
    if not isinstance(text,str) or not re.fullmatch(r"\d{1,3},\d{1,3}",text,re.ASCII):
        return None
    return list(map(int,text.split(",")))

def contract(name):
    if name in G1:
        tasks=G1[name]
        rules=" / ".join(" and ".join(g) for g in tasks)
        prompt=("Find the four small colored blocks on the table, ignoring the large bins. "
                "Number the small blocks from left to right as 1,2,3,4. "
                "Sort the blocks into three groups in this exact color order: "+rules+". "
                "Use a single computer.text action. Type only the left-to-right numbers of the blocks "
                "in each group, separated by vertical bars. Two digits then | then one digit then | then one digit. "
                "Use each of 1,2,3,4 exactly once. No spaces, no Enter. The field is already focused. Then wait.")
        expected={s:sorted(k for k,c in COLORS.items() if c in g) for s,g in zip(SLOTS,tasks)}
        return ROOT/"media"/"g1_input.jpg",dict(task=name,prompt=prompt,expected=expected,
                    slots=SLOTS,ids=FIXTURE_IDS,view=VIEW,colors=COLORS,mode="g1")
    if re.fullmatch(r"x5_d(?:[0-9]|1[0-4])",name):
        folder=DATA/name
        target=json.loads((folder/"obs.json").read_text())["instruction"]
        if type(target) is not str or not re.fullmatch(r"[a-zA-Z0-9 ,._'!?-]{1,200}",target):
            raise ValueError("unexpected task")
        prompt=("This is the entire robot head image. The robot's task: "+target+
                " Identify the target object. Predict its center in the image using coordinates 0 to 999 on each axis, "
                "origin top left, X right, Y down. Type only X,Y using a single computer.text action. "
                "No words, spaces, Enter, clicks or drawing. The input is already focused. Then wait.")
        return folder/"head.png",dict(task=name,prompt=prompt,mode="point")
    raise ValueError("simulation task not allowed")

def prepare(name):
    from PIL import Image
    src,meta=contract(name)
    if src.is_symlink() or not src.resolve().is_relative_to(ROOT):
        raise ValueError("expected local simulation output")
    img=Image.open(src).convert("RGB")
    if meta["mode"]=="g1" and img.size!=(960,540):
        raise ValueError("expected calibrated fixture view")
    meta["original_size"]=img.size
    meta["image_sha256"]=sha(src.read_bytes())
    # Pixel-center affine mapping, no crop. Point is normalized independently on each axis.
    img=img.resize((1280,720),Image.Resampling.LANCZOS)
    meta.update(rgb_sha256=sha(img.tobytes()),scoring="One initial image, first ready text only, no retries.")
    return img,meta

def freeze(names):
    if len(names)!=len(set(names)) or not 1<=len(names)<=12:
        raise ValueError("one unique entry per scene and instruction")
    records=[]
    for name in names:
        img,pre=prepare(name)
        out=DATA/("live_"+name)
        out.mkdir(parents=True,exist_ok=False)
        img.save(out/"input.png")
        pid=dump(out/"precommit.json",pre)
        records.append(dict(name=name,precommit_sha256=pid))
    return records

def kill_group(p):
    try:
        os.killpg(p.pid,signal.SIGKILL)
    except ProcessLookupError:
        pass
    p.wait(timeout=5)

def receive(tmp,work,img,pre):
    from sandbox_check import restrict, BIN
    import subprocess as sp
    from sort_live import setup,publish,ADAPTER
    setup()
    if publish(work,img)!=pre["rgb_sha256"]:
        raise ValueError("image changed")
    trace=work/"private.jsonl"
    args=["--mode","sandbox","--no-mic","--timeout","25","--no-planner","--prompt",pre["prompt"],
          "--trace",str(trace),"--context","Only simulated pixels. Use computer.text once in the focused field."]
    t0=time.monotonic()
    env=dict(HOME=str(tmp),TMPDIR=str(work),CODEX_HOME=str(tmp)+"/empty",PATH=str(BIN),
             XDG_STATE_HOME=str(tmp)+"/state",XDG_CONFIG_HOME=str(tmp)+"/config",
             XDG_CACHE_HOME=str(tmp)+"/cache",XDG_RUNTIME_DIR=str(tmp),LANG="C.UTF-8",
             RUST_BACKTRACE="0",TOKIO_WORKER_THREADS="2")
    p=sp.Popen([str(ADAPTER/"freefall"),*args],cwd=work,env=env,preexec_fn=lambda:restrict(str(tmp), ADAPTER),
               stdout=sp.PIPE,stderr=sp.STDOUT,stdin=sp.DEVNULL,text=True,
               errors="replace",start_new_session=True)
    latch=FirstText()
    thread=None
    try:
        import threading
        def drain():
            for _ in p.stdout:pass
        thread=threading.Thread(target=drain,daemon=True)
        thread.start()
        sent=None
        while time.monotonic()-t0<38:
            ended=p.poll() is not None
            receipt=work/"sent.log"
            if not sent and receipt.exists():
                lines=receipt.read_text().splitlines()
                if lines and len(lines[0].split())==2:
                    ts,digest=lines[0].split()
                    sent=float(ts),digest
            result=latch.poll(trace,expected=pre["rgb_sha256"],sent=sent)
            if result is not None:
                text,ts=result
                if ts is None:
                    return None,dict(status="unverified_frame")
                return text,dict(status="received",first_rgb_to_response_s=ts-sent[0],
                                 first_text_from_launch_s=time.monotonic()-t0)
            if ended:break
            time.sleep(.04)
        return None,dict(status="no_response")
    finally:
        kill_group(p)
        if thread is not None:thread.join(timeout=2)
        p.stdout.close()

def run_once(tmp,work,request,seq):
    from PIL import Image
    rec=json.loads(request.read_text())
    name=rec["name"]
    if name not in G1 and not re.fullmatch(r"x5_d(?:[0-9]|1[0-4])",name):
        raise ValueError("input outside allowlist")
    out=DATA/("live_"+name)
    raw=(out/"precommit.json").read_bytes()
    if sha(raw)!=rec["precommit_sha256"]:
        raise ValueError("precommit changed")
    pre=json.loads(raw)
    img,check=prepare(name)
    if json.loads(json.dumps(check))!=pre or Image.open(out/"input.png").convert("RGB").tobytes()!=img.tobytes():
        raise ValueError("input changed")
    dump(out/"started.json",dict(sequence=seq,precommit_sha256=sha(raw)))
    work=Path(work).resolve()
    # Native client reads HOME, virtual media adapter uses its unique working directory.
    started=time.monotonic()
    text,result=receive(tmp,work,img,pre)
    is_g1=pre["mode"]=="g1"
    decoded=parse_partition(text) if is_g1 else parse_point(text)
    result.update(task=name,precommit_sha256=sha(raw),transport="Freefall v0.7.0",attempts=1,
                  hardware_commands=0,decision=decoded,elapsed_s=time.monotonic()-started,
                  valid=decoded is not None,raw_action=text if decoded is not None else None)
    if decoded is not None and is_g1:
        result["semantically_correct"]=all(sorted(g)==pre["expected"][s] for s,g in zip(SLOTS,decoded.split("|")))
    dump(out/"result.tmp",result)
    (out/"result.tmp").replace(out/"summary.json")
    return decoded is not None

if __name__=="__main__":
    import sys
    print(json.dumps(freeze(sys.argv[1:]),indent=2))
