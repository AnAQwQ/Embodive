"""Single live trial. The client sees the rendered image and instruction only."""
from __future__ import annotations
import base64
from hashlib import sha256
import io
import json
from pathlib import Path
import re
import secrets
import shutil
import signal
import os
import time

from PIL import Image, ImageDraw, ImageFont
from embodive.bridge import Session
from embodive.draw import _view
from sandbox_check import BIN, HASH, start

ADAPTER = BIN.parent / "adapter"
PROMPT = ("Look at the numbered objects in the simulator. The input field is already focused. "
          "Type exactly one answer using a single computer.text action. Format: car IDs, vertical bar, "
          "watch IDs, vertical bar, camera IDs. Concatenate digits within each group. Each digit appears once. "
          "Use the actual visual IDs, no spaces, no Enter, no explanation. Then wait. Do not click or draw.")
KINDS = ("car","watch","camera")
def panel(table, text="Waiting for the cloud decision"):
    img=Image.new("RGB",(1280,720),"#102737")
    d=ImageDraw.Draw(img)
    font=lambda n: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",n)
    d.text((40,16),"EMBODIVE   /   SORT BY OBJECT TYPE",font=font(24),fill="#87ebcb")
    head=_view("head",*table.snapshot())
    scene=Image.open(io.BytesIO(base64.b64decode(head.split(",")[1])))
    img.paste(scene.resize((992,620)),(34,70))
    d.text((1050,110),"BASKETS",font=font(22),fill="white")
    for i,tag in enumerate(("L    Cars","M   Watches","R    Cameras")):
        d.text((1050,166+54*i),tag,font=font(27),fill="#c8f9e9")
    d.text((1050,375),"TYPE IDS",font=font(21),fill="#86d2ff")
    d.rounded_rectangle((1048,419,1258,490),9,fill="white",outline="#55d5b2",width=4)
    d.text((1066,433),"__ | __ | __",font=font(26),fill="#405164")
    d.multiline_text((1050,520),text.replace(" ","\n"),font=font(18),fill="white",spacing=4)
    return img

def setup():
    ADAPTER.mkdir(exist_ok=True,mode=0o700)
    for target,src in [("freefall",BIN/"freefall"),("freefall-rtc",Path(__file__).with_name("rgb_adapter.py"))]:
        out=ADAPTER/target
        if not out.exists() or sha256(out.read_bytes()).digest()!=sha256(src.read_bytes()).digest():
            shutil.copyfile(src,out)
        out.chmod(0o700)
    for f,digest in HASH.items():
        if sha256((BIN/f).read_bytes()).hexdigest()!=digest: raise ValueError("Release changed")
    if sha256((ADAPTER/"freefall").read_bytes()).hexdigest()!=HASH["freefall"]: raise ValueError("client")
    if (ADAPTER/"freefall-rtc").read_bytes()!=Path(__file__).with_name("rgb_adapter.py").read_bytes():
        raise ValueError("media adapter")

def publish(tmp, img):
    raw=img.tobytes()
    (tmp/"next").write_bytes(raw)
    (tmp/"next").replace(tmp/"scene.rgb")
    return sha256(raw).hexdigest()

def decode(s):
    if type(s)!=str or not re.fullmatch(r"[1-4]{1,2}\|[1-4]{1,2}\|[1-4]{1,2}",s) or sorted(s.replace("|",""))!=list("1234"):
        return None
    return [list(g) for g in s.split("|")]

def sort_trial(tmp,seed=None):
    setup()
    shm=Path(tmp)
    dest=Path(__file__).resolve().parent/"results"/("sort_"+time.strftime("%Y%m%d_%H%M%S"))
    dest.mkdir(parents=True,exist_ok=False)
    seed=secrets.randbits(31) if seed is None else seed
    s=Session(seed, interval=.015)
    # Permute tracking IDs independently of left-to-right order.
    import random
    ids=list(s.table.items)
    random.Random(seed+1).shuffle(ids)
    s.table.items=dict(sorted(zip(ids,s.table.items.values())))
    gold={k:sorted(i for i,o in s.table.items.items() if o.kind==k) for k in KINDS}
    initial=panel(s.table)
    initial.save(dest/"input.png")
    pre=dict(seed=seed,ids=ids,expected=gold,prompt=PROMPT,rgb_sha256=publish(shm,initial),
             scoring="First complete ready computer.text only. All IDs once, car|watch|camera. No retry.")
    seal=json.dumps(pre,sort_keys=True,indent=2)
    (dest/"precommit.json").write_text(seal)
    print("SORT_REPORT frozen",dest.name,sha256(seal.encode()).hexdigest(),flush=True)
    trace=shm/"private.jsonl"
    for name in ["private.jsonl","sent.log","client.log"]:
        (shm/name).unlink(missing_ok=True)
    args=["--mode","sandbox","--no-mic","--timeout","25","--no-planner","--prompt",PROMPT,
          "--trace",str(trace),"--context","Only synthetic pixels. Use computer.text once to type the three groups into the already focused field."]
    start_at=time.time()
    proc=start(tmp,args,ADAPTER)
    report=dict(precommit_sha256=sha256(seal.encode()).hexdigest(),attempts=1,transport="Freefall v0.7.0",
                started_at=start_at,connected=False,decision=None,success=False,hardware_commands=0)
    from channel import FirstText
    stream=FirstText()
    log=dest/"executed.jsonl"
    try:
        with (shm/"client.log").open("wb") as sink:
            import threading
            def drain():
                for line in proc.stdout: sink.write(line.encode())
            th=threading.Thread(target=drain,daemon=True)
            th.start()
            while time.time()<start_at+40:
                ended = proc.poll() is not None
                ready = (shm/"sent.log").read_text().splitlines() if (shm/"sent.log").exists() else []
                sent = None
                if ready and len(ready[0].split()) == 2:
                    ts, sig = ready[0].split()
                    sent = float(ts),sig
                result=stream.poll(trace, expected=pre["rgb_sha256"], sent=sent)
                report["connected"]=stream.connected
                if result is not None:
                    text,ts=result
                    groups=decode(text)
                    report["decision"]=text if groups else "INVALID"
                    report["response_at"]=ts
                    report["verified_input"]=ts is not None
                    if ts is not None:
                        report["first_text_from_launch_s"]=ts-start_at
                        report["first_rgb_to_response_s"]=ts-sent[0]
                    if groups and report["verified_input"]:
                        begin=time.monotonic()
                        s.submit(dict(action="plan",run_id=s.run_id,revision=s.revision,groups=groups))
                        with log.open("w") as tape:
                            while True:
                                with s.lock:
                                    snap=s.table.snapshot()
                                    state=s.phase
                                    tick=s.controller.ticks
                                    img=panel(s.table,"Local execution" if state=="moving" else "Execution ended")
                                tape.write(json.dumps(dict(tick=tick,stage=state,snapshot=snap))+"\n")
                                publish(shm,img)
                                if state!="moving":break
                                time.sleep(.06)
                        report["local_playback_s"]=time.monotonic()-begin
                        report["ticks"]=s.controller.ticks
                        report["predictions"]=s.controller.plans
                        report["home_and_grouped"]=s.phase=="complete"
                        report["correct_by_id"]={uid:s.table.observe().find(uid).basket=="LMR"[KINDS.index(item.kind)]
                                                 for uid,item in s.table.items.items()}
                        report["success"]=report["home_and_grouped"] and all(report["correct_by_id"].values())
                        img.save(dest/"result.png")
                if ended:break
                time.sleep(.05)
            th.join(timeout=2)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(timeout=5)
        report["exit"]=proc.returncode
        report["frames_to_encoder"]=len((shm/"sent.log").read_text().splitlines()) if (shm/"sent.log").exists() else 0
        report["latched_text"] = stream.sealed
        (dest/"summary.json").write_text(json.dumps(report,indent=2))
        print("SORT_REPORT finalized",report["connected"],report["frames_to_encoder"],report["success"],flush=True)
