#!/usr/bin/env python3
"""Strict local detector shim for the X5 simulator. Python standard library only."""
from pathlib import Path
import hashlib
import json
import os
import re
import sys
import time

ROOT=Path(__file__).resolve().parent
IDS=(12,13,14)


def require(ok,message):
    if not ok:raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def publish(path,data):
    """Publish once via a complete local file, refusing an existing destination."""
    temp=path.with_suffix(".pending")
    with temp.open("x",encoding="utf8") as stream:
        json.dump(data,stream,indent=2,allow_nan=False)
    os.link(temp,path)
    temp.unlink()


def task_folder(root,tag,i):
    require(re.fullmatch("validation_[a-z0-9]+",tag) and i in IDS,"unexpected test")
    return root/"results"/f"x5_{tag}_{i}"/f"x5_d{i}"


def observation(folder,nonce,i,deadline):
    require(folder.resolve()==folder,"unexpected symbolic link")
    require(all(not (folder/k).is_symlink() for k in ("head.png","obs.json","camera.json")),"indirect observation")
    require(re.fullmatch("[a-f0-9]{32}",nonce),"bad episode nonce")
    return dict(nonce=nonce,deadline=deadline,layout=i,sequence=IDS.index(i)+1,episode=folder.parent.name,inputs={k:sha(folder/k) for k in ("head.png","obs.json","camera.json")})


def validate(args,tag,i,root):
    folder=task_folder(root,tag,i)
    require(args==["-B",str(root/"x5_detect.py"),str(i),"--data",str(folder.parent),
                   "--device","cuda"],"unsupported invocation")
    return folder


def main():
    env=os.environ
    started=time.monotonic()
    i=int(env["EMB_LAYOUT"])
    folder=validate(sys.argv[1:],env["EMB_SERIES"],i,ROOT)
    request=observation(folder,env["EMB_EPISODE"],i,started+190)
    prediction=folder/"dino.json"
    require(not prediction.exists(),"stale prediction")
    publish(folder/"ready.json",request)
    while time.monotonic()-started<190:
        if prediction.is_file():
            result=read(prediction)
            require(result["binding"]==request==observation(folder,env["EMB_EPISODE"],i,request["deadline"])
                    and result["device"]=="cuda","wrong observation")
            require(result["request_sha256"]==sha(folder/"ready.json") and result["query"],"request changed")
            if time.monotonic()>=request["deadline"]:raise TimeoutError()
            publish(folder/"receipt.json",dict(request=sha(folder/"ready.json"),prediction=sha(prediction),
                                              roundtrip_s=time.monotonic()-started))
            return
        time.sleep(.005)
    raise TimeoutError("resident inference expired")


if __name__=="__main__":main()
