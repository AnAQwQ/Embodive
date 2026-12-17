"""Grounding DINO on head RGB and a language instruction only. Runs outside Kit."""
from pathlib import Path
import json, time, re, os
from PIL import Image

ROOT=Path(__file__).resolve().parent
WEIGHTS="1a2412ef99bd74bcd3c2a246fa1e48581f8889a1300c9051974741314fc042f3"

def noun(utterance):
    text=utterance.lower().strip().rstrip(".!")
    text=re.sub(r"^(?:please )?(?:pick up|pick|lift up|lift|grab|grasp|raise) (?:the |a |an )?", "", text)
    text=re.split(r" (?:from|by|off|on|above|at least|up|and|for|to a height of|more than|over) | [0-9]",text)[0]
    return text.strip() + "."

def load(model_dir,device):
    import torch,hashlib
    from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection
    torch.set_num_threads(4)
    with (model_dir/"model.safetensors").open("rb") as f:
        if hashlib.file_digest(f,"sha256").hexdigest()!=WEIGHTS:raise ValueError("unexpected checkpoint")
    tok=AutoProcessor.from_pretrained(model_dir,local_files_only=True,use_fast=False)
    net=AutoModelForZeroShotObjectDetection.from_pretrained(model_dir,local_files_only=True,use_safetensors=True).to(device).eval()
    @torch.inference_mode()
    def detect(img,instruction):
        query=noun(instruction)
        inputs=tok(images=img,text=query,return_tensors="pt").to(device)
        out=net(**inputs)
        result=tok.post_process_grounded_object_detection(out,inputs.input_ids,threshold=.15,
            text_threshold=.16,target_sizes=[(img.height,img.width)])[0]
        candidates=[dict(score=score,box=box) for score,box in zip(result["scores"].tolist(),result["boxes"].tolist())
            if box[2]-box[0]>6 and box[3]-box[1]>6 and (box[2]-box[0])*(box[3]-box[1])<.25*img.width*img.height]
        return dict(query=query,candidates=sorted(candidates,key=lambda x:-x["score"])[:5])
    return detect

def main():
    import argparse
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("layouts",nargs="+",type=int)
    ap.add_argument("--device",default="cpu")
    ap.add_argument("--model",type=Path,default=ROOT.parent/"Embodive-Lab"/"gdino")
    ap.add_argument("--data",type=Path,default=ROOT/"results")
    args=ap.parse_args()
    t=time.monotonic()
    detect=load(args.model,args.device)
    cold=time.monotonic()-t
    print("MODEL_READY",cold,flush=True)
    for seq,layout in enumerate(args.layouts):
        d=args.data/f"x5_d{layout}"
        img=Image.open(d/"head.png").convert("RGB")
        text=json.loads((d/"obs.json").read_text())["instruction"]
        t=time.monotonic()
        pred=detect(img,text)
        pred.update(inference_s=time.monotonic()-t,model_load_s=cold,device=args.device,
                    warm=seq!=0,weights_sha256=WEIGHTS)
        (d/"dino.json").write_text(json.dumps(pred,indent=2))
        print(layout,text,pred["query"],pred["candidates"][:1],pred["inference_s"],flush=True)

if __name__=="__main__":main()
