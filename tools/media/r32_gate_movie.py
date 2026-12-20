from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import subprocess, json, hashlib, math, os, textwrap

ROOT=Path(__file__).resolve().parents[2]
frame_path=ROOT/'media/figures/r32_approach_rgb.png'
out_dir=ROOT/'media/r32_gate_frames'
out_video=ROOT/'media/r32_gate_demo.mp4'
out_thumb=ROOT/'media/figures/r32_gate_demo.jpg'
summary_path=ROOT/'results/r32_gate_demo.json'
out_dir.mkdir(parents=True,exist_ok=True)
frame=Image.open(frame_path).convert('RGB')
W,H=1280,720
fps=30
font_candidates=[r'C:\Windows\Fonts\segoeui.ttf',r'C:\Windows\Fonts\arial.ttf']
font_path=next((p for p in font_candidates if Path(p).exists()),None)
font_bold=ImageFont.truetype(font_path,34) if font_path else ImageFont.load_default()
font_title=ImageFont.truetype(font_path,44) if font_path else ImageFont.load_default()
font_small=ImageFont.truetype(font_path,24) if font_path else ImageFont.load_default()
font_mono=ImageFont.truetype(r'C:\Windows\Fonts\consola.ttf',24) if Path(r'C:\Windows\Fonts\consola.ttf').exists() else font_small

def text(draw,xy,s,font,fill=(235,241,248)):
    draw.text(xy,s,font=font,fill=fill)

def card(draw, x,y,w,h, label, value, accent=(58,205,178)):
    draw.rounded_rectangle((x,y,x+w,y+h), radius=14, fill=(24,34,49), outline=(51,68,88), width=2)
    draw.rectangle((x,y,x+7,y+h), fill=accent)
    text(draw,(x+22,y+14),label,font_small,fill=(148,166,188))
    text(draw,(x+22,y+47),value,font_bold)

def make_frame(i):
    t=i/fps
    phase=0 if t<2.8 else 1 if t<5.6 else 2 if t<8.4 else 3 if t<10.4 else 4
    im=Image.new('RGB',(W,H),(10,17,29)); d=ImageDraw.Draw(im)
    text(d,(48,34),'Embodive R32',font_title,(247,250,252))
    text(d,(48,92),'Observation authority before remote control',font_bold,(111,224,199))
    text(d,(48,135),'Official Isaac Sim G1 RGB-D capture · safety-boundary audit',font_small,(158,174,194))
    # image panel
    px,py,pw,ph=48,200,640,480
    d.rounded_rectangle((px-3,py-3,px+pw+3,py+ph+3),radius=12,fill=(31,43,58))
    img=frame.resize((pw,ph),Image.Resampling.NEAREST)
    im.paste(img,(px,py))
    # candidate bbox from actual audit: x=245,y=226,w=7,h=4 in 320x240
    bx,by,bw,bh=245*2,226*2,7*2,4*2
    d.rectangle((px+bx,py+by,px+bx+bw,py+by+bh),outline=(255,100,91),width=5)
    d.rounded_rectangle((px+18,py+18,px+312,py+60),radius=8,fill=(11,19,31))
    text(d,(px+32,py+28),'native frame · 320 × 240',font_small)
    # right panel
    rx=742
    if phase==0:
        heading='1 · Receive a real frame'; sub='No simulator pose is sent to the provider.'
        accent=(93,175,255)
    elif phase==1:
        heading='2 · Gate the visual candidate'; sub='A 14-pixel component is too small to trust.'
        accent=(255,166,77)
    elif phase==2:
        heading='3 · Stop before provider dispatch'; sub='The weak observation never receives a semantic lease.'
        accent=(255,100,91)
    elif phase==3:
        heading='4 · Stop before local IK'; sub='No joint chunk can be emitted from an invalid target.'
        accent=(255,100,91)
    else:
        heading='Evidence boundary'; sub='A safety result, not a task-success claim.'
        accent=(111,224,199)
    text(d,(rx,205),heading,font_bold,accent)
    text(d,(rx,252),sub,font_small,(192,205,220))
    card(d,rx,320,228,116,'component area','14 px',accent if phase>=1 else (93,175,255))
    card(d,rx+248,320,228,116,'confidence','0.62',(255,166,77) if phase>=1 else (93,175,255))
    card(d,rx,462,228,116,'provider calls','0',(111,224,199) if phase>=2 else (93,175,255))
    card(d,rx+248,462,228,116,'joint chunks','0',(111,224,199) if phase>=3 else (93,175,255))
    d.line((rx,620,rx+476,620),fill=(51,68,88),width=2)
    text(d,(rx,642),'physical robot commands  ·  0',font_mono,(229,236,244))
    # timeline
    d.line((48,694,688,694),fill=(51,68,88),width=4)
    d.ellipse((48+int(min(t,12)/12*640)-6,688,48+int(min(t,12)/12*640)+6,700),fill=accent)
    return im

for i in range(int(12*fps)):
    make_frame(i).save(out_dir/f'frame_{i:04d}.png')
# thumbnail at evidence boundary
thumb=make_frame(11*fps+10).resize((960,540),Image.Resampling.LANCZOS)
thumb.save(out_thumb,quality=92)
# encode
subprocess.run(['ffmpeg','-y','-loglevel','error','-framerate',str(fps),'-i',str(out_dir/'frame_%04d.png'),'-c:v','libx264','-pix_fmt','yuv420p','-crf','22','-movflags','+faststart',str(out_video)],check=True)
sha=hashlib.sha256(out_video.read_bytes()).hexdigest()
summary={
  'artifact':'media/r32_gate_demo.mp4',
  'source_capture':'results/isaac/embodive_r32_right_approach_20261220_0742',
    'source_frame_artifact':'media/figures/r32_approach_rgb.png',
  'duration_s':12.0,'fps':fps,'resolution':[W,H],
  'purpose':'visualize the real RGB-D observation gate and its HOLD boundary',
  'claim_boundary':'framework safety demonstration; not Skydive performance, task success, or physical-robot evidence',
  'observed':{'component_area_px':14,'confidence':0.62,'provider_dispatches':0,'lease_issued':False,'joint_chunks':0,'physical_robot_commands':0},
  'sha256':sha,
  'generated_from':'tools/media/r32_gate_movie.py'
}
summary_path.write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
print(json.dumps(summary,indent=2))
