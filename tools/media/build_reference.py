"""Build the offline RoboDojo report after the six-layout archive is complete.

Run python -m tools.media.build_reference from a checkout containing evidence/. Only the
final suite result can authorize publication. Individual case files are never
used to predict missing rows. No simulator or model dependencies are required.
"""

from collections import Counter
import hashlib
from html import escape
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile


ROOT = Path(__file__).resolve().parents[2]
TAG = "x5_reference01"
IDS = list(range(6))
STATUS = {
    "success": "成功", "execution_failed": "执行未成功", "no_plan": "无可行计划",
    "no_detection": "未获得有效框", "abort": "中止", "timeout": "超时",
    "not_started": "未启动",
}
UNSCORED = {"abort", "timeout", "not_started"}
TIMES = (
    ("kit_launch_s", "Kit 启动"), ("reset_s", "环境重置"), ("warm_camera_s", "相机预热"),
    ("perception_wall_s", "感知"), ("planning_wall_s", "规划"), ("motion_wall_s", "动作执行"),
)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def check_trial(folder, row, weights):
    """Cross-check the published subset with the suite's native score record."""
    i = row["layout"]
    summary = json.loads((folder / "summary.json").read_bytes())
    det = summary["detection"]
    require(summary["layout"] == i and summary["task"] == "general_pickup"
            and summary["mode"] == "dino" and summary["native_limit"] == 200
            and summary["paused"] is True and det["device"] == "cpu"
            and det["weights_sha256"] == weights, f"布局 {i} 的任务或模型不一致")
    require(isinstance(summary["instruction"], str) and summary["instruction"].strip(),
            f"布局 {i} 缺少原始指令")
    steps, planned = summary["steps"], summary["planned"]
    require(type(steps) is int and type(planned) is int and 0 <= steps <= planned <= 200,
            f"布局 {i} 的动作步数无效")
    for key, field in (("steps", "steps"), ("score", "score"), ("reward", "reward"),
                       ("lift_m", "target_lift_m"), ("motion_s", "motion_wall_s"),
                       ("first_action_s", "first_action_s")):
        require(row[key] == summary[field], f"布局 {i} 的 {field} 与汇总不一致")
    require(all(number(row[key]) for key in ("score", "reward", "lift_m")),
            f"布局 {i} 的原生指标不完整")
    passed = steps > 0 and row["reward"] > .999
    if planned:
        expected = "success" if passed else "execution_failed"
    else:
        expected = "no_detection" if summary.get("failure") == "no_detection" else "no_plan"
    require(row["status"] == expected and summary["success"] is passed
            and (not passed or row["score"] == 100), f"布局 {i} 的验收结果不一致")
    times = [summary[key] for key, _ in TIMES]
    times.extend([det["model_load_s"], det["inference_s"], summary["simulation_s"], summary["wall_s"]])
    if planned:
        times.append(summary["first_action_s"])
    else:
        require(summary["first_action_s"] is None, f"布局 {i} 无动作却记录了首动作时间")
    require(all(number(t) and t >= 0 for t in times) and
            math.isclose(summary["simulation_s"], steps / 25, abs_tol=1e-6),
            f"布局 {i} 的计时缺失或无效")
    require(hashlib.sha256((folder/"head.png").read_bytes()).hexdigest()==summary["head_sha256"],
            f"布局 {i} 的检测输入不同")
    for name in ("render24.jpg", "end.jpg"):
        path = folder / name
        data = path.read_bytes()
        require(data.startswith(b"\xff\xd8\xff") and data.endswith(b"\xff\xd9"),
                f"布局 {i} 的 {name} 缺失或传输未完成")
    return summary


def load(root):
    evidence = root / "evidence"
    suite = evidence / TAG
    results = json.loads((suite / "results.json").read_bytes())
    raw = (suite / "manifest.json").read_bytes()
    require(hashlib.sha256(raw).hexdigest() == results["manifest_sha256"], "冻结清单校验失败")
    manifest = json.loads(raw)
    require(manifest["tag"] == TAG and manifest["ids"] == manifest["reset_seeds"] == IDS
            and manifest["config_seed"] == 0 and manifest["cap"] == 200
            and manifest["paused"] is True and manifest["independent_processes"] is True
            and manifest["on_failure"] == "count as zero, no retry"
            and manifest["policy"] == "top valid box only"
            and manifest["flags"] == ["--mode", "dino", "--detector-device", "cpu",
                                     "--anchor", "--slender", "--warm-camera", "--capture-end"],
            "冻结清单与六局本地检测协议不一致")
    weights = manifest["detector"]["model.safetensors"]
    require(number(manifest["deadline_s"]) and manifest["deadline_s"] > 0 and weights,
            "清单缺少时限或模型摘要")
    rows = results["rows"]
    require(results["registered"] == len(IDS) and [row["layout"] for row in rows] == IDS
            and all(type(row["layout"]) is int and row["status"] in STATUS for row in rows),
            "需要六个布局各自唯一且完整的终态")
    require(results["successes"] == sum(r["status"] == "success" for r in rows), "成功数不一致")
    trials = []
    for row in rows:
        i = row["layout"]
        case = suite / f"case_{i}.json"
        if case.exists():
            require(json.loads(case.read_bytes()) == row, f"布局 {i} 单局记录与批次汇总不一致")
        total = row.get("total_s")
        if row["status"] not in UNSCORED or total is not None:
            require(number(total) and total >= 0, f"布局 {i} 缺少整局计时")
        summary = None
        if row["status"] not in UNSCORED:
            summary = check_trial(evidence / f"{TAG}_{i}" / f"x5_d{i}", row, weights)
        trials.append((row, summary))
    return manifest, trials


def seconds(value):
    return "—" if value is None else f"{value:.3f} s"


def status(row):
    name = row["status"]
    style = "ok" if name == "success" else "skip" if name in UNSCORED else "fail"
    return f'<span class="state {style}">{STATUS[name]}</span>'


def instruction(row, summary):
    text = (summary or row).get("instruction")
    return f'<bdi class="instruction">{escape(text)}</bdi>' if text else "未记录指令"


def lift(row):
    mm = row["lift_m"] * 1000
    return f"{0. if abs(mm) < .05 else mm:.1f} mm"


def overview(row, summary):
    i = row["layout"]
    values = [status(row), f'{row["score"]:g}' if summary else "—",
              lift(row) if summary else "—", str(row["steps"]) if summary else "—",
              seconds(row.get("total_s"))]
    fields = "".join(f'<td data-label="{k}">{v}</td>' for k, v in zip(
        ("结果", "任务得分", "终态抬升", "执行步数", "整局墙钟"), values))
    return (f'<tr><th scope="row"><a href="#case-{i}">布局 {i}</a></th>'
            f'<td class="task">{instruction(row, summary)}</td>{fields}</tr>')


def timing(summary):
    det = summary["detection"]
    def entry(label, value):
        return f'<div><dt>{label}</dt><dd>{seconds(value)}</dd></div>'
    main = "".join(entry(name, summary[key]) for key, name in TIMES)
    nested = "".join(entry(name, value) for name, value in (
        ("模型加载", det["model_load_s"]), ("检测推理", det["inference_s"]),
        ("首动作前", summary["first_action_s"]), ("感知至评分", summary["wall_s"]),
        ("仿真时钟", summary["simulation_s"])))
    return (f'<dl class="times" aria-label="分阶段实际耗时">{main}</dl>'
            f'<dl class="times detail" aria-label="重叠计时与仿真时钟">{nested}</dl>')


def case_html(row, summary):
    i = row["layout"]
    header = f"""<article id="case-{i}" aria-labelledby="case-title-{i}">
<div class="line"><h3 id="case-title-{i}">布局 {i}　{status(row)}</h3>
<span class="small">整局墙钟　{seconds(row.get("total_s"))}</span></div>
<p class="command">{instruction(row, summary)}</p>"""
    reason = row.get("error") or row.get("reason") or (summary or {}).get("failure")
    note = f'<p class="reason">记录原因　{escape(str(reason))}</p>' if reason else ""
    if summary is None:
        return header + note + (
            '<p class="small">本局计入六局分母，成功数记 0。汇总没有可核验的原生评分和前后帧。</p>'
            '</article>')
    base = f"../evidence/{TAG}_{i}/x5_d{i}"
    images = "".join(
        f'<figure><a href="{base}/{name}"><img width="640" height="480" loading="lazy" '
        f'src="{base}/{name}" alt="布局 {i}，{caption}，打开大图"></a>'
        f'<figcaption>{caption}</figcaption></figure>'
        for name, caption in (("head.png", "检测输入 · 头部相机"), ("end.jpg", "评测结束时的头部视图")))
    branch = summary.get("branch")
    method = {"box": "检测框", "slender": "细长物体短轴"}.get(branch, branch or "未进入抓取分支")
    return header + f"""
<div class="images">{images}</div>
<p class="facts"><span>任务得分 <b>{row["score"]:g}</b></span><span>奖励 <b>{row["reward"]:g}</b></span>
<span>终态抬升 <b>{lift(row)}</b></span><span>执行 / 计划 <b>{row["steps"]} / {summary["planned"]} 步</b></span>
<span>{escape(method)}</span><a href="{base}/summary.json">单局记录</a></p>
{note}{timing(summary)}</article>"""


CSS = """
:root{--ink:#112e31;--muted:#486261;--teal:#00695c;--line:#cedbd7;--tint:#e8f4ef;
 font:100%/1.72 system-ui,-apple-system,"PingFang SC","Microsoft YaHei",sans-serif;
 color:var(--ink);background:#fafbf8;font-variant-numeric:tabular-nums;scroll-padding:1rem}
*{box-sizing:border-box} body,p,h1,h2,h3,figure,dl,dd{margin:0}
a{color:var(--teal);text-underline-offset:.23em;text-decoration-thickness:1px}
a:hover{text-decoration-thickness:2px}:focus-visible{outline:3px solid #bc5522;outline-offset:4px}
.wrap{width:min(1120px,92%);margin:auto}
.line,nav,.facts,.links{display:flex;align-items:center;flex-wrap:wrap;gap:.6rem 1.3rem}
.line{justify-content:space-between}header{border-bottom:1px solid var(--line)}
header .line,footer .line{padding:1.1rem 0}header a{color:var(--ink);text-decoration:none}
header a:hover{text-decoration:underline}.brand{font-weight:760;font-size:1.4rem;letter-spacing:-.045em}
svg{color:var(--teal);vertical-align:-.32rem;margin-right:.5rem}
nav,footer,.small,figcaption,.links,dt{font-size:.9rem;color:var(--muted)}
.hero{display:grid;grid-template-columns:1fr auto;align-items:center;gap:2rem;padding:clamp(2rem,5vw,4rem) 0}
.kicker{color:var(--teal);font-size:.86rem;letter-spacing:.08em;font-weight:680;margin-bottom:.7rem}
h1,h2,h3{line-height:1.3;letter-spacing:-.025em}h1{font-size:clamp(2rem,4.4vw,3.4rem)}
h2{font-size:clamp(1.55rem,3vw,2rem);margin-bottom:.8rem}h3{font-size:1.25rem}
.intro{margin-top:1rem;max-width:47em;font-size:1.05rem}
.result{color:#e3f4ee;background:var(--ink);padding:1.35rem 2rem;border-radius:12px}
.result b{display:block;color:#91e6cb;font-size:3.15rem;line-height:1.15;margin-bottom:.4rem}
.study,footer{border-top:1px solid var(--line)}.study{padding:2.4rem 0}
table{width:100%;border-collapse:collapse;font-size:.96rem;margin:1.2rem 0}
td,th{padding:.85rem .55rem;border-bottom:1px solid var(--line);text-align:right;white-space:nowrap}
th:first-child,.task{padding-left:0;text-align:left}.task{white-space:normal}
.instruction{overflow-wrap:anywhere;white-space:pre-wrap}
thead th{color:var(--muted);font-size:.86rem;font-weight:560}
.state{display:inline-block;padding:.2rem .62rem;border-radius:5px;font-size:.86rem;font-weight:650;vertical-align:middle;letter-spacing:0}
.ok{background:#dbf2e9;color:#075849}.fail{background:#ffebdf;color:#8a4016}.skip{background:#e8eaf1;color:#3f4a64}
.links{margin-top:1rem}.note{padding:1rem 1.25rem;background:var(--tint);border-left:3px solid var(--teal)}
article{border:1px solid var(--line);background:white;margin-top:1.6rem;border-radius:12px;padding:clamp(1rem,2.2vw,1.7rem)}
article:target{border-color:var(--teal)}.command{font-size:1.1rem;margin:.6rem 0 1rem}
.images{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:1.1rem}
figure a,img{display:block;width:100%}img{height:auto;border-radius:7px;background:#eef3f1}
figcaption{margin-top:.35rem}.facts{margin:1rem 0;font-size:.96rem}.facts a{margin-left:auto}
.reason{overflow-wrap:anywhere;color:#8a4016;margin:.65rem 0}
.times{display:grid;grid-template-columns:repeat(6,1fr);gap:.8rem;background:#edf5f2;padding:1rem;border-radius:8px}
dd{font-size:1.05rem;font-weight:650}.detail{grid-template-columns:repeat(5,1fr);background:none;padding-bottom:.25rem}
.detail dd{font-size:.96rem;font-weight:540}footer{padding-bottom:1.4rem}
@media(max-width:940px){.times,.detail{grid-template-columns:repeat(3,1fr)}
 thead{position:absolute;width:1px;height:1px;overflow:hidden;clip-path:inset(50%)}
 tbody{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:.9rem}
 tr{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:.55rem;background:white;border:1px solid var(--line);border-radius:9px;padding:1rem}
 td,th{padding:0;border:0;text-align:left;font-size:.88rem}
 td[data-label]::before{content:attr(data-label);display:block;color:var(--muted);font-size:.8rem}
 .task{grid-column:1/-1;grid-row:2}td:nth-child(3){grid-column:2/4;grid-row:1;text-align:right}
 td:nth-child(3)::before{display:none}td:last-child{grid-column:1/-1;display:flex;gap:1rem;align-items:center}
 .facts a{margin-left:0}}
@media(max-width:720px){.hero,tbody,.images{grid-template-columns:minmax(0,1fr)}
 .hero{gap:1.3rem}.result{display:flex;align-items:center;gap:1.3rem;padding:1rem 1.4rem}
 .result b{font-size:2.3rem;margin:0}.study{padding:1.8rem 0}
 .times,.detail{grid-template-columns:repeat(2,minmax(0,1fr));padding:.8rem}
 nav{gap:.5rem 1rem}.line{gap:.55rem 1.2rem}.facts{gap:.4rem 1rem}}
@media print{nav,footer{display:none}article,figure,tr{break-inside:avoid}
 .result,.state,.times{print-color-adjust:exact}.wrap{width:100%}}
"""


def render(manifest, trials):
    totals = Counter(row["status"] for row, _ in trials)
    counts = "　·　".join(f"{label} {totals[key]} 局" for key, label in STATUS.items() if totals[key])
    table = "".join(overview(*item) for item in trials)
    cases = "\n".join(case_html(*item) for item in trials)
    version = escape(manifest["versions"]["isaacsim"])
    return f"""<!doctype html>
<html lang="zh-Hans"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ARX X5 六局抓取 · Embodive 实验报告</title>
<style>{CSS}</style>
</head><body id="top">
<header><div class="wrap line">
<a class="brand" href="report_zh.html"><svg aria-hidden="true" width="25" height="26" viewBox="0 0 32 32" fill="currentColor">
<path d="M1 1h30v5H1zm0 10h6v7l9 7 9-7v-7h6v10L16 32 1 21z"/><circle cx="16" cy="15" r="4" fill="#b95f28"/></svg>Embodive</a>
<nav aria-label="报告导航"><a href="#results">六局对照</a><a href="#cases">图像与计时</a><a href="report_zh.html">返回实验报告</a></nav>
</div></header>
<main class="wrap">
<div class="hero"><div><p class="kicker">RoboDojo　/　General Pickup　·　仅仿真</p>
<h1>ARX X5 六局抓取</h1>
<p class="intro">本地 Grounding DINO 在头部相机图像中定位指令指定的物体。几何控制器只使用排名第一的检测框，结合相机标定和双臂关节状态规划动作。RoboDojo 的原生奖励决定抓取是否成功。</p>
</div><div class="result"><b>{totals["success"]} / 6</b>成功局数 / 登记局数</div></div>
<section class="study" id="results" aria-labelledby="result-title">
<h2 id="result-title">六个布局，各一次机会</h2>
<p>{counts}</p>
<table aria-label="六局指令、评测结果和耗时">
<thead><tr><th scope="col">布局</th><th scope="col" class="task">原始指令</th><th scope="col">结果</th>
<th scope="col">任务得分</th><th scope="col">终态抬升</th><th scope="col">执行步数</th><th scope="col">整局墙钟</th></tr></thead>
<tbody>{table}</tbody></table>
<p class="small">点击布局查看首末帧。抬升为目标物体终态相对初态的高度差，保留下降方向。当至少执行一步且原生奖励高于 0.999 时，本地评分器将成功映射为 100 分。其余分数由任务评分函数给出。失败、中止、超时和未启动都保留在六局分母中。破折号表示缺少测量值。</p>
<div class="links"><a href="../evidence/{TAG}/manifest.json">冻结清单</a>
<a href="../evidence/{TAG}/results.json">六局原始汇总</a></div>
</section>
<section class="study" id="cases" aria-labelledby="case-heading">
<h2 id="case-heading">从第一帧到任务结束</h2>
<p>每局使用独立进程，时限 {manifest["deadline_s"]:g} 秒，最多执行 {manifest["cap"]} 步。Isaac Sim {version} 在感知与规划时暂停，动作按 25 Hz 推进。首次采图前先渲染 10 次，接着两轮各渲染 11 次并采图 1 次，期间检查物理状态。左图为最后一次采集的实际检测输入，右图为验收后的 JPEG 预览。</p>
<p class="small" style="margin-top:.8rem">整局墙钟从外层检查开始，包含启动、执行及收尾。浅绿色区域列出各阶段的实际耗时。模型加载和推理已包含在感知耗时内。首动作前从感知开始计至进入动作循环，感知至评分还包括执行。以上计时有重叠，仿真时钟仅随执行步数推进。</p>
{cases}
</section>
<section class="study" aria-labelledby="limits">
<h2 id="limits">这六局评估了哪套方法？</h2>
<p class="note">六局均登记为 CPU 上运行的本地 Grounding DINO 与几何控制器组合，不调用 Skydive，也未使用视觉语言动作模型生成关节轨迹。<a href="report_zh.html#pickup">开发布局 7</a> 另用过 Skydive 的云端点位，没有计入这里的结果。</p>
<p class="intro">分支选择依据首个检测框附近的图像轮廓。细长物体分支沿短轴寻找夹持位置，其余走检测框分支。六个固定布局没有重复试验，不能据此估计其他布局的成功率或比较模型优劣。</p>
</section>
</main><footer><div class="wrap line"><a href="report_zh.html">← 返回 Embodive 实验报告</a><a href="#top">返回顶部 ↑</a></div></footer>
</body></html>
"""


def build(root=ROOT):
    document = render(*load(root))
    target = root / "docs" / "general_pickup.html"
    # Publish only a fully validated report. Leave an existing copy intact on failure.
    with NamedTemporaryFile(dir=target.parent, delete=False) as tmp:
        staging = Path(tmp.name)
        try:
            tmp.write(document.encode("utf-8"))
            tmp.close()
            staging.replace(target)
        finally:
            staging.unlink(missing_ok=True)
    return target


if __name__ == "__main__":
    try:
        print(build())
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise SystemExit(f"资料不完整或不一致，未发布报告。{exc}") from exc
