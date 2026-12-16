# Embodive

**A simulation workbench for translating a visual agent's decisions into local robot actions.**

[中文实验报告](docs/report_zh.html) · [云端对照视频](media/cloud_g1.mp4) · [物理回放](media/g1_sort.mp4) · [English](docs/index.html) · [复现协议](docs/PROTOCOL.md) · [云端首答 A](evidence/live_g1_color_a/summary.json) · [物理评分 A](evidence/live_g1_color_a/physics.json) · [云端首答 B](evidence/live_g1_color_b/summary.json) · [物理评分 B](evidence/live_g1_color_b/physics.json) · [三组对照](evidence/bins_audit.json)

![智元 G1 在 Isaac Sim 中执行已录决策的回放](media/g1_cover.png)

Embodive 将低频视觉决策和高频执行分开。云端看一张图，按任务指令输出有限的决策。本地检查首答、映射对象、规划动作、控制接触和释放。当前版本只接仿真，没有真机接口。控制器不调用 π 系列权重。

### 智能体从哪里接入

在项目目录执行 `python -B agent_api.py` 可查看动作格式，并离线回放三条归档首答。无需登录，不运行仿真。框架保留图像摘要、请求编号、超时和物理编号映射，智能体只需看图和指令。以下是一个用归档画面重放首答的可运行例子。

```python
from PIL import Image
from agent_api import AgentPort, digest
from real_batch import contract

port = AgentPort()
path, task = contract("g1_color_a")
frame = Image.open(path).convert("RGB")
req, rgb = port.begin("g1", task["prompt"], frame)
instruction, pixels = req.payload(rgb)
# 离线示例。接入时由传输层提供实际首答和已写出像素的摘要。
intent = port.submit(req.request_id, "13|2|4", sent_sha256=digest(pixels), current_view=frame)
print(intent.decision, intent.destinations)
```

这个例子的物理 ID 分组是 `24|3|1`，篮位依次为中、左、右。将相同接口用于 X5 的 `point` 模式时，结果是图像像素坐标。固定桌面的映射要求相同的物块左右顺序。输出还需交给对应的仿真规划器检查，无法直接驱动硬件。参阅[请求生命周期与接入边界](docs/PROTOCOL.md#agent-interface)。

## Skydive → 智元 G1 → 物理验收

**两条新指令，同一张未编号的俯视图，两次独立的物理重置。** Skydive 经非官方 Freefall 对每条规则作答一次。执行器把画面从左到右的位置编号转换成物理对象 ID，用已知抓位求逆运动学。每局启动全新 Isaac Sim 6.2 场景。两局均完成四次夹取、持物搬运、释放、稳定落在指定篮内和双臂归位。

![云端收到的无标注外部视图，原始 960×540 版本](media/g1_input.jpg)

图像由 G1 仿真初始记录重绘。外部相机面向桌面，发给模型时放大为 1280×720。画面从左到右为青、紫、黄、橙四块。分组输出的槽位顺序为中间蓝篮、左边绿篮、右边橙篮。

| 规则 | 模型首答（画面序号） | 物理 ID 分组 | 首帧写入至首答 | 稳定落篮 |
|---|---|---|---:|---:|
| 青黄一组、紫、橙 | `13\|2\|4` | `24\|3\|1` | 2.340 s | 4/4 |
| 紫黄一组、青、橙 | `23\|1\|4` | `34\|2\|1` | 3.596 s | 4/4 |

这两次测试测的是单帧视觉分组与物理执行。两个动作分组都在开发阶段出现过。初始视角、摆放和夹位固定，使用四个 65 g 自由刚体方块。仿真开始后不写入物体姿态，不绑定夹爪。双侧接触确认通过后才继续搬运。两局重置误差均为 0 mm。模型没有持续观察手臂，也没有判断是否落稳。

每局 13,758 个物理步，仿真时长 57.325 秒。两次 Kit 启动分别耗时 10.891 和 2.231 秒，含场景装配的执行器阶段分别为 29.057 和 27.978 秒。上述首答计时包括媒体与网络，不含启动登录。先收集两次首答再串行执行物理任务，分阶段计时不能相加当作在线任务时延。

### 三组物理对照

另对早先的分篮指令做三次独立回放。完整的物理搬运要求同一物体双侧接触且高于静止位置 50 mm 至少连续 0.30 秒，到篮上方仍被夹持，松爪后物体底面投影位于指定篮内并保持稳定。最后检查双臂归位。

| 条件 | 按指令搬运 | 按原分类规则验收 |
|---|---:|---|
| 早先的分组 | 4/4 | 通过 |
| 互换 2、3 号的目标 | 4/4 | 未通过，仅 2、3 号的臂轨迹与落篮改变 |
| 原臂轨迹，强制全开爪 | 0/4 | 没有夹起或入篮 |

逐步日志验证了开爪组关节指令的一致性。交换组的 Kit 外层进程返回 0，内部验收状态为 1。保留两者，按任务验收与轨迹计分。视频用 30 Hz 记录的实际机器人变换和 240 Hz 物体状态重建，播放速度为仿真时钟的两倍。

### 物块偏移时，修正抓位有没有用？

用同一条已录的云端分组比较两种本地控制器。在两个开发场景量过偏移范围后，预先冻结另外八个场景和方法顺序。每个场景都分别从同一初态独立执行固定抓位与单帧 RGB 修正。控制器通过初始图的颜色质心估计每件物体的 Y 方向偏移，不改分组或落点。外视图由建模初态重绘。场景处于静置前，静置后的物体位置只供评分。

| 八组未见偏移 | 固定抓位 | 单帧修正 |
|---|---:|---:|
| 整局完成且归位 | 2/8 | 8/8 |
| 确认抓起 | 32/32 | 32/32 |
| 完整搬运与稳定落篮 | 26/32 | 32/32 |
| Y 定位误差中位数 | 17.00 mm | 0.48 mm |

六组从失败变为成功，另外两组都成功。六次差异全部发生在 4 号块最终放置的判定，抓起数相同。每次定位增加的墙钟开销中位数约 132 ms，含两张图读取，不含渲染或云端调用。全部使用同一视角、物块和已录分组，无法外推到不同物体或未经标定的相机。见 [冻结协议](evidence/offset_eval01/protocol.json)、[成对结果](evidence/offset_eval01/results.json) 和单列的 [开发记录](evidence/offset_dev01/results.json)。

三张实际末帧还做了[固定视角 RGB 诊断](evidence/visual_check.json)。两条分组规则分别只接受匹配的一局，张爪对照在两条规则下均被拒绝。此检查由本地图像代码完成，只核对方块的可见位置。物理评分另用接触、姿态与释放记录。

## RoboDojo 的独立抓取实验

[黑色充电宝的原始头部相机图](evidence/x5_d7/head.png) · [云端输入](evidence/live_x5_d7/input.png) · [首答](evidence/live_x5_d7/summary.json) · [重置检查](evidence/x5_anchor2/x5_d7/transfer.json) · [成功终帧](evidence/x5_anchor2/x5_d7/end.jpg)

[General Pickup](https://robodojo-benchmark.com/doc/sim-tasks/general-pickup/) 采用双臂 ARX X5。开发布局 7 要求把黑色充电宝抬起 10 厘米。Skydive 一次返回 `418,391`，从首帧写入到收到回答历时 1.249 秒。将坐标换算为头图像素 (267,187)。三个版本重置环境后复用同一云点，核验相机、指令、关节和像素对齐。云端读取的是归档帧，三次重置后都在动作开始前完成本地规划。原生奖励达到成功条件时，本地适配器将任务得分记为 100。

| 本地规划的改动 | 执行步数 | 任务得分 |
|---|---:|---:|
| [初始规划](evidence/x5_delayed7_cloud/results.json) 选择了离云点约 74.5 mm 的候选 | 129 | 0 |
| [局部短轴](evidence/x5_anchor1/results.json) 把抓位约束到云点附近 | 129 | 0 |
| [单目厚度修正](evidence/x5_anchor2/results.json) 同时影响投影、接近角度和夹持高度 | 110 | 100 |

最后一版在仿真时间 4.4 秒时抬起 **106.9 mm**。同一开发场景用于诊断和修改控制器，三次试验只涉及一次模型定位。另一次[本地检测器对照](evidence/x5_delayed7_dino/results.json)没有找到对向夹持位置。初始头图的材质尚未完全加载。首次开发进程继续重置到布局 6 时未通过稳定性检查。布局 8 的[首次预热](evidence/x5_warm8/results.json)未能读到图像，[第二次](evidence/x5_warm8b/results.json)因读取时钟的接口层级有误而中止，两次都没有发出动作。

### 六个预先冻结的 RoboDojo 布局

**本地 Grounding DINO Tiny（CPU）与动作规划通过 4/6，全部六局都有原生判定。** 每局在独立进程中取一张头部图，按指令选取通过尺寸和面积筛选的最高分框，生成一条最多 200 个控制步的轨迹。原生评分只用于验收和终止。无重试，推理时暂停物理仿真。完整记录见[逐局图像与时延](docs/general_pickup.html)、[冻结清单](evidence/x5_reference01/manifest.json)和[批次结果](evidence/x5_reference01/results.json)。

| 布局 | 物体 | 控制步 | 末态相对起点高度 | 任务得分 |
|---|---|---:|---:|---:|
| 0 | 薄荷绿剪刀 | 109 | +107.2 mm | 100 |
| 1 | 淡紫色塑料铲 | 105 | +107.2 mm | 100 |
| 2 | 海螺 | 133 | 约 0 mm | 0 |
| 3 | 白色玩具车 | 106 | +104.7 mm | 100 |
| 4 | 蓝色赛车模型 | 99 | +103.6 mm | 100 |
| 5 | 薄荷绿闹钟 | 124 | −22.6 mm | 0 |

海螺那局首框覆盖了风扇，末帧中风扇已倒下。闹钟那局的首框覆盖目标，但末帧显示闹钟翻倒，未达到抬升要求。原生抓取分数不能反映对非目标物的全部扰动。另在开发布局 8 用[五次状态记录](evidence/x5_warm8c/x5_d8/warmup.json)确认预热没有推进物理时钟或关节。画面加载后，模型把黄色卷尺认作黄色条纹滚筒，[原生验收](evidence/x5_warm8c/results.json)失败。

两个开发画面上的[提示词对照](evidence/probe01/results.json)只改类别描述，记录检测框中心首次落入人工参考框的排名。充电宝从第 3 升到第 2，滚筒从保留的四个候选均未命中变为第 3。两张图均未让目标排到第一，无法据此决定执行抓取。

[Skydive-RUA 的 RoboDojo 报告](https://github.com/Roboparty/skydive-RUA/blob/main/docs/robodojo/README.md)在 Skydive JSON 配置中记录 2/6，使用 1,500 步预算且推理时仿真继续运行。本地六局没有调用 Skydive。模型、时间推进和动作预算都不同，不能按分数比值宣称追平或提升两倍。

六局整局墙钟合计 1,357.3 秒，包括启动、重置、检测、规划、执行和退出。第 0 局仅模型加载就用了 130.0 秒。完整实验保留这些成本，另对已录图像做常驻模型测量。

## 本地运行

基础演示需要 Python 3.10+ 和 Pillow。完整测试和离线核验需要 Python 3.11+、Pillow、NumPy、SciPy 和 OpenCV。可在独立 Python 3.13 环境中用 [requirements-verify.txt](requirements-verify.txt) 安装本次验收用的四项依赖。浏览器演示只监听回环地址，支持手动分篮与中断，不消耗云端额度。

```sh
python -B server.py --port 18775
# http://127.0.0.1:18775
python -B -m unittest discover -q
python -B verify.py
```

用 Linux、FFmpeg 和 DejaVu 字体从归档记录重建演示视频。程序会复核输入像素、冻结的答案、记录顺序、每件物体的终点和双臂归位。

```sh
python -B make_media.py evidence/sort_20261217_014402 results/demo_export
```

## 早期分篮和动作调度实验

### Skydive 实际调用与合成桌面

[观看合成桌面分篮回放](media/sort.mp4)

通过非官方 [Freefall v0.7.0](https://github.com/colonelpanic8/freefall) 建立隔离会话。只发合成画面与指令。解析会话建立后首个完整的 `computer.text`。每轮只允许一个答案，编号必须恰好覆盖四件物体。云端没有拿到答案文件。执行器掌握物体位置，采用运动学抓附与释放。演示视频用记录的状态重绘。

| 随机种子 | 首答，依次为车、表、相机 | 接口计时（秒） | 完整归位 |
|---|---|---:|---|
| 1239146168 | 24 / 3 / 1 | 0.954 | 4/4 |
| 18421 | 21 / 4 / 3 | 1.260 | 4/4 |
| 18422 | 32 / 1 / 4 | 4.503 | 4/4 |
| 18423 | 12 / 3 / 4 | 6.230 | 4/4 |
| 18424 | 24 / 1 / 3 | 3.580 | 4/4 |
| 18425 | 24 / 3 / 1 | 3.900 | 4/4 |

首局为探索，后五局预先指定种子。六次任务全部完成，24 个编号全部放对。种子连续且编号使用 seed+1 重排，因此这些结果不能当成独立同分布采样。历史计时从媒体适配器准备首帧 RGB 到收到首个完整文本，包括编码与网络，无法推出云端纯推理时间或服务端首次看到图像的时刻。当前适配器将时间戳移至写入并刷新之后。归档只包含经过筛选的结果，没有原始会话或凭据。

### 智元 G1-OmniPicker 抓杯物理实验

在 Isaac Sim 6.2 中，用已知位姿的同一抓杯轨迹执行 2,245 个物理步，240 Hz，仿真时间均为 9.354 秒。每 12 步组成一个窗口。延时由本地工作线程注入，抓杯策略是脚本。各正例指令哈希相同，最大抬升 83.374 mm。全开爪负控没有抓起杯子。

| 调度 | 请求次数 | 循环墙钟（秒） |
|---|---:|---:|
| 无注入延时 | 188 | 4.744 |
| 每窗口同步等待 150 ms | 188 | 33.382 |
| 每八窗口同步等待 150 ms | 24 | 8.046 |
| 八窗口块，提前四窗口请求 | 46 | 9.017 |

在三组注入延时的运行里同步八窗口最快，单次对照的循环耗时比为 4.15。它只说明减少等待的潜力，不能推断物理运动更快或机器人策略胜过已训练的 VLA。计时不含场景加载。详细数据见 [原记录](evidence/cup.json) 和 [张爪负控](evidence/open_control.json)。复跑物理实验依赖独立的 GenieSim 工作区及其场景和执行脚本。第三方模型、仿真资产与客户端二进制均未打包。

## 设计与评价

- `bridge.py`、`motion.py`、`table.py` 将轮次、版本、动作边界、分组不变量和终止条件放在执行端。云端不执行任意代码。
- `channel.py` 只接受首个完整文本动作，核对首帧哈希和时间。无效首答不能被后续答案覆盖。
- `trace_chunks.py` 可离线重放有延迟的动作队列。在线物理计时在 `isaac_chunks.py`。方法借鉴 [π0.5](https://arxiv.org/abs/2504.16054) 和 [Real-Time Chunking](https://arxiv.org/abs/2506.07339) 的分层与时间重叠思路。
- `python -B compare.py baseline.jsonl candidate.jsonl` 对相同布局和种子进行配对比较。全部失败、超时、工程中止计入预算。要求至少 25 个布局，按布局成对重采样，吞吐比区间下界至少 2 且成功率差下界非负。当前没有达到这个证据标准。
- [OpenAI Skydive](https://openai.com/index/meet-skydive/) 提供视觉决策。[Skydive-RUA](https://github.com/Roboparty/skydive-RUA) 是外部参照。此工程独立实现控制链，没有把分篮与抓杯结果折算为对方的 RoboDojo 抓取分数。

Private research preview · simulation only · no robot hardware commands.
