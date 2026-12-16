# Embodive

**A simulation workbench for translating a visual agent's decisions into local robot actions.**

[实验页](docs/index.html) · [云端决策样例](evidence/sort_20261217_014402/summary.json) · [物理计时](evidence/cup.json) · [配对评测](compare.py)

![一次四物件分篮的输入与结果](media/cover.png)

Embodive 把低频视觉决策和高频执行分开。云端只需做一次有边界的决策，例如将四个编号分给三个篮子。本地检查完整性、编译为抓取与放置动作块、执行并验收。当前代码只接仿真。没有真机接口，也没有训练或调用 π 系列权重。

## 本地运行

需要 Python 3.10+ 和 Pillow。浏览器演示只监听回环地址，支持手动分篮与中断，不消耗云端额度。

```sh
python -B server.py --port 18775
# http://127.0.0.1:18775
python -B -m unittest discover -q
```

用 Linux、FFmpeg 和 DejaVu 字体从归档记录重建演示视频。程序会复核输入像素、冻结的答案、记录顺序、每件物体的终点和双臂归位。

```sh
python -B make_media.py evidence/sort_20261217_014402 media
```

## 已测的两条链路

### Skydive 实际调用与合成桌面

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

这次运行里同步八窗口最快，单次对照的循环耗时比为 4.15。它只说明减少等待的潜力，不能推断物理运动更快或机器人策略胜过已训练的 VLA。计时不含场景加载。详细数据见 [原记录](evidence/cup.json) 和 [张爪负控](evidence/open_control.json)。复跑物理实验依赖独立的 GenieSim 工作区及其场景和执行脚本。第三方模型、仿真资产与客户端二进制均未打包。

## 设计与评价

- `bridge.py`、`motion.py`、`table.py` 将轮次、版本、动作边界、分组不变量和终止条件放在执行端。云端不执行任意代码。
- `channel.py` 只接受首个完整文本动作，核对首帧哈希和时间。无效首答不能被后续答案覆盖。
- `trace_chunks.py` 可离线重放有延迟的动作队列。在线物理计时在 `isaac_chunks.py`。方法借鉴 [π0.5](https://arxiv.org/abs/2504.16054) 和 [Real-Time Chunking](https://arxiv.org/abs/2506.07339) 的分层与时间重叠思路。
- `python -B compare.py baseline.jsonl candidate.jsonl` 对相同布局和种子进行配对比较。全部失败、超时、工程中止计入预算。要求至少 25 个布局，按布局成对重采样，吞吐比区间下界至少 2 且成功率差下界非负。当前没有达到这个证据标准。
- [OpenAI Skydive](https://openai.com/index/meet-skydive/) 提供视觉决策。[Skydive-RUA](https://github.com/Roboparty/skydive-RUA) 是外部参照。此工程独立实现控制链，没有把分篮与抓杯结果折算为对方的 RoboDojo 抓取分数。

Private research preview · simulation only · no robot hardware commands.
