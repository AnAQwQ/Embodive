<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="brand/Embodive-dark.svg">
    <img src="brand/Embodive-bod.svg" alt="Embodive" width="400">
  </picture>
</h1>

<p align="center">
  <a href="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml"><img src="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml/badge.svg?branch=main" alt="Repository checks"></a>
  <a href="docs/PROTOCOL.md#g1-physics"><img src="brand/linux.svg" alt="Linux · Simulation"></a>
  <a href="docs/PROTOCOL.md#portable-evidence"><img src="brand/windows.svg" alt="Windows · Replay"></a>
  <a href="requirements-verify.txt"><img src="brand/python.svg" alt="Python 3.11+"></a>
  <a href="docs/PROTOCOL.md"><img src="brand/isaac.svg" alt="Isaac Sim 6.2 and 5.1"></a>
</p>

<p align="center">
  <a href="README.md"><kbd> English </kbd></a> &nbsp; <strong>简体中文</strong>
</p>

<p align="center">
  <strong>Embodive 是为 OpenAI Skydive 独立开发的机器人控制框架。</strong><br>
  Skydive 看图分配目标。Embodive 在本地仿真中规划轨迹、执行抓取并验收结果。
</p>

<p align="center">
  <a href="#演示视频">演示视频</a> &nbsp;·&nbsp;
  <a href="#任务耗时">任务耗时</a> &nbsp;·&nbsp;
  <a href="#快速上手">快速上手</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">复现协议</a> &nbsp;·&nbsp;
  <a href="docs/RECOVERY.md">抓空恢复</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="智元 G1 将方块分篮，左侧是机器人全景，右侧是桌面俯视图"></a>
  <br><sub>AgiBot G1-OmniPicker &nbsp; / &nbsp; Isaac Sim 6.2 &nbsp; / &nbsp; 240 Hz PhysX &nbsp; / &nbsp; <a href="media/g1_sort.mp4">2 倍速全景</a> &nbsp; · &nbsp; <a href="media/g1_head.mp4">原速头部与腕部视角</a></sub>
</p>

## 演示视频

| [![G1 头部、腕部和全景三视角](media/g1_head.jpg)](media/g1_head.mp4) | [![固定抓位与修正抓位的落篮对照](media/g1_offset.jpg)](media/g1_offset.mp4) | [![X5 头部快照和夹爪反馈](media/x5_pickup.jpg)](media/x5_pickup.mp4) |
| :--- | :--- | :--- |
| [**G1 · 四件分篮**](media/g1_head.mp4) · 57 秒<br>按仿真原速播放，腕部画面随左右臂切换。 | [**G1 · 偏移 16 毫米**](media/g1_offset.mp4) · 18 秒<br>两次都抓起了黄块，其中一次却把它叠在青块上。 | [**X5 · 抓取充电宝**](media/x5_pickup.mp4) · 14 秒<br>开发试验的四张头部快照，配合 25 Hz 机械臂反馈。 |

以上 G1 视频按仿真位姿记录重建，原始决策使用[外部俯视图](media/g1_input.jpg)。另见[原生 RTX 头部相机实验](docs/EXPERIMENTS.zh-CN.md#原生头部相机)。[对比两条指令](media/cloud_g1.mp4) · [观看抓空恢复](evidence/recovery_eval1/retry1.mp4)

## 框架如何工作

给 Skydive 一张没有编号的桌面图，再告诉它「青色和黄色放一起，紫色放左边，橙色放右边」。这次它的完整回复只有 `13|2|4`。

| 阶段 | 谁来做，怎么做 |
| :--- | :--- |
| **决策** | Skydive 按画面从左到右给方块编号，分成三组。三组依次对应**中、左、右**三个篮子。 |
| **规划** | Embodive 检查每个方块是否恰好出现一次，把画面编号映射到物理对象，再根据标定结果求解双臂轨迹。 |
| **执行** | 控制器确认夹爪两侧都接触到目标，才开始搬运。开启恢复策略后，抓空时可以归位、重新拍摄 RGB 图并重算一次抓位。 |
| **验收** | 仿真器检查目标是否被抬起、到达篮上方时是否仍被夹住、释放后是否稳定落篮，以及双臂是否归位。 |

[智能体接口](embodive/agent_api.py) · [运动规划](experiments/g1/g1_bins.py) · [抓空恢复](experiments/g1/g1_recover.py) · [物理评分](experiments/g1/g1_bins_sim.py)

归档实验通过非官方客户端 [Freefall](https://github.com/colonelpanic8/freefall) 连接 Skydive，关节指令全部由本地生成。[相机说明](docs/PROTOCOL.md#camera-path)

## 任务耗时

智元 G1 完成一局四件分篮，**服务器实际耗时中位数为 33.544 秒**。计时从用已存决策启动规划开始，到仿真进程退出为止。四局用时 31.666–42.994 秒，16 件物体全部正确落篮，每局双臂均归位。

| 计时对象 | 计时范围 | 结果 |
| :--- | :--- | :--- |
| Skydive · 原始两次请求 | 首帧 RGB 写出至收到完整首答，含传输 | A **2.340 秒** · B **3.596 秒** |
| 本地执行 · 四局独立复测 | 规划与逆运动学、Kit 启动、物理仿真、验收、导出回放及退出 | 中位数 **33.544 秒** |
| 仿真时钟 · 每局 | **240 Hz** 共 13,758 步，运动时逐步更新关节目标 | 仿真 **57.325 秒** · 位姿记录 **30 Hz** |

原始实验先收齐两次首答，再分局执行。尚未连续测量从相机采图到任务完成的总延迟。[逐局计时、X5 与复现方法](docs/TIMING.zh-CN.md) · [四局原始记录](evidence/g1_timed01/results.json)

## 快速上手

在仓库根目录用 Python 3.11 或更高版本回放已记录的决策。无需登录、显卡或仿真器。

```sh
python -m pip install Pillow
python -m embodive replay
```

第一条示例会将 `13|2|4` 映射到物理方块编号 `24|3|1`。想手动试试分篮，可以运行 `python -m embodive serve --port 18775`，打开 [localhost:18775](http://127.0.0.1:18775/)。

<details>
<summary><strong>核验归档记录</strong></summary>

建议用独立的 Python 3.13 环境安装锁定版本的依赖。

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
```

这些命令会核对归档数据。重新运行物理仿真请参阅 [Linux 环境配置](docs/PROTOCOL.md#g1-physics)。仓库未附带授权仿真资产、模型权重或账号凭据。

</details>

## 代码导航

[**核心框架**](embodive/) · [**智元 G1**](experiments/g1/) · [**RoboDojo**](experiments/x5/) · [**Skydive**](experiments/cloud/) · [**测试**](tests/) · [**工具**](tools/)

建议从[智能体接口](embodive/agent_api.py)开始阅读。[实验目录](experiments/README.md)列出了每项实验的脚本和记录，[贡献指南](docs/CONTRIBUTING.md)说明项目组织与发布检查。使用 `python -m embodive --help` 查看全部命令。

## 实验结果

**画面不变，只换指令。** 把黄块的搭档从青块改成紫块，Skydive 的首答从 `13|2|4` 变为 `23|1|4`。两次独立重置的智元 G1 仿真共搬运八件，全部稳定落入指定篮子。[两局对照视频](media/cloud_g1.mp4) · [首答 A](evidence/live_g1_color_a/summary.json) · [首答 B](evidence/live_g1_color_b/summary.json)

**抓位过时了怎么办？** 在两个新布局中，重复原动作完成 **0/2** 局，重新观察并规划完成 **1/2** 局。右臂重新抓住橙块，抬升 121 毫米并稳定落篮。左臂没有找到符合约束的新轨迹。[观看恢复视频](evidence/recovery_eval1/retry1.mp4) · [查看两组对照](docs/RECOVERY.md)

| 测试 | 结果 | 条件 |
| :--- | :--- | :--- |
| [智元 G1 原生头部相机](docs/EXPERIMENTS.zh-CN.md#原生头部相机) | 首答正确 **2/2**，放稳 **8/8** | 同一张 [RTX 原图](evidence/g1_head01/run03/head.png)，两条指令，分别重建物理场景。 |
| [智元 G1 抓位修正](evidence/offset_eval01/results.json) | 整局完成 **2/8 → 8/8** | 对比固定抓位和单帧视觉修正。两组都抓起了 32/32 件，差异来自最终放置。 |
| [RoboDojo 桌面抓取](evidence/x5_reference01/results.json) | 抬升达标 **4/6** | ARX X5 双臂、头部相机和本地 CPU 检测器。 |
| [X5 与 GPU 检测并行](evidence/validation_a/results.json) | 抬升达标 **0/3** | 使用三个不同布局。另列的[开发复测](evidence/revision_a/results.json)通过 1/2。 |

智元 G1 使用自建桌面和四个彩色方块。X5 是不同机器人上的独立任务。[RoboDojo 协议核查](docs/MATCHING.md)列出了与 Skydive-RUA 配对比较还缺少的条件。

[完整实验手册](docs/EXPERIMENTS.zh-CN.md) · [复现协议](docs/PROTOCOL.md) · [归档数据](evidence/)
