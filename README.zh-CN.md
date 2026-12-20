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

## 框架一览

Embodive 位于视觉智能体和机器人之间。Skydive 是可替换的云端解释器，
只提出受限意图。物体身份、时序关联、几何安全、截止时间、动作、撤销和
最终验收都留在机器人侧。

```text
RGB / 深度 ──► 本地感知 + 身份历史
                       │
任务文本 ──► Skydive 或其他后端 ──► 受限候选意图
                       │              （没有执行权）
                       └──► 本地拒绝、几何守卫、时间票据
                                    │
                            串行控制器
                                    │
                       接触 / 放置 / 恢复审计
```

后端通过意图边界替换。答案缺失、过期、冲突或撤销都会变成 `WAIT`。
时序核心维护有限的可能置换，不会把历史决策当成当前动作。只有所有剩余
解释都同意下一步安全动作时才继续。请看[时序控制交互说明](docs/temporal.html)
和[复现实验协议](docs/PROTOCOL.md)。

R32 新增了后端无关的邮箱和审计。每个场景 epoch 最多保留一个在途请求和
一个最新待发送请求。云端取消是尽力而为，旧答、重复答、过期答和跨 epoch
答复只能进入单调时钟 trace，不能进入控制器。`ReplayBackend` 可以在不访问
网络的情况下注入延迟、丢答、重复答和取消竞态。

最新的 R32-I/R32-B 已在官方 G1 右腕相机上完成真实 RGB-D 归档。适配器会拒绝
全黑图像、全无效深度、相机键不一致和形状不一致的帧。通过校验的帧进入匿名
tracker、allowlist provider view、语义邮箱和本地重规划，旧观测或假设变化会
进入 `HOLD`。这仍是带回放后端的传感器模型桥接审计，不是 Skydive 性能或真机
成功率。
R32-P 又增加了 stdlib-only 的隔离 Provider 边界。输入不含仿真路径或真值字段，
注入 `sim_pose` 会在本地执行前被拒绝。R32-M 把 RGB-D 作为一个请求级媒体授权，
绑定 request、audience 和 frame，并原子地拒绝过期与重放。两项审计都只验证权限
和传输契约，`physical_robot_commands=0`，不代表 Skydive 性能或视觉任务成功率。
R32-V 进一步让隔离的 stdlib Provider 真正消费同一份 RGB-D 字节并校验摘要，
再把语义提案交给本地重规划。这仍是传感器模型契约结果，不是 Skydive 调用、任务
成功率或真机结果。
R32-K 在语义租约之后加入了本地 G1 IK 适配边界。它要求 calibration、当前七个
关节状态和任务侧的接近姿态，再调用注入的 IK solver，并通过关节 envelope 限幅。
测试确认目标扰动会改变动作块，缺少 calibration 会 `HOLD`。右腕相机还缺动态的
camera-to-base 运动学，所以这仍是适配器契约结果，不是可执行 G1 策略。
随后用官方 `UsdIKFKSolver` 做了只规划不执行的硬门。归档帧里的 11 像素启发式
track 在十组 yaw/tilt 候选下全部 `HOLD/ik_infeasible`，没有接受关节动作块，也没有
机器人命令。修好感知目标和右腕相机动态运动学前，不启动配对任务批次。

模块边界见[框架结构说明](docs/ARCHITECTURE.zh-CN.md)，操作者契约见[操作者架构](docs/OPERATOR_ARCHITECTURE.zh-CN.md)。

当前结果分开记录。本地 CPU 实验验证守卫和时序，Freefall 兼容的媒体路径
保持离线。这里不暗示 OpenAI Skydive 有公开 API，也不允许云端回答直接写入
机器人状态。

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

R32 的官方腕部相机采集已经能得到有效 RGB-D，但在执行脚本化 approach 阶段后，画面仍主要包含机器人本体和夹爪，没有可用的任务目标。当前红色启发式检测器选中了 14 个像素的夹爪区域。这是一次有效传感器渲染和负向感知证据，不计入任务成功率，也不会被当作 IK 成功。

本地 G1 IK 适配器也已加入状态绑定的标定解析接口。只有拿到完整的当前七关节状态，本地运行时才会重新得到腕部相机到基座的变换，然后进入 IK 和动作块限制。云端提供方仍然不能返回关节指令。

## 框架如何工作

控制面现在有两道本地门。`ObservationAuthority` 在请求云端前拦截弱候选和旧帧，`LeaseAuthority` 在响应后再次检查，只有通过后才建立短时语义租约。IK 和动作限制仍是独立的第三道边界。

给 Skydive 一张没有编号的桌面图，再告诉它「青色和黄色放一起，紫色放左边，橙色放右边」。这次它的完整回复只有 `13|2|4`。

| 阶段 | 谁来做，怎么做 |
| :--- | :--- |
| **决策** | Skydive 按画面从左到右给方块编号，分成三组。三组依次对应**中、左、右**三个篮子。 |
| **规划** | Embodive 检查每个方块是否恰好出现一次，把画面编号映射到物理对象，再根据标定结果求解双臂轨迹。 |
| **执行** | 控制器确认夹爪两侧都接触到目标，才开始搬运。开启恢复策略后，抓空时可以归位、重新拍摄 RGB 图并重算一次抓位。 |
| **验收** | 仿真器检查目标是否被抬起、到达篮上方时是否仍被夹住、释放后是否稳定落篮，以及双臂是否归位。 |

[智能体接口](embodive/agent_api.py) · [运动规划](experiments/g1/g1_bins.py) · [抓空恢复](experiments/g1/g1_recover.py) · [物理评分](experiments/g1/g1_bins_sim.py)

归档实验通过非官方客户端 [Freefall](https://github.com/colonelpanic8/freefall) 连接 Skydive，关节指令全部由本地生成。[相机说明](docs/PROTOCOL.md#camera-path)

我们又核验了一次官方头部相机。RGB 有内容，但深度缓冲区全部无效（`depth_finite_fraction=0.0`），因此在传感器边界就拒绝了这次输入。记录保存在 `results/isaac/embodive_r32_head_capture_20261220_0815/`，没有调用提供方，也没有发送机器人指令。

同一个目标质量门也接入了隔离像素提供方审计。approach 数据包仍被完整消费和验签，但置信度只有 `0.62`，本地在重新规划前就以 `target_component_too_small` 进入 `HOLD`，媒体重放和仿真真值注入仍会被拒绝。

新的目标质量门会在 IK 前拒绝弱候选。approach 采集中的候选置信度只有 `0.62`，十个官方求解器姿态假设全部保持 `HOLD`，没有产生关节块，也没有机器人指令。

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
