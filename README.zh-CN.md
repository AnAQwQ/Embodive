<p align="center">
  <img src="brand/banner.png" width="100%" alt="Embodive 从语言指令到双臂操作。机器人分拣方块的概念插画。">
</p>

<p align="center">
  <strong>OpenAI Skydive 看图按指令分组，Embodive 在 Isaac Sim 中完成抓取和分篮。</strong><br>
  Embodive 是一个独立开发的机器人控制框架，用智元 G1 仿真验证视觉推理与双臂操作。
</p>

<p align="center">
  <a href="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml"><img src="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml/badge.svg?branch=main" alt="仓库检查"></a>
  <a href="docs/PROTOCOL.md"><img src="brand/isaac.svg" alt="Isaac Sim 6.2 和 5.1"></a>
  <a href="#快速上手"><img src="brand/python.svg" alt="Python 3.11+"></a>
  &nbsp; <a href="README.md">English</a> · <strong>简体中文</strong>
</p>

<p align="center">
  <a href="#同一张图两条指令">核心实验</a> &nbsp;·&nbsp;
  <a href="#工作原理">工作原理</a> &nbsp;·&nbsp;
  <a href="#演示视频">演示视频</a> &nbsp;·&nbsp;
  <a href="#实验结果">实验结果</a> &nbsp;·&nbsp;
  <a href="#快速上手">快速上手</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">复现协议</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="智元 G1 双臂将四个方块分到三个篮子，左侧是全景，右侧是俯视图"></a>
  <br><sub>G1-OmniPicker &nbsp; · &nbsp; Isaac Sim 6.2 &nbsp; · &nbsp; 240 Hz PhysX &nbsp; · &nbsp; <a href="media/g1_sort.mp4">2&nbsp;倍速全景</a> &nbsp; · &nbsp; <a href="media/g1_head.mp4">原速头部与腕部回放</a></sub>
</p>

<table>
  <tr>
    <td width="300" align="center" valign="top"><img src="brand/icons/vision.svg" width="42" alt=""><br><strong>视觉推理</strong><br>一张图，两条指令</td>
    <td width="300" align="center" valign="top"><img src="brand/icons/manipulation.svg" width="42" alt=""><br><strong>双臂控制</strong><br>规划轨迹，检查接触</td>
    <td width="300" align="center" valign="top"><img src="brand/icons/recovery.svg" width="42" alt=""><br><strong>抓空恢复</strong><br>重新观察并规划</td>
  </tr>
</table>

## 同一张图，两条指令

**哪个方块该和黄块放在一起？** 我们把同一张[没有编号的桌面图](media/g1_input.jpg)发给 Skydive 两次。指令 A 要求青块和黄块同篮，指令 B 换成紫块和黄块同篮。两次都把橙块放在右边，剩下的一块放在左边。

[![左侧是两局共用的外部视图，右侧是仿真末帧。中间的蓝篮里，A 局是青块和黄块，B 局是紫块和黄块。](media/figures/instruction-comparison.png)](media/cloud_g1.mp4)

**图 1　指令改变了分篮结果。** Skydive 的首答从 `13|2|4` 变为 `23|1|4`。Embodive 为两条指令分别重置仿真场景。**两局各有 4/4 个方块稳定落入指定篮子**，双臂均回到初始位置。

[3 倍速对照视频](media/cloud_g1.mp4) · [首答 A](evidence/live_g1_color_a/summary.json) · [执行 A](evidence/exec_g1_color_a/summary.json) · [首答 B](evidence/live_g1_color_b/summary.json) · [执行 B](evidence/exec_g1_color_b/summary.json)

## 工作原理

![单帧画面与指令经 Skydive 分组，Embodive 在本地规划双臂轨迹，Isaac Sim 执行并验收。抓空后可在本地重新观察并规划一次。](media/figures/system-overview.svg)

**图 2　从视觉分组到双臂执行。** Skydive 只返回分组结果。所有关节指令都由 Embodive 在本地生成。

1. **读懂分组。** 方块按画面从左到右编号，三组依次对应**中、左、右**三个篮子。`13|2|4` 表示第 1、3 块同放中篮，第 2 块放左篮，第 4 块放右篮。
2. **规划抓取。** 检查每个方块是否恰好出现一次，将画面编号映射到物理对象编号（A 局为 `24|3|1`），再根据场景标定结果求解双臂轨迹。
3. **执行与验收。** 控制器检查夹爪两侧是否都接触到目标。仿真器检查方块是否被抬起、到达篮子上方时是否仍被夹住、释放后是否放稳，以及双臂是否归位。

[智能体接口](embodive/agent_api.py) · [运动规划](experiments/g1/g1_bins.py) · [抓空恢复](experiments/g1/g1_recover.py) · [物理评分](experiments/g1/g1_bins_sim.py)

## 演示视频

<table>
  <tr>
    <td width="33.33%" valign="top">
      <a href="media/g1_head.mp4"><img src="media/figures/g1_head.jpg" width="100%" alt="G1 夹起紫块"><br><strong>G1 · 四件分篮</strong></a><br>
      原速回放，腕部视角随左右臂切换。
    </td>
    <td width="33.33%" valign="top">
      <a href="media/g1_offset.mp4"><img src="media/figures/g1_offset.jpg" width="100%" alt="黄块叠在青块上与平放在篮底的对照"><br><strong>G1 · 偏移 16 毫米</strong></a><br>
      两次都抓起了黄块，留意它落在哪里。
    </td>
    <td width="33.33%" valign="top">
      <a href="media/x5_pickup.mp4"><img src="media/figures/x5_pickup.jpg" width="100%" alt="X5 抓取充电宝的桌面场景"><br><strong>X5 · 抓取充电宝</strong></a><br>
      四张头部快照和 25 Hz 机械臂反馈。
    </td>
  </tr>
</table>

G1 视频根据记录的仿真位姿重建。图 1 的分组决策使用外部视图。X5 视频来自另一项开发试验。

## 实验结果

### 都抓起来了，为什么还会失败？

[第 00 组对照](media/g1_offset.mp4)里，固定抓位让黄块叠在青块上。根据一帧 RGB 图像修正抓位后，黄块平放在篮底。只有第二次放置通过验收。

![固定抓位只完成了第 01、04 两局，单帧修正完成了全部八局。两种方法都抓起了 32 个方块。](media/figures/grasp-correction.svg)

**图 3　抓位修正改变了最终放置。** 八组配对测试中，两种方法都抓起了 **32/32 个方块**。修正抓位后，完成全部任务的局数从 **2/8 提升到 8/8**。[逐局记录](evidence/offset_eval01/results.json)

### 抓空之后，再看一眼有用吗？

![抓空后归位、重新观察、规划。右臂重试成功，左臂因没有可行轨迹而停止。](media/figures/recovery.svg)

**图 4　两次重规划的不同结果。** 重复原动作完成 **0/2 局**，根据新画面重规划完成 **1/2 局**，全程沿用之前的云端决策。右臂将橙块抬升了 **121 毫米**。左臂尝试的轨迹均不满足关节约束，因此没有再次执行抓取。

[右臂恢复成功](evidence/recovery_eval1/retry1.mp4) · [左臂放弃重试](evidence/recovery_eval1/retry0.mp4) · [对照实验记录](docs/RECOVERY.md)

### 智元 G1 原生头部相机

另一项实验使用同一张[原生 RTX 头部图像](evidence/g1_head01/run03/head.png)和两条指令。Skydive **两次首答都正确**。两局独立重建的物理场景中，**8/8 个方块**稳定落入指定篮子。[相机设置与实验记录](docs/EXPERIMENTS.zh-CN.md#原生头部相机)

<details>
<summary><strong>任务耗时 · 云端响应、本地执行与仿真时钟</strong></summary>

| 计时对象 | 计时范围 | 结果 |
| :--- | :--- | :--- |
| Skydive · 图 1 | 首帧 RGB 写出至完整首答，含传输 | A **2.340 秒** · B **3.596 秒** |
| 本地主机 · 四局复测 | 从已存决策启动规划，含仿真、验收、导出回放及退出 | 中位数 **33.544 秒**，范围 31.666–42.994 秒 |
| 仿真时钟 · 每局 | 240 Hz 共 13,758 步，位姿记录频率 30 Hz | **57.325 秒** |

四局共 16 个方块全部放稳，双臂每局均归位。原始实验先收齐两次首答，再分别执行。以上数据无法给出从相机采图到任务完成的连续总延迟。

[计时方法](docs/TIMING.zh-CN.md) · [四局原始记录](evidence/g1_timed01/results.json)

</details>

<details>
<summary><strong>ARX X5 · RoboDojo 桌面抓取</strong></summary>

这组实验使用 ARX X5，按物体抬升高度评分，与 G1 分篮实验分开统计。

| 配置 | 抬升达标 | 条件 |
| :--- | ---: | :--- |
| [本地 CPU 检测器](evidence/x5_reference01/results.json) | **4/6** | 头部相机，六次试验 |
| [GPU 并行检测](evidence/validation_a/results.json) | **0/3** | 三个不同布局 |

另一次[开发复测](evidence/revision_a/results.json)通过 1/2。[协议核查](docs/MATCHING.md)说明了这些结果与已发布的 Skydive-RUA 分数做配对比较还缺少哪些条件。

</details>

## Embodive 遥控器控制面

视觉模型只提出意图，遥控权限留在 Embodive 本地。`ObservationAuthority` 在发送提供方请求前检查帧新鲜度、目标质量和视角有效性。收到响应后，`LeaseAuthority` 再次检查，只有通过后才发出短时语义租约。G1 适配器根据当前关节状态解析相机运动学，在本地求解 IK，并限制可中断的关节动作块。提供方不能返回关节、力矩或仿真真值。

当前 R32 记录包含归档服务器镜像中的 **96 个测试用例**，覆盖请求绑定的 RGB-D 媒体、隔离的标准库像素提供方、回放和真值注入拒绝、动态标定接口、只读当前帧的后端接口以及目标质量门。当前检出版本在本地通过 **238/238**。xy 旧镜像的系统 Python 缺少 SciPy 和 OpenCV，我已在服务器建立隔离 `.verifyenv`，安装锁定依赖并完整重跑，结果为 **118/118**。这条收据与当前检出版本分开记录。官方 approach 腕部采集仍未拍到任务目标，官方头部相机的深度也无效，这些结果作为负向传感器证据保留。十个 G1 姿态假设因此在产生关节块前全部 `HOLD`。

最新的 R32-I3 做了两次独立冷启动。两次都成功到达官方 G1 渲染产品，但 RGB 缓冲接近纯色，深度有限值比例均为 0。Embodive 在本地传感器门停止，**0 次后端调用、0 条机器人指令**。详见 [机器可读回执](results/r32_head_camera_repro.json)。这是渲染与安全边界结果，不是任务成功率或 Skydive 性能结论。

随后我们只沿着官方 `Top_Camera` 纵向推进。它已经产出有内容的 RGB 和有限深度，但官方标定助手发现 `pinhole` 与 `fisheyePolynomial` 元数据不一致，因此在 IK 前停止。下一道工程门记录在 [R32-I4 回执](results/r32_top_camera_calibration_diag.json) 中。

这道门现在已经在传感器层打通。新的本地桥保留 fisheye 模型，核对同一渲染产品的相机位姿，并成功创建 `SensorFrame`。[R32-I5 回执](results/r32_top_camera_bridge.json) 记录了 **0 次后端调用、0 条机器人指令**。当前画面仍没有经过验证的任务目标，因此 IK 继续保持阻断。

随后在同一条路径上用 `1280×800` 做了复核。[R32-I6 回执](results/r32_top_camera_native_resolution.json) 表明提高分辨率仍没有出现经过验证的任务目标。下一步应聚焦任务场景与观测对齐，而不是继续增加相机案例。

### 最新框架成果

[![R32 观测门演示](media/figures/r32_gate_demo.jpg)](media/r32_gate_demo.mp4)

[观看 12 秒 R32 安全边界演示](media/r32_gate_demo.mp4) · [机器可读摘要](results/r32_gate_demo.json) · [阶段性数据快照](results/r32_progress_snapshot.json)

视频使用官方 Isaac RGB-D approach 采集的真实帧。局部候选只有 **14 像素**、置信度为 **0.62**，因此在发送给后端之前就被观测门置为 `HOLD`。追踪记录显示 **0 次后端调用、0 个关节块、0 条真机指令**。这是框架安全边界演示，不是 Skydive 性能或任务成功率结果。

作为独立的物理回归，官方 G1 夹取基准在 **5/5 次开环 GPU 运行**中通过，覆盖标准物体、两组宽度/质量、+2 mm 偏移、−3 mm 偏移以及一次重复。最小保持抬升高度为 **142.501–142.827 mm**。[回归数据](results/r32_physics_sweep_summary.json)

这项回归只核对仿真器和脚本夹取的物理裕量，不测视觉策略、Skydive、云端延迟或真机。

最新的 Top_Camera 单位复核记录了 Isaac `float32` 深度、`meters_per_scene_unit=1.0` 和 `depth_scale_m=1.0`。这是一条同渲染收据，不外推为所有 Isaac AOV 的通用换算规则。当前帧射线探针生成了 base 坐标点，但与 scorer-only 目标中心相差约 **52.2 mm**，因此任务几何继续保持 `HOLD`。这组结果只说明传感器单位和投影边界，不是 Skydive、IK 或抓取成功证据。[单位复核记录](evidence/r32_unitfix_manifest.json)

归档服务器镜像的隔离依赖[验证收据](evidence/server_full_suite_verify_2026-12-20.json)记录 xy 上 **118/118** 个测试通过。它与当前检出版本的本地 **238/238** 分开统计。

随后在同一 Top_Camera、640×480 和固定官方参数下做了四点同帧 pilot。四个匿名红色组件经过离线 scorer-only 匹配，像素残差 RMS 为 **5.36 px**，base 残差 RMS 为 **28.9 mm**，另有一个红色组件被固定的 12 px 匹配门拒绝。这只是同渲染残差筛查，仍使用安装版 NVIDIA helper，不能解除几何 `HOLD`，也不是 Skydive 结果。[四点 pilot 收据](evidence/r32_quad_calibration_v2/manifest.json)

参见[操作者架构](docs/OPERATOR_ARCHITECTURE.zh-CN.md)、[框架架构](docs/ARCHITECTURE.zh-CN.md)、[R32 研究记录](research/R32.md)和[实验目录](experiments/README.md)。

## 快速上手

在仓库根目录用 Python 3.11 或更高版本回放归档决策。无需登录、显卡或仿真器。

```sh
python -m pip install Pillow
python -m embodive replay
```

在输出的 `recorded_handoffs` 里可以看到 `g1_color_a` → `24|3|1` 和 `g1_color_b` → `34|2|1`。想手动分篮，可以运行 `python -m embodive serve --port 18775` 并打开[本地演示](http://127.0.0.1:18775/)。

<details>
<summary><strong>核验归档记录或重新运行物理仿真</strong></summary>

建议在独立的 Python 3.13 环境中安装[锁定版本的依赖](requirements-verify.txt)，再核验归档数据。

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
```

这些命令只核对已保存的记录。重新运行物理仿真请参阅 [Linux 仿真环境配置](docs/PROTOCOL.md#g1-physics)。仓库未附带授权仿真资产、模型权重或账号凭据。

</details>

## 适用范围与局限

所有实验均在仿真中完成。G1 使用标定好的桌面和四个方块。两条指令共用一个布局，复用了已知的运动轨迹，无法据此估计陌生场景下的成功率。实验没有向实体机器人发送控制指令。

## 代码导航

[**核心框架**](embodive/) · [**智元 G1**](experiments/g1/) · [**RoboDojo**](experiments/x5/) · [**Skydive**](experiments/cloud/) · [**测试**](tests/) · [**工具**](tools/)

[实验目录](experiments/README.md) · [归档数据](evidence/) · [中文实验手册](docs/EXPERIMENTS.zh-CN.md) · [贡献指南](docs/CONTRIBUTING.md) · `python -m embodive --help`

### 致谢与说明

归档实验使用非官方客户端 [Freefall](https://github.com/colonelpanic8/freefall) 连接 Skydive，具体见[接入说明](docs/PROTOCOL.md#model-and-action-boundaries)。[品牌封面](brand/social-preview.png)使用 AI 生成的概念插画。
