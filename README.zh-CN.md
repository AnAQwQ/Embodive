<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="brand/Embodive-dark.svg">
    <img src="brand/Embodive-bod.svg" alt="Embodive" width="400">
  </picture>
</h1>

<p align="center">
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
  <a href="media/cloud_g1.mp4">双任务视频</a> &nbsp;·&nbsp;
  <a href="#快速上手">快速上手</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">复现协议</a> &nbsp;·&nbsp;
  <a href="docs/RECOVERY.md">抓空恢复</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="智元 G1 将方块分篮，左侧是机器人全景，右侧是桌面俯视图"></a>
  <br><sub>AgiBot G1-OmniPicker &nbsp; / &nbsp; Isaac Sim 6.2 &nbsp; / &nbsp; 240 Hz PhysX &nbsp; / &nbsp; 2× 仿真回放</sub>
</p>

## 框架如何工作

给 Skydive 一张没有编号的桌面图，再告诉它「青色和黄色放一起，紫色放左边，橙色放右边」。这次它的完整回复只有 `13|2|4`。

| 阶段 | 谁来做，怎么做 |
| :--- | :--- |
| **决策** | Skydive 按画面从左到右给方块编号，分成三组。三组依次对应**中、左、右**三个篮子。 |
| **规划** | Embodive 检查每个方块是否恰好出现一次，把画面编号映射到物理对象，再根据标定结果求解双臂轨迹。 |
| **执行** | 控制器确认夹爪两侧都接触到目标，才开始搬运。开启恢复策略后，抓空时可以归位、重新拍摄 RGB 图并重算一次抓位。 |
| **验收** | 仿真器检查目标是否被抬起、到达篮上方时是否仍被夹住、释放后是否稳定落篮，以及双臂是否归位。 |

[智能体接口](agent_api.py) · [运动规划](g1_bins.py) · [抓空恢复](g1_recover.py) · [物理评分](g1_bins_sim.py)

归档实验通过非官方客户端 [Freefall](https://github.com/colonelpanic8/freefall) 连接 Skydive。两次分篮请求使用[同一张外部俯视图](media/g1_input.jpg)，画面由仿真首帧记录重绘。关节指令全部由本地生成。[相机与计时说明](docs/PROTOCOL.md#camera-path)

## 快速上手

在仓库根目录用 Python 3.11 或更高版本回放已记录的决策。无需登录、显卡或仿真器。

```sh
python -m pip install Pillow
python -B agent_api.py
```

第一条示例会将 `13|2|4` 映射到物理方块编号 `24|3|1`。想手动试试分篮，可以运行 `python -B server.py --port 18775`，打开 [localhost:18775](http://127.0.0.1:18775/)。

<details>
<summary><strong>核验归档记录</strong></summary>

建议用独立的 Python 3.13 环境安装锁定版本的依赖。

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -B verify.py
python -B verify_recovery.py
```

这些命令会核对归档数据。重新运行物理仿真请参阅 [Linux 环境配置](docs/PROTOCOL.md#g1-physics)。仓库未附带授权仿真资产、模型权重或账号凭据。

</details>

## 实验结果

**画面不变，只换指令。** 把黄块的搭档从青块改成紫块，Skydive 的首答从 `13|2|4` 变为 `23|1|4`。两次独立重置的智元 G1 仿真共搬运八件，全部稳定落入指定篮子。[两局对照视频](media/cloud_g1.mp4) · [首答 A](evidence/live_g1_color_a/summary.json) · [首答 B](evidence/live_g1_color_b/summary.json)

**抓位过时了怎么办？** 在两个新布局中，重复原动作完成 **0/2** 局，重新观察并规划完成 **1/2** 局。右臂重新抓住橙块，抬升 121 毫米并稳定落篮。左臂没有找到符合约束的新轨迹。[观看恢复视频](evidence/recovery_eval1/retry1.mp4) · [查看两组对照](docs/RECOVERY.md)

| 测试 | 结果 | 条件 |
| :--- | :--- | :--- |
| [智元 G1 抓位修正](evidence/offset_eval01/results.json) | 整局完成 **2/8 → 8/8** | 对比固定抓位和单帧视觉修正。两组都抓起了 32/32 件，差异来自最终放置。 |
| [RoboDojo 桌面抓取](evidence/x5_reference01/results.json) | 抬升达标 **4/6** | ARX X5 双臂、头部相机和本地 CPU 检测器。 |
| [X5 与 GPU 检测并行](evidence/validation_a/results.json) | 抬升达标 **0/3** | 使用三个不同布局。另列的[开发复测](evidence/revision_a/results.json)通过 1/2。 |

智元 G1 使用自建桌面和四个彩色方块。X5 是不同机器人上的独立任务。上述 G1 实验只有两条分篮指令重新调用了 Skydive。

[完整实验手册](docs/EXPERIMENTS.zh-CN.md) · [复现协议](docs/PROTOCOL.md) · [归档数据](evidence/)
