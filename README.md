# AIR5058 — Group 09 submission package

## Run the complete assembly

Open a terminal in this `Source Code` directory. The primary target is Ubuntu 22.04 or newer on x86-64 with Python 3.12, Python's `venv` module, Bash, and a working EGL/OpenGL driver (e.g. Mesa EGL/GL and a software or hardware renderer). System runtimes and graphics drivers are not bundled. Install the simulation dependencies in a dedicated virtual environment:

```bash
python3.12 -m venv .venv-sim
.venv-sim/bin/python -m pip install -r requirements.txt
```

The course submission ZIP also includes the Linux x86-64 / Python 3.12 wheels under `dependencies/linux-x86_64-cp312/`. When running from that ZIP, the same dependencies can be installed offline with `.venv-sim/bin/python -m pip install --no-index --find-links dependencies/linux-x86_64-cp312 -r requirements.txt`. These wheels are not stored in Git.

After setup, start the full seven-stage simulation with one command:

```bash
bash run.sh run --seed 30 --case offset
```

The command prints the output directory and returns success only when all seven stages complete and the independent final-state check passes. `bash run.sh check` checks the included archived optical run and sensor replay without running a fresh full simulation. On macOS, install `requirements.txt` from the package index instead of using the Linux wheels, then launch from a graphical session with `MUJOCO_GL=glfw PYOPENGL_PLATFORM=darwin bash run.sh run --seed 30 --case offset`. The separate Studio viewer is optional; its installation uses `requirements-studio.txt` below and is not needed for the simulator. Generated `runs/` output and local virtual environments are not part of this package.

---

# 双臂自行车碟片装配 · Bimanual rotor assembly

两台 UR5e 使用 Robotiq 2F-85 夹爪，在同一张工作台上交接碟片、安装锁环、旋入并归还工具。七步控制在 MuJoCo 3.12 中连续运行。MuJoCo Studio 4.1 可以从任意视角检查记录的动作。

[约两分钟的演示视频](lab/servo/evidence/七步视觉试跑.mp4) · [视觉伺服试验详解](lab/servo/README.md) · [首次测试](lab/servo/evidence/validation/summary.csv) · [同批复测](lab/servo/evidence/recheck/summary.csv)

![第 5 步在 MuJoCo Studio 里的装配姿态和播放面板](lab/servo/evidence/studio-4.1.0.png)

## 先看动作

以下命令从项目根目录执行，在 Ubuntu 22.04、Python 3.12、Linux x86-64 环境验证。桌面查看器需要图形会话，与动力学模拟分开安装。观看已有 MP4 无需配置环境。

```bash
python3.12 -m venv .venv-mujoco4
.venv-mujoco4/bin/python -m pip install -r requirements-studio.txt
bash view_assembly.sh
```

按空格切换播放和暂停，左右方向键逐帧，数字 1–7 跳到各步。F 回到全景，H 放大花鼓，W 切换腕部视角。可以直接停在第 5 步对齿位置。

```bash
bash view_assembly.sh --paused --at 80.8 --view wrist
```

## 从散件开始仿真

运行需要 EGL。默认使用项目内的机器人模型，不读取本机其他课程目录或下载外部资产。首次建立另一个环境后，先检查已有记录，再运行一轮新的七步装配。

```bash
python3.12 -m venv .venv-sim
.venv-sim/bin/python -m pip install -r requirements.txt
bash run.sh check
bash run.sh run --seed 30 --case offset
```

每次执行都会在 `runs/` 下新建目录。记录的 `result.json` 包含阶段判据、失败原因和终态复核，`states.npz` 保存关节与工件轨迹。可以将完成七步的输出目录传给 `bash view_assembly.sh --run 目录路径`。

| 试验 | 命令 | 观察 |
| --- | --- | --- |
| 基准 | `bash run.sh run --seed 30 --case normal` | 无额外的接近指令偏差 |
| 偏移 | `bash run.sh run --seed 30 --case offset` | 第 5 步施加一次位置和角度偏差 |
| 遮挡 | `bash run.sh run --seed 40 --case drop` | 在偏移基础上再遮挡两帧 |
| 连续十轮 | `bash run.sh batch --jobs 2` | 每个种子独立启动，输出逐轮结果与 CSV |

## 如何判断装配进度

1. 供料爪拿起碟片，装配爪接收并试提。
2. 装配爪将中心孔套上花鼓，松爪后检查落座。
3. 供料爪放下锁环，退开以便顶视相机复核。
4. 两爪交接套筒工具，通过小幅试提检查持握。
5. 利用腕部 RGB-D 调整偏心与齿向，试转确认锁环跟转。
6. 一爪稳住轮胎，另一爪旋入。按锁环相对花鼓的转角和推进量停止。
7. 交回工具，分段拔出并归位。松爪后复核终态。

![腕部视觉伺服与空转、遮挡对照](lab/servo/evidence/腕部视觉伺服.jpg)

[流程](lab/servo/flow.py)使用相机、机器人运动学和指垫压力。[第 5、6 步](lab/servo/policy.py)由[颜色标记和深度](lab/servo/observe.py)估计相对位姿。引擎使用物理状态计算接触与等效螺纹传动，[独立复核](lab/servo/score.py)在策略停止后读取仿真状态。第 5、6 步可在不加载 MuJoCo 的进程中[重放传感器输入](lab/servo/sensor_replay.py)。[记录的核对结果](lab/servo/evidence/sensor_40/match.json)包含 46 帧图像和 48 条高层指令。

`lab/servo/full.py` 是当前完整策略的入口。`lab/run.py`、`lab/experiment.py` 和 `lab/clearance.py` 保留旧版实验与公用动力学、运动学和传感器实现，旧版部分工序会直接读取模拟物体状态。`lab/servo/live.py` 是从第 4 步末尾开始的局部对照。`full.py` 从散件和空爪开始，无需预先记录的轨迹。

## 结果及限制

种子 40–49 首次通过 8/10。两次动作到达目标时因最后一小段减速而误停。修正第 6 步判定顺序后，相同十个摆位复测通过 10/10，平均仿真时间 120.71 秒，平均中心偏差由 6.03 mm 减至 0.34 mm。两批共用摆位，未验证未见场景的成功率。

中空套筒、色标及相机布局为本次仿真设计。螺纹使用等效传动，导程暂定为 1.25 mm/圈。跟转与进给可以通过图像检验，真实预紧扭矩、反光与近焦条件仍需实物实验。代码与说明用于 AIR5058 方法验证。使用时请遵守课程要求。

参考任务来自 [Toyota Research Institute 的装配演示](https://toyotaresearchinstitute.github.io/lbm1/videos/bike.mp4)。仓库只包含本次试验的仿真录像。机器人资产来源与各自的许可证见[第三方说明](THIRD_PARTY_NOTICES.md)。
