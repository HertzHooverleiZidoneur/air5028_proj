# 双臂装配的视觉伺服试验

2026 年 12 月 13 日在本机用 MuJoCo 做的可行性试验。程序、图表和说明由 AI 辅助生成，供小组定位问题。请勿直接作为课程作品提交。

**判断套筒是否传力，关键是能独立看见锁环和花鼓。** 工具转了多少，只能说明机械臂确实转过。把原模型的实心盖改成环形盖，在夹爪旁加朝下的 RGB-D 视点，再看锁环是否相对花鼓转动，就能区分正常传动、看不见和工具空转。

[七步原速回放](evidence/七步视觉试跑.mp4) · [七步传感器记录](evidence/full_30_offset/result.json) · [逐轮结果](evidence/recheck/summary.csv) · [首次批量测试](evidence/validation/summary.csv)

![第 5、6 步实际相机帧和两组反例](evidence/腕部视觉伺服.jpg)

## 在 MuJoCo Studio 4.1.0 里查看

按[项目首页](../../README.md)安装查看环境后，从项目根目录运行 [view_assembly.sh](../../view_assembly.sh)。第一行从头播放，第二行停在对准套筒处，任选一行即可。关闭窗口后再运行即可重开。

```bash
./view_assembly.sh
./view_assembly.sh --paused --at 80.8
```

[查看本机窗口截图](evidence/studio-4.1.0.png) · [读取与插值](studio_scene.py) · [Studio 原生播放面板](studio_view.py)

| 想看什么 | 操作 |
| --- | --- |
| 全程、暂停与逐帧 | 点 From start 从头播放，空格切换播放与暂停，左右键逐帧查看。拖动滑块可以定位。 |
| 指定工序 | 按 1–7 跳到对应步骤，0 回到起点。点 Socket close-up 看对齿，点 Tightening 看旋入。 |
| 调整视角 | F 恢复全景，H 放大花鼓，W 切到腕部，T 切到顶视。Orbit 与 Hub 下可用鼠标拖动、滚轮缩放。 |
| 慢动作 | 面板可以切到 0.25、0.5、1 或 2 倍速，勾选 Loop 循环。 |

查看器和 MuJoCo 3.12 动力学脚本使用两个独立环境。桌面查看器使用项目下的 .venv-mujoco4 和 Studio 的 opengl_software 显示模式。本机默认 OpenGL 路径会报渲染目标缺失。桌面窗口可由 [Studio 的非阻塞接口](https://mujoco.readthedocs.io/en/latest/studio/index.html)打开。查看器用 4.1.0 重新编译工位，按存档位置插值回放，最后一帧取同轮静置后的终态。面板读数来自实验记录。轨迹没有在 4.1.0 下重新做动力学求解。

如需在另一台 Linux 机器重建查看环境，可从项目根目录执行以下命令，使用 Python 3.12、MuJoCo 4.1.0 及本项目保留的上层资产。

```bash
python3.12 -m venv .venv-mujoco4
.venv-mujoco4/bin/python -m pip install -r requirements-studio.txt
bash view_assembly.sh
```

## 先看种子 30 的连续运行

完整入口 [full.py](full.py) 从双爪张开、散件在托架上开始，连续仿真 119.796 秒。没有读取旧轨迹或任何装配中间状态来启动。录像从[同次动力学轨迹](evidence/full_30_offset/states.npz)以约 12 Hz 重新渲染。全景和跟随近景只用于回放，腕部视角在回放时重新渲染，原始带噪输入帧见图中链接。视频叠加数字取自对应时刻最近的一次测量。

| 时间 | 工序 | 控制器的观测与动作 |
| --- | --- | --- |
| 0–14.45 s | 交接碟片 | 拟合碟片轮廓与平面，选择两组抓姿。用指垫力和[接收后试提图](evidence/full_30_offset/received.png)判断是否随爪抬起。 |
| 14.45–27.39 s | 落座 | 对准斜视相机测得的花鼓。松开后在[轮心广角图](evidence/full_30_offset/seated.png)检查碟片和轴端中心，偏差 0.28 mm。 |
| 27.39–47.84 s | 放锁环 | 上料臂放下锁环后退开，给[顶部相机](evidence/full_30_offset/lockring.png)留出视线。核对中心和入口高度。 |
| 47.84–72.84 s | 交接工具 | [工具区相机](evidence/full_30_offset/present.png)和[腕部相机](evidence/full_30_offset/raised_tool.png)接力估计工具位姿。试提 16 mm，随动误差 1.06 mm。 |
| 72.84–82.99 s | 入槽与试转 | 给接近指令注入一次平移和旋转误差。[悬停](evidence/full_30_offset/hover.png)时偏心 6.03 mm、错齿 7.94°，[校正](evidence/full_30_offset/aligned.png)后为 0.41 mm、0.15°。下压后[试转](evidence/full_30_offset/probe.png)，工具转 6.44°，锁环相对花鼓转 5.63°。 |
| 82.99–97.25 s | 稳轮并旋入 | 上料爪夹胎，装配爪[分段转柄](evidence/full_30_offset/turn_09.png)。扣除试转后，视觉估计 1.015 圈和 1.24 mm，事后核算 1.015 圈和 1.21 mm。 |
| 97.25–119.80 s | 归还工具 | 交回工具、[分段拔出](evidence/full_30_offset/extract_2.png)、[放回支架](evidence/full_30_offset/rested.png)。[静置复核](evidence/full_30_offset/final.png)时两爪均已松开。独立评分得到归位偏差 0.26 mm，两爪开度各约 85 mm。 |

## 如何闭环

[工位](rig.py)里有原来的取料俯视和斜视相机，还加了工具区、轮心广角与窄角、腕部视点。轮心两个视点共用相机位置，视场角不同。观察工具柄交接时，手腕会挡住原来的顶视线。腕部相机跟随机械臂运动，外参由关节编码器、独立运动学模型和手眼标定计算。构型与尺寸见[标定参数](optics_config.py)。

- **看清三组标记。** 工具顶面一绿三蓝，锁环一紫一黄，轴端一红一青。标记随零件运动，参与遮挡，关闭标记自身碰撞。套筒上盖改为带实际碰撞几何的通孔，开口半径 23.8 mm。没有隐藏遮挡物、透明处理或使用渲染器分割 ID。
- **看一次，纠正一次。** [观测程序](observe.py)从 RGB 找色块，筛面积和形状，用中心附近的深度中位数反投影，再用四点刚体拟合估计工具位姿。锁环和花鼓分别用相对两点估计中心与朝向。利用同一帧的工具和夹爪位姿更新夹持偏移。测到偏心小于 1.8 mm、对齿相位误差小于 3° 才继续下降。对齿用 12 齿周期，累计转角用有方向的标记对。
- **用小角度试转验传动。** 先确认从图像估出的轴向重叠在 2–10 mm，试转约 6.6°。锁环相对花鼓的响应必须大于约 2°，并与工具实际转角的比例相符。视觉证据不足时原位等待 0.18 s 再拍，连续三次无效即停止下发新运动。
- **只累计锁环相对花鼓的转角。** [伺服策略](policy.py)每次转动后重测，用相邻帧的相对角差跨越 ±180°，累计旋入方向的净角度。用花鼓和锁环的相对高度变化估计轴向推进。试转不计入一圈。完成条件为满一圈加 3° 测量余量，推进量与暂定导程 1.25 mm/圈的差不超过 0.45 mm，同时检查指垫接触。小步旋入约每 0.4 s 更新一次，是分段式位姿视觉伺服。
- **保留物理与控制的边界。** [其余工序](flow.py)使用 RGB-D、正运动学和不区分接触物体的指垫法向力。标定、零件名义尺寸、抓取偏移、交接区和归位架位置预先给定。驱动层用机械臂关节读数求逆解。仿真器内部仍依靠状态计算接触、被动螺旋副和等效传矩，观测也由仿真器渲染。策略不读取物体真值、螺纹开关、接合开关或累计真值角来决定动作。[独立评分](score.py)在控制返回后读取状态。

## 对照及边界

[局部试验](live.py)从旧版第 4 步末的同一组关节与零件位置重新开始，速度置零，重新稳轮。五组都只覆盖第 5、6 步，不能算作五轮七步结果。

| 条件 | 观察 |
| --- | --- |
| [正常](evidence/30_normal/result.json)与[故意偏移](evidence/30_offset/result.json) | 均能纠偏和旋入。偏移组从 5.95 mm 降至 0.41 mm。 |
| [接近偏移并丢失两帧](evidence/30_drop/result.json) | 等待并重新观测，第三帧有效后继续。 |
| [保留实心盖](evidence/30_opaque/result.json) | 腕部看不见锁环，连续三次缺失，停在入槽前。 |
| [禁用等效传矩](evidence/30_free/result.json) | 工具转 6.44°，锁环相对花鼓只变化约 0.05°，试转后停止。 |

**解释范围。** 摄像头是理想针孔模型，腕部相机距套筒顶面只有约 46 mm，需另验近焦、有效测深范围和安装空间。图像加了独立噪声，未模拟金属反光带来的深度缺失、手眼标定漂移、相机壳体碰撞或实际通讯延时。通孔、色标和额外视点是本次仿真设计，不能据此说参考原片也用了同一装置。轮轴固定、轮组可转。等效传矩和螺旋副无法还原真实顶齿、滑牙和预紧扭矩。视觉能测对位、跟转和推进，若要验收锁紧力矩还需要独立的扭矩或腕力传感器。保留封盖时，只凭可见工具柄无法排除空转。

## 为什么可以排除第 5、6 步读取真值

对 40 号摆位重跑并记录传感器接口。将 [46 帧 RGB-D](evidence/sensor_40/images.npz) 和[同步输入](evidence/sensor_40/inputs.json)交给[独立回放程序](sensor_replay.py)。同步输入包括按机器人关节读数算出的夹爪位姿和指垫力。该程序仅需 NumPy 与 SciPy，不加载 MuJoCo、工位、轨迹状态、物体坐标或接合开关。策略返回后才打开[参考指令](evidence/sensor_40/commands.json)，比对动作次序和参数。**43 次末端运动、2 次夹爪指令、3 次等待全部一致。** [检查结果](evidence/sensor_40/match.json)

这是对传感器输入能否重现高层运动决策的检查。它不包含底层关节伺服仿真。第 1–4、7 步在整程运行中使用相机与机器人传感器，未单独做脱离引擎的指令回放。

## 十轮验证与判定修正

40–49 号种子各自用散件和空爪启动。碟片随托座各轴平移 ±20 mm，锁环随托座各轴平移 ±12 mm，工具绕支点转动 ±12°。第 5 步悬停时注入一次近似 +4 mm、−3 mm 和 +8° 的末端目标误差，进入对准位置后连续两次将输入图像置灰、深度置空，合计等待 0.36 秒。每轮的干扰时机与大小相同。此次没有注入早期实验中的夹爪闭合故障，也没有做随机摩擦、外加轮缘力矩或精度标定误差试验。

- [初版十轮记录](evidence/validation/summary.csv)中 8 轮走完。41、43 号分别测得 367.08°、363.63°，推进量分别为 1.24、1.18 mm。最后一小段减速触发了停转判定，程序到第 6 步就停下。[保留的旧策略](evidence/validation/frozen/policy.py)和[校验表](evidence/validation/schedule.json)可供核对。
- [同种子复测](evidence/recheck/summary.csv)只调整了第 6 步的判定顺序。达到角度要求后先检查累计推进量，尚未达到才检查过去三次是否跟转不足。阈值保持不变，十轮在两版中的第 5、6 步图像测量记录逐项相同。**复测通过 10/10**，每轮还须通过独立终态复核。[复测代码校验表](evidence/recheck/schedule.json)
- 复测平均仿真时间 120.71 秒。平均中心偏差由 6.03 mm 降至 0.34 mm。视觉估计净转 1.010–1.036 圈。与事后复核相比，转数相差最多 0.00074 圈，推进量相差最多 0.039 mm。检查 14,490 个保存状态，未发现双臂接触或非夹爪臂杆碰轮组。轨迹约 12 Hz，采样间可能漏检。
- 在更早的联调中，[手腕挡住锁环](evidence/development/blocked.png)使第 3 步停下。放置后增加退让距离，恢复可见性。另一次[第 6 步试跑](evidence/development/overrun.json)中把 366° 规划目标也当成验收线，锁环到约 365.4° 已停下，因此将规划目标和验收余量分开。
- 这是修改后对同一批摆位的复测。它不能与首次测试合并成二十个独立样本，也不能代表实机成功率。

## 本机复查

进入 lab/servo 目录，激活动力学环境后，用 Python 3.12 和[上层依赖](../../requirements.txt)执行。仿真用上层资产和 EGL。下例把新结果写进临时目录，不覆盖以上存档。视频另需 FFmpeg 和 Noto Sans CJK，程序可通过 FFMPEG、CJK_FONTS 指定路径。

```bash
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl EGL_PLATFORM=surfaceless
export OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=1 OMP_NUM_THREADS=1
work=$(mktemp -d)
python sensor_replay.py evidence/sensor_40
python verify_optical.py
python full.py "$work/continuous" --seed 30 --case offset
python replay.py "$work/continuous" "$work/continuous.mp4"
python live.py "$work/free" --case free
python live.py "$work/opaque" --case opaque
python batch_optical.py "$work/ten" --jobs 2
python verify_optical.py "$work/ten" --jobs 2
python capture_inputs.py "$work/capture"
python sensor_replay.py "$work/capture"
```

[复核脚本](verify_optical.py)还会检查早期工位的程序校验值、策略中直接引用的状态字段和局部对照。静态检查只能防止常见误用。要仔细检查接口，可从 [policy.py](policy.py) 的 servo 入口和 [live.py](live.py) 的驱动层开始。
