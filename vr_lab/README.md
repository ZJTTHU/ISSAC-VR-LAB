# Isaac Sim VR 实验室 · ScapePhotographer Avatar

`vr_lab/lab.usda`（及二进制 `lab.usdc`）是 Isaac Sim 与 Blender 共用的自包含场景：
实验室外壳、地板/墙体/实验台碰撞与摩擦材质、USD 原生灯光与相机，以及一个程序化
人形化身。化身由可独立驱动的头部、双手和手臂组成，躯干会随头显轻微倾斜，双臂通过
两段逆运动学跟随手柄位置，腿保持站姿。双手持有 VR 手柄模型。

![本地 3D 预览](preview.gif)

化身已拟人化：平滑细分曲面、皮肤/手套材质、**扫描级人头**（Lee Perry-Smith，CC-BY，
见 `assets/ATTRIBUTION.md`）+ VR 面罩 + **露指手套分指手**。下面是 Blender Cycles
**CPU** 渲染的照片级静帧（无需 RTX）：

![Blender CPU 照片级渲染](avatar_real.png)

头 + 手特写（扫描人头 + 分指露指手套）：

![头手特写](avatar_headhand.png)

## 目录结构

```
vr_lab/
  lab.usda / lab.usdc     自包含 USD 场景（Isaac Sim / Blender 共用）
  build_scene.py          程序化重建场景（输出 .usda + .usdc）
  scene_config.py         共享骨架 / 实验室常量（纯 Python）
  pose.py                 姿态校验 + 头部限位 + 躯干跟随 + 手臂 IK（返回关节）
  ik.py                   纯 Python IK 镜像，供本地预览使用（无需 usd-core）
  viz.py                  调试可视化层（骨架/轨迹/视线/手柄坐标轴/可达域）
  run_isaac.py            Isaac Sim 运行端（HUD / 录制 / 平滑 / 截图）
  preview_pose.py         本地 matplotlib 3D 预览（demo/replay/live/单帧，导出 GIF）
  send_pose.py            UDP 推流 / 回放 / 录制
  motion.py               演示动作生成器
  render_blender.py       Blender Cycles 渲染（--cam-pos/--cam-target/--lens/--portrait）
  body_mesh.py            本地实体化身网格（--solid 预览用）
  assets/                 扫描人头 glb/usdc + normalize_head.py + ATTRIBUTION.md
exts/vr_lab/              可选 Isaac Sim 扩展（作为平台项目加载）
```

## 在 Isaac Sim 中运行

在具备兼容 NVIDIA RTX GPU 的机器上安装 Isaac Sim 5.x。从仓库根目录执行：

```bash
/path/to/isaac-sim/python.sh vr_lab/run_isaac.py --debug --record session.jsonl
```

常用参数：`--headless --frames 60`（无窗口自检）、`--smooth 0.3`（抑制抖动）、
`--screenshot shot.png`（运行后保存视口截图）、`--port`（改端口）。
`--debug` 会打开骨架、运动轨迹、视线射线与手柄坐标轴叠层，并弹出状态 HUD。

也可以直接在 Isaac Sim 界面打开 `vr_lab/lab.usda` / `lab.usdc` 查看静态场景
（灯光、相机、碰撞已内置，打开即有光照）。

### 作为 Isaac Sim 扩展加载（平台项目格式）

1. Window ▸ Extensions，点右上角汉堡菜单 ▸ Add Path，指向本仓库的 `exts` 目录。
2. 搜索并启用 **VR Lab Avatar**。扩展会自动打开 `lab.usda` 并监听 UDP 姿态。
3. 在 Settings 中可调 `exts/vr_lab/pose_port` 与 `exts/vr_lab/debug_overlays`。

## 本地可视化（无需 Isaac Sim / Blender）

任何装有 `numpy` + `matplotlib` 的机器都能预览同一套骨架与实验室：

```bash
python vr_lab/preview_pose.py --demo --reach --save preview.gif   # 演示动作
python vr_lab/preview_pose.py --replay session.jsonl --save out.gif
python vr_lab/preview_pose.py --pose vr_lab/example_pose.json --save pose.png
python vr_lab/preview_pose.py --live --port 8765                  # 实时接收
```

`--reach` 叠加手臂可达域包络，`--no-trails` / `--no-gaze` 关闭对应叠层。
`--focus` 把相机收紧到化身，`--turntable` 让相机环绕 360°，适合汇报展示。
`--solid` 用着色实体网格代替火柴人线条（见 `preview_solid.gif`），更接近模型观感。

### 无 RTX 设备的汇报演示

不需要 Isaac Sim / GPU 即可现场演示：

```bash
./vr_lab/demo_live.sh 30        # 一键实时演示：UDP 推流驱动 3D 预览窗口
```

或直接用预生成的展示素材：`preview.gif`（全景）、`preview_focus.gif`（聚焦化身）、
`preview_turntable.gif`（环绕转台）。想要照片级静帧，可在装有 Blender 的机器上跑
`render_blender.py`——它用 Cycles **CPU** 渲染，同样不需要 RTX。

## 用 Blender 渲染

```bash
blender -b --python-exit-code 1 --python vr_lab/render_blender.py
```

默认输出 `vr_lab/renders/lab.png`；`--` 后可加 `--output`、`--samples 8 --scale 50`。
脚本会自动剔除 USD 内置灯光与调试曲线，使用自己的三点布光。

## 重建场景

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install usd-core==25.11 numpy matplotlib pillow
.venv/bin/python vr_lab/build_scene.py
```

## 姿态协议与测试

每个 UDP 数据报是一个 UTF-8 JSON 对象，含 `head`、`left`、`right` 三个目标，各含
`position`（米，三值）与 `orientation_xyzw`（四元数）。以化身根为原点，朝向 −Y，
+Z 向上，−X 为化身右侧。头部会被限制在舒适颈部活动范围，手柄超出臂长时限制在可达域。

发送一帧样例：

```bash
python vr_lab/send_pose.py --pose vr_lab/example_pose.json
```

持续推流演示动作并录制：

```bash
python vr_lab/send_pose.py --duration 20 --rate 60 --record session.jsonl
```

接入 VR 设备时，在运行 Isaac Sim 的机器上加一个 OpenXR 适配器，以头显视图位姿和
左右手 grip 位姿为输入，校准原点与朝向后按此格式持续发送。对默认 −Z 前方、+Y 向上
的 OpenXR 坐标，位置映射为 `(−x, z, y)`，朝向用 `R_lab = M R_xr M⁻¹` 后转四元数。