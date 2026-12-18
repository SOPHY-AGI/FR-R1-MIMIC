# 摄像头人体动作 → 3D 模型

日期：2026-11-26  
链路：`mimic_model_stream.py`（摄像头 + RTMPose + human_adapter）→
`data/model_pose.json` → Blender `LIVE_MIMIC`（file source）→ `robot_console_rig_live.blend`

## 数据流

```
CameraCapture(frame)
  → pose_estimation.detect_pose  (RTMPose-s, COCO17)
  → pose_schema.human_adapter    (27 DOF 规范，heuristic_2d)
  → model_mimic_map.json         (source/sign/scale/limit)
  → data/model_pose.json         (absolute angle = 180 + rel)
  → live_bridge_core SOURCE=file → console_pose_math.parse_pose/apply_pose
  → CONSOLE_RIG（joints_3d.json 的 sign 再乘一次）
```

## 怎么跑

### 1. 确认摄像头编号

```bat
cd "<repo-root>"
"<path-to-venv>\Scripts\python.exe" ^
  mimic_model_stream.py --list-cameras
```

当前这台机器只探测到 **0 号** 能打开（内置/占位，640×480），1/2 号 USB 摄像头
没有出现。**把正对人物的 USB 摄像头插上**，再跑一次 `--list-cameras`，
用能出真实画面的编号（之前双摄方案里正面是 1 号 / DSHOW+MJPG）。

### 2. 启动摄像头流

```bat
cd "<repo-root>"
"<path-to-venv>\Scripts\python.exe" ^
  mimic_model_stream.py --camera <编号> --out data/model_pose.json --show
```

- `--show` 打开预览窗；不想要就删掉
- `--mirror`：如果左右反了（摄像头自镜像），加这个
- `--duration 10`：只跑 10 秒测试
- 正常日志：`pose=Y fps=... headY=... shL=...`
- 丢失人体超过 `--hold 0.8s`，文件写全中立，模型回正

### 3. Blender 切到摄像头模式

**摄像头实时预览请打开减面版 `model/robot_console_rig_live.blend`**，Text Editor 选
**`LIVE_MIMIC`** → Run Script。（历史原版高模 `.blend` 已清理，当前统一使用该减面版。）

- 它会把正在跑的 `LIVE_CONSOLE`（控制台/HTTP）停掉，切到 file source
- 状态文本 `LIVE_CONSOLE_STATUS` 显示 `mode: file`、`joints: 27`
- 再 Run 一次 `LIVE_MIMIC` = 停止；Run `LIVE_CONSOLE` = 切回控制台模式

> `robot_console_rig_live.blend` 是把 66.7 万顶点的蒙皮网格在 Armature 之前
> Decimate 到 10%（11.2 万顶点）后保存的副本。1200×1200 渲染对比肉眼无差别，
> 但本机 GUI 实测刷新率从 ~3Hz 提到 ~12Hz（后台窗口，实际前台更高）。
> 历史重新生成说明（源版高模 `.blend` 已清理，仅作记录）：
>
> ```bat
> blender -b <history-rig.blend> --python scripts/build_live_preview.py -- ^
>   --ratio 0.1 --out model/robot_console_rig_live.blend --apply
> ```
>
> 当前仓库只保留 `model/robot_console_rig_live.blend`（已内嵌 `LIVE_MIMIC` /
> `LIVE_CONSOLE`）；其他旧版 rig `.blend` 不再提供。

## 流畅性（2026-11-30）

本机（i5-10210U / Intel UHD）实测：

| 环节 | 实测 | 结论 |
|---|---|---|
| 摄像头读帧 | ~10ms/帧（30fps） | 不是瓶颈 |
| RTMPose-s 推理 | ~85ms/帧 ≈ 11.7fps | **硬上限**，姿势输入只有 ~11Hz |
| 原版 66.7 万顶点模型驱动 | GUI 重绘 ~3Hz（后台窗口） | 主要卡顿来源 |
| 10% 减面版 | ~12Hz（后台窗口），0.05 减面没有更快 | 减面 10% 性价比最高 |
| 定时器空场景上限 | ~19Hz（后台窗口） | 环境/窗口节流，前台会更高 |

对应改动：

- `scripts/live_bridge_core.py`：file 模式用 **One Euro** 在 `FILE_TIMER_HZ=60`
  上连续插值（慢时压抖、快时跟手），并取消 file 模式的死区/大腿冻结；
  启动时把 Workbench 抗锯齿从 8x 降到 FXAA。
- `mimic_model_stream.py`：摄像头读帧移到后台线程，主循环只取**最新一帧**，
  避免推理 85ms 期间 DSHOW 缓冲越积越多、延迟涨到几百毫秒。
- 参数在文件顶部：`OE_MIN_CUTOFF / OE_BETA / OE_LEG_*`。还嫌抖就降 `OE_BETA`
  或 `OE_MIN_CUTOFF`；嫌跟手慢就反过来。腿抖可单独调 `OE_LEG_BETA`。

**做不到的部分**：CPU 上 RTMPose-s 就是 ~11fps，插值只能把“10Hz 台阶”变成连续
运动，不能凭空补出真人 30fps 的细节。要再快只能换更小模型 / 独显 / ONNX 量化。

> 保持 3D 视图为 **Solid（实体）** 着色。Material Preview / Rendered 会让核显
> 重新掉到个位数帧率，前面这些优化都白做。

## 没有摄像头也能先看链路

```bat
python scripts/mock_pose_stream.py --out data/model_pose.json
```

然后在 Blender 里 Run `LIVE_MIMIC`；模型会按正弦动作摆臂/屈肘/屈膝/转腰。
`Ctrl+C` 停止 mock，文件写中立，模型回正。

## 当前映射（正面单摄像头）

配置：`model/model_mimic_map.json`。

| 模型关节 | 人体来源 | 说明 |
|---|---|---|
| 1 头Y | head_yaw | 鼻相对耳中点，带符号 |
| 2 颈P | neck_pitch | 鼻→颈相对竖直 |
| 4/9 肩R | shoulder_left/right_pitch | 正面手臂相对竖直的侧向角 → 外展 |
| 6/11 肘P | elbow_left/right_pitch | 肘折角（伸直=0） |
| 12 腰Y | waist_yaw | 肩中点相对髋中点的水平偏移 |
| 14/17 腰R/胸R | waist_pitch_signed | 正面躯干侧倾，dx 补符号 |
| 21/22 髋R | hip_left/right_pitch | 正面大腿相对竖直 → 外展 |
| 23/24 膝P | knee_left/right_pitch | 膝折角（伸直=0） |
| 25/26 踝P | ankle_left/right_pitch | 小腿相对竖直（近似） |

暂不驱动（正面 2D 看不出前后/腕/髋 yaw）：
3/7 肩P、8/13 腕、15/16 腰/胸P、19/20 髋P、27/28 踝R、29/30 髋Y。

**已知限制**：

- 正面单目只能可靠看出**画面平面内**的动作；向前/向后抬手臂、屈膝的矢状面动作
  需要侧视。下一步可以加 `mimic_side.py` 的侧视流，驱动 3/7 肩P、19/20 髋P 等。
- 映射是 heuristic，幅度/方向不保证解剖精确；用 `model_mimic_map.json` 的
  `sign` / `scale` / `min_deg` / `max_deg` 调；模型右半边还会乘
  `joints_3d.json` 的 sign（9/22/28/30 = -1）。
- 模型本身的 kitbash 接缝/裙摆问题见 `RIG_AUDIT.md`。

## 已验证 / 待验证

- ✅ `human_adapter → model_mimic_map → pose JSON` 合成 T-pose 测试：
  `out/camera_synth/front.png`（双臂水平外展、左右镜像）
- ✅ `data/model_pose.json → LIVE_MIMIC(file)` 文件源测试：
  `out/live_file_test/front.png`（27 关节、mode=file、无错误）
- ⏳ 真实摄像头：当前只探测到 0 号，且 8 秒内没有检测到人体（很可能是内置占位画面）；
  USB 正面摄像头没接。插上后用 `--list-cameras` 找编号再跑。

## 文件

| 文件 | 说明 |
|---|---|
| `mimic_model_stream.py` | 摄像头 → pose JSON 主脚本（venv 运行） |
| `model/model_mimic_map.json` | 人体 source → 模型关节的 sign/scale/limit |
| `model/joints_3d.json` | 模型侧 axis/sign |
| `scripts/mock_pose_stream.py` | 无摄像头正弦测试流 |
| `scripts/live_mimic_pose.py` | Blender file source 启动器 |
| `scripts/live_bridge_core.py` | file/http 两种 source 的 live 核心（含 One Euro） |
| `scripts/build_live_preview.py` | 生成减面实时预览 .blend |
| `model/robot_console_rig_live.blend` | 10% 减面的实时预览模型 |
| `data/model_pose.json` | 摄像头流输出（gitignore） |
| `out/camera_synth/front.png` | 合成 T-pose 映射渲染 |
| `out/live_file_test/front.png` | file source 渲染 |
| `out/quality_orig` / `out/quality_live` | 原版 vs 减面版渲染对比 |
