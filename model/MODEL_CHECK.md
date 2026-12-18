# 本地 3D 模型逐关节核对（阶段 2）

纯 3D 预览，不连接真机。用于核对真机舵机 `3/6/8/13` 与 3D 模型的
部位 / 旋转轴 / 正负方向 / 中立位（头部 `1/2/11` 仅只读盘点）。

## 启动

```bash
# 任选一个：默认 python 或带 cv2 的 venv 都可以（本工具只用标准库）
python scripts/model_check_server.py --port 8765 --open
# 或手动打开 http://127.0.0.1:8765/
```

- 页面对 `3, 6, 8, 13` 提供 `+100 tick` / `−100 tick` / `回中立位` 按钮，
  实时显示 Δtick 与模型转角；加减均按 `[50, 3600]` clamp。
- 默认就是纯 3D 预览模式，不创建任何机器人连接。

## 文件

| 文件 | 说明 |
|---|---|
| `model_mapping.json` | 可编辑映射配置（骨骼名、轴、sign、neutral_tick、zero_ini、状态） |
| `model/web/robot_check.glb` | 从 `model/robot_console_rig_live.blend` 导出的蒙皮 GLB（原 .blend 未改） |
| `scripts/export_check_model_glb.py` | Blender 5.3 headless 导出脚本 |
| `tools/model_check/index.html` | 本地 Three.js 预览页（复用控制台相同的 CDN 版本） |
| `scripts/model_check_server.py` | 127.0.0.1 静态服务 + `--check` 配置/骨骼校验 |

重新导出模型：

```bash
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
  -b model/robot_console_rig_live.blend \
  --python scripts/export_check_model_glb.py -- --out model/web/robot_check.glb
```

## 公式与约定

```
angle_rad = (tick - neutral_tick) * 360/4095 * sign * PI/180
```

- 模型坐标（glTF）：`+X`=机器人左侧，`+Y`=上，`+Z`=前；角度为绕 +X/+Y/+Z 右手旋转。
- 手臂 `neutral_tick` 使用 `mimic_config.json` 的 `robot_neutral_tick`
  （1981 / 2138 / 2133 / 1178），不是控制台缺省 `2048`，也不是 `zero.ini`。
- 骨骼名 `C##_*` 来自控制台旧拓扑编号，不是真机舵机 ID；映射以 `model_mapping.json` 为准。
- 当前阶段 2 的 `3/6/8/13` 映射为**候选值**（`verified=false`），
  头部 `1/2` 未标定只读，`11` 无对应骨骼（`unmapped`）。

## 校验

```bash
python scripts/model_check_server.py --check
```

---

## 2026-12 重修版：无关节球 + 平滑权重（阶段 2 重修）

> 历史记录：其中涉及的 `model/initial.blend` / `model/robot_smooth_rig.blend`
> 等中间 `.blend` 已在发布清理中移除；当前仓库只保留
> `model/robot_console_rig_live.blend` 与 `model/web/robot_check.glb`。

- 新文件：`model/robot_smooth_rig.blend`（不覆盖原 `.blend`），新 GLB：
  `model/web/robot_smooth.glb`（`model_mapping.json` 的 `model.glb` 已指向它）。
- 生成脚本（默认：头/颈/脸全分辨率保护，身体 `--body-ratio 0.4` 适度减面，`--shoulder-blend 0.20`）：
  ```bash
  "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
    -b model/initial.blend --python scripts/build_smooth_rig.py -- \
    --out model/robot_smooth_rig.blend --body-ratio 0.4 --shoulder-blend 0.20
  "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
    -b model/robot_smooth_rig.blend --python scripts/export_check_model_glb.py -- \
    --out model/web/robot_smooth.glb
  ```
- 纯 3D 预览验收（不连真机）：
  ```bash
  python scripts/model_check_server.py --port 8765 --open
  ```
- 自检截图/数据：`out/smooth_check/`（`compare_lighting_before_after.png`、
  `compare_head_0deg_blender_vs_web.png`、`web_pose_sheet.png`、`close_*`、`pose_metrics.json`）。

