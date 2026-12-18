# 实时联动：控制台 ↔ Blender 模型

日期：2026-11-26  
目标：在控制台拖关节滑条 / 加载预设时，`model/robot_console_rig.blend` 里的模型跟着动。

## 架构

```
控制台网页
   │  /api/joint/write  (目标 tick)
   ▼
robot_bridge.py（控制台仓库，已加 targets 缓存补丁）
   │  GET /api/joint/targets  （内存缓存，~20Hz 可轮询）
   ▼
Blender: scripts/live_console_pose.py
   │  后台线程 HTTP → 队列 → 主线程 bpy timer
   ▼
CONSOLE_RIG 的 pose bone matrix_basis
```

没有补丁时也能跑：live 脚本自动退回 `POST /api/pose {"fast": true}`
（机器人实际位置，约 1Hz，有延迟）。

## 一、给控制台 bridge 打补丁（只需一次）

本机控制台仓库已经打好：

`<path-to-console-repo>\robot_bridge.py`

补丁做三件事：

1. `Robot` 增加 `_targets` 缓存：每次 `/api/joint/write` 成功后记下目标 tick
2. 新增 `GET /api/joint/targets`：立即返回 `{targets, zero_values, ts}`
3. `read_zero_values()` 加 60s 缓存，避免每次 `/api/pose` 都 adb cat zero.ini

补丁文件（给别的克隆用）：

```
patches/console_bridge_targets.patch
```

应用：

```bat
cd "<path-to-console-repo>"
git apply "<repo-root>\patches\console_bridge_targets.patch"
```

回滚：

```bat
git checkout -- robot_bridge.py
```

> 只有 `figurobot-console\robot_bridge.py` 这份是当前在用的；`console\figurobot-console`
> 那份旧拷贝没有打。

打完补丁要**重启 bridge**：

```bat
cd "<path-to-console-repo>"
python robot_bridge.py --port 8888
```

## 二、启动实时联动

1. 控制台网页打开，连接桥接，进入「关节控制」，打开接管模式。
2. 打开 Blender 模型：
   ```bat
   "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
     "<repo-root>\model\robot_console_rig.blend"
   ```
3. 在 Blender 的 **Text Editor** 里选 `LIVE_CONSOLE`（已嵌在 .blend 里）→ **Run Script**。
   也可以打开 `scripts/live_console_pose.py` 再 Run Script；两者等价。
4. 拖控制台的关节滑条 / 加载预设，模型会跟着动。
5. **再 Run Script 一次 = 停止**（或关闭 Blender）。

启动后：

- 3D 视图里彩色球/标签会自动隐藏，方便看模型。
- 右上 Outliner 的 `CONSOLE_RIG` 骨骼可以展开。
- Text Editor 里会生成 `LIVE_CONSOLE_STATUS`，显示模式、最后更新时间、关节数、错误。
- Blender 系统控制台会打印 `[live] bridge=... mode=...`。

## 三、两种模式

脚本顶部：

```python
BRIDGE_URL = "http://127.0.0.1:8888"
FORCE_MODE = "auto"          # auto / targets / actual
TARGETS_HZ = 20.0
```

| 模式 | 数据 | 频率 | 适用 |
|---|---|---|---|
| `targets` | `/api/joint/targets` 的最后下发目标 | ~20Hz | 滑条/预设，跟手 |
| `actual` | `/api/pose {"fast": true}` 的实际位置 | ~1Hz | 动作播放/复位，真实数字孪生 |
| `auto`（默认） | 有 targets 端点就用 targets，否则 actual | — | 推荐 |

- **动作播放（Motion）不会写 `/api/joint/write`**，所以 targets 缓存不会更新。
  看动作时把 `FORCE_MODE` 改成 `"actual"` 再启动。
- `targets` 模式如果还没有任何目标（刚开控制台/没接管），会临时用 actual 兜底。
- 如果启动时 bridge 还没起，脚本会先用 actual 并每 5s 重新探测；bridge 起来后会自动
  切到 targets（`FORCE_MODE="auto"` 时）。
- 控制台滑条的写入频率约 8Hz，模型按最新目标 20Hz 应用，看起来是 8Hz 的步进；
  需要更平滑可以在 live 脚本里加一阶插值，目前没做。
- **方向配置**在 `model/joints_3d.json` 的 `axis` / `sign`；live 和离线脚本都读它。
  9/22/28/30（右肩R、右髋R、右踝R、右髋Y）设为 `sign:-1`，让左右同向滑条产生镜像姿态；
  如果某个方向看起来反了，直接改该关节的 sign。详见 `model/RIG_AUDIT.md`。

## 四、zero 值

控制台 3D 预览用 `relDeg = (raw - zero) * 360 / 4095`，`zero` 来自 zero.ini。
`/api/pose` 响应里带 `zero_values`；`/api/joint/targets` 返回 bridge 缓存的
`zero_values`（60s 有效）。

- 如果 targets 响应的 `zero_values` 是空的，脚本按 2048 处理。
- 想确保 zero 正确：先在控制台点一次「读取回显」/打开 3D 预览（会走 `/api/pose`，
  把 zero 缓存填上），再启动 live；或者先 `FORCE_MODE="actual"` 跑一次。
- 真机 zero.ini 改过的话，重启 bridge / 等 60s 缓存过期。

## 五、测试（不接真机）

```bat
python scripts/mock_console_bridge.py 8899
```

另开终端：

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/test_live_bridge.py
```

测试脚本把 `BRIDGE_URL` 指到 8899，自动验证 targets/actual 两条路并渲染
`out/live_test/`。

## 六、限制

- live 脚本必须在 **Blender GUI** 里跑（`bpy.app.timers`）；`blender -b` 不适合实时视图。
- 模型是控制台映射（11=右肘、头 1/2），不是真机实测映射。
- 骨架是 kitbash 刚体权重，大角度仍会看到肘/膝/腕/踝接缝（见 `CONSOLE_RIG.md`）。
- 没有 IK/地面接触/防穿模；就是按控制台角度直接 FK。
- 桥接是 localhost，无鉴权；不要暴露到公网。
- targets 缓存不区分“滑条写入”和“预设批量写入”，两者都会更新；Motion/复位不会。

## 文件

| 文件 | 说明 |
|---|---|
| `LIVE_CONSOLE`（.blend 内 Text Block） | Blender 内一键启动/停止的启动器 |
| `scripts/live_console_pose.py` | 启动器（找到 scripts/ 后调 core.start） |
| `scripts/live_bridge_core.py` | HTTP 线程 + bpy timer + 骨架驱动核心 |
| `scripts/console_pose_math.py` | pose 解析 + 骨骼 matrix_basis 数学层 |
| `scripts/mock_console_bridge.py` | 本地 mock bridge（测试用） |
| `scripts/test_live_bridge.py` | 端到端 live 测试 |
| `patches/console_bridge_targets.patch` | 控制台 bridge 补丁 |
| `model/robot_console_rig.blend` | 被驱动的骨架模型 |
