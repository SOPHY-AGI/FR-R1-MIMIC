# 控制台版模型骨架 + 蒙皮

> 历史文档：文中 `model/robot_console_symmetric.blend` 与
> `model/robot_console_rig.blend` 已清理；当前保留的是同一 `CONSOLE_RIG` 骨架的
> 10% 减面运行版 `model/robot_console_rig_live.blend`。

日期：2026-11-26  
输入模型：`model/robot_console_symmetric.blend`（对称站姿 + 控制台 27 关节）  
输出：`model/robot_console_rig.blend`（28 根骨骼 + 蒙皮）  
驱动脚本：`scripts/apply_console_pose.py`

## 现在有什么

`model/robot_console_rig.blend` 里：

- 网格 `node_0`：664,864 顶点，已加 **Armature 修改器**，父级是 `CONSOLE_RIG`
- 骨架 `CONSOLE_RIG`：**28 根骨骼** = 骨盆根 + 27 个舵机关节
- **28 个顶点组**，0 个未赋权重顶点
- 骨骼名 = `C<id>_<name>`，例如 `C03_左肩P`，与 `console_joints.json` / 控制台一致
- 静止姿态下网格和对称站姿模型完全一致

## 骨骼父子链（= 控制台 SKELETON）

```
P00_骨盆
├── C12_腰Y → C15_腰P → C14_腰R → C16_胸P → C17_胸R
│   ├── C02_颈P → C01_头Y
│   ├── C03_左肩P → C04_左肩R → C06_左肘P → C08_左腕P
│   └── C07_右肩P → C09_右肩R → C11_右肘P → C13_右腕P
├── C19_左髋P → C21_左髋R → C29_左髋Y → C23_左膝P → C25_左踝P → C27_左踝R
└── C20_右髋P → C22_右髋R → C30_右髋Y → C24_右膝P → C26_右踝P → C28_右踝R
```

躯干/手臂/头都挂在 `C17_胸R` 下；腿挂在骨盆根下——和 `figurobot-console.html`
的 `SKELETON` 一致。

## 蒙皮方式（为什么有点粗糙）

模型不是一整块连续皮肤，而是 **3,572 个独立连通小件**（衣服/头发/五官/鞋…）。
所以用的是“分件刚体 + 躯干平滑”的混合权重：

| 区域 | 绑定 |
|---|---|
| 头/五官（质心 z>3.92） | `C01_头Y` 100% |
| 脖子（3.84<z≤3.92, \|x\|<0.25） | `C02_颈P` 100% |
| 领口/胸口（3.6<z≤3.84, \|x\|<0.25） | `C17_胸R` 100% |
| 左/右臂 | 按连通分量质心选最近骨段：4/6/8 或 9/11/13，整件 100% |
| 手/腕（\|x\|>0.48, 2.0<z<2.6） | 最近的腕骨 8/13 100% |
| 左/右腿 | 最近的 29/23/25/27 或 30/24/26/28，整件 100% |
| 躯干/裙子 | 按顶点 z 在 骨盆→12→15→14→16→17 之间线性平滑 |

- 四肢用刚体是刻意的：模型本来就是分件，刚体不会把袖子/裤腿拉成面条。
- 代价：肘/膝/腕/踝弯大了会看到模型自带的接缝（不是新加的洞）。

## 应用控制台姿态

### 命令

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend ^
  --python scripts/apply_console_pose.py -- ^
  --pose model/console_pose_demo.json ^
  --render out/console_pose
```

- `--pose <json>`：控制台导出的关节预设 / `/api/pose` 回读 / 扁平 `{id: 角度}`
- `--demo`：不接文件，跑一个内置演示姿态
- `--render <dir>`：输出 `front.png`、`left.png`、`three_quarter.png`
- `--save <path>`：把应用姿态后的场景另存为 .blend
- `--relative`：扁平 `{id: 数值}` 按“相对度”解释（默认按绝对角 0–360）
- `--ortho 6.0`：渲染正交相机范围

演示图已经在 `out/console_pose/front.png`、`left.png`、`three_quarter.png`。

### 支持的 JSON 格式

**1. 控制台关节预设（`figurobot-joint-preset-v1`）**

```json
{
  "format": "figurobot-joint-preset-v1",
  "servoIds": [1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30],
  "joints": {
    "1": {"angle": 215, "tick": 2446},
    "3": {"angle": 140, "tick": 1593}
  }
}
```

- 缺的 ID 按中立（rel=0）处理。
- 同时有 `angle` 和 `tick` 时优先用 `tick`。
- `model/console_pose_demo.json` 就是一个完整例子。

**2. `/api/pose` 回读**

```json
{"joints": {"3": {"raw": 2500, "angle": 219.8, "online": true}}}
```

`raw` / `tick` / `position` 任一存在即按 tick 解释。

**3. 扁平映射**

```json
{"1": 215, "3": 140, "23": 225}
```

默认数值是 **绝对角 0–360**；加 `--relative` 则数值是相对度。

**4. zero 值**

```json
{"zero": 2048, "joints": {...}}
```

或按关节：

```json
{"zero": {"3": 2100, "8": 2010}, "joints": {...}}
```

不写默认 `2048`（= 180°）。控制台从 `zero.ini` 读到的零点可以直接传进来。

## 角度换算（和控制台 3D 预览一致）

控制台 `updatePose3D()` 的逻辑：

```js
relDeg = (raw - zero) * 360 / 4095
group.rotation[axis] = degToRad(relDeg)
```

本脚本做同样的事：

```
relDeg_j = (raw_j - zero_j) * 360 / 4095      或   angle_j - zero_j*360/4095
R_j = R_parent * R_axis(relDeg_j)
```

- 控制台轴是 Y-up、面朝 +Z；映射到 Blender（Z-up、面朝 -Y）：
  - console x → Blender x
  - console y → Blender z
  - console z → Blender -y
- 骨骼不依赖自身 roll；脚本用
  `matrix_basis = rest^-1 · D_parent^-1 · D_j · rest`
  把每根骨骼的局部基写进去，避免 `pose_bone.matrix` 被父级重复叠旋转的问题。
- 0° = 模型对称站姿；所有 `angle=180` / `tick=2048` 时模型不动。

## 已知问题 / 限制

1. **四肢是刚体分件**：肘、膝、腕、踝大角度弯曲时能看到模型自己的接缝/空隙。
   这是 kitbash 模型的结构问题，不是权重漏了；要做无缝需要重新拓扑/加关节球。
2. **少量布料薄片**在极端姿态下会翘起/看起来像分离（袖子、肩口）。
3. **裙摆**扭转时有一条横向亮带（裙层重叠/z-fight）。
4. **头/领口**有一小条接缝（头和领口是两组独立小件）。
5. **这版是控制台映射**：11 是右肘、头只有 1/2；真机实测是 11=头第三路、
   左右臂不对称。要跟真机动作一致，请用 `robot_servo_map.blend` / `servo_joints.json`。
6. **没有 IK/约束**：只是按控制台角度直接 FK；不做地面接触/防穿模。
7. 实时联动已经做了：`scripts/live_console_pose.py` + `patches/console_bridge_targets.patch`，
   见 `model/LIVE_CONSOLE.md`。

## 打开检查

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  "<repo-root>\model\robot_console_rig.blend"
```

- 选中 `CONSOLE_RIG` → **Pose Mode**，转任意骨骼，网格会跟着动。
- Outliner 里 `CONSOLE_MARKERS` / `CONSOLE_LABELS_*` / `CONSOLE_LEGEND` 可以隐藏，
  看纯模型。
- 骨骼名就是舵机 ID，直接和 `console_joints.json` 对照。
- Text Editor 里选 `README_console_rig` 有内置说明。

## 文件

| 文件 | 说明 |
|---|---|
| `model/robot_console_rig.blend` | **骨架 + 蒙皮**，用这个做控制 |
| `model/robot_console_symmetric.blend` | 对称站姿 + 27 关节标记（没有骨架） |
| `model/console_joints.json` | 27 关节 ID/父/axis/坐标（几何/骨架源） |
| `model/joints_3d.json` | 3D 控制配置：axis + sign（9/22/28/30 = -1） |
| `model/RIG_AUDIT.md` | 部位/方向/左右对称三项检查结果 |
| `model/console_pose_demo.json` | 控制台预设格式的演示姿态 |
| `scripts/build_console_rig.py` | 从 symmetric 模型重建骨架 + 权重 |
| `scripts/apply_console_pose.py` | 应用 console pose JSON / 预设并渲染 |
| `out/console_pose/*.png` | 演示姿态渲染 |

## 重建

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_symmetric.blend --python scripts/build_console_rig.py
```

改权重分类阈值在 `build_console_rig.py` 的 `for r in uniq:` 分支里；
也可以用 Blender 的 Weight Paint 手动修某个区域。
