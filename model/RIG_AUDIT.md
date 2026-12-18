# 骨架/蒙皮检查：部位、方向、左右对称

> 历史文档：检查对象 `model/robot_console_rig.blend` 已清理；当前保留的骨架模型为
> `model/robot_console_rig_live.blend`（同一 `CONSOLE_RIG` 拓扑，10% 减面）。

日期：2026-11-26  
对象：`model/robot_console_rig.blend`（控制台 27 关节 + 骨盆根）  
配置：`model/joints_3d.json`（axis + sign）

## 1. 转动的部位是不是同一块

用每个顶点的主导顶点组统计范围（`scripts/audit_rig_parts.py`）：

| 骨骼 | 顶点数 | x 范围 | z 范围 | 判定 |
|---|---|---|---|---|
| C04 左肩R（上臂） | 20170 | +0.32…+0.62 | +2.97…+3.78 | 上臂 |
| C06 左肘P（小臂） | 18973 | +0.45…+0.77 | +2.38…+3.02 | 小臂 |
| C08 左腕P（手） | 22101 | +0.45…+0.81 | +1.96…+2.44 | 手/腕 |
| C29 左髋Y（大腿） | 17325 | +0.04…+0.45 | +1.46…+2.33 | 大腿 |
| C23 左膝P（小腿） | 37408 | +0.16…+0.47 | +0.32…+1.52 | 小腿 |
| C25/C27 左脚 | 28251/20684 | +0.19…+0.66 | +0.07…+0.87 | 脚/鞋 |
| C01 头 | 71992 | -0.25…+0.25 | +3.87…+4.55 | 头 |
| C02 颈 | 18181 | -0.26…+0.26 | +3.70…+3.95 | 领口/颈 |

**修掉的一个真实错误**：之前手/腕的部分顶点被分到了大腿组 C29/C30
（C29 的 x 最大到 0.75，z 到 2.33），转髋时手会跟着腿走 / 转肩时手不跟手臂。
现在把“手区域”判定放宽到 `|x|>0.42, 1.85<z<2.60`，大腿组回到 x≤0.45，
手组 C08/C13 是 x 0.45…0.81、z 1.96…2.44，不再混。

剩下的不是“分错块”，而是模型本身的 kitbash 接缝：肘/膝/腕/踝是独立小件，
大角度弯曲会看到模型自带的缝；裙摆/骨盆（P00）按设计保持不动，腰扭转时裙层会有一条亮带。

## 2. 方向是否一致（左右镜像）

`scripts/audit_joint_directions.py`：给左右成对关节同样的控制台角度 +20°，
比较探测点在镜像后的误差（0 = 完全左右对称）。

| 关节对 | 静止误差 | 同号误差（未加 sign） | 反号误差 | 现在的 sign |
|---|---|---|---|---|
| 肩P 3 / 7 | 0 | 0.0000 | 0.7658 | +1 |
| **肩R 4 / 9** | 0 | **0.7412** | 0.0000 | **-1** |
| 肘P 6 / 11 | 0 | 0.0000 | 0.4063 | +1 |
| 腕P 8 / 13 | 0 | 0.0000 | 0.1649 | +1 |
| 髋P 19 / 20 | 0 | 0.0000 | 1.2170 | +1 |
| **髋R 21 / 22** | 0 | **1.2408** | 0.0000 | **-1** |
| **髋Y 29 / 30** | 0 | **0.2163** | 0.0000 | **-1** |
| 膝P 23 / 24 | 0 | 0.0000 | 0.6720 | +1 |
| 踝P 25 / 26 | 0 | 0.0000 | 0.1818 | +1 |
| **踝R 27 / 28** | 0 | **0.1368** | 0.0000 | **-1** |

所以 `joints_3d.json` 里：

- 9、22、28、30 → `sign: -1`
- 其余 → `sign: +1`
- `axis` 保持控制台 `SKELETON` 的 x/y/z

加了 sign 后，所有 10 对的同号镜像误差都变成 **0.000000**。
单关节方向也逐项镜像，例如：

- 肩外展：左 +X / 右 -X（都向外）
- 髋外展：左 +X / 右 -X
- 髋 yaw：左 -X / 右 +X
- 踝 roll：左 -X / 右 +X
- 肩/肘/膝/踝 pitch：左右 y/z 位移完全一致

### 中间/中立位的方向约定

| 关节 | +角度方向 |
|---|---|
| 1 头Y | 向机器人左侧转 |
| 2 颈P | 低头/向前 |
| 12 腰Y | 上半身向左侧转 |
| 15 腰P / 16 胸P | 向前弯 |
| 14 腰R / 17 胸R | 向机器人右侧倾 |
| 3/7 肩P | 手臂向后上方摆 |
| 6/11 肘P | 小臂向后上方弯 |
| 8/13 腕P | 手向后上方弯 |
| 19/20 髋P | 腿向后上方摆 |
| 23/24 膝P | 小腿向后（正常屈膝） |
| 25/26 踝P | 脚尖向下 |
| 4/9 肩R | 向外展（sign 修正后） |
| 21/22 髋R | 向外展（sign 修正后） |
| 29/30 髋Y | 左右镜像 yaw |
| 27/28 踝R | 左右镜像 roll |

如果某个方向你觉得反了，直接改 `joints_3d.json` 里那个关节的 `sign`（+1↔-1）；
如果轴不对，改 `axis`（x/y/z）。`scripts/console_pose_math.py` 和
`scripts/apply_console_pose.py` 都会读取这个文件。

> 注意：控制台 HTML 自带的 3D 预览**不读** `joints_3d.json`，它仍用原始 SKELETON。
> 所以 9/22/28/30 的模型动作会和控制台 3D 预览相反；这是为了让 Blender 模型左右对称。
> 如果要让模型严格跟控制台 3D 预览，把这四个 sign 改回 +1。

## 视觉检查（半程全成对 +25°）

渲染：`out/rig_audit2/front.png`、`left.png`、`three_quarter.png`。

- 左右肢体、手、脚完全镜像。
- 仍能看到：
  - 裙摆/骨盆（P00）按设计不跟腿；腿大幅外展/后摆时，裙子内面和大腿内侧被拉开成长条
  - 肩/袖口大幅外展时露出内衬薄片
  - 肘、膝、腕、踝的模型自带接缝
- 这些是 **kitbash 分件/衣物壳** 的分离，不是骨骼把左右/部位分错；
  方向、镜像、回零都不受影响。需要更干净的话，下一步是给裙子/袖口做权重 paint
  或加布料骨骼。

## 3. 转到一半 / 回中立位，左右是否对得上

`scripts/audit_mesh_symmetry.py`：对 164,912 对左右肢体顶点做镜像比较。

| 姿态 | 平均镜像误差 | 最大镜像误差 |
|---|---|---|
| 所有成对关节 +10°（半程） | 0.000000 | 0.000000 |
| 所有成对关节 +25°（大半程） | 0.000000 | 0.000000 |
| 全部回 0° 后 vs 静止网格 | — | 0.00000048 |

- 半程和大半程左右肢体完全镜像。
- 回中立位误差 4.8e-7，是浮点噪声，视觉上等于精确回位。

## 复跑检查

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_rig_parts.py
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_joint_directions.py
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_mesh_symmetry.py
```

## 这次同步改动的文件

- `model/robot_console_rig.blend`：重新蒙皮（手不再绑到大腿）+ 重新嵌入 `LIVE_CONSOLE`
- `model/joints_3d.json`：新增 axis/sign 控制配置
- `scripts/console_pose_math.py`、`scripts/apply_console_pose.py`：读取 `joints_3d.json` 并应用 sign
- `scripts/audit_rig_parts.py`、`scripts/audit_joint_directions.py`、`scripts/audit_mesh_symmetry.py`：三项检查脚本
