# 控制台版 3D 模型：对称站姿 + 27 关节

> 历史文档：本文涉及的中间 `.blend`（`model/initial.blend`、
> `model/robot_console_symmetric.blend`、`model/robot_servo_map.blend`）已清理；
> 当前仅保留 `model/robot_console_rig_live.blend` 及 `model/*.json` 数据，
> 下方打开/重建命令仅作历史记录。

生成日期：2026-11-26  
源模型：`model/initial.blend`（无底座/支杆版，660,069 顶点，总高 4.512）  
控制台依据：`figurobot-console` 上游仓库（commit `bc370e7`）的
`figurobot-console.html` → `SERVO_IDS` / `SKELETON`。

## 做了什么

1. **对称站姿**
   - 身体（`z < 3.90`）按 **+X 侧（机器人左半边）** 做 Blender `Symmetrize`，
     左右镜像成同一个站姿：两只手同一深度、两条腿同一深度、脚并齐。
   - 头/脸是很多独立小件，直接按 x=0 镜像会出现“两张脸”；所以头不平移镜像，
     而是整体做平滑 X 回中（约 -0.1095），并轻微下沉 0.035 藏进领口。
   - 结果：正面、侧面看都是对称站姿；脸的形状保持原样，不会出现双脸。
2. **关节分布完全按控制台的 `SKELETON`**
   - 27 个 ID、名称、父子关系、局部轴向全部照抄控制台。
   - 头 2 个、左臂 4 个、右臂 4 个、腰 5 个、左腿 6 个、右腿 6 个 = **27**。
   - 关节放在对称站姿网格的实际位置（肩/肘/腕用阶段 1 定位，腰/腿按网格轴线估计）。
3. **关节用 Empty + 彩色球标出**
   - Empty 的父子链 = 控制台 `SKELETON` 的 parent 链。
   - Empty 自定义属性：`servo_id`、`console_name`、`axis_console`、`group`。
   - 球上数字 = 舵机 ID；颜色：黄头、蓝左臂、橙右臂、绿腰、青左腿、紫右腿。

## 27 关节表

坐标单位 = 模型单位；Z 向上；机器人自身左侧 = +X。  
`axis` 是控制台 `SKELETON` 里的局部旋转轴（控制台坐标：x=左右，y=上下，z=前后）。

| ID | 名称 | 父 | axis | 位置 (x, y, z) | 部位 |
|---|---|---|---|---|---|
| 1 | 头Y | 2 | y | 0.000, -0.030, 3.920 | 头 |
| 2 | 颈P | 17 | x | 0.000, -0.030, 3.840 | 头 |
| 3 | 左肩P | 17 | x | 0.430, 0.160, 3.520 | 左臂 |
| 4 | 左肩R | 3 | z | 0.510, 0.160, 3.475 | 左臂 |
| 6 | 左肘P | 4 | x | 0.530, 0.315, 3.000 | 左臂 |
| 8 | 左腕P | 6 | x | 0.693, 0.281, 2.407 | 左臂 |
| 7 | 右肩P | 17 | x | -0.430, 0.160, 3.520 | 右臂 |
| 9 | 右肩R | 7 | z | -0.510, 0.160, 3.475 | 右臂 |
| 11 | 右肘P | 9 | x | -0.530, 0.315, 3.000 | 右臂 |
| 13 | 右腕P | 11 | x | -0.693, 0.281, 2.407 | 右臂 |
| 12 | 腰Y | 骨盆 | y | 0.000, -0.020, 2.550 | 腰 |
| 15 | 腰P | 12 | x | 0.000, -0.020, 2.700 | 腰 |
| 14 | 腰R | 15 | z | 0.000, -0.020, 2.850 | 腰 |
| 16 | 胸P | 14 | x | 0.000, -0.020, 3.020 | 腰 |
| 17 | 胸R | 16 | z | 0.000, -0.020, 3.180 | 腰 |
| 19 | 左髋P | 骨盆 | x | 0.175, -0.010, 2.320 | 左腿 |
| 21 | 左髋R | 19 | z | 0.235, -0.010, 2.370 | 左腿 |
| 29 | 左髋Y | 21 | y | 0.175, -0.010, 2.420 | 左腿 |
| 23 | 左膝P | 29 | x | 0.320, 0.000, 1.510 | 左腿 |
| 25 | 左踝P | 23 | x | 0.355, 0.250, 0.470 | 左腿 |
| 27 | 左踝R | 25 | z | 0.355, 0.250, 0.560 | 左腿 |
| 20 | 右髋P | 骨盆 | x | -0.175, -0.010, 2.320 | 右腿 |
| 22 | 右髋R | 20 | z | -0.235, -0.010, 2.370 | 右腿 |
| 30 | 右髋Y | 22 | y | -0.175, -0.010, 2.420 | 右腿 |
| 24 | 右膝P | 30 | x | -0.320, 0.000, 1.510 | 右腿 |
| 26 | 右踝P | 24 | x | -0.355, 0.250, 0.470 | 右腿 |
| 28 | 右踝R | 26 | z | -0.355, 0.250, 0.560 | 右腿 |

> 肩 P/R 两个球在控制台里几乎同点；为了不叠在一起，表里把肩 R 的显示位置向外/向下
> 挪了约 0.09。真实转轴位置以肩 P 为准。

## 关键提醒：这版是“控制台映射”，不是真机实测映射

- 控制台把 **11 当右肘**，头只有 1/2；模型这版也照此：11 = 右肘P。
- 2026-11-17 真机实测是 **11 = 头第三路**，4/7 = 左腕两路，9 = 右腕，
  左右臂不对称（左 4、右 3）。
- 所以：
  - 要和控制台 3D 预览/关节滑条**看起来一致** → 用现在这版 `robot_console_symmetric.blend`。
  - 要跟真机**实际动作**一致 → 用之前的 `robot_servo_map.blend` / `servo_joints.json`。
  - 两版不能混用；否则控制台推 11 时，模型动右肘、真机动头。

## 已知小问题

- **领口左侧有一条小接缝**：头/领口是两组独立的小件，身体镜像 + 头回中后错位。
  不影响关节布局；需要的话下一步可以补一圈领口 fold 或重拓扑。
- **不是完美镜像**：身体按 +X 侧镜像；脸保留原网格（只回中，不镜像），
  所以脸部细节本身仍可能有极轻微左右差异。
- **还没有骨架/蒙皮**：27 个关节目前是父子 Empty，网格不会跟着动。
  要“通过控制台控制模型”，下一步需要：
  1. 用这 27 个 Empty 生成 Armature（父子/轴向已经对齐控制台）；
  2. 蒙皮（或按硬分件做刚体权重）；
  3. 把控制台的 0–360° 角度映射成骨骼局部旋转（axis 字段已写在 JSON/Empty 里）。

## 文件

| 文件 | 说明 |
|---|---|
| `model/robot_console_symmetric.blend` | **打开这个**：对称站姿 + 27 关节控制台布局 |
| `model/console_joints.json` | 27 关节表（ID/名称/父/axis/坐标，改完可重跑脚本） |
| `scripts/build_console_symmetric.py` | 从 `model/initial.blend` 重建（对称化 + 放关节 + 存盘） |
| `scripts/render_console_symmetric.py` | 两遍 Workbench 渲染 + 合成校验图 |
| `out/console_symmetric/front.png` | 正面全景 |
| `out/console_symmetric/back.png` | 背面全景 |
| `out/console_symmetric/left.png`、`right.png` | 左右侧视 |
| `out/console_symmetric/head_*.png` | 头/颈特写 |
| `out/console_symmetric/torso_*.png` | 腰/肩特写 |
| `out/console_symmetric/legs_*.png` | 膝/踝特写 |

## 怎么打开检查

1. 直接看 `out/console_symmetric/front.png`、`left.png`、`head_front.png`。
2. 在 Blender 5.3 打开：
   ```bat
   "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
     "<repo-root>\model\robot_console_symmetric.blend"
   ```
3. 小键盘 **1** 正面、**3** 侧面、**Ctrl+1** 背面；没有小键盘按 **`~`** 选视图。
4. Outliner：
   - `CONSOLE_JOINTS`：27 个父子 Empty（父链 = 控制台 SKELETON）
   - `CONSOLE_MARKERS`：彩色球
   - `CONSOLE_LABELS_F` / `CONSOLE_LABELS_B`（背面默认隐藏）
   - `CONSOLE_CAMERAS`：11 个正交相机
5. 点一个球或 `C03_左肩P`，在 **Object Properties > Custom Properties** 看
   `servo_id` / `console_name` / `axis_console` / `group`。
6. Text Editor 里选 `README_console_model` 有内置说明。
7. 在 Outliner 展开 `C12_腰Y → C15_腰P → C14_腰R → C16_胸P → C17_胸R`，
   可以核对父子链和控制台一致。
