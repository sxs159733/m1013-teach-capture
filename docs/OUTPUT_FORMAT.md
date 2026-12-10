# 采集输出格式

每一轮任务都在 `采集与规划记录/` 下建一个独立目录，
名字是 `<任务类型>_<YYYYmmdd_HHMMSS_微秒>`：

| 前缀 | 触发动作 |
|---|---|
| `离线规划_` | 点「离线规划」，只算路径和拍照点 |
| `DART仿真_` | 点「生成 DRL」，额外产出 `.drl` |
| `采集任务_` | 点「实机执行」，会真的动机械臂 |
| `实时预览_` | 点「实时预览」，只有灰度帧 |
| `机械臂连接_` | 点「连接机械臂」，只有遥测日志 |

**一次任务一个目录**，从不覆盖历史。换参数重跑会得到新目录，方便对比。

---

## 1. 目录内容

```
采集任务_20261209_213012_456789/
├── config.json              # 本轮完整参数快照
├── trajectory_raw.csv       # 示教文件转成的纯 CSV（原样，含表头）
├── trajectory_fitted.csv    # PCHIP / SLERP 插值后的路径节点
├── capture_points.csv       # 只含拍照点
├── segments.txt             # 发给控制器的分段（后端直接读这个）
├── session.log              # 后端 stdout/stderr 全量
├── robot_poses.csv          # 每个拍照点的机械臂位姿（21 列 × N 行）
├── camera_poses.csv         # 换算到基座的相机位姿（启用外参预设时）
├── camera_intrinsics.json   # 相机内参（掩码非 0 时）
├── report.json              # 任务收尾摘要
├── images/                  # 000001.png …
├── depth/                   # 000001.tiff …
└── pointcloud/              # 000001.ply …
```

**前缀是任务类型，不是机器人编号。** 双机场景下换 IP 重跑即可。

---

## 2. config.json

键名直接沿用界面上的中文标签，方便和后端对账：

```json
{
  "示教 CSV": "D:\\data\\connector.csv",
  "CSV 角度": "deg",
  "CSV 长度": "mm",
  "Time 单位": "s",
  "规划模式": "等次数",
  "次数 / 间隔 / 百分比列表": "18",
  "旋转权重 mm/rad": "30",
  "任务": "自动采集",
  "速度 °/s 或 mm/s": "5",
  "到位等待 s": "0.5",
  "控制柜 IP": "192.168.137.101",
  "相机 IP": "192.168.137.52",
  "关节轨迹执行": "逐点 MoveJ",
  "起点处理": "自动低速到首点",
  "示教时激活的 TCP 名称": "",
  "外参应用": "关闭",
  "include_endpoints": 1,
  "output_mask": 1,
  "space": "joint",
  "capture_count": 18
}
```

`output_mask`：`1`=灰度 `2`=深度 `4`=点云，相加组合；`0` 表示仅复现不拍照。

---

## 3. 轨迹与分段

### 3.1 `trajectory_fitted.csv`

```csv
parameter,j1,j2,j3,j4,j5,j6
0,10.000,−12.000,95.000,0.000,70.000,15.000
0.15,11.500,...
```

- `parameter` 是**归一化时间**（秒，减去了首个采样点），不是行号
- 因为路径节点是"示教节点 ∪ 拍照点"的并集，所以行数 ≥ 示教行数
- 任务空间时列名换成 `x,y,z,rx,ry,rz`（角度已按 ZYZ 反解成欧拉角）

### 3.2 `capture_points.csv`

同样的列，只保留需要拍照的那几行。行数 = 界面显示的拍照点数。

### 3.3 `segments.txt`

后端**唯一**读取的轨迹文件。格式是重复的块：

```
5 12
<j1> <j2> <j3> <j4> <j5> <j6>     ← 5 行
...
3 0
<...>                              ← 3 行，0 表示这一段不拍照
```

- 每块第一行 `n id`：`n` = 本段点数（≤ `MAX_SPLINE_POINT`，即 100），
  `id` = 本段终点若拍照则写累计编号（1,2,3…），否则写 `0`
- 数值用 `%.9g`，空格分隔
- 为什么要预先分段？控制器的样条接口一次最多 100 点，
  且实测不能在任意点被中断——所以拍照点和点数上限都必须落在段边界上

---

## 4. 位姿表

### 4.1 `robot_poses.csv`

21 列，一行一个拍照点：

| 列 | 单位 | 说明 |
|---|---|---|
| `id` | — | 拍照编号，与图像文件名一致（1 → `000001.png`） |
| `before_ms` | ms | 曝光前的时间戳（Unix，毫秒） |
| `after_ms` | ms | 曝光返回后的时间戳 |
| `x y z` | mm | 拍照时控制器返回的**基座系 TCP 位置** |
| `a b c` | deg | 同上的 ZYZ 欧拉角 |
| `j1…j6` | deg | 拍照时的**关节角**（实际读数） |
| `flange_x…flange_c` | mm / deg | 法兰位姿，用于外参换算 |

> `x..c` 与 `j1..j6` 是两次独立读取，中间隔着一次 `capture2D`。
> 后端在曝光前后各校验一次"机械臂没动"，误差阈值 0.05°，所以可以认为两者同步。

### 4.2 `camera_poses.csv`

只在 `外参应用` 不是"关闭"时生成，8 列：

| 列 | 说明 |
|---|---|
| `id` | 同上 |
| `x_mm y_mm z_mm` | 相机光心在基座系的位置 |
| `qw qx qy qz` | 相机姿态四元数（**实部在前**，与 scipy 的 `from_quat` 默认 `xyzw` 顺序相反） |

计算方式：`法兰位姿 × 相机→法兰外参`。外参来自 `settings.json` 的 `extrinsic_presets`，
每个预设记录平移与四元数和它绑定的机械臂角色（`robot1` / `robot2`）。

**这是手眼标定的输入。** 用错外参比不用外参更糟——会得到一组自洽但错误的相机位姿。

---

## 5. 图像与点云

| 文件 | 格式 | 说明 |
|---|---|---|
| `images/000001.png` | 8-bit 灰度 PNG | 后端先写无损 PGM（P5 二进制），界面收尾时转 PNG 并删掉 PGM |
| `depth/000001.tiff` | float32 TIFF | 单位 mm，无量化。后端写 `.raw`（int32 宽、int32 高，再 float32 数据），界面转 TIFF |
| `pointcloud/000001.ply` | PLY | 由 SDK `saveUntexturedPointCloud` 直接写出，未贴纹理 |

三者的编号一一对应。只有勾选了对应复选框才会出现相应子目录。

### 5.1 `camera_intrinsics.json`

```json
{
  "texture": { "fx": 2242.1, "fy": 2242.1, "cx": 1120.3, "cy": 840.7,
               "distortion_k1_k2_p1_p2_k3": [-0.12, 0.04, 0.0, 0.0, 0.0] },
  "depth":   { "fx": ..., "fy": ..., "cx": ..., "cy": ..., "distortion_k1_k2_p1_p2_k3": [...] }
}
```

两套内参分开记录——灰度图和深度图的成像参数不同，标定时别混用。

---

## 6. `report.json`

```json
{ "status": "complete", "saved_samples": 18, "exit_code": 0 }
```

| `status` | 含义 |
|---|---|
| `complete` | 后端正常退出 |
| `stopped` | 操作员点了停止（目录里有 `STOP`），已采到的数据仍然有效 |
| `failed` | 后端非 0 退出，或有异常。**注意数据可能不完整** |

`saved_samples` 是 `robot_poses.csv` 的行数，也就是真正落盘的拍照数。
它小于计划的拍照点数时，说明中途停了或被跳过了。

---

## 7. 拿去做标定时的注意事项

1. **必须核对 `report.json`**：`status` 不是 `complete`，`saved_samples` 与计划不符，就先别用。
2. **确认 `session.log` 里没有重试告警**：`重试前机械臂发生移动` 这类行意味着某次曝光位置不干净。
3. **深度图单位是毫米**，不是米，也不是相机原始单位。
4. **`camera_poses.csv` 的四元数顺序**是 `w,x,y,z`；喂给 `scipy` 要写成 `[qx,qy,qz,qw]`：

```python
import numpy as np, pandas as pd
from scipy.spatial.transform import Rotation

df = pd.read_csv("camera_poses.csv")
rot = Rotation.from_quat(df[["qx", "qy", "qz", "qw"]].to_numpy())  # 注意列顺序
```

5. **两份 CSV 都按 `id` 对齐**，不要按行号对齐——中间可能有跳号。
