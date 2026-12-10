# DB358999 · 示教轨迹视觉采集工作站

按**示教好的轨迹**自动走位、在指定位置停下拍照，把灰度图 / 深度图 / 点云
连同机械臂位姿一起存成一份可直接做**手眼标定**的数据集。

面向斗山 M1013 + 梅卡曼德 Mech-Eye 面阵相机的工作站。界面 Tk，设备后端 C++。

![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![Platform](https://img.shields.io/badge/Platform-Windows%20x64-lightgrey)
![UI](https://img.shields.io/badge/UI-Tk%20%2B%20matplotlib-green)
![Backend](https://img.shields.io/badge/Backend-C%2B%2B17%20%2B%20DRFL%20%2B%20MechEye-informational)
![License](https://img.shields.io/badge/License-MIT-yellow)

> **这个程序会让机械臂真的动起来。** 上电前请读完 [安全须知](#安全须知)。

---

## 解决什么问题

做手眼标定要有几十组「同一时刻的相机图像 + 机械臂位姿」。
手工方法是操作员拿示教器一点点挪、每挪一次按一下采图——几十个点挪半小时，还容易记错对应关系。

这个工具把这件事变成一次点击：

```
示教一次轨迹 ──► 规划出 N 个拍照点 ──► 机械臂自动走位，每点停稳后采图
                                          │
                                          └──► 图像 + 位姿 一一对应，直接进标定
```

示教轨迹可以从**示教器导出的 CSV/Excel** 来，也可以是别的程序录的关节序列。
程序负责插值、等距/等时/等次数分布拍照点、分段、生成 DRL 仿真、实机执行。

---

## 功能

| 模块 | 说明 |
|---|---|
| **示教数据解析** | 读 CSV / Excel（`.xlsx`），自动识别 `J1…J6` 或 `X Y Z Rx Ry Rz` 表头，单位自动换算（deg/rad、mm/m、s/ms），也能直接读另一个监测工具导出的全参数 CSV |
| **轨迹规划** | PCHIP 保形插值（不会插出过冲）+ 四元数 SLERP 旋转插值；四种拍照点分布：等次数 / 等距离 / 等时间 / 自定义百分比；旋转按 `mm/rad` 权重折算成等效弧长，原地转动也能均匀取点 |
| **三维预览** | matplotlib 画出 CSV 原始点、插值曲线、拍照点，实机执行前先看形状 |
| **分段策略** | 按拍照点和控制器 100 点/样条上限自动切段；密集关节段自动降级为逐点 MoveJ（现场踩过的坑，见 [技术说明](#为什么关节段会"自动降级")） |
| **DRL 仿真** | 一键导出 DART Studio 仿真程序，段边界、速度、拍照等待与实机一致 |
| **实机采集** | 自动低速接近首点 → 逐段运动 → 停稳 → 采图 → 记录位姿；支持灰度 / 深度 / 点云任意组合 |
| **安全互锁** | 两次确认（首点接近 + 启动前）、段间暂停、随时停止、曝光前后校验机械臂未移动、控制柜序列号白名单 |
| **位姿输出** | `robot_poses.csv`（TCP + 关节 + 法兰）+ 可选 `camera_poses.csv`（按外参换算到基座的相机位姿） |

---

## 环境要求

| 项 | 要求 | 说明 |
|---|---|---|
| 操作系统 | **Windows 10 / 11 x64** | Mech-Eye SDK 和 DRFL 都只提供 Windows 库 |
| Python | **3.10+，64 位** | 界面与规划 |
| 编译器 | **MSVC 2019/2022** + **CMake 3.20+** | 只有编译后端用；Visual Studio 装"使用 C++ 的桌面开发"即可 |
| Mech-Eye SDK | **2.6.0**（本项目验证版本） | 相机驱动，需自行安装，仓库不分发 |
| Doosan DRFL | 已随仓库提供 | `backend/vendor/doosan/`，BSD-3 |
| 硬件 | 斗山 M1013 + Mech-Eye 面阵相机 | 序列号白名单见 `backend/site_config.hpp` |

---

## 快速开始

### 第 1 步：Python 依赖

```bat
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

先验证一下规划算法能跑（不需要任何硬件）：

```bat
.venv\Scripts\python.exe tools\make_sample_csv.py
.venv\Scripts\python.exe tools\plan_preview.py --csv samples\teach_tcp.csv
```

看到「18 个拍照点、20 段」这样的输出，说明 Python 侧已经通了。

### 第 2 步：装 Mech-Eye SDK 并设环境变量

从梅卡曼德官网装 Mech-Eye SDK（本项目验证 2.6.0），然后：

```bat
set MECHEYE_DIR=C:\Program Files\Mech-Eye SDK-2.6.0
```

> 这个变量**编译和运行都要用到**。`set` 只对当前命令行窗口有效；
> 想永久生效用 `setx MECHEYE_DIR "C:\Program Files\Mech-Eye SDK-2.6.0"`，然后重开窗口。

确认目录结构是 `MECHEYE_DIR\API\{dll,include,lib}`。

### 第 3 步：编译 C++ 后端

```bat
cmake -S backend -B backend\build
cmake --build backend\build --config Release
```

产物：`backend\build\Release\collector_motion.exe`。
用 Ninja / NMake 这类单配置生成器时，产物在 `backend\build\collector_motion.exe`——
两种位置程序都会自动找。

### 第 4 步：写本机配置

```bat
copy settings.example.json settings.json
```

然后编辑 `settings.json`，至少改这三项：

| 字段 | 改成 |
|---|---|
| `default_camera_ip` | 你的相机 IP |
| `default_robot1_ip` | 你的控制柜 IP |
| `mecheye_dir` | 你的 SDK 路径（若第 2 步已设环境变量，这里可以留空） |

完整字段说明见 [配置说明](#配置说明)。

### 第 5 步：换机器人时改序列号

**只有换控制柜才需要做这一步。** 程序会校验控制柜序列号，防止连错设备。

打开 `backend/site_config.hpp`，把两条宏改成你现场控制柜的真实序列号：

```cpp
#define ROBOT1_SERIAL "YME7J7-M1013"
#define ROBOT2_SERIAL "YME7J6-M1013"
```

真实序列号从示教器「系统信息」看，或者跑一次 `collector_motion.exe monitor <IP>`，
报错信息里会带上读到的实际序列号。改完**重新编译**第 3 步。

### 第 6 步：自检并启动

```bat
python tools\check_env.py
启动采集.cmd
```

`check_env.py` 会逐项检查 Python 依赖、SDK 目录、DRFL 运行库、后端 exe、配置和
设备端口（相机 `3956`、控制柜 `12345`）。有 FAIL 就按提示修，别跳过。

---

## 界面与操作

左边是参数表单，右边两个页签：**轨迹与拍照点**（三维预览）、**相机灰度预览**。

### 推荐流程

```
① 填「示教 CSV」→ 点「离线规划」
   看右边的三维图：原始点、插值曲线、红色拍照点是否符合预期

② 点「生成 DRL」→ 把 .drl 丢进 DART Studio 跑一遍
   这一步不碰真机，能提前发现轨迹撞工装、速度不合理

③ 确认现场：使能、切自动、清空运动空间、核对 TCP
   点「连接机械臂」→ 看到实时位姿刷新 → 点「打开伺服」

④ 点「实机执行」→ 确认弹窗 → （若起点不一致）再确认一次「自动到首点」
   观察运动，随时可以「停止」

⑤ 结束看 report.json，确认 status = complete
```

### 参数

| 字段 | 取值 | 说明 |
|---|---|---|
| 示教 CSV | 路径 | 支持 `.csv` / `.xlsx`；扩展名写错也能识别（看文件头，不看后缀） |
| CSV 角度 / 长度 / Time 单位 | deg/rad、mm/m、s/ms | 与文件实际单位一致 |
| 规划模式 | 等次数 / 等距离 mm / 等时间 s / 自定义百分比 | 见下方说明 |
| 次数 / 间隔 / 百分比列表 | 数字或逗号分隔 | 跟随模式解释 |
| 旋转权重 mm/rad | 默认 30 | 原地转动折算成等效弧长，值越大旋转点越密 |
| 任务 | 自动采集 / 仅复现 | 仅复现 = 走轨迹不拍照 |
| 速度 | ≤30 | 关节 `°/s` 或 TCP `mm/s`；**首段另限 3°/s 或 10mm/s** |
| 到位等待 s | 默认 0.5 | 停稳后、曝光前的稳定时间 |
| 控制柜 IP | IPv4 | 也允许手输非预置地址 |
| 相机 IP | IPv4 | 默认 `192.168.137.52` |
| 关节轨迹执行 | 逐点 MoveJ / 连续样条 | 关节空间才有效；样条更快，逐点更稳 |
| 起点处理 | 自动低速到首点 / 仅从首点启动 | 后者在起点不一致时直接拒绝 |
| 示教时激活的 TCP | 名称 | 必须与控制器当前激活 TCP 完全一致，留空则不校验 |
| 外参应用 | 关闭 / 预设名 | 启用后额外生成 `camera_poses.csv` |

**四种规划模式**

| 模式 | 参数含义 | 何时用 |
|---|---|---|
| 等次数 | 总共拍几张 | 最常见。标定一般 15–30 张就够 |
| 等距离 mm | 间隔多少毫米一个点 | 工件尺寸差异大时，保证采样匀 |
| 等时间 s | 间隔多少秒一个点 | 示教速度均匀时等价于等距离 |
| 自定义百分比 | 位置百分比列表，如 `0,25,50,75,100` | 想在固定几个特征位姿采图 |

勾选项：**含端点**（拍照点含轨迹首尾）、**灰度 PNG**、**深度 TIFF**、**点云 PLY**。

---

## 配置说明

### settings.json

从 `settings.example.json` 复制。**这个文件不进版本库**（含本机 IP 与外参）。

| 字段 | 类型 | 说明 |
|---|---|---|
| `mecheye_dir` | string | SDK 根目录。留空则只认环境变量 `MECHEYE_DIR` |
| `collector_exe` | string | 后端 exe 路径。留空则在几个常见构建位置里自动找 |
| `extra_path` | string[] | 运行后端时额外加进 PATH 的目录（例如 DRFL 的 DLL 在别处） |
| `default_robot1_ip` | string | 界面控制柜 IP 默认值 |
| `default_robot2_ip` | string | 同上，第二台 |
| `default_camera_ip` | string | 相机 IP 默认值 |
| `robot_ip_choices` | string[] | 控制柜 IP 下拉候选 |
| `extrinsic_presets` | object | 眼在手上外参预设，见下 |

**外参预设**

```json
"extrinsic_presets": {
  "机械臂1 原安装": {
    "arm_role": "robot1",
    "translation_mm": [-75.5176, 134.432, 58.0317],
    "quaternion_xyzw": [-0.00600079, -0.00152942, 0.998970, 0.0449471],
    "calibrated_at": "20261208-172316-322427",
    "note": "相机光心相对法兰"
  }
}
```

- `arm_role`：`robot1` / `robot2` / `any`。后端会拿它到 `site_config.hpp` 里换成序列号再比对，
  **序列号只在 C++ 那一处维护**
- 预设只在「外参应用」选中时才写 `camera_poses.csv`；选「关闭」不影响其它任何功能

> **换相机、换支架、碰过相机之后必须重新标定。** 沿用旧外参会得到一组
> 自洽但错误的相机位姿——比不生成更难发现。

### backend/site_config.hpp

现场唯一的 C++ 改动点。只有两个宏：`ROBOT1_SERIAL`、`ROBOT2_SERIAL`。
改完要重新编译。夹爪电气极性在 `backend/hardware_config.hpp` 的 `gripper_level()`。

---

## 数据输出

每轮任务在 `采集与规划记录/` 下建一个独立目录，从不覆盖历史：

```
采集任务_20261209_213012_456789/
├── config.json              本轮参数快照
├── trajectory_raw.csv       示教文件转成的纯 CSV
├── trajectory_fitted.csv    插值后的路径
├── capture_points.csv       只含拍照点
├── segments.txt             发给控制器的分段
├── robot_poses.csv          每个拍照点的 TCP/关节/法兰位姿
├── camera_poses.csv         相机位姿（启用外参时）
├── camera_intrinsics.json   相机内参
├── report.json              状态 + 实际保存数 + 退出码
├── session.log              后端全量输出
├── images/000001.png        灰度
├── depth/000001.tiff        深度 float32 (mm)
└── pointcloud/000001.ply    点云
```

字段逐个说明见 **[docs/OUTPUT_FORMAT.md](docs/OUTPUT_FORMAT.md)**。
拿去做标定前务必核对 `report.json` 的 `status` 和 `saved_samples`。

---

## 项目结构

```
├── collector.pyw            Tk 界面：表单、预览、日志、任务编排
├── planner.py               轨迹解析 / 插值 / 拍照点规划 / 分段 / DRL 生成
├── settings.py              配置加载（环境变量 > settings.json > 默认值）
├── requirements.txt
├── settings.example.json    配置模板
├── 启动采集.cmd             双击启动
├── samples/                 示例示教 CSV（合成数据）
├── tools/
│   ├── check_env.py         环境自检
│   ├── plan_preview.py      无界面规划预览（不碰设备）
│   └── make_sample_csv.py   生成示例示教数据
├── docs/
│   ├── PROTOCOL.md          界面与后端的文件式协议
│   ├── OUTPUT_FORMAT.md     采集输出的字段字典
│   └── TROUBLESHOOTING.md   故障排查
└── backend/
    ├── collector.cpp        预览 / 监控 / 采集执行
    ├── robot_device.cpp     DRFL 封装：会话、控制权、运动、遥测
    ├── robot_device.hpp
    ├── hardware_config.hpp  夹爪电气极性
    ├── hold_to_run.hpp      控制权交接
    ├── site_config.hpp      ★ 换机器人只改这里
    ├── CMakeLists.txt
    └── vendor/doosan/       DRFL 头文件 + 导入库 + 运行时 DLL（BSD-3）
```

**为什么后端是 C++ 而不是纯 Python？** DRFL 的运动接口要传二维数组缓冲区、
要处理控制权交接和 100 点样条上限，C++ 里能精确控制时序和生命周期（还有现成的
封装可以直接复用）。Python 只负责"人看得懂的部分"：表单、预览、日志、文件编排。

---

## 技术说明

### 插值为什么用 PCHIP 而不是三次样条

三次样条在示教点稀疏的地方会过冲，插出来的轨迹可能比示教点更"野"。
PCHIP 保单调、不越界，宁可曲率不连续也不凭空造出过冲——采集轨迹要的是"跟示教一致"，
不是"看起来平滑"。旋转用四元数 SLERP，避免欧拉角在 ±180° 附近翻滚。

### 为什么关节段会"自动降级"

控制器收样条指令时，如果相邻点太密（相邻差 < 0.01°）或点数顶到 100，
会出现**接受指令但不启动**的现象。现场遇到过，表现为"发完指令一直待机"。
所以 `segments()` 会检测这种段，自动改写成逐点 MoveJ；后端再加一道保险：
指令发出 5 秒内没启动就 `MoveStop` 并中止，**绝不重发**——重发会和迟到的启动叠加成双倍位移。

### 为什么用文件当信号

界面和后端是不同的进程，用文件传信号的好处是崩溃后可复盘（目录里留着中间状态），
而且不用维护 socket 生命周期。代价是轮询延迟约 120–300ms，对采集任务完全够。
协议细节见 **[docs/PROTOCOL.md](docs/PROTOCOL.md)**。

### 位姿是怎么保证和图像对齐的

1. 停稳后等待 `到位等待 s`
2. 读关节角 → 校验是否到位（阈值 0.5°）
3. 记录曝光前的 TCP 和法兰位姿 + 时间戳
4. 采图（重试时先校验机械臂没动过，阈值 0.05°）
5. 曝光返回后再校验一次没动，记录结束时间戳

所以 `robot_poses.csv` 里同一行的 TCP 和关节角是"夹着一次曝光"的两次读数，
不是同一瞬间——但两者之间机械臂被约束在 0.05° 以内。

---

## 已知限制

- 只支持 **6 轴**、M1013 系列（序列号白名单机制，换型号要改代码）
- 单一 TCP，不支持一路采集里换工具坐标系
- 相机参数组用相机当前值，程序不主动调曝光
- 同一时刻只允许一个相机会话，预览和采集不能并行
- `backend/robot_device.cpp` 是作者另一个双臂工程里的公共封装，
  里面包含抓取、点动等本工具用不到的接口；链接进来但不调用

---

## 安全须知

**这个程序会驱动真实机械臂运动，速度最高 30°/s 或 30mm/s。**

- 首次运行**必须**先走「离线规划 → DRL 仿真」，确认轨迹没穿工装、没出工作空间
- 执行前核对：正确 TCP、正确起点、线缆不会被拉、整个运动空间无人
- 「自动低速到首点」会让机械臂**自己走过去**，确认弹窗上有当前位置和首点坐标，看清再点是
- 段间暂停只在**段边界**生效，不会停在运动中间；要立即停用「停止」
- 急停按钮的位置比屏幕重要。操作员的手不要离开急停
- 在安全围栏外操作；首次用新轨迹，把速度从 5°/s 起试
- 采集期间相机、控制柜、本机在同一网段，网络抖动会导致"数据中断重连"

代码里做了这些保护：控制柜序列号白名单、启动前状态检查（必须 STANDBY）、
TCP 名称校验、曝光期间位移检测、5 秒未启动即中止、绝不重发运动指令。
但**保护不能替代现场确认**。

---

## 许可

- 本项目源码：MIT，见 [LICENSE](LICENSE)
- Doosan DRFL：BSD 3-Clause，随仓库提供，见 `backend/vendor/doosan/LICENSE-DRFL.txt`
- Mech-Eye SDK：梅卡曼德专有许可，**本仓库不分发**，需自行安装
- Python 依赖：BSD / MIT / PSF 等，见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)
