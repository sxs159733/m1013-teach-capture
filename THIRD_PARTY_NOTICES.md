# 第三方组件声明

本仓库自有源码采用 MIT 许可（见 LICENSE）。运行时还依赖以下第三方组件，
本文档说明来源、许可与再分发边界。

---

## 1. Doosan DRFL / CDRFL

| 项 | 内容 |
|---|---|
| 组件 | `DRFLWin64.dll`、`DRFLWin64.lib`、`DRFL.h`、`DRFLEx.h`、`DRFS.h`、`DRFC.h` |
| 权利人 | Doosan Robotics Inc. |
| 许可 | **BSD 3-Clause**，Copyright (c) 2019, Doosan Robotics Inc. |
| 来源 | 斗山官方 DRFL for Windows 开发包 |
| 本仓库状态 | **已收录**，位于 `backend/vendor/doosan/`，许可证见同目录 `LICENSE-DRFL.txt` |

BSD 3-Clause 允许以源码或二进制形式再分发，条件是在文档中保留版权声明、条款与免责声明。
本仓库按要求保留了 `LICENSE-DRFL.txt`。若你再次分发本项目，请一并保留该文件。

**依赖关系**：`DRFLWin64.dll` 运行时需要 `PocoFoundation64.dll`、`PocoNet64.dll`。
这两个文件同属 `backend/vendor/doosan/`，采用 Boost Software License 1.0（宽松，允许再分发）。

此外，DRFL 在部分版本上还需要 Microsoft Visual C++ 2010 运行库
（`msvcp100.dll`、`msvcr100.dll`）。这属于 Microsoft 可再分发组件，
本仓库**不分发**，缺失时请安装 [VC++ 2010 可再发行组件包](https://www.microsoft.com/download/details.aspx?id=26999)。

---

## 2. Mech-Eye SDK（梅卡曼德）

| 项 | 内容 |
|---|---|
| 组件 | `MechEyeApi.dll`、`MechEyeApi.lib`、`area_scan_3d_camera/*` 头文件 |
| 权利人 | 梅卡曼德（Mech-Mind Robotics） |
| 许可 | 专有商业许可，随 SDK 安装包提供 |
| 本仓库状态 | **不分发**。`collector.cpp` 只 `#include` 其头文件并在 CMake 中链接，需本机安装 SDK |

你需要自行安装 Mech-Eye SDK（本项目在 2.6.0 上验证），
并把环境变量 `MECHEYE_DIR` 指向 SDK 根目录。CMake 会读取 `$MECHEYE_DIR/API`。

SDK 的示例代码在其官方发布渠道公开，本项目后端在这些示例的基础上做了改动；
但 **SDK 本体（DLL / 头文件 / 库）不是自由软件**，不要把它复制进本仓库再分发。

---

## 3. Python 依赖

均通过 `pip install -r requirements.txt` 从 PyPI 安装，不在仓库内分发。

| 包 | 许可 | 用途 |
|---|---|---|
| [numpy](https://pypi.org/project/numpy/) | BSD-3-Clause | 数值数组 |
| [scipy](https://pypi.org/project/scipy/) | BSD-3-Clause | PCHIP 插值、四元数球面插值 |
| [Pillow](https://pypi.org/project/pillow/) | MIT-CMU | PGM/PNG/TIFF 读写 |
| [matplotlib](https://pypi.org/project/matplotlib/) | PSF-based（BSD 兼容） | 三维轨迹预览图 |
| [openpyxl](https://pypi.org/project/openpyxl/) | MIT | 读取 Excel 示教表 |

界面使用 Python 标准库 `tkinter`（Tcl/Tk，BSD 风格许可），不涉及额外分发。

---

## 4. 商标

"Doosan"、"M1013" 属斗山机器人（Doosan Robotics Inc.）；
"Mech-Eye" 属梅卡曼德（Mech-Mind Robotics）。

本项目是第三方工具，与上述公司**无隶属或背书关系**，
名称仅用于说明兼容的硬件型号。
