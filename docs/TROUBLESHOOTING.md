# 故障排查

先跑一遍自检，多数问题它会直接指出来：

```bat
python tools\check_env.py
```

---

## 1. 启动阶段

### 1.1 双击 `启动采集.cmd` 窗口一闪就没了

```bat
cd /d 仓库目录
python --version
python collector.pyw
```

`python` 不是内部命令 → 重装 Python 并勾选 `Add python.exe to PATH`。
报 `ModuleNotFoundError` → `pip install -r requirements.txt`。

### 1.2 弹出「未配置 Mech-Eye SDK 路径」

界面能开，但点预览/执行时提示这个。**别在界面上找设置项，它不在那里**：

```bat
set MECHEYE_DIR=C:\Program Files\Mech-Eye SDK-2.6.0
```

或者写进 `settings.json`：`"mecheye_dir": "C:/Program Files/Mech-Eye SDK-2.6.0"`。
注意目录下应该能看到 `API\dll`、`API\include`、`API\lib` 三个子目录。

### 1.3 弹出「找不到后端程序 collector_motion.exe」

这个 exe 需要本地编译，仓库里不带二进制：

```bat
set MECHEYE_DIR=C:\Program Files\Mech-Eye SDK-2.6.0
cmake -S backend -B backend\build
cmake --build backend\build --config Release
```

产物在 `backend\build\Release\collector_motion.exe`。
如果你放在了别处，改 `settings.json` 的 `collector_exe` 指向它。

### 1.4 「配置提示：settings.json 不是合法 JSON」

用编辑器打开修一下。逗号、中文引号、BOM 都是常见原因。
实在不想修就直接删掉，程序会退回内置默认值。

---

## 2. 编译阶段

### 2.1 CMake 报 `找不到 Mech-Eye SDK`

CMake 读的是**环境变量**，而不是 `settings.json`。设完要让 CMake 重新配置：

```bat
set MECHEYE_DIR=C:\Program Files\Mech-Eye SDK-2.6.0
cmake -S backend -B backend\build
```

用 IDE 的话，在 CMake 设置里加一条缓存变量 `MECHEYE_DIR`。

### 2.2 编译通过但链接报 `LNK2019`

大概率是 `MechEyeApi.lib` 位数不对（32 位库配 64 位工程），或者 SDK 版本与
`collector.cpp` 调用的接口不匹配。本项目在 **SDK 2.6.0** 上验证过。

### 2.3 C4819 / 中文注释乱码

源码是 UTF-8。`CMakeLists.txt` 已经加了 `/utf-8`，如果你是手工建工程，
务必自己加上这个编译选项，否则中文字符串会变成乱码。

### 2.4 运行时提示缺 `PocoFoundation64.dll`

运行 `collector_motion.exe` 时找不到 DRFL 的依赖。仓库里已经带了
`backend/vendor/doosan/PocoFoundation64.dll` 和 `PocoNet64.dll`，
把它们和 exe 放同一目录，或者把该目录加进 PATH。

若报缺 `msvcp100.dll` / `msvcr100.dll`，装
[VC++ 2010 可再发行组件包](https://www.microsoft.com/download/details.aspx?id=26999)。

---

## 3. 相机

### 3.1 预览一直黑屏 / 一直"正在预览"

1. 确认相机没被 Mech-Eye Viewer 或其他程序占着（**同一时刻只能有一个会话**）
2. `python tools\check_env.py` 看 `3956` 端口通不通
3. 相机 IP 默认 `192.168.137.52`，本机网卡要在同一网段
4. 界面点「停止预览」，等状态变成「预览已停止」再试下一次——
   切任务时程序会自动等相机释放

### 3.2 采到的灰度图全黑或过曝

`collector.cpp` 用的是相机**当前参数组**，程序不主动调曝光。
先在 Mech-Eye Viewer 里调好曝光/增益并存到相机，再跑采集。

---

## 4. 机械臂

### 4.1 「该控制柜不是已配置的现场 M1013」

序列号不在白名单。控制柜真实序列号在报错信息里，或者：

```bat
cd backend\build\Release
collector_motion.exe monitor 192.168.137.101
```

拿到序列号后改 `backend/site_config.hpp` 的 `ROBOT1_SERIAL` / `ROBOT2_SERIAL`，
**重新编译**。这是唯一需要改的 C++ 文件。

### 4.2 「请先在示教器使能并停稳」

后端只接受 `STATE_STANDBY` 状态启动。到示教器上：使能开关 → 切自动模式 → 确认无报警。

### 4.3 「已有控制器程序占用」

示教器上还有 DRL 程序在 PLAY 或 HOLD。停掉再执行。

### 4.4 「现场激活 TCP 名称与填写值不符」

界面里「示教时激活的 TCP 名称」要和控制器当前激活的 TCP **完全一致**（含空格）。
不确定就留空——留空表示不校验，但那样坐标系错了程序也不会提醒你。

### 4.5 「第 N 段已发送，控制器持续待机且未到目标」

现场踩过的坑：关节样条点太密时控制器接收指令但不启动。
程序会 `MoveStop` 并中止，**不会自动重发**（重发会和迟到的启动叠加）。
处理：减少采样密度，或把「关节轨迹执行」改成**逐点 MoveJ**。

### 4.6 「逆解失败」/「关节轨迹跳变」

任务空间（`X`）模式需要控制器自己求逆解，示教点和当前构型跨了奇异位形就会失败。
把「关节轨迹执行」换成逐点 MoveJ，或者示教时让轨迹远离奇异位形。

### 4.7 停在「确认自动到首点」对话框

后端写 `APPROACH` 行后**不会自己动**，必须你点「是」。
如果点了没反应，看 `session.log` 里有没有 `确认期间机械臂已移动` ——
那种情况下后端会拒绝，需要重新执行，别硬来。

---

## 5. 规划与数据

### 5.1 拍照点数量和预期不符

| 模式 | 数量规则 |
|---|---|
| 等次数 | 就是填的数（勾「含端点」时首尾都在轨迹上） |
| 等距离 mm | 总弧长 / 间隔，向上取整，可能与填的数差 1–2 |
| 等时间 s | 总时长 / 间隔 |
| 自定义百分比 | 列表里有几个就是几个 |

想先确认数量又不接设备：

```bat
python tools\plan_preview.py --csv samples\teach_tcp.csv --mode 等次数 --value 18
```

### 5.2 「路径长度为零，请使用时间或自定义模式」

示教 CSV 里全是同一点（或旋转权重填 0 且位置没变）。检查数据或换模式。

### 5.3 「Time 必须严格递增」

示教文件的时间列有重复或倒序。Excel 另存时常见——重排一下。

### 5.4 「至少两行 J1…J6 或 X Y Z Rx Ry Rz」

表头没被识别。支持的表头形式：`J1`、`J1(deg)`、`j1_deg`、`X`、`X(mm)` 等，
也支持直接喂 `M1013` 监测台导出的监控 CSV（按完整表头自动识别）。

### 5.5 `report.json` 里 `saved_samples` 少于计划

中途点了停止，或者某段被跳过。看 `session.log` 找原因；
数据本身不会丢——已落盘的都是完整的。

### 5.6 `camera_poses.csv` 没生成

只有 `外参应用` 不是「关闭」、且 `settings.json` 里对应预设的
`translation_mm`（3 个数）和 `quaternion_xyzw`（4 个数）都齐全时才写。
`check_env.py` 会检查这一段。

---

## 6. 还是不行

收集这三样再提问，基本能一次定位：

1. `python tools\check_env.py` 的完整输出
2. 出问题那一轮 `采集与规划记录\采集任务_xxx\session.log` 的尾部
3. `report.json` 和 `config.json`（脱敏后）

安全提醒：贴日志前把真实 IP 和序列号替换掉。
