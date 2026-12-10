"""站点设置。

所有与本机路径、现场设备有关的参数集中在这里，源码中不含任何绝对路径。

来源优先级（后者覆盖前者）：
    内置默认值  <  settings.json  <  环境变量

可用的环境变量：
    MECHEYE_DIR      Mech-Eye SDK 根目录，需包含 API/dll、API/include、API/lib
    COLLECTOR_EXE    后端可执行文件 collector_motion.exe 的完整路径

settings.json 的字段说明见 settings.example.json。
"""

from __future__ import annotations

import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SETTINGS_PATH = ROOT / "settings.json"
EXAMPLE_PATH = ROOT / "settings.example.json"

DEFAULTS = {
    # Mech-Eye SDK 根目录。留空则只认环境变量 MECHEYE_DIR。
    "mecheye_dir": "",
    # 后端 exe，相对路径以仓库根目录为基准。留空则在几个常见构建位置里找。
    "collector_exe": "",
    # 运行后端时追加到 PATH 的额外目录（例如 DRFL 的 Poco DLL 所在处）
    "extra_path": [],
    # 界面默认值
    "default_robot1_ip": "192.168.137.101",
    "default_robot2_ip": "192.168.137.102",
    "default_camera_ip": "192.168.137.52",
    "robot_ip_choices": ["192.168.137.101", "192.168.137.102"],
    # 眼在手上外参预设：名称 → 平移(mm) + 四元数(xyzw) + 绑定的机械臂角色
    "extrinsic_presets": {
        "机械臂1 原安装": {
            "arm_role": "robot1",
            "translation_mm": [-75.5176, 134.432, 58.0317],
            "quaternion_xyzw": [-0.00600079, -0.00152942, 0.998970, 0.0449471],
            "calibrated_at": "20261208-172316-322427",
            "note": "相机光心相对法兰的位姿，由手眼标定得出；换相机或换安装后必须重新标定",
        }
    },
}

# 找不到 collector_exe 时依次尝试的位置
EXE_CANDIDATES = [
    "backend/build/Release/collector_motion.exe",
    "backend/build/collector_motion.exe",
    "backend/collector_motion.exe",
    "collector_motion.exe",
]


class SettingsError(RuntimeError):
    """配置缺项。消息本身就是要给操作员看的修复提示。"""


class Settings:
    def __init__(self, data: dict, error: str = ""):
        self.data = data
        # 读配置时出的问题。界面启动后会弹一次提示，不阻塞使用。
        self.error = error

    def __getitem__(self, key: str):
        return self.data.get(key, DEFAULTS.get(key))

    # -- 路径 ------------------------------------------------------------
    def _resolve(self, value: str) -> Path:
        path = Path(value).expanduser()
        return path if path.is_absolute() else (ROOT / path)

    def mecheye_dir(self) -> Path:
        raw = os.environ.get("MECHEYE_DIR") or self.data.get("mecheye_dir") or ""
        if not raw:
            raise SettingsError(
                "未配置 Mech-Eye SDK 路径。\n\n"
                "任选一种方式：\n"
                "  1) 设置环境变量后重启命令行：\n"
                "       set MECHEYE_DIR=C:\\Program Files\\Mech-Eye SDK-2.6.0\n"
                "  2) 在 settings.json 里填 \"mecheye_dir\": \"C:/Program Files/Mech-Eye SDK-2.6.0\"\n\n"
                "该目录下应能看到 API\\dll、API\\include、API\\lib 三个子目录。"
            )
        path = self._resolve(raw)
        if not path.is_dir():
            raise SettingsError(
                f"Mech-Eye SDK 目录不存在：{path}\n"
                "请确认安装路径，或修正环境变量 MECHEYE_DIR / settings.json 的 mecheye_dir。"
            )
        return path

    def dll_dir(self) -> Path:
        return self.mecheye_dir() / "API" / "dll"

    def collector_exe(self) -> Path:
        raw = os.environ.get("COLLECTOR_EXE") or self.data.get("collector_exe") or ""
        if raw:
            path = self._resolve(raw)
            if not path.is_file():
                raise SettingsError(
                    f"指定的后端程序不存在：{path}\n"
                    "请重新编译后端，或修正 settings.json 的 collector_exe。\n"
                    "编译步骤见 README「第 3 步：编译 C++ 后端」。"
                )
            return path
        for rel in EXE_CANDIDATES:
            path = ROOT / rel
            if path.is_file():
                return path
        raise SettingsError(
            "找不到后端程序 collector_motion.exe。\n\n"
            "这个程序需要本地编译（约 1 分钟），步骤见 README「第 3 步」：\n"
            "   set MECHEYE_DIR=C:\\Program Files\\Mech-Eye SDK-2.6.0\n"
            "   cmake -S backend -B backend\\build\n"
            "   cmake --build backend\\build --config Release\n\n"
            f"已查找过：{', '.join(EXE_CANDIDATES)}\n"
            "也可以在 settings.json 的 collector_exe 里直接写完整路径。"
        )

    # -- 界面默认值 ------------------------------------------------------
    def robot_ip_choices(self) -> list[str]:
        choices = list(self.data.get("robot_ip_choices") or DEFAULTS["robot_ip_choices"])
        for key in ("default_robot1_ip", "default_robot2_ip"):
            value = self.data.get(key)
            if value and value not in choices:
                choices.append(value)
        return choices

    def extrinsic_presets(self) -> dict:
        presets = self.data.get("extrinsic_presets")
        return presets if isinstance(presets, dict) else {}


def load(path: Path | None = None) -> Settings:
    """读 settings.json，缺失时用内置默认值。

    JSON 损坏不抛异常（pythonw 下没有控制台，抛了也看不见），
    改为把错误记在 Settings.error 上，由界面启动时提示。
    """
    data = dict(DEFAULTS)
    target = path or SETTINGS_PATH
    if target.is_file():
        try:
            loaded = json.loads(target.read_text(encoding="utf-8"))
        except json.JSONDecodeError as exc:
            return Settings(data, f"{target.name} 不是合法 JSON：{exc}\n已使用内置默认值。")
        if not isinstance(loaded, dict):
            return Settings(data, f"{target.name} 顶层必须是对象，已使用内置默认值。")
        data.update(loaded)
    return Settings(data)


_cached: Settings | None = None


def get(path: Path | None = None) -> Settings:
    """进程内只读一次。"""
    global _cached
    if _cached is None:
        _cached = load(path)
    return _cached
