#!/usr/bin/env python3
"""环境自检 / Environment self-check.

逐项检查这套采集工作站能不能跑起来：Python 依赖、Mech-Eye SDK、Doosan DRFL 运行库、
后端 exe、配置文件和网络端口。每一项失败都给可直接照做的修复命令。

用法:
    python tools/check_env.py                # 全部检查
    python tools/check_env.py --offline      # 跳过网络探测
    python tools/check_env.py --json

退出码: 0 无阻塞问题 / 1 存在 FAIL。
"""

from __future__ import annotations

import argparse
import json
import platform
import socket
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

RESULTS: list[tuple[str, str, str]] = []
ROBOT_PORT = 12345      # Doosan DRFL
CAMERA_PORT = 3956      # GigE Vision GVCP


def record(level: str, title: str, detail: str = "") -> None:
    RESULTS.append((level, title, detail))
    tag = {"OK": "[ OK ]", "WARN": "[WARN]", "FAIL": "[FAIL]", "INFO": "[INFO]"}[level]
    print(f"{tag} {title}")
    for line in detail.splitlines():
        if line.strip():
            print(f"       {line}")


def section(name: str) -> None:
    print(f"\n--- {name} " + "-" * max(0, 56 - len(name)))


# ------------------------------------------------------------------ Python
def check_python() -> None:
    section("Python 运行时")
    if sys.version_info[:2] < (3, 10):
        record("FAIL", f"Python {platform.python_version()} 过低",
               "需要 3.10+：https://www.python.org/downloads/windows/")
    else:
        record("OK", f"Python {platform.python_version()}", f"解释器: {sys.executable}")

    if sys.platform != "win32":
        record("FAIL", f"当前平台 {sys.platform}，不是 Windows",
               "Mech-Eye SDK 与 DRFL 都是 Windows 库，本项目只能在 Windows x64 上运行。")
    elif sys.maxsize <= 2**32:
        record("FAIL", "当前是 32 位 Python", "必须是 64 位，否则加载不了 x64 的设备库。")
    else:
        record("OK", f"平台 {platform.system()} {platform.release()} · {platform.machine()} (64 位)")

    try:
        import tkinter

        record("OK", f"tkinter 可用 (Tk {tkinter.TkVersion})")
    except Exception as exc:
        record("FAIL", "tkinter 不可用",
               f"{exc}\n界面基于 Tk，必须重装 Python 并勾选 tcl/tk 组件。")


def check_deps() -> None:
    section("Python 依赖")
    required = [("numpy", "数值计算"), ("scipy", "PCHIP 插值 / 四元数"),
                ("PIL", "PNG/TIFF 图像"), ("matplotlib", "三维轨迹预览"), ("openpyxl", "读 Excel 示教表")]
    for module, why in required:
        try:
            mod = __import__(module)
            version = getattr(mod, "__version__", "?")
            record("OK", f"{module} {version}", why)
        except Exception as exc:
            record("FAIL", f"{module} 缺失（{why}）", f"{exc}\n修复: pip install -r requirements.txt")


# ------------------------------------------------------------------ SDK
def check_sdk() -> Path | None:
    section("Mech-Eye SDK")
    try:
        import settings

        sdk_root = settings.get().mecheye_dir()
    except Exception as exc:
        record("FAIL", "无法确定 Mech-Eye SDK 目录", str(exc))
        return None

    record("OK", f"SDK 目录: {sdk_root}")
    ok = True
    for rel, desc in [("API/dll", "运行库 DLL"), ("API/include", "头文件"), ("API/lib", "导入库")]:
        path = sdk_root / rel
        if path.is_dir():
            record("OK", f"API/{rel.split('/')[1]} 存在", desc)
        else:
            record("FAIL", f"缺少 {rel}（{desc}）", f"确认 {sdk_root} 是 SDK 根目录，而不是它的子目录。")
            ok = False

    if ok:
        dll = sdk_root / "API/dll/MechEyeApi.dll"
        lib = sdk_root / "API/lib/MechEyeApi.lib"
        for path, what in [(dll, "运行时 DLL"), (lib, "链接用导入库")]:
            if path.is_file():
                record("OK", f"{path.name} 存在", f"{what}, {path.stat().st_size / 1024:,.0f} KB")
            else:
                record("FAIL", f"缺少 {path.name}", f"{what}。SDK 2.6.0 安装不完整，建议重装。")
    return sdk_root if ok else None


def check_drfl() -> bool:
    section("Doosan DRFL 运行库")
    vendor = ROOT / "backend/vendor/doosan"
    if not vendor.is_dir():
        record("FAIL", "缺少 backend/vendor/doosan 目录", "仓库不完整，请重新 clone。")
        return False
    ok = True
    for name, why in [("DRFLWin64.dll", "运行时主库"), ("DRFLWin64.lib", "编译时链接"),
                      ("PocoFoundation64.dll", "DRFL 依赖"), ("PocoNet64.dll", "DRFL 依赖")]:
        path = vendor / name
        if path.is_file() and path.stat().st_size > 0:
            record("OK", f"{name}  {path.stat().st_size / 1024:,.0f} KB", why)
        else:
            record("FAIL", f"缺少 {name}（{why}）", "仓库不完整，请重新 clone。")
            ok = False
    if (vendor / "LICENSE-DRFL.txt").is_file():
        record("OK", "LICENSE-DRFL.txt 存在", "BSD-3，再分发需保留")
    else:
        record("WARN", "缺少 DRFL 许可证文件", "再分发前请补齐 backend/vendor/doosan/LICENSE-DRFL.txt")
    return ok


def check_backend() -> Path | None:
    section("C++ 后端 collector_motion.exe")
    try:
        import settings

        exe = settings.get().collector_exe()
    except Exception as exc:
        record("FAIL", "后端程序不可用", str(exc))
        return None
    record("OK", f"找到后端: {exe}", f"{exe.stat().st_size / 1024:,.0f} KB")
    return exe


def check_settings() -> dict:
    section("settings.json")
    path = ROOT / "settings.json"
    if not path.is_file():
        record("WARN", "settings.json 不存在",
               "将使用内置默认值。需要固定本机默认 IP / 外参时：\n"
               "  copy settings.example.json settings.json")
        try:
            import settings

            s = settings.get(ROOT / "settings.json")
            return {"camera_ip": s["default_camera_ip"], "robot1_ip": s["default_robot1_ip"],
                    "robot2_ip": s["default_robot2_ip"]}
        except Exception:
            return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        record("FAIL", f"settings.json 不是合法 JSON：{exc}", "修好或删掉它，程序会用内置默认值。")
        return {}
    record("OK", "settings.json 合法")
    presets = data.get("extrinsic_presets") or {}
    if presets:
        for name, preset in presets.items():
            role = preset.get("arm_role", "any")
            size = len(preset.get("translation_mm") or [])
            record("INFO", f"外参预设「{name}」→ {role}",
                   f"平移 {size} 维，四元数 {'有' if preset.get('quaternion_xyzw') else '缺'}")
            if size != 3 or not preset.get("quaternion_xyzw"):
                record("WARN", f"预设「{name}」字段不完整",
                       "需要 translation_mm(3 个数) 和 quaternion_xyzw(4 个数)，否则不会生成 camera_poses.csv。")
    return {
        "camera_ip": data.get("default_camera_ip"),
        "robot1_ip": data.get("default_robot1_ip"),
        "robot2_ip": data.get("default_robot2_ip"),
    }


# ------------------------------------------------------------------ network
def probe(ip: str, port: int, timeout: float = 2.0) -> tuple[bool, str]:
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True, "可连接"
    except socket.timeout:
        return False, f"{timeout:.0f}s 无响应"
    except ConnectionRefusedError:
        return False, "端口拒绝（IP 通，服务未起）"
    except OSError as exc:
        return False, str(exc)


def check_network(cfg: dict) -> None:
    section("设备连通性")
    targets = []
    if cfg.get("camera_ip"):
        targets.append(("相机", cfg["camera_ip"], CAMERA_PORT, "GigE Vision"))
    for key, label in (("robot1_ip", "控制柜 1"), ("robot2_ip", "控制柜 2")):
        if cfg.get(key):
            targets.append((label, cfg[key], ROBOT_PORT, "DRFL"))

    if not targets:
        record("WARN", "没有可探测的目标", "在 settings.json 里填写 camera_ip / robot1_ip。")
        return

    for label, ip, port, why in targets:
        ok, msg = probe(ip, port)
        if ok:
            record("OK", f"{label} {ip}:{port} 可连接", why)
        else:
            record("FAIL", f"{label} {ip}:{port} 连不上 — {msg}",
                   f"{why} 端口。排查：\n"
                   f"  1) ping {ip}\n"
                   "  2) 本机网卡与设备同网段（如 192.168.137.x / 255.255.255.0）\n"
                   "  3) 关闭该网卡的 Windows 防火墙，或放行对应端口\n"
                   "  4) 相机可用 Mech-Eye Viewer 先确认能连上")


# ------------------------------------------------------------------ main
def main() -> int:
    parser = argparse.ArgumentParser(description="示教轨迹采集工作站环境自检")
    parser.add_argument("--offline", action="store_true", help="跳过设备连通性探测")
    parser.add_argument("--json", action="store_true", help="以 JSON 输出")
    args = parser.parse_args()

    if not args.json:
        print("=" * 62)
        print(" DB358999 示教轨迹视觉采集 · 环境自检")
        print(f" 项目根目录: {ROOT}")
        print("=" * 62)

    check_python()
    check_deps()
    check_sdk()
    check_drfl()
    check_backend()
    cfg = check_settings()
    if args.offline:
        section("设备连通性")
        record("INFO", "已跳过（--offline）")
    else:
        check_network(cfg)

    fails = [r for r in RESULTS if r[0] == "FAIL"]
    warns = [r for r in RESULTS if r[0] == "WARN"]
    oks = [r for r in RESULTS if r[0] == "OK"]

    if args.json:
        print(json.dumps({"ok": len(oks), "warn": len(warns), "fail": len(fails),
                          "items": [{"level": l, "title": t, "detail": d} for l, t, d in RESULTS]},
                         ensure_ascii=False, indent=2))
        return 1 if fails else 0

    print("\n" + "=" * 62)
    print(f" 结果: {len(oks)} 通过 / {len(warns)} 警告 / {len(fails)} 失败")
    if fails:
        print(" 有 FAIL 项。按提示逐条处理后重新运行本脚本。")
    elif warns:
        print(" 无阻塞问题，可以启动界面：启动采集.cmd")
    else:
        print(" 全部通过，可以启动界面：启动采集.cmd")
    print("=" * 62)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
