#!/usr/bin/env python3
"""无界面规划预览 / Headless planning preview.

不启动 Tk 界面、不连相机和机械臂，只把示教 CSV 走一遍
"解析 → 插值 → 规划拍照点 → 分段 → 导出 DRL" 的完整链路，
用来在接设备之前确认轨迹和拍照点数量是否符合预期。

用法:
    python tools/plan_preview.py --csv samples/teach_tcp.csv
    python tools/plan_preview.py --csv samples/teach_tcp.csv --mode 等距离 mm --value 10
    python tools/plan_preview.py --csv samples/teach_tcp.csv --drl out.drl
    python tools/plan_preview.py --csv samples/teach_joint.csv --mode 等次数 --value 12 --json

退出码: 0 成功；1 解析或规划失败。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from planner import drl, load, plan, segments  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="示教轨迹规划预览（无需设备）")
    parser.add_argument("--csv", required=True, help="示教轨迹 CSV / Excel 路径")
    parser.add_argument("--angle", default="deg", choices=["deg", "rad"], help="CSV 角度单位")
    parser.add_argument("--length", default="mm", choices=["mm", "m"], help="CSV 长度单位")
    parser.add_argument("--time-unit", default="s", choices=["s", "ms"], help="Time 列单位")
    parser.add_argument(
        "--mode", default="等次数",
        choices=["等次数", "等距离 mm", "等时间 s", "自定义百分比"],
        help="拍照点分布方式，默认 等次数",
    )
    parser.add_argument("--value", default="18", help="次数 / 间隔 / 百分比列表")
    parser.add_argument("--weight", type=float, default=30.0, help="旋转权重 mm/rad")
    parser.add_argument("--endpoints", action="store_true", help="拍照点包含轨迹两端")
    parser.add_argument("--speed", type=float, default=5.0, help="DRL 速度（关节 °/s 或 TCP mm/s）")
    parser.add_argument("--settle", type=float, default=0.5, help="拍照前等待（秒）")
    parser.add_argument("--pointwise", action="store_true", help="关节轨迹按逐点 MoveJ 逼近")
    parser.add_argument("--drl", default=None, help="把生成的 DRL 写到此路径")
    parser.add_argument("--json", action="store_true", help="以 JSON 输出摘要")
    args = parser.parse_args()

    try:
        data = load(args.csv, args.angle, args.length, args.time_unit)
        nodes, path, marks, xyz = plan(data, args.mode, args.value, args.endpoints, args.weight)
    except Exception as exc:
        print(f"[FAIL] {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1

    joint = data[1] is not None
    space = "关节空间 (J1–J6)" if joint else "任务空间 (XYZ + ZYZ)"
    summary = {
        "csv": str(Path(args.csv).resolve()),
        "space": space,
        "teach_rows": int(len(data[0])),
        "duration_s": round(float(data[0][-1]), 4),
        "path_nodes": int(len(path)),
        "capture_points": int(marks.sum()),
        "mode": args.mode,
        "value": args.value,
        "has_time_column": bool(data[4]),
    }

    segs = list(segments(path, marks, args.pointwise, joint))
    summary["segments"] = len(segs)
    summary["segment_point_counts"] = [int(len(seg)) for seg, _ in segs]
    summary["largest_segment"] = max(summary["segment_point_counts"])

    text = drl(path, marks, joint, args.speed, args.settle, args.pointwise)
    summary["drl_lines"] = len(text.splitlines())
    summary["drl_motion_calls"] = sum(
        1 for line in text.splitlines() if line.startswith(("movej", "movel", "movesj", "movesx"))
    )

    if args.json:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        print(f"示教文件      : {summary['csv']}")
        print(f"坐标空间      : {space}")
        print(f"示教节点 / 时长: {summary['teach_rows']} 行 / {summary['duration_s']:.3f} s"
              f"（Time 列: {'有' if summary['has_time_column'] else '无，按行号等间隔'}）")
        print(f"插值后路径节点: {summary['path_nodes']}")
        print(f"拍照点        : {summary['capture_points']}  （{args.mode} = {args.value}）")
        print(f"运动段数      : {summary['segments']}，最大段 {summary['largest_segment']} 点"
              f"（控制器上限 {100} 点/样条）")
        print(f"DRL           : {summary['drl_motion_calls']} 条运动指令，{summary['drl_lines']} 行")
        if summary["largest_segment"] > 100:
            print("[WARN] 存在超过 100 点的样条段，控制器会拒收——检查分段逻辑或减少采样密度")
        print("\n首点 / 末点:")
        for label, row in (("首点", path[0]), ("末点", path[-1])):
            print(f"  {label}  " + "  ".join(f"{v:9.3f}" for v in row))

    if args.drl:
        out = Path(args.drl)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="ascii")
        print(f"\nDRL 已写入 {out}" if not args.json else f"\nDRL 已写入 {out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
