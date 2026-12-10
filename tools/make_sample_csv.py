#!/usr/bin/env python3
"""生成示例示教 CSV / Create a synthetic teaching CSV.

没有机械臂也能先跑通"解析 → 插值 → 规划拍照点 → 导出 DRL"这条链路，
用来验证环境或者做算法试验。

生成的轨迹模拟一次连接器表面扫描：X 方向匀速走行程，Z 方向起伏，
姿态绕 Z 缓慢摆动。数值是合成的，不代表任何真实工件的实际尺寸。

用法:
    python tools/make_sample_csv.py                       # 默认写 samples/teach_tcp.csv
    python tools/make_sample_csv.py --space joint          # 关节空间示例
    python tools/make_sample_csv.py -o my.csv --rows 60
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent


def tcp_track(rows: int) -> tuple[list[str], np.ndarray]:
    """任务空间：X 行程 120mm，Z 起伏 ±8mm，Ry 摆动 ±6°。"""
    t = np.linspace(0.0, 6.0, rows)
    u = t / t[-1]
    x = 40.0 + 120.0 * u
    y = 10.0 + 18.0 * np.sin(np.pi * u) * np.sin(3 * np.pi * u)
    z = 300.0 - 8.0 * np.sin(2 * np.pi * u)
    rx = 180.0 + 1.5 * np.sin(2 * np.pi * u)
    ry = -2.0 + 6.0 * np.sin(np.pi * u)
    rz = -35.0 + 12.0 * u
    return ["Time(s)", "X(mm)", "Y(mm)", "Z(mm)", "Rx(deg)", "Ry(deg)", "Rz(deg)"], np.c_[t, x, y, z, rx, ry, rz]


def joint_track(rows: int) -> tuple[list[str], np.ndarray]:
    """关节空间：六轴小幅联动，模拟示教器拖出来的扫描动作。"""
    t = np.linspace(0.0, 6.0, rows)
    u = t / t[-1]
    base = np.array([10.0, -12.0, 95.0, 0.0, 70.0, 15.0])
    swing = np.array([18.0, -9.0, 6.0, -12.0, 8.0, 22.0])
    phase = np.array([0.0, 0.6, 1.2, 0.3, 0.9, 1.5])
    jog = base + swing * np.sin(np.pi * u)[:, None] * np.cos(phase)[None, :]
    return ["Time(s)", "J1(deg)", "J2(deg)", "J3(deg)", "J4(deg)", "J5(deg)", "J6(deg)"], np.c_[t, jog]


def main() -> int:
    parser = argparse.ArgumentParser(description="生成示例示教 CSV")
    parser.add_argument("--space", choices=["tcp", "joint"], default="tcp")
    parser.add_argument("--rows", type=int, default=41, help="示教节点数，默认 41")
    parser.add_argument("-o", "--out", default=None, help="输出路径")
    args = parser.parse_args()

    if args.rows < 2:
        parser.error("--rows 至少为 2")

    header, data = (tcp_track if args.space == "tcp" else joint_track)(args.rows)
    out = Path(args.out) if args.out else ROOT / "samples" / f"teach_{args.space}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)

    # utf-8-sig：Excel 双击打开中文表头不乱码
    with out.open("w", newline="", encoding="utf-8-sig") as fp:
        writer = csv.writer(fp)
        writer.writerow(header)
        for row in data:
            writer.writerow([f"{v:.4f}" for v in row])

    print(f"已生成 {out}  ({len(data)} 行, {args.space} 空间)")
    print("试试: python tools/plan_preview.py --csv " + str(out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
