#!/usr/bin/env python3
"""对比两份 run_log.csv 的追踪质量指标，默认按“仅 TRACKING 帧”口径统计。

用法:
    python scripts/compare_stats.py [基线CSV] [当前CSV] [窗口起] [窗口止]

默认: 基线 assets/run_log_before.csv，当前 assets/run_log_after.csv，窗口 110 160
两份日志均已入库，因此无需测试视频即可直接复算对比指标。

指标含义:
    |Δ| 均值   —— 相邻帧的绝对差分均值，越小说明抖动越小（帧间跳变）
    std        —— 标准差，反映整体波动幅度
    “仅 TRACKING”口径下，LOST/STOP 帧不计入，避免丢帧补 0 拉低跳变均值造成
    指标虚好的假象。
"""

import os
import sys

import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def _arg(idx, default):
    return sys.argv[idx] if len(sys.argv) > idx else default


baseline_csv = _arg(1, os.path.join(ROOT, "assets", "run_log_before.csv"))
current_csv = _arg(2, os.path.join(ROOT, "assets", "run_log_after.csv"))
W0 = int(_arg(3, 110))
W1 = int(_arg(4, 160))


def report(df, name):
    total = len(df)
    vc = df["state"].value_counts().to_dict()
    print(f"===== {name} =====")
    print(f"总帧数 {total}")
    for st in ("TRACKING", "LOST", "STOP"):
        n = vc.get(st, 0)
        print(f"  {st:9s} {n:4d} 帧  {n / total * 100:.1f}%")

    w = df[(df.frame >= W0) & (df.frame <= W1)].copy()
    w["de"] = w["error_px"].diff().abs()
    w["ds"] = w["steer_deg"].diff().abs()
    t = w[w["state"] == "TRACKING"]

    print(f"  --- 窗口 {W0}-{W1} ({len(w)} 帧, TRACKING {len(t)} 帧) ---")
    print(f"  [仅TRACKING] error |Δ|={t['de'].mean():7.2f}px  std={t['error_px'].std():7.2f}px"
          f" | steer |Δ|={t['ds'].mean():6.3f}°  std={t['steer_deg'].std():6.3f}°")
    print(f"  [含丢帧补0] error |Δ|={w['de'].mean():7.2f}px  std={w['error_px'].std():7.2f}px"
          f" | steer |Δ|={w['ds'].mean():6.3f}°  std={w['steer_deg'].std():6.3f}°")
    print(f"  全程 max|steer| = {df['steer_deg'].abs().max():.3f}°")
    print()
    return t


def main():
    before = pd.read_csv(baseline_csv)
    after = pd.read_csv(current_csv)

    tb = report(before, f"BEFORE  {os.path.basename(baseline_csv)}")
    ta = report(after, f"AFTER   {os.path.basename(current_csv)}")

    print("===== 变化（仅 TRACKING 口径）=====")
    for nm, col, fmt in (("error |Δ|", "de", "px"), ("error std", "error_px", "px"),
                         ("steer |Δ|", "ds", "deg"), ("steer std", "steer_deg", "deg")):
        b = tb[col].mean() if col.startswith("d") else tb[col].std()
        a = ta[col].mean() if col.startswith("d") else ta[col].std()
        print(f"  {nm:10s} {b:8.3f} -> {a:8.3f} {fmt}  ({(a - b) / b * 100:+.1f}%)")

    b = before["steer_deg"].abs().max()
    a = after["steer_deg"].abs().max()
    print(f"  {'max|steer|':10s} {b:8.3f} -> {a:8.3f} deg  ({(a - b) / b * 100:+.1f}%)")


if __name__ == "__main__":
    main()
