#!/usr/bin/env python3
"""把 run_log.csv 画成三联图：横向误差 / PID 转向角 / 单帧耗时。

用法:
    python scripts/plot_run_log.py [输入CSV] [输出PNG]

默认: 输入 run_log.csv，输出 assets/analysis_after.png
非 TRACKING 帧的误差按 NaN 处理，折线断开，避免丢帧边界产生虚假跳变。
"""

import os
import sys

import matplotlib
matplotlib.use("Agg")  # 无 GUI 环境下也能出图

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "run_log.csv")
out_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "assets", "analysis_after.png")

STATE_COLORS = {
    "TRACKING": "#d4edda",  # 浅绿
    "LOST": "#fff3cd",      # 浅黄
    "STOP": "#f8d7da",      # 浅红
}


def shade_states(ax, frames, states):
    """按连续状态区间绘制背景色"""
    start_idx = 0
    for i in range(1, len(states) + 1):
        if i == len(states) or states.iloc[i] != states.iloc[start_idx]:
            st = states.iloc[start_idx]
            color = STATE_COLORS.get(st, "#eeeeee")
            ax.axvspan(frames.iloc[start_idx], frames.iloc[i - 1], color=color, alpha=0.6, lw=0)
            start_idx = i


def main():
    df = pd.read_csv(csv_path)

    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True, dpi=200)
    fig.suptitle("Vision PID Monitor - Control & Performance Log",
                 fontsize=14, fontweight="bold")

    # 子图 1：横向误差（非 TRACKING 帧置 NaN 断线）
    ax1 = axes[0]
    shade_states(ax1, df["frame"], df["state"])
    err_tracking = df["error_px"].where(df["state"] == "TRACKING")
    ax1.plot(df["frame"], err_tracking, color="#1f77b4", lw=1.2, label="Lateral Error (px)")
    ax1.axhline(0, color="gray", ls="--", lw=0.8)
    ax1.set_ylabel("Error (px)")
    ax1.grid(True, linestyle=":", alpha=0.5)
    ax1.legend(loc="upper right")

    # 子图 2：PID 转向角输出
    ax2 = axes[1]
    shade_states(ax2, df["frame"], df["state"])
    ax2.plot(df["frame"], df["steer_deg"], color="#d62728", lw=1.2, label="Steer Output (deg)")
    ax2.axhline(0, color="gray", ls="--", lw=0.8)
    ax2.set_ylabel("Steer (deg)")
    ax2.grid(True, linestyle=":", alpha=0.5)
    ax2.legend(loc="upper right")

    # 子图 3：单帧耗时（跳过第 0 帧初始化）
    ax3 = axes[2]
    shade_states(ax3, df["frame"], df["state"])
    df_time = df[df["frame"] > 0]
    ax3.plot(df_time["frame"], df_time["frame_ms"], color="#2ca02c", lw=1.1, label="Frame Time (ms)")
    ax3.set_xlabel("Frame")
    ax3.set_ylabel("Latency (ms)")
    ax3.grid(True, linestyle=":", alpha=0.5)
    ax3.legend(loc="upper right")

    patches = [mpatches.Patch(color=c, label=s, alpha=0.8) for s, c in STATE_COLORS.items()]
    fig.legend(handles=patches, loc="upper right", ncol=3, frameon=True, bbox_to_anchor=(0.98, 0.96))

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    plt.savefig(out_path, dpi=200, bbox_inches="tight")
    print("saved:", out_path)
    print("rows:", len(df), "states:", df["state"].value_counts().to_dict())


if __name__ == "__main__":
    main()
