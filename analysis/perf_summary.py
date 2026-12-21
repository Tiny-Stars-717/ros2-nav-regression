"""Offline aggregation and plotting for executor benchmark (task §7)."""

from pathlib import Path
import numpy as np
import pandas as pd


def compute_trial_metrics(replay_df, ingress_df, rx_df):
    """Match frames strictly by (stamp_sec, stamp_nsec). Reject ambiguous stamps."""
    key = ["stamp_sec", "stamp_nsec"]
    if replay_df.duplicated(key).any():
        return dict(valid=False, reason="AMBIGUOUS_REPLAY_STAMP")
    if ingress_df.duplicated(key).any():
        return dict(valid=False, reason="AMBIGUOUS_INGRESS_STAMP")

    input_count = len(replay_df)
    ingress_count = len(ingress_df)
    dup_count = int(rx_df.duplicated(key).sum())
    rx_unique = rx_df.drop_duplicates(subset=key, keep="first")
    received_count = len(rx_unique)

    fwd = ingress_df[ingress_df["forwarded"] == 1]
    merged = fwd.merge(rx_unique, on=key, how="inner")
    lat_ms = (merged["rx_ns"] - merged["ingress_ns"]) / 1e6

    if len(lat_ms) == 0:
        return dict(
            valid=False,
            reason="NO_MATCHED_FRAMES",
            input_count=input_count,
            ingress_count=ingress_count,
            received_count=received_count,
            duplicate_count=dup_count,
        )

    replay_to_ingress_drop = (input_count - ingress_count) / max(1, input_count)
    ingress_to_rx_drop = (len(fwd) - len(merged)) / max(1, len(fwd))

    return dict(
        valid=True,
        reason="",
        input_count=input_count,
        ingress_count=ingress_count,
        forwarded_count=len(fwd),
        received_count=received_count,
        matched_count=len(merged),
        duplicate_count=dup_count,
        replay_to_ingress_drop_rate=float(replay_to_ingress_drop),
        ingress_to_rx_drop_rate=float(ingress_to_rx_drop),
        p50_ms=float(np.quantile(lat_ms, 0.50)),
        p95_ms=float(np.quantile(lat_ms, 0.95)),
        p99_ms=float(np.quantile(lat_ms, 0.99)),
    )


def summarize_and_plot(csv_path="reports/perf_executor.csv"):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import fontManager

    d = pd.read_csv(csv_path)
    valid = d[d["valid"] == True]  # noqa: E712
    summary = (
        valid.groupby(["executor", "rate"], as_index=False)
        .agg(
            replicates=("replicate", "count"),
            p50_ms_med=("p50_ms", "median"),
            p95_ms_med=("p95_ms", "median"),
            p99_ms_med=("p99_ms", "median"),
            max_replay_drop=("replay_to_ingress_drop_rate", "max"),
            max_internal_drop=("ingress_to_rx_drop_rate", "max"),
            total_dups=("duplicate_count", "sum"),
            peak_rss_mib_med=("peak_rss_mib", "median"),
            cpu_pct_med=("cpu_pct", "median"),
            actual_rate_med=("actual_rate", "median"),
        )
    )
    out_csv = Path(csv_path).with_name("perf_summary.csv")
    summary.to_csv(out_csv, index=False)

    for f in ("NotoSansCJK-Regular.ttc", "NotoSansCJK-Bold.ttc"):
        p = Path("/usr/share/fonts/opentype/noto") / f
        if p.exists():
            fontManager.addfont(str(p))
    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK JP",
            "font.size": 10.5,
            "text.color": "#1a3547",
            "axes.labelcolor": "#31566a",
        }
    )

    fig, axes = plt.subplots(1, 3, figsize=(13, 4.4), facecolor="#f4f7fa")
    fig.subplots_adjust(left=0.07, right=0.97, top=0.76, bottom=0.18, wspace=0.28)
    fig.text(0.05, 0.90, "执行器尾延迟与资源开销对照（M2）", fontsize=17, fontweight="bold")
    fig.text(
        0.05,
        0.82,
        "同进程 scan_fault + nav_metrics  /  60 s × 50 Hz 固定回放  /  每种组合 5 次正式测量（预热不入统计）",
        fontsize=10.5,
    )

    rates = sorted(summary["rate"].unique())
    x = np.arange(len(rates))
    w = 0.34
    colors = {"single": "#1264ad", "multi2": "#d46a22"}
    labels = {"single": "SingleThreaded", "multi2": "MultiThreaded (2T)"}

    for idx, ex in enumerate(["single", "multi2"]):
        sub = summary[summary["executor"] == ex].set_index("rate").reindex(rates)
        offset = -w / 2 if idx == 0 else w / 2
        axes[0].bar(
            x + offset,
            sub["p95_ms_med"],
            w,
            label=labels[ex],
            color=colors[ex],
            edgecolor="white",
        )
        axes[1].bar(
            x + offset,
            sub["peak_rss_mib_med"],
            w,
            label=labels[ex],
            color=colors[ex],
            edgecolor="white",
        )
        axes[2].bar(
            x + offset,
            sub["cpu_pct_med"],
            w,
            label=labels[ex],
            color=colors[ex],
            edgecolor="white",
        )

    titles = [
        ("P95 入口→接收时延 (ms)", "时延 (ms)"),
        ("峰值 RSS (MiB)", "MiB"),
        ("平均 CPU 占用 (%)", "%"),
    ]
    for ax, (title, ylabel) in zip(axes, titles):
        ax.set_title(title, loc="left", fontsize=11.5, pad=8)
        ax.set_xticks(x)
        ax.set_xticklabels([f"{r:.0f}× ({int(r*50)} Hz)" for r in rates])
        ax.set_ylabel(ylabel)
        ax.spines[:].set_visible(False)
        ax.grid(axis="y", color="#dce4ec", alpha=0.7)

    axes[0].legend(frameon=False, loc="upper left", fontsize=9)
    out_png = Path(csv_path).with_name("perf_executor.png")
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    print(summary.to_string(index=False))
    return summary


if __name__ == "__main__":
    summarize_and_plot()
