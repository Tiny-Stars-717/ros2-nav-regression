"""Offline rebuild from the published CSV alone."""

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import fontManager, FontProperties

root = Path(__import__("os").environ.get("NAV_REPORT", "reports"))


def summarize(d):
    assert not d.duplicated(["scenario", "seed", "variant"]).any()
    rng = np.random.default_rng(42)
    summary = []
    estimates = []
    for scenario, g in d.groupby("scenario"):
        pairs = g.pivot(index="seed", columns="variant", values="status").dropna()
        success = pairs == "success"
        joint = success.index[success.all(axis=1)]
        diff = success.B.astype(int) - success.A.astype(int)
        sample = rng.choice(diff.to_numpy(), (2000, len(diff))).mean(axis=1) * 100
        lo, hi = np.quantile(sample, [0.025, 0.975])
        estimates.append(
            dict(
                scenario=scenario,
                pairs=len(pairs),
                wins=(diff > 0).sum(),
                losses=(diff < 0).sum(),
                delta_pp=diff.mean() * 100,
                lo_pp=lo,
                hi_pp=hi,
                joint_success=len(joint),
            )
        )
        for v, block in g.groupby("variant"):
            t = block[block.seed.isin(joint)].sim_s
            ok = block.status == "success"
            summary.append(
                dict(
                    scenario=scenario,
                    variant=v,
                    n=len(block),
                    successes=ok.sum(),
                    success_rate=ok.mean(),
                    contacts=block.contact.sum(),
                    contact_rate=block.contact.mean(),
                    timeouts=block.timeout.sum(),
                    efficiency_success=block[ok].efficiency.mean(),
                    efficiency_all=block.efficiency.mean(),
                    paired_success=len(t),
                    median_s=t.median() if len(t) else None,
                    p95_s=t.quantile(0.95) if len(t) else None,
                    exposed=((block.scenario == "S4") & block.injection_ok).sum(),
                    resumed=(block.recovery == "resumed").sum(),
                    no_progress_10s=(block.recovery == "not_resumed").sum(),
                    censored=(block.recovery == "censored").sum(),
                )
            )
    return pd.DataFrame(summary), pd.DataFrame(estimates)


def plot(d):
    for f in ("NotoSansCJK-Regular.ttc", "NotoSansCJK-Bold.ttc"):
        fontManager.addfont("/usr/share/fonts/opentype/noto/" + f)
    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK JP",
            "font.size": 11,
            "text.color": "#1a3547",
            "axes.labelcolor": "#31566a",
            "xtick.color": "#456075",
            "ytick.color": "#456075",
        }
    )
    full = d.scenario.nunique() == 4
    fig, axes = plt.subplots(
        2 if full else 1,
        2,
        figsize=(15, 10) if full else (12, 5.5),
        facecolor="#f4f7fa",
    )
    fig.subplots_adjust(
        left=0.09,
        right=0.96,
        top=0.74 if full else 0.71,
        hspace=0.55,
        bottom=0.18 if full else 0.24,
        wspace=0.24,
    )
    fig.text(0.06, 0.88, "导航终点误差与任务结果", fontsize=21, fontweight="bold")
    fig.text(
        0.06,
        0.797,
        "Gazebo 独立真值     /     每个场景 %d 对，按起终点配对     /     圆点为成功，叉号为失败"
        % d.seed.nunique(),
        fontsize=12,
    )
    for ax, (s, g) in zip(axes.flat, d.groupby("scenario")):
        ax.set_title(
            {
                "S1": "S1    静态双通道",
                "S2": "S2    1 米窄门",
                "S3": "S3    动态横穿",
                "S4": "S4    第 3 秒起断流 1 秒",
            }[s],
            loc="left",
            fontsize=13,
            pad=10,
        )
        for seed, z in g.groupby("seed"):
            z = z.sort_values("variant")
            ax.plot([seed - 0.10, seed + 0.10], z.goal_error_m, color="#8699a6", lw=1.6)
        for i, (v, b) in enumerate(g.groupby("variant")):
            for r in b.itertuples():
                ax.scatter(
                    r.seed + (-0.10 if i == 0 else 0.10),
                    r.goal_error_m,
                    marker="o" if r.status == "success" else "X",
                    c=["#1264ad", "#d46a22"][i],
                    s=90,
                    edgecolors="white",
                    lw=0.7,
                    zorder=5,
                )
        ax.set_xlim(g.seed.min() - 0.5, g.seed.max() + 0.5)
        ax.set_ylim(0, max(0.35, 1.08 * g.goal_error_m.max()))
        ax.axhline(0.25, c="#768692", ls="--", lw=1)
        ax.set_xticks(sorted(g.seed.unique()))
        if full:
            ax.tick_params(axis="x", labelsize=8)
        ax.set_xlabel("场景种子")
        ax.set_ylabel("距目标的误差（米）")
        ax.spines[:].set_visible(False)
        ax.grid(axis="y", color="#dce4ec", alpha=0.6)
    fig.text(0.07, 0.065, "A   0.70 m", color="#1264ad", weight="bold")
    fig.text(
        0.21,
        0.065,
        f"B   {d[d.variant == 'B'].radius.iloc[0]:.2f} m",
        color="#d46a22",
        weight="bold",
    )
    fig.text(
        0.36,
        0.065,
        "虚线为 0.25 m 距离阈值。成功还需满足航向、接触、超时与 Action 条件。",
        fontsize=10,
    )
    fig.savefig(root / "comparison.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    df = pd.read_csv(root / "episodes.csv")
    scores, pairs = summarize(df)
    scores.to_csv(root / "summary.csv", index=False)
    pairs.to_csv(root / "paired.csv", index=False)
    plot(df)
    print(scores.to_string(index=False))
    print(pairs.to_string(index=False))
