"""Experiment 1 summary: combine the three layout folders into one table, statistics and figures.

Usage:
    python3 analyse_exp1.py results/formal_layout1 results/formal_layout2 results/formal_layout3 --out exp1_summary
"""
import argparse
import csv
import glob
import json
import os
import re
import statistics as st
from datetime import datetime

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.stats import fisher_exact, mannwhitneyu

STRATEGIES = ("nearest", "most-visible")
COLOURS = {"nearest": "#257de0", "most-visible": "#f47230"}   # validated categorical pair
MARKERS = {"nearest": "o", "most-visible": "^"}                # shape = second cue, not colour alone
BUDGET = 1200.0


def json_time(path):
    stamp = re.search(r"_(\d{8}_\d{6})_", os.path.basename(path)).group(1)
    return datetime.strptime(stamp, "%Y%m%d_%H%M%S")


def logger_distance(folder, strategy, run, csv_rows):
    """Ground-truth distance: logger txt (RUN END row, else last periodic line), else logger.csv."""
    txt = os.path.join(folder, f"logger_{strategy}_run{run}.txt")
    if os.path.exists(txt):
        text = open(txt, errors="replace").read()
        end = re.search(r"'distance_m': ([\d.]+)", text)
        if end:
            return float(end.group(1))
        lines = re.findall(r"distance = ([\d.]+) m", text)
        return float(lines[-1]) if lines else None
    return float(csv_rows.pop(0)["distance_m"]) if csv_rows else None   # early runs without a txt


def load_layout(folder):
    layout = int(re.search(r"layout(\d)", folder).group(1))
    notes = list(csv.DictReader(open(os.path.join(folder, "run_notes.csv"))))
    logger_rows = {s: [r for r in csv.DictReader(open(os.path.join(folder, "logger.csv")))
                       if r["strategy"] == s] for s in STRATEGIES}
    runs = []
    for s in STRATEGIES:
        jsons = sorted(glob.glob(os.path.join(folder, f"{s}_2026*.json")), key=json_time)
        rows = [r for r in notes if r["strategy"] == s]
        starts = [datetime.strptime(r["date_time"], "%Y-%m-%d %H:%M") for r in rows]
        no_txt = [r for r in rows if r["valid"] == "yes"
                  and not os.path.exists(os.path.join(folder, f"logger_{s}_run{r['run']}.txt"))]
        early = logger_rows[s][:len(no_txt)]
        for i, r in enumerate(rows):
            end = starts[i + 1] if i + 1 < len(rows) else datetime.max
            match = [j for j in jsons if starts[i] <= json_time(j) < end]
            if r["valid"] != "yes":
                continue
            if not match:
                raise SystemExit(f"layout {layout} {s} run {r['run']}: no mission JSON found")
            d = json.load(open(match[0]))
            markers = d.get("marker_first_received_simulation_s", {})
            runs.append({
                "layout": layout, "strategy": s, "run": int(r["run"]), "machine": r["machine"],
                "commit": r["commit"] or "c7f7671 (zip; md5 checked)",
                "result": d["outcome"].split(":")[0].replace("MISSION ", "").lower(),
                "success": bool(d["success"]),
                "time_s": round(d["simulation_elapsed_s"], 1),
                "distance_m": logger_distance(folder, s, r["run"], early),
                "odom_distance_m": round(d["odometry_distance_m"], 2),
                "markers_found": len(d["markers_reported"]),
                "red_s": markers.get("red"), "green_s": markers.get("green"), "blue_s": markers.get("blue"),
                "nav_fail": d["failure_counts"].get("navigation", 0),
                "spin_fail": d["failure_counts"].get("spin", 0),
                "lidar_escape": int(re.search(r"LiDAR escape used x(\d+)", r["notes"]).group(1))
                if "LiDAR escape used" in r["notes"] else 0,
            })
    return runs


def iqr(x):
    q = st.quantiles(x, n=4)
    return q[0], q[2]


def summarise(runs):
    table = []
    for layout in sorted({r["layout"] for r in runs}):
        group = {s: [r for r in runs if r["layout"] == layout and r["strategy"] == s] for s in STRATEGIES}
        t_cap = {s: [r["time_s"] if r["success"] else BUDGET for r in group[s]] for s in STRATEGIES}
        d_ok = {s: [r["distance_m"] for r in group[s] if r["success"]] for s in STRATEGIES}
        p_time = mannwhitneyu(t_cap["nearest"], t_cap["most-visible"], alternative="two-sided").pvalue
        p_dist = mannwhitneyu(d_ok["nearest"], d_ok["most-visible"], alternative="two-sided").pvalue
        k = {s: sum(r["success"] for r in group[s]) for s in STRATEGIES}
        p_succ = fisher_exact([[k["nearest"], len(group["nearest"]) - k["nearest"]],
                               [k["most-visible"], len(group["most-visible"]) - k["most-visible"]]])[1]
        for s in STRATEGIES:
            ok = [r["time_s"] for r in group[s] if r["success"]]
            q1, q3 = iqr(t_cap[s])
            table.append({
                "layout": layout, "strategy": s, "n_valid": len(group[s]),
                "success": f"{k[s]}/{len(group[s])}",
                "time_median_s (fail=1200)": round(st.median(t_cap[s])),
                "time_IQR_s": f"{q1:.0f}-{q3:.0f}",
                "time_mean_sd_success_s": f"{st.mean(ok):.0f} ± {st.stdev(ok):.0f}" if len(ok) > 1 else "",
                "distance_median_m (success)": round(st.median(d_ok[s]), 1),
                "nav_fail_mean": round(st.mean(r["nav_fail"] for r in group[s]), 1),
                "lidar_escapes": sum(r["lidar_escape"] for r in group[s]),
                "p_time": round(p_time, 4), "p_distance": round(p_dist, 4), "p_success": round(p_succ, 4),
            })
    k_all = {s: sum(r["success"] for r in runs if r["strategy"] == s) for s in STRATEGIES}
    n_all = {s: sum(r["strategy"] == s for r in runs) for s in STRATEGIES}
    pooled = fisher_exact([[k_all["nearest"], n_all["nearest"] - k_all["nearest"]],
                           [k_all["most-visible"], n_all["most-visible"] - k_all["most-visible"]]])[1]
    return table, k_all, n_all, pooled


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.spines["left"].set_color("#bbbbbb")
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.tick_params(colors="#666666", labelsize=9)
    ax.yaxis.grid(True, color="#eeeeee", linewidth=0.8)
    ax.set_axisbelow(True)


def fig_time(runs, path):
    layouts = sorted({r["layout"] for r in runs})
    fig, axes = plt.subplots(1, len(layouts), figsize=(7.2, 3.0), sharey=True)
    for ax, layout in zip(axes, layouts):
        for x, s in enumerate(STRATEGIES):
            group = [r for r in runs if r["layout"] == layout and r["strategy"] == s]
            ok = [r["time_s"] for r in group if r["success"]]
            bad = [r["time_s"] for r in group if not r["success"]]
            jitter = [((i % 5) - 2) * 0.06 for i in range(len(group))]
            ax.scatter([x + j for j in jitter[:len(ok)]], ok, s=55, marker=MARKERS[s], color=COLOURS[s],
                       edgecolor="white", linewidth=1.5, zorder=3)
            ax.scatter([x + j for j in jitter[len(ok):]], bad, s=60, marker="x", color=COLOURS[s],
                       linewidth=2, zorder=3)
            capped = [r["time_s"] if r["success"] else BUDGET for r in group]
            med = st.median(capped)
            ax.plot([x - 0.28, x + 0.28], [med, med], color="#191919", linewidth=2, zorder=4)
        ax.axhline(BUDGET, color="#999999", linestyle="--", linewidth=1)
        ax.set_xticks([0, 1], ["nearest", "most-visible"], fontsize=9)
        ax.set_xlim(-0.6, 1.6)
        ax.set_title(f"Layout {layout}", fontsize=10, color="#191919")
        style(ax)
    axes[0].set_ylabel("Time to find all markers (sim s)", fontsize=9, color="#191919")
    axes[0].set_ylim(0, 1300)
    axes[-1].text(1.62, BUDGET, " 1200 s limit", fontsize=8, color="#666666", va="center")
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], marker="o", color="#666666", linestyle="", markersize=6, label="success"),
               Line2D([], [], marker="x", color="#666666", linestyle="", markersize=6, markeredgewidth=2,
                      label="timeout / incomplete"),
               Line2D([], [], color="#191919", linewidth=2, label="median (failures = 1200 s)")]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False, fontsize=8,
               bbox_to_anchor=(0.5, -0.02))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def fig_time_distance(runs, path):
    layouts = sorted({r["layout"] for r in runs})
    fig, axes = plt.subplots(1, len(layouts), figsize=(7.2, 2.9), sharey=True, sharex=True)
    for ax, layout in zip(axes, layouts):
        for s in STRATEGIES:
            group = [r for r in runs if r["layout"] == layout and r["strategy"] == s]
            ok = [r for r in group if r["success"]]
            bad = [r for r in group if not r["success"]]
            ax.scatter([r["distance_m"] for r in ok], [r["time_s"] for r in ok], s=55, marker=MARKERS[s],
                       color=COLOURS[s], edgecolor="white", linewidth=1.5, label=s, zorder=3)
            ax.scatter([r["distance_m"] for r in bad], [r["time_s"] for r in bad], s=60, marker="x",
                       color=COLOURS[s], linewidth=2, zorder=3)
        ax.set_title(f"Layout {layout}", fontsize=10, color="#191919")
        ax.set_xlabel("Distance travelled (m, ground truth)", fontsize=9, color="#191919")
        style(ax)
        ax.xaxis.grid(True, color="#eeeeee", linewidth=0.8)
    axes[0].set_ylabel("Time (sim s)", fontsize=9, color="#191919")
    axes[0].set_ylim(0, 1300)
    handles, labels = axes[0].get_legend_handles_labels()
    from matplotlib.lines import Line2D
    handles.append(Line2D([], [], marker="x", color="#666666", linestyle="", markersize=6, markeredgewidth=2))
    labels.append("timeout / incomplete")
    fig.legend(handles, labels, loc="lower center", ncol=3, frameon=False, fontsize=8,
               bbox_to_anchor=(0.5, -0.03))
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folders", nargs="+")
    p.add_argument("--out", default="exp1_summary")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = [r for folder in a.folders for r in load_layout(folder)]
    write_csv(os.path.join(a.out, "all_runs.csv"), runs)
    table, k_all, n_all, pooled = summarise(runs)
    write_csv(os.path.join(a.out, "summary_table.csv"), table)
    fig_time(runs, os.path.join(a.out, "fig_time_by_layout.png"))
    fig_time_distance(runs, os.path.join(a.out, "fig_time_vs_distance.png"))
    for row in table:
        print(row)
    print(f"Pooled success: nearest {k_all['nearest']}/{n_all['nearest']}, "
          f"most-visible {k_all['most-visible']}/{n_all['most-visible']}, Fisher p = {pooled:.4f}")
    print(f"Collisions flagged by logger: see logger files; runs: {len(runs)}. Output: {a.out}")


if __name__ == "__main__":
    main()
