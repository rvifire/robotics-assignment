"""Exp 2 summary: MCL vs noisy odometry position error against ground truth.

Input: results/exp2_layoutN folders after export_exp2.py (…_bag_poses.csv + run_notes.csv).
Usage:
    python3 analyse_exp2.py exp2_layout1 exp2_layout2 exp2_layout3 --out exp2_summary
All poses are compared in the robot's start frame: ground truth (world) minus the spawn (-3.5, -2.5),
spawn yaw 0. MCL (map frame) and odometry (odom frame) both start at the spawn.
MCL is scored at its own update times; odometry on a 1 s grid.
"""
import argparse
import csv
import os
import re
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SPAWN = (-3.5, -2.5)
CONVERGED = 0.5          # m: MCL counts as converged from the first update below this error
COLOURS = {"mcl": "#257de0", "odom": "#f47230"}
LABELS = {"mcl": "MCL (ours)", "odom": "noisy odometry only"}


def load(path):
    data = {"truth": [], "mcl": [], "odom": []}
    with open(path) as f:
        for r in csv.DictReader(f):
            data[r["source"]].append([float(r[k]) for k in ("t", "x", "y", "yaw")])
    return {k: np.array(sorted(v)) for k, v in data.items()}


def errors(d, src, times):
    """Position and heading error of `src` against ground truth interpolated at `times`."""
    tr = d["truth"]
    gx = np.interp(times, tr[:, 0], tr[:, 1]) - SPAWN[0]
    gy = np.interp(times, tr[:, 0], tr[:, 2]) - SPAWN[1]
    gyaw = np.interp(times, tr[:, 0], np.unwrap(tr[:, 3]))
    s = d[src]
    sx, sy = np.interp(times, s[:, 0], s[:, 1]), np.interp(times, s[:, 0], s[:, 2])
    syaw = np.interp(times, s[:, 0], np.unwrap(s[:, 3]))
    pos = np.hypot(sx - gx, sy - gy)
    head = np.abs(np.degrees(np.arctan2(np.sin(syaw - gyaw), np.cos(syaw - gyaw))))
    return pos, head


def rmse(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def analyse_run(path):
    d = load(path)
    if min(len(v) for v in d.values()) < 2:
        raise SystemExit(f"{path}: missing data {({k: len(v) for k, v in d.items()})}")
    t0 = d["truth"][0, 0]
    t_end = d["truth"][-1, 0]
    m = d["mcl"][(d["mcl"][:, 0] >= t0) & (d["mcl"][:, 0] <= t_end)]
    mt = m[:, 0]
    # MCL error at its own update times (its estimate is exact there, no interpolation of MCL)
    m_pos, m_head = errors({"truth": d["truth"], "mcl": m}, "mcl", mt)
    grid = np.arange(max(t0, d["odom"][0, 0]), min(t_end, d["odom"][-1, 0]), 1.0)
    o_pos, o_head = errors(d, "odom", grid)
    conv = np.flatnonzero(m_pos < CONVERGED)
    k = conv[0] if len(conv) else len(m_pos)
    return {
        "duration_s": round(t_end - t0, 1), "mcl_updates": len(mt),
        "mcl_converge_s": round(mt[k] - t0, 1) if len(conv) else "",
        "mcl_rmse_m": round(rmse(m_pos), 3),
        "mcl_rmse_after_conv_m": round(rmse(m_pos[k:]), 3) if len(conv) else "",
        "mcl_final_m": round(float(m_pos[-1]), 3),
        "mcl_head_rmse_deg": round(rmse(m_head[k:] if len(conv) else m_head), 1),
        "odom_rmse_m": round(rmse(o_pos), 3), "odom_final_m": round(float(o_pos[-1]), 3),
        "odom_head_rmse_deg": round(rmse(o_head), 1),
        "_curves": {"mcl": (mt - t0, m_pos), "odom": (grid - t0, o_pos)},
    }


def load_layout(folder):
    layout = int(re.search(r"layout(\d)", folder).group(1))
    notes = {r["run"]: r for r in csv.DictReader(open(os.path.join(folder, "run_notes.csv")))}
    runs = []
    for name in sorted(os.listdir(folder)):
        m = re.match(r"(.+)_run(\d+)_bag_poses\.csv$", name)
        if not m:
            continue
        note = notes.get(m.group(2), {})
        if note.get("valid") != "yes":
            print(f"skip layout {layout} run {m.group(2)}: valid={note.get('valid')}")
            continue
        r = analyse_run(os.path.join(folder, name))
        runs.append({"layout": layout, "run": int(m.group(2)), "result": note["result"],
                     "commit": note.get("commit", ""), **r})
    return runs


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bbbbbb")
    ax.tick_params(colors="#666666", labelsize=9)
    ax.yaxis.grid(True, color="#eeeeee", linewidth=0.8)
    ax.set_axisbelow(True)


def fig_error(runs, path):
    layouts = sorted({r["layout"] for r in runs})
    fig, axes = plt.subplots(1, len(layouts), figsize=(7.2, 2.9), sharey=True, squeeze=False)
    for ax, layout in zip(axes[0], layouts):
        for r in [r for r in runs if r["layout"] == layout]:
            for src in ("odom", "mcl"):
                t, e = r["_curves"][src]
                ax.plot(t, e, color=COLOURS[src], linewidth=1.2, alpha=0.8)
        ax.set_title(f"Layout {layout}", fontsize=10, color="#191919")
        ax.set_xlabel("Time since start (sim s)", fontsize=9, color="#191919")
        style(ax)
    axes[0][0].set_ylabel("Position error (m)", fontsize=9, color="#191919")
    axes[0][0].set_ylim(bottom=0)
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], color=COLOURS[s], linewidth=2, label=LABELS[s]) for s in ("mcl", "odom")]
    fig.legend(handles=handles, loc="lower center", ncol=2, frameon=False, fontsize=8,
               bbox_to_anchor=(0.5, -0.03))
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def summarise(runs):
    table = []
    for layout in sorted({r["layout"] for r in runs}) + ["all"]:
        g = [r for r in runs if layout == "all" or r["layout"] == layout]
        conv = [r["mcl_converge_s"] for r in g if r["mcl_converge_s"] != ""]
        after = [r["mcl_rmse_after_conv_m"] for r in g if r["mcl_rmse_after_conv_m"] != ""]
        table.append({
            "layout": layout, "runs": len(g),
            "mcl_converged": f"{len(conv)}/{len(g)}",
            "mcl_converge_median_s": round(st.median(conv)) if conv else "",
            "mcl_rmse_after_conv_median_m": round(st.median(after), 3) if after else "",
            "mcl_final_median_m": round(st.median(r["mcl_final_m"] for r in g), 3),
            "odom_rmse_median_m": round(st.median(r["odom_rmse_m"] for r in g), 3),
            "odom_final_median_m": round(st.median(r["odom_final_m"] for r in g), 3),
        })
    return table


def write_csv(path, rows):
    rows = [{k: v for k, v in r.items() if not k.startswith("_")} for r in rows]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folders", nargs="+")
    p.add_argument("--out", default="exp2_summary")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = [r for folder in a.folders for r in load_layout(folder)]
    if not runs:
        raise SystemExit("no valid runs with exported poses found")
    write_csv(os.path.join(a.out, "exp2_runs.csv"), runs)
    table = summarise(runs)
    write_csv(os.path.join(a.out, "exp2_summary.csv"), table)
    fig_error(runs, os.path.join(a.out, "fig_exp2_error.png"))
    for row in table:
        print(row)
    print(f"Runs: {len(runs)}. Output: {a.out}")


if __name__ == "__main__":
    main()
