"""Exp 2 (MCL) trials: launch.py with noisy odometry + our MCL, frontier_search, logger, rosbag.

Reuses the tested helpers in evaluation/run_trials.py (must sit next to this file).
Usage (from the repository root, main branch, inside Ubuntu):
    python3 evaluation/run_exp2.py --layout 1 --machine armand-pc --target 3
"""
import argparse
import os
import time
from datetime import datetime
from pathlib import Path

import run_trials as rt

# Extra processes that launch.py starts (on top of the run_trials list).
rt.KILL.extend(["localisation_node", "noisy_odometry", "ros2 bag", "rviz2", "frontier_layout1"])
TOPICS = "/evaluation/ground_truth_pose /localisation/pose /odom /markers/found_ids /clock"


def one_run(args, k, out, commit):
    started = datetime.now().strftime("%Y-%m-%d %H:%M")
    logs = out / "launch_logs"
    logs.mkdir(exist_ok=True)
    tag = f"{args.strategy}_run{k}"
    row = dict(run=str(k), strategy=args.strategy, date_time=started, machine=args.machine, commit=commit,
               spawn_ok="no", result="startup", valid="no", notes="")
    procs = []
    launch_log = logs / f"{tag}_launch.txt"
    try:
        # Gazebo + noisy odometry + MCL + SLAM (mapping only) + Nav2, old explorer switched off.
        procs.append(rt.start(f"ros2 launch ./launch/launch.py layout:={args.layout} explore:=false rviz:=false",
                              launch_log))
        if not rt.wait_for(lambda: rt.succeeds("timeout 5 ros2 topic echo /clock --once", 8), 90):
            row["notes"] = "startup: no /clock"
            return row
        time.sleep(5)
        if not rt.spawn_ok():
            row["notes"] = "startup: wrong spawn"
            return row
        row["spawn_ok"] = "yes"
        if not rt.wait_for(rt.nav2_active, 150, step=5):
            row["notes"] = "startup: Nav2 not active"
            return row
        time.sleep(args.settle)

        bag = rt.start(f"ros2 bag record -o {out}/{tag}_bag {TOPICS}", logs / f"{tag}_bag.txt")
        procs.append(bag)
        time.sleep(3)
        before = set(out.glob(f"{args.strategy}_*.json"))
        logger = rt.start(f"python3 -u evaluation/trial_logger.py --ros-args -p use_sim_time:=true "
                          f"-p strategy:={args.strategy} -p layout:={args.layout} -p timeout:=1300.0 "
                          f"-p output:={out}/logger.csv", out / f"logger_{tag}.txt")
        procs.append(logger)
        mission_log = out / f"{tag}.log"
        mission = rt.start(f"python3 -u -m scripts.frontier_search --strategy {args.strategy} --rounds 100 "
                           f"--timeout 1200 --wall-timeout 3600 --results-dir {out}", mission_log)
        procs.append(mission)
        try:
            mission.wait(3900)
        except rt.subprocess.TimeoutExpired:
            rt.stop(mission)
        try:
            logger.wait(10)
        except rt.subprocess.TimeoutExpired:
            rt.stop(logger)
        rt.stop(bag, wait=30)                 # Ctrl+C lets the bag close its file properly
        for _ in range(2):
            rt.ok(f"ros2 run nav2_map_server map_saver_cli -f {out}/{tag}_map --fmt pgm --ros-args "
                  f"-p use_sim_time:=true -p save_map_timeout:=8.0 -p map_subscribe_transient_local:=true", 60)
            if (out / f"{tag}_map.pgm").exists():
                break
        new = sorted(set(out.glob(f"{args.strategy}_*.json")) - before, key=lambda p: p.stat().st_mtime)
        row["result"], row["valid"], row["notes"] = rt.classify(new[-1] if new else None, mission_log)
        mcl = launch_log.read_text(errors="replace").count("Estimate (")
        row["notes"] += f"; MCL updates {mcl}"
        if mcl == 0:                          # MCL never ran: not a valid Exp 2 run
            row["valid"] = "no"
            row["notes"] += "; INVALID: no MCL estimate"
        return row
    finally:
        for p in reversed(procs):
            rt.stop(p)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--machine", required=True)
    parser.add_argument("--strategy", choices=rt.STRATEGIES, default="most-visible")
    parser.add_argument("--target", type=int, default=3, help="valid runs wanted")
    parser.add_argument("--settle", type=float, default=20.)
    parser.add_argument("--max-runs", type=int, default=10)
    args = parser.parse_args()

    os.chdir(Path(__file__).resolve().parent.parent)
    need = ("launch/launch.py", "localisation/localisation_node.py", "localisation/noisy_odometry.py",
            "scripts/frontier_search.py", "evaluation/trial_logger.py", "evaluation/run_trials.py")
    missing = [p for p in need if not Path(p).exists()]
    if missing or not rt.succeeds("which ros2 gz"):
        raise SystemExit(f"Not ready: missing {missing or 'ros2/gz commands (source ROS first)'}")
    if not rt.succeeds('grep -q "noisy_odometry" launch/launch.py'):
        raise SystemExit("launch/launch.py does not start the noisy odometry - pull the merged main first")

    out = Path(f"results/exp2_layout{args.layout}").resolve()
    out.mkdir(parents=True, exist_ok=True)
    commit = rt.ok("git log -1 --format=%h").stdout.strip()
    with (out / "code_version.txt").open("a") as f:
        f.write(f"{datetime.now():%Y-%m-%d %H:%M} run_exp2 start: "
                f"{rt.ok('git log -1 --oneline').stdout.strip()}\n{rt.ok('git status --short').stdout}")
    notes_path = out / "run_notes.csv"
    rows = rt.read_notes(notes_path, args.machine)
    print(f"Code version {commit}. Results folder: {out}", flush=True)

    def valid():
        return sum(r["valid"] == "yes" for r in rows)

    attempts = 0
    try:
        while attempts < args.max_runs and valid() < args.target:
            left = rt.cleanup()
            if left:
                print(f"WARNING: processes survived cleanup:\n{left}", flush=True)
            k = max([int(r["run"]) for r in rows] + [0]) + 1
            print(f"[{datetime.now():%H:%M}] Exp 2 layout {args.layout} {args.strategy} run{k} "
                  f"(valid so far: {valid()})", flush=True)
            try:
                row = one_run(args, k, out, commit)
            except KeyboardInterrupt:
                rows.append(dict(run=str(k), strategy=args.strategy, date_time=f"{datetime.now():%Y-%m-%d %H:%M}",
                                 machine=args.machine, commit=commit, spawn_ok="", result="stopped",
                                 valid="no", notes="stopped by hand (Ctrl+C)"))
                rt.write_notes(notes_path, rows)
                raise
            rows.append(row)
            rt.write_notes(notes_path, rows)
            print(f"   -> {row['result']}, valid={row['valid']}, {row['notes']}", flush=True)
            attempts += 1
    finally:
        rt.cleanup()
        print(f"Done. Valid Exp 2 runs: {valid()}. Notes: {notes_path}", flush=True)


if __name__ == "__main__":
    main()
