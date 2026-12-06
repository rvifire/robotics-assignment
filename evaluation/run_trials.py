"""Unattended formal trials: one clean simulation per run, logger + mission + map + notes.

Usage (from the repository root, inside Ubuntu):
    python3 evaluation/run_trials.py --layout 1 --machine ruiyang-wsl --target 10
"""
import argparse
import csv
import json
import os
import re
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

HEADER = ["run", "strategy", "date_time", "machine", "commit", "spawn_ok", "result", "valid", "notes"]
STRATEGIES = ("nearest", "most-visible")
KILL = ["frontier_search", "trial_logger", "map_saver", "ros2 launch", "gz sim", "parameter_bridge",
        "slam_toolbox", "nav2", "controller_server", "planner_server", "bt_navigator", "behavior_server",
        "lifecycle_manager", "marker_detector", "ground_truth", "static_transform_publisher"]


def start(cmd, log):
    """Run a shell command in its own process group, all output into `log`."""
    return subprocess.Popen(cmd, shell=True, stdout=open(log, "w"), stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop(proc, wait=10):
    """Ctrl+C a process group, then kill it if it does not exit."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(wait)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def cleanup():
    """Same idea as `wsl --shutdown` between manual runs: nothing from the last run may survive."""
    for pattern in KILL:
        subprocess.run(["pkill", "-9", "-f", pattern], capture_output=True)
    subprocess.run(["ros2", "daemon", "stop"], capture_output=True)
    time.sleep(5)
    left = subprocess.run(["pgrep", "-af", "gz sim|ros2 launch|frontier_search|trial_logger"],
                          capture_output=True, text=True).stdout.strip()
    return left


def ok(cmd, timeout=10):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None


def succeeds(cmd, timeout=10):
    out = ok(cmd, timeout)
    return out is not None and out.returncode == 0


def wait_for(check, seconds, step=3):
    end = time.time() + seconds
    while time.time() < end:
        if check():
            return True
        time.sleep(step)
    return False


def spawn_ok():
    out = ok("timeout 3s gz topic -e -t /world/group6_indoor/dynamic_pose/info | grep -A 4 junhui_robot")
    text = out.stdout if out else ""
    xs, ys = re.findall(r"x: (-?[\d.e-]+)", text), re.findall(r"y: (-?[\d.e-]+)", text)
    return bool(xs and ys) and abs(float(xs[0]) + 3.5) < 0.1 and abs(float(ys[0]) + 2.5) < 0.1


def nav2_active():
    for node in ("/bt_navigator", "/planner_server", "/controller_server", "/behavior_server"):
        out = ok(f"ros2 lifecycle get {node}")
        if not out or "active" not in out.stdout or "inactive" in out.stdout:
            return False
    return True


def read_notes(path, machine):
    """Read run_notes.csv; convert the old 7-column format (12/1 runs on 59c8252) if needed."""
    if not path.exists():
        return []
    with path.open() as f:
        rows = list(csv.reader(f))
    if rows and rows[0] == HEADER:
        return [dict(zip(HEADER, r)) for r in rows[1:] if r]
    converted, count = [], {s: 0 for s in STRATEGIES}
    for r in rows[1:]:                     # old: run,strategy,date_time,spawn_ok,result,wall_minutes,notes
        if not r:
            continue
        count[r[1]] += 1
        converted.append(dict(zip(HEADER, [str(count[r[1]]), r[1], r[2], machine, "59c8252", r[3], r[4],
                                           "yes", f"{r[6]}; wall {r[5]} min".strip("; ")])))
    write_notes(path, converted)
    print(f"Converted {len(converted)} old notes rows to the new format", flush=True)
    return converted


def write_notes(path, rows):
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows([[r[h] for h in HEADER] for r in rows])


def classify(json_file, log_file):
    """Result and validity from the mission JSON and log (rules in the trial manual)."""
    log = log_file.read_text(errors="replace") if log_file.exists() else ""
    if json_file is None:
        return "crash", "no", "no result JSON"
    data = json.loads(json_file.read_text())
    outcome = data.get("outcome", "")
    result = next((k for k in ("success", "timeout", "incomplete", "error") if k.upper() in outcome),
                  "stopped")
    notes = []
    escapes = log.count("start clearance restored")
    if escapes:
        notes.append(f"LiDAR escape used x{escapes}")
    fails = data.get("failure_counts", {})
    notes.append("fails " + " ".join(f"{k}{v}" for k, v in fails.items()))
    valid = result in ("success", "timeout", "incomplete") and "Traceback" not in log
    if not valid:
        notes.append("INVALID: " + (outcome or "crash")[:80])
    return result, "yes" if valid else "no", "; ".join(notes)


def one_run(args, strategy, k, out, commit):
    started = datetime.now().strftime("%Y-%m-%d %H:%M")
    logs = out / "launch_logs"
    logs.mkdir(exist_ok=True)
    tag = f"{strategy}_run{k}"
    row = dict(run=str(k), strategy=strategy, date_time=started, machine=args.machine, commit=commit,
               spawn_ok="no", result="startup", valid="no", notes="")
    procs = []
    try:
        procs.append(start(f"ros2 launch ./launch/indoor.rotation_test.launch.py layout:={args.layout}",
                           logs / f"{tag}_gazebo.txt"))
        if not wait_for(lambda: succeeds("timeout 5 ros2 topic echo /clock --once", 8), 90):
            row["notes"] = "startup: no /clock"
            return row
        time.sleep(5)
        if not spawn_ok():
            row["notes"] = "startup: wrong spawn"
            return row
        row["spawn_ok"] = "yes"
        procs.append(start("ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true "
                           "slam_params_file:=$(pwd)/config/slam_rotation_test.yaml", logs / f"{tag}_slam.txt"))
        time.sleep(15)
        procs.append(start("ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true "
                           "params_file:=$(pwd)/config/nav2.yaml", logs / f"{tag}_nav2.txt"))
        if not wait_for(nav2_active, 150, step=5):
            row["notes"] = "startup: Nav2 not active"
            return row
        time.sleep(args.settle)

        before = set(out.glob(f"{strategy}_*.json"))
        logger = start(f"python3 -u evaluation/trial_logger.py --ros-args -p use_sim_time:=true "
                       f"-p strategy:={strategy} -p layout:={args.layout} -p timeout:=1300.0 "
                       f"-p output:={out}/logger.csv", out / f"logger_{tag}.txt")
        procs.append(logger)
        mission_log = out / f"{tag}.log"
        mission = start(f"python3 -u -m scripts.frontier_search --strategy {strategy} --rounds 100 "
                        f"--timeout 1200 --wall-timeout 3600 --results-dir {out}", mission_log)
        procs.append(mission)
        try:
            mission.wait(3900)
        except subprocess.TimeoutExpired:
            stop(mission)
        try:
            logger.wait(10)                  # let the logger finish its own row if it can
        except subprocess.TimeoutExpired:
            stop(logger)
        for _ in range(2):                    # map saver sometimes misses the first /map message
            ok(f"ros2 run nav2_map_server map_saver_cli -f {out}/{tag}_map --fmt pgm --ros-args "
               f"-p use_sim_time:=true -p save_map_timeout:=8.0 -p map_subscribe_transient_local:=true", 60)
            if (out / f"{tag}_map.pgm").exists():
                break
        new = sorted(set(out.glob(f"{strategy}_*.json")) - before, key=lambda p: p.stat().st_mtime)
        row["result"], row["valid"], row["notes"] = classify(new[-1] if new else None, mission_log)
        return row
    finally:
        for p in reversed(procs):
            stop(p)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--machine", required=True, help="e.g. ruiyang-wsl")
    parser.add_argument("--target", type=int, default=10, help="valid runs wanted per strategy")
    parser.add_argument("--order", choices=("alternate", "block"), default="alternate")
    parser.add_argument("--settle", type=float, default=20., help="seconds to wait after Nav2 is active")
    parser.add_argument("--max-runs", type=int, default=40, help="safety limit on attempts this session")
    args = parser.parse_args()

    # Always work from the repository root (this file lives in <repo>/evaluation/).
    os.chdir(Path(__file__).resolve().parent.parent)
    missing = [p for p in ("scripts/frontier_search.py", "evaluation/trial_logger.py",
                           "launch/indoor.rotation_test.launch.py", "config/nav2.yaml") if not Path(p).exists()]
    if missing or not succeeds("which ros2 gz"):
        raise SystemExit(f"Not ready: missing {missing or 'ros2/gz commands (source ROS first)'}")
    if not succeeds('grep -q "start clearance restored" scripts/frontier_search.py'):
        raise SystemExit("scripts/frontier_search.py is not the experiment-v2 version")

    out = Path(f"results/formal_layout{args.layout}").resolve()
    out.mkdir(parents=True, exist_ok=True)
    commit = ok("git log -1 --format=%h").stdout.strip()
    with (out / "code_version.txt").open("a") as f:
        f.write(f"{datetime.now():%Y-%m-%d %H:%M} run_trials start: "
                f"{ok('git log -1 --oneline').stdout.strip()}\n{ok('git status --short').stdout}")
    notes_path = out / "run_notes.csv"
    rows = read_notes(notes_path, args.machine)
    print(f"Code version {commit}. Results folder: {out}", flush=True)
    if commit != "c7f7671":
        print("NOTE: commit is not c7f7671 - check this is intended before trusting the results", flush=True)

    def valid(s):
        return sum(r["strategy"] == s and r["valid"] == "yes" for r in rows)

    def next_k(s):
        return max([int(r["run"]) for r in rows if r["strategy"] == s] + [0]) + 1

    attempts = 0
    try:
        while attempts < args.max_runs:
            todo = [s for s in STRATEGIES if valid(s) < args.target]
            if not todo:
                print("All targets reached.", flush=True)
                break
            if args.order == "alternate":
                strategy = min(todo, key=lambda s: (valid(s), STRATEGIES.index(s)))
            else:
                strategy = todo[0]
            left = cleanup()
            if left:
                print(f"WARNING: processes survived cleanup:\n{left}", flush=True)
            k = next_k(strategy)
            print(f"[{datetime.now():%H:%M}] layout {args.layout} {strategy} run{k} "
                  f"(valid so far: nearest {valid('nearest')}, most-visible {valid('most-visible')})", flush=True)
            try:
                row = one_run(args, strategy, k, out, commit)
            except KeyboardInterrupt:
                rows.append(dict(run=str(k), strategy=strategy, date_time=f"{datetime.now():%Y-%m-%d %H:%M}",
                                 machine=args.machine, commit=commit, spawn_ok="", result="stopped",
                                 valid="no", notes="stopped by hand (Ctrl+C)"))
                write_notes(notes_path, rows)
                raise
            rows.append(row)
            write_notes(notes_path, rows)
            print(f"   -> {row['result']}, valid={row['valid']}, {row['notes']}", flush=True)
            attempts += 1
    finally:
        cleanup()
        print(f"Done. Valid runs: nearest {valid('nearest')}, most-visible {valid('most-visible')}. "
              f"Notes: {notes_path}", flush=True)


if __name__ == "__main__":
    main()
