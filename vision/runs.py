"""Run named curve_camera configs one after another and collect their KPI lines (#25).

pixi run -e vision python vision/runs.py <set> [model] [--out results.csv]
  set: baseline (ground truth on the held-out variants), collect (dataset runs),
       eval (held-out variants with a learned model: mask:=learned + infer.py)

Each run: `ros2 launch ... sim.launch.py scenario:=curve_camera gui:=false` in the
humble distrobox, own ROS_DOMAIN_ID, log in logs/runs/<set>-<name>.log. A run is
stopped by the scenario's end (or a 120 s timeout); leftover processes are
reported, never pkill'ed by pattern.
"""

import argparse
import csv
import os
import re
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs" / "runs"
HELD_OUT = {  # name: launch args (speed 8 m/s unless set)
    "right": {"bend_deg": "-90.0"},
    "r15": {"radius": "15.0"},
    "r40": {"radius": "40.0"},
    "dashed": {"lines": "dashed"},
    "worn": {"lines": "worn"},
    "road": {"road_rgb": "0.5 0.45 0.38"},
}
TRAIN = {
    "r25": {"radius": str((80.0 - 40.0) / 1.5707963267948966)},
    "r20": {"radius": "20.0"},
}


def run_sets(model: str):
    if model == "baseline":
        return {**{f"train-{k}": v for k, v in TRAIN.items()}, **HELD_OUT}
    if model == "collect":  # 2 radii x 3 speeds x 5 seeds, perturbed
        return {
            f"{r}-v{v}-s{s}": {
                **a,
                "speed": v,
                "perturb": "1.0",
                "seed": str(s),
                "record_dir": f"data/lane/{r}-v{v}-s{s}",
            }
            for r, a in TRAIN.items()
            for v in ("6.0", "8.0", "10.0")
            for s in range(5)
        }
    return HELD_OUT


def box_env() -> dict:
    """This process's env without the pixi/RoboStack vision env, which would
    leak through distrobox into the box's ROS (its numpy, PYTHONPATH, ROS vars)."""
    drop = (
        "PYTHONPATH",
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "LD_LIBRARY_PATH",
        "COLCON_PREFIX_PATH",
    )
    env = {
        k: v
        for k, v in os.environ.items()
        if k not in drop and not k.startswith(("PIXI", "CONDA", "ROS_", "RMW_"))
    }
    env["PATH"] = ":".join(p for p in env["PATH"].split(":") if ".pixi" not in p)
    return env


def leftovers() -> list:
    out = subprocess.run(
        ["ps", "-eo", "pid,args"], capture_output=True, text=True
    ).stdout
    return [
        l
        for l in out.splitlines()
        if re.search(r"ign gazebo -r|lib/nmpc_driving/nmpc_node|vision/infer\.py", l)
    ]


def wait_clean(timeout=60.0):
    t0 = time.time()
    while leftovers() and time.time() - t0 < timeout:
        time.sleep(2)
    return leftovers()


def launch(name: str, args: dict, domain: int, log: Path, model: str | None):
    argv = " ".join(f"{k}:='{v}'" for k, v in args.items())
    mask = "mask:=learned" if model else ""
    cmd = (
        f"cd {ROOT} && source /opt/ros/humble/setup.bash && source install/setup.bash && "
        f"export ROS_DOMAIN_ID={domain} && timeout -s INT 120 ros2 launch nmpc_driving_gazebo "
        f"sim.launch.py scenario:=curve_camera gui:=false {mask} {argv}"
    )
    infer = None
    if model:
        infer = subprocess.Popen(
            [
                "timeout",
                "-s",
                "INT",
                "130",
                "pixi",
                "run",
                "-e",
                "vision",
                "python",
                str(ROOT / "vision" / "infer.py"),
                model,
            ],
            env={**os.environ, "ROS_DOMAIN_ID": str(domain)},
            stdout=open(log.with_suffix(".infer.log"), "w"),
            stderr=subprocess.STDOUT,
        )
    with open(log, "w") as fh:
        subprocess.run(
            ["distrobox", "enter", "humble", "--", "bash", "-c", cmd],
            stdout=fh,
            stderr=subprocess.STDOUT,
            env=box_env(),
        )
    if infer:
        infer.send_signal(2)
        infer.wait(timeout=30)


def kpi(log: Path) -> dict:
    text = log.read_text(errors="replace")
    m = re.search(r"KPI (.*)", text)
    row = (
        dict(kv.split("=", 1) for kv in m.group(1).split())
        if m
        else {"scenario": "no KPI"}
    )
    row["no_fit"] = str(text.count("no lane fit"))
    if lat := re.findall(r"LATENCY mean_ms=(\S+) p95_ms=(\S+)", text):
        row["latency_mean_ms"], row["latency_p95_ms"] = lat[-1]
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("set", choices=["baseline", "collect", "eval"])
    ap.add_argument("model", nargs="?", help="eval: threshold or a checkpoint path")
    ap.add_argument("--out", default=None)
    ap.add_argument("--only", default=None, help="regex on run names")
    a = ap.parse_args()
    if a.set == "eval" and not a.model:
        ap.error("eval needs a model")
    LOGS.mkdir(parents=True, exist_ok=True)
    runs = {
        k: v for k, v in run_sets(a.set).items() if not a.only or re.search(a.only, k)
    }
    out = Path(a.out or ROOT / "logs" / "runs" / f"{a.set}.csv")
    rows = []
    for i, (name, args) in enumerate(runs.items()):
        if left := wait_clean():
            raise SystemExit("leftover processes, stop them first:\n" + "\n".join(left))
        log = LOGS / f"{a.set}-{name}.log"
        print(f"[{i + 1}/{len(runs)}] {name} {args}", flush=True)
        launch(name, args, 110 + i % 50, log, a.model if a.set == "eval" else None)
        row = {"run": name, **kpi(log)}
        rows.append(row)
        print(
            "   ",
            {
                k: row.get(k)
                for k in (
                    "lateral_rms",
                    "lateral_max",
                    "heading_err_max",
                    "departures",
                    "latency_p95_ms",
                    "no_fit",
                    "rtf",
                )
            },
            flush=True,
        )
    keys = sorted({k for r in rows for k in r}, key=lambda k: (k != "run", k))
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {out}; leftovers: {wait_clean() or 'none'}")


if __name__ == "__main__":
    main()
