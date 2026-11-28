"""Run the frozen stage-6 matrix, preserving every attempt in a new directory.

Source ROS Humble, px4_msgs and install/setup.bash first. Build and run the
mathematical/node regressions before using this flight-only entry point.
Stages are intentionally separate: review diagnostics before the formal matrix.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import time

ROOT = Path(__file__).resolve().parents[1]
T12 = ("drop_position", "reset_position", "saturation", "envelope",
       "drop_thrust", "actuator_limit", "limited", "drop_torque", "held_thrust_authority")


def run(command, log, env=None):
    print("Starting " + log.stem, flush=True)
    started = time.time()
    with log.open("w") as stream:
        result = subprocess.run([str(x) for x in command], cwd=ROOT, env=env,
                                stdout=stream, stderr=subprocess.STDOUT)
    row = dict(command=[str(x) for x in command], exit_code=result.returncode,
               wall_seconds=time.time() - started)
    log.with_suffix(".result.json").write_text(json.dumps(row, indent=2) + "\n")
    print(f"Finished {log.stem}: exit {result.returncode}", flush=True)
    if result.returncode:
        raise RuntimeError(f"Failed; retain and inspect {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("stage", choices=("history", "t12", "diagnostic", "t13"))
    args = parser.parse_args()
    base = args.root.resolve() / args.stage
    base.mkdir(parents=True, exist_ok=False)
    build = args.build.resolve()
    if args.stage == "history":
        from analyze_x500_t12 import replay
        with tarfile.open(ROOT / "docs/evidence/t12/x500-dds.tar.gz") as archive:
            archive.extractall(base)
        expected = json.loads((ROOT / "docs/evidence/t12/metrics.json").read_text())
        actual = {case: replay(base / case) for case in expected}
        assert actual == expected, "Historical T12 metrics changed"
        (base / "metrics.json").write_text(json.dumps(actual, indent=2) + "\n")
        print("Historical T12: 7/7, metrics identical", flush=True)
    elif args.stage == "t12":
        cases = [(case, case, {}, None) for case in T12]
        cases += [("handover_" + handover, "drop_position", {"T12_HANDOVER_TEST": handover}, None)
                  for handover in ("drop", "reject", "late")]
        cases += [(case + "20", case, {"T12_STATUS_RATE_HZ": "20.0"}, None)
                  for case in ("drop_thrust", "drop_torque")]
        cases += [("hover_" + case, case, {}, "record_x500_hover.sh")
                  for case in ("hover", "yaw", "reject", "timeout")]
        for label, case, overrides, script in cases:
            env = os.environ.copy()
            # Do not inherit diagnostic overrides into the formal cases.
            for key in ("T12_HANDOVER_TEST", "T12_STATUS_RATE_HZ"):
                env.pop(key, None)
            env.update(overrides)
            command = [sys.executable, ROOT / "tools/run_x500_t12.py", build, case, base / label]
            if script:
                command += ["--record-script", script]
            run(command, base / (label + ".log"), env)
    else:
        command = [sys.executable, ROOT / "tools/record_x500_t13.py", build, base / "flights"]
        if args.stage == "diagnostic":
            command += ["--seeds", "1303", "1304"]
        run(command, base / "record.log")


if __name__ == "__main__":
    main()
