"""Run one isolated T12 x500 case. Requires ROS, px4_msgs, pymavlink and pyulog."""

import argparse
from contextlib import ExitStack
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from record_x500_t13 import stop


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("case")
    parser.add_argument("output", type=Path)
    parser.add_argument("--record-script", default="record_x500_t12.sh")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[1]
    build = args.build.resolve()
    base = args.output.resolve()
    for package in ("pymavlink", "pyulog", "rclpy"):
        if importlib.util.find_spec(package) is None:
            raise RuntimeError(f"Missing {package}; load the flight environment before launching")
    base.mkdir(parents=True, exist_ok=False)
    work = base / "px4"
    work.mkdir()
    source_files = [p for folder in ("src", "config", "tools") for p in (repo / folder).rglob("*")
                    if p.is_file() and p.suffix in (".cpp", ".hpp", ".msg", ".yaml", ".py", ".sh", ".txt")]
    node = repo / "install/pregme_control/lib/pregme_control/pregme_control_node"
    manifest = {"baseline_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                "node_binary_sha256": digest(node), "firmware_binary_sha256": digest(build / "bin/px4"),
                "source_sha256": {str(p.relative_to(repo)): digest(p) for p in sorted(source_files)}}
    (base / "build_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    patch = subprocess.check_output(["git", "diff", "HEAD", "--", "src", "config", "tools"], cwd=repo)
    untracked = subprocess.check_output(["git", "ls-files", "--others", "--exclude-standard",
                                        "-z", "--", "src", "config", "tools"], cwd=repo)
    for name in untracked.split(b"\0"):
        if name:
            diff = subprocess.run(["git", "diff", "--no-index", "--", "/dev/null", os.fsdecode(name)],
                                  cwd=repo, stdout=subprocess.PIPE, check=False)
            if diff.returncode not in (0, 1):
                raise RuntimeError(f"Cannot snapshot untracked source: {name!r}")
            patch += diff.stdout
    (base / "source.patch").write_bytes(patch)
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID="79", PX4_UXRCE_DDS_PORT="8899", HEADLESS="1",
               GZ_PARTITION="pregme_t12_" + str(os.getpid()), PX4_SIM_MODEL="gz_x500",
               PX4_GZ_STANDALONE="1", PX4_GZ_MODEL_POSE="0,0,0", PX4_PARAM_CA_PGM_PAIR="1",
               PX4_PARAM_UXRCE_DDS_SYNCT="0", PX4_PARAM_COM_OBL_RC_ACT="4", PX4_PARAM_COM_OF_LOSS_T="0.5",
               PX4_PARAM_COM_RC_IN_MODE="4", OPENBLAS_NUM_THREADS="1")
    exported = subprocess.check_output(["bash", "-c", 'source "$1"; env -0', "gazebo", build / "rootfs/gz_env.sh"], env=env)
    env.update(dict(item.decode().split("=", 1) for item in exported.split(b"\0") if item))
    with ExitStack() as stack:
        processes = []

        def launch(name, command):
            output = stack.enter_context((base / (name + ".log")).open("w"))
            proc = subprocess.Popen(command, cwd=repo, env=env, stdout=output,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop, proc, signal.SIGTERM)
            processes.append((name, proc))
            return proc

        world = Path(env["PX4_GZ_WORLDS"]) / "default.sdf"
        launch("gazebo", ["gz", "sim", "-v", "3", "-r", "-s", "--seed", "1202", world])
        launch("agent", ["MicroXRCEAgent", "udp4", "-p", "8899"])
        launch("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
        launch("gcs", [sys.executable, repo / "tools/record_x500_t13.py", "--gcs"])
        launch("firmware", [build / "bin/px4", "-d", "-w", work, build / "etc"])
        for _ in range(60):
            exited = [name for name, proc in processes if proc.poll() is not None]
            if exited:
                raise RuntimeError(f"Startup processes exited: {exited}; see {base}")
            if "Ready for takeoff" in (base / "firmware.log").read_text(errors="replace"):
                break
            time.sleep(1)
        else:
            raise RuntimeError(f"PX4 not ready; see {base}")
        proc = launch("case", ["bash", repo / "tools" / args.record_script, build, args.case, base / args.case])
        result = proc.wait(timeout=180)
        print(f"{base.name}: exit {result}", flush=True)
        return result


if __name__ == "__main__":
    raise SystemExit(main())
