"""Archive each seed's ROS bags and extract timestamped PX4 truth from flight ULogs."""

import argparse
import json
import tarfile
from pathlib import Path

import numpy as np
from pyulog import ULog

from x500_t13_scenario import CASES, digest

TOPICS = {
    "position": ("vehicle_local_position_groundtruth", ["x", "y", "z", "vx", "vy", "vz"]),
    "attitude": ("vehicle_attitude_groundtruth", [f"q[{i}]" for i in range(4)]),
    "rate": ("vehicle_angular_velocity_groundtruth", [f"xyz[{i}]" for i in range(3)]),
}


def extract(directory, source=None):
    logs = [source] if source is not None else list((directory / "px4/log").rglob("*.ulg"))
    if len(logs) != 1:
        raise ValueError(f"Expected one PX4 log under {directory}, found {logs}")
    source = logs[0]
    ulog = ULog(str(source), message_name_filter_list=[t for t, _ in TOPICS.values()])
    arrays = {}
    for name, (topic, fields) in TOPICS.items():
        data = ulog.get_dataset(topic).data
        arrays[name + "_us"] = data["timestamp_sample"]
        arrays[name] = np.column_stack([data[field] for field in fields])
    np.savez_compressed(directory / "truth.npz", **arrays)
    names = [f"CA_R{i}_SLEW" for i in range(4)]
    params = dict(
        initial={n: float(ulog.initial_parameters[n]) for n in names},
        changes=[[int(t), n, float(v)] for t, n, v in ulog.changed_parameters if n in names],
        geometry={
            f"CA_ROTOR{i}_{key}": float(ulog.initial_parameters[f"CA_ROTOR{i}_{key}"])
            for i in range(4)
            for key in ("PX", "PY", "KM", "CT")
        },
        ulog_dropout_durations_ms=[int(row.duration) for row in ulog.dropouts],
        source_ulg_sha256=digest(source),
    )
    (directory / "ulog_params.json").write_text(json.dumps(params, indent=2) + "\n")


def package(data, out, seeds, modes, label=None):
    out.mkdir(parents=True, exist_ok=True)
    for seed in seeds:
        prefix = label + "-" if label else ""
        path = out / f"x500-{prefix}{seed}.tar.gz"
        # Validate every member before creating the archive. Retain directory structure
        # so extracted evidence is also a valid input to the offline analyzer.
        files = []
        for mode in modes:
            directory = data / str(seed) / str(mode)
            extract(directory)
            files += [
                directory / n
                for n in (
                    "manifest.json",
                    "flight.json",
                    "px4_params.txt",
                    "profile.yaml",
                    "node.log",
                    "truth.npz",
                    "ulog_params.json",
                    "dds/metadata.yaml",
                    "dds/dds_0.db3",
                )
            ]
        with tarfile.open(path.with_suffix(".tmp"), "w:gz", compresslevel=6) as archive:
            for f in files:
                archive.add(f, arcname=Path(label or "") / f.relative_to(data), recursive=False)
        path.with_suffix(".tmp").replace(path)
        print(path, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", nargs="+", type=int, choices=CASES, default=list(CASES))
    parser.add_argument("--modes", nargs="+", type=int, choices=range(4), default=list(range(4)))
    parser.add_argument(
        "--label",
        choices=("short-loss", "fixture-pilot"),
        help="keep supplementary flights outside the primary matrix",
    )
    args = parser.parse_args()
    package(args.data, args.out, args.seeds, args.modes, args.label)
