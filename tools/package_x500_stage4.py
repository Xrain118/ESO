"""Package qualified stage-4 T12 flights without overwriting historical evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import tarfile

from analyze_x500_t12 import replay, read_bag


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    cases = {"thrust100": ("qualified_thrust100", "drop_thrust"),
             "torque20": ("qualified_torque20", "drop_torque"),
             "thrust20": ("qualified_thrust20", "drop_thrust"),
             "position100": ("qualified_position100", "drop_position")}
    metrics = {"baseline_commit": "5b40c51", "scope": "stage4 input timing only; ground admission retained",
               "flights": {}, "archive_sha256": {}, "validation": {}}
    manifest_hashes = set()
    firmware_hashes = set()
    archive = args.output / "x500-stage4.tar.gz"
    with tarfile.open(archive, "w:gz", compresslevel=3) as tar:
        for label, (folder, case) in cases.items():
            base = args.root / folder
            directory = base / case
            result = replay(directory, require_recovery=True)
            manifest = json.loads((base / "build_manifest.json").read_text())
            manifest_hashes.add(manifest["node_binary_sha256"])
            firmware_hashes.add(manifest["firmware_binary_sha256"])
            result["node_binary_sha256"] = manifest["node_binary_sha256"]
            result["firmware_binary_sha256"] = manifest["firmware_binary_sha256"]
            result["profile_sha256"] = digest(directory / "profile.yaml")
            result["ulog_sha256"] = digest(directory / "px4.ulg")
            data = read_bag(next((directory / "dds").glob("*.db3")))
            commands = [r.timestamp_sample for r in data["/eso/pregme/full_pairing"] if r.sent]
            result["control_rate_per_sim_s"] = (len(commands) - 1) * 1e6 / (commands[-1] - commands[0])
            result["active_status_frames"] = sum(r.output_enabled for r in data["/eso/pregme/status"])
            metrics["flights"][label] = result
            for name in ("build_manifest.json", "source.patch", "firmware.log", "case.log"):
                tar.add(base / name, arcname=f"{label}/{name}")
            for name in ("flight.json", "profile.yaml", "px4_params.txt", "node.log", "probe.log",
                         "truth.npz", "ulog_params.json", "px4.ulg", "replay.json", "dds"):
                tar.add(directory / name, arcname=f"{label}/{name}")
    assert len(manifest_hashes) == len(firmware_hashes) == 1, "Mixed runtime binaries"
    rates = [metrics["flights"][k]["control_rate_per_sim_s"] for k in ("thrust100", "thrust20")]
    assert max(rates) / min(rates) < 1.02, rates
    metrics["diagnostic_rate_control_difference_fraction"] = max(rates) / min(rates) - 1
    metrics["archive_sha256"][archive.name] = digest(archive)
    (args.output / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()