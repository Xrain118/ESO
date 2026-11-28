"""Package official M5/T10 and M6/T11 recordings into docs/evidence/t10 and docs/evidence/t11
so a clean checkout can independently recompute all published metrics without external repos."""

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def make_deterministic_tar(source_dir: Path, archive_path: Path) -> str:
    archive_path.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(archive_path, "w:gz") as tar:
        for item in sorted(source_dir.rglob("*")):
            rel = item.relative_to(source_dir)
            info = tar.gettarinfo(str(item), arcname=str(rel))
            info.uid = info.gid = 0
            info.uname = info.gname = ""
            info.mtime = 0
            if item.is_file():
                with item.open("rb") as f:
                    tar.addfile(info, f)
            elif item.is_dir():
                tar.addfile(info)
    return sha256(archive_path)


def package_t10(px4_root: Path):
    src = ROOT / "log/t10_x500"
    dest = ROOT / "docs/evidence/t10"
    dest.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        stage = Path(tmp) / "t10"
        stage.mkdir()
        for name in (
            "phases.csv",
            "odometry.csv",
            "joints.csv",
            "motor_speed.csv",
            "dds_arrivals.csv",
            "capture.log",
            "node.log",
            "rosbag.log",
        ):
            shutil.copy2(src / name, stage / name)
        shutil.copytree(src / "dds", stage / "dds")
        shutil.copy2(ROOT / "config/shadow_x500.yaml", stage / "shadow_x500.yaml")
        for model_name in ("x500", "x500_base"):
            model_dir = stage / "models" / model_name
            model_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(
                px4_root / "Tools/simulation/gz/models" / model_name / "model.sdf",
                model_dir / "model.sdf",
            )
        recomputed = stage / "metrics.json"
        subprocess.run(
            [
                sys.executable,
                str(ROOT / "tools/analyze_x500_t10.py"),
                "--recording",
                str(stage),
                "--output",
                str(recomputed),
            ],
            check=True,
        )
        shutil.copy2(recomputed, dest / "metrics.json")
        archive_sha = make_deterministic_tar(stage, dest / "x500-t10.tar.gz")
        manifest = {
            "milestone": "M5/T10",
            "px4_commit": "54f0455ffcd755534539a7cf33a09a20bf71d29d",
            "px4_patch": {
                "path": "patches/px4-v1.16.2-pregme-dds.patch",
                "sha256": sha256(ROOT / "patches/px4-v1.16.2-pregme-dds.patch"),
            },
            "profile": {
                "path": "config/shadow_x500.yaml",
                "sha256": sha256(ROOT / "config/shadow_x500.yaml"),
                "watermark": "FIXTURE:shadow_x500_v1:84fdfb1ada13",
            },
            "archive": {
                "path": "docs/evidence/t10/x500-t10.tar.gz",
                "sha256": archive_sha,
            },
            "bag_sqlite_sha256": sha256(src / "dds/dds_0.db3"),
            "models_sha256": {
                "x500_model_sdf": sha256(stage / "models/x500/model.sdf"),
                "x500_base_model_sdf": sha256(stage / "models/x500_base/model.sdf"),
            },
        }
        (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def package_t11():
    src = ROOT / "log/t11_x500"
    dest = ROOT / "docs/evidence/t11"
    dest.mkdir(parents=True, exist_ok=True)
    summary = {
        "milestone": "M6/T11",
        "px4_commit": "54f0455ffcd755534539a7cf33a09a20bf71d29d",
        "patches": {
            "dds": {
                "path": "patches/px4-v1.16.2-pregme-dds.patch",
                "sha256": sha256(ROOT / "patches/px4-v1.16.2-pregme-dds.patch"),
            },
            "t11": {
                "path": "patches/px4-v1.16.2-t11-sitl.patch",
                "sha256": sha256(ROOT / "patches/px4-v1.16.2-t11-sitl.patch"),
            },
        },
        "cases": {},
    }
    for case in ("nominal", "mass_bias"):
        case_src = src / case
        with tempfile.TemporaryDirectory() as tmp:
            stage = Path(tmp) / case
            stage.mkdir()
            for name in ("metrics.json", "capture.log", "node.log", "rosbag.log"):
                shutil.copy2(case_src / name, stage / name)
            shutil.copytree(case_src / "dds", stage / "dds")
            if (case_src / "mass_bias.yaml").is_file():
                shutil.copy2(case_src / "mass_bias.yaml", stage / "mass_bias.yaml")
            else:
                shutil.copy2(ROOT / "config/bounded_x500.yaml", stage / "bounded_x500.yaml")
            out_json = subprocess.check_output(
                [sys.executable, str(ROOT / "tools/analyze_x500_t11.py"), str(stage)],
                text=True,
            )
            (stage / "replay.json").write_text(out_json, encoding="utf-8")
            archive_name = f"x500-t11-{case.replace('_', '-')}.tar.gz"
            archive_sha = make_deterministic_tar(stage, dest / archive_name)
            summary["cases"][case] = {
                "archive": f"docs/evidence/t11/{archive_name}",
                "archive_sha256": archive_sha,
                "bag_sqlite_sha256": sha256(case_src / "dds/dds_0.db3"),
                "px4_ulog_sha256": sha256(case_src / "px4.ulg"),
                "metrics": json.loads((case_src / "metrics.json").read_text(encoding="utf-8")),
                "replay": json.loads(out_json),
            }
    (dest / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    px4 = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/home/ubuntu/PX4-Autopilot")
    package_t10(px4)
    package_t11()
    print("Packaged T10 and T11 evidence into docs/evidence/t10 and docs/evidence/t11")
