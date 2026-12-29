"""Host only: make a reviewable recorder-only candidate from the current checkout."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile

from tools.flight_ops import install


def bundle(out):
    out.mkdir(parents=True, exist_ok=False)
    target = out / "M9-E0-recorder.tar.gz"
    hashes = install.validate(install.ROOT)
    revision = install.revision(hashes)
    with tempfile.TemporaryDirectory() as scratch:
        root = Path(scratch) / "M9-E0"
        for name in hashes:
            dest = root / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(install.ROOT / name, dest)
        (root / "revision.json").write_text(
            json.dumps(revision, ensure_ascii=False, indent=2) + "\n"
        )
        install.validate(root, installed=True)
        # Validate the actual isolated kit, without touching the system manager.
        subprocess.run(
            ["python3", "-B", root / "tools/flight_ops/install.py", "--dry-run"], check=True
        )
        with tarfile.open(target, "x:gz") as stream:
            stream.add(root, arcname="M9-E0")
    line = f"{install.digest(target)}  {target.name}\n"
    (out / "SHA256SUMS.txt").write_text(line)
    print(line, end="")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="全新输出目录")
    bundle(parser.parse_args().out)
