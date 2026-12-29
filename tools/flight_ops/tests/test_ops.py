"""No real systemctl, DDS, root, board, Git branches or devices."""

import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from tools import export_onboard
from tools.flight_ops import export, install

ROOT = install.ROOT
INSTALL = ROOT / "tools/flight_ops/install.py"


def cli(*args, ok=True, **kwargs):
    proc = subprocess.run(args, capture_output=True, text=True, **kwargs)
    assert (proc.returncode == 0) == ok, (args, proc.stdout, proc.stderr)
    return proc.stdout


def test_static():
    cli("python3", INSTALL, "--dry-run")
    unit = (ROOT / install.TEMPLATE).read_text().splitlines()
    assert {
        "Type=notify",
        "Restart=no",
        "StandardInput=null",
        "KillSignal=SIGTERM",
        "User=cat",
        "DevicePolicy=closed",
    } <= set(unit)
    assert not any(
        x.startswith(("[Install]", "BindsTo=", "Requires=", "Wants=", "PartOf="))
        or "/dev/tty" in x
        or "network.target" in x
        for x in unit
    )
    for name in (
        "tools/flight_ops/tests/test_ops.py",
        "tools/m9_e0/report.py",
        "tools/flight_recorder/test.py",
        "tools/flight_ops/log.db3",
        "flight_other.sh",
        "config/not_for_board.json",
    ):
        assert not export_onboard.allowed(name)


def test_stage_and_rollback(tmp_path):
    stage = tmp_path / "模拟板"
    args = ("python3", INSTALL, "--stage", stage)
    cli(*args, umask=0o077)
    current = stage / "opt/eso-flight/current"
    assert current.stat().st_mode & 0o005 == 0o005
    assert (current.parent / ".install.lock").stat().st_mode & 0o004
    assert (current / "revision.json").stat().st_mode & 0o004
    unit = stage / "etc/systemd/system" / install.NAME
    assert unit.samefile(current / install.TEMPLATE)
    assert list(unit.parent.iterdir()) == [unit]
    original = current.resolve()
    cli(*args)
    second = current.resolve()
    assert original != second
    cli(*args, "--rollback", original.name)
    assert current.resolve() == original
    (second / "flight_start.sh").write_bytes(b"")
    cli(*args, "--rollback", second.name, ok=False)
    cli(*args, "--rollback", "../", ok=False)
    assert current.resolve() == original
    unit.unlink()
    unit.write_text("original")
    cli(*args, ok=False)
    assert unit.read_text() == "original"


def test_wrappers(tmp_path):
    # Redirect both privileged commands before running any wrapper.
    kit = tmp_path / "kit" / "current"
    kit.mkdir(parents=True)
    (kit.parent / ".install.lock").touch()
    for action in ("start", "status", "stop", "check"):
        script = f"flight_{action}.sh"
        path = kit / script
        path.write_text((ROOT / script).read_text().replace("/opt/eso-flight", str(kit.parent)))
        path.chmod(0o755)
    ops = kit / "tools/flight_ops"
    ops.mkdir(parents=True)
    (ops / "install.py").write_text("import sys\nassert sys.argv[1:] == ['--check-installed']\n")
    (ops / "run.sh").write_text('echo "$@" >> "$TRACE"\n')
    (kit / "sudo").write_text('#!/bin/bash\nexec "$@"\n')
    (kit / "systemctl").write_text(
        """#!/bin/bash
[[ "${!#}" == eso-flight-recorder.service ]] || exit 1
case "$1" in
  show) if [[ "$3" == Result ]]; then echo success; else cat "$STATE"; fi ;;
  start) echo active > "$STATE"; echo start >> "$TRACE" ;;
  stop) echo inactive > "$STATE"; echo stop >> "$TRACE" ;;
  is-active) grep -qx active "$STATE" ;;
  --no-pager) cat "$STATE" ;;
  *) exit 1 ;;
esac
"""
    )
    for name in ("sudo", "systemctl"):
        (kit / name).chmod(0o755)
    trace = kit / "trace"
    state = kit / "state"
    state.write_text("inactive\n")
    env = dict(os.environ, PATH=f"{kit}:/bin", TRACE=str(trace), STATE=str(state))

    def run(action, *args, ok=True):
        return cli(kit / f"flight_{action}.sh", *args, env=env, cwd=tmp_path, ok=ok)

    with (kit.parent / ".install.lock").open("r") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        run("start", ok=False)
    run("start")
    run("start", ok=False)
    assert "active" in run("status")
    run("stop")
    run("stop", ok=False)
    run("check", kit)
    assert trace.read_text().splitlines() == [
        "start",
        "status",
        "status",
        "stop",
        "check",
        f"check {kit}",
    ]


def test_export(tmp_path):
    cfg = dict(root=str(tmp_path / "试飞"), aircraft_id="机号", min_free_bytes=1)
    root = Path(cfg["root"])
    src = root / cfg["aircraft_id"] / "记录 1"
    src.mkdir(parents=True)
    data = src / "原始.db3"
    data.write_bytes(b"evidence")
    target = tmp_path / "归档"
    lock = root / ".lock"
    with lock.open("wb") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        with pytest.raises(BlockingIOError):
            export.export(src, target, cfg, True)
    with pytest.raises(ValueError):
        export.export(src, src / "bad", cfg, True)
    with pytest.raises(ValueError):
        export.export(src, target, {**cfg, "min_free_bytes": 10**18}, True)
    export.export(src, target, cfg, True)
    with pytest.raises(FileExistsError):
        export.export(src, target, cfg, True)
    assert json.loads((target / "EXPORT.json").read_text())["incomplete"]
    cli("python3", ROOT / "tools/flight_ops/export.py", "--verify", target)
    (target / src.name / data.name).write_bytes(b"tampered")
    with pytest.raises(ValueError):
        export.verify(target)
    (src / "link").symlink_to(data)
    with pytest.raises(ValueError):
        export.export(src, tmp_path / "refuse", cfg, True)
    assert data.read_bytes() == b"evidence"


def staged_tree(work, out):
    """Use Git blobs from a private index and a tree, no commit or branch mutation."""
    work.mkdir()
    cli("git", "-C", work, "init", "-q")
    names = cli("git", "-C", ROOT, "ls-files", "src", "config", "tools/onboard").splitlines()
    for name in set(names) | set(install.FILES):
        (work / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / name, work / name)
    cli("git", "-C", work, "add", ".")
    tree = cli("git", "-C", work, "write-tree").strip()
    git = export_onboard.git

    def read(*args, **kwargs):
        if args[0] == "rev-parse":
            return tree.encode()
        return git(*args, cwd=work)

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(export_onboard, "git", read)
        export_onboard.export(out, "snapshot")


def test_export_onboard_tree(tmp_path):
    output = tmp_path / "deployment"
    staged_tree(tmp_path / "index", output)
    cli("git", "-C", output, "init", "-q")
    cli("git", "-C", output, "add", ".")
    files = set(cli("git", "-C", output, "ls-files").splitlines())
    assert export_onboard.FLIGHT <= files
    assert all(export_onboard.allowed(name) for name in files)
    cli("python3", output / "tools/flight_ops/install.py", "--dry-run")
    cli("python3", output / "tools/flight_ops/install.py", "--stage", tmp_path / "stage")
    assert "flight_recorder.json" in (output / "src/eso_bringup/CMakeLists.txt").read_text()


def test_bundle(tmp_path):
    from tools.flight_ops.bundle import bundle
    import tarfile

    folder = tmp_path / "候选包"
    bundle(folder)
    cli("sha256sum", "-c", "SHA256SUMS.txt", cwd=folder)
    with tarfile.open(folder / "M9-E0-recorder.tar.gz") as stream:
        assert {m.name for m in stream if m.isfile()} == {
            "M9-E0/" + name for name in [*install.FILES, "revision.json"]
        }
    cli("tar", "-xzf", folder / "M9-E0-recorder.tar.gz", "-C", tmp_path)
    stage = tmp_path / "模拟根"
    cli("python3", "-I", tmp_path / "M9-E0/tools/flight_ops/install.py", "--stage", stage)
    assert (stage / "opt/eso-flight/current/revision.json").read_bytes() == (
        tmp_path / "M9-E0/revision.json"
    ).read_bytes()
    with pytest.raises(FileExistsError):
        bundle(folder)
