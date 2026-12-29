#!/usr/bin/env python3
"""Install just the E0 recorder. No enabling, starting or stopping any service."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import uuid

ROOT = Path(__file__).resolve().parents[2]
NAME = "eso-flight-recorder.service"
TEMPLATE = Path("tools/flight_ops") / NAME
BASE = Path("/opt/eso-flight")
UNIT = Path("/etc/systemd/system") / NAME
FILES = (ROOT / "tools/flight_ops/files.txt").read_text().splitlines()
# M9-C2-K-M0-SEAL results/post-final.json. Read only in the explicit board audit.
SEAL = {
    "/home/cat/ESO-onboard-v118/install/eso_bringup/share/eso_bringup/config/px4_v118_readonly.yaml": "2d381ccc2d8e4c16806836497b0fb7e678280d972c6b92d2dd7ba523ca40e4d1",
    "/home/cat/opt/micro-xrce-dds-agent-2.4.3/bin/MicroXRCEAgent": "505efb0c50dc42373405fd62fde387fd96d9de0c12b7db2ebf576f63db9ff9d2",
    "/etc/systemd/system/eso-xrce-agent.service": "4834998858317d24ac179c8803a7c07097081b44015a9881bded17a8dfb22538",
    "/etc/systemd/system/eso-onboard.service": "bbf4993d6a803db645e5d8746d6d2f31fb7b532c26302a0767fa39fa8c96c7c2",
    "/etc/systemd/system/eso-onboard.service.d/v118.conf": "44fb0e9f53aebeb0d470c9e9fff71ed91bb071a3ff8e191ff32685f3420cefea",
    "/home/cat/ESO-onboard-v118/install/pregme_control/lib/pregme_control/pregme_control_node": "c19587d957bbba4b777d106d9b296fbe610f605df03d48ea11ff080ca0f2b722",
}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate(root, installed=False):
    hashes = {}
    for name in FILES:
        path = root / name
        require(
            name
            and not Path(name).is_absolute()
            and ".." not in Path(name).parts
            and path.is_file()
            and path.resolve() == root / name,
            f"缺失或不安全 {name}",
        )
        hashes[name] = digest(path)
        if name.endswith(".py"):
            compile(path.read_bytes(), str(path), "exec")
        if name.endswith(".sh"):
            subprocess.run(["/bin/bash", "-n", path], check=True)
            require(os.access(path, os.X_OK), f"脚本缺少执行权限 {name}")
    cfg = json.loads((root / "config/flight_recorder.json").read_text())
    require(
        cfg["source"] == "board" and cfg["mode"] == 0 and cfg["enable_control_output"] is False,
        "必须为板端只读 Mode 0",
    )
    require(Path(cfg["root"]).is_absolute() and cfg["min_free_bytes"] > 0, "存储配置错误")
    if installed:
        rev = json.loads((root / "revision.json").read_text())
        require(hashes == rev["files_sha256"], "安装内容与版本清单不一致")
    return hashes


def revision(hashes):
    def git(*args):
        # The checkout may belong to the unprivileged invoking user.
        prefix = (
            ["runuser", "-u", os.environ["SUDO_USER"], "--"]
            if (os.geteuid() == 0 and os.getenv("SUDO_USER"))
            else []
        )
        try:
            return subprocess.check_output(
                [*prefix, "git", "--no-optional-locks", "-C", ROOT, *args],
                text=True,
                stderr=subprocess.DEVNULL,
            ).strip()
        except (OSError, subprocess.CalledProcessError):
            return None

    bundle = ROOT / "revision.json"
    if bundle.is_file() and not bundle.is_symlink():
        previous = json.loads(bundle.read_text())
        if previous["files_sha256"] == hashes:
            return previous
        return dict(
            head=previous.get("head"),
            branch=previous.get("branch"),
            status="modified after packaging",
            bundle_files_sha256=previous["files_sha256"],
            files_sha256=hashes,
        )
    readme = ROOT / "README.md"
    source = (
        re.search(r"导出自研发提交.*?([0-9a-f]{40})", readme.read_text())
        if readme.exists()
        else None
    )
    return dict(
        head=git("rev-parse", "HEAD"),
        branch=git("branch", "--show-current"),
        status=git("status", "--porcelain", "--untracked-files=all"),
        source_commit=source[1] if source else None,
        files_sha256=hashes,
    )


def properties(unit):
    keys = "LoadState,ActiveState,NeedDaemonReload,DropInPaths,FragmentPath,UnitFileState"
    proc = subprocess.run(
        ["systemctl", "show", "-p", keys, unit], text=True, stdout=subprocess.PIPE, check=False
    )
    state = dict(line.split("=", 1) for line in proc.stdout.splitlines())
    if proc.returncode != 4 or state.get("LoadState") != "not-found":
        proc.check_returncode()
    return state


def check_installed(board=False):
    expected = (BASE / "current" / TEMPLATE).resolve(strict=True)
    require(UNIT.resolve(strict=True) == expected, "录包服务路径不符")
    validate((BASE / "current").resolve(), installed=True)
    state = properties(NAME)
    require(
        state["LoadState"] == "loaded"
        and state["NeedDaemonReload"] == "no"
        and state["UnitFileState"] in ("linked", "static")
        and not state["DropInPaths"]
        and Path(state["FragmentPath"]).resolve() == expected,
        "非预期服务、覆盖或自启配置",
    )
    if board:
        for name, expected_hash in SEAL.items():
            require(digest(Path(name)) == expected_hash, f"与封板摘要不符 {name}")
        for name in ("eso-xrce-agent.service", "eso-onboard.service"):
            values = properties(name)
            drop = (
                "/etc/systemd/system/eso-onboard.service.d/v118.conf"
                if name == "eso-onboard.service"
                else ""
            )
            require(
                values["ActiveState"] == "active"
                and values["UnitFileState"] == "enabled"
                and values["NeedDaemonReload"] == "no"
                and values["DropInPaths"] == drop,
                f"请核查原服务状态 {name}",
            )
        subprocess.run(
            ["/bin/bash", "tools/flight_ops/run.sh", "preflight"], cwd=BASE / "current", check=True
        )
    print("录包版本及服务配置核对完成" + ("，封板文件及预检通过" if board else ""))


def install(stage, rollback):
    live = stage is None
    if live:
        require(os.geteuid() == 0, "--apply 需要 sudo")
        stage = Path("/")
    else:
        stage = stage.resolve()
        require(stage != Path("/") and os.geteuid() != 0, "模拟根须在普通用户临时目录")
    base = stage / BASE.relative_to("/")
    unit = stage / UNIT.relative_to("/")
    current = base / "current"
    releases = base / "releases"
    for directory in (unit.parent, releases):
        require(directory.resolve() == directory, f"拒绝链接目录 {directory}")
        directory.mkdir(parents=True, exist_ok=True)
    with (base / ".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if live:
            state = properties(NAME)
            require(
                state["ActiveState"] in ("inactive", "failed") and not state["DropInPaths"],
                "先停录并检查覆盖项，禁止热更新",
            )
            if state["LoadState"] != "not-found":
                require(
                    unit.is_symlink() and Path(state["FragmentPath"]).resolve() == unit.resolve(),
                    "已存在其他同名服务",
                )
        target = Path(os.path.relpath(current / TEMPLATE, unit.parent))
        if unit.is_symlink() or unit.exists():
            require(unit.is_symlink() and unit.readlink() == target, "拒绝覆盖未托管的同名服务")
        previous = None
        if current.is_symlink() or current.exists():
            require(current.is_symlink() and current.resolve().parent == releases, "current 异常")
            previous = current.resolve().name
        release_id = rollback or uuid.uuid4().hex
        require(re.fullmatch("[0-9a-f]{32}", release_id), "错误版本号")
        output = releases / release_id
        if not rollback:
            hashes = validate(ROOT)
            output.mkdir()
            for name in FILES:
                dest = output / name
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes((ROOT / name).read_bytes())
                dest.chmod(0o755 if name.endswith(".sh") else 0o644)
            (output / "revision.json").write_text(
                json.dumps(revision(hashes), indent=2, ensure_ascii=False) + "\n"
            )
        validate(output, installed=True)
        subprocess.run(["systemd-analyze", "verify", output / TEMPLATE], check=True)
        print(f"previous={previous} release={release_id}", flush=True)
        link = base / (".current-" + uuid.uuid4().hex)
        link.symlink_to(Path("releases") / release_id)
        if not unit.is_symlink():
            unit.symlink_to(target)
        link.replace(current)
        if live:
            subprocess.run(["systemctl", "daemon-reload"], check=True)
            check_installed()
    print(f"{current} 已切换，未启动服务")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    for name in ("dry-run", "check-installed", "board-check", "apply"):
        modes.add_argument("--" + name, action="store_true")
    modes.add_argument("--stage", type=Path, help="普通用户安装到隔离根，不调用 systemctl")
    parser.add_argument("--rollback", metavar="RELEASE_ID")
    args = parser.parse_args()
    if args.rollback is not None and (not args.rollback or not (args.apply or args.stage)):
        parser.error("--rollback 仅适用于 --apply 或 --stage")
    if args.dry_run:
        hashes = validate(ROOT)
        subprocess.run(["systemd-analyze", "verify", ROOT / TEMPLATE], check=True)
        print(f"仅预演 {len(hashes)} 个文件 → {BASE}/releases/<UUID>，{UNIT} → current/{TEMPLATE}")
        print("实际安装只执行 daemon-reload。未检查板端 ROS 环境、封板状态和存储。")
    elif args.board_check or args.check_installed:
        check_installed(args.board_check)
    else:
        os.umask(0o022)
        install(args.stage, args.rollback)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"检查或安装失败 {exc}") from exc
