#!/usr/bin/env python3
"""Copy a quiescent session into a new directory and independently verify all bytes."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
INDEX = "EXPORT.json"


def inventory(root):
    for path in sorted(root.rglob("*")):
        if path.is_symlink() or not (path.is_file() or path.is_dir()):
            raise ValueError(f"禁止链接或特殊文件 {path}")
        if path.is_file():
            yield path.relative_to(root)


def sha256(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def verify(dest):
    index = dest / INDEX
    if index.is_symlink() or not index.is_file():
        raise ValueError("无导出索引，可能复制未完成")
    data = json.loads(index.read_text())
    expected = data["sha256"]
    found = {str(name): sha256(dest / name) for name in inventory(dest) if name != Path(INDEX)}
    if not found or found != expected:
        raise ValueError("导出目录内容与 SHA-256 清单不符")
    print(
        f"{len(found)} 个文件传输校验通过。"
        + ("残缺证据副本，未通过录包验收。" if data["incomplete"] else "原件通过录包检查。")
    )


def export(session, dest, cfg, incomplete):
    root = Path(cfg["root"]).resolve()
    session = session.resolve(strict=True)
    dest = dest.resolve()
    if (
        not session.is_dir()
        or session.parent != root / cfg["aircraft_id"]
        or dest.is_relative_to(root)
    ):
        raise ValueError("请指定本机机体目录下的会话，目标须在数据根目录外")
    # Mutually exclusive with the recorder even when invoked from a different login.
    with (root / ".lock").open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        if not incomplete:
            subprocess.run(
                ["/bin/bash", ROOT / "tools/flight_ops/run.sh", "check", session], check=True
            )
        names = list(inventory(session))
        if not names:
            raise ValueError("空会话")
        reserve = cfg["min_free_bytes"] if dest.parent.stat().st_dev == root.stat().st_dev else 0
        if shutil.disk_usage(dest.parent).free < reserve + sum(
            (session / n).stat().st_size for n in names
        ):
            raise ValueError("导出目标剩余容量不足")
        dest.mkdir(mode=0o700)
        for directory in sorted(session.rglob("*")):
            if directory.is_dir() and not directory.is_symlink():
                (dest / session.name / directory.relative_to(session)).mkdir(
                    parents=True, exist_ok=True
                )
        hashes = {}
        for name in names:
            source = session / name
            target = dest / session.name / name
            target.parent.mkdir(parents=True, exist_ok=True)
            hashes[str(target.relative_to(dest))] = sha256(source)
            with source.open("rb") as stream, target.open("xb") as out:
                shutil.copyfileobj(stream, out, 1024 * 1024)
                out.flush()
                os.fsync(out.fileno())
        with (dest / INDEX).open("x") as out:
            json.dump(dict(incomplete=incomplete, sha256=hashes), out, indent=2, ensure_ascii=False)
            out.flush()
            os.fsync(out.fileno())
        verify(dest)
        print(dest / session.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="会话目录，--verify 时为导出目录")
    parser.add_argument("destination", type=Path, nargs="?", help="尚不存在的导出目录")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--incomplete", action="store_true", help="保全残缺原件，跳过录包验收")
    group.add_argument("--verify", action="store_true", help="主机端仅验证传输，不依赖 ROS")
    args = parser.parse_args()
    if args.verify and not args.destination:
        verify(args.source)
    elif args.destination and not args.verify:
        config = json.loads((ROOT / "config/flight_recorder.json").read_text())
        export(args.source, args.destination, config, args.incomplete)
    else:
        parser.error("导出用 SESSION NEW_DIR [--incomplete]，主机验证用 --verify DIR")


if __name__ == "__main__":
    try:
        main()
    except BlockingIOError as exc:
        raise SystemExit("录包锁被占用，禁止并发导出") from exc
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"导出或校验失败 {exc}") from exc
