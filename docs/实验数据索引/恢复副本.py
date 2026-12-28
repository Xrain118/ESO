#!/usr/bin/env python3
"""在 WSL 中校验清理记录。指定 --export 后只向新目录导出，原路径保持不变。"""
import argparse
import csv
import hashlib
from contextlib import ExitStack
from pathlib import Path, PureWindowsPath
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
ARCHIVES = Path("/home/ubuntu/px4-hil-artifacts")
ABA_BUILD = ARCHIVES / ".build-m9-c2-k-baud-aba-20261225-1301"
USB_WORK = ARCHIVES / ".work-usb-ttl-offline-20261226-1217"
V6X = ARCHIVES / "m9-c2-k-timesync-v6x-20261226-1422"
LISTS = {"windows": "重复副本清理记录.csv", "tmp": "临时复算副本清理记录.csv"}


def checked(stream, output=None):
    h = hashlib.sha256()
    size = 0
    for block in iter(lambda: stream.read(1024 * 1024), b""):
        size += len(block)
        h.update(block)
        if output is not None:
            output.write(block)
    return size, h.hexdigest()


def records(args):
    for group, name in LISTS.items():
        if args.group and group != args.group:
            continue
        with (HERE / name).open(encoding="utf-8-sig", newline="") as f:
            table = csv.reader(f)
            next(table)
            for exp, old, size, sha, src, pack, member, packsha, date in table:
                if (args.date and date != args.date) or (args.experiment and exp != args.experiment):
                    continue
                if group == "windows":
                    tail = PureWindowsPath(old).relative_to(r"C:\Users\LENOVO\Downloads")
                elif Path(old).is_relative_to("/tmp"):
                    tail = Path(old).relative_to("/tmp")
                elif Path(old).is_relative_to(USB_WORK):
                    path = Path(old)
                    if path.parent not in (USB_WORK / "review", USB_WORK / "scan3"):
                        raise ValueError(f"不在复算范围内 {old}")
                    tail = Path(ARCHIVES.name) / path.relative_to(ARCHIVES)
                elif Path(old).is_relative_to(V6X / "rejected"):
                    path = Path(old)
                    if (exp != "M9-C2-K-TIMESYNC-V6X" or path.suffix not in (".a", ".o", ".obj")
                            or not any(path.is_relative_to(V6X / "rejected" / tree / "build")
                                       for tree in ("px4", "control"))
                            or Path(pack).name != "ESO-Recovery-V6X-20261226.zip"
                            or member != "by-sha256/" + sha):
                        raise ValueError(f"不在废弃构建的复核范围内 {old}")
                    tail = Path(ARCHIVES.name) / path.relative_to(ARCHIVES)
                else:
                    # 仅包括此次清单中的 ABA 归档解压和重复回放位置。
                    path = Path(old)
                    if exp != "M9-C2-K-baud-aba" or not any(
                            path.is_relative_to(ABA_BUILD / sub)
                            for sub in ("reopen", "archive-test/again", "repeated-fixture")):
                        raise ValueError(f"不在临时复核目录中 {old}")
                    tail = Path(ARCHIVES.name) / path.relative_to(ARCHIVES)
                dest = Path(group, *tail.parts)
                src, pack = Path(src), Path(pack)
                if (dest.is_absolute() or ".." in dest.parts or not tail.parts or
                        not src.resolve().is_relative_to(ARCHIVES) or
                        pack.resolve().parent != ARCHIVES or pack.suffix != ".zip"):
                    raise ValueError(f"路径不在本机实验范围内 {old}")
                yield dest, (int(size), sha), src, pack, member, packsha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--date", help="按清理日期筛选，例如 2026-12-26")
    parser.add_argument("--experiment", help="按实验编号筛选，例如 M9-C2-I")
    parser.add_argument("--group", choices=LISTS, help="windows 为下载目录，tmp 为临时复算、解压及废弃构建副本")
    parser.add_argument("--source", choices=["both", "wsl", "zip"], default="both",
                        help="默认同时检查原件和 ZIP。只剩一份时可选 wsl 或 zip")
    parser.add_argument("--export", type=Path, help="导出到尚不存在的新目录，默认仅校验")
    args = parser.parse_args()
    rows = list(records(args))
    if not rows or len({row[0] for row in rows}) != len(rows):
        parser.error("清单无匹配行或目标重复，请检查筛选条件")
    target = args.export
    if target is not None and (target.exists() or target.is_symlink()):
        parser.error("导出目录已存在，请使用新的目录名")
    total = 0
    with ExitStack() as stack:
        opened = {}
        for dest, expected, src, pack, member, packsha in rows:
            if args.source != "zip":
                with src.open("rb") as inp:
                    if checked(inp) != expected:
                        raise ValueError(f"原件不匹配 {src}")
            if args.source != "wsl":
                if pack not in opened:
                    with pack.open("rb") as inp:
                        digest = checked(inp)[1]
                    opened[pack] = (digest, stack.enter_context(ZipFile(pack)))
                digest, archive = opened[pack]
                if digest != packsha:
                    raise ValueError(f"归档不匹配 {pack}")
                with archive.open(member) as inp:
                    if checked(inp) != expected:
                        raise ValueError(f"包内文件不匹配 {member}")
            total += expected[0]
        if target is not None:
            target.mkdir(mode=0o700, exist_ok=False)
            for dest, expected, src, pack, member, _ in rows:
                out = target / dest
                out.parent.mkdir(parents=True, exist_ok=True)
                source = opened[pack][1].open(member) if args.source == "zip" else src.open("rb")
                with source as inp, out.open("xb") as output:
                    if checked(inp, output) != expected:
                        raise ValueError(f"导出时文件发生变化 {out}")
                with out.open("rb") as inp:
                    if checked(inp) != expected:
                        raise ValueError(f"导出文件复核失败 {out}")
    print(f"已核验 {len(rows):,} 个路径，共 {total:,} 字节。")
    if target is not None:
        print(f"已导出至 {target.resolve()}，未写回原路径。")


if __name__ == "__main__":
    main()
