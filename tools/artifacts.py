#!/usr/bin/env python3
"""List, verify, or restore external experiment archives without Git LFS."""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def checked_path(root, relative):
    path = root / relative
    if path.is_symlink() or not path.resolve().is_relative_to(root.resolve()):
        raise ValueError(f"Path escapes root or is a symbolic link: {path}")
    return path


def load_manifest(root):
    manifest = json.loads((root / "docs/artifact_manifest.json").read_text())
    if manifest.get("schema_version") != 1:
        raise ValueError("Unsupported artifact manifest schema")
    seen = set()
    for record in manifest["artifacts"]:
        name = record["path"]
        parts = PurePosixPath(name).parts
        if (not name.startswith(("docs/evidence/", "docs/maintenance/"))
                or ".." in parts or "\\" in name
                or PurePosixPath(name).as_posix() != name or name in seen):
            raise ValueError(f"Invalid or duplicate artifact path: {name}")
        if (not re.fullmatch(r"[0-9a-f]{64}", record["sha256"])
                or not isinstance(record["bytes"], int) or record["bytes"] < 0):
            raise ValueError(f"Invalid checksum or size: {name}")
        seen.add(name)
    return manifest


def verify(path, record):
    if not path.is_file():
        raise FileNotFoundError(f"Missing archive: {path}")
    if path.stat().st_size != record["bytes"] or sha256(path) != record["sha256"]:
        raise ValueError(f"Size or SHA-256 mismatch: {path}")


def restore(source_root, workspace, record):
    target = checked_path(workspace, record["path"])
    if target.exists():
        verify(target, record)  # Never replace a different local file.
        return "already verified"
    source = checked_path(source_root, record["path"])
    verify(source, record)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=target.parent, prefix=".artifact-", delete=False) as stream:
            temporary = Path(stream.name)
            with source.open("rb") as original:
                shutil.copyfileobj(original, stream)
        verify(temporary, record)
        # Publish only a fully verified copy; fail if another process created target.
        os.link(temporary, target)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return "restored"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("list", "verify", "restore"))
    parser.add_argument("--prefix", action="append", default=[],
                        help="Select an exact archive or directory path; repeatable")
    parser.add_argument("--all", action="store_true", help="Explicitly restore every archive")
    parser.add_argument("--source-root", type=Path,
                        help="Local archive store root (same docs/... layout as the manifest)")
    parser.add_argument("--location", choices=("storage", "workspace"), default="storage",
                        help="Location to check for verify (default: storage)")
    args = parser.parse_args(argv)
    if args.action == "restore" and not (args.prefix or args.all):
        parser.error("restore requires --prefix PATH or --all")
    if args.all and args.prefix:
        parser.error("--all and --prefix cannot be combined")
    try:
        manifest = load_manifest(ROOT)
        prefixes = [p.rstrip("/") for p in args.prefix]
        if any(not any(r["path"] == p or r["path"].startswith(p + "/")
                       for r in manifest["artifacts"]) for p in prefixes):
            raise ValueError("An archive prefix matched no files; use list to inspect paths")
        records = [r for r in manifest["artifacts"] if not prefixes or any(
            r["path"] == p or r["path"].startswith(p + "/") for p in prefixes)]
        source_root = args.source_root or Path(manifest["storage_root"])
        for record in records:
            if args.action == "list":
                print(f'{record["bytes"]:>12}  {record["sha256"]}  {record["path"]}')
            elif args.action == "verify":
                root = ROOT if args.location == "workspace" else source_root
                verify(checked_path(root, record["path"]), record)
            else:
                print(f'{restore(source_root, ROOT, record)}: {record["path"]}')
        print(f'{args.action}: {len(records)} archives, {sum(r["bytes"] for r in records)} bytes')
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"Artifact error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
