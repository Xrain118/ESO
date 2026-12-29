#!/usr/bin/env python3
"""Export committed onboard inputs into a new directory or a clean deployment checkout."""
import argparse
from pathlib import Path, PurePosixPath
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FLIGHT = frozenset((ROOT / "tools/flight_ops/files.txt").read_text().splitlines())
PACKAGES = {"eso_bringup", "eso_interfaces", "pregme_control", "pregme_core"}


def git(*args, cwd=ROOT):
    return subprocess.check_output(["git", "-C", str(cwd), *args])


def allowed(path):
    parts = PurePosixPath(path).parts
    if path in (
        "src/eso_bringup/.gitattributes",
        "src/eso_bringup/deploy/eso-onboard.service.d/v118.conf",
        "src/eso_bringup/deploy/rk3588-lubancat-uart0-dma-names-overlay.dts",
    ):
        return True
    if path in FLIGHT:
        return True
    if path in ("README.md", ".gitignore", "config/onboard_default.yaml",
                "config/px4_v118_readonly.yaml"):
        return True
    if len(parts) < 3 or parts[0] != "src" or parts[1] not in PACKAGES:
        return False
    if len(parts) == 3:
        return parts[2] in ("CMakeLists.txt", "package.xml")
    if parts[2] in ("src", "include"):
        return Path(path).suffix in (".cpp", ".hpp", ".h")
    return ((parts[1] == "eso_interfaces" and parts[2] == "msg" and path.endswith(".msg"))
            or (parts[1] == "eso_bringup" and parts[2] == "launch" and path.endswith(".launch.py"))
            or (parts[1] == "eso_bringup" and parts[2] == "deploy" and path.endswith(".service")))


def payload(revision):
    commit = git("rev-parse", "--verify", revision + "^{commit}").decode().strip()
    files = {}
    for entry in git("ls-tree", "-r", "-z", commit).split(b"\0"):
        if not entry:
            continue
        meta, raw_path = entry.split(b"\t", 1)
        name = raw_path.decode()
        if name in ("README.md", ".gitignore") or not allowed(name):
            continue
        mode, kind, oid = meta.split()
        if kind != b"blob" or mode not in (b"100644", b"100755"):
            raise ValueError(f"Unexpected source mode: {name}")
        files[name] = git("cat-file", "blob", oid.decode())
    # A pre-E0 commit has only the legacy read-only config. Never export a partial kit.
    if (FLIGHT - {"config/px4_v118_readonly.yaml"}) & files.keys():
        missing = FLIGHT - files.keys()
        if missing or set(files["tools/flight_ops/files.txt"].decode().splitlines()) != FLIGHT:
            raise ValueError(f"Review flight recorder export policy: {sorted(missing)}")
    for package in ("pregme_core", "pregme_control"):
        name = f"src/{package}/CMakeLists.txt"
        text = files[name].decode()
        marker = "find_package(ament_cmake REQUIRED)"
        if text.count(marker) != 1:
            raise ValueError(f"Review CMake export for {name}")
        files[name] = text.replace(marker,
            'option(BUILD_TESTING "Build development tests (available in research branch)" OFF)\n\n'
            + marker).encode()
    name = "src/eso_bringup/CMakeLists.txt"
    old = "install(DIRECTORY ../../config DESTINATION share/${PROJECT_NAME})"
    text = files[name].decode()
    if text.count(old) != 1:
        raise ValueError("Review bringup config export")
    configs = " ".join("../../" + path for path in sorted(files) if path.startswith("config/"))
    files[name] = text.replace(old,
        f"install(FILES {configs} DESTINATION share/${{PROJECT_NAME}}/config)").encode()
    files["README.md"] = git("show", commit + ":tools/onboard/README.md.in").replace(
        b"@SOURCE_COMMIT@", commit.encode())
    files[".gitignore"] = git("show", commit + ":tools/onboard/gitignore")
    return commit, files


def export(destination, revision, update=False):
    destination = Path(destination).absolute()
    if destination.is_symlink() or destination.resolve() == ROOT or ROOT in destination.resolve().parents:
        raise ValueError("Export destination must be outside the research checkout")
    commit, files = payload(revision)
    old_paths = set()
    if update:
        if not (destination / ".git").exists():
            raise ValueError("--update requires an existing deployment checkout")
        if git("branch", "--show-current", cwd=destination).decode().strip() != "codex/onboard":
            raise ValueError("Destination must be on codex/onboard")
        if git("status", "--porcelain", cwd=destination).strip():
            raise ValueError("Deployment checkout must be clean before updating")
        old_paths = set(filter(None, git("ls-files", "-z", cwd=destination).decode().split("\0")))
        if any(not allowed(p) for p in old_paths):
            raise ValueError("Destination contains tracked files outside the deployment policy")
    elif destination.exists() and any(destination.iterdir()):
        raise ValueError("Destination must be empty (or use --update on a clean deployment checkout)")
    # Validate all paths and conflicts before changing files.
    for name in set(files) | old_paths:
        path = destination / name
        if path.is_symlink() or not path.resolve().is_relative_to(destination.resolve()):
            raise ValueError(f"Unsafe destination path: {path}")
        if path.exists() and (not path.is_file() or name not in old_paths):
            raise ValueError(f"Refusing to overwrite untracked content: {path}")
    destination.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():
        path = destination / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        if name in FLIGHT and name.endswith(".sh"):
            path.chmod(0o755)
    for name in old_paths - files.keys():
        (destination / name).unlink()
    print(f"Exported {len(files)} files ({sum(map(len, files.values()))} bytes) from {commit} to {destination}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--revision", default="HEAD", help="Committed research revision; working changes are excluded")
    parser.add_argument("--update", action="store_true", help="Update an existing clean codex/onboard checkout")
    args = parser.parse_args()
    try:
        export(args.destination, args.revision, args.update)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Export failed: {error}\n")


if __name__ == "__main__":
    main()
