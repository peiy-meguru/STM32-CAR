#!/usr/bin/env python3
"""Create a privacy-checked source archive from a clean local Git tag."""
import argparse
import hashlib
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys
import tomllib
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DENIED_COMPONENTS = {".agents", ".aws", ".codex", ".ssh", "build", "captures",
                     "credentials", "private", "recordings", "remotecontrol", "secrets"}
DENIED_SUFFIXES = {".a", ".bin", ".dll", ".dylib", ".elf", ".exe", ".hex", ".key",
                   ".map", ".o", ".p12", ".pem", ".pfx", ".pyc", ".so"}


def git(*args, binary=False):
    result = subprocess.run(["git", *args], cwd=ROOT, check=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return result.stdout if binary else result.stdout.decode("utf-8").strip()


def tracked_paths(tag):
    raw = git("ls-tree", "-r", "--full-tree", "-z", tag, binary=True)
    paths = []
    for entry in raw.split(b"\0"):
        if not entry:
            continue
        metadata, encoded_path = entry.split(b"\t", 1)
        mode, kind, _object_id = metadata.decode("ascii").split(" ", 2)
        path = encoded_path.decode("utf-8")
        pure = PurePosixPath(path)
        if mode == "160000" or mode == "120000":
            raise ValueError(f"submodules and symlinks are not allowed in releases: {path}")
        if pure.is_absolute() or ".." in pure.parts:
            raise ValueError(f"unsafe archive path: {path}")
        if any(part.casefold() in DENIED_COMPONENTS for part in pure.parts):
            raise ValueError(f"private or generated path is not releasable: {path}")
        if pure.suffix.casefold() in DENIED_SUFFIXES or pure.name.casefold() == ".env":
            raise ValueError(f"binary, secret, or generated file is not releasable: {path}")
        if kind != "blob":
            raise ValueError(f"unexpected Git object type for {path}")
        paths.append(path)
    return paths


def project_version():
    metadata = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    version = metadata["project"]["version"]
    cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    match = re.search(
        r"(?im)^\s*project\s*\(\s*Trail\s+VERSION\s+([0-9]+\.[0-9]+\.[0-9]+)",
        cmake,
    )
    if not match or match.group(1) != version:
        raise ValueError("CMakeLists.txt and pyproject.toml project versions must match")
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version):
        raise ValueError("project version must use MAJOR.MINOR.PATCH")
    return version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", required=True, help="release tag pointing at current HEAD")
    parser.add_argument("--output", required=True, type=Path,
                        help="new .zip output outside the repository")
    args = parser.parse_args()
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+", args.tag):
        parser.error("tag must use vMAJOR.MINOR.PATCH")
    expected_tag = f"v{project_version()}"
    if args.tag != expected_tag:
        parser.error(f"tag must match the project version ({expected_tag})")
    git("check-ref-format", f"refs/tags/{args.tag}")
    if git("status", "--porcelain", "--untracked-files=all"):
        parser.error("Git worktree must be clean before packaging")
    head = git("rev-parse", "HEAD^{commit}")
    tagged = git("rev-parse", f"refs/tags/{args.tag}^{{commit}}")
    if tagged != head:
        parser.error("release tag must resolve to the current HEAD")

    output_arg = args.output.expanduser()
    parent = output_arg.parent.resolve(strict=True)
    output = parent / output_arg.name
    if output == ROOT or ROOT in output.parents:
        parser.error("release archive must be outside the repository")
    if output.exists():
        parser.error("output already exists; choose a new path")
    if output.suffix.casefold() != ".zip":
        parser.error("output filename must end in .zip")

    paths = tracked_paths(args.tag)
    prefix = f"trail-{args.tag}/"
    expected_directories = {prefix}
    for path in paths:
        parts = PurePosixPath(path).parts[:-1]
        for index in range(1, len(parts) + 1):
            expected_directories.add(f"{prefix}{'/'.join(parts[:index])}/")
    try:
        with output.open("xb") as stream:
            subprocess.run(["git", "archive", "--format=zip", f"--prefix={prefix}", args.tag],
                           cwd=ROOT, check=True, stdout=stream)
        with zipfile.ZipFile(output) as archive:
            actual = set()
            for info in archive.infolist():
                name = info.filename
                if not name.startswith(prefix):
                    raise ValueError(f"unexpected archive root: {name}")
                relative = name[len(prefix):]
                mode = info.external_attr >> 16
                if info.is_dir():
                    if name not in expected_directories:
                        raise ValueError(f"unexpected archive directory: {name}")
                    continue
                if not relative or relative.endswith("/") or (mode & 0o170000) == 0o120000:
                    raise ValueError(f"unexpected archive entry: {name}")
                if relative in actual:
                    raise ValueError(f"duplicate archive entry: {name}")
                actual.add(relative)
            if actual != set(paths):
                raise ValueError("archive entries differ from the checked Git tag")
        digest = hashlib.sha256(output.read_bytes()).hexdigest()
    except BaseException:
        output.unlink(missing_ok=True)
        raise

    print(f"tag: {args.tag}")
    print(f"commit: {head}")
    print(f"files: {len(paths)}")
    print(f"bytes: {output.stat().st_size}")
    print(f"sha256: {digest}")
    print(f"archive: {output}")
    return 0

if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, subprocess.CalledProcessError, ValueError) as error:
        print(f"release archive rejected: {error}", file=sys.stderr)
        raise SystemExit(2)
