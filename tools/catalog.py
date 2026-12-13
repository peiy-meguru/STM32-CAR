"""Local file inventory and SHA-256 manifest verification."""
import argparse
import hashlib
import json
from pathlib import Path


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def inventory(root):
    for item in sorted(root.rglob("*")):
        rel = item.relative_to(root)
        if ".git" in rel.parts or item.is_symlink() or not item.resolve().is_relative_to(root):
            continue
        row = {"path": rel.as_posix(), "type": "directory" if item.is_dir() else "file"}
        if item.is_file():
            row.update(bytes=item.stat().st_size, sha256=digest(item))
        yield row


def verify(root, manifest):
    checked = set()
    for line in manifest.read_text(encoding="utf-8-sig").splitlines():
        if not line or line.startswith("#"):
            continue
        expected, name = line.split("  ", 1)
        path = (root / name).resolve()
        if not path.is_relative_to(root) or path in checked or not path.is_file():
            raise ValueError(f"invalid manifest entry {name}")
        if digest(path) != expected.lower():
            raise ValueError(f"checksum mismatch for {name}")
        checked.add(path)
    if not checked:
        raise ValueError("empty manifest")
    return len(checked)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["list", "verify"])
    parser.add_argument("root", type=Path)
    parser.add_argument("manifest", type=Path, nargs="?")
    args = parser.parse_args()
    directory = args.root.resolve(strict=True)
    if not directory.is_dir():
        parser.error("expected a directory")
    if args.command == "list":
        for entry in inventory(directory):
            print(json.dumps(entry))
    elif args.manifest:
        print(verify(directory, args.manifest), "files verified")
    else:
        parser.error("verify requires a manifest")
