"""Local file inventory and SHA-256 manifest verification."""
import argparse
import hashlib
import json
from pathlib import Path


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def inventory(root, exclude=()):
    """Walk in deterministic order without descending into links or excluded trees."""
    skip = {(root / name).resolve() for name in exclude}

    def visit(directory):
        for item in sorted(directory.iterdir()):
            if item.name == ".git" or item.is_symlink() or item in skip:
                continue
            if item.resolve() != item:  # Includes directory junctions on Windows.
                continue
            name = item.relative_to(root).as_posix()
            if item.is_dir():
                yield {"path": name, "type": "directory"}
                yield from visit(item)
            elif item.is_file():
                yield {"path": name, "type": "file", "bytes": item.stat().st_size,
                       "sha256": digest(item)}

    yield from visit(root)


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
    parser.add_argument("--exclude", action="append", default=[], metavar="PATH",
                        help="skip this root-relative path when listing (repeatable)")
    args = parser.parse_args()
    directory = args.root.resolve(strict=True)
    if not directory.is_dir():
        parser.error("expected a directory")
    if args.command == "list":
        for entry in inventory(directory, args.exclude):
            print(json.dumps(entry))
    elif args.manifest:
        print(verify(directory, args.manifest), "files verified")
    else:
        parser.error("verify requires a manifest")
