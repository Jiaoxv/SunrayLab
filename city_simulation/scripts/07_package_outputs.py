"""Package the LyonCity delivery copy and write DELIVERABLES_MANIFEST.json.

Copies the whole working directory (``city_simulation``) into
``../outputs/LyonCity``, excluding caches/temporary artefacts, replaces the
copied ``README.md`` with ``DELIVERY_README.md`` (delivery-specific startup
notes) and writes ``DELIVERABLES_MANIFEST.json`` with relative path, size and
SHA256 for every file in the delivery copy.

Usage:
  python scripts/07_package_outputs.py
  python scripts/07_package_outputs.py --manifest-only   # only refresh manifest
"""
from __future__ import annotations

import argparse
import fnmatch
import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TARGET_DEFAULT = ROOT.parent / "outputs" / "LyonCity"
LOGS = ROOT / "logs"

EXCLUDE_DIRS = {"__pycache__", ".pytest_cache", ".mypy_cache", ".ipynb_checkpoints", ".git"}
EXCLUDE_FILE_PATTERNS = [
    "*.pyc", "*.pyo", "*.pyd", "*.blend1", "*.blend2", "*.tmp", "*.bak", "~*",
    "Thumbs.db", ".DS_Store", "desktop.ini", "_all_results.txt", "_*.png",
]


def _ignored(dirpath: str, names: list[str]) -> set[str]:
    out = set()
    for n in names:
        if n in EXCLUDE_DIRS:
            out.add(n)
            continue
        if any(fnmatch.fnmatch(n.lower(), pat.lower()) for pat in EXCLUDE_FILE_PATTERNS):
            out.add(n)
    return out


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _iter_files(base: Path):
    for p in sorted(base.rglob("*")):
        if p.is_file():
            yield p


def build_manifest(target: Path) -> dict:
    files = []
    total = 0
    for p in _iter_files(target):
        rel = p.relative_to(target).as_posix()
        if rel == "DELIVERABLES_MANIFEST.json":
            continue
        size = p.stat().st_size
        total += size
        files.append({"path": rel, "size": size, "sha256": _sha256(p)})
    return {
        "name": "LyonCity",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "root": str(target),
        "source_workdir": str(ROOT),
        "readme": "README.md (copied from DELIVERY_README.md)",
        "excluded": {"dirs": sorted(EXCLUDE_DIRS), "file_patterns": EXCLUDE_FILE_PATTERNS},
        "file_count": len(files),
        "total_bytes": total,
        "files": files,
    }


def write_manifest(target: Path) -> dict:
    manifest = build_manifest(target)
    (target / "DELIVERABLES_MANIFEST.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return manifest


def log(msg: str):
    LOGS.mkdir(parents=True, exist_ok=True)
    line = f"[{time.strftime('%Y-%m-%d %H:%M:%S%z')}] {msg}"
    with open(LOGS / "package.log", "a", encoding="utf-8") as f:
        f.write(line + "\n")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", default=str(TARGET_DEFAULT))
    ap.add_argument("--manifest-only", action="store_true")
    args = ap.parse_args()
    target = Path(args.target).resolve()

    if target == ROOT or target in ROOT.parents or target == ROOT:
        # Never delete the source tree or one of its parents.
        print(f"refuse: target {target} overlaps source {ROOT}")
        return 2

    if args.manifest_only:
        if not (target / "README.md").is_file():
            print(f"refuse: {target} is not a packaged delivery copy")
            return 2
        m = write_manifest(target)
        msg = f"manifest refreshed: {m['file_count']} files, {m['total_bytes']} bytes -> {target / 'DELIVERABLES_MANIFEST.json'}"
        print(msg)
        log(msg)
        return 0

    delivery_readme = ROOT / "DELIVERY_README.md"
    if not delivery_readme.is_file():
        print(f"missing {delivery_readme}")
        return 2

    # Fresh copy: only ever remove the dedicated delivery directory.
    if target.exists():
        shutil.rmtree(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(ROOT, target, ignore=_ignored)

    # Delivery README becomes the copy's README.md; drop the duplicate.
    shutil.copy2(delivery_readme, target / "README.md")
    dup = target / "DELIVERY_README.md"
    if dup.is_file():
        dup.unlink()

    # Snapshot the packaging log into the copy so it is part of the manifest.
    log(f"packaged {ROOT} -> {target}")
    shutil.copy2(LOGS / "package.log", target / "logs" / "package.log")

    manifest = write_manifest(target)

    # Integrity check: manifest records must match the files on disk.
    mismatches = []
    for rec in manifest["files"]:
        p = target / rec["path"]
        if not p.is_file() or p.stat().st_size != rec["size"]:
            mismatches.append(rec["path"])
    if mismatches:
        print("integrity check failed:", mismatches[:10])
        return 1

    print(f"packaged -> {target}")
    print(f"files: {manifest['file_count']}  bytes: {manifest['total_bytes']}  manifest: DELIVERABLES_MANIFEST.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
