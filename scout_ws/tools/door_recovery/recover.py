#!/usr/bin/env python3
"""Restore only historical analysis and collection sources, preserving their relative imports."""
from argparse import ArgumentParser
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "sim"
RECORDS = HERE.parents[1] / "evidence/sim"


def recover(destination, install=False):
    pending, conflicts = [], []
    sources = sorted(path for path in SOURCE.rglob("*") if path.suffix in {".py", ".bash"})
    if not sources or not (SOURCE / "door_launch/run.py").is_file():
        raise FileNotFoundError("Incomplete recovery tree")
    for src in sources:
        dst = destination / src.relative_to(SOURCE)
        if dst.is_symlink() or dst.parent.is_symlink() or destination.is_symlink():
            raise ValueError(f"Refusing a symlink in the recovery destination: {dst}")
        if not dst.exists():
            pending.append((src, dst))
        elif not dst.is_file() or src.read_bytes() != dst.read_bytes():
            conflicts.append(str(dst))
    if conflicts:
        raise FileExistsError("Local versions differ. Nothing copied.\n" + "\n".join(conflicts))
    if pending and not install:
        raise FileNotFoundError(f"Missing {len(pending)} source files. Use --install to add them.")
    for src, dst in pending:
        dst.parent.mkdir(parents=True, exist_ok=True)
        with dst.open("xb") as target:
            target.write(src.read_bytes())
    return {"sources": len(sources), "copied": len(pending), "matched": len(sources) - len(pending)}


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--install", action="store_true", help="Create missing sources. Never overwrite.")
    cli = parser.parse_args()
    print(recover(RECORDS, cli.install))
