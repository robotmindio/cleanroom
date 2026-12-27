#!/usr/bin/env python3
"""Snapshot or verify an RTAB-Map database."""

from __future__ import annotations

from contextlib import closing
import hashlib
import json
import os
import sqlite3
import sys
from pathlib import Path


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify_database(directory: Path) -> dict:
    manifest = json.loads((directory / "manifest.json").read_text())
    snapshot = directory / "rtabmap.db"
    if (not isinstance(manifest, dict) or manifest.get("schema") != "lekiwi.rtabmap_backup/1"
            or manifest.get("file") != snapshot.name or manifest.get("integrity") != "ok"
            or snapshot.is_symlink() or not snapshot.is_file()
            or type(manifest.get("size")) is not int or snapshot.stat().st_size != manifest["size"]
            or digest(snapshot) != manifest.get("sha256")):
        raise ValueError("RTAB-Map backup manifest does not match the snapshot")
    with closing(sqlite3.connect(snapshot.resolve().as_uri() + "?mode=ro", uri=True)) as database:
        if database.execute("PRAGMA integrity_check").fetchall() != [("ok",)]:
            raise ValueError("RTAB-Map snapshot failed its integrity check")
    return manifest


def backup_database(source: Path, destination: Path) -> dict:
    """Snapshot committed SQLite data, including WAL, without replacing either database."""
    source = source.expanduser().resolve(strict=True)
    if not source.is_file():
        raise ValueError(f"not a database file: {source}")
    destination = destination.expanduser()
    destination.mkdir(mode=0o700, parents=True, exist_ok=False)
    snapshot = destination / "rtabmap.db"
    with closing(sqlite3.connect(source.as_uri() + "?mode=ro", uri=True)) as reader:
        with closing(sqlite3.connect(snapshot)) as writer:
            reader.backup(writer)
            if writer.execute("PRAGMA integrity_check").fetchall() != [("ok",)]:
                raise ValueError("RTAB-Map snapshot failed its integrity check")
    snapshot.chmod(0o600)
    manifest = {"schema": "lekiwi.rtabmap_backup/1", "source": str(source),
                "file": snapshot.name, "size": snapshot.stat().st_size, "sha256": digest(snapshot),
                "integrity": "ok"}
    partial = destination / ".manifest.json"
    with partial.open("x") as stream:
        partial.chmod(0o600)
        stream.write(json.dumps(manifest, indent=2) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    partial.replace(destination / "manifest.json")
    descriptor = os.open(destination, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)
    return manifest


def main(arguments: list[str]) -> int:
    try:
        if len(arguments) == 3 and arguments[0] == "--backup":
            result = backup_database(Path(arguments[1]), Path(arguments[2]))
        elif len(arguments) == 2 and arguments[0] == "--verify":
            result = verify_database(Path(arguments[1]).expanduser())
        else:
            print("usage: rtabmap-db-maintenance.py --backup SOURCE DESTINATION | --verify BACKUP", file=sys.stderr)
            return 2
        print(json.dumps(result, indent=2))
    except (OSError, sqlite3.Error, ValueError) as error:
        print(f"RTAB-Map backup operation failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
