"""Atomic, backup-producing updates for operator-owned YAML configuration."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import stat
import tempfile
from typing import Mapping


def _stage(path: Path, content: str, metadata: os.stat_result | None) -> Path:
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent,
        prefix=f".{path.name}.", suffix=".tmp", delete=False,
    ) as stream:
        stream.write(content)
        stream.flush()
        os.fsync(stream.fileno())
        temporary = Path(stream.name)
    if metadata is None:
        os.chmod(temporary, 0o664)
    else:
        os.chmod(temporary, stat.S_IMODE(metadata.st_mode))
        try:
            os.chown(temporary, metadata.st_uid, metadata.st_gid)
        except PermissionError:
            # An unprivileged developer can still replace their own file; root
            # in the runtime container preserves the host bind-mount owner.
            pass
    return temporary


def _backup(path: Path, metadata: os.stat_result) -> Path:
    backup = path.with_suffix(path.suffix + ".bak")
    temporary = _stage(backup, path.read_text(encoding="utf-8"), metadata)
    try:
        shutil.copystat(path, temporary)
        try:
            os.chown(temporary, metadata.st_uid, metadata.st_gid)
        except PermissionError:
            pass
        temporary.replace(backup)
    finally:
        temporary.unlink(missing_ok=True)
    return backup


def write_config_files(
    updates: Mapping[str | Path, str], *, create_backups: bool = True,
) -> dict[Path, Path | None]:
    """Back up then replace several files, rolling back if any replacement fails.

    Each replacement is atomic on its own filesystem. Since filesystems do not
    offer a multi-file atomic rename, a later failure restores already-replaced
    files from the in-memory originals while retaining their backups for review.
    """
    if not updates:
        return {}
    destinations = [Path(path).expanduser().resolve() for path in updates]
    if len(set(destinations)) != len(destinations):
        raise ValueError("configuration update contains duplicate destination paths")

    content_by_path = {
        Path(path).expanduser().resolve(): content for path, content in updates.items()
    }
    originals: dict[Path, tuple[str | None, os.stat_result | None]] = {}
    backups: dict[Path, Path | None] = {}
    staged: dict[Path, Path] = {}
    committed: list[Path] = []
    try:
        for path, content in content_by_path.items():
            metadata = path.stat() if path.exists() else None
            original = path.read_text(encoding="utf-8") if metadata is not None else None
            originals[path] = (original, metadata)
        changed = {
            path: content for path, content in content_by_path.items()
            if originals[path][0] != content
        }
        if not changed:
            return {}

        # A repeated button click with the same pair of sessions is a no-op:
        # it must not replace the last useful rollback copies with duplicates.
        destinations = list(changed)
        for path, content in changed.items():
            _original, metadata = originals[path]
            backups[path] = (
                _backup(path, metadata)
                if create_backups and metadata is not None else None
            )
            staged[path] = _stage(path, content, metadata)

        for path in destinations:
            staged[path].replace(path)
            committed.append(path)
        return backups
    except Exception:
        for path in reversed(committed):
            original, metadata = originals[path]
            if original is None:
                path.unlink(missing_ok=True)
            else:
                rollback = _stage(path, original, metadata)
                try:
                    rollback.replace(path)
                finally:
                    rollback.unlink(missing_ok=True)
        raise
    finally:
        for temporary in staged.values():
            temporary.unlink(missing_ok=True)
