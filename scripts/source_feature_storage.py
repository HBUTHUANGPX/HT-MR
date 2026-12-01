"""Atomic source feature handoff: legacy NPZ or opt-in read-only NPY mappings."""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import tempfile

import numpy as np


def save_cache(path, payload):
    path = Path(path)
    arrays = {key: np.asarray(value) for key, value in payload.items()}
    if any(not isinstance(key, str) for key in arrays):
        raise ValueError("Cache keys must be strings")
    if any(value.dtype.hasobject for value in arrays.values()):
        raise ValueError("Object arrays are not supported in source feature caches")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix != ".npycache":
        fd, name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        temporary = Path(name)
        try:
            with os.fdopen(fd, "wb") as handle:
                np.savez(handle, **arrays)
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)
        return
    if path.exists():
        raise FileExistsError(f"Use a fresh source cache directory: {path}")
    temporary = Path(tempfile.mkdtemp(prefix=f".{path.name}.", dir=path.parent))
    try:
        manifest = {"version": 1, "arrays": {}}
        for index, (key, value) in enumerate(arrays.items()):
            filename = f"{index:08d}.npy"
            np.save(temporary / filename, value, allow_pickle=False)
            manifest["arrays"][key] = filename
        (temporary / "manifest.json").write_text(json.dumps(manifest) + "\n")
        # Each task owns its unique destination. Publish only complete arrays.
        temporary.rename(path)
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)


def load_cache(path):
    path = Path(path)
    if not path.is_dir():
        with np.load(path, allow_pickle=False) as payload:
            return {key: np.asarray(payload[key]) for key in payload.files}
    manifest = json.loads((path / "manifest.json").read_text())
    if manifest.get("version") != 1 or not isinstance(manifest.get("arrays"), dict):
        raise ValueError(f"Invalid source cache manifest: {path}")
    cache = {}
    for key, filename in manifest["arrays"].items():
        if (
            not isinstance(filename, str)
            or re.fullmatch(r"\d{8}\.npy", filename) is None
        ):
            raise ValueError(f"Invalid source cache array filename: {filename!r}")
        array_path = path / filename
        if array_path.is_symlink():
            raise ValueError(f"Source cache arrays must not be symlinks: {array_path}")
        cache[key] = np.load(array_path, mmap_mode="r", allow_pickle=False)
    return cache


def remove_cache(path):
    path = Path(path)
    if path.suffix == ".npycache" and path.is_dir() and not path.is_symlink():
        shutil.rmtree(path)
    else:
        path.unlink(missing_ok=True)
