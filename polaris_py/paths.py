"""Resource path resolution for dev mode and PyInstaller frozen bundles."""

from __future__ import annotations

import sys
from pathlib import Path


def get_app_root() -> Path:
    """Return root directory containing data/ and core binaries."""
    if getattr(sys, "frozen", False):
        # Running inside PyInstaller bundle or installed folder
        exe_dir = Path(sys.executable).resolve().parent
        meipass = Path(getattr(sys, "_MEIPASS", exe_dir))
        if (exe_dir / "data").exists():
            return exe_dir
        return meipass
    return Path(__file__).resolve().parent.parent


def get_data_file(filename: str) -> Path:
    return get_app_root() / "data" / filename


def get_rust_core_exe() -> Path:
    root = get_app_root()
    candidates = [
        root / "polaris_core.exe",
        root / "core_rust" / "target" / "release" / "polaris_core.exe",
        root / "core_rust" / "target" / "debug" / "polaris_core.exe",
    ]
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(
        "Could not locate polaris_core.exe. Build core_rust first with 'cargo build --release'."
    )
