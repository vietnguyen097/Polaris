"""Polaris Windows .exe Installer — automatically installs Polaris & KiCad ActionPlugin."""

from __future__ import annotations

import ctypes
import json
import os
import shutil
import sys
from pathlib import Path


def _resource_dir() -> Path:
    if getattr(sys, "frozen", False):
        return Path(getattr(sys, "_MEIPASS", Path(sys.executable).resolve().parent))
    return Path(__file__).resolve().parent.parent


def _find_kicad_plugin_roots() -> list[Path]:
    docs = Path.home() / "Documents" / "KiCad"
    roots: list[Path] = []
    if docs.exists():
        for child in sorted(docs.iterdir(), reverse=True):
            if child.is_dir() and child.name[0].isdigit():
                roots.append(child / "scripting" / "plugins")
    if not roots:
        roots.append(docs / "10.0" / "scripting" / "plugins")
    return roots


def install_polaris() -> tuple[Path, list[Path]]:
    res = _resource_dir()
    install_dir = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local")) / "Polaris"
    install_dir.mkdir(parents=True, exist_ok=True)

    # Copy Polaris.exe
    src_exe = res / "Polaris.exe"
    if not src_exe.exists():
        src_exe = res / "dist" / "Polaris.exe"
    if not src_exe.exists():
        raise FileNotFoundError(f"Missing Polaris.exe in installer payload ({res})")

    dst_exe = install_dir / "Polaris.exe"
    shutil.copy2(src_exe, dst_exe)

    # Copy KiCad plugin into all detected KiCad versions
    src_plugin = res / "kicad_plugin"
    installed_plugins: list[Path] = []
    for plugin_root in _find_kicad_plugin_roots():
        target = plugin_root / "polaris"
        target.mkdir(parents=True, exist_ok=True)
        for fname in ("__init__.py", "polaris_plugin.py", "polaris_icon.png"):
            f_src = src_plugin / fname
            if f_src.exists():
                shutil.copy2(f_src, target / fname)
        cfg = {"polaris_exe": str(dst_exe)}
        (target / "config.json").write_text(json.dumps(cfg, indent=2), encoding="utf-8")
        installed_plugins.append(target)

    return dst_exe, installed_plugins


def _show_message(title: str, text: str, flags: int = 0x40) -> None:
    ctypes.windll.user32.MessageBoxW(0, text, title, flags)


def main() -> int:
    quiet = "--quiet" in sys.argv or "-q" in sys.argv
    try:
        dst_exe, installed_plugins = install_polaris()
        versions = ", ".join(p.parent.parent.parent.name for p in installed_plugins)
        msg = (
            f"Polaris Autorouter da duoc cai dat thanh cong!\n\n"
            f"- Ung dung: {dst_exe}\n"
            f"- KiCad Plugin ({versions}):\n  {installed_plugins[0]}\n\n"
            f"Hay mo KiCad PCB Editor -> Tools -> External Plugins -> Polaris Autorouter\n"
            f"(hoac bam bieu tuong Polaris tren thanh cong cu)."
        )
        if quiet:
            print(msg)
        else:
            _show_message("Polaris Setup", msg, 0x40)
        return 0
    except Exception as exc:
        err = f"Loi cai dat Polaris:\n{exc}"
        if quiet:
            print(err, file=sys.stderr)
        else:
            _show_message("Polaris Setup - Error", err, 0x10)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
