"""Polaris KiCad ActionPlugin: launches Polaris.exe and applies routed tracks live."""

import json
import os
import subprocess
from pathlib import Path

import pcbnew
import wx


def _find_polaris_exe() -> Path | None:
    plugin_dir = Path(__file__).resolve().parent
    config_path = plugin_dir / "config.json"
    if config_path.exists():
        try:
            cfg = json.loads(config_path.read_text(encoding="utf-8"))
            exe = Path(cfg.get("polaris_exe", ""))
            if exe.exists():
                return exe
        except Exception:
            pass

    local_app = Path(os.environ.get("LOCALAPPDATA", "")) / "Polaris" / "Polaris.exe"
    if local_app.exists():
        return local_app
    return None


class PolarisAutorouterPlugin(pcbnew.ActionPlugin):
    def defaults(self) -> None:
        self.name = "Polaris Autorouter"
        self.category = "Routing"
        self.description = "Polaris: Structured & Topology-Aware Autorouter (IPC-2152 + Rust Core)"
        self.show_toolbar_button = True
        icon_path = Path(__file__).resolve().parent / "polaris_icon.png"
        if icon_path.exists():
            self.icon_file_name = str(icon_path)

    def Run(self) -> None:
        board = pcbnew.GetBoard()
        pcb_file = board.GetFileName()
        if not pcb_file:
            wx.MessageBox(
                "Please save your .kicad_pcb file before running Polaris Autorouter.",
                "Polaris Autorouter",
                wx.OK | wx.ICON_WARNING,
            )
            return

        polaris_exe = _find_polaris_exe()
        if polaris_exe is None:
            wx.MessageBox(
                "Could not find Polaris.exe.\nPlease re-run Polaris-Setup.exe to repair installation.",
                "Polaris Autorouter",
                wx.OK | wx.ICON_ERROR,
            )
            return

        # Flush current KiCad board state to disk so Polaris sees latest placements
        pcbnew.SaveBoard(pcb_file, board)

        diff_path = Path(pcb_file).with_suffix(".polaris_diff.json")
        if diff_path.exists():
            diff_path.unlink()

        subprocess.run([str(polaris_exe), pcb_file, "--from-kicad"], check=False)

        if diff_path.exists():
            try:
                diff = json.loads(diff_path.read_text(encoding="utf-8"))
                moves = {m["ref"]: m for m in diff.get("footprint_moves", [])}
                if moves:
                    for fp in board.GetFootprints():
                        ref = fp.GetReference()
                        if ref in moves:
                            m = moves[ref]
                            fp.SetPosition(
                                pcbnew.VECTOR2I(pcbnew.FromMM(m["x"]), pcbnew.FromMM(m["y"]))
                            )
                            fp.SetOrientationDegrees(float(m["angle"]))

                for s in diff.get("segments", []):
                    trk = pcbnew.PCB_TRACK(board)
                    trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(s["x1"]), pcbnew.FromMM(s["y1"])))
                    trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(s["x2"]), pcbnew.FromMM(s["y2"])))
                    trk.SetWidth(pcbnew.FromMM(s["width"]))
                    layer_id = pcbnew.B_Cu if s.get("layer") == "B.Cu" else pcbnew.F_Cu
                    trk.SetLayer(layer_id)
                    net_name = s.get("net_name", "")
                    net_obj = board.FindNet(net_name) if net_name else None
                    if net_obj is not None:
                        trk.SetNet(net_obj)
                    elif s.get("net_id"):
                        trk.SetNetCode(int(s["net_id"]))
                    board.Add(trk)

                for v in diff.get("vias", []):
                    via = pcbnew.PCB_VIA(board)
                    via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(v["x"]), pcbnew.FromMM(v["y"])))
                    via.SetWidth(pcbnew.FromMM(v["size"]))
                    via.SetDrill(pcbnew.FromMM(v["drill"]))
                    net_name = v.get("net_name", "")
                    net_obj = board.FindNet(net_name) if net_name else None
                    if net_obj is not None:
                        via.SetNet(net_obj)
                    elif v.get("net_id"):
                        via.SetNetCode(int(v["net_id"]))
                    board.Add(via)

                pcbnew.Refresh()
            finally:
                try:
                    diff_path.unlink()
                except Exception:
                    pass
