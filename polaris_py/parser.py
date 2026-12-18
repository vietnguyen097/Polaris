"""KiCad .kicad_pcb and .kicad_pro parser & exporter (KiCad 6–10 compatible)."""

from __future__ import annotations

import json
import math
import re
import shutil
import uuid
from pathlib import Path
from typing import Any

from kiutils.utils import sexpr

from polaris_py.models import (
    BoardData,
    FootprintInfo,
    NetClassRule,
    NetInfo,
    OutlineEdge,
    PadInfo,
    SegmentInfo,
    ViaInfo,
)


def _transform_pad_position(
    fp_x: float, fp_y: float, fp_angle_deg: float | None, pad_x: float, pad_y: float
) -> tuple[float, float]:
    """Transform pad local coordinates into board coordinates (KiCad Y-down CCW angle)."""
    angle = fp_angle_deg or 0.0
    if abs(angle) < 1e-6:
        return round(fp_x + pad_x, 4), round(fp_y + pad_y, 4)
    rad = math.radians(angle)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    # KiCad rotates counter-clockwise in screen space (Y-down):
    # x' = x * cos(a) + y * sin(a)
    # y' = -x * sin(a) + y * cos(a)
    rx = pad_x * cos_a + pad_y * sin_a
    ry = -pad_x * sin_a + pad_y * cos_a
    return round(fp_x + rx, 4), round(fp_y + ry, 4)


def _load_kicad_pro_net_classes(pcb_path: Path) -> tuple[dict[str, NetClassRule], dict[str, str]]:
    """Load NetClass rules and net->class assignments from sibling .kicad_pro if present."""
    pro_path = pcb_path.with_suffix(".kicad_pro")
    classes: dict[str, NetClassRule] = {
        "Default": NetClassRule(name="Default", track_width_mm=0.25, clearance_mm=0.2, via_size_mm=0.6, via_drill_mm=0.3)
    }
    net_to_class: dict[str, str] = {}
    if not pro_path.exists():
        return classes, net_to_class

    try:
        data = json.loads(pro_path.read_text(encoding="utf-8"))
        net_settings = data.get("net_settings", {})
        for cls in net_settings.get("classes", []):
            name = cls.get("name", "Default")
            classes[name] = NetClassRule(
                name=name,
                track_width_mm=float(cls.get("track_width", 0.25) or 0.25),
                clearance_mm=float(cls.get("clearance", 0.2) or 0.2),
                via_size_mm=float(cls.get("via_diameter", 0.6) or 0.6),
                via_drill_mm=float(cls.get("via_drill", 0.3) or 0.3),
            )
        for net_name, cls_name in net_settings.get("netclass_assignments", {}).items():
            net_to_class[net_name] = cls_name
    except Exception:
        pass
    return classes, net_to_class


def _sub_list(node: list[Any], key: str) -> list[Any] | None:
    """Return the first child list whose tag equals `key`."""
    for item in node[1:]:
        if isinstance(item, list) and item and item[0] == key:
            return item
    return None


def _sub_lists(node: list[Any], key: str) -> list[list[Any]]:
    """Return all child lists whose tag equals `key`."""
    return [item for item in node[1:] if isinstance(item, list) and item and item[0] == key]


def _parse_at(node: list[Any] | None) -> tuple[float, float, float]:
    """Parse `(at x y [angle])` or `(start/end x y)` into `(x, y, angle)`."""
    if not node or len(node) < 3:
        return 0.0, 0.0, 0.0
    x = float(node[1])
    y = float(node[2])
    angle = float(node[3]) if len(node) >= 4 and isinstance(node[3], (int, float)) else 0.0
    return x, y, angle


def _is_locked(node: list[Any]) -> bool:
    """Return True if an S-expression item has `(locked)` or `(locked yes)`."""
    for item in node[1:]:
        if item == "locked":
            return True
        if isinstance(item, list) and item and item[0] == "locked":
            if len(item) == 1 or str(item[1]).lower() != "no":
                return True
    return False


def _quote_sexpr_str(value: str) -> str:
    """Format a Python string as a quoted KiCad S-expression string."""
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def _detect_board_version_and_net_mode(tree: list[Any]) -> tuple[int, str, bool]:
    """Return (version_int, generator_version_str, uses_named_nets)."""
    version = 0
    gen_ver = ""
    has_top_nets = False
    uses_named_nets = False

    for item in tree[1:]:
        if not isinstance(item, list) or not item:
            continue
        tag = item[0]
        if tag == "version" and len(item) >= 2:
            try:
                version = int(item[1])
            except (TypeError, ValueError):
                pass
        elif tag == "generator_version" and len(item) >= 2:
            gen_ver = str(item[1])
        elif tag == "net" and len(item) >= 3:
            has_top_nets = True
        elif tag in ("segment", "via") and not uses_named_nets:
            net_node = _sub_list(item, "net")
            if net_node and len(net_node) == 2 and isinstance(net_node[1], str):
                uses_named_nets = True
        elif tag == "footprint" and not uses_named_nets:
            for pad in _sub_lists(item, "pad"):
                net_node = _sub_list(pad, "net")
                if net_node and len(net_node) == 2 and isinstance(net_node[1], str):
                    uses_named_nets = True
                    break

    if version >= 20260000 or gen_ver.startswith("10.") or (not has_top_nets and uses_named_nets):
        uses_named_nets = True
    return version, gen_ver, uses_named_nets


def load_kicad_pcb(pcb_path: str | Path) -> BoardData:
    """Parse a .kicad_pcb file (KiCad 6–10) into Polaris BoardData."""
    path = Path(pcb_path)
    text = path.read_text(encoding="utf-8")
    tree = sexpr.parse_sexp(text)
    if not isinstance(tree, list) or not tree or tree[0] != "kicad_pcb":
        raise ValueError(f"Invalid .kicad_pcb file: {path}")

    net_classes, net_to_class = _load_kicad_pro_net_classes(path)

    nets: dict[int, NetInfo] = {}
    name_to_id: dict[str, int] = {}
    next_net_id = 1

    def _make_net_info(net_id: int, net_name: str) -> NetInfo:
        cls_name = net_to_class.get(net_name, "Default")
        rule = net_classes.get(cls_name, net_classes["Default"])
        return NetInfo(
            net_id=net_id,
            name=net_name,
            track_width_mm=rule.track_width_mm,
            clearance_mm=rule.clearance_mm,
            via_size_mm=rule.via_size_mm,
            via_drill_mm=rule.via_drill_mm,
            net_class=cls_name,
        )

    def _ensure_net(net_id: int | None, net_name: str) -> int:
        nonlocal next_net_id
        if net_id is not None:
            if net_id not in nets:
                nets[net_id] = _make_net_info(net_id, net_name)
                if net_id >= next_net_id:
                    next_net_id = net_id + 1
            if net_name and net_name not in name_to_id:
                name_to_id[net_name] = net_id
            return net_id

        if not net_name:
            if 0 not in nets:
                nets[0] = _make_net_info(0, "")
            return 0
        if net_name in name_to_id:
            return name_to_id[net_name]
        assigned_id = next_net_id
        next_net_id += 1
        name_to_id[net_name] = assigned_id
        nets[assigned_id] = _make_net_info(assigned_id, net_name)
        return assigned_id

    def _resolve_net_node(net_node: list[Any] | None) -> tuple[int, str]:
        """Resolve `(net 1 "GND")`, `(net "GND")`, or `(net 1)` into `(net_id, net_name)`."""
        if not net_node or len(net_node) < 2:
            return 0, ""
        if len(net_node) >= 3 and isinstance(net_node[1], int):
            nid = int(net_node[1])
            nname = str(net_node[2])
            _ensure_net(nid, nname)
            return nid, nname
        arg = net_node[1]
        if isinstance(arg, int):
            nid = int(arg)
            nname = nets[nid].name if nid in nets else ""
            if nid not in nets:
                _ensure_net(nid, nname)
            return nid, nname
        # KiCad 10 format: (net "GND")
        nname = str(arg)
        nid = _ensure_net(None, nname)
        return nid, nname

    # 1. Load top-level (net <id> "<name>") declarations if present (KiCad <= 9)
    for item in tree[1:]:
        if isinstance(item, list) and len(item) >= 3 and item[0] == "net" and isinstance(item[1], int):
            _ensure_net(int(item[1]), str(item[2]))

    footprints: list[FootprintInfo] = []
    min_x, min_y = float("inf"), float("inf")
    max_x, max_y = float("-inf"), float("-inf")

    for item in tree[1:]:
        if not isinstance(item, list) or not item or item[0] != "footprint":
            continue

        fp_name = str(item[1]) if len(item) >= 2 and isinstance(item[1], str) else ""
        ref = ""
        val = ""
        for prop in _sub_lists(item, "property"):
            if len(prop) >= 3:
                if prop[1] == "Reference":
                    ref = str(prop[2])
                elif prop[1] == "Value":
                    val = str(prop[2])
        if not ref or not val:
            for fp_text in _sub_lists(item, "fp_text"):
                if len(fp_text) >= 3:
                    if fp_text[1] == "reference" and not ref:
                        ref = str(fp_text[2])
                    elif fp_text[1] == "value" and not val:
                        val = str(fp_text[2])

        fp_x, fp_y, fp_angle = _parse_at(_sub_list(item, "at"))
        layer_node = _sub_list(item, "layer")
        fp_layer = str(layer_node[1]) if layer_node and len(layer_node) >= 2 else "F.Cu"
        locked = _is_locked(item)

        pad_infos: list[PadInfo] = []
        l_min_x, l_min_y = float("inf"), float("inf")
        l_max_x, l_max_y = float("-inf"), float("-inf")

        for pad in _sub_lists(item, "pad"):
            if len(pad) < 4:
                continue
            pad_num = str(pad[1])
            pad_type = str(pad[2])
            pad_lx, pad_ly, pad_angle = _parse_at(_sub_list(pad, "at"))
            size_node = _sub_list(pad, "size")
            pw = float(size_node[1]) if size_node and len(size_node) >= 3 else 0.5
            ph = float(size_node[2]) if size_node and len(size_node) >= 3 else pw

            l_min_x = min(l_min_x, pad_lx - pw * 0.5)
            l_max_x = max(l_max_x, pad_lx + pw * 0.5)
            l_min_y = min(l_min_y, pad_ly - ph * 0.5)
            l_max_y = max(l_max_y, pad_ly + ph * 0.5)

            px, py = _transform_pad_position(fp_x, fp_y, fp_angle, pad_lx, pad_ly)
            total_angle = pad_angle % 180.0
            if 45.0 < total_angle < 135.0:
                pw, ph = ph, pw

            layers_node = _sub_list(pad, "layers")
            pad_layers = [str(l) for l in layers_node[1:]] if layers_node else []

            net_id, net_name = _resolve_net_node(_sub_list(pad, "net"))
            pin_node = _sub_list(pad, "pinfunction")
            pin_name = str(pin_node[1]) if pin_node and len(pin_node) >= 2 else ""
            is_tht = pad_type in ("thru_hole", "np_thru_hole")

            p_info = PadInfo(
                ref=ref,
                pad_number=pad_num,
                pin_name=pin_name,
                x=px,
                y=py,
                width=pw,
                height=ph,
                layers=pad_layers,
                net_id=net_id,
                net_name=net_name,
                is_tht=is_tht,
            )
            pad_infos.append(p_info)
            if net_id in nets and net_id != 0:
                nets[net_id].pads.append(p_info)

            min_x = min(min_x, px - pw / 2)
            min_y = min(min_y, py - ph / 2)
            max_x = max(max_x, px + pw / 2)
            max_y = max(max_y, py + ph / 2)

        if pad_infos:
            bbox_w = max(round(l_max_x - l_min_x + 1.0, 3), 2.0)
            bbox_h = max(round(l_max_y - l_min_y + 1.0, 3), 2.0)
        else:
            bbox_w, bbox_h = 3.0, 3.0

        footprints.append(
            FootprintInfo(
                ref=ref,
                value=val,
                footprint_name=fp_name,
                x=fp_x,
                y=fp_y,
                angle=fp_angle,
                layer=fp_layer,
                pads=pad_infos,
                locked=locked,
                bbox_w=bbox_w,
                bbox_h=bbox_h,
            )
        )

    outline: list[OutlineEdge] = []
    for item in tree[1:]:
        if not isinstance(item, list) or not item:
            continue
        tag = item[0]
        if tag not in ("gr_line", "gr_rect", "gr_poly"):
            continue
        layer_node = _sub_list(item, "layer")
        if not layer_node or len(layer_node) < 2 or layer_node[1] != "Edge.Cuts":
            continue

        if tag == "gr_line":
            x1, y1, _ = _parse_at(_sub_list(item, "start"))
            x2, y2, _ = _parse_at(_sub_list(item, "end"))
            outline.append(OutlineEdge(x1, y1, x2, y2))
        elif tag == "gr_rect":
            x1, y1, _ = _parse_at(_sub_list(item, "start"))
            x2, y2, _ = _parse_at(_sub_list(item, "end"))
            outline.extend([
                OutlineEdge(x1, y1, x2, y1),
                OutlineEdge(x2, y1, x2, y2),
                OutlineEdge(x2, y2, x1, y2),
                OutlineEdge(x1, y2, x1, y1),
            ])
        elif tag == "gr_poly":
            pts_node = _sub_list(item, "pts")
            if pts_node:
                pts = [_parse_at(xy) for xy in _sub_lists(pts_node, "xy")]
                if len(pts) >= 2:
                    for i in range(len(pts)):
                        p1 = pts[i]
                        p2 = pts[(i + 1) % len(pts)]
                        outline.append(OutlineEdge(p1[0], p1[1], p2[0], p2[1]))

    for edge in outline:
        min_x = min(min_x, edge.x1, edge.x2)
        min_y = min(min_y, edge.y1, edge.y2)
        max_x = max(max_x, edge.x1, edge.x2)
        max_y = max(max_y, edge.y1, edge.y2)

    if min_x == float("inf"):
        min_x, min_y, max_x, max_y = 0.0, 0.0, 100.0, 100.0
    else:
        min_x -= 2.0
        min_y -= 2.0
        max_x += 2.0
        max_y += 2.0

    segments: list[SegmentInfo] = []
    vias: list[ViaInfo] = []
    for item in tree[1:]:
        if not isinstance(item, list) or not item:
            continue
        tag = item[0]
        if tag == "segment":
            x1, y1, _ = _parse_at(_sub_list(item, "start"))
            x2, y2, _ = _parse_at(_sub_list(item, "end"))
            w_node = _sub_list(item, "width")
            width = float(w_node[1]) if w_node and len(w_node) >= 2 else 0.25
            layer_node = _sub_list(item, "layer")
            layer = str(layer_node[1]) if layer_node and len(layer_node) >= 2 else "F.Cu"
            net_id, _ = _resolve_net_node(_sub_list(item, "net"))
            segments.append(
                SegmentInfo(x1=x1, y1=y1, x2=x2, y2=y2, width=width, layer=layer, net_id=net_id)
            )
        elif tag == "via":
            vx, vy, _ = _parse_at(_sub_list(item, "at"))
            s_node = _sub_list(item, "size")
            d_node = _sub_list(item, "drill")
            layers_node = _sub_list(item, "layers")
            size = float(s_node[1]) if s_node and len(s_node) >= 2 else 0.6
            drill = float(d_node[1]) if d_node and len(d_node) >= 2 else 0.3
            via_layers = [str(l) for l in layers_node[1:]] if layers_node else ["F.Cu", "B.Cu"]
            net_id, _ = _resolve_net_node(_sub_list(item, "net"))
            vias.append(
                ViaInfo(x=vx, y=vy, size=size, drill=drill, layers=via_layers, net_id=net_id)
            )

    return BoardData(
        file_path=str(path),
        footprints=footprints,
        nets=nets,
        segments=segments,
        vias=vias,
        outline=outline,
        net_classes=net_classes,
        bbox=(round(min_x, 3), round(min_y, 3), round(max_x, 3), round(max_y, 3)),
    )


def _scan_top_level_spans(text: str) -> tuple[list[tuple[str, int, int]], int]:
    """Scan top-level `(tag ...)` spans inside `(kicad_pcb ...)` and return `(spans, close_idx)`."""
    spans: list[tuple[str, int, int]] = []
    n = len(text)
    depth = 0
    in_string = False
    escaped = False
    item_start = -1
    root_close = n - 1

    i = 0
    while i < n:
        ch = text[i]
        if in_string:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_string = False
        else:
            if ch == '"':
                in_string = True
            elif ch == "(":
                depth += 1
                if depth == 2:
                    item_start = i
            elif ch == ")":
                if depth == 2 and item_start != -1:
                    snippet = text[item_start + 1 : min(item_start + 64, i)].lstrip()
                    tag = snippet.split(None, 1)[0].rstrip(")") if snippet else ""
                    spans.append((tag, item_start, i + 1))
                    item_start = -1
                elif depth == 1:
                    root_close = i
                    break
                depth -= 1
        i += 1

    return spans, root_close


def _update_footprint_at(fp_text: str, nx: float, ny: float, nangle: float) -> str:
    """Update the footprint's own `(at ...)` sub-expression in-place."""
    # Match `(at ...)` at depth 1 inside `(footprint ...)` (before any nested `(pad ...)` etc.)
    depth = 0
    in_string = False
    escaped = False
    i = 0
    n = len(fp_text)
    while i < n:
        ch = fp_text[i]
        if in_string:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_string = False
        else:
            if ch == '"':
                in_string = True
            elif ch == "(":
                depth += 1
                if depth == 2 and fp_text.startswith("(at", i) and (i + 3 < n and fp_text[i + 3] in " \t\r\n"):
                    # Find matching ')'
                    j = i + 3
                    s_in = False
                    s_esc = False
                    while j < n:
                        c2 = fp_text[j]
                        if s_in:
                            if s_esc:
                                s_esc = False
                            elif c2 == "\\":
                                s_esc = True
                            elif c2 == '"':
                                s_in = False
                        else:
                            if c2 == '"':
                                s_in = True
                            elif c2 == ")":
                                angle_str = f" {round(nangle, 2)}" if abs(nangle) > 1e-6 else ""
                                new_at = f"(at {round(nx, 4)} {round(ny, 4)}{angle_str})"
                                return fp_text[:i] + new_at + fp_text[j + 1 :]
                        j += 1
            elif ch == ")":
                depth -= 1
        i += 1
    return fp_text


def export_routes_to_kicad_pcb(
    pcb_path: str | Path,
    new_segments: list[SegmentInfo],
    new_vias: list[ViaInfo],
    clear_existing_unrouted_nets: set[int] | None = None,
    create_backup: bool = True,
    footprint_moves: dict[str, tuple[float, float, float]] | None = None,
) -> Path:
    """Write routed segments, vias, and optional footprint moves back into .kicad_pcb (KiCad 6–10)."""
    path = Path(pcb_path)
    if create_backup:
        backup_path = path.with_suffix(".kicad_pcb.bak")
        shutil.copy2(path, backup_path)

    # Load board metadata first so net_id -> net_name mapping matches load_kicad_pcb
    board_data = load_kicad_pcb(path)
    id_to_name = {nid: net.name for nid, net in board_data.nets.items()}
    name_to_id = {net.name: nid for nid, net in board_data.nets.items() if net.name}

    text = path.read_text(encoding="utf-8")
    tree = sexpr.parse_sexp(text)
    version, _, uses_named_nets = _detect_board_version_and_net_mode(tree)
    uid_key = "uuid" if version >= 20240000 or uses_named_nets else "tstamp"

    spans, root_close = _scan_top_level_spans(text)
    clear_names = {id_to_name[nid] for nid in (clear_existing_unrouted_nets or set()) if nid in id_to_name}

    # Build edited text using span replacements (in reverse or sequential slices)
    out_parts: list[str] = []
    cursor = 0

    for tag, start, end in spans:
        chunk = text[start:end]
        if tag == "footprint" and footprint_moves:
            # Quick check for Reference property or fp_text
            parsed = sexpr.parse_sexp(chunk)
            ref = ""
            for prop in _sub_lists(parsed, "property"):
                if len(prop) >= 3 and prop[1] == "Reference":
                    ref = str(prop[2])
                    break
            if not ref:
                for fp_text in _sub_lists(parsed, "fp_text"):
                    if len(fp_text) >= 3 and fp_text[1] == "reference":
                        ref = str(fp_text[2])
                        break
            if ref in footprint_moves:
                nx, ny, nangle = footprint_moves[ref]
                out_parts.append(text[cursor:start])
                out_parts.append(_update_footprint_at(chunk, nx, ny, nangle))
                cursor = end
                continue

        if tag in ("segment", "via") and clear_existing_unrouted_nets:
            parsed = sexpr.parse_sexp(chunk)
            if not _is_locked(parsed):
                net_node = _sub_list(parsed, "net")
                should_clear = False
                if net_node and len(net_node) >= 2:
                    arg = net_node[1]
                    if isinstance(arg, int):
                        should_clear = arg in clear_existing_unrouted_nets
                    elif isinstance(arg, str):
                        should_clear = arg in clear_names or name_to_id.get(arg, -1) in clear_existing_unrouted_nets
                if should_clear:
                    # Also strip preceding whitespace on the same line if present
                    ws_start = start
                    while ws_start > cursor and text[ws_start - 1] in " \t":
                        ws_start -= 1
                    if ws_start > cursor and text[ws_start - 1] == "\n":
                        ws_start -= 1
                        if ws_start > cursor and text[ws_start - 1] == "\r":
                            ws_start -= 1
                    out_parts.append(text[cursor:ws_start])
                    cursor = end
                    continue

    out_parts.append(text[cursor:root_close])

    def _fmt_net(net_id: int) -> str:
        if uses_named_nets:
            return f"(net {_quote_sexpr_str(id_to_name.get(net_id, ''))})"
        return f"(net {net_id})"

    appended: list[str] = []
    for seg in new_segments:
        appended.append(
            f"\t(segment\n"
            f"\t\t(start {round(seg.x1, 4)} {round(seg.y1, 4)})\n"
            f"\t\t(end {round(seg.x2, 4)} {round(seg.y2, 4)})\n"
            f"\t\t(width {round(seg.width, 4)})\n"
            f"\t\t(layer {_quote_sexpr_str(seg.layer)})\n"
            f"\t\t{_fmt_net(seg.net_id)}\n"
            f"\t\t({uid_key} {_quote_sexpr_str(str(uuid.uuid4()))})\n"
            f"\t)"
        )

    for via in new_vias:
        layers = via.layers or ["F.Cu", "B.Cu"]
        layers_str = " ".join(_quote_sexpr_str(l) for l in layers)
        appended.append(
            f"\t(via\n"
            f"\t\t(at {round(via.x, 4)} {round(via.y, 4)})\n"
            f"\t\t(size {round(via.size, 4)})\n"
            f"\t\t(drill {round(via.drill, 4)})\n"
            f"\t\t(layers {layers_str})\n"
            f"\t\t{_fmt_net(via.net_id)}\n"
            f"\t\t({uid_key} {_quote_sexpr_str(str(uuid.uuid4()))})\n"
            f"\t)"
        )

    if appended:
        prefix = "".join(out_parts)
        if not prefix.endswith("\n"):
            out_parts.append("\n")
        out_parts.append("\n".join(appended) + "\n")

    out_parts.append(text[root_close:])
    path.write_text("".join(out_parts), encoding="utf-8")
    return path
