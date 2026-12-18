"""Functional Clustering & Domain Partitioning for Structured Auto-Placement."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from polaris_py.inference import is_ground_net
from polaris_py.models import BoardData, FootprintInfo, NetCategory, OutlineEdge
from polaris_py.parser import _transform_pad_position

_LOCKED_KEYWORDS = (
    "MOUNTINGHOLE",
    "HOLE",
    "USB",
    "DC_JACK",
    "BARREL_JACK",
    "TERMINALBLOCK",
    "SW_",
    "SWITCH",
    "BUTTON",
    "DISPLAY",
    "OLED",
    "LCD",
)


@dataclass
class ClusterMember:
    ref: str
    dx: float
    dy: float
    d_angle: float


@dataclass
class PlacementCluster:
    cluster_id: str
    host_ref: str
    members: list[ClusterMember]
    x: float
    y: float
    angle: float
    bbox_w: float
    bbox_h: float
    is_locked: bool
    domain: str  # "Power" | "Logic"
    flow_stage: int  # 0=PowerIn, 1=Regulator, 2=MCU/Logic, 3=Driver, 4=LoadTerminal


def _is_mechanically_locked(fp: FootprintInfo) -> bool:
    if fp.locked:
        return True
    haystack = f"{fp.ref} {fp.value} {fp.footprint_name}".upper()
    return any(kw in haystack for kw in _LOCKED_KEYWORDS)


def extract_outline_polygon(outline: list[OutlineEdge]) -> list[tuple[float, float]]:
    """Order Edge.Cuts segments into a closed 2D polygon."""
    if not outline:
        return []
    edges = list(outline)
    poly: list[tuple[float, float]] = [(edges[0].x1, edges[0].y1), (edges[0].x2, edges[0].y2)]
    used = {0}
    while len(used) < len(edges):
        curr = poly[-1]
        best_idx = None
        best_rev = False
        best_d = 1e9
        for i, e in enumerate(edges):
            if i in used:
                continue
            d1 = math.hypot(e.x1 - curr[0], e.y1 - curr[1])
            d2 = math.hypot(e.x2 - curr[0], e.y2 - curr[1])
            if d1 < best_d:
                best_d, best_idx, best_rev = d1, i, False
            if d2 < best_d:
                best_d, best_idx, best_rev = d2, i, True
        if best_idx is None or best_d > 1.0:
            break
        used.add(best_idx)
        e = edges[best_idx]
        nxt = (e.x1, e.y1) if best_rev else (e.x2, e.y2)
        if math.hypot(nxt[0] - poly[0][0], nxt[1] - poly[0][1]) < 0.05:
            break
        poly.append(nxt)
    return poly


def build_clusters(board: BoardData, locked_refs: set[str] | None = None) -> tuple[list[PlacementCluster], list[dict]]:
    """Group decoupling caps, crystals, and sense/protection parts around host ICs."""
    locked_refs = locked_refs or set()
    fp_by_ref: dict[str, FootprintInfo] = {fp.ref: fp for fp in board.footprints if fp.ref}
    assigned: set[str] = set()
    clusters: list[PlacementCluster] = []

    # Identify host ICs (U*) and crystals (Y*/X*) so crystal load caps follow crystal's host IC
    host_ics = [fp for fp in board.footprints if fp.ref.upper().startswith("U")]
    satellites: dict[str, list[FootprintInfo]] = {ic.ref: [] for ic in host_ics}

    # First pass: assign crystals/oscillators and direct IC satellites
    xtal_to_ic: dict[str, FootprintInfo] = {}
    for fp in board.footprints:
        if not fp.ref or fp.ref.upper().startswith("U"):
            continue
        if _is_mechanically_locked(fp) or fp.ref in locked_refs:
            continue

        fp_nets = {p.net_id for p in fp.pads if p.net_id > 0}
        is_cap = fp.ref.upper().startswith("C") and len(fp.pads) == 2
        is_xtal = fp.ref.upper().startswith(("Y", "X"))
        is_drv_passives = fp.ref.upper().startswith(("R", "D")) and any(
            board.nets.get(nid) and board.nets[nid].category == NetCategory.HIGH_CURRENT
            for nid in fp_nets
        )
        if not (is_cap or is_xtal or is_drv_passives):
            continue

        # Find best matching host IC sharing non-GND nets
        best_ic = None
        best_score = 0
        for ic in host_ics:
            ic_nets = {p.net_id for p in ic.pads if p.net_id > 0}
            shared = [
                nid for nid in (fp_nets & ic_nets)
                if nid in board.nets and not is_ground_net(board.nets[nid])
            ]
            if len(shared) > best_score:
                best_score = len(shared)
                best_ic = ic

        if best_ic is not None and best_score >= 1:
            satellites[best_ic.ref].append(fp)
            assigned.add(fp.ref)
            if is_xtal:
                xtal_to_ic[fp.ref] = best_ic

    # Second pass: attach crystal load capacitors (C* connected to Y*/X* but not directly to U*)
    if xtal_to_ic:
        for fp in board.footprints:
            if not fp.ref or fp.ref in assigned:
                continue
            if _is_mechanically_locked(fp) or fp.ref in locked_refs:
                continue
            if not (fp.ref.upper().startswith("C") and len(fp.pads) == 2):
                continue
            fp_nets = {p.net_id for p in fp.pads if p.net_id > 0}
            for xtal_ref, host_ic in xtal_to_ic.items():
                xtal_fp = fp_by_ref.get(xtal_ref)
                if not xtal_fp:
                    continue
                xtal_nets = {p.net_id for p in xtal_fp.pads if p.net_id > 0}
                shared = [
                    nid for nid in (fp_nets & xtal_nets)
                    if nid in board.nets and not is_ground_net(board.nets[nid])
                ]
                if shared:
                    satellites[host_ic.ref].append(fp)
                    assigned.add(fp.ref)
                    break

    # Create clusters for host ICs + their satellites
    for ic in host_ics:
        assigned.add(ic.ref)
        sats = satellites.get(ic.ref, [])
        members = [ClusterMember(ref=ic.ref, dx=0.0, dy=0.0, d_angle=0.0)]

        # Place satellites neatly next to shared pad on IC if currently far, or preserve compact offset
        fallback_x = -ic.bbox_w * 0.5
        fallback_y = ic.bbox_h * 0.5 + 2.0
        for sat in sats:
            dx = sat.x - ic.x
            dy = sat.y - ic.y
            if math.hypot(dx, dy) > max(ic.bbox_w, ic.bbox_h) + 6.0:
                sat_nets = {
                    p.net_id for p in sat.pads
                    if p.net_id > 0 and p.net_id in board.nets and not is_ground_net(board.nets[p.net_id])
                }
                shared_ic_pads = [p for p in ic.pads if p.net_id in sat_nets]
                if shared_ic_pads:
                    anchor = shared_ic_pads[0]
                    ax, ay = anchor.x - ic.x, anchor.y - ic.y
                    alen = math.hypot(ax, ay)
                    if alen > 1e-3:
                        push = 1.6 + max(sat.bbox_w, sat.bbox_h) * 0.5
                        dx = ax + (ax / alen) * push
                        dy = ay + (ay / alen) * push
                    else:
                        dx = fallback_x + sat.bbox_w * 0.5
                        dy = fallback_y + sat.bbox_h * 0.5
                        fallback_x += sat.bbox_w + 1.0
                else:
                    dx = fallback_x + sat.bbox_w * 0.5
                    dy = fallback_y + sat.bbox_h * 0.5
                    fallback_x += sat.bbox_w + 1.0
            members.append(ClusterMember(ref=sat.ref, dx=dx, dy=dy, d_angle=sat.angle - ic.angle))

        # Compute cluster bounding box
        min_x = -ic.bbox_w * 0.5
        max_x = ic.bbox_w * 0.5
        min_y = -ic.bbox_h * 0.5
        max_y = ic.bbox_h * 0.5
        for m in members[1:]:
            mfp = fp_by_ref[m.ref]
            min_x = min(min_x, m.dx - mfp.bbox_w * 0.5)
            max_x = max(max_x, m.dx + mfp.bbox_w * 0.5)
            min_y = min(min_y, m.dy - mfp.bbox_h * 0.5)
            max_y = max(max_y, m.dy + mfp.bbox_h * 0.5)

        domain, stage = _classify_footprint_domain(ic, board)
        clusters.append(
            PlacementCluster(
                cluster_id=f"CL_{ic.ref}",
                host_ref=ic.ref,
                members=members,
                x=ic.x,
                y=ic.y,
                angle=ic.angle,
                bbox_w=round(max_x - min_x, 3),
                bbox_h=round(max_y - min_y, 3),
                is_locked=_is_mechanically_locked(ic) or ic.ref in locked_refs,
                domain=domain,
                flow_stage=stage,
            )
        )

    # Remaining standalone footprints
    for fp in board.footprints:
        if not fp.ref or fp.ref in assigned:
            continue
        domain, stage = _classify_footprint_domain(fp, board)
        clusters.append(
            PlacementCluster(
                cluster_id=f"CL_{fp.ref}",
                host_ref=fp.ref,
                members=[ClusterMember(ref=fp.ref, dx=0.0, dy=0.0, d_angle=0.0)],
                x=fp.x,
                y=fp.y,
                angle=fp.angle,
                bbox_w=fp.bbox_w,
                bbox_h=fp.bbox_h,
                is_locked=_is_mechanically_locked(fp) or fp.ref in locked_refs,
                domain=domain,
                flow_stage=stage,
            )
        )

    # Build weighted netlist between clusters
    ref_to_cluster: dict[str, PlacementCluster] = {}
    for cl in clusters:
        for m in cl.members:
            ref_to_cluster[m.ref] = cl

    net_links: list[dict] = []
    for net in board.nets.values():
        if net.net_id == 0 or len(net.pads) < 2:
            continue
        if is_ground_net(net):
            continue  # Avoid pulling everything to a single GND point
        weight = 1.0
        if net.category == NetCategory.HIGH_CURRENT:
            weight = 5.0
        elif net.category == NetCategory.POWER:
            weight = 3.5
        elif net.category in (NetCategory.DATA_BUS, NetCategory.PHYSICAL_BUS, NetCategory.DIFF_PAIR):
            weight = 3.0
        elif net.category in (NetCategory.PROTOCOL_SPI, NetCategory.PROTOCOL_I2C, NetCategory.LOGIC_CONTROL):
            weight = 2.0

        endpoints = []
        seen_cl = set()
        for p in net.pads:
            cl = ref_to_cluster.get(p.ref)
            if cl and cl.cluster_id not in seen_cl:
                seen_cl.add(cl.cluster_id)
                endpoints.append({
                    "cluster_id": cl.cluster_id,
                    "dx": round(p.x - cl.x, 3),
                    "dy": round(p.y - cl.y, 3),
                })
        if len(endpoints) >= 2:
            net_links.append({"net_id": net.net_id, "weight": weight, "endpoints": endpoints})

    return clusters, net_links


_REGULATOR_KEYWORDS = (
    "AMS1117", "LM7805", "LM7812", "LM2596", "LM1117", "MP1584", "XL4015",
    "TPS5", "TPS6", "BUCK", "BOOST", "LDO", "REG", "DC-DC", "7805", "7812",
    "ME6211", "AP2112",
)


def _classify_footprint_domain(fp: FootprintInfo, board: BoardData) -> tuple[str, int]:
    """Classify footprint into 5 topological flow stages:
    0=Input Power, 1=Regulator, 2=MCU/Logic, 3=IC Driver, 4=Motor/Load Terminal.
    """
    fp_nets = [board.nets.get(p.net_id) for p in fp.pads if p.net_id in board.nets]
    has_high_current = any(n and n.category == NetCategory.HIGH_CURRENT for n in fp_nets)
    has_power = any(n and n.category == NetCategory.POWER for n in fp_nets)
    val_upper = f"{fp.value} {fp.footprint_name}".upper()

    if fp.ref.upper().startswith(("J", "P")) and has_high_current:
        return "Power", 4
    if has_high_current or any(
        k in val_upper for k in ("DRV", "TMC", "A4988", "L298", "L293", "TB6612", "BTS", "ULN2003", "MOSFET")
    ):
        return "Power", 3
    if any(k in val_upper for k in _REGULATOR_KEYWORDS):
        return "Power", 1
    if fp.ref.upper().startswith(("J", "P")) and (
        has_power or any(k in val_upper for k in ("USB", "DC_JACK", "BARREL", "PWR"))
    ):
        return "Power", 0
    return "Logic", 2


def apply_placement_to_board(
    board: BoardData,
    clusters: list[PlacementCluster],
    placements: dict[str, tuple[float, float, float]],
) -> dict[str, tuple[float, float, float]]:
    """Apply Rust auto-placer output to BoardData footprints and recalculate pad positions.

    Returns dict of ref -> (new_x, new_y, new_angle) for all moved footprints.
    """
    fp_by_ref = {fp.ref: fp for fp in board.footprints if fp.ref}
    moved: dict[str, tuple[float, float, float]] = {}

    for cl in clusters:
        if cl.cluster_id not in placements or cl.is_locked:
            continue
        nx, ny, nangle = placements[cl.cluster_id]
        rad = math.radians(nangle - cl.angle)
        cos_a = math.cos(rad)
        sin_a = math.sin(rad)

        for m in cl.members:
            fp = fp_by_ref.get(m.ref)
            if fp is None:
                continue
            # Rotate satellite offset around cluster origin
            rx = m.dx * cos_a + m.dy * sin_a
            ry = -m.dx * sin_a + m.dy * cos_a
            new_fp_x = round(nx + rx, 4)
            new_fp_y = round(ny + ry, 4)
            new_fp_angle = round((nangle + m.d_angle) % 360.0, 2)

            # Recompute pad world coordinates from their current local offsets
            old_rad = math.radians(fp.angle)
            o_cos, o_sin = math.cos(old_rad), math.sin(old_rad)
            delta_angle = (new_fp_angle - fp.angle) % 180.0
            swap_dims = 45.0 < delta_angle < 135.0
            for pad in fp.pads:
                dx_w = pad.x - fp.x
                dy_w = pad.y - fp.y
                # Inverse of KiCad rotation to recover local pad coords
                local_x = dx_w * o_cos - dy_w * o_sin
                local_y = dx_w * o_sin + dy_w * o_cos
                pad.x, pad.y = _transform_pad_position(
                    new_fp_x, new_fp_y, new_fp_angle, local_x, local_y
                )
                if swap_dims:
                    pad.width, pad.height = pad.height, pad.width

            fp.x = new_fp_x
            fp.y = new_fp_y
            fp.angle = new_fp_angle
            moved[fp.ref] = (new_fp_x, new_fp_y, new_fp_angle)

    return moved
