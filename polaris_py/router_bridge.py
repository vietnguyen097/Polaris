"""Bridge between Python Intelligence Layer and Rust Routing Core (polaris_core.exe)."""

from __future__ import annotations

import json
import subprocess
from dataclasses import dataclass, field

from polaris_py.clustering import (
    PlacementCluster,
    build_clusters,
    extract_outline_polygon,
)
from polaris_py.inference import is_ground_net
from polaris_py.models import BoardData, NetCategory, NetInfo, SegmentInfo, ViaInfo, ViaPolicy
from polaris_py.paths import get_rust_core_exe


@dataclass
class PlacementSummary:
    fits: bool
    error_message: str | None
    unfit_clusters: list[str]
    placements: dict[str, tuple[float, float, float]]
    clusters: list[PlacementCluster]
    total_hpwl: float


def run_rust_auto_placer(
    board: BoardData,
    locked_refs: set[str] | None = None,
    edge_clearance_mm: float = 1.0,
    courtyard_margin_mm: float = 0.6,
    seed: int = 1,
) -> PlacementSummary:
    """Run Rust auto-placer inside Edge.Cuts and check if all components fit."""
    poly = extract_outline_polygon(board.outline)
    clusters, net_links = build_clusters(board, locked_refs=locked_refs)

    payload = {
        "board_outline": [{"x": x, "y": y} for x, y in poly],
        "edge_clearance_mm": edge_clearance_mm,
        "courtyard_margin_mm": courtyard_margin_mm,
        "seed": seed,
        "clusters": [
            {
                "cluster_id": cl.cluster_id,
                "x": cl.x,
                "y": cl.y,
                "angle": cl.angle,
                "bbox_w": cl.bbox_w,
                "bbox_h": cl.bbox_h,
                "is_locked": cl.is_locked,
                "domain": cl.domain,
                "flow_stage": cl.flow_stage,
            }
            for cl in clusters
        ],
        "nets": net_links,
    }

    exe_path = get_rust_core_exe()
    creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    proc = subprocess.run(
        [str(exe_path), "--mode", "place"],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        creationflags=creation_flags,
        check=True,
    )
    resp = json.loads(proc.stdout)
    placements = {
        p["cluster_id"]: (float(p["x"]), float(p["y"]), float(p["angle"]))
        for p in resp.get("placements", [])
    }
    return PlacementSummary(
        fits=bool(resp.get("fits", False)),
        error_message=resp.get("error_message"),
        unfit_clusters=resp.get("unfit_clusters", []),
        placements=placements,
        clusters=clusters,
        total_hpwl=float(resp.get("total_hpwl", 0.0)),
    )


@dataclass
class UnroutedNetDiagnostic:
    net_id: int
    net_name: str
    jam_x: float
    jam_y: float
    reason: str


@dataclass
class RoutingSummary:
    total_nets: int
    routed_nets: int
    failed_nets: list[str]
    bundled_groups: int
    segments: list[SegmentInfo]
    vias: list[ViaInfo]
    length_matched_groups: int = 0
    net_lengths_mm: dict[int, float] = field(default_factory=dict)
    unrouted_nets: list[UnroutedNetDiagnostic] = field(default_factory=list)
    ripup_iterations: int = 0
    skipped_gnd_nets: list[str] = field(default_factory=list)


def _category_priority(cat: NetCategory) -> int:
    return {
        NetCategory.DIFF_PAIR: 110,
        NetCategory.DATA_BUS: 95,
        NetCategory.PHYSICAL_BUS: 90,
        NetCategory.HIGH_CURRENT: 85,
        NetCategory.POWER: 80,
        NetCategory.PROTOCOL_SPI: 70,
        NetCategory.PROTOCOL_I2C: 65,
        NetCategory.PROTOCOL_UART: 60,
        NetCategory.LOGIC_CONTROL: 55,
        NetCategory.SIGNAL: 20,
        NetCategory.GROUND: -100,
    }.get(cat, 20)


def _effective_priority_and_via_cost(net: NetInfo) -> tuple[int, int]:
    """Return (priority, via_cost). Nets that can take many vias get lower priority."""
    if is_ground_net(net):
        policy = net.via_policy
        if policy == ViaPolicy.MINIMAL:
            return -85, 12000
        if policy == ViaPolicy.FLEXIBLE:
            return -120, 4500
        return -100, 7500

    base_prio = _category_priority(net.category)
    if "High-Speed/Clock" in net.reason:
        base_prio = max(base_prio, 105)
    policy = net.via_policy
    if policy == ViaPolicy.AUTO:
        if net.category in (
            NetCategory.HIGH_CURRENT,
            NetCategory.POWER,
            NetCategory.DIFF_PAIR,
            NetCategory.DATA_BUS,
        ):
            policy = ViaPolicy.MINIMAL
        elif net.category in (NetCategory.PROTOCOL_SPI, NetCategory.PHYSICAL_BUS):
            policy = ViaPolicy.BALANCED
        else:
            policy = ViaPolicy.FLEXIBLE

    if policy == ViaPolicy.MINIMAL:
        return base_prio + 15, 12000
    if policy == ViaPolicy.FLEXIBLE:
        return base_prio - 20, 4500
    return base_prio, 7500


DIY_MIN_WIDTH_MM = 0.5
STANDARD_MIN_WIDTH_MM = 0.2


def resolve_min_trace_width_mm(
    layer_mode: str = "two_layer",
    diy_mode: bool | None = None,
    min_trace_width_mm: float | None = None,
) -> tuple[bool, float]:
    """Resolve (is_diy_mode, effective_min_width_mm) for routing."""
    is_diy = (layer_mode in ("single_f", "single_b")) if diy_mode is None else bool(diy_mode)
    mode_floor = DIY_MIN_WIDTH_MM if is_diy else STANDARD_MIN_WIDTH_MM
    eff_min = (
        max(mode_floor, float(min_trace_width_mm))
        if min_trace_width_mm is not None
        else mode_floor
    )
    return is_diy, eff_min


def run_rust_autorouter(
    board: BoardData,
    selected_net_ids: set[int] | None = None,
    guide_paths: dict[str, list[tuple[float, float]]] | None = None,
    grid_step_mm: float = 0.25,
    layer_mode: str = "two_layer",
    diy_mode: bool | None = None,
    min_trace_width_mm: float | None = None,
    route_gnd: bool = True,
) -> RoutingSummary:
    """Serialize board + constraints to JSON, run polaris_core.exe, and return segments/vias."""
    guide_paths = guide_paths or {}

    pads_payload = []
    pad_escape_map: dict[tuple[str, str], tuple[float, float]] = {}
    for fp in board.footprints:
        smd_pads = [p for p in fp.pads if not p.is_tht]
        compute_esc = len(fp.pads) >= 4 and len(smd_pads) > 0
        if compute_esc:
            cx = sum(p.x for p in fp.pads) / len(fp.pads)
            cy = sum(p.y for p in fp.pads) / len(fp.pads)
        else:
            cx, cy = fp.x, fp.y
        for p in fp.pads:
            if compute_esc and not p.is_tht:
                dx = p.x - cx
                dy = p.y - cy
                if abs(dx) >= abs(dy) and abs(dx) > 1e-3:
                    esc = (1.0 if dx > 0 else -1.0, 0.0)
                elif abs(dy) > 1e-3:
                    esc = (0.0, 1.0 if dy > 0 else -1.0)
                else:
                    esc = (0.0, 0.0)
                pad_escape_map[(fp.ref, p.pad_number)] = esc
            pads_payload.append(
                {
                    "x": p.x,
                    "y": p.y,
                    "width": p.width,
                    "height": p.height,
                    "net_id": p.net_id,
                    "layers": p.layers,
                    "is_tht": p.is_tht,
                }
            )

    existing_segs_payload = [
        {
            "x1": s.x1,
            "y1": s.y1,
            "x2": s.x2,
            "y2": s.y2,
            "width": s.width,
            "layer": s.layer,
            "net_id": s.net_id,
        }
        for s in board.segments
        if selected_net_ids is None or s.net_id not in selected_net_ids
    ]

    is_diy, eff_min_width = resolve_min_trace_width_mm(
        layer_mode=layer_mode,
        diy_mode=diy_mode,
        min_trace_width_mm=min_trace_width_mm,
    )

    tasks_payload = []
    skipped_gnd_nets: list[str] = []
    for net in board.nets.values():
        if net.net_id == 0 or len(net.pads) < 2:
            continue
        if selected_net_ids is not None and net.net_id not in selected_net_ids:
            continue
        is_gnd = is_ground_net(net)
        if is_gnd and not route_gnd:
            skipped_gnd_nets.append(net.name)
            continue

        guide_pts = []
        if net.bus_group and net.bus_group in guide_paths:
            guide_pts = [{"x": x, "y": y} for x, y in guide_paths[net.bus_group]]
        elif net.name in guide_paths:
            guide_pts = [{"x": x, "y": y} for x, y in guide_paths[net.name]]

        track_w = max(net.track_width_mm, eff_min_width)
        neck_w = (
            max(net.neck_down_width_mm, eff_min_width)
            if net.neck_down_width_mm is not None
            else None
        )

        prio, via_cost = _effective_priority_and_via_cost(net)
        tasks_payload.append(
            {
                "net_id": net.net_id,
                "net_name": net.name,
                "category": net.category.value,
                "bus_group": net.bus_group,
                "track_width_mm": track_w,
                "neck_down_width_mm": neck_w,
                "clearance_mm": net.clearance_mm,
                "via_size_mm": net.via_size_mm,
                "via_drill_mm": net.via_drill_mm,
                "pads": [
                    {
                        "x": p.x,
                        "y": p.y,
                        "layers": p.layers,
                        "is_tht": p.is_tht,
                        "escape_dx": pad_escape_map.get((p.ref, p.pad_number), (0.0, 0.0))[0],
                        "escape_dy": pad_escape_map.get((p.ref, p.pad_number), (0.0, 0.0))[1],
                    }
                    for p in net.pads
                ],
                "guide_path": guide_pts,
                "priority": prio,
                "via_cost": via_cost,
                "length_match_group": net.length_match_group,
                "length_tolerance_mm": net.length_tolerance_mm,
                "is_ground": is_gnd,
            }
        )

    outline_poly = extract_outline_polygon(board.outline) if len(board.outline) >= 3 else []
    request_payload = {
        "bbox": list(board.bbox),
        "board_outline": [{"x": x, "y": y} for x, y in outline_poly],
        "grid_step_mm": grid_step_mm,
        "layer_mode": layer_mode,
        "diy_mode": is_diy,
        "min_trace_width_mm": eff_min_width,
        "pads": pads_payload,
        "existing_segments": existing_segs_payload,
        "tasks": tasks_payload,
    }

    exe_path = get_rust_core_exe()
    creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    proc = subprocess.run(
        [str(exe_path)],
        input=json.dumps(request_payload),
        text=True,
        capture_output=True,
        creationflags=creation_flags,
        check=True,
    )

    resp = json.loads(proc.stdout)
    segments = [
        SegmentInfo(
            x1=s["x1"],
            y1=s["y1"],
            x2=s["x2"],
            y2=s["y2"],
            width=s["width"],
            layer=s["layer"],
            net_id=s["net_id"],
        )
        for s in resp.get("segments", [])
    ]
    vias = [
        ViaInfo(
            x=v["x"],
            y=v["y"],
            size=v["size"],
            drill=v["drill"],
            layers=v.get("layers", ["F.Cu", "B.Cu"]),
            net_id=v["net_id"],
        )
        for v in resp.get("vias", [])
    ]
    stats = resp.get("stats", {})
    raw_lengths = stats.get("net_lengths_mm", {})
    net_lengths = {int(k): float(v) for k, v in raw_lengths.items()}
    unrouted_nets = [
        UnroutedNetDiagnostic(
            net_id=int(u["net_id"]),
            net_name=str(u["net_name"]),
            jam_x=float(u["jam_x"]),
            jam_y=float(u["jam_y"]),
            reason=str(u.get("reason", "")),
        )
        for u in stats.get("unrouted_nets", [])
    ]
    return RoutingSummary(
        total_nets=stats.get("total_nets", 0),
        routed_nets=stats.get("routed_nets", 0),
        failed_nets=stats.get("failed_nets", []),
        bundled_groups=stats.get("bundled_groups", 0),
        segments=segments,
        vias=vias,
        length_matched_groups=stats.get("length_matched_groups", 0),
        net_lengths_mm=net_lengths,
        unrouted_nets=unrouted_nets,
        ripup_iterations=int(stats.get("ripup_iterations", 0)),
        skipped_gnd_nets=skipped_gnd_nets,
    )
