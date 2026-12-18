"""Automated tests for Polaris: IPC-2152, 4-Tier Inference, Rust Core, and KiCad Export."""

from __future__ import annotations

from pathlib import Path

from kiutils.board import Board
from kiutils.footprint import Footprint, Pad
from kiutils.items.common import Net, Position
from kiutils.items.gritems import GrRect

from polaris_py.clustering import apply_placement_to_board
from polaris_py.inference import InferenceEngine
from polaris_py.ipc2152 import calculate_ipc2152_width
from polaris_py.models import NetCategory, ViaPolicy
from polaris_py.parser import export_routes_to_kicad_pcb, load_kicad_pcb
from polaris_py.paths import get_data_file
from polaris_py.router_bridge import (
    _effective_priority_and_via_cost,
    run_rust_auto_placer,
    run_rust_autorouter,
)
from pcb_fixtures import SCENARIOS, build_scenario_pcb


def _make_sample_board(pcb_path: Path) -> None:
    b = Board.create_new()
    b.nets = [
        Net(number=0, name=""),
        Net(number=1, name="VMOT"),
        Net(number=2, name="1A"),
        Net(number=3, name="1B"),
        Net(number=4, name="STEP"),
        Net(number=5, name="DIR"),
        Net(number=6, name="D0"),
        Net(number=7, name="D1"),
        Net(number=8, name="D2"),
        Net(number=9, name="USB_D+"),
        Net(number=10, name="USB_D-"),
    ]
    b.graphicItems.append(
        GrRect(start=Position(X=0, Y=0), end=Position(X=60, Y=40), layer="Edge.Cuts")
    )

    # U1: DRV8825
    u1 = Footprint()
    u1.entryName = "Package_QFN:DRV8825"
    u1.properties = {"Reference": "U1", "Value": "DRV8825"}
    u1.position = Position(X=15, Y=20)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-3, Y=-4), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=-3, Y=-2), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[2]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=-3, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[3]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=3, Y=-2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[4]),
        Pad(number="5", type="smd", shape="rect", position=Position(X=3, Y=0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[5]),
    ]

    # J1: Motor connector
    j1 = Footprint()
    j1.entryName = "Connector_PinHeader:PinHeader_1x03"
    j1.properties = {"Reference": "J1", "Value": "NEMA17"}
    j1.position = Position(X=45, Y=12)
    j1.pads = [
        Pad(number="1", type="thru_hole", shape="circle", position=Position(X=0, Y=0), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[1]),
        Pad(number="2", type="thru_hole", shape="circle", position=Position(X=0, Y=2.54), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="3", type="thru_hole", shape="circle", position=Position(X=0, Y=5.08), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[3]),
    ]

    # U2: MCU with Data Bus + Step/Dir + USB
    u2 = Footprint()
    u2.entryName = "Package_QFP:LQFP-48"
    u2.properties = {"Reference": "U2", "Value": "STM32F103"}
    u2.position = Position(X=40, Y=30)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-4, Y=-4), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[4]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=-4, Y=-2.5), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[5]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=-4, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[6]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=-4, Y=1.5), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[7]),
        Pad(number="5", type="smd", shape="rect", position=Position(X=-4, Y=3.0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[8]),
        Pad(number="6", type="smd", shape="rect", position=Position(X=4, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[9]),
        Pad(number="7", type="smd", shape="rect", position=Position(X=4, Y=1.5), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[10]),
    ]

    # U3: Bus target
    u3 = Footprint()
    u3.entryName = "Connector_PinHeader:PinHeader_1x05"
    u3.properties = {"Reference": "U3", "Value": "BUS_HDR"}
    u3.position = Position(X=15, Y=34)
    u3.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-1.5), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[6]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[7]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=0, Y=1.5), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[8]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=5, Y=0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[9]),
        Pad(number="5", type="smd", shape="rect", position=Position(X=5, Y=1.5), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[10]),
    ]

    b.footprints = [u1, j1, u2, u3]
    b.to_file(str(pcb_path))


def test_ipc2152_width_and_neck_down():
    res = calculate_ipc2152_width(current_a=2.0, delta_t_c=15.0, copper_oz=1.0, max_pad_width_mm=0.5)
    assert res.width_mm > 0.55
    assert res.neck_down_width_mm is not None
    assert res.neck_down_width_mm <= 0.5


def test_inference_and_rust_routing(tmp_path: Path):
    pcb_path = tmp_path / "test_driver.kicad_pcb"
    _make_sample_board(pcb_path)

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    assert board.nets[2].category == NetCategory.HIGH_CURRENT
    assert "DRV8825" in board.nets[2].reason
    assert board.nets[4].category == NetCategory.LOGIC_CONTROL
    assert board.nets[6].category == NetCategory.DATA_BUS
    assert board.nets[9].category == NetCategory.DIFF_PAIR

    summary = run_rust_autorouter(board, grid_step_mm=0.5)
    assert summary.routed_nets >= 8
    assert len(summary.segments) > 0
    assert summary.bundled_groups >= 1

    export_routes_to_kicad_pcb(pcb_path, summary.segments, summary.vias, create_backup=True)
    assert pcb_path.with_suffix(".kicad_pcb.bak").exists()

    reloaded = load_kicad_pcb(pcb_path)
    assert len(reloaded.segments) == len(summary.segments)


def test_auto_place_fits_in_edge_cuts_and_routes(tmp_path: Path):
    pcb_path = tmp_path / "test_place_fit.kicad_pcb"
    _make_sample_board(pcb_path)

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    place_res = run_rust_auto_placer(board, seed=42)
    assert place_res.fits is True
    assert place_res.error_message is None
    moved = apply_placement_to_board(board, place_res.clusters, place_res.placements)
    assert len(moved) >= 3

    for fp in board.footprints:
        assert 0.5 <= fp.x <= 59.5
        assert 0.5 <= fp.y <= 39.5

    route_res = run_rust_autorouter(board, grid_step_mm=0.25)
    assert route_res.routed_nets >= 7
    assert len(route_res.segments) > 0


def test_auto_place_reports_unfit_when_edge_cuts_too_small(tmp_path: Path):
    pcb_path = tmp_path / "test_place_unfit.kicad_pcb"
    _make_sample_board(pcb_path)

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    # Override Edge.Cuts to an impossibly small 10x10 mm box
    from polaris_py.models import OutlineEdge
    board.outline = [
        OutlineEdge(0, 0, 10, 0),
        OutlineEdge(10, 0, 10, 10),
        OutlineEdge(10, 10, 0, 10),
        OutlineEdge(0, 10, 0, 0),
    ]

    place_res = run_rust_auto_placer(board, seed=1)
    assert place_res.fits is False
    assert place_res.error_message is not None
    assert "Edge.Cuts" in place_res.error_message


def test_kicad10_load_route_and_export(tmp_path: Path):
    pcb_path = tmp_path / "kicad10_board.kicad_pcb"
    pcb_path.write_text(
        """(kicad_pcb
\t(version 20260206)
\t(generator "pcbnew")
\t(generator_version "10.0")
\t(general
\t\t(thickness 1.6)
\t)
\t(paper "A4")
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(44 "Edge.Cuts" user)
\t)
\t(setup
\t\t(pad_to_mask_clearance 0)
\t)
\t(gr_rect
\t\t(start 0 0)
\t\t(end 50 40)
\t\t(layer "Edge.Cuts")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t)
\t(footprint "Resistor_SMD:R_0805"
\t\t(layer "F.Cu")
\t\t(uuid "22222222-2222-2222-2222-222222222222")
\t\t(at 10 20)
\t\t(property "Reference" "R1"
\t\t\t(at 0 -1.65 0)
\t\t\t(layer "F.SilkS")
\t\t\t(uuid "33333333-3333-3333-3333-333333333333")
\t\t)
\t\t(property "Value" "10k"
\t\t\t(at 0 1.65 0)
\t\t\t(layer "F.Fab")
\t\t\t(uuid "44444444-4444-4444-4444-444444444444")
\t\t)
\t\t(pad "1" smd roundrect
\t\t\t(at -1 0)
\t\t\t(size 1.0 1.2)
\t\t\t(layers "F.Cu" "F.Mask" "F.Paste")
\t\t\t(net "VCC")
\t\t\t(uuid "55555555-5555-5555-5555-555555555555")
\t\t)
\t\t(pad "2" smd roundrect
\t\t\t(at 1 0)
\t\t\t(size 1.0 1.2)
\t\t\t(layers "F.Cu" "F.Mask" "F.Paste")
\t\t\t(net "unconnected-(R1-Pad2)")
\t\t\t(uuid "66666666-6666-6666-6666-666666666666")
\t\t)
\t)
\t(footprint "Resistor_SMD:R_0805"
\t\t(layer "F.Cu")
\t\t(uuid "77777777-7777-7777-7777-777777777777")
\t\t(at 35 20)
\t\t(property "Reference" "R2"
\t\t\t(at 0 -1.65 0)
\t\t\t(layer "F.SilkS")
\t\t\t(uuid "88888888-8888-8888-8888-888888888888")
\t\t)
\t\t(property "Value" "10k"
\t\t\t(at 0 1.65 0)
\t\t\t(layer "F.Fab")
\t\t\t(uuid "99999999-9999-9999-9999-999999999999")
\t\t)
\t\t(pad "1" smd roundrect
\t\t\t(at -1 0)
\t\t\t(size 1.0 1.2)
\t\t\t(layers "F.Cu" "F.Mask" "F.Paste")
\t\t\t(net "VCC")
\t\t\t(uuid "aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa")
\t\t)
\t\t(pad "2" smd roundrect
\t\t\t(at 1 0)
\t\t\t(size 1.0 1.2)
\t\t\t(layers "F.Cu" "F.Mask" "F.Paste")
\t\t\t(net "unconnected-(R2-Pad2)")
\t\t\t(uuid "bbbbbbbb-bbbb-bbbb-bbbb-bbbbbbbbbbbb")
\t\t)
\t)
\t(embedded_fonts no)
)
""",
        encoding="utf-8",
    )

    board = load_kicad_pcb(pcb_path)
    assert len(board.footprints) == 2
    vcc_nets = [n for n in board.nets.values() if n.name == "VCC"]
    assert len(vcc_nets) == 1
    assert len(vcc_nets[0].pads) == 2

    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)
    summary = run_rust_autorouter(board, grid_step_mm=0.5)
    assert summary.routed_nets >= 1
    assert len(summary.segments) > 0

    export_routes_to_kicad_pcb(
        pcb_path,
        summary.segments,
        summary.vias,
        create_backup=True,
        footprint_moves={"R2": (36.0, 22.0, 90.0)},
    )

    exported_text = pcb_path.read_text(encoding="utf-8")
    assert "(embedded_fonts no)" in exported_text
    assert '(net "VCC")' in exported_text
    assert "(tstamp " not in exported_text

    reloaded = load_kicad_pcb(pcb_path)
    assert len(reloaded.segments) == len(summary.segments)
    r2 = next(fp for fp in reloaded.footprints if fp.ref == "R2")
    assert (r2.x, r2.y, r2.angle) == (36.0, 22.0, 90.0)


def test_via_policy_priority_and_multivia_fallback(tmp_path: Path):
    pcb_path = build_scenario_pcb("congested_maze", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    # Mark FAST_SIG as minimal-via (high priority) and FLEX_SIG_A/B as flexible (lower priority)
    fast_net = next(n for n in board.nets.values() if n.name == "FAST_SIG")
    flex_a = next(n for n in board.nets.values() if n.name == "FLEX_SIG_A")
    fast_net.via_policy = ViaPolicy.MINIMAL
    flex_a.via_policy = ViaPolicy.FLEXIBLE

    p_fast, vc_fast = _effective_priority_and_via_cost(fast_net)
    p_flex, vc_flex = _effective_priority_and_via_cost(flex_a)
    assert p_fast > p_flex
    assert vc_fast > vc_flex

    summary = run_rust_autorouter(board, grid_step_mm=0.5)
    assert summary.routed_nets == 3
    fast_vias = [v for v in summary.vias if v.net_id == fast_net.net_id]
    flex_vias = [v for v in summary.vias if v.net_id == flex_a.net_id]
    assert len(fast_vias) == 0
    assert len(flex_vias) >= 2


def test_length_matching_equal_arrival(tmp_path: Path):
    pcb_path = build_scenario_pcb("diff_pair_sync", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    usb_p = next(n for n in board.nets.values() if n.name == "USB_D+")
    usb_n = next(n for n in board.nets.values() if n.name == "USB_D-")
    assert usb_p.length_match_group == usb_n.length_match_group
    assert usb_p.length_match_group is not None

    summary = run_rust_autorouter(board, grid_step_mm=0.5)
    assert summary.length_matched_groups >= 1
    len_p = summary.net_lengths_mm[usb_p.net_id]
    len_n = summary.net_lengths_mm[usb_n.net_id]
    assert abs(len_p - len_n) <= 0.8


def test_all_builtin_scenarios_load_classify_and_route(tmp_path: Path):
    assert len(SCENARIOS) >= 6
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    for sc in SCENARIOS:
        pcb_path = build_scenario_pcb(sc.key, output_dir=tmp_path)
        board = load_kicad_pcb(pcb_path)
        engine.classify_board(board)
        summary = run_rust_autorouter(board, grid_step_mm=0.5)
        assert summary.routed_nets >= 2, f"Scenario {sc.key} failed to route nets"


def test_single_layer_diy_mode_no_vias(tmp_path: Path):
    pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    summary_f = run_rust_autorouter(board, grid_step_mm=0.5, layer_mode="single_f")
    assert summary_f.routed_nets >= 4
    assert len(summary_f.vias) == 0
    assert all(s.layer == "F.Cu" for s in summary_f.segments)


def test_spacious_pcb_avoids_other_pads(tmp_path: Path):
    pcb_path = tmp_path / "spacious_avoid.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_A"), Net(2, "OTHER_PIN")]
    b.graphicItems.append(
        GrRect(start=Position(X=0, Y=0), end=Position(X=100, Y=80), layer="Edge.Cuts")
    )
    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "IC1"}
    u1.position = Position(X=20, Y=40)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=1.0, Y=1.0), layers=["F.Cu"], net=b.nets[1]),
    ]
    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "IC2"}
    u2.position = Position(X=60, Y=40)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=1.0, Y=1.0), layers=["F.Cu"], net=b.nets[1]),
    ]
    # Place an unrelated pad directly in the middle (40, 40)
    u3 = Footprint()
    u3.entryName = "Package_SO:SOIC-8"
    u3.properties = {"Reference": "U3", "Value": "OBST"}
    u3.position = Position(X=40, Y=40)
    u3.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=2.0, Y=2.0), layers=["F.Cu"], net=b.nets[2]),
    ]
    b.footprints = [u1, u2, u3]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)
    summary = run_rust_autorouter(board, grid_step_mm=0.5, layer_mode="single_f")
    assert summary.routed_nets == 1
    # Ensure no segment passes close to (40, 40) pad (min distance > 1.3 mm from center)
    for seg in summary.segments:
        # Check midpoint and endpoints distance to (40, 40)
        for t in (0.0, 0.25, 0.5, 0.75, 1.0):
            px = seg.x1 + (seg.x2 - seg.x1) * t
            py = seg.y1 + (seg.y2 - seg.y1) * t
            dist = ((px - 40.0) ** 2 + (py - 40.0) ** 2) ** 0.5
            assert dist > 1.3, f"Segment too close to obstacle pad at ({px}, {py}), dist={dist}"


def _seg_to_seg_dist(ax1: float, ay1: float, ax2: float, ay2: float, bx1: float, by1: float, bx2: float, by2: float) -> float:
    def _orient(px: float, py: float, qx: float, qy: float, rx: float, ry: float) -> float:
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    def _on_seg(px: float, py: float, qx: float, qy: float, rx: float, ry: float) -> bool:
        return min(px, qx) - 1e-9 <= rx <= max(px, qx) + 1e-9 and min(py, qy) - 1e-9 <= ry <= max(py, qy) + 1e-9

    o1 = _orient(ax1, ay1, ax2, ay2, bx1, by1)
    o2 = _orient(ax1, ay1, ax2, ay2, bx2, by2)
    o3 = _orient(bx1, by1, bx2, by2, ax1, ay1)
    o4 = _orient(bx1, by1, bx2, by2, ax2, ay2)
    if (o1 > 1e-9 and o2 < -1e-9 or o1 < -1e-9 and o2 > 1e-9) and (o3 > 1e-9 and o4 < -1e-9 or o3 < -1e-9 and o4 > 1e-9):
        return 0.0
    if abs(o1) <= 1e-9 and _on_seg(ax1, ay1, ax2, ay2, bx1, by1):
        return 0.0
    if abs(o2) <= 1e-9 and _on_seg(ax1, ay1, ax2, ay2, bx2, by2):
        return 0.0
    if abs(o3) <= 1e-9 and _on_seg(bx1, by1, bx2, by2, ax1, ay1):
        return 0.0
    if abs(o4) <= 1e-9 and _on_seg(bx1, by1, bx2, by2, ax2, ay2):
        return 0.0

    def _pt_seg(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-12:
            return ((px - x1) ** 2 + (py - y1) ** 2) ** 0.5
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        return ((px - (x1 + t * dx)) ** 2 + (py - (y1 + t * dy)) ** 2) ** 0.5

    return min(
        _pt_seg(ax1, ay1, bx1, by1, bx2, by2),
        _pt_seg(ax2, ay2, bx1, by1, bx2, by2),
        _pt_seg(bx1, by1, ax1, ay1, ax2, ay2),
        _pt_seg(bx2, by2, ax1, ay1, ax2, ay2),
    )


def test_no_overlapping_segments_across_nets(tmp_path: Path):
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    for sc in SCENARIOS:
        pcb_path = build_scenario_pcb(sc.key, output_dir=tmp_path)
        board = load_kicad_pcb(pcb_path)
        engine.classify_board(board)
        summary = run_rust_autorouter(board, grid_step_mm=0.5)
        segs = summary.segments
        for i in range(len(segs)):
            a = segs[i]
            for j in range(i + 1, len(segs)):
                b = segs[j]
                if a.net_id == b.net_id or a.layer != b.layer:
                    continue
                dist = _seg_to_seg_dist(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2)
                edge_gap = dist - (a.width + b.width) * 0.5
                assert edge_gap > 0.05, (
                    f"Overlap/DRC violation in {sc.key}: net {a.net_id} and {b.net_id} on {a.layer}, gap={edge_gap:.4f}"
                )


def test_diy_mode_enforces_min_0_5mm_width(tmp_path: Path):
    pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    # Force a narrow net width to verify DIY 0.5mm floor
    for net in board.nets.values():
        if net.net_id != 0:
            net.track_width_mm = min(net.track_width_mm, 0.25)
            net.neck_down_width_mm = 0.20

    summary_f = run_rust_autorouter(board, grid_step_mm=0.5, layer_mode="single_f")
    assert summary_f.routed_nets >= 4
    assert len(summary_f.vias) == 0
    for seg in summary_f.segments:
        assert seg.width >= 0.5 - 1e-6, f"Segment width {seg.width} < 0.5mm in DIY mode single_f"

    # Verify single_b DIY mode on a THT board
    tht_path = tmp_path / "diy_tht.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_1"), Net(2, "SIG_2")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=50, Y=40), layer="Edge.Cuts"))
    j1 = Footprint()
    j1.entryName = "Connector_PinHeader:PinHeader_1x02"
    j1.properties = {"Reference": "J1", "Value": "HDR1"}
    j1.position = Position(X=10, Y=20)
    j1.pads = [
        Pad(number="1", type="thru_hole", shape="circle", position=Position(X=0, Y=0), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[1]),
        Pad(number="2", type="thru_hole", shape="circle", position=Position(X=0, Y=2.54), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[2]),
    ]
    j2 = Footprint()
    j2.entryName = "Connector_PinHeader:PinHeader_1x02"
    j2.properties = {"Reference": "J2", "Value": "HDR2"}
    j2.position = Position(X=40, Y=20)
    j2.pads = [
        Pad(number="1", type="thru_hole", shape="circle", position=Position(X=0, Y=0), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[1]),
        Pad(number="2", type="thru_hole", shape="circle", position=Position(X=0, Y=2.54), size=Position(X=1.7, Y=1.7), layers=["*.Cu"], net=b.nets[2]),
    ]
    b.footprints = [j1, j2]
    b.to_file(str(tht_path))

    tht_board = load_kicad_pcb(tht_path)
    engine.classify_board(tht_board)
    for net in tht_board.nets.values():
        if net.net_id != 0:
            net.track_width_mm = 0.25
    summary_b = run_rust_autorouter(tht_board, grid_step_mm=0.5, layer_mode="single_b")
    assert summary_b.routed_nets == 2
    assert len(summary_b.vias) == 0
    assert all(s.layer == "B.Cu" for s in summary_b.segments)
    for seg in summary_b.segments:
        assert seg.width >= 0.5 - 1e-6, f"Segment width {seg.width} < 0.5mm in DIY mode single_b"


def test_boxed_in_smd_pad_escapes_with_via(tmp_path: Path):
    """An SMD pad boxed in on F.Cu by an existing F.Cu ring must escape via a via to B.Cu."""
    from polaris_py.models import SegmentInfo

    pcb_path = tmp_path / "boxed_pad.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_BOXED"), Net(2, "RING_GUARD")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "IC1"}
    u1.position = Position(X=10.13, Y=15.17)  # Off-grid pad center
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[1]),
    ]
    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "IC2"}
    u2.position = Position(X=30.0, Y=15.0)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[1]),
    ]
    b.footprints = [u1, u2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    # Surround U1 pad 1 with a closed F.Cu guard ring of net 2 (1.5mm radius)
    cx, cy = 10.13, 15.17
    r = 1.4
    board.segments.extend([
        SegmentInfo(cx - r, cy - r, cx + r, cy - r, 0.3, "F.Cu", 2),
        SegmentInfo(cx + r, cy - r, cx + r, cy + r, 0.3, "F.Cu", 2),
        SegmentInfo(cx + r, cy + r, cx - r, cy + r, 0.3, "F.Cu", 2),
        SegmentInfo(cx - r, cy + r, cx - r, cy - r, 0.3, "F.Cu", 2),
    ])

    summary = run_rust_autorouter(board, selected_net_ids={1}, grid_step_mm=0.25)
    assert summary.routed_nets == 1, f"Failed to route boxed-in pad: {summary.failed_nets}"
    assert len(summary.vias) >= 1


def test_dense_crossing_nets_route_with_multivia_and_ripup(tmp_path: Path):
    """Multiple crossing nets in a tight corridor should all route using vias and rip-up/reroute."""
    pcb_path = tmp_path / "dense_cross.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, "")] + [Net(i, f"NET_{i}") for i in range(1, 9)]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))

    left = Footprint()
    left.entryName = "Connector_PinHeader:PinHeader_1x08"
    left.properties = {"Reference": "J1", "Value": "LEFT"}
    left.position = Position(X=8, Y=10)
    left.pads = [
        Pad(
            number=str(i + 1),
            type="smd",
            shape="rect",
            position=Position(X=0, Y=i * 1.2),
            size=Position(X=0.6, Y=0.6),
            layers=["F.Cu"],
            net=b.nets[i + 1],
        )
        for i in range(8)
    ]

    right = Footprint()
    right.entryName = "Connector_PinHeader:PinHeader_1x08"
    right.properties = {"Reference": "J2", "Value": "RIGHT"}
    right.position = Position(X=32, Y=10)
    # Reversed pin order on the right side so every single net crosses!
    right.pads = [
        Pad(
            number=str(i + 1),
            type="smd",
            shape="rect",
            position=Position(X=0, Y=i * 1.2),
            size=Position(X=0.6, Y=0.6),
            layers=["F.Cu"],
            net=b.nets[8 - i],
        )
        for i in range(8)
    ]

    b.footprints = [left, right]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    summary = run_rust_autorouter(board, grid_step_mm=0.25)
    assert summary.routed_nets == 8, f"Expected all 8 crossing nets routed, failed={summary.failed_nets}"


def test_ic_driver_logic_vs_power_tmc2209_l298n_drv8825(tmp_path: Path):
    """Spec 7: Correctly distinguish Logic vs Power pins on DRV8825, TMC2209, and L298N."""
    pcb_path = tmp_path / "drivers_3.kicad_pcb"
    b = Board.create_new()
    b.nets = [
        Net(0, ""),
        Net(1, "VMOT_A"), Net(2, "1A"), Net(3, "STEP_A"), Net(4, "DIR_A"),
        Net(5, "OA1"), Net(6, "OB1"), Net(7, "ENN"), Net(8, "PDN_UART"),
        Net(9, "OUT1"), Net(10, "OUT2"), Net(11, "IN1"), Net(12, "IN2"),
    ]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=90, Y=60), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_QFN:DRV8825"
    u1.properties = {"Reference": "U1", "Value": "DRV8825"}
    u1.position = Position(X=20, Y=20)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-2, Y=-2), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=-2, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[2]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=2, Y=-2), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[3]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=2, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[4]),
    ]

    u2 = Footprint()
    u2.entryName = "Package_QFN:TMC2209"
    u2.properties = {"Reference": "U2", "Value": "TMC2209"}
    u2.position = Position(X=45, Y=20)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-2, Y=-2), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[5]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=-2, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[6]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=2, Y=-2), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[7]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=2, Y=0), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[8]),
    ]

    u3 = Footprint()
    u3.entryName = "Package_TO_SOT_THT:Multiwatt-15"
    u3.properties = {"Reference": "U3", "Value": "L298N"}
    u3.position = Position(X=70, Y=20)
    u3.pads = [
        Pad(number="1", type="thru_hole", shape="circle", position=Position(X=-2, Y=-2), size=Position(X=1.6, Y=1.6), layers=["*.Cu"], net=b.nets[9]),
        Pad(number="2", type="thru_hole", shape="circle", position=Position(X=-2, Y=0), size=Position(X=1.6, Y=1.6), layers=["*.Cu"], net=b.nets[10]),
        Pad(number="3", type="thru_hole", shape="circle", position=Position(X=2, Y=-2), size=Position(X=1.4, Y=1.4), layers=["*.Cu"], net=b.nets[11]),
        Pad(number="4", type="thru_hole", shape="circle", position=Position(X=2, Y=0), size=Position(X=1.4, Y=1.4), layers=["*.Cu"], net=b.nets[12]),
    ]

    b.footprints = [u1, u2, u3]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    for p_id in (1, 2, 5, 6, 9, 10):
        assert board.nets[p_id].category == NetCategory.HIGH_CURRENT
        assert board.nets[p_id].track_width_mm > 0.4
    for l_id in (3, 4, 7, 8, 11, 12):
        assert board.nets[l_id].category == NetCategory.LOGIC_CONTROL
        assert board.nets[l_id].track_width_mm == 0.25


def test_spatial_physical_bus_unnamed_nets(tmp_path: Path):
    """Spec 3.1: >= 3 adjacent pins on IC A to >= 3 adjacent pins on IC B form Physical Bus even with Net-(U1-PadX) names."""
    pcb_path = tmp_path / "unnamed_bus.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, "")] + [Net(i, f"Net-(U1-Pad{i})") for i in range(1, 5)]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=60, Y=40), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "MCU"}
    u1.position = Position(X=12, Y=20)
    u1.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=2, Y=-3 + i * 1.5), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[i + 1])
        for i in range(4)
    ]

    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "MEM"}
    u2.position = Position(X=46, Y=20)
    u2.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=-2, Y=-3 + i * 1.5), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[i + 1])
        for i in range(4)
    ]

    b.footprints = [u1, u2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    for i in range(1, 5):
        assert board.nets[i].category == NetCategory.PHYSICAL_BUS
        assert board.nets[i].bus_group == "PBUS:U1-U2"

    summary = run_rust_autorouter(board, grid_step_mm=0.25)
    assert summary.routed_nets == 4
    assert summary.bundled_groups >= 1


def test_river_router_4_parallel_tracks_no_crossing(tmp_path: Path):
    """Spec 7: River Router fans out >= 4 parallel non-crossing tracks cleanly."""
    pcb_path = tmp_path / "river_4.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, "")] + [Net(i, f"BUS_{i - 1}") for i in range(1, 5)]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=60, Y=40), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "SRC"}
    u1.position = Position(X=10, Y=15)
    u1.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=2, Y=i * 1.27), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[i + 1])
        for i in range(4)
    ]

    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "DST"}
    u2.position = Position(X=48, Y=22)
    u2.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=-2, Y=i * 1.27), size=Position(X=0.5, Y=0.5), layers=["F.Cu"], net=b.nets[i + 1])
        for i in range(4)
    ]

    b.footprints = [u1, u2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)
    summary = run_rust_autorouter(board, grid_step_mm=0.25)

    assert summary.routed_nets == 4
    assert summary.bundled_groups == 1
    assert len(summary.vias) == 0
    for i, sa in enumerate(summary.segments):
        for sb in summary.segments[i + 1 :]:
            if sa.net_id == sb.net_id or sa.layer != sb.layer:
                continue
            d = _seg_to_seg_dist(sa.x1, sa.y1, sa.x2, sa.y2, sb.x1, sb.y1, sb.x2, sb.y2)
            assert d - (sa.width + sb.width) * 0.5 >= 0.15


def test_ripup_reroute_two_crossing_nets_via_resolution(tmp_path: Path):
    """Spec 7: 2 crossing nets forced to use via layer change achieve 100% completion and 0 shorts."""
    from polaris_py.models import SegmentInfo

    pcb_path = tmp_path / "two_cross.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_X1"), Net(2, "SIG_X2"), Net(3, "WALL")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))

    j1 = Footprint()
    j1.entryName = "Connector_PinHeader:PinHeader_1x02"
    j1.properties = {"Reference": "J1", "Value": "IN"}
    j1.position = Position(X=10, Y=15)
    j1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[2]),
    ]

    j2 = Footprint()
    j2.entryName = "Connector_PinHeader:PinHeader_1x02"
    j2.properties = {"Reference": "J2", "Value": "OUT"}
    j2.position = Position(X=30, Y=15)
    j2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[2]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[1]),
    ]

    b.footprints = [j1, j2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    # Tight horizontal walls on F.Cu force crossing nets inside a narrow corridor so one must use vias
    board.segments.extend([
        SegmentInfo(6.0, 12.0, 34.0, 12.0, 0.5, "F.Cu", 3),
        SegmentInfo(6.0, 18.0, 34.0, 18.0, 0.5, "F.Cu", 3),
    ])

    summary = run_rust_autorouter(board, selected_net_ids={1, 2}, grid_step_mm=0.25)
    assert summary.routed_nets == 2
    assert len(summary.failed_nets) == 0
    assert len(summary.vias) >= 2


def test_full_drc_zero_shorts_all_scenarios(tmp_path: Path):
    """Spec 7: 100% completion and 0 DRC shorting violations (seg-seg & via-via) across all scenarios."""
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    for sc in SCENARIOS:
        pcb_path = build_scenario_pcb(sc.key, output_dir=tmp_path)
        board = load_kicad_pcb(pcb_path)
        engine.classify_board(board)
        summary = run_rust_autorouter(board, grid_step_mm=0.5)
        assert summary.routed_nets == summary.total_nets, f"{sc.key} unrouted: {summary.failed_nets}"

        for i, va in enumerate(summary.vias):
            for vb in summary.vias[i + 1 :]:
                if va.net_id == vb.net_id:
                    continue
                d = ((va.x - vb.x) ** 2 + (va.y - vb.y) ** 2) ** 0.5 - (va.size + vb.size) * 0.5
                assert d > 0.05, f"Via-via DRC short in {sc.key}: d={d:.4f}"


def test_unrouted_jam_coordinates_reported(tmp_path: Path):
    """Spec 6.4: Truly impossible net reports exact jam coordinates in unrouted_nets."""
    pcb_path = tmp_path / "impossible_jam.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "TRAPPED"), Net(2, "RING")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "SRC"}
    u1.position = Position(X=10, Y=15)
    u1.pads = [
        Pad(number="1", type="thru_hole", shape="circle", position=Position(X=0, Y=0), size=Position(X=1.0, Y=1.0), layers=["*.Cu"], net=b.nets[1]),
        # Dense THT ring around U1.1 blocking both F.Cu and B.Cu
        Pad(number="2", type="thru_hole", shape="circle", position=Position(X=1.2, Y=0), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="3", type="thru_hole", shape="circle", position=Position(X=-1.2, Y=0), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="4", type="thru_hole", shape="circle", position=Position(X=0, Y=1.2), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="5", type="thru_hole", shape="circle", position=Position(X=0, Y=-1.2), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="6", type="thru_hole", shape="circle", position=Position(X=0.9, Y=0.9), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="7", type="thru_hole", shape="circle", position=Position(X=-0.9, Y=0.9), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="8", type="thru_hole", shape="circle", position=Position(X=0.9, Y=-0.9), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
        Pad(number="9", type="thru_hole", shape="circle", position=Position(X=-0.9, Y=-0.9), size=Position(X=1.2, Y=1.2), layers=["*.Cu"], net=b.nets[2]),
    ]

    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "DST"}
    u2.position = Position(X=30, Y=15)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
    ]

    b.footprints = [u1, u2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    summary = run_rust_autorouter(board, selected_net_ids={1}, grid_step_mm=0.25)
    assert summary.routed_nets == 0
    assert "TRAPPED" in summary.failed_nets
    assert len(summary.unrouted_nets) == 1
    jam = summary.unrouted_nets[0]
    assert jam.net_name == "TRAPPED"
    assert abs(jam.jam_x - 10.0) < 3.0 and abs(jam.jam_y - 15.0) < 3.0
    assert len(jam.reason) > 0


def test_auto_placer_rotation_reduces_crossings(tmp_path: Path):
    """Spec 4: Auto-placer rotates unlocked component to eliminate ratsnest crossings."""
    pcb_path = tmp_path / "rotate_cross.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_TOP"), Net(2, "SIG_BOT")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=60, Y=40), layer="Edge.Cuts"))

    # Locked left connector: SIG_TOP at y=-2, SIG_BOT at y=+2
    j1 = Footprint()
    j1.entryName = "Connector_PinHeader:PinHeader_1x02"
    j1.properties = {"Reference": "J1", "Value": "USB_IN"}
    j1.position = Position(X=10, Y=20)
    j1.locked = True
    j1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-2), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=2), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[2]),
    ]

    # Unlocked right IC initially flipped (SIG_TOP at y=+2, SIG_BOT at y=-2)
    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "MCU"}
    u1.position = Position(X=40, Y=20)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-2, Y=2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=-2, Y=-2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[2]),
    ]

    b.footprints = [j1, u1]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    place_res = run_rust_auto_placer(board, seed=1)
    assert place_res.fits is True
    _, _, u1_angle = place_res.placements["CL_U1"]
    assert abs(u1_angle - 180.0) < 1e-3 or abs(u1_angle - 90.0) < 1e-3 or abs(u1_angle - 270.0) < 1e-3


def test_non_diy_min_0_2mm_and_custom_width_selection(tmp_path: Path):
    """When DIY mode is off, min width is 0.20mm and user-selected widths >= 0.20mm are respected."""
    pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board, min_width_mm=0.20)

    # Force a narrow net width (< 0.20mm) and a custom width (0.35mm)
    sig_nets = [n for n in board.nets.values() if n.net_id != 0 and n.current_a == 0]
    assert len(sig_nets) >= 2
    sig_nets[0].track_width_mm = 0.10
    sig_nets[0].neck_down_width_mm = 0.10
    sig_nets[1].track_width_mm = 0.35

    summary_two = run_rust_autorouter(board, grid_step_mm=0.5, layer_mode="two_layer", diy_mode=False)
    assert summary_two.routed_nets >= 4
    for seg in summary_two.segments:
        assert seg.width >= 0.20 - 1e-6, f"Segment width {seg.width} < 0.20mm in non-DIY two_layer"
    assert any(abs(s.width - 0.35) < 1e-6 for s in summary_two.segments if s.net_id == sig_nets[1].net_id)

    # Even in single_f, explicitly setting diy_mode=False keeps min 0.20mm instead of forcing 0.50mm
    summary_single_non_diy = run_rust_autorouter(
        board, grid_step_mm=0.5, layer_mode="single_f", diy_mode=False, min_trace_width_mm=0.20
    )
    assert summary_single_non_diy.routed_nets >= 4
    assert len(summary_single_non_diy.vias) == 0
    for seg in summary_single_non_diy.segments:
        assert seg.width >= 0.20 - 1e-6
    assert any(s.width < 0.50 - 1e-6 for s in summary_single_non_diy.segments)


def test_diy_mode_custom_width_and_two_layer_diy(tmp_path: Path):
    """When DIY mode is on, min width is 0.50mm even on two_layer, and wider custom widths work."""
    pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board, min_width_mm=0.50)

    sig_nets = [n for n in board.nets.values() if n.net_id != 0 and n.current_a == 0]
    assert len(sig_nets) >= 2
    sig_nets[0].track_width_mm = 0.30
    sig_nets[1].track_width_mm = 0.70

    summary = run_rust_autorouter(board, grid_step_mm=0.5, layer_mode="two_layer", diy_mode=True)
    assert summary.routed_nets >= 4
    for seg in summary.segments:
        assert seg.width >= 0.50 - 1e-6, f"Segment width {seg.width} < 0.50mm in DIY two_layer"
    assert any(abs(s.width - 0.70) < 1e-6 for s in summary.segments if s.net_id == sig_nets[1].net_id)


def test_recalculate_widths_and_manual_width_override(tmp_path: Path):
    """Switching min_width_mm 0.20 -> 0.50 -> 0.20 updates default nets cleanly and preserves overrides."""
    pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board, min_width_mm=0.20)

    sig_nets = [n for n in board.nets.values() if n.net_id != 0 and n.current_a == 0]
    pwr_nets = [n for n in board.nets.values() if n.net_id != 0 and n.current_a > 0]
    assert sig_nets and pwr_nets

    sig = sig_nets[0]
    manual_sig = sig_nets[1]
    pwr = pwr_nets[0]
    initial_pwr_w = pwr.track_width_mm

    assert sig.track_width_mm == 0.20
    engine.apply_manual_override(manual_sig, track_width_mm=0.35, min_width_mm=0.20)
    assert manual_sig.track_width_mm == 0.35

    # Switch to DIY min 0.50mm
    engine.recalculate_widths(board, min_width_mm=0.50)
    assert sig.track_width_mm == 0.50
    assert manual_sig.track_width_mm == 0.50
    assert pwr.track_width_mm >= max(0.50, initial_pwr_w)

    # Switch back to non-DIY min 0.20mm
    engine.recalculate_widths(board, min_width_mm=0.20)
    assert sig.track_width_mm == 0.20
    assert manual_sig.track_width_mm == 0.35


def test_ui_diy_toggle_and_width_selector(monkeypatch, tmp_path: Path):
    """UI defaults to non-DIY (min 0.20mm), switches to 0.50mm on DIY, and updates board nets."""
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from polaris_py.ui_main import PolarisMainWindow

    app = QApplication.instance() or QApplication([])
    win = PolarisMainWindow()
    try:
        assert not hasattr(win, "combo_scenario")
        assert not hasattr(win, "btn_load_scenario")
        assert not hasattr(win, "_on_load_scenario_clicked")

        assert not win.chk_diy.isChecked()
        assert abs(win.spin_min_width.minimum() - 0.20) < 1e-6
        assert abs(win.spin_min_width.value() - 0.20) < 1e-6

        # Toggle DIY on -> min jumps to 0.50mm
        win.chk_diy.setChecked(True)
        assert abs(win.spin_min_width.minimum() - 0.50) < 1e-6
        assert abs(win.spin_min_width.value() - 0.50) < 1e-6

        # Toggle DIY off -> min resets to 0.20mm
        win.chk_diy.setChecked(False)
        assert abs(win.spin_min_width.minimum() - 0.20) < 1e-6
        assert abs(win.spin_min_width.value() - 0.20) < 1e-6

        # Switching layer mode to single_f checks DIY and sets 0.50mm
        idx_single_f = win.combo_layer_mode.findData("single_f")
        idx_two = win.combo_layer_mode.findData("two_layer")
        assert idx_single_f >= 0 and idx_two >= 0
        win.combo_layer_mode.setCurrentIndex(idx_single_f)
        assert win.chk_diy.isChecked()
        assert abs(win.spin_min_width.value() - 0.50) < 1e-6

        win.combo_layer_mode.setCurrentIndex(idx_two)
        assert not win.chk_diy.isChecked()
        assert abs(win.spin_min_width.value() - 0.20) < 1e-6

        # Load a fixture board and verify dynamic width updates
        pcb_path = build_scenario_pcb("stepper_cnc", output_dir=tmp_path)
        win.load_board(str(pcb_path))
        assert win.board is not None
        sig_nets = [n for n in win.board.nets.values() if n.net_id != 0 and n.current_a == 0]
        assert sig_nets
        assert all(abs(n.track_width_mm - 0.20) < 1e-6 for n in sig_nets)

        win.spin_min_width.setValue(0.30)
        assert all(abs(n.track_width_mm - 0.30) < 1e-6 for n in sig_nets)

        win.chk_diy.setChecked(True)
        assert all(abs(n.track_width_mm - 0.50) < 1e-6 for n in sig_nets)
    finally:
        win.close()
        app.processEvents()


def test_no_pointless_or_overlapping_same_net_vias(tmp_path: Path):
    """Sloped B.Cu trace between B.Cu pads uses 0 vias; multi-via routes never overlap same-net vias."""
    import math

    # 1. Sloped B.Cu trace passing between two B.Cu SMD pads (no obstacles blocking B.Cu)
    pcb_path = tmp_path / "sloped_bcu.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG"), Net(2, "PAD_L"), Net(3, "PAD_R")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=30, Y=30), layer="Edge.Cuts"))

    fp = Footprint()
    fp.entryName = "Test:Pads"
    fp.properties = {"Reference": "U1", "Value": "TEST"}
    fp.position = Position(X=15, Y=15)
    fp.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-2, Y=-7), size=Position(X=1.0, Y=1.0), layers=["B.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=4, Y=7), size=Position(X=1.0, Y=1.0), layers=["B.Cu"], net=b.nets[1]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=-2.5, Y=0), size=Position(X=2.2, Y=2.2), layers=["B.Cu"], net=b.nets[2]),
        Pad(number="4", type="smd", shape="rect", position=Position(X=3.5, Y=1.5), size=Position(X=2.2, Y=2.2), layers=["B.Cu"], net=b.nets[3]),
    ]
    b.footprints = [fp]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    summary = run_rust_autorouter(board, grid_step_mm=0.25)
    assert summary.routed_nets == 1
    assert len(summary.vias) == 0, f"Unexpected vias on clear B.Cu trace: {summary.vias}"

    # 2. Multi-via crossing scenario: verify no two vias on the same net overlap
    dense_path = tmp_path / "dense_via_spacing.kicad_pcb"
    b2 = Board.create_new()
    b2.nets = [Net(0, "")] + [Net(i, f"N_{i}") for i in range(1, 9)]
    b2.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))
    left = Footprint()
    left.entryName = "Connector_PinHeader:PinHeader_1x08"
    left.properties = {"Reference": "J1", "Value": "L"}
    left.position = Position(X=8, Y=10)
    left.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=0, Y=i * 1.2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b2.nets[i + 1])
        for i in range(8)
    ]
    right = Footprint()
    right.entryName = "Connector_PinHeader:PinHeader_1x08"
    right.properties = {"Reference": "J2", "Value": "R"}
    right.position = Position(X=32, Y=10)
    right.pads = [
        Pad(number=str(i + 1), type="smd", shape="rect", position=Position(X=0, Y=i * 1.2), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b2.nets[8 - i])
        for i in range(8)
    ]
    b2.footprints = [left, right]
    b2.to_file(str(dense_path))

    board2 = load_kicad_pcb(dense_path)
    summary2 = run_rust_autorouter(board2, grid_step_mm=0.25)
    assert summary2.routed_nets == 8
    for i, va in enumerate(summary2.vias):
        for vb in summary2.vias[i + 1 :]:
            if va.net_id == vb.net_id:
                dist = math.hypot(va.x - vb.x, va.y - vb.y)
                assert dist >= va.size + 0.2 - 1e-3, f"Same-net vias too close ({dist:.4f}mm): {va}, {vb}"


def _drc_and_quality_audit(board, summary):
    """Run full DRC, connectivity, outline containment, and octilinear path-quality checks."""
    import math
    from collections import defaultdict

    def dist_pt_seg(px, py, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-12:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    def orient(ax, ay, bx, by, cx, cy):
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)

    def segs_intersect(ax, ay, bx, by, cx, cy, dx, dy):
        o1, o2 = orient(ax, ay, bx, by, cx, cy), orient(ax, ay, bx, by, dx, dy)
        o3, o4 = orient(cx, cy, dx, dy, ax, ay), orient(cx, cy, dx, dy, bx, by)
        return (o1 * o2 < 0) and (o3 * o4 < 0)

    def dist_seg_seg(ax, ay, bx, by, cx, cy, dx, dy):
        if segs_intersect(ax, ay, bx, by, cx, cy, dx, dy):
            return 0.0
        return min(
            dist_pt_seg(ax, ay, cx, cy, dx, dy),
            dist_pt_seg(bx, by, cx, cy, dx, dy),
            dist_pt_seg(cx, cy, ax, ay, bx, by),
            dist_pt_seg(dx, dy, ax, ay, bx, by),
        )

    def dist_pt_rect(px, py, rx1, ry1, rx2, ry2):
        return math.hypot(px - max(rx1, min(rx2, px)), py - max(ry1, min(ry2, py)))

    def dist_seg_rect(x1, y1, x2, y2, rx1, ry1, rx2, ry2):
        if (rx1 <= x1 <= rx2 and ry1 <= y1 <= ry2) or (rx1 <= x2 <= rx2 and ry1 <= y2 <= ry2):
            return 0.0
        for ex1, ey1, ex2, ey2 in [(rx1, ry1, rx2, ry1), (rx2, ry1, rx2, ry2), (rx2, ry2, rx1, ry2), (rx1, ry2, rx1, ry1)]:
            if segs_intersect(x1, y1, x2, y2, ex1, ey1, ex2, ey2):
                return 0.0
        return min(
            dist_pt_rect(x1, y1, rx1, ry1, rx2, ry2),
            dist_pt_rect(x2, y2, rx1, ry1, rx2, ry2),
            dist_pt_seg(rx1, ry1, x1, y1, x2, y2),
            dist_pt_seg(rx2, ry1, x1, y1, x2, y2),
            dist_pt_seg(rx2, ry2, x1, y1, x2, y2),
            dist_pt_seg(rx1, ry2, x1, y1, x2, y2),
        )

    pads = [p for fp in board.footprints for p in fp.pads]
    segs = summary.segments
    vias = summary.vias
    seg_seg = seg_pad = via_pad = via_seg = via_via = 0

    for i in range(len(segs)):
        a = segs[i]
        for j in range(i + 1, len(segs)):
            b = segs[j]
            if a.net_id == b.net_id or a.layer != b.layer:
                continue
            if max(a.x1, a.x2) + 1.0 < min(b.x1, b.x2) or max(b.x1, b.x2) + 1.0 < min(a.x1, a.x2):
                continue
            if max(a.y1, a.y2) + 1.0 < min(b.y1, b.y2) or max(b.y1, b.y2) + 1.0 < min(a.y1, a.y2):
                continue
            if dist_seg_seg(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2) - (a.width + b.width) * 0.5 < 0.145:
                seg_seg += 1

    for s in segs:
        for p in pads:
            if p.net_id == s.net_id:
                continue
            if not (p.is_tht or "*.Cu" in p.layers or s.layer in p.layers):
                continue
            if max(s.x1, s.x2) + s.width + p.width + 1.0 < p.x or min(s.x1, s.x2) - s.width - p.width - 1.0 > p.x:
                continue
            if max(s.y1, s.y2) + s.width + p.height + 1.0 < p.y or min(s.y1, s.y2) - s.width - p.height - 1.0 > p.y:
                continue
            if dist_seg_rect(s.x1, s.y1, s.x2, s.y2, p.x - p.width / 2, p.y - p.height / 2, p.x + p.width / 2, p.y + p.height / 2) - s.width * 0.5 < 0.145:
                seg_pad += 1

    for i, v in enumerate(vias):
        for vb in vias[i + 1 :]:
            if v.net_id == vb.net_id:
                continue
            if math.hypot(v.x - vb.x, v.y - vb.y) - (v.size + vb.size) * 0.5 < 0.145:
                via_via += 1
        for p in pads:
            if p.net_id == v.net_id:
                continue
            if dist_pt_rect(v.x, v.y, p.x - p.width / 2, p.y - p.height / 2, p.x + p.width / 2, p.y + p.height / 2) - v.size * 0.5 < 0.145:
                via_pad += 1
        for s in segs:
            if s.net_id == v.net_id:
                continue
            if dist_pt_seg(v.x, v.y, s.x1, s.y1, s.x2, s.y2) - (v.size + s.width) * 0.5 < 0.145:
                via_seg += 1

    assert (seg_seg, seg_pad, via_pad, via_seg, via_via) == (0, 0, 0, 0, 0), (
        f"DRC violations: seg_seg={seg_seg}, seg_pad={seg_pad}, via_pad={via_pad}, via_seg={via_seg}, via_via={via_via}"
    )

    # Check electrical connectivity & geometry quality per routed net
    segs_by_net = defaultdict(list)
    vias_by_net = defaultdict(list)
    for s in segs:
        segs_by_net[s.net_id].append(s)
    for v in vias:
        vias_by_net[v.net_id].append(v)

    non45 = acute = 0
    for nid, nsegs in segs_by_net.items():
        net = board.nets[nid]
        nvias = vias_by_net[nid]

        # Union-Find connectivity
        items = [("pad", p.x, p.y, "BOTH" if (p.is_tht or "*.Cu" in p.layers) else (p.layers[0] if p.layers else "F.Cu")) for p in net.pads]
        edges = []
        for sg in nsegs:
            i1 = len(items)
            items.append(("s", sg.x1, sg.y1, sg.layer))
            i2 = len(items)
            items.append(("s", sg.x2, sg.y2, sg.layer))
            edges.append((i1, i2))
        for v in nvias:
            items.append(("v", v.x, v.y, "BOTH"))
        parent = list(range(len(items)))

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        for a, c in edges:
            ra, rc = find(a), find(c)
            if ra != rc:
                parent[ra] = rc
        for i in range(len(items)):
            _, x1, y1, l1 = items[i]
            for j in range(i + 1, len(items)):
                _, x2, y2, l2 = items[j]
                if l1 != "BOTH" and l2 != "BOTH" and l1 != l2:
                    continue
                if abs(x1 - x2) < 0.05 and abs(y1 - y2) < 0.05:
                    ra, rb = find(i), find(j)
                    if ra != rb:
                        parent[ra] = rb
        roots = {find(i) for i in range(len(net.pads))}
        assert len(roots) == 1, f"Open circuit in net {net.name}: {len(roots)} components"

        adj = defaultdict(list)
        for sg in nsegs:
            dx, dy = sg.x2 - sg.x1, sg.y2 - sg.y1
            l = math.hypot(dx, dy)
            if l > 0.05:
                ang = math.degrees(math.atan2(dy, dx)) % 45.0
                if min(ang, 45.0 - ang) > 2.0:
                    non45 += 1
            if l >= 1e-4:
                adj[(round(sg.x1, 3), round(sg.y1, 3), sg.layer)].append((dx / l, dy / l))
                adj[(round(sg.x2, 3), round(sg.y2, 3), sg.layer)].append((-dx / l, -dy / l))
        for vecs in adj.values():
            if len(vecs) == 2:
                dot = vecs[0][0] * vecs[1][0] + vecs[0][1] * vecs[1][1]
                if 0.05 < dot <= 0.7:
                    acute += 1

    assert non45 == 0, f"Found {non45} non-octilinear segments"
    assert acute == 0, f"Found {acute} acute angles"


def test_real_pcb_pad_orientations_no_overlap():
    """KiCad pad_angle is absolute; rotated footprints must not produce overlapping pads."""
    import math

    root = Path(__file__).resolve().parent.parent
    for fname in ("candientu.kicad_pcb", "numpad.kicad_pcb", "lantern.kicad_pcb"):
        pcb = root / fname
        if not pcb.exists():
            continue
        board = load_kicad_pcb(pcb)
        pads = [p for fp in board.footprints for p in fp.pads if p.net_id != 0]
        min_gap = 999.0
        for i in range(len(pads)):
            a = pads[i]
            for j in range(i + 1, len(pads)):
                c = pads[j]
                if a.net_id == c.net_id or a.ref != c.ref:
                    continue
                al = set(a.layers) | ({"F.Cu", "B.Cu"} if a.is_tht or "*.Cu" in a.layers else set())
                cl = set(c.layers) | ({"F.Cu", "B.Cu"} if c.is_tht or "*.Cu" in c.layers else set())
                if not ((al & cl) & {"F.Cu", "B.Cu"}):
                    continue
                dx = max(0.0, abs(a.x - c.x) - (a.width + c.width) * 0.5)
                dy = max(0.0, abs(a.y - c.y) - (a.height + c.height) * 0.5)
                min_gap = min(min_gap, math.hypot(dx, dy))
        assert min_gap >= 0.40, f"{fname} has overlapping/too-tight pads: min_gap={min_gap:.3f}mm"


def test_real_pcb_routing_quality_and_drc():
    """Verify 100% completion, 0 DRC, 0 open circuits, and clean octilinear paths on real user PCBs."""
    root = Path(__file__).resolve().parent.parent
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))

    # 1. candientu.kicad_pcb (two_layer & single_b, stripping existing traces in memory)
    can_path = root / "candientu.kicad_pcb"
    if can_path.exists():
        b_can = load_kicad_pcb(can_path)
        engine.classify_board(b_can)
        b_can.segments = []
        b_can.vias = []
        s_two = run_rust_autorouter(b_can, grid_step_mm=0.25, layer_mode="two_layer")
        assert s_two.routed_nets == s_two.total_nets == 21
        assert len(s_two.vias) <= 4
        _drc_and_quality_audit(b_can, s_two)

        b_can_1 = load_kicad_pcb(can_path)
        engine.classify_board(b_can_1)
        b_can_1.segments = []
        b_can_1.vias = []
        s_one = run_rust_autorouter(b_can_1, grid_step_mm=0.5, layer_mode="single_b", diy_mode=False)
        assert s_one.routed_nets == s_one.total_nets == 21
        assert len(s_one.vias) == 0
        _drc_and_quality_audit(b_can_1, s_one)

    # 2. numpad.kicad_pcb (two_layer)
    num_path = root / "numpad.kicad_pcb"
    if num_path.exists():
        b_num = load_kicad_pcb(num_path)
        engine.classify_board(b_num)
        b_num.segments = []
        b_num.vias = []
        s_num = run_rust_autorouter(b_num, grid_step_mm=0.25, layer_mode="two_layer")
        assert s_num.routed_nets == s_num.total_nets == 56
        assert len(s_num.vias) <= 145
        _drc_and_quality_audit(b_num, s_num)

    # 3. lantern.kicad_pcb (two_layer on connected nets, stripping 2775 existing segments)
    lan_path = root / "lantern.kicad_pcb"
    if lan_path.exists():
        b_lan = load_kicad_pcb(lan_path)
        engine.classify_board(b_lan)
        b_lan.segments = []
        b_lan.vias = []
        sel = {nid for nid, n in b_lan.nets.items() if nid != 0 and len(n.pads) >= 2 and not n.name.startswith("unconnected-(")}
        s_lan = run_rust_autorouter(b_lan, selected_net_ids=sel, grid_step_mm=0.5, layer_mode="two_layer")
        assert s_lan.routed_nets == s_lan.total_nets == 3
        assert len(s_lan.vias) <= 130
        _drc_and_quality_audit(b_lan, s_lan)

    # 4. Empty board Thuctapdientu.kicad_pcb
    empty_path = root / "Thuctapdientu.kicad_pcb"
    if empty_path.exists():
        b_emp = load_kicad_pcb(empty_path)
        engine.classify_board(b_emp)
        s_emp = run_rust_autorouter(b_emp, grid_step_mm=0.25)
        assert s_emp.routed_nets == 0 and s_emp.total_nets == 0


def test_avoids_threading_between_close_pins_on_spacious_pcb(tmp_path: Path):
    """Router detours around a 2.54mm pin header row instead of threading between close pins."""
    pcb_path = tmp_path / "avoid_pin_row.kicad_pcb"
    b = Board.create_new()
    b.nets = [Net(0, ""), Net(1, "SIG_DETOUR"), Net(2, "PIN_A"), Net(3, "PIN_B"), Net(4, "PIN_C"), Net(5, "PIN_D")]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=50, Y=40), layer="Edge.Cuts"))

    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "SRC"}
    u1.position = Position(X=25, Y=10)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=1.0, Y=1.0), layers=["F.Cu"], net=b.nets[1]),
    ]

    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "DST"}
    u2.position = Position(X=25, Y=30)
    u2.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=0), size=Position(X=1.0, Y=1.0), layers=["F.Cu"], net=b.nets[1]),
    ]

    # 4-pin 2.54mm THT header directly across the middle (x = 21.19 .. 28.81, y = 20)
    hdr = Footprint()
    hdr.entryName = "Connector_PinHeader:PinHeader_1x04"
    hdr.properties = {"Reference": "J1", "Value": "HDR"}
    hdr.position = Position(X=21.19, Y=20)
    hdr.pads = [
        Pad(
            number=str(i + 1),
            type="thru_hole",
            shape="circle",
            position=Position(X=i * 2.54, Y=0),
            size=Position(X=1.6, Y=1.6),
            layers=["*.Cu"],
            net=b.nets[i + 2],
        )
        for i in range(4)
    ]

    b.footprints = [u1, u2, hdr]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    summary = run_rust_autorouter(board, selected_net_ids={1}, grid_step_mm=0.25, layer_mode="single_f", diy_mode=False)
    assert summary.routed_nets == 1
    for s in summary.segments:
        min_y, max_y = min(s.y1, s.y2), max(s.y1, s.y2)
        if min_y <= 21.0 and max_y >= 19.0:
            min_x, max_x = min(s.x1, s.x2), max(s.x1, s.x2)
            assert max_x < 19.8 or min_x > 30.2, f"Trace threaded too close/between pins: {s}"


def test_ground_net_detection_names_pins_and_false_positives(tmp_path: Path):
    """Detect GND aliases (VSS, 0V, EARTH, PE, VIN-, PWR_RTN, GND-pin nets) without false positives."""
    from polaris_py.inference import detect_ground_net, is_ground_name, is_ground_net
    from polaris_py.models import BoardData, FootprintInfo, NetInfo, PadInfo

    gnd_names = [
        "GND", "AGND", "DGND", "PGND", "GND1", "GROUND", "VSS", "VSSA", "AVSS",
        "0V", "0VDC", "EARTH", "CHASSIS", "SHIELD", "MASS", "MASSE",
        "PE", "FG", "PWR_RTN", "DC_RETURN", "VIN-", "VBAT-", "5V-", "PWR_COM",
    ]
    for name in gnd_names:
        assert is_ground_name(name), f"Expected '{name}' to be detected as ground"

    non_gnd_names = [
        "VCC", "5V", "3V3", "10V", "20V", "VEE", "-12V", "-5V",
        "USB_D-", "CAN-", "A-", "B-", "OUT-", "IN-", "COM", "VCOM", "PE0", "SDA", "MOSI",
    ]
    for name in non_gnd_names:
        assert not is_ground_name(name), f"False positive ground detection for '{name}'"

    # Pin-inferred ground & IC driver ground width preservation
    pcb_path = tmp_path / "gnd_pins.kicad_pcb"
    b = Board.create_new()
    b.nets = [
        Net(0, ""),
        Net(1, "Net-(C1-Pad2)"),
        Net(2, "0V"),
        Net(3, "VCC"),
        Net(4, "USB_D-"),
    ]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))
    u1 = Footprint()
    u1.entryName = "Package_QFN:DRV8825"
    u1.properties = {"Reference": "U1", "Value": "DRV8825"}
    u1.position = Position(X=15, Y=15)
    u1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-2, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=2, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[2]),
    ]
    c1 = Footprint()
    c1.entryName = "Capacitor_SMD:C_0805"
    c1.properties = {"Reference": "C1", "Value": "100nF"}
    c1.position = Position(X=25, Y=15)
    c1.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=-1, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[3]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=1, Y=0), size=Position(X=0.8, Y=0.8), layers=["F.Cu"], net=b.nets[1]),
    ]
    b.footprints = [u1, c1]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    # Attach pin_name "GND" to U1 pad 1 (simulating KiCad pinfunction)
    board.nets[1].pads[0].pin_name = "GND"
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    assert board.nets[1].category == NetCategory.GROUND
    assert board.nets[1].track_width_mm > 0.4  # DRV8825 current sizing preserved
    assert board.nets[2].category == NetCategory.GROUND
    assert board.nets[2].track_width_mm >= 0.25  # Tier 1 1.0A sizing preserved
    assert board.nets[3].category == NetCategory.POWER
    assert board.nets[4].category == NetCategory.SIGNAL
    assert is_ground_net(board.nets[1])
    assert is_ground_net(board.nets[2])
    assert not is_ground_net(board.nets[3])

    # Manual override to/from GROUND
    engine.apply_manual_override(board.nets[1], category=NetCategory.SIGNAL)
    assert not is_ground_net(board.nets[1])
    engine.apply_manual_override(board.nets[4], category=NetCategory.GROUND)
    assert is_ground_net(board.nets[4])

    # Real numpad.kicad_pcb: Net-(D17-VDD) has GND pins -> Ground; Net-(D17-VSS) has 5V/VCC pins -> Power
    num_path = Path(__file__).resolve().parent.parent / "numpad.kicad_pcb"
    if num_path.exists():
        b_num = load_kicad_pcb(num_path)
        engine.classify_board(b_num)
        vdd_net = next(n for n in b_num.nets.values() if n.name == "Net-(D17-VDD)")
        vss_net = next(n for n in b_num.nets.values() if n.name == "Net-(D17-VSS)")
        assert vdd_net.category == NetCategory.GROUND
        assert vss_net.category != NetCategory.GROUND
        assert detect_ground_net(vdd_net)[0] is True


def test_non_gnd_prioritized_over_gnd_when_congested(tmp_path: Path):
    """When a single-layer corridor cannot fit all nets, non-GND nets must route and only GND may fail."""
    from polaris_py.models import SegmentInfo

    pcb_path = tmp_path / "gnd_last_congested.kicad_pcb"
    b = Board.create_new()
    b.nets = [
        Net(0, ""),
        Net(1, "0V"),       # Ground alias (must be lowest priority)
        Net(2, "SIG_1"),
        Net(3, "SIG_2"),
        Net(4, "WALL"),
    ]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=40, Y=30), layer="Edge.Cuts"))

    left = Footprint()
    left.entryName = "Connector_PinHeader:PinHeader_1x03"
    left.properties = {"Reference": "J1", "Value": "L"}
    left.position = Position(X=8, Y=15)
    left.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=0.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[2]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=0, Y=2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[3]),
    ]

    right = Footprint()
    right.entryName = "Connector_PinHeader:PinHeader_1x03"
    right.properties = {"Reference": "J2", "Value": "R"}
    right.position = Position(X=32, Y=15)
    right.pads = [
        Pad(number="1", type="smd", shape="rect", position=Position(X=0, Y=-2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[1]),
        Pad(number="2", type="smd", shape="rect", position=Position(X=0, Y=0.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[2]),
        Pad(number="3", type="smd", shape="rect", position=Position(X=0, Y=2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[3]),
    ]
    b.footprints = [left, right]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board, min_width_mm=0.20)
    # Build two F.Cu walls blocking y<=14.1 and y>=15.9 across x=20 (leaving 1.30mm clear gap: fits 2 traces on 0.25mm grid, not 3)
    board.segments.extend([
        SegmentInfo(20.0, 0.5, 20.0, 14.1, 0.5, "F.Cu", 4),
        SegmentInfo(20.0, 15.9, 20.0, 29.5, 0.5, "F.Cu", 4),
    ])

    summary = run_rust_autorouter(
        board, selected_net_ids={1, 2, 3}, grid_step_mm=0.25, layer_mode="single_f", diy_mode=False
    )
    routed_ids = {s.net_id for s in summary.segments}
    assert 2 in routed_ids and 3 in routed_ids, f"Non-GND nets sacrificed! failed={summary.failed_nets}"
    assert 1 not in routed_ids and "0V" in summary.failed_nets


def test_route_gnd_option_skip_ground_nets(tmp_path: Path):
    """When route_gnd=False, all ground nets (GND, VSS, 0V) are skipped while non-GND nets route."""
    pcb_path = tmp_path / "skip_gnd.kicad_pcb"
    b = Board.create_new()
    b.nets = [
        Net(0, ""),
        Net(1, "GND"),
        Net(2, "VSS"),
        Net(3, "0V"),
        Net(4, "5V"),
        Net(5, "SIG_A"),
    ]
    b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=50, Y=35), layer="Edge.Cuts"))
    u1 = Footprint()
    u1.entryName = "Package_SO:SOIC-8"
    u1.properties = {"Reference": "U1", "Value": "SRC"}
    u1.position = Position(X=12, Y=17)
    u1.pads = [
        Pad(number=str(i), type="smd", shape="rect", position=Position(X=0, Y=(i - 3) * 2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[i])
        for i in range(1, 6)
    ]
    u2 = Footprint()
    u2.entryName = "Package_SO:SOIC-8"
    u2.properties = {"Reference": "U2", "Value": "DST"}
    u2.position = Position(X=38, Y=17)
    u2.pads = [
        Pad(number=str(i), type="smd", shape="rect", position=Position(X=0, Y=(i - 3) * 2.0), size=Position(X=0.6, Y=0.6), layers=["F.Cu"], net=b.nets[i])
        for i in range(1, 6)
    ]
    b.footprints = [u1, u2]
    b.to_file(str(pcb_path))

    board = load_kicad_pcb(pcb_path)
    engine = InferenceEngine(get_data_file("ic_driver_db.json"), get_data_file("motor_presets.json"))
    engine.classify_board(board)

    summary = run_rust_autorouter(board, grid_step_mm=0.5, route_gnd=False)
    assert set(summary.skipped_gnd_nets) == {"GND", "VSS", "0V"}
    assert summary.routed_nets == 2
    assert summary.total_nets == 2
    assert all(s.net_id in (4, 5) for s in summary.segments)
    assert all(v.net_id in (4, 5) for v in summary.vias)


def test_ui_route_gnd_checkbox(monkeypatch):
    """UI has 'Đi dây GND' checkbox checked by default and NetCategory.GROUND registered."""
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from polaris_py.ui_main import CATEGORY_COLORS, PolarisMainWindow

    assert NetCategory.GROUND in CATEGORY_COLORS
    app = QApplication.instance() or QApplication([])
    win = PolarisMainWindow()
    try:
        assert win.chk_route_gnd.isChecked() is True
        win.chk_route_gnd.setChecked(False)
        assert win.chk_route_gnd.isChecked() is False
        assert win.combo_category.findData(NetCategory.GROUND) >= 0
    finally:
        win.close()
        app.processEvents()






