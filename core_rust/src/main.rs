mod auto_placer;
mod bus_bundler;
mod drc_rtree;
mod grid_astar;
mod length_matcher;
mod path_smoother;
mod types;

use std::collections::{HashMap, HashSet};
use std::env;
use std::io::{self, Read};
use std::time::Instant;

use auto_placer::run_auto_placer;
use bus_bundler::route_bus_bundle;
use drc_rtree::{dist2_point_to_segment, DrcIndex, DrcItem, LayerMask, OutlineGuard};
use grid_astar::{
    route_tree_to_pad_advanced, AstarConfig, AstarOutcome, GridSpec, HistoryGrid, TreeSource,
};
use length_matcher::{compute_net_lengths, match_net_lengths};
use path_smoother::smooth_net_routes;
use types::{
    NetRouteTask, PlacementRequest, Point2D, RoutedSegment, RoutedVia, RoutingRequest,
    RoutingResponse, RoutingStats, UnroutedNetInfo,
};

const DIY_MIN_WIDTH_MM: f64 = 0.5;
const STANDARD_MIN_WIDTH_MM: f64 = 0.2;
const MAX_RIPUP_ITERS: usize = 25;

fn pad_layer_mask(p: &Point2D) -> LayerMask {
    if p.layers.is_empty() && !p.is_tht {
        return LayerMask::Both;
    }
    LayerMask::from_layers(&p.layers, p.is_tht)
}

fn bbox_span(task: &NetRouteTask) -> f64 {
    if task.pads.is_empty() {
        return 0.0;
    }
    let mut min_x = f64::MAX;
    let mut min_y = f64::MAX;
    let mut max_x = f64::MIN;
    let mut max_y = f64::MIN;
    for p in &task.pads {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
        max_x = max_x.max(p.x);
        max_y = max_y.max(p.y);
    }
    (max_x - min_x) + (max_y - min_y)
}

fn is_power_or_high_current(task: &NetRouteTask) -> bool {
    let cat = task.category.to_lowercase();
    cat.contains("power") || cat.contains("high-current") || cat.contains("motor")
}

fn is_vss_token(tok: &str) -> bool {
    let rest = if tok.starts_with("VSS") {
        &tok[3..]
    } else if tok.len() >= 4
        && matches!(tok.as_bytes()[0], b'A' | b'D' | b'P' | b'M' | b'S' | b'E')
        && tok[1..].starts_with("VSS")
    {
        &tok[4..]
    } else {
        return false;
    };
    if rest.is_empty() || rest == "IO" || rest == "CORE" {
        return true;
    }
    rest.chars()
        .all(|c| matches!(c, 'A' | 'D' | 'P' | 'M' | '0'..='9'))
}

fn is_ground_name(name: &str) -> bool {
    let upper = name.trim().to_uppercase();
    if upper.is_empty() {
        return false;
    }
    let stripped = upper.trim_start_matches(&['/', '+', '~'][..]);
    if upper.contains("GND") || upper.contains("GROUND") {
        return true;
    }
    let alnum_tokens: Vec<&str> = upper
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|t| !t.is_empty())
        .collect();
    let pm_tokens: Vec<&str> = upper
        .split(|c: char| !c.is_ascii_alphanumeric() && c != '+' && c != '-')
        .filter(|t| !t.is_empty())
        .collect();

    if alnum_tokens.iter().any(|&t| {
        is_vss_token(t)
            || matches!(
                t,
                "0V" | "0VDC" | "EARTH" | "CHASSIS" | "SHIELD" | "MASS" | "MASSE"
            )
    }) {
        return true;
    }
    if matches!(
        stripped,
        "0V" | "0_V" | "0VDC" | "V0" | "PE" | "FG" | "RTN" | "RETURN"
    ) {
        return true;
    }
    let has_rtn = alnum_tokens
        .iter()
        .any(|&t| t == "RTN" || t == "RETURN");
    if has_rtn
        && alnum_tokens.iter().any(|&t| {
            matches!(
                t,
                "PWR"
                    | "POWER"
                    | "DC"
                    | "BAT"
                    | "BATT"
                    | "VBAT"
                    | "VIN"
                    | "V"
                    | "0V"
                    | "SUPPLY"
                    | "MAIN"
                    | "SYS"
                    | "BUS"
                    | "MOT"
                    | "MOTOR"
                    | "12V"
                    | "24V"
                    | "5V"
                    | "3V3"
                    | "48V"
                    | "36V"
            )
        })
    {
        return true;
    }
    let has_com = alnum_tokens
        .iter()
        .any(|&t| t == "COM" || t == "COMMON");
    if has_com
        && alnum_tokens
            .iter()
            .any(|&t| matches!(t, "PWR" | "POWER" | "DC" | "0V" | "SUPPLY" | "NEG"))
    {
        return true;
    }
    let is_neg_rail = |t: &str| {
        matches!(
            t,
            "V-" | "VIN-"
                | "VBAT-"
                | "BAT-"
                | "BATT-"
                | "PWR-"
                | "POWER-"
                | "DC-"
                | "DCIN-"
                | "SUPPLY-"
                | "VCC-"
                | "VDD-"
                | "5V-"
                | "3V3-"
                | "3.3V-"
                | "12V-"
                | "24V-"
                | "36V-"
                | "48V-"
                | "VBUS-"
                | "VMOT-"
                | "VS-"
        )
    };
    if is_neg_rail(stripped) || pm_tokens.iter().any(|&t| is_neg_rail(t)) {
        return true;
    }
    if alnum_tokens.contains(&"NEG")
        && alnum_tokens.iter().any(|&t| {
            matches!(
                t,
                "PWR" | "POWER" | "DC" | "BAT" | "BATT" | "VBAT" | "VIN" | "SUPPLY" | "V" | "MAIN"
            )
        })
    {
        return true;
    }
    false
}

fn is_ground_task(task: &NetRouteTask) -> bool {
    if let Some(b) = task.is_ground {
        return b;
    }
    task.category.to_lowercase().contains("ground") || is_ground_name(&task.net_name)
}

#[inline]
fn routing_score(routed_ids: &HashSet<i32>, gnd_net_ids: &HashSet<i32>) -> (usize, usize) {
    let total = routed_ids.len();
    let gnd_cnt = routed_ids
        .iter()
        .filter(|id| gnd_net_ids.contains(id))
        .count();
    (total.saturating_sub(gnd_cnt), total)
}

fn rebuild_drc(
    initial_items: &[DrcItem],
    board_outline: &[Point2D],
    outline_margin: Option<f64>,
    net_segs: &HashMap<i32, Vec<RoutedSegment>>,
    net_vias: &HashMap<i32, Vec<RoutedVia>>,
) -> DrcIndex {
    let mut drc = DrcIndex::new(initial_items.to_vec());
    if let Some(margin) = outline_margin {
        let guard = OutlineGuard::from_points(board_outline);
        if guard.is_active() {
            drc.set_outline(guard, margin);
        }
    }
    for segs in net_segs.values() {
        for s in segs {
            drc.insert_segment(
                s.x1,
                s.y1,
                s.x2,
                s.y2,
                s.width,
                s.net_id,
                LayerMask::from_layer_str(&s.layer),
            );
        }
    }
    for vias in net_vias.values() {
        for v in vias {
            drc.insert_via(v.x, v.y, v.size, v.net_id);
        }
    }
    drc
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mode_place = args.windows(2).any(|w| w[0] == "--mode" && w[1] == "place");

    let mut input = String::new();
    if let Err(e) = io::stdin().read_to_string(&mut input) {
        eprintln!("Failed to read stdin: {e}");
        std::process::exit(1);
    }

    if mode_place {
        let req: PlacementRequest = match serde_json::from_str(&input) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("Invalid placement request JSON: {e}");
                std::process::exit(1);
            }
        };
        let resp = run_auto_placer(req);
        println!(
            "{}",
            serde_json::to_string(&resp).expect("Failed to serialize PlacementResponse")
        );
        return;
    }

    let req: RoutingRequest = match serde_json::from_str(&input) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Invalid routing request JSON: {e}");
            std::process::exit(1);
        }
    };

    let resp = run_router(req);
    println!(
        "{}",
        serde_json::to_string(&resp).expect("Failed to serialize RoutingResponse")
    );
}

fn add_grid_taps_for_segment(
    grid: &GridSpec,
    seg: &RoutedSegment,
    taps: &mut Vec<(i32, i32, u8)>,
    tap_set: &mut HashSet<(i32, i32, u8)>,
    all_pts: &mut Vec<(f64, f64)>,
) {
    let layer_u8 = if seg.layer == "B.Cu" { 1 } else { 0 };
    let dx = seg.x2 - seg.x1;
    let dy = seg.y2 - seg.y1;
    let len = (dx * dx + dy * dy).sqrt();
    let steps = (len / (grid.step * 0.5)).ceil().max(1.0) as usize;
    for i in 0..=steps {
        let t = i as f64 / steps as f64;
        let px = seg.x1 + dx * t;
        let py = seg.y1 + dy * t;
        let (gx, gy) = grid.to_grid(px, py);
        let (wx, wy) = grid.to_world(gx, gy);
        if dist2_point_to_segment(wx, wy, seg.x1, seg.y1, seg.x2, seg.y2) <= 0.02_f64.powi(2) {
            if tap_set.insert((gx, gy, layer_u8)) {
                taps.push((gx, gy, layer_u8));
                all_pts.push((wx, wy));
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn route_single_net_from_root(
    task: &NetRouteTask,
    root_idx: usize,
    grid: &GridSpec,
    drc: &mut DrcIndex,
    allowed_layers: LayerMask,
    allow_via: bool,
    pad_repulsion_mm: f64,
    min_width_mm: f64,
    via_cost_override: Option<i32>,
    allow_congestion: bool,
    present_penalty: i32,
    history: Option<&HistoryGrid>,
    allow_via_in_pad: bool,
) -> Result<(Vec<RoutedSegment>, Vec<RoutedVia>), (f64, f64, String)> {
    if task.pads.len() < 2 {
        return Err((0.0, 0.0, "Net has fewer than 2 pads".to_string()));
    }

    let eff_width = task.track_width_mm.max(min_width_mm);
    let eff_neck = task.neck_down_width_mm.map(|w| w.max(min_width_mm));
    let eff_via_cost = via_cost_override.unwrap_or(task.via_cost);
    let mut net_segs: Vec<RoutedSegment> = Vec::new();
    let mut net_vias: Vec<RoutedVia> = Vec::new();

    let root_p = &task.pads[root_idx];
    let mut routed_pads: Vec<Point2D> = vec![root_p.clone()];
    let mut grid_taps: Vec<(i32, i32, u8)> = Vec::new();
    let mut tap_set: HashSet<(i32, i32, u8)> = HashSet::new();
    let mut all_routed_pts: Vec<(f64, f64)> = vec![(root_p.x, root_p.y)];
    let mut remaining: Vec<usize> = (0..task.pads.len()).filter(|&i| i != root_idx).collect();
    let mut min_used_repulsion = pad_repulsion_mm;

    while !remaining.is_empty() {
        let mut best_r_pos = 0usize;
        let mut best_d2 = f64::MAX;
        for (r_pos, &r_idx) in remaining.iter().enumerate() {
            let rp = &task.pads[r_idx];
            for &(cx, cy) in &all_routed_pts {
                let d2 = (cx - rp.x).powi(2) + (cy - rp.y).powi(2);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_r_pos = r_pos;
                }
            }
        }
        let goal_idx = remaining.remove(best_r_pos);
        let goal_p = &task.pads[goal_idx];
        let goal_mask = pad_layer_mask(goal_p);
        let goal_esc = (goal_p.escape_dx, goal_p.escape_dy);

        let mut sources: Vec<TreeSource> = Vec::with_capacity(routed_pads.len() + grid_taps.len());
        for p in &routed_pads {
            sources.push(TreeSource::Pad {
                x: p.x,
                y: p.y,
                layers: pad_layer_mask(p),
                escape: (p.escape_dx, p.escape_dy),
            });
        }
        for &(gx, gy, layer) in &grid_taps {
            sources.push(TreeSource::GridTap { gx, gy, layer });
        }

        let mut routed_pair: Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> = None;
        let mut last_jam = (goal_p.x, goal_p.y, "No clear route".to_string());
        let mut used_repulsion = pad_repulsion_mm;

        // Pass 1: Standard width + full pad repulsion (single multi-source Steiner A*)
        let cfg1 = AstarConfig {
            allow_congestion,
            present_penalty,
            history,
            start_escape: (0.0, 0.0),
            goal_escape: goal_esc,
            allow_via_in_pad: false,
            enable_parallel_hug: false,
        };
        match route_tree_to_pad_advanced(
            grid,
            drc,
            &sources,
            (goal_p.x, goal_p.y),
            goal_mask,
            eff_width,
            eff_neck,
            task.clearance_mm,
            task.via_size_mm,
            task.via_drill_mm,
            task.net_id,
            &[],
            &task.guide_path,
            allow_via,
            110_000,
            eff_via_cost,
            allowed_layers,
            pad_repulsion_mm,
            true,
            &cfg1,
        ) {
            AstarOutcome::Routed(segs, vias) => routed_pair = Some((segs, vias)),
            AstarOutcome::Failed { jam_x, jam_y, reason } => last_jam = (jam_x, jam_y, reason),
        }

        // Pass 2: Neck-down width, half pad repulsion, allow_via_in_pad
        let pass2_w = eff_neck.unwrap_or(eff_width).max(min_width_mm);
        let terminal_hard_blocked = !allow_via
            && pass2_w >= eff_width - 1e-6
            && last_jam.2.contains("completely blocked");
        let budget_exhausted_no_via = !allow_via && last_jam.2.contains("expansion budget exhausted");
        if routed_pair.is_none() && !terminal_hard_blocked && !budget_exhausted_no_via {
            let cfg2 = AstarConfig {
                allow_congestion,
                present_penalty,
                history,
                start_escape: (0.0, 0.0),
                goal_escape: goal_esc,
                allow_via_in_pad,
                enable_parallel_hug: false,
            };
            match route_tree_to_pad_advanced(
                grid,
                drc,
                &sources,
                (goal_p.x, goal_p.y),
                goal_mask,
                pass2_w,
                Some(pass2_w),
                task.clearance_mm,
                task.via_size_mm,
                task.via_drill_mm,
                task.net_id,
                &[],
                &task.guide_path,
                allow_via,
                140_000,
                if allow_via {
                    eff_via_cost.min(5500).max(3000)
                } else {
                    eff_via_cost
                },
                allowed_layers,
                pad_repulsion_mm * 0.5,
                true,
                &cfg2,
            ) {
                AstarOutcome::Routed(segs, vias) => {
                    used_repulsion = pad_repulsion_mm * 0.5;
                    routed_pair = Some((segs, vias));
                }
                AstarOutcome::Failed { jam_x, jam_y, reason } => last_jam = (jam_x, jam_y, reason),
            }
        }

        // Pass 3: Higher budget multi-via fallback when vias are allowed
        if routed_pair.is_none() && allow_via {
            let cfg3 = AstarConfig {
                allow_congestion,
                present_penalty,
                history,
                start_escape: (0.0, 0.0),
                goal_escape: goal_esc,
                allow_via_in_pad,
                enable_parallel_hug: false,
            };
            match route_tree_to_pad_advanced(
                grid,
                drc,
                &sources,
                (goal_p.x, goal_p.y),
                goal_mask,
                pass2_w,
                Some(pass2_w),
                task.clearance_mm,
                task.via_size_mm,
                task.via_drill_mm,
                task.net_id,
                &[],
                &task.guide_path,
                true,
                220_000,
                eff_via_cost.min(4000).max(3000),
                allowed_layers,
                0.0,
                true,
                &cfg3,
            ) {
                AstarOutcome::Routed(segs, vias) => {
                    used_repulsion = 0.0;
                    routed_pair = Some((segs, vias));
                }
                AstarOutcome::Failed { jam_x, jam_y, reason } => last_jam = (jam_x, jam_y, reason),
            }
        }

        if let Some((segs, vias)) = routed_pair {
            min_used_repulsion = min_used_repulsion.min(used_repulsion);
            for s in &segs {
                let lmask = LayerMask::from_layer_str(&s.layer);
                drc.insert_segment(s.x1, s.y1, s.x2, s.y2, s.width, s.net_id, lmask);
                add_grid_taps_for_segment(grid, s, &mut grid_taps, &mut tap_set, &mut all_routed_pts);
            }
            for v in &vias {
                drc.insert_via(v.x, v.y, v.size, v.net_id);
                let (gx, gy) = grid.to_grid(v.x, v.y);
                let (wx, wy) = grid.to_world(gx, gy);
                if (wx - v.x).abs() < 0.02 && (wy - v.y).abs() < 0.02 {
                    for l_u8 in [0u8, 1u8] {
                        if tap_set.insert((gx, gy, l_u8)) {
                            grid_taps.push((gx, gy, l_u8));
                        }
                    }
                }
                all_routed_pts.push((v.x, v.y));
            }
            routed_pads.push(goal_p.clone());
            all_routed_pts.push((goal_p.x, goal_p.y));
            net_segs.extend(segs);
            net_vias.extend(vias);
        } else {
            drc.remove_net(task.net_id);
            return Err(last_jam);
        }
    }

    if !allow_congestion {
        drc.remove_net(task.net_id);
        let (sm_segs, sm_vias) = smooth_net_routes(
            task,
            net_segs,
            net_vias,
            drc,
            grid.step,
            allowed_layers,
            min_used_repulsion,
        );
        for s in &sm_segs {
            drc.insert_segment(
                s.x1,
                s.y1,
                s.x2,
                s.y2,
                s.width,
                s.net_id,
                LayerMask::from_layer_str(&s.layer),
            );
        }
        for v in &sm_vias {
            drc.insert_via(v.x, v.y, v.size, v.net_id);
        }
        return Ok((sm_segs, sm_vias));
    }

    Ok((net_segs, net_vias))
}

#[allow(clippy::too_many_arguments)]
fn route_single_net_ex(
    task: &NetRouteTask,
    grid: &GridSpec,
    drc: &mut DrcIndex,
    allowed_layers: LayerMask,
    allow_via: bool,
    pad_repulsion_mm: f64,
    min_width_mm: f64,
    via_cost_override: Option<i32>,
    allow_congestion: bool,
    present_penalty: i32,
    history: Option<&HistoryGrid>,
    allow_via_in_pad: bool,
) -> Result<(Vec<RoutedSegment>, Vec<RoutedVia>), (f64, f64, String)> {
    match route_single_net_from_root(
        task,
        0,
        grid,
        drc,
        allowed_layers,
        allow_via,
        pad_repulsion_mm,
        min_width_mm,
        via_cost_override,
        allow_congestion,
        present_penalty,
        history,
        allow_via_in_pad,
    ) {
        Ok(res) => Ok(res),
        Err(err0) => {
            if task.pads.len() >= 3 {
                let alt_root = task.pads.len() / 2;
                route_single_net_from_root(
                    task,
                    alt_root,
                    grid,
                    drc,
                    allowed_layers,
                    allow_via,
                    pad_repulsion_mm,
                    min_width_mm,
                    via_cost_override,
                    allow_congestion,
                    present_penalty,
                    history,
                    allow_via_in_pad,
                )
            } else {
                Err(err0)
            }
        }
    }
}

fn build_initial_drc_items(req: &RoutingRequest) -> Vec<DrcItem> {
    let mut initial_items: Vec<DrcItem> =
        Vec::with_capacity(req.pads.len() + req.existing_segments.len());
    for pad in &req.pads {
        let hw = pad.width * 0.5;
        let hh = pad.height * 0.5;
        initial_items.push(DrcItem::pad(
            pad.x - hw,
            pad.y - hh,
            pad.x + hw,
            pad.y + hh,
            pad.net_id,
            LayerMask::from_layers(&pad.layers, pad.is_tht),
        ));
    }
    for seg in &req.existing_segments {
        initial_items.push(DrcItem::segment(
            seg.x1,
            seg.y1,
            seg.x2,
            seg.y2,
            seg.width,
            seg.net_id,
            LayerMask::from_layer_str(&seg.layer),
            false,
        ));
    }
    initial_items
}

fn run_router(mut req: RoutingRequest) -> RoutingResponse {
    let is_diy_mode = req
        .diy_mode
        .unwrap_or_else(|| matches!(req.layer_mode.as_str(), "single_f" | "single_b"));
    let mode_floor = if is_diy_mode {
        DIY_MIN_WIDTH_MM
    } else {
        STANDARD_MIN_WIDTH_MM
    };
    let min_width_mm = req
        .min_trace_width_mm
        .unwrap_or(mode_floor)
        .max(mode_floor);

    if min_width_mm > 0.0 {
        for task in &mut req.tasks {
            if task.track_width_mm < min_width_mm {
                task.track_width_mm = min_width_mm;
            }
            if let Some(nd) = task.neck_down_width_mm {
                task.neck_down_width_mm = Some(nd.max(min_width_mm));
            }
        }
    }

    let initial_items = build_initial_drc_items(&req);

    let (allowed_layers, allow_via) = match req.layer_mode.as_str() {
        "single_f" => (LayerMask::Front, false),
        "single_b" => (LayerMask::Back, false),
        _ => (LayerMask::Both, true),
    };

    let board_area = (req.bbox[2] - req.bbox[0]).abs() * (req.bbox[3] - req.bbox[1]).abs();
    let pad_area: f64 = req.pads.iter().map(|p| p.width * p.height).sum();
    let density = if board_area > 1.0 {
        pad_area / board_area
    } else {
        1.0
    };
    let pad_repulsion_mm = if density < 0.08 {
        1.5
    } else if density < 0.16 {
        1.0
    } else {
        0.65
    };

    let mut drc = DrcIndex::new(initial_items.clone());
    let mut outline_margin: Option<f64> = None;
    if req.board_outline.len() >= 3 {
        let guard = OutlineGuard::from_points(&req.board_outline);
        if guard.is_active() {
            let mut all_inside = true;
            let mut min_pad_edge = f64::MAX;
            for t in &req.tasks {
                for p in &t.pads {
                    if !guard.contains_point(p.x, p.y) {
                        all_inside = false;
                        break;
                    }
                    min_pad_edge = min_pad_edge.min(guard.min_dist_to_edge(p.x, p.y));
                }
                if !all_inside {
                    break;
                }
            }
            if all_inside {
                let margin = if min_pad_edge < 0.25 {
                    (min_pad_edge * 0.5).max(0.02)
                } else {
                    0.15
                };
                drc.set_outline(guard, margin);
                outline_margin = Some(margin);
            }
        }
    }
    let step = req.grid_step_mm.clamp(0.1, 1.0);
    let grid = GridSpec::from_bbox(req.bbox, step);
    let fine_step = (step * 0.5).clamp(0.1, 0.125);
    let fine_grid = GridSpec::from_bbox(req.bbox, fine_step);

    // Dynamic Net Ordering: non-GND before GND -> priority desc -> via_cost desc -> bbox_span asc -> net_id asc
    req.tasks.sort_by(|a, b| {
        is_ground_task(a)
            .cmp(&is_ground_task(b))
            .then_with(|| b.priority.cmp(&a.priority))
            .then_with(|| b.via_cost.cmp(&a.via_cost))
            .then_with(|| {
                bbox_span(a)
                    .partial_cmp(&bbox_span(b))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| a.net_id.cmp(&b.net_id))
    });

    let gnd_net_ids: HashSet<i32> = req
        .tasks
        .iter()
        .filter(|t| is_ground_task(t))
        .map(|t| t.net_id)
        .collect();

    let task_idx_by_id: HashMap<i32, usize> = req
        .tasks
        .iter()
        .enumerate()
        .map(|(i, t)| (t.net_id, i))
        .collect();

    let mut net_segs: HashMap<i32, Vec<RoutedSegment>> = HashMap::new();
    let mut net_vias: HashMap<i32, Vec<RoutedVia>> = HashMap::new();
    let mut routed_net_ids: HashSet<i32> = HashSet::new();
    let mut bundled_net_ids: HashSet<i32> = HashSet::new();
    let mut bundled_groups: usize = 0;

    // 1. River Routing for Bus Groups (non-GND only, sorted deterministically)
    let mut bus_groups: HashMap<String, Vec<usize>> = HashMap::new();
    for (idx, task) in req.tasks.iter().enumerate() {
        if gnd_net_ids.contains(&task.net_id) {
            continue;
        }
        if let Some(bg) = &task.bus_group {
            if !bg.is_empty() && task.pads.len() == 2 {
                bus_groups.entry(bg.clone()).or_default().push(idx);
            }
        }
    }
    let mut sorted_bus_keys: Vec<String> = bus_groups.keys().cloned().collect();
    sorted_bus_keys.sort_by(|a, b| {
        let pa = bus_groups[a]
            .iter()
            .map(|&i| req.tasks[i].priority)
            .max()
            .unwrap_or(0);
        let pb = bus_groups[b]
            .iter()
            .map(|&i| req.tasks[i].priority)
            .max()
            .unwrap_or(0);
        pb.cmp(&pa).then_with(|| a.cmp(b))
    });

    for group_name in sorted_bus_keys {
        let indices = &bus_groups[&group_name];
        if indices.len() < 2 {
            continue;
        }
        let group_tasks: Vec<&NetRouteTask> = indices.iter().map(|&i| &req.tasks[i]).collect();
        if let Some((segs, vias)) = route_bus_bundle(
            &grid,
            &mut drc,
            &group_tasks,
            allowed_layers,
            allow_via,
            pad_repulsion_mm,
        ) {
            bundled_groups += 1;
            for t in &group_tasks {
                routed_net_ids.insert(t.net_id);
                bundled_net_ids.insert(t.net_id);
                net_segs.insert(t.net_id, Vec::new());
                net_vias.insert(t.net_id, Vec::new());
            }
            for s in segs {
                net_segs.entry(s.net_id).or_default().push(s);
            }
            for v in vias {
                net_vias.entry(v.net_id).or_default().push(v);
            }
        }
    }

    // 2. Phase A: Route all non-GND nets first (Pass 0 -> PathFinder -> Relaxation)
    let mut unrouted_queue: Vec<i32> = Vec::new();
    let mut last_jams: HashMap<i32, (f64, f64, String)> = HashMap::new();

    for task in &req.tasks {
        if gnd_net_ids.contains(&task.net_id)
            || routed_net_ids.contains(&task.net_id)
            || task.pads.len() < 2
        {
            continue;
        }
        match route_single_net_ex(
            task,
            &grid,
            &mut drc,
            allowed_layers,
            allow_via,
            pad_repulsion_mm,
            min_width_mm,
            None,
            false,
            0,
            None,
            true,
        ) {
            Ok((segs, vias)) => {
                routed_net_ids.insert(task.net_id);
                net_segs.insert(task.net_id, segs);
                net_vias.insert(task.net_id, vias);
            }
            Err(jam) => {
                last_jams.insert(task.net_id, jam);
                unrouted_queue.push(task.net_id);
            }
        }
    }

    // 3. PathFinder Multi-Pass Rip-up & Reroute with History Cost
    let mut history = HistoryGrid::new();
    let mut conflict_counts: HashMap<i32, usize> = HashMap::new();
    let mut ripup_iterations = 0usize;

    let mut best_score = routing_score(&routed_net_ids, &gnd_net_ids);
    let mut best_net_segs = net_segs.clone();
    let mut best_net_vias = net_vias.clone();
    let mut best_routed_ids = routed_net_ids.clone();
    let mut stale_iters = 0usize;

    let run_ripup_loop = |queue: &mut Vec<i32>,
                              max_iters: usize,
                              stale_limit: usize,
                              drc_ref: &mut DrcIndex,
                              routed_ids: &mut HashSet<i32>,
                              segs_map: &mut HashMap<i32, Vec<RoutedSegment>>,
                              vias_map: &mut HashMap<i32, Vec<RoutedVia>>,
                              best_sc: &mut (usize, usize),
                              best_s: &mut HashMap<i32, Vec<RoutedSegment>>,
                              best_v: &mut HashMap<i32, Vec<RoutedVia>>,
                              best_ids: &mut HashSet<i32>,
                              stale_cnt: &mut usize,
                              history_ref: &mut HistoryGrid,
                              conflict_ref: &mut HashMap<i32, usize>,
                              jams_ref: &mut HashMap<i32, (f64, f64, String)>,
                              ripup_iters_ref: &mut usize| {
        for iter in 0..max_iters {
            if queue.is_empty() || *stale_cnt >= stale_limit {
                break;
            }
            *ripup_iters_ref += 1;

            queue.sort_by(|a, b| {
                let ga = gnd_net_ids.contains(a);
                let gb = gnd_net_ids.contains(b);
                let ca = conflict_ref.get(a).copied().unwrap_or(0);
                let cb = conflict_ref.get(b).copied().unwrap_or(0);
                let ta = &req.tasks[task_idx_by_id[a]];
                let tb = &req.tasks[task_idx_by_id[b]];
                ga.cmp(&gb)
                    .then_with(|| cb.cmp(&ca))
                    .then_with(|| tb.priority.cmp(&ta.priority))
                    .then_with(|| {
                        bbox_span(ta)
                            .partial_cmp(&bbox_span(tb))
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .then_with(|| a.cmp(b))
            });

            let present_penalty =
                (12_000.0 * 1.25_f64.powi(iter.min(12) as i32)).min(350_000.0) as i32;
            let history_inc = 2_000 + (iter as i32) * 800;
            let mut next_queue: Vec<i32> = Vec::new();
            let mut seen_next: HashSet<i32> = HashSet::new();

            for nid in queue.drain(..) {
                if routed_ids.contains(&nid) {
                    continue;
                }
                let task = &req.tasks[task_idx_by_id[&nid]];
                let c_cnt = conflict_ref.get(&nid).copied().unwrap_or(0);
                let decayed_via_cost = if allow_via && c_cnt >= 2 {
                    Some((task.via_cost / (1i32 << c_cnt.min(3))).max(3500))
                } else {
                    None
                };

                // Try 1: Strict A* with accumulated HistoryGrid
                let try1_err = match route_single_net_ex(
                    task,
                    &grid,
                    drc_ref,
                    allowed_layers,
                    allow_via,
                    pad_repulsion_mm,
                    min_width_mm,
                    decayed_via_cost,
                    false,
                    0,
                    Some(history_ref),
                    true,
                ) {
                    Ok((segs, vias)) => {
                        routed_ids.insert(nid);
                        segs_map.insert(nid, segs);
                        vias_map.insert(nid, vias);
                        continue;
                    }
                    Err(e) => e,
                };

                // Try 2: Adaptive fine grid (0.125 mm) Strict A* (only when pad escape is blocked)
                if step > 0.15 && try1_err.2.contains("completely blocked") {
                    if let Ok((segs, vias)) = route_single_net_ex(
                        task,
                        &fine_grid,
                        drc_ref,
                        allowed_layers,
                        allow_via,
                        0.0,
                        min_width_mm,
                        decayed_via_cost,
                        false,
                        0,
                        Some(history_ref),
                        true,
                    ) {
                        routed_ids.insert(nid);
                        segs_map.insert(nid, segs);
                        vias_map.insert(nid, vias);
                        continue;
                    }
                }

                // Try 3: Congestion-aware PathFinder A* (allow crossing mutable nets at high cost)
                let cong_res = route_single_net_ex(
                    task,
                    &grid,
                    drc_ref,
                    allowed_layers,
                    allow_via,
                    0.0,
                    min_width_mm,
                    decayed_via_cost,
                    true,
                    present_penalty,
                    Some(history_ref),
                    true,
                );

                match cong_res {
                    Ok((segs, vias)) => {
                        // Remove nid temporarily so we can inspect conflicts against other mutable nets cleanly
                        drc_ref.remove_net(nid);

                        let mut blockers: Vec<i32> = Vec::new();
                        for s in &segs {
                            let lmask = LayerMask::from_layer_str(&s.layer);
                            let found = drc_ref.blocking_mutable_nets_for_segment(
                                s.x1,
                                s.y1,
                                s.x2,
                                s.y2,
                                s.width,
                                task.clearance_mm,
                                lmask,
                                nid,
                            );
                            if !found.is_empty() {
                                let l_id = if lmask == LayerMask::Back { 1 } else { 0 };
                                history_ref.add_segment(s.x1, s.y1, s.x2, s.y2, l_id, history_inc);
                                for bid in found {
                                    if !blockers.contains(&bid) {
                                        blockers.push(bid);
                                    }
                                }
                            }
                        }
                        for v in &vias {
                            let found = drc_ref.conflicting_mutable_nets_for_via(
                                v.x,
                                v.y,
                                v.size,
                                task.clearance_mm,
                                nid,
                            );
                            if !found.is_empty() {
                                history_ref.add_point(v.x, v.y, 0, history_inc);
                                history_ref.add_point(v.x, v.y, 1, history_inc);
                                for bid in found {
                                    if !blockers.contains(&bid) {
                                        blockers.push(bid);
                                    }
                                }
                            }
                        }

                        *conflict_ref.entry(nid).or_insert(0) += 1;
                        for &bid in &blockers {
                            *conflict_ref.entry(bid).or_insert(0) += 1;
                            drc_ref.remove_net(bid);
                            routed_ids.remove(&bid);
                            segs_map.remove(&bid);
                            vias_map.remove(&bid);
                            if seen_next.insert(bid) {
                                next_queue.push(bid);
                            }
                        }

                        // Re-verify DRC before committing `nid`
                        if verify_net_drc(drc_ref, &segs, &vias, task.clearance_mm, nid) {
                            let (sm_segs, sm_vias) = smooth_net_routes(
                                task,
                                segs,
                                vias,
                                drc_ref,
                                grid.step,
                                allowed_layers,
                                pad_repulsion_mm,
                            );
                            insert_net_into_drc(drc_ref, &sm_segs, &sm_vias);
                            routed_ids.insert(nid);
                            segs_map.insert(nid, sm_segs);
                            vias_map.insert(nid, sm_vias);
                        } else if seen_next.insert(nid) {
                            next_queue.push(nid);
                        }
                    }
                    Err(jam) => {
                        jams_ref.insert(nid, jam);
                        *conflict_ref.entry(nid).or_insert(0) += 1;
                        if seen_next.insert(nid) {
                            next_queue.push(nid);
                        }
                    }
                }
            }

            let cur_score = routing_score(routed_ids, &gnd_net_ids);
            if cur_score > *best_sc {
                *best_sc = cur_score;
                *best_s = segs_map.clone();
                *best_v = vias_map.clone();
                *best_ids = routed_ids.clone();
                *stale_cnt = 0;
            } else {
                *stale_cnt += 1;
            }

            *queue = next_queue;
        }
    };

    run_ripup_loop(
        &mut unrouted_queue,
        MAX_RIPUP_ITERS,
        10,
        &mut drc,
        &mut routed_net_ids,
        &mut net_segs,
        &mut net_vias,
        &mut best_score,
        &mut best_net_segs,
        &mut best_net_vias,
        &mut best_routed_ids,
        &mut stale_iters,
        &mut history,
        &mut conflict_counts,
        &mut last_jams,
        &mut ripup_iterations,
    );

    if routing_score(&routed_net_ids, &gnd_net_ids) < best_score {
        routed_net_ids = best_routed_ids.clone();
        net_segs = best_net_segs.clone();
        net_vias = best_net_vias.clone();
        drc = rebuild_drc(
            &initial_items,
            &req.board_outline,
            outline_margin,
            &net_segs,
            &net_vias,
        );
    }

    // Phase A Relaxation Fallback for remaining non-GND nets
    let mut still_unrouted_non_gnd: Vec<i32> = req
        .tasks
        .iter()
        .filter(|t| {
            t.pads.len() >= 2
                && !gnd_net_ids.contains(&t.net_id)
                && !routed_net_ids.contains(&t.net_id)
        })
        .map(|t| t.net_id)
        .collect();

    if !still_unrouted_non_gnd.is_empty() {
        for _relax_pass in 0..6 {
            if still_unrouted_non_gnd.is_empty() {
                break;
            }
            let mut next_unrouted = Vec::new();
            for &nid in &still_unrouted_non_gnd {
                let mut relaxed_task = req.tasks[task_idx_by_id[&nid]].clone();
                relaxed_task.clearance_mm = relaxed_task.clearance_mm.min(0.15);
                if !is_diy_mode && !is_power_or_high_current(&relaxed_task) {
                    relaxed_task.track_width_mm = min_width_mm;
                    relaxed_task.neck_down_width_mm = Some(min_width_mm);
                } else {
                    relaxed_task.track_width_mm = relaxed_task.track_width_mm.max(min_width_mm);
                    relaxed_task.neck_down_width_mm = relaxed_task
                        .neck_down_width_mm
                        .map(|w| w.max(min_width_mm));
                }

                match route_single_net_ex(
                    &relaxed_task,
                    &fine_grid,
                    &mut drc,
                    allowed_layers,
                    allow_via,
                    0.0,
                    min_width_mm,
                    Some(3500),
                    false,
                    0,
                    Some(&history),
                    true,
                ) {
                    Ok((segs, vias)) => {
                        routed_net_ids.insert(nid);
                        net_segs.insert(nid, segs);
                        net_vias.insert(nid, vias);
                    }
                    Err(jam) => {
                        last_jams.insert(nid, jam);
                        next_unrouted.push(nid);
                    }
                }
            }
            if next_unrouted.len() == still_unrouted_non_gnd.len() {
                break;
            }
            still_unrouted_non_gnd = next_unrouted;
        }
        let cur_score = routing_score(&routed_net_ids, &gnd_net_ids);
        if cur_score > best_score {
            best_score = cur_score;
            best_net_segs = net_segs.clone();
            best_net_vias = net_vias.clone();
            best_routed_ids = routed_net_ids.clone();
        }
    }

    // 4. Phase B: Route GND nets (low priority, never sacrificing non-GND nets)
    let mut gnd_queue: Vec<i32> = Vec::new();
    for task in &req.tasks {
        if !gnd_net_ids.contains(&task.net_id)
            || routed_net_ids.contains(&task.net_id)
            || task.pads.len() < 2
        {
            continue;
        }
        match route_single_net_ex(
            task,
            &grid,
            &mut drc,
            allowed_layers,
            allow_via,
            pad_repulsion_mm,
            min_width_mm,
            None,
            false,
            0,
            Some(&history),
            true,
        ) {
            Ok((segs, vias)) => {
                routed_net_ids.insert(task.net_id);
                net_segs.insert(task.net_id, segs);
                net_vias.insert(task.net_id, vias);
            }
            Err(jam) => {
                last_jams.insert(task.net_id, jam);
                gnd_queue.push(task.net_id);
            }
        }
    }

    let cur_score = routing_score(&routed_net_ids, &gnd_net_ids);
    if cur_score > best_score {
        best_score = cur_score;
        best_net_segs = net_segs.clone();
        best_net_vias = net_vias.clone();
        best_routed_ids = routed_net_ids.clone();
    }

    if !gnd_queue.is_empty() {
        let mut gnd_stale = 0usize;
        run_ripup_loop(
            &mut gnd_queue,
            15,
            6,
            &mut drc,
            &mut routed_net_ids,
            &mut net_segs,
            &mut net_vias,
            &mut best_score,
            &mut best_net_segs,
            &mut best_net_vias,
            &mut best_routed_ids,
            &mut gnd_stale,
            &mut history,
            &mut conflict_counts,
            &mut last_jams,
            &mut ripup_iterations,
        );

        if routing_score(&routed_net_ids, &gnd_net_ids) < best_score {
            routed_net_ids = best_routed_ids;
            net_segs = best_net_segs;
            net_vias = best_net_vias;
            drc = rebuild_drc(
                &initial_items,
                &req.board_outline,
                outline_margin,
                &net_segs,
                &net_vias,
            );
        }
    }

    // Phase B Relaxation Fallback for any still-unrouted GND nets (no rip-up)
    let mut still_unrouted_gnd: Vec<i32> = req
        .tasks
        .iter()
        .filter(|t| {
            t.pads.len() >= 2
                && gnd_net_ids.contains(&t.net_id)
                && !routed_net_ids.contains(&t.net_id)
        })
        .map(|t| t.net_id)
        .collect();

    if !still_unrouted_gnd.is_empty() {
        for _relax_pass in 0..6 {
            if still_unrouted_gnd.is_empty() {
                break;
            }
            let mut next_unrouted = Vec::new();
            for &nid in &still_unrouted_gnd {
                let mut relaxed_task = req.tasks[task_idx_by_id[&nid]].clone();
                relaxed_task.clearance_mm = relaxed_task.clearance_mm.min(0.15);
                if !is_diy_mode && !is_power_or_high_current(&relaxed_task) {
                    relaxed_task.track_width_mm = min_width_mm;
                    relaxed_task.neck_down_width_mm = Some(min_width_mm);
                } else {
                    relaxed_task.track_width_mm = relaxed_task.track_width_mm.max(min_width_mm);
                    relaxed_task.neck_down_width_mm = relaxed_task
                        .neck_down_width_mm
                        .map(|w| w.max(min_width_mm));
                }

                match route_single_net_ex(
                    &relaxed_task,
                    &fine_grid,
                    &mut drc,
                    allowed_layers,
                    allow_via,
                    0.0,
                    min_width_mm,
                    Some(3500),
                    false,
                    0,
                    Some(&history),
                    true,
                ) {
                    Ok((segs, vias)) => {
                        routed_net_ids.insert(nid);
                        net_segs.insert(nid, segs);
                        net_vias.insert(nid, vias);
                    }
                    Err(jam) => {
                        last_jams.insert(nid, jam);
                        next_unrouted.push(nid);
                    }
                }
            }
            if next_unrouted.len() == still_unrouted_gnd.len() {
                break;
            }
            still_unrouted_gnd = next_unrouted;
        }
    }

    // 4.5 Post-Routing Quality Polish Pass (eliminate leftover vias, non-45s & detours)
    polish_routed_nets(
        &req.tasks,
        &task_idx_by_id,
        &bundled_net_ids,
        &routed_net_ids,
        &mut net_segs,
        &mut net_vias,
        &grid,
        &mut drc,
        allowed_layers,
        allow_via,
        pad_repulsion_mm,
        min_width_mm,
    );

    // Flatten per-net segments & vias in deterministic net order
    let mut all_segments: Vec<RoutedSegment> = Vec::new();
    let mut all_vias: Vec<RoutedVia> = Vec::new();
    for task in &req.tasks {
        if let Some(segs) = net_segs.get(&task.net_id) {
            all_segments.extend(segs.iter().cloned());
        }
        if let Some(vias) = net_vias.get(&task.net_id) {
            all_vias.extend(vias.iter().cloned());
        }
    }

    let mut failed_nets: Vec<String> = Vec::new();
    let mut unrouted_nets: Vec<UnroutedNetInfo> = Vec::new();
    for task in &req.tasks {
        if task.pads.len() >= 2 && !routed_net_ids.contains(&task.net_id) {
            failed_nets.push(task.net_name.clone());
            let (jx, jy, reason) = last_jams.get(&task.net_id).cloned().unwrap_or_else(|| {
                let p = &task.pads[0];
                (p.x, p.y, "Unable to find DRC-clean path".to_string())
            });
            unrouted_nets.push(UnroutedNetInfo {
                net_id: task.net_id,
                net_name: task.net_name.clone(),
                jam_x: (jx * 1000.0).round() / 1000.0,
                jam_y: (jy * 1000.0).round() / 1000.0,
                reason,
            });
        }
    }

    // 5. Equalize lengths for nets requiring simultaneous signal arrival
    let length_matched_groups =
        match_net_lengths(&req.tasks, &mut all_segments, &mut drc, req.bbox);
    let net_lengths_mm = compute_net_lengths(&all_segments);

    let total_nets = req.tasks.iter().filter(|t| t.pads.len() >= 2).count();
    let stats = RoutingStats {
        total_nets,
        routed_nets: routed_net_ids.len(),
        failed_nets,
        bundled_groups,
        total_segments: all_segments.len(),
        total_vias: all_vias.len(),
        length_matched_groups,
        net_lengths_mm,
        unrouted_nets,
        ripup_iterations,
    };

    RoutingResponse {
        segments: all_segments,
        vias: all_vias,
        stats,
    }
}

fn route_quality_score(
    segs: &[RoutedSegment],
    vias: &[RoutedVia],
    task: &NetRouteTask,
    drc: &DrcIndex,
    pad_repulsion_mm: f64,
) -> (f64, usize, usize, usize) {
    let mut tot_len = 0.0_f64;
    let mut non45 = 0usize;
    let mut squeeze_cnt = 0usize;
    let mut squeeze_pen = 0.0_f64;
    let mut rep_pen = 0.0_f64;
    for s in segs {
        let dx = (s.x2 - s.x1).abs();
        let dy = (s.y2 - s.y1).abs();
        let l = (dx * dx + dy * dy).sqrt();
        tot_len += l;
        if l > 0.05 && dx > 1e-3 && dy > 1e-3 && (dx - dy).abs() > 0.02 * l.max(1.0) {
            non45 += 1;
        }
        if pad_repulsion_mm > 0.0 && l > 1e-3 {
            let on_start_pad = task
                .pads
                .iter()
                .any(|p| (s.x1 - p.x).powi(2) + (s.y1 - p.y).powi(2) < 0.0025);
            let on_end_pad = task
                .pads
                .iter()
                .any(|p| (s.x2 - p.x).powi(2) + (s.y2 - p.y).powi(2) < 0.0025);
            let trim_s = if on_start_pad { 0.65 } else { 0.0 };
            let trim_e = if on_end_pad { 0.65 } else { 0.0 };
            let (sq, rep) = drc.evaluate_segment_pad_proximity(
                s.x1,
                s.y1,
                s.x2,
                s.y2,
                s.width,
                task.clearance_mm,
                pad_repulsion_mm,
                LayerMask::from_layer_str(&s.layer),
                task.net_id,
                &[],
                trim_s,
                trim_e,
            );
            if sq > 0 {
                squeeze_cnt += 1;
                squeeze_pen += (sq as f64 / 1000.0) * l;
            }
            if rep > 0 {
                rep_pen += (rep as f64 / 1000.0) * l;
            }
        }
    }
    let mut via_in_pad = 0usize;
    for v in vias {
        for p in &task.pads {
            if (v.x - p.x).powi(2) + (v.y - p.y).powi(2) < 0.01 {
                via_in_pad += 1;
                break;
            }
        }
    }
    let score = tot_len
        + (vias.len() as f64) * 10.0
        + (segs.len() as f64) * 0.35
        + (non45 as f64) * 3.0
        + (via_in_pad as f64) * 20.0
        + squeeze_pen * 25.0
        + rep_pen * 2.5;
    (score, vias.len(), non45, squeeze_cnt)
}

fn verify_net_drc(
    drc: &DrcIndex,
    segs: &[RoutedSegment],
    vias: &[RoutedVia],
    clearance_mm: f64,
    net_id: i32,
) -> bool {
    for s in segs {
        let lm = LayerMask::from_layer_str(&s.layer);
        if !drc.is_segment_clear(s.x1, s.y1, s.x2, s.y2, s.width, clearance_mm, lm, net_id) {
            return false;
        }
    }
    for v in vias {
        if !drc.is_point_clear(v.x, v.y, v.size * 0.5, clearance_mm, LayerMask::Both, net_id) {
            return false;
        }
    }
    true
}

fn insert_net_into_drc(drc: &mut DrcIndex, segs: &[RoutedSegment], vias: &[RoutedVia]) {
    for s in segs {
        drc.insert_segment(
            s.x1,
            s.y1,
            s.x2,
            s.y2,
            s.width,
            s.net_id,
            LayerMask::from_layer_str(&s.layer),
        );
    }
    for v in vias {
        drc.insert_via(v.x, v.y, v.size, v.net_id);
    }
}

#[allow(clippy::too_many_arguments)]
fn polish_routed_nets(
    tasks: &[NetRouteTask],
    task_idx_by_id: &HashMap<i32, usize>,
    bundled_net_ids: &HashSet<i32>,
    routed_net_ids: &HashSet<i32>,
    net_segs: &mut HashMap<i32, Vec<RoutedSegment>>,
    net_vias: &mut HashMap<i32, Vec<RoutedVia>>,
    grid: &GridSpec,
    drc: &mut DrcIndex,
    allowed_layers: LayerMask,
    allow_via: bool,
    pad_repulsion_mm: f64,
    min_width_mm: f64,
) {
    let start_t = Instant::now();
    for _pass in 0..2 {
        if start_t.elapsed().as_secs_f64() > 3.0 {
            break;
        }
        let mut candidates: Vec<(i32, usize)> = Vec::new();
        for &nid in routed_net_ids {
            if bundled_net_ids.contains(&nid) {
                continue;
            }
            let task = &tasks[task_idx_by_id[&nid]];
            if task.pads.len() > 15 {
                continue;
            }
            let segs = match net_segs.get(&nid) {
                Some(s) => s,
                None => continue,
            };
            let vias = match net_vias.get(&nid) {
                Some(v) => v,
                None => continue,
            };
            let (_, v_cnt, non45_cnt, sq_cnt) =
                route_quality_score(segs, vias, task, drc, pad_repulsion_mm);
            if v_cnt > 0 || non45_cnt > 0 || sq_cnt > 0 || segs.len() > task.pads.len() * 3 {
                let ugliness = v_cnt * 100 + sq_cnt * 40 + non45_cnt * 20 + segs.len();
                candidates.push((nid, ugliness));
            }
        }
        if candidates.is_empty() {
            break;
        }
        candidates.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));

        let mut improved_any = false;
        for (nid, _) in candidates {
            if start_t.elapsed().as_secs_f64() > 3.0 {
                break;
            }
            let task = &tasks[task_idx_by_id[&nid]];
            let old_segs = net_segs.get(&nid).cloned().unwrap_or_default();
            let old_vias = net_vias.get(&nid).cloned().unwrap_or_default();
            drc.remove_net(nid);
            let (old_score, _, _, _) =
                route_quality_score(&old_segs, &old_vias, task, drc, pad_repulsion_mm);
            if let Ok((new_segs, new_vias)) = route_single_net_ex(
                task,
                grid,
                drc,
                allowed_layers,
                allow_via,
                pad_repulsion_mm,
                min_width_mm,
                Some(task.via_cost),
                false,
                0,
                None,
                true,
            ) {
                drc.remove_net(nid);
                if verify_net_drc(drc, &new_segs, &new_vias, task.clearance_mm, nid) {
                    let (new_score, _, _, _) =
                        route_quality_score(&new_segs, &new_vias, task, drc, pad_repulsion_mm);
                    if new_score + 0.15 < old_score {
                        insert_net_into_drc(drc, &new_segs, &new_vias);
                        net_segs.insert(nid, new_segs);
                        net_vias.insert(nid, new_vias);
                        improved_any = true;
                        continue;
                    }
                }
            }
            insert_net_into_drc(drc, &old_segs, &old_vias);
        }
        if !improved_any {
            break;
        }
    }

    // Final smoothing pass across all non-bundled routed nets
    for task in tasks {
        let nid = task.net_id;
        if !routed_net_ids.contains(&nid) || bundled_net_ids.contains(&nid) {
            continue;
        }
        if start_t.elapsed().as_secs_f64() > 3.5 {
            break;
        }
        let old_segs = match net_segs.get(&nid) {
            Some(s) => s.clone(),
            None => continue,
        };
        let old_vias = net_vias.get(&nid).cloned().unwrap_or_default();
        drc.remove_net(nid);
        let (sm_segs, sm_vias) = smooth_net_routes(
            task,
            old_segs.clone(),
            old_vias.clone(),
            drc,
            grid.step,
            allowed_layers,
            pad_repulsion_mm,
        );
        if verify_net_drc(drc, &sm_segs, &sm_vias, task.clearance_mm, nid) {
            insert_net_into_drc(drc, &sm_segs, &sm_vias);
            net_segs.insert(nid, sm_segs);
            net_vias.insert(nid, sm_vias);
        } else {
            insert_net_into_drc(drc, &old_segs, &old_vias);
        }
    }
}
