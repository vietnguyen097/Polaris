use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::drc_rtree::{DrcIndex, LayerMask};
use crate::types::{Point2D, RoutedSegment, RoutedVia};

/// Sparse congestion history grid quantized to 0.25 mm buckets so history carries
/// cleanly across 0.5 mm, 0.25 mm, and 0.125 mm adaptive grids.
#[derive(Debug, Clone, Default)]
pub struct HistoryGrid {
    cells: HashMap<(i32, i32, u8), i32>,
}

impl HistoryGrid {
    pub fn new() -> Self {
        Self {
            cells: HashMap::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    #[inline]
    fn key(x: f64, y: f64, layer: u8) -> (i32, i32, u8) {
        ((x * 4.0).round() as i32, (y * 4.0).round() as i32, layer)
    }

    #[inline]
    pub fn get(&self, x: f64, y: f64, layer: u8) -> i32 {
        if self.cells.is_empty() {
            return 0;
        }
        *self.cells.get(&Self::key(x, y, layer)).unwrap_or(&0)
    }

    pub fn add_point(&mut self, x: f64, y: f64, layer: u8, inc: i32) {
        if inc <= 0 {
            return;
        }
        let (kx, ky, kl) = Self::key(x, y, layer);
        let entry = self.cells.entry((kx, ky, kl)).or_insert(0);
        *entry = entry.saturating_add(inc).min(200_000);
        let side = inc / 3;
        if side > 0 {
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let e = self.cells.entry((kx + dx, ky + dy, kl)).or_insert(0);
                *e = e.saturating_add(side).min(200_000);
            }
        }
    }

    pub fn add_segment(&mut self, x1: f64, y1: f64, x2: f64, y2: f64, layer: u8, inc: i32) {
        let dx = x2 - x1;
        let dy = y2 - y1;
        let len = (dx * dx + dy * dy).sqrt();
        let steps = (len / 0.25).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            self.add_point(x1 + dx * t, y1 + dy * t, layer, inc);
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub enum TreeSource {
    Pad {
        x: f64,
        y: f64,
        layers: LayerMask,
        escape: (f64, f64),
    },
    GridTap {
        gx: i32,
        gy: i32,
        layer: u8,
    },
}

#[derive(Debug, Clone)]
pub enum AstarOutcome {
    Routed(Vec<RoutedSegment>, Vec<RoutedVia>),
    Failed {
        jam_x: f64,
        jam_y: f64,
        reason: String,
    },
}

#[derive(Debug, Clone, Copy)]
pub struct AstarConfig<'a> {
    pub allow_congestion: bool,
    pub present_penalty: i32,
    pub history: Option<&'a HistoryGrid>,
    pub start_escape: (f64, f64),
    pub goal_escape: (f64, f64),
    pub allow_via_in_pad: bool,
    pub enable_parallel_hug: bool,
}

impl<'a> Default for AstarConfig<'a> {
    fn default() -> Self {
        Self {
            allow_congestion: false,
            present_penalty: 12_000,
            history: None,
            start_escape: (0.0, 0.0),
            goal_escape: (0.0, 0.0),
            allow_via_in_pad: true,
            enable_parallel_hug: false,
        }
    }
}

pub struct GridSpec {
    pub min_x: f64,
    pub min_y: f64,
    pub max_gx: i32,
    pub max_gy: i32,
    pub step: f64,
}

impl GridSpec {
    pub fn from_bbox(bbox: [f64; 4], step: f64) -> Self {
        let width = (bbox[2] - bbox[0]).max(10.0);
        let height = (bbox[3] - bbox[1]).max(10.0);
        Self {
            min_x: bbox[0],
            min_y: bbox[1],
            max_gx: (width / step).ceil() as i32,
            max_gy: (height / step).ceil() as i32,
            step,
        }
    }

    pub fn to_grid(&self, x: f64, y: f64) -> (i32, i32) {
        let gx = ((x - self.min_x) / self.step).round() as i32;
        let gy = ((y - self.min_y) / self.step).round() as i32;
        (gx.clamp(0, self.max_gx), gy.clamp(0, self.max_gy))
    }

    pub fn to_world(&self, gx: i32, gy: i32) -> (f64, f64) {
        (
            self.min_x + gx as f64 * self.step,
            self.min_y + gy as f64 * self.step,
        )
    }

    /// Return up to 4 surrounding grid points near (x, y), sorted by distance to (x, y).
    pub fn nearby_grid_points(&self, x: f64, y: f64) -> Vec<(i32, i32)> {
        let fx = (x - self.min_x) / self.step;
        let fy = (y - self.min_y) / self.step;
        let x0 = (fx.floor() as i32).clamp(0, self.max_gx);
        let x1 = (fx.ceil() as i32).clamp(0, self.max_gx);
        let y0 = (fy.floor() as i32).clamp(0, self.max_gy);
        let y1 = (fy.ceil() as i32).clamp(0, self.max_gy);

        let mut pts = Vec::with_capacity(4);
        for gx in [x0, x1] {
            for gy in [y0, y1] {
                if !pts.contains(&(gx, gy)) {
                    pts.push((gx, gy));
                }
            }
        }
        pts.sort_by(|&(ax, ay), &(bx, by)| {
            let (awx, awy) = self.to_world(ax, ay);
            let (bwx, bwy) = self.to_world(bx, by);
            let da = (awx - x).powi(2) + (awy - y).powi(2);
            let db = (bwx - x).powi(2) + (bwy - y).powi(2);
            da.partial_cmp(&db).unwrap_or(Ordering::Equal)
        });
        pts
    }

    /// Return grid points within `radius` cells of `(x, y)`, sorted by distance to `(x, y)`.
    pub fn nearby_grid_points_radius(&self, x: f64, y: f64, radius: i32) -> Vec<(i32, i32)> {
        if radius <= 0 {
            return self.nearby_grid_points(x, y);
        }
        let (cgx, cgy) = self.to_grid(x, y);
        let x0 = (cgx - radius).clamp(0, self.max_gx);
        let x1 = (cgx + radius).clamp(0, self.max_gx);
        let y0 = (cgy - radius).clamp(0, self.max_gy);
        let y1 = (cgy + radius).clamp(0, self.max_gy);

        let mut pts = Vec::with_capacity(((x1 - x0 + 1) * (y1 - y0 + 1)) as usize);
        for gx in x0..=x1 {
            for gy in y0..=y1 {
                pts.push((gx, gy));
            }
        }
        pts.sort_by(|&(ax, ay), &(bx, by)| {
            let (awx, awy) = self.to_world(ax, ay);
            let (bwx, bwy) = self.to_world(bx, by);
            let da = (awx - x).powi(2) + (awy - y).powi(2);
            let db = (bwx - x).powi(2) + (bwy - y).powi(2);
            da.partial_cmp(&db).unwrap_or(Ordering::Equal)
        });
        pts
    }
}

const DIRS: [(i32, i32); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

const MIN_VIA_COST: i32 = 3000;

fn is_octilinear_seg(ax: f64, ay: f64, bx: f64, by: f64) -> bool {
    let dx = (bx - ax).abs();
    let dy = (by - ay).abs();
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-4 {
        return true;
    }
    dx < 1e-3 || dy < 1e-3 || (dx - dy).abs() < 0.015 * len.max(1.0)
}

fn try_octilinear_fast_path(
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    layer: u8,
    width: f64,
    clearance: f64,
    pad_repulsion_mm: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    escape: (f64, f64),
) -> Option<Vec<RoutedSegment>> {
    let lmask = if layer == 0 {
        LayerMask::Front
    } else {
        LayerMask::Back
    };
    let lname = layer_name(layer);
    let dx = goal_xy.0 - start_xy.0;
    let dy = goal_xy.1 - start_xy.1;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist <= 1e-4 {
        return Some(Vec::new());
    }
    if is_octilinear_seg(start_xy.0, start_xy.1, goal_xy.0, goal_xy.1) {
        if drc.is_segment_clear_except(
            start_xy.0,
            start_xy.1,
            goal_xy.0,
            goal_xy.1,
            width,
            clearance,
            lmask,
            net_id,
            extra_ignore_nets,
        ) {
            if pad_repulsion_mm > 0.0 {
                let (sq, rep) = drc.evaluate_segment_pad_proximity(
                    start_xy.0,
                    start_xy.1,
                    goal_xy.0,
                    goal_xy.1,
                    width,
                    clearance,
                    pad_repulsion_mm,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                    0.65,
                    0.65,
                );
                if sq > 0 || rep > 150 {
                    return None;
                }
            }
            return Some(vec![RoutedSegment {
                x1: start_xy.0,
                y1: start_xy.1,
                x2: goal_xy.0,
                y2: goal_xy.1,
                width,
                layer: lname,
                net_id,
            }]);
        }
        return None;
    }

    let adx = dx.abs();
    let ady = dy.abs();
    let sx = if dx >= 0.0 { 1.0 } else { -1.0 };
    let sy = if dy >= 0.0 { 1.0 } else { -1.0 };
    let diag = adx.min(ady);
    let diag_first = (start_xy.0 + sx * diag, start_xy.1 + sy * diag);
    let straight_first = if adx >= ady {
        (start_xy.0 + sx * (adx - diag), start_xy.1)
    } else {
        (start_xy.0, start_xy.1 + sy * (ady - diag))
    };

    let prefer_straight = if escape.0.abs() > 0.5 {
        adx >= ady
    } else if escape.1.abs() > 0.5 {
        ady >= adx
    } else {
        false
    };
    let elbows = if prefer_straight {
        [straight_first, diag_first]
    } else {
        [diag_first, straight_first]
    };

    for (ex, ey) in elbows {
        if ((ex - start_xy.0).powi(2) + (ey - start_xy.1).powi(2)).sqrt() < 1e-4
            || ((goal_xy.0 - ex).powi(2) + (goal_xy.1 - ey).powi(2)).sqrt() < 1e-4
        {
            continue;
        }
        if drc.is_segment_clear_except(
            start_xy.0,
            start_xy.1,
            ex,
            ey,
            width,
            clearance,
            lmask,
            net_id,
            extra_ignore_nets,
        ) && drc.is_segment_clear_except(
            ex,
            ey,
            goal_xy.0,
            goal_xy.1,
            width,
            clearance,
            lmask,
            net_id,
            extra_ignore_nets,
        ) {
            if pad_repulsion_mm > 0.0 {
                let (sq1, rep1) = drc.evaluate_segment_pad_proximity(
                    start_xy.0,
                    start_xy.1,
                    ex,
                    ey,
                    width,
                    clearance,
                    pad_repulsion_mm,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                    0.65,
                    0.0,
                );
                let (sq2, rep2) = drc.evaluate_segment_pad_proximity(
                    ex,
                    ey,
                    goal_xy.0,
                    goal_xy.1,
                    width,
                    clearance,
                    pad_repulsion_mm,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                    0.0,
                    0.65,
                );
                if sq1 > 0 || sq2 > 0 || rep1 > 150 || rep2 > 150 {
                    continue;
                }
            }
            return Some(vec![
                RoutedSegment {
                    x1: start_xy.0,
                    y1: start_xy.1,
                    x2: ex,
                    y2: ey,
                    width,
                    layer: lname.clone(),
                    net_id,
                },
                RoutedSegment {
                    x1: ex,
                    y1: ey,
                    x2: goal_xy.0,
                    y2: goal_xy.1,
                    width,
                    layer: lname,
                    net_id,
                },
            ]);
        }
    }
    None
}

fn point_to_polyline_dist(px: f64, py: f64, guide: &[Point2D]) -> f64 {
    if guide.len() < 2 {
        return 0.0;
    }
    let mut best = f64::MAX;
    for w in guide.windows(2) {
        let (ax, ay) = (w[0].x, w[0].y);
        let (bx, by) = (w[1].x, w[1].y);
        let dx = bx - ax;
        let dy = by - ay;
        let len2 = dx * dx + dy * dy;
        let t = if len2 < 1e-9 {
            0.0
        } else {
            (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
        };
        let cx = ax + t * dx;
        let cy = ay + t * dy;
        let d = ((px - cx).powi(2) + (py - cy).powi(2)).sqrt();
        if d < best {
            best = d;
        }
    }
    best
}

fn layer_matches_mask(layer: u8, mask: LayerMask) -> bool {
    match mask {
        LayerMask::Front => layer == 0,
        LayerMask::Back => layer == 1,
        LayerMask::Both => true,
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct HeapItem {
    f_score: i32,
    g_score: i32,
    idx: usize,
}

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .cmp(&self.f_score)
            .then_with(|| other.g_score.cmp(&self.g_score))
    }
}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub fn route_point_to_point_constrained(
    grid: &GridSpec,
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    guide_path: &[Point2D],
    allow_via: bool,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
) -> Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> {
    route_point_to_point_layers_except(
        grid,
        drc,
        start_xy,
        goal_xy,
        allowed_layers,
        allowed_layers,
        width,
        neck_down_width,
        clearance,
        via_size,
        via_drill,
        net_id,
        extra_ignore_nets,
        guide_path,
        allow_via,
        150_000,
        via_cost,
        allowed_layers,
        pad_repulsion_mm,
        true,
    )
}

pub fn route_point_to_point_layers(
    grid: &GridSpec,
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    start_layers: LayerMask,
    goal_layers: LayerMask,
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    guide_path: &[Point2D],
    allow_via: bool,
    max_expansions: usize,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
    strict_terminal_drc: bool,
) -> Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> {
    route_point_to_point_layers_except(
        grid,
        drc,
        start_xy,
        goal_xy,
        start_layers,
        goal_layers,
        width,
        neck_down_width,
        clearance,
        via_size,
        via_drill,
        net_id,
        &[],
        guide_path,
        allow_via,
        max_expansions,
        via_cost,
        allowed_layers,
        pad_repulsion_mm,
        strict_terminal_drc,
    )
}

pub fn route_point_to_point_layers_except(
    grid: &GridSpec,
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    start_layers: LayerMask,
    goal_layers: LayerMask,
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    guide_path: &[Point2D],
    allow_via: bool,
    max_expansions: usize,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
    strict_terminal_drc: bool,
) -> Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> {
    match route_point_to_point_advanced(
        grid,
        drc,
        start_xy,
        goal_xy,
        start_layers,
        goal_layers,
        width,
        neck_down_width,
        clearance,
        via_size,
        via_drill,
        net_id,
        extra_ignore_nets,
        guide_path,
        allow_via,
        max_expansions,
        via_cost,
        allowed_layers,
        pad_repulsion_mm,
        strict_terminal_drc,
        &AstarConfig::default(),
    ) {
        AstarOutcome::Routed(segs, vias) => Some((segs, vias)),
        AstarOutcome::Failed { .. } => None,
    }
}

fn layer_candidates(mask: LayerMask, allowed: LayerMask) -> Vec<u8> {
    match (mask, allowed) {
        (LayerMask::Front, LayerMask::Front)
        | (LayerMask::Front, LayerMask::Both)
        | (LayerMask::Both, LayerMask::Front) => vec![0],
        (LayerMask::Back, LayerMask::Back)
        | (LayerMask::Back, LayerMask::Both)
        | (LayerMask::Both, LayerMask::Back) => vec![1],
        (LayerMask::Both, LayerMask::Both) => vec![0, 1],
        _ => Vec::new(),
    }
}

#[allow(clippy::too_many_arguments)]
pub fn route_point_to_point_advanced(
    grid: &GridSpec,
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    start_layers: LayerMask,
    goal_layers: LayerMask,
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    guide_path: &[Point2D],
    allow_via: bool,
    max_expansions: usize,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
    strict_terminal_drc: bool,
    cfg: &AstarConfig<'_>,
) -> AstarOutcome {
    let sources = [TreeSource::Pad {
        x: start_xy.0,
        y: start_xy.1,
        layers: start_layers,
        escape: cfg.start_escape,
    }];
    route_tree_to_pad_advanced(
        grid,
        drc,
        &sources,
        goal_xy,
        goal_layers,
        width,
        neck_down_width,
        clearance,
        via_size,
        via_drill,
        net_id,
        extra_ignore_nets,
        guide_path,
        allow_via,
        max_expansions,
        via_cost,
        allowed_layers,
        pad_repulsion_mm,
        strict_terminal_drc,
        cfg,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn route_tree_to_pad_advanced(
    grid: &GridSpec,
    drc: &DrcIndex,
    sources: &[TreeSource],
    goal_xy: (f64, f64),
    goal_layers: LayerMask,
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    guide_path: &[Point2D],
    allow_via: bool,
    max_expansions: usize,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
    _strict_terminal_drc: bool,
    cfg: &AstarConfig<'_>,
) -> AstarOutcome {
    if sources.is_empty() {
        return AstarOutcome::Failed {
            jam_x: goal_xy.0,
            jam_y: goal_xy.1,
            reason: "No start sources".to_string(),
        };
    }

    let goal_candidates = layer_candidates(goal_layers, allowed_layers);
    if goal_candidates.is_empty() {
        return AstarOutcome::Failed {
            jam_x: goal_xy.0,
            jam_y: goal_xy.1,
            reason: "No valid goal copper layer".to_string(),
        };
    }

    // Find closest source to goal_xy for window anchoring
    let mut anchor_xy = goal_xy;
    let mut best_anchor_d2 = f64::MAX;
    for src in sources {
        let (sx, sy) = match *src {
            TreeSource::Pad { x, y, .. } => (x, y),
            TreeSource::GridTap { gx, gy, .. } => grid.to_world(gx, gy),
        };
        let d2 = (sx - goal_xy.0).powi(2) + (sy - goal_xy.1).powi(2);
        if d2 < best_anchor_d2 {
            best_anchor_d2 = d2;
            anchor_xy = (sx, sy);
        }
    }

    let (sgx, sgy) = grid.to_grid(anchor_xy.0, anchor_xy.1);
    let (ggx, ggy) = grid.to_grid(goal_xy.0, goal_xy.1);

    // Octilinear Fast Path: try 1-seg or 2-seg 45/90 route from closest sources when no guide & no history
    let history_empty = cfg.history.map(|h| h.is_empty()).unwrap_or(true);
    if guide_path.is_empty() && history_empty {
        let mut fast_cands: Vec<((f64, f64), Vec<u8>, (f64, f64), f64)> = Vec::new();
        for src in sources {
            match *src {
                TreeSource::Pad { x, y, layers, escape } => {
                    let cands = layer_candidates(layers, allowed_layers);
                    let d2 = (x - goal_xy.0).powi(2) + (y - goal_xy.1).powi(2);
                    fast_cands.push(((x, y), cands, escape, d2));
                }
                TreeSource::GridTap { gx, gy, layer } => {
                    let (x, y) = grid.to_world(gx, gy);
                    let d2 = (x - goal_xy.0).powi(2) + (y - goal_xy.1).powi(2);
                    if d2 <= 144.0 {
                        fast_cands.push(((x, y), vec![layer], (0.0, 0.0), d2));
                    }
                }
            }
        }
        fast_cands.sort_by(|a, b| a.3.partial_cmp(&b.3).unwrap_or(Ordering::Equal));
        for (sxy, scands, esc, d2) in fast_cands.into_iter().take(4) {
            if d2 <= 1e-8 {
                return AstarOutcome::Routed(Vec::new(), Vec::new());
            }
            if pad_repulsion_mm > 0.0 && d2 > 144.0 {
                continue;
            }
            for &sl in &scands {
                if goal_candidates.contains(&sl) {
                    if let Some(segs) = try_octilinear_fast_path(
                        drc,
                        sxy,
                        goal_xy,
                        sl,
                        width,
                        clearance,
                        pad_repulsion_mm,
                        net_id,
                        extra_ignore_nets,
                        esc,
                    ) {
                        return AstarOutcome::Routed(segs, Vec::new());
                    }
                }
            }
        }
    }

    // Windowed A* [26mm, 55mm, full board] for speed & memory efficiency
    let margin_cells_1 = (26.0 / grid.step).ceil() as i32;
    let margin_cells_2 = (55.0 / grid.step).ceil() as i32;
    let full_cells = (grid.max_gx as usize + 1) * (grid.max_gy as usize + 1) * 2;
    let windows: Vec<(i32, i32, i32, i32)> = {
        let mut w = Vec::new();
        let x0 = (sgx.min(ggx) - margin_cells_1).clamp(0, grid.max_gx);
        let x1 = (sgx.max(ggx) + margin_cells_1).clamp(0, grid.max_gx);
        let y0 = (sgy.min(ggy) - margin_cells_1).clamp(0, grid.max_gy);
        let y1 = (sgy.max(ggy) + margin_cells_1).clamp(0, grid.max_gy);
        w.push((x0, x1, y0, y1));

        let x0_2 = (sgx.min(ggx) - margin_cells_2).clamp(0, grid.max_gx);
        let x1_2 = (sgx.max(ggx) + margin_cells_2).clamp(0, grid.max_gx);
        let y0_2 = (sgy.min(ggy) - margin_cells_2).clamp(0, grid.max_gy);
        let y1_2 = (sgy.max(ggy) + margin_cells_2).clamp(0, grid.max_gy);
        if (x0_2, x1_2, y0_2, y1_2) != (x0, x1, y0, y1) {
            w.push((x0_2, x1_2, y0_2, y1_2));
        }

        if (x0_2 > 0 || x1_2 < grid.max_gx || y0_2 > 0 || y1_2 < grid.max_gy)
            && full_cells <= 8_000_000
        {
            w.push((0, grid.max_gx, 0, grid.max_gy));
        }
        w
    };

    let mut last_fail = AstarOutcome::Failed {
        jam_x: (anchor_xy.0 + goal_xy.0) * 0.5,
        jam_y: (anchor_xy.1 + goal_xy.1) * 0.5,
        reason: "No path found".to_string(),
    };

    for (win_x0, win_x1, win_y0, win_y1) in windows {
        match run_astar_window(
            grid,
            drc,
            sources,
            anchor_xy,
            goal_xy,
            sgx,
            sgy,
            ggx,
            ggy,
            &goal_candidates,
            width,
            neck_down_width,
            clearance,
            via_size,
            via_drill,
            net_id,
            extra_ignore_nets,
            guide_path,
            allow_via,
            max_expansions,
            via_cost,
            allowed_layers,
            pad_repulsion_mm,
            cfg,
            win_x0,
            win_x1,
            win_y0,
            win_y1,
        ) {
            ok @ AstarOutcome::Routed(_, _) => return ok,
            fail @ AstarOutcome::Failed { .. } => last_fail = fail,
        }
    }
    last_fail
}

#[allow(clippy::too_many_arguments)]
fn run_astar_window(
    grid: &GridSpec,
    drc: &DrcIndex,
    sources: &[TreeSource],
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    sgx: i32,
    sgy: i32,
    ggx: i32,
    ggy: i32,
    goal_candidates: &[u8],
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    extra_ignore_nets: &[i32],
    guide_path: &[Point2D],
    allow_via: bool,
    max_expansions: usize,
    via_cost: i32,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
    cfg: &AstarConfig<'_>,
    win_x0: i32,
    win_x1: i32,
    win_y0: i32,
    win_y1: i32,
) -> AstarOutcome {
    let nx = (win_x1 - win_x0 + 1) as usize;
    let ny = (win_y1 - win_y0 + 1) as usize;
    let total_cells = nx * ny * 2;
    if total_cells == 0 || total_cells > 8_000_000 {
        return AstarOutcome::Failed {
            jam_x: (start_xy.0 + goal_xy.0) * 0.5,
            jam_y: (start_xy.1 + goal_xy.1) * 0.5,
            reason: "Search window exceeds memory limit".to_string(),
        };
    }

    let idx_of = |gx: i32, gy: i32, layer: u8| -> usize {
        ((layer as usize) * ny + ((gy - win_y0) as usize)) * nx + ((gx - win_x0) as usize)
    };
    let coords_of = |idx: usize| -> (i32, i32, u8) {
        let layer = (idx / (nx * ny)) as u8;
        let rem = idx % (nx * ny);
        let gy = (rem / nx) as i32 + win_y0;
        let gx = (rem % nx) as i32 + win_x0;
        (gx, gy, layer)
    };

    // Physical micrometer costs (1 unit = 0.001 mm)
    let step_straight = (grid.step * 1000.0).round().max(1.0) as i32;
    let step_diag = (grid.step * 1414.21356).round().max(1.0) as i32;
    let layer_bias = if allow_via && allowed_layers == LayerMask::Both {
        (step_straight / 15).max(1)
    } else {
        0
    };

    let heuristic = |gx: i32, gy: i32| -> i32 {
        let dx = (gx - ggx).abs();
        let dy = (gy - ggy).abs();
        let diag = dx.min(dy);
        let straight = (dx - dy).abs();
        let h = diag
            .saturating_mul(step_diag)
            .saturating_add(straight.saturating_mul(step_straight));
        h.saturating_add(h / 7)
    };

    let mut g_score = vec![i32::MAX; total_cells];
    let mut parent = vec![u32::MAX; total_cells];
    let mut arrived_dir = vec![8u8; total_cells];
    let mut steps_since_via = vec![u16::MAX; total_cells];
    let mut source_pad: Vec<Option<(f64, f64, bool)>> = vec![None; total_cells];
    let mut closed = vec![false; total_cells];
    let mut heap = BinaryHeap::new();

    let min_via_dist = (via_size + clearance).max(via_size + 0.22);
    let min_via_steps_lb = (min_via_dist / (grid.step * std::f64::consts::SQRT_2))
        .floor()
        .max(1.0) as u16;
    let max_via_check_steps = (min_via_dist / grid.step).ceil() as u16 + 2;

    let entry_w = neck_down_width.unwrap_or(width);
    let has_goal_esc = cfg.goal_escape.0.abs() > 1e-3 || cfg.goal_escape.1.abs() > 1e-3;
    let eff_repulsion_mm = pad_repulsion_mm.min(1.6);

    let mut any_start_seeded = false;

    // 1. Seed all GridTap sources inside the search window at g = 0
    for src in sources {
        if let TreeSource::GridTap { gx, gy, layer } = *src {
            if gx >= win_x0 && gx <= win_x1 && gy >= win_y0 && gy <= win_y1 {
                let lmask = if layer == 0 {
                    LayerMask::Front
                } else {
                    LayerMask::Back
                };
                if allowed_layers.overlaps(lmask) {
                    let id = idx_of(gx, gy, layer);
                    if 0 < g_score[id] {
                        g_score[id] = 0;
                        parent[id] = u32::MAX;
                        arrived_dir[id] = 8;
                        steps_since_via[id] = u16::MAX;
                        source_pad[id] = None;
                        heap.push(HeapItem {
                            f_score: heuristic(gx, gy),
                            g_score: 0,
                            idx: id,
                        });
                        any_start_seeded = true;
                    }
                }
            }
        }
    }

    // 2. Seed Pad sources (up to 6 closest pads inside/near window)
    let mut pad_sources: Vec<(f64, f64, LayerMask, (f64, f64), f64)> = sources
        .iter()
        .filter_map(|s| match *s {
            TreeSource::Pad { x, y, layers, escape } => {
                let (pgx, pgy) = grid.to_grid(x, y);
                if pgx >= win_x0 - 4 && pgx <= win_x1 + 4 && pgy >= win_y0 - 4 && pgy <= win_y1 + 4 {
                    let d2 = (x - goal_xy.0).powi(2) + (y - goal_xy.1).powi(2);
                    Some((x, y, layers, escape, d2))
                } else {
                    None
                }
            }
            TreeSource::GridTap { .. } => None,
        })
        .collect();
    pad_sources.sort_by(|a, b| a.4.partial_cmp(&b.4).unwrap_or(Ordering::Equal));
    pad_sources.truncate(6);

    for (px, py, p_layers, p_esc, _) in &pad_sources {
        let scands = layer_candidates(*p_layers, allowed_layers);
        if scands.is_empty() {
            continue;
        }
        let has_esc = p_esc.0.abs() > 1e-3 || p_esc.1.abs() > 1e-3;
        let mut pad_seeded = false;
        for &radius in &[2i32, 4i32] {
            let mut pts = grid.nearby_grid_points_radius(*px, *py, radius);
            if has_esc {
                for &dist_esc in &[0.6_f64, 0.9_f64] {
                    let ex = px + p_esc.0 * dist_esc;
                    let ey = py + p_esc.1 * dist_esc;
                    let eg = grid.to_grid(ex, ey);
                    if !pts.contains(&eg) {
                        pts.insert(0, eg);
                    }
                }
            }
            for &sl in &scands {
                let lmask = if sl == 0 {
                    LayerMask::Front
                } else {
                    LayerMask::Back
                };
                let mut seeded_on_layer = false;
                for &(gx, gy) in &pts {
                    if gx < win_x0 || gx > win_x1 || gy < win_y0 || gy > win_y1 {
                        continue;
                    }
                    let (wx, wy) = grid.to_world(gx, gy);
                    let eval = drc.evaluate_step(
                        *px,
                        *py,
                        wx,
                        wy,
                        entry_w,
                        clearance,
                        0.0,
                        false,
                        lmask,
                        net_id,
                        extra_ignore_nets,
                    );
                    if eval.hard_blocked || (eval.soft_conflicts > 0 && !cfg.allow_congestion) {
                        continue;
                    }
                    let id = idx_of(gx, gy, sl);
                    let dist_mm = ((wx - px).powi(2) + (wy - py).powi(2)).sqrt();
                    let mut init_g = (dist_mm * 1000.0).round() as i32;
                    if has_esc && (wx - px) * p_esc.0 + (wy - py) * p_esc.1 >= 0.0 {
                        init_g = (init_g - 60).max(0);
                    }
                    init_g = init_g.saturating_add(
                        cfg.present_penalty
                            .saturating_mul(eval.soft_conflicts as i32),
                    );
                    if init_g < g_score[id] {
                        g_score[id] = init_g;
                        parent[id] = u32::MAX;
                        arrived_dir[id] = 8;
                        steps_since_via[id] = u16::MAX;
                        source_pad[id] = Some((*px, *py, false));
                        heap.push(HeapItem {
                            f_score: init_g.saturating_add(heuristic(gx, gy)),
                            g_score: init_g,
                            idx: id,
                        });
                        seeded_on_layer = true;
                        pad_seeded = true;
                        any_start_seeded = true;
                    }
                }

                // If pad is boxed in on its own layer and vias are allowed, try via-in-pad escape
                if !seeded_on_layer && allow_via && cfg.allow_via_in_pad && allowed_layers == LayerMask::Both
                {
                    let (via_hard, via_soft) = drc.check_point_congestion(
                        *px,
                        *py,
                        via_size * 0.5,
                        clearance,
                        LayerMask::Both,
                        net_id,
                        extra_ignore_nets,
                    );
                    if !via_hard && (via_soft == 0 || cfg.allow_congestion) {
                        let opp_l = 1 - sl;
                        let opp_mask = if opp_l == 0 {
                            LayerMask::Front
                        } else {
                            LayerMask::Back
                        };
                        for &(gx, gy) in &pts {
                            if gx < win_x0 || gx > win_x1 || gy < win_y0 || gy > win_y1 {
                                continue;
                            }
                            let (wx, wy) = grid.to_world(gx, gy);
                            let eval = drc.evaluate_step(
                                *px,
                                *py,
                                wx,
                                wy,
                                entry_w,
                                clearance,
                                0.0,
                                false,
                                opp_mask,
                                net_id,
                                extra_ignore_nets,
                            );
                            if eval.hard_blocked || (eval.soft_conflicts > 0 && !cfg.allow_congestion) {
                                continue;
                            }
                            let id = idx_of(gx, gy, opp_l);
                            let total_soft = via_soft.saturating_add(eval.soft_conflicts) as i32;
                            let dist_from_start = ((wx - px).powi(2) + (wy - py).powi(2)).sqrt();
                            let init_g = via_cost
                                .max(MIN_VIA_COST)
                                .saturating_add((dist_from_start * 1000.0).round() as i32)
                                .saturating_add(cfg.present_penalty.saturating_mul(total_soft));
                            if init_g < g_score[id] {
                                g_score[id] = init_g;
                                parent[id] = u32::MAX;
                                arrived_dir[id] = 8;
                                steps_since_via[id] = if dist_from_start >= min_via_dist - 1e-6 {
                                    u16::MAX
                                } else {
                                    (dist_from_start / grid.step).floor() as u16
                                };
                                source_pad[id] = Some((*px, *py, true));
                                heap.push(HeapItem {
                                    f_score: init_g.saturating_add(heuristic(gx, gy)),
                                    g_score: init_g,
                                    idx: id,
                                });
                                pad_seeded = true;
                                any_start_seeded = true;
                            }
                        }
                    }
                }
            }
            if pad_seeded {
                break;
            }
        }
    }

    if !any_start_seeded {
        return AstarOutcome::Failed {
            jam_x: start_xy.0,
            jam_y: start_xy.1,
            reason: "Start pad completely blocked (no escape grid point)".to_string(),
        };
    }

    // Valid goal grid points that can connect to goal_xy (radius 2, then radius 4)
    let mut valid_goals: Vec<(i32, i32, u8)> = Vec::new();
    for &radius in &[2i32, 4i32] {
        let mut pts = grid.nearby_grid_points_radius(goal_xy.0, goal_xy.1, radius);
        if has_goal_esc {
            for &dist_esc in &[0.6_f64, 0.9_f64] {
                let ex = goal_xy.0 + cfg.goal_escape.0 * dist_esc;
                let ey = goal_xy.1 + cfg.goal_escape.1 * dist_esc;
                let eg = grid.to_grid(ex, ey);
                if !pts.contains(&eg) {
                    pts.insert(0, eg);
                }
            }
        }
        for &gl in goal_candidates {
            let lmask = if gl == 0 {
                LayerMask::Front
            } else {
                LayerMask::Back
            };
            let mut found_on_gl = false;
            for &(gx, gy) in &pts {
                if gx < win_x0 || gx > win_x1 || gy < win_y0 || gy > win_y1 {
                    continue;
                }
                let (wx, wy) = grid.to_world(gx, gy);
                let eval = drc.evaluate_step(
                    wx,
                    wy,
                    goal_xy.0,
                    goal_xy.1,
                    entry_w,
                    clearance,
                    0.0,
                    false,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                );
                if !eval.hard_blocked && (eval.soft_conflicts == 0 || cfg.allow_congestion) {
                    if !valid_goals.contains(&(gx, gy, gl)) {
                        valid_goals.push((gx, gy, gl));
                    }
                    found_on_gl = true;
                }
            }
            if !found_on_gl && allow_via && cfg.allow_via_in_pad && allowed_layers == LayerMask::Both
            {
                let (via_hard, via_soft) = drc.check_point_congestion(
                    goal_xy.0,
                    goal_xy.1,
                    via_size * 0.5,
                    clearance,
                    LayerMask::Both,
                    net_id,
                    extra_ignore_nets,
                );
                if !via_hard && (via_soft == 0 || cfg.allow_congestion) {
                    let opp_l = 1 - gl;
                    let opp_mask = if opp_l == 0 {
                        LayerMask::Front
                    } else {
                        LayerMask::Back
                    };
                    for &(gx, gy) in &pts {
                        if gx < win_x0 || gx > win_x1 || gy < win_y0 || gy > win_y1 {
                            continue;
                        }
                        let (wx, wy) = grid.to_world(gx, gy);
                        let eval = drc.evaluate_step(
                            wx,
                            wy,
                            goal_xy.0,
                            goal_xy.1,
                            entry_w,
                            clearance,
                            0.0,
                            false,
                            opp_mask,
                            net_id,
                            extra_ignore_nets,
                        );
                        if !eval.hard_blocked && (eval.soft_conflicts == 0 || cfg.allow_congestion)
                        {
                            if !valid_goals.contains(&(gx, gy, opp_l)) {
                                valid_goals.push((gx, gy, opp_l));
                            }
                        }
                    }
                }
            }
        }
        if !valid_goals.is_empty() {
            break;
        }
    }
    if valid_goals.is_empty() {
        return AstarOutcome::Failed {
            jam_x: goal_xy.0,
            jam_y: goal_xy.1,
            reason: "Goal pad completely blocked (no entry grid point)".to_string(),
        };
    }

    let mut expansions = 0usize;
    let mut reached_goal_idx: Option<usize> = None;
    let mut best_h = i32::MAX;
    let mut best_jam = (start_xy.0, start_xy.1);
    let check_history = cfg.history.map(|h| !h.is_empty()).unwrap_or(false);

    while let Some(HeapItem {
        idx,
        g_score: cur_g,
        ..
    }) = heap.pop()
    {
        if closed[idx] {
            continue;
        }
        closed[idx] = true;

        let (gx, gy, layer) = coords_of(idx);
        if valid_goals.contains(&(gx, gy, layer)) {
            reached_goal_idx = Some(idx);
            break;
        }

        let (wx, wy) = grid.to_world(gx, gy);
        let h_here = heuristic(gx, gy);
        if h_here < best_h {
            best_h = h_here;
            best_jam = (wx, wy);
        }

        expansions += 1;
        if expansions > max_expansions {
            break;
        }

        let layer_mask = if layer == 0 {
            LayerMask::Front
        } else {
            LayerMask::Back
        };
        let cur_dir = arrived_dir[idx];

        let near_terminal = ((gx - sgx).abs() <= 2 && (gy - sgy).abs() <= 2)
            || ((gx - ggx).abs() <= 2 && (gy - ggy).abs() <= 2);
        let check_w = if near_terminal {
            neck_down_width.unwrap_or(width)
        } else {
            width
        };

        for (d_idx, (dx, dy)) in DIRS.iter().enumerate() {
            let bend_cost = if cur_dir == 8 {
                0
            } else {
                let d_diff = (d_idx as i32 - cur_dir as i32).abs();
                let angle_steps = d_diff.min(8 - d_diff);
                if angle_steps >= 3 {
                    // Forbid acute angles (135 deg) and U-turns (180 deg)
                    continue;
                }
                match angle_steps {
                    0 => 0,
                    1 => 180,
                    _ => 600,
                }
            };
            let ngx = gx + dx;
            let ngy = gy + dy;
            if ngx < win_x0 || ngx > win_x1 || ngy < win_y0 || ngy > win_y1 {
                continue;
            }
            let nidx = idx_of(ngx, ngy, layer);
            if closed[nidx] {
                continue;
            }
            let (nwx, nwy) = grid.to_world(ngx, ngy);
            let mid_x = (wx + nwx) * 0.5;
            let mid_y = (wy + nwy) * 0.5;
            let near_own_pad = ((mid_x - goal_xy.0).powi(2) + (mid_y - goal_xy.1).powi(2)
                <= 0.65_f64.powi(2))
                || pad_sources.iter().any(|&(px, py, _, _, _)| {
                    (mid_x - px).powi(2) + (mid_y - py).powi(2) <= 0.65_f64.powi(2)
                });

            let eval = drc.evaluate_step(
                wx,
                wy,
                nwx,
                nwy,
                check_w,
                clearance,
                if near_own_pad { 0.0 } else { eff_repulsion_mm },
                false,
                layer_mask,
                net_id,
                extra_ignore_nets,
            );
            if eval.hard_blocked || (eval.soft_conflicts > 0 && !cfg.allow_congestion) {
                continue;
            }

            let mut base_cost: i32 = if *dx != 0 && *dy != 0 {
                step_diag
            } else {
                step_straight
            };
            if layer_bias > 0 && (*dx == 0 || *dy == 0) {
                if (layer == 0 && *dx == 0) || (layer == 1 && *dy == 0) {
                    base_cost = base_cost.saturating_add(layer_bias);
                }
            }
            let guide_cost = if guide_path.len() >= 2 {
                (point_to_polyline_dist(nwx, nwy, guide_path) * 45.0) as i32
            } else {
                0
            };
            let hist_cost = if check_history {
                cfg.history.map(|h| h.get(nwx, nwy, layer)).unwrap_or(0)
            } else {
                0
            };
            let cong_cost = if eval.soft_conflicts > 0 {
                cfg.present_penalty.saturating_mul(eval.soft_conflicts as i32)
            } else {
                0
            };
            let step_len_um: i64 = if *dx != 0 && *dy != 0 {
                step_diag as i64
            } else {
                step_straight as i64
            };
            let rep_cost = ((eval.pad_repulsion as i64 * step_len_um * 18) / 10_000) as i32;
            let squeeze_cost = ((eval.pin_squeeze as i64 * step_len_um * 160) / 10_000) as i32;

            let step_cost = base_cost
                .saturating_add(bend_cost)
                .saturating_add(guide_cost)
                .saturating_add(rep_cost)
                .saturating_add(squeeze_cost)
                .saturating_add(hist_cost)
                .saturating_add(cong_cost);

            let ng = cur_g.saturating_add(step_cost);
            if ng < g_score[nidx] {
                g_score[nidx] = ng;
                parent[nidx] = idx as u32;
                arrived_dir[nidx] = d_idx as u8;
                steps_since_via[nidx] = steps_since_via[idx].saturating_add(1);
                heap.push(HeapItem {
                    f_score: ng.saturating_add(heuristic(ngx, ngy)),
                    g_score: ng,
                    idx: nidx,
                });
            }
        }

        // Layer transition via
        if allow_via && allowed_layers == LayerMask::Both {
            let mut via_spacing_ok = steps_since_via[idx] >= min_via_steps_lb;
            if via_spacing_ok && steps_since_via[idx] <= max_via_check_steps {
                let mut cur_walk = idx;
                let mut prev_via_xy: Option<(f64, f64)> = None;
                for _ in 0..=(max_via_check_steps + 4) {
                    let p = parent[cur_walk];
                    if p == u32::MAX {
                        if let Some((spx, spy, true)) = source_pad[cur_walk] {
                            prev_via_xy = Some((spx, spy));
                        }
                        break;
                    }
                    let p_idx = p as usize;
                    let (_, _, cl) = coords_of(cur_walk);
                    let (pgx, pgy, pl) = coords_of(p_idx);
                    if pl != cl {
                        prev_via_xy = Some(grid.to_world(pgx, pgy));
                        break;
                    }
                    cur_walk = p_idx;
                }
                if let Some((pvx, pvy)) = prev_via_xy {
                    if (wx - pvx).powi(2) + (wy - pvy).powi(2) < (min_via_dist - 1e-6).powi(2) {
                        via_spacing_ok = false;
                    }
                }
            }
            if via_spacing_ok {
                let (via_hard, via_soft) = drc.check_point_congestion(
                    wx,
                    wy,
                    via_size * 0.5,
                    clearance,
                    LayerMask::Both,
                    net_id,
                    extra_ignore_nets,
                );
                if !via_hard && (via_soft == 0 || cfg.allow_congestion) {
                    let eff_via_c = via_cost.max(MIN_VIA_COST);
                    let near_pad_penalty = if eff_via_c > 50
                        && (((gx - sgx).abs() <= 1 && (gy - sgy).abs() <= 1)
                            || ((gx - ggx).abs() <= 1 && (gy - ggy).abs() <= 1))
                    {
                        800
                    } else {
                        0
                    };
                    let nlayer = 1 - layer;
                    let nidx = idx_of(gx, gy, nlayer);
                    if !closed[nidx] {
                        let hist_cost = if check_history {
                            cfg.history.map(|h| h.get(wx, wy, nlayer)).unwrap_or(0)
                        } else {
                            0
                        };
                        let cong_cost = if via_soft > 0 {
                            cfg.present_penalty.saturating_mul(via_soft as i32)
                        } else {
                            0
                        };
                        let ng = cur_g
                            .saturating_add(eff_via_c)
                            .saturating_add(near_pad_penalty)
                            .saturating_add(hist_cost)
                            .saturating_add(cong_cost);
                        if ng < g_score[nidx] {
                            g_score[nidx] = ng;
                            parent[nidx] = idx as u32;
                            arrived_dir[nidx] = 8;
                            steps_since_via[nidx] = 0;
                            heap.push(HeapItem {
                                f_score: ng.saturating_add(heuristic(gx, gy)),
                                g_score: ng,
                                idx: nidx,
                            });
                        }
                    }
                }
            }
        }
    }

    let goal_idx = match reached_goal_idx {
        Some(idx) => idx,
        None => {
            let reason = if expansions > max_expansions {
                "A* expansion budget exhausted (congested corridor)".to_string()
            } else {
                "Path completely blocked by obstacles".to_string()
            };
            return AstarOutcome::Failed {
                jam_x: best_jam.0,
                jam_y: best_jam.1,
                reason,
            };
        }
    };

    // Reconstruct path
    let mut rev_nodes: Vec<(i32, i32, u8)> = Vec::new();
    let mut cur = goal_idx;
    let start_cell_idx: usize;
    loop {
        rev_nodes.push(coords_of(cur));
        let p = parent[cur];
        if p == u32::MAX {
            start_cell_idx = cur;
            break;
        }
        cur = p as usize;
    }
    rev_nodes.reverse();
    if rev_nodes.is_empty() {
        return AstarOutcome::Failed {
            jam_x: start_xy.0,
            jam_y: start_xy.1,
            reason: "Empty reconstructed path".to_string(),
        };
    }
    let start_origin = source_pad[start_cell_idx];

    // Collapse redundant L -> opp -> L via pairs when the base layer is completely DRC-clear
    loop {
        let mut changed = false;
        let len = rev_nodes.len();
        let mut k1_opt: Option<usize> = None;
        for i in 1..len {
            if rev_nodes[i].2 != rev_nodes[i - 1].2 {
                if let Some(k1) = k1_opt {
                    if rev_nodes[i].2 == rev_nodes[k1 - 1].2 {
                        let k2 = i;
                        let base_layer = rev_nodes[k2].2;
                        let base_mask = if base_layer == 0 {
                            LayerMask::Front
                        } else {
                            LayerMask::Back
                        };
                        let mut all_clear = true;
                        for j in k1..(k2 - 1) {
                            let (ax, ay) = grid.to_world(rev_nodes[j].0, rev_nodes[j].1);
                            let (bx, by) = grid.to_world(rev_nodes[j + 1].0, rev_nodes[j + 1].1);
                            if (ax - bx).abs() <= 1e-6 && (ay - by).abs() <= 1e-6 {
                                continue;
                            }
                            if !drc.is_segment_clear_except(
                                ax,
                                ay,
                                bx,
                                by,
                                width,
                                clearance,
                                base_mask,
                                net_id,
                                extra_ignore_nets,
                            ) {
                                all_clear = false;
                                break;
                            }
                        }
                        if all_clear {
                            for j in k1..k2 {
                                rev_nodes[j].2 = base_layer;
                            }
                            rev_nodes.dedup();
                            changed = true;
                            break;
                        }
                        k1_opt = Some(i);
                    } else {
                        k1_opt = Some(i);
                    }
                } else {
                    k1_opt = Some(i);
                }
            }
        }
        if !changed {
            break;
        }
    }

    // Compress collinear grid steps into clean segments + vias
    let mut segments: Vec<RoutedSegment> = Vec::new();
    let mut vias: Vec<RoutedVia> = Vec::new();

    if let Some((spx, spy, via_in_pad)) = start_origin {
        if via_in_pad {
            vias.push(RoutedVia {
                x: spx,
                y: spy,
                size: via_size,
                drill: via_drill,
                layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
                net_id,
            });
        }
        let first_w = grid.to_world(rev_nodes[0].0, rev_nodes[0].1);
        if (first_w.0 - spx).abs() > 1e-3 || (first_w.1 - spy).abs() > 1e-3 {
            let lmask = if rev_nodes[0].2 == 0 {
                LayerMask::Front
            } else {
                LayerMask::Back
            };
            let eval = drc.evaluate_step(
                spx,
                spy,
                first_w.0,
                first_w.1,
                entry_w,
                clearance,
                0.0,
                false,
                lmask,
                net_id,
                extra_ignore_nets,
            );
            if eval.hard_blocked || (eval.soft_conflicts > 0 && !cfg.allow_congestion) {
                return AstarOutcome::Failed {
                    jam_x: spx,
                    jam_y: spy,
                    reason: "Start snap segment blocked".to_string(),
                };
            }
            segments.push(RoutedSegment {
                x1: spx,
                y1: spy,
                x2: first_w.0,
                y2: first_w.1,
                width: entry_w,
                layer: layer_name(rev_nodes[0].2),
                net_id,
            });
        }
    }

    let mut run_start = rev_nodes[0];
    let mut prev = rev_nodes[0];
    let mut prev_dir = (0i32, 0i32);
    let mut has_dir = false;

    for &curr in rev_nodes.iter().skip(1) {
        if curr.2 != prev.2 {
            let (x1, y1) = grid.to_world(run_start.0, run_start.1);
            let (x2, y2) = grid.to_world(prev.0, prev.1);
            if (x2 - x1).abs() > 1e-4 || (y2 - y1).abs() > 1e-4 {
                segments.push(RoutedSegment {
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    layer: layer_name(prev.2),
                    net_id,
                });
            }
            let (vx, vy) = grid.to_world(curr.0, curr.1);
            vias.push(RoutedVia {
                x: vx,
                y: vy,
                size: via_size,
                drill: via_drill,
                layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
                net_id,
            });
            run_start = curr;
            has_dir = false;
        } else {
            let d = (curr.0 - prev.0, curr.1 - prev.1);
            if has_dir && d != prev_dir {
                let (x1, y1) = grid.to_world(run_start.0, run_start.1);
                let (x2, y2) = grid.to_world(prev.0, prev.1);
                if (x2 - x1).abs() > 1e-4 || (y2 - y1).abs() > 1e-4 {
                    segments.push(RoutedSegment {
                        x1,
                        y1,
                        x2,
                        y2,
                        width,
                        layer: layer_name(prev.2),
                        net_id,
                    });
                }
                run_start = prev;
            }
            prev_dir = d;
            has_dir = true;
        }
        prev = curr;
    }

    let (x1, y1) = grid.to_world(run_start.0, run_start.1);
    let (x2, y2) = grid.to_world(prev.0, prev.1);
    if (x2 - x1).abs() > 1e-4 || (y2 - y1).abs() > 1e-4 {
        segments.push(RoutedSegment {
            x1,
            y1,
            x2,
            y2,
            width,
            layer: layer_name(prev.2),
            net_id,
        });
    }

    // Connect last grid point to exact goal pad center
    if (x2 - goal_xy.0).abs() > 1e-3 || (y2 - goal_xy.1).abs() > 1e-3 {
        let lmask = if prev.2 == 0 {
            LayerMask::Front
        } else {
            LayerMask::Back
        };
        let eval = drc.evaluate_step(
            x2,
            y2,
            goal_xy.0,
            goal_xy.1,
            entry_w,
            clearance,
            0.0,
            false,
            lmask,
            net_id,
            extra_ignore_nets,
        );
        if eval.hard_blocked || (eval.soft_conflicts > 0 && !cfg.allow_congestion) {
            return AstarOutcome::Failed {
                jam_x: goal_xy.0,
                jam_y: goal_xy.1,
                reason: "Goal snap segment blocked".to_string(),
            };
        }
        segments.push(RoutedSegment {
            x1: x2,
            y1: y2,
            x2: goal_xy.0,
            y2: goal_xy.1,
            width: entry_w,
            layer: layer_name(prev.2),
            net_id,
        });
    }

    if !goal_candidates.contains(&prev.2) {
        vias.push(RoutedVia {
            x: goal_xy.0,
            y: goal_xy.1,
            size: via_size,
            drill: via_drill,
            layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            net_id,
        });
    }

    // Tapered neck-down: keep narrow width within 0.8 mm of pads, then flare to full width
    if let Some(nd_w) = neck_down_width {
        if nd_w < width && !segments.is_empty() {
            let neck_len = 0.8_f64;
            let first = segments[0].clone();
            let f_len = ((first.x2 - first.x1).powi(2) + (first.y2 - first.y1).powi(2)).sqrt();
            if f_len > 1.0 {
                let t = (neck_len / f_len).clamp(0.1, 0.7);
                let mx = first.x1 + (first.x2 - first.x1) * t;
                let my = first.y1 + (first.y2 - first.y1) * t;
                let lmask = LayerMask::from_layer_str(&first.layer);
                let wide_eval = drc.evaluate_step(
                    mx,
                    my,
                    first.x2,
                    first.y2,
                    width,
                    clearance,
                    0.0,
                    false,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                );
                let wide_w = if !wide_eval.hard_blocked
                    && (wide_eval.soft_conflicts == 0 || cfg.allow_congestion)
                {
                    width
                } else {
                    nd_w
                };
                segments.splice(
                    0..=0,
                    [
                        RoutedSegment {
                            x1: first.x1,
                            y1: first.y1,
                            x2: mx,
                            y2: my,
                            width: nd_w,
                            layer: first.layer.clone(),
                            net_id,
                        },
                        RoutedSegment {
                            x1: mx,
                            y1: my,
                            x2: first.x2,
                            y2: first.y2,
                            width: wide_w,
                            layer: first.layer,
                            net_id,
                        },
                    ],
                );
            } else {
                segments[0].width = nd_w;
            }

            let last_idx = segments.len() - 1;
            let last = segments[last_idx].clone();
            let l_len = ((last.x2 - last.x1).powi(2) + (last.y2 - last.y1).powi(2)).sqrt();
            if l_len > 1.0 {
                let t = 1.0 - (neck_len / l_len).clamp(0.1, 0.7);
                let mx = last.x1 + (last.x2 - last.x1) * t;
                let my = last.y1 + (last.y2 - last.y1) * t;
                let lmask = LayerMask::from_layer_str(&last.layer);
                let wide_eval = drc.evaluate_step(
                    last.x1,
                    last.y1,
                    mx,
                    my,
                    width,
                    clearance,
                    0.0,
                    false,
                    lmask,
                    net_id,
                    extra_ignore_nets,
                );
                let wide_w = if !wide_eval.hard_blocked
                    && (wide_eval.soft_conflicts == 0 || cfg.allow_congestion)
                {
                    width
                } else {
                    nd_w
                };
                segments.splice(
                    last_idx..=last_idx,
                    [
                        RoutedSegment {
                            x1: last.x1,
                            y1: last.y1,
                            x2: mx,
                            y2: my,
                            width: wide_w,
                            layer: last.layer.clone(),
                            net_id,
                        },
                        RoutedSegment {
                            x1: mx,
                            y1: my,
                            x2: last.x2,
                            y2: last.y2,
                            width: nd_w,
                            layer: last.layer,
                            net_id,
                        },
                    ],
                );
            } else {
                segments[last_idx].width = nd_w;
            }
        }
    }

    AstarOutcome::Routed(segments, vias)
}

fn layer_name(layer: u8) -> String {
    if layer == 0 {
        "F.Cu".to_string()
    } else {
        "B.Cu".to_string()
    }
}

#[allow(dead_code)]
pub fn route_point_to_point(
    grid: &GridSpec,
    drc: &DrcIndex,
    start_xy: (f64, f64),
    goal_xy: (f64, f64),
    width: f64,
    neck_down_width: Option<f64>,
    clearance: f64,
    via_size: f64,
    via_drill: f64,
    net_id: i32,
    guide_path: &[Point2D],
    allow_via: bool,
) -> Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> {
    route_point_to_point_layers(
        grid,
        drc,
        start_xy,
        goal_xy,
        LayerMask::Both,
        LayerMask::Both,
        width,
        neck_down_width,
        clearance,
        via_size,
        via_drill,
        net_id,
        guide_path,
        allow_via,
        150_000,
        450,
        LayerMask::Both,
        0.8,
        true,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drc_rtree::DrcItem;

    #[test]
    fn sloped_path_with_low_via_cost_and_history_produces_zero_vias() {
        let items = vec![
            DrcItem::pad(14.5, 11.5, 15.5, 12.5, 1, LayerMask::Back),
            DrcItem::pad(18.5, 25.5, 19.5, 26.5, 1, LayerMask::Back),
            // Two flanking pads on B.Cu forming a clear sloped corridor
            DrcItem::pad(11.5, 14.0, 14.0, 17.0, 2, LayerMask::Back),
            DrcItem::pad(18.0, 18.0, 20.5, 21.0, 3, LayerMask::Back),
        ];
        let drc = DrcIndex::new(items);
        let grid = GridSpec::from_bbox([0.0, 0.0, 40.0, 40.0], 0.125);

        let mut history = HistoryGrid::new();
        history.add_segment(15.0, 16.0, 17.0, 21.0, 1, 500);
        let cfg = AstarConfig {
            history: Some(&history),
            ..AstarConfig::default()
        };

        let outcome = route_point_to_point_advanced(
            &grid,
            &drc,
            (15.0, 12.0),
            (19.0, 26.0),
            LayerMask::Back,
            LayerMask::Back,
            0.25,
            None,
            0.2,
            0.6,
            0.3,
            1,
            &[],
            &[],
            true,
            150_000,
            20,
            LayerMask::Both,
            0.0,
            true,
            &cfg,
        );
        match outcome {
            AstarOutcome::Routed(segs, vias) => {
                assert!(!segs.is_empty());
                assert_eq!(vias.len(), 0, "Expected 0 vias on clear B.Cu, got {vias:?}");
            }
            AstarOutcome::Failed { reason, .. } => panic!("Routing failed: {reason}"),
        }
    }

    #[test]
    fn obstacle_crossing_places_properly_spaced_vias() {
        // Vertical wall on F.Cu forcing net 1 to cross on B.Cu using 2 vias
        let items = vec![
            DrcItem::pad(9.5, 19.5, 10.5, 20.5, 1, LayerMask::Front),
            DrcItem::pad(24.5, 19.5, 25.5, 20.5, 1, LayerMask::Front),
            DrcItem::pad(15.0, 5.0, 19.0, 35.0, 2, LayerMask::Front),
        ];
        let drc = DrcIndex::new(items);
        let grid = GridSpec::from_bbox([0.0, 0.0, 40.0, 40.0], 0.25);

        let outcome = route_point_to_point_advanced(
            &grid,
            &drc,
            (10.0, 20.0),
            (25.0, 20.0),
            LayerMask::Front,
            LayerMask::Front,
            0.25,
            None,
            0.2,
            0.6,
            0.3,
            1,
            &[],
            &[],
            true,
            150_000,
            220,
            LayerMask::Both,
            0.0,
            true,
            &AstarConfig::default(),
        );
        match outcome {
            AstarOutcome::Routed(_segs, vias) => {
                assert_eq!(vias.len(), 2, "Expected 2 vias to cross obstacle, got {vias:?}");
                let d = ((vias[0].x - vias[1].x).powi(2) + (vias[0].y - vias[1].y).powi(2)).sqrt();
                assert!(
                    d >= 0.6 + 0.2 - 1e-4,
                    "Vias too close ({d:.4} mm): {vias:?}"
                );
            }
            AstarOutcome::Failed { reason, .. } => panic!("Routing failed: {reason}"),
        }
    }

    #[test]
    fn avoids_routing_through_close_pin_row_when_detour_open() {
        // 4 closely-spaced 2.54mm THT pads (1.6x1.6mm) directly between start (15, 10) and goal (15, 20)
        let mut items = vec![
            DrcItem::pad(14.5, 9.5, 15.5, 10.5, 1, LayerMask::Front),
            DrcItem::pad(14.5, 19.5, 15.5, 20.5, 1, LayerMask::Front),
        ];
        let pin_xs = [11.19, 13.73, 16.27, 18.81];
        for (i, &px) in pin_xs.iter().enumerate() {
            items.push(DrcItem::pad(
                px - 0.8,
                15.0 - 0.8,
                px + 0.8,
                15.0 + 0.8,
                (i + 2) as i32,
                LayerMask::Both,
            ));
        }
        let drc = DrcIndex::new(items);
        let grid = GridSpec::from_bbox([0.0, 0.0, 35.0, 30.0], 0.25);

        let outcome = route_point_to_point_advanced(
            &grid,
            &drc,
            (15.0, 10.0),
            (15.0, 20.0),
            LayerMask::Front,
            LayerMask::Front,
            0.25,
            None,
            0.2,
            0.6,
            0.3,
            1,
            &[],
            &[],
            false,
            110_000,
            10_000,
            LayerMask::Front,
            1.5,
            true,
            &AstarConfig::default(),
        );
        match outcome {
            AstarOutcome::Routed(segs, _vias) => {
                assert!(!segs.is_empty());
                for s in &segs {
                    // Must not cross y=15.0 inside the pin row x-span [10.4, 19.6]
                    let min_y = s.y1.min(s.y2);
                    let max_y = s.y1.max(s.y2);
                    if min_y <= 15.8 && max_y >= 14.2 {
                        let min_x = s.x1.min(s.x2);
                        let max_x = s.x1.max(s.x2);
                        assert!(
                            max_x < 10.0 || min_x > 20.0,
                            "Trace squeezed through/near pin row: {s:?}"
                        );
                    }
                }
            }
            AstarOutcome::Failed { reason, .. } => panic!("Routing failed: {reason}"),
        }
    }
}
