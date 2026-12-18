use crate::types::Point2D;
use rstar::{RTree, RTreeObject, AABB};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LayerMask {
    Front,
    Back,
    Both,
}

impl LayerMask {
    pub fn from_layer_str(s: &str) -> Self {
        match s {
            "F.Cu" => LayerMask::Front,
            "B.Cu" => LayerMask::Back,
            _ => LayerMask::Both,
        }
    }

    pub fn from_layers(layers: &[String], is_tht: bool) -> Self {
        if is_tht || layers.iter().any(|l| l == "*.Cu") {
            return LayerMask::Both;
        }
        let has_f = layers.iter().any(|l| l == "F.Cu");
        let has_b = layers.iter().any(|l| l == "B.Cu");
        match (has_f, has_b) {
            (true, true) => LayerMask::Both,
            (true, false) => LayerMask::Front,
            (false, true) => LayerMask::Back,
            _ => LayerMask::Both,
        }
    }

    pub fn overlaps(self, other: LayerMask) -> bool {
        matches!(
            (self, other),
            (LayerMask::Both, _)
                | (_, LayerMask::Both)
                | (LayerMask::Front, LayerMask::Front)
                | (LayerMask::Back, LayerMask::Back)
        )
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum DrcShape {
    /// Axis-aligned pad rectangle [min_x, min_y, max_x, max_y]
    PadRect {
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    },
    /// Capsule (line segment from (x1, y1) to (x2, y2) with half_width)
    Segment {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        half_w: f64,
    },
    /// Circular via centered at (x, y) with radius = size * 0.5
    Via { x: f64, y: f64, radius: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct DrcItem {
    pub shape: DrcShape,
    pub net_id: i32,
    pub layer: LayerMask,
    pub is_mutable: bool,
}

impl DrcItem {
    pub fn pad(min_x: f64, min_y: f64, max_x: f64, max_y: f64, net_id: i32, layer: LayerMask) -> Self {
        Self {
            shape: DrcShape::PadRect {
                min_x,
                min_y,
                max_x,
                max_y,
            },
            net_id,
            layer,
            is_mutable: false,
        }
    }

    pub fn segment(
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        net_id: i32,
        layer: LayerMask,
        is_mutable: bool,
    ) -> Self {
        Self {
            shape: DrcShape::Segment {
                x1,
                y1,
                x2,
                y2,
                half_w: width * 0.5,
            },
            net_id,
            layer,
            is_mutable,
        }
    }

    pub fn via(x: f64, y: f64, size: f64, net_id: i32, is_mutable: bool) -> Self {
        Self {
            shape: DrcShape::Via {
                x,
                y,
                radius: size * 0.5,
            },
            net_id,
            layer: LayerMask::Both,
            is_mutable,
        }
    }

    pub fn is_pad(&self) -> bool {
        matches!(self.shape, DrcShape::PadRect { .. })
    }
}

impl RTreeObject for DrcItem {
    type Envelope = AABB<[f64; 2]>;

    fn envelope(&self) -> Self::Envelope {
        match self.shape {
            DrcShape::PadRect {
                min_x,
                min_y,
                max_x,
                max_y,
            } => AABB::from_corners([min_x, min_y], [max_x, max_y]),
            DrcShape::Segment {
                x1,
                y1,
                x2,
                y2,
                half_w,
            } => AABB::from_corners(
                [x1.min(x2) - half_w, y1.min(y2) - half_w],
                [x1.max(x2) + half_w, y1.max(y2) + half_w],
            ),
            DrcShape::Via { x, y, radius } => {
                AABB::from_corners([x - radius, y - radius], [x + radius, y + radius])
            }
        }
    }
}

/// Squared distance from point (px, py) to segment (ax, ay)-(bx, by).
#[inline]
pub fn dist2_point_to_segment(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-12 {
        return (px - ax).powi(2) + (py - ay).powi(2);
    }
    let t = (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0);
    let cx = ax + t * dx;
    let cy = ay + t * dy;
    (px - cx).powi(2) + (py - cy).powi(2)
}

#[inline]
fn orient(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> f64 {
    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
}

#[inline]
fn on_segment(ax: f64, ay: f64, bx: f64, by: f64, px: f64, py: f64) -> bool {
    px >= ax.min(bx) - 1e-9
        && px <= ax.max(bx) + 1e-9
        && py >= ay.min(by) - 1e-9
        && py <= ay.max(by) + 1e-9
}

fn segments_intersect(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    dx: f64,
    dy: f64,
) -> bool {
    let o1 = orient(ax, ay, bx, by, cx, cy);
    let o2 = orient(ax, ay, bx, by, dx, dy);
    let o3 = orient(cx, cy, dx, dy, ax, ay);
    let o4 = orient(cx, cy, dx, dy, bx, by);

    if (o1 > 1e-9 && o2 < -1e-9 || o1 < -1e-9 && o2 > 1e-9)
        && (o3 > 1e-9 && o4 < -1e-9 || o3 < -1e-9 && o4 > 1e-9)
    {
        return true;
    }
    if o1.abs() <= 1e-9 && on_segment(ax, ay, bx, by, cx, cy) {
        return true;
    }
    if o2.abs() <= 1e-9 && on_segment(ax, ay, bx, by, dx, dy) {
        return true;
    }
    if o3.abs() <= 1e-9 && on_segment(cx, cy, dx, dy, ax, ay) {
        return true;
    }
    if o4.abs() <= 1e-9 && on_segment(cx, cy, dx, dy, bx, by) {
        return true;
    }
    false
}

/// Exact minimum Euclidean distance between segment A and segment B.
#[inline]
pub fn dist_segment_to_segment(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    dx: f64,
    dy: f64,
) -> f64 {
    if segments_intersect(ax, ay, bx, by, cx, cy, dx, dy) {
        return 0.0;
    }
    let d1 = dist2_point_to_segment(ax, ay, cx, cy, dx, dy);
    let d2 = dist2_point_to_segment(bx, by, cx, cy, dx, dy);
    let d3 = dist2_point_to_segment(cx, cy, ax, ay, bx, by);
    let d4 = dist2_point_to_segment(dx, dy, ax, ay, bx, by);
    d1.min(d2).min(d3).min(d4).sqrt()
}

/// Exact minimum Euclidean distance from point (px, py) to axis-aligned rect.
#[inline]
pub fn dist_point_to_rect(px: f64, py: f64, min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> f64 {
    let cx = px.clamp(min_x, max_x);
    let cy = py.clamp(min_y, max_y);
    ((px - cx).powi(2) + (py - cy).powi(2)).sqrt()
}

/// Exact minimum Euclidean distance from segment (x1, y1)-(x2, y2) to axis-aligned rect.
pub fn dist_segment_to_rect(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
) -> f64 {
    // If either endpoint is inside rect, distance is 0
    if (x1 >= min_x && x1 <= max_x && y1 >= min_y && y1 <= max_y)
        || (x2 >= min_x && x2 <= max_x && y2 >= min_y && y2 <= max_y)
    {
        return 0.0;
    }
    // Check intersection with the 4 rect edges
    if segments_intersect(x1, y1, x2, y2, min_x, min_y, max_x, min_y)
        || segments_intersect(x1, y1, x2, y2, max_x, min_y, max_x, max_y)
        || segments_intersect(x1, y1, x2, y2, max_x, max_y, min_x, max_y)
        || segments_intersect(x1, y1, x2, y2, min_x, max_y, min_x, min_y)
    {
        return 0.0;
    }
    // Otherwise minimum of endpoint-to-rect and corner-to-segment distances
    let d_end1 = dist_point_to_rect(x1, y1, min_x, min_y, max_x, max_y);
    let d_end2 = dist_point_to_rect(x2, y2, min_x, min_y, max_x, max_y);
    let c1 = dist2_point_to_segment(min_x, min_y, x1, y1, x2, y2).sqrt();
    let c2 = dist2_point_to_segment(max_x, min_y, x1, y1, x2, y2).sqrt();
    let c3 = dist2_point_to_segment(max_x, max_y, x1, y1, x2, y2).sqrt();
    let c4 = dist2_point_to_segment(min_x, max_y, x1, y1, x2, y2).sqrt();
    d_end1.min(d_end2).min(c1).min(c2).min(c3).min(c4)
}

#[derive(Debug, Clone, Copy)]
pub struct StepEval {
    pub hard_blocked: bool,
    pub soft_conflicts: u8,
    pub pad_repulsion: i32,
    pub pin_squeeze: i32,
    pub parallel_hug: bool,
}

#[derive(Debug, Clone, Default)]
pub struct OutlineGuard {
    poly: Vec<(f64, f64)>,
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl OutlineGuard {
    pub fn inactive() -> Self {
        Self::default()
    }

    pub fn from_points(pts: &[Point2D]) -> Self {
        if pts.len() < 3 {
            return Self::inactive();
        }
        let mut poly: Vec<(f64, f64)> = pts.iter().map(|p| (p.x, p.y)).collect();
        if poly.len() >= 2 {
            let first = poly[0];
            let last = *poly.last().unwrap();
            if (first.0 - last.0).abs() < 1e-6 && (first.1 - last.1).abs() < 1e-6 {
                poly.pop();
            }
        }
        if poly.len() < 3 {
            return Self::inactive();
        }
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;
        for &(x, y) in &poly {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        Self {
            poly,
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.poly.len() >= 3
    }

    pub fn contains_point(&self, x: f64, y: f64) -> bool {
        if !self.is_active() {
            return true;
        }
        if x < self.min_x - 1e-6 || x > self.max_x + 1e-6 || y < self.min_y - 1e-6 || y > self.max_y + 1e-6 {
            return false;
        }
        let n = self.poly.len();
        // Treat points right on an edge as inside
        for i in 0..n {
            let (ax, ay) = self.poly[i];
            let (bx, by) = self.poly[(i + 1) % n];
            if dist2_point_to_segment(x, y, ax, ay, bx, by) <= 1e-8 {
                return true;
            }
        }
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let (xi, yi) = self.poly[i];
            let (xj, yj) = self.poly[j];
            if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi) {
                inside = !inside;
            }
            j = i;
        }
        inside
    }

    pub fn min_dist_to_edge(&self, x: f64, y: f64) -> f64 {
        if !self.is_active() {
            return f64::MAX;
        }
        let n = self.poly.len();
        let mut best2 = f64::MAX;
        for i in 0..n {
            let (ax, ay) = self.poly[i];
            let (bx, by) = self.poly[(i + 1) % n];
            let d2 = dist2_point_to_segment(x, y, ax, ay, bx, by);
            if d2 < best2 {
                best2 = d2;
            }
        }
        best2.sqrt()
    }

    pub fn is_point_inside(&self, x: f64, y: f64, margin: f64) -> bool {
        if !self.is_active() {
            return true;
        }
        if !self.contains_point(x, y) {
            return false;
        }
        if margin <= 0.0 {
            return true;
        }
        self.min_dist_to_edge(x, y) >= margin - 1e-6
    }

    pub fn is_segment_inside(&self, x1: f64, y1: f64, x2: f64, y2: f64, margin: f64) -> bool {
        if !self.is_active() {
            return true;
        }
        if x1.min(x2) < self.min_x - 1e-6
            || x1.max(x2) > self.max_x + 1e-6
            || y1.min(y2) < self.min_y - 1e-6
            || y1.max(y2) > self.max_y + 1e-6
        {
            return false;
        }
        if !self.contains_point(x1, y1)
            || !self.contains_point(x2, y2)
            || !self.contains_point((x1 + x2) * 0.5, (y1 + y2) * 0.5)
        {
            return false;
        }
        let n = self.poly.len();
        for i in 0..n {
            let (ax, ay) = self.poly[i];
            let (bx, by) = self.poly[(i + 1) % n];
            let d = dist_segment_to_segment(x1, y1, x2, y2, ax, ay, bx, by);
            if d < margin - 1e-6 {
                return false;
            }
        }
        true
    }
}

pub struct DrcIndex {
    tree: RTree<DrcItem>,
    outline: OutlineGuard,
    edge_margin_mm: f64,
}

impl DrcIndex {
    pub fn new(initial_items: Vec<DrcItem>) -> Self {
        Self {
            tree: RTree::bulk_load(initial_items),
            outline: OutlineGuard::inactive(),
            edge_margin_mm: 0.12,
        }
    }

    pub fn set_outline(&mut self, outline: OutlineGuard, edge_margin_mm: f64) {
        self.outline = outline;
        self.edge_margin_mm = edge_margin_mm;
    }

    pub fn insert_segment(
        &mut self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        net_id: i32,
        layer: LayerMask,
    ) {
        self.tree
            .insert(DrcItem::segment(x1, y1, x2, y2, width, net_id, layer, true));
    }

    pub fn insert_via(&mut self, x: f64, y: f64, size: f64, net_id: i32) {
        self.tree.insert(DrcItem::via(x, y, size, net_id, true));
    }

    /// Remove all mutable (routed) segments/vias belonging to `net_id` for rip-up & reroute.
    pub fn remove_net(&mut self, net_id: i32) {
        let to_remove: Vec<DrcItem> = self
            .tree
            .iter()
            .filter(|item| item.is_mutable && item.net_id == net_id)
            .cloned()
            .collect();
        for item in to_remove {
            self.tree.remove(&item);
        }
    }

    /// Exact clearance check for a circular point (trace node or via) at (x, y).
    pub fn is_point_clear(
        &self,
        x: f64,
        y: f64,
        half_width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
    ) -> bool {
        self.is_point_clear_except(x, y, half_width, clearance, layer, net_id, &[])
    }

    /// Exact clearance check for a circular point (trace node or via) at (x, y),
    /// ignoring `net_id` and any net in `extra_ignore_nets`.
    pub fn is_point_clear_except(
        &self,
        x: f64,
        y: f64,
        half_width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
        extra_ignore_nets: &[i32],
    ) -> bool {
        if !self.outline.is_point_inside(x, y, self.edge_margin_mm) {
            return false;
        }
        let pad = half_width + clearance;
        let query = AABB::from_corners([x - pad, y - pad], [x + pad, y + pad]);
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if item.net_id == net_id
                || extra_ignore_nets.contains(&item.net_id)
                || !item.layer.overlaps(layer)
            {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                } => dist_point_to_rect(x, y, min_x, min_y, max_x, max_y) - half_width,
                DrcShape::Segment {
                    x1,
                    y1,
                    x2,
                    y2,
                    half_w,
                } => dist2_point_to_segment(x, y, x1, y1, x2, y2).sqrt() - half_w - half_width,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => ((x - vx).powi(2) + (y - vy).powi(2)).sqrt() - radius - half_width,
            };
            if dist < clearance - 1e-6 {
                return false;
            }
        }
        true
    }

    /// Exact clearance check for a capsule segment from (x1, y1) to (x2, y2) with `width`,
    /// ignoring `net_id` and any net in `extra_ignore_nets`.
    pub fn is_segment_clear_except(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
        extra_ignore_nets: &[i32],
    ) -> bool {
        if !self.outline.is_segment_inside(x1, y1, x2, y2, self.edge_margin_mm) {
            return false;
        }
        let half = width * 0.5;
        let pad = half + clearance;
        let query = AABB::from_corners(
            [x1.min(x2) - pad, y1.min(y2) - pad],
            [x1.max(x2) + pad, y1.max(y2) + pad],
        );
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if item.net_id == net_id
                || extra_ignore_nets.contains(&item.net_id)
                || !item.layer.overlaps(layer)
            {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                } => dist_segment_to_rect(x1, y1, x2, y2, min_x, min_y, max_x, max_y) - half,
                DrcShape::Segment {
                    x1: sx1,
                    y1: sy1,
                    x2: sx2,
                    y2: sy2,
                    half_w,
                } => dist_segment_to_segment(x1, y1, x2, y2, sx1, sy1, sx2, sy2) - half_w - half,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => dist2_point_to_segment(vx, vy, x1, y1, x2, y2).sqrt() - radius - half,
            };
            if dist < clearance - 1e-6 {
                return false;
            }
        }
        true
    }

    /// Exact clearance check for a capsule segment from (x1, y1) to (x2, y2) with `width`.
    pub fn is_segment_clear(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
    ) -> bool {
        self.is_segment_clear_except(x1, y1, x2, y2, width, clearance, layer, net_id, &[])
    }

    /// Return ids of mutable (already-routed) nets blocking a segment, if any.
    pub fn blocking_mutable_nets_for_segment(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
    ) -> Vec<i32> {
        let half = width * 0.5;
        let pad = half + clearance;
        let query = AABB::from_corners(
            [x1.min(x2) - pad, y1.min(y2) - pad],
            [x1.max(x2) + pad, y1.max(y2) + pad],
        );
        let mut blockers = Vec::new();
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if !item.is_mutable || item.net_id == net_id || !item.layer.overlaps(layer) {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect { .. } => continue,
                DrcShape::Segment {
                    x1: sx1,
                    y1: sy1,
                    x2: sx2,
                    y2: sy2,
                    half_w,
                } => dist_segment_to_segment(x1, y1, x2, y2, sx1, sy1, sx2, sy2) - half_w - half,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => dist2_point_to_segment(vx, vy, x1, y1, x2, y2).sqrt() - radius - half,
            };
            if dist < clearance - 1e-6 && !blockers.contains(&item.net_id) {
                blockers.push(item.net_id);
            }
        }
        blockers
    }

    /// Return ids of mutable (already-routed) nets present inside the given bounding box,
    /// ordered by frequency (most segments/vias inside the box first).
    pub fn blocking_mutable_nets_in_box(
        &self,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
        layer: LayerMask,
        net_id: i32,
    ) -> Vec<i32> {
        let query = AABB::from_corners([min_x, min_y], [max_x, max_y]);
        let mut counts: Vec<(i32, usize)> = Vec::new();
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if !item.is_mutable || item.net_id == net_id || !item.layer.overlaps(layer) {
                continue;
            }
            if let Some(entry) = counts.iter_mut().find(|(id, _)| *id == item.net_id) {
                entry.1 += 1;
            } else {
                counts.push((item.net_id, 1));
            }
        }
        counts.sort_by(|a, b| b.1.cmp(&a.1));
        counts.into_iter().map(|(id, _)| id).collect()
    }

    /// Soft cost penalty when routing near other nets' pads, encouraging traces
    /// to swing wide around pins when the PCB has open space.
    pub fn pad_repulsion_cost(
        &self,
        x: f64,
        y: f64,
        half_width: f64,
        repulsion_margin: f64,
        layer: LayerMask,
        net_id: i32,
    ) -> i32 {
        if repulsion_margin <= 0.0 {
            return 0;
        }
        let radius = half_width + repulsion_margin;
        let query = AABB::from_corners([x - radius, y - radius], [x + radius, y + radius]);
        let mut max_penalty = 0i32;
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if item.net_id == net_id || !item.layer.overlaps(layer) {
                continue;
            }
            if let DrcShape::PadRect {
                min_x,
                min_y,
                max_x,
                max_y,
            } = item.shape
            {
                let dist = dist_point_to_rect(x, y, min_x, min_y, max_x, max_y) - half_width;
                if dist < repulsion_margin {
                    let ratio = (1.0 - (dist.max(0.0) / repulsion_margin)).clamp(0.0, 1.0);
                    let penalty = (ratio * 180.0) as i32;
                    if penalty > max_penalty {
                        max_penalty = penalty;
                    }
                }
            }
        }
        max_penalty
    }

    /// Single-query evaluation of a candidate segment step:
    /// checks hard (immutable) blocks, soft (mutable) net conflicts, pad repulsion,
    /// pin-to-pin squeeze, and parallel hugging.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_step(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        clearance: f64,
        pad_repulsion_mm: f64,
        check_hug: bool,
        layer: LayerMask,
        net_id: i32,
        extra_ignore_nets: &[i32],
    ) -> StepEval {
        if !self.outline.is_segment_inside(x1, y1, x2, y2, self.edge_margin_mm) {
            return StepEval {
                hard_blocked: true,
                soft_conflicts: 0,
                pad_repulsion: 0,
                pin_squeeze: 0,
                parallel_hug: false,
            };
        }
        let eff_repulsion = pad_repulsion_mm.min(1.6);
        let squeeze_margin = eff_repulsion.min(1.05);
        let half = width * 0.5;
        let hug_margin = if check_hug { 0.45 } else { 0.0 };
        let pad = (half + clearance + hug_margin).max(half + eff_repulsion);
        let query = AABB::from_corners(
            [x1.min(x2) - pad, y1.min(y2) - pad],
            [x1.max(x2) + pad, y1.max(y2) + pad],
        );

        let sdx = x2 - x1;
        let sdy = y2 - y1;
        let slen = (sdx * sdx + sdy * sdy).sqrt();
        let (sux, suy) = if slen > 1e-4 {
            (sdx / slen, sdy / slen)
        } else {
            (0.0, 0.0)
        };

        let mut conflict_nets = [0i32; 8];
        let mut soft_conflicts = 0u8;
        let mut max_repulsion = 0i32;
        let mut sum_repulsion = 0i32;
        let mut close_pads: [(f64, f64, f64, f64); 16] = [(0.0, 0.0, 0.0, 0.0); 16];
        let mut close_pad_count = 0usize;
        let mut parallel_hug = false;

        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if item.net_id == net_id
                || extra_ignore_nets.contains(&item.net_id)
                || !item.layer.overlaps(layer)
            {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                } => dist_segment_to_rect(x1, y1, x2, y2, min_x, min_y, max_x, max_y) - half,
                DrcShape::Segment {
                    x1: sx1,
                    y1: sy1,
                    x2: sx2,
                    y2: sy2,
                    half_w,
                } => dist_segment_to_segment(x1, y1, x2, y2, sx1, sy1, sx2, sy2) - half_w - half,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => dist2_point_to_segment(vx, vy, x1, y1, x2, y2).sqrt() - radius - half,
            };

            if dist < clearance - 1e-6 {
                if !item.is_mutable {
                    return StepEval {
                        hard_blocked: true,
                        soft_conflicts,
                        pad_repulsion: max_repulsion,
                        pin_squeeze: 0,
                        parallel_hug,
                    };
                }
                let mut seen = false;
                let count = (soft_conflicts as usize).min(8);
                for &cid in &conflict_nets[..count] {
                    if cid == item.net_id {
                        seen = true;
                        break;
                    }
                }
                if !seen {
                    if (soft_conflicts as usize) < 8 {
                        conflict_nets[soft_conflicts as usize] = item.net_id;
                    }
                    soft_conflicts = soft_conflicts.saturating_add(1);
                }
            } else {
                if let DrcShape::PadRect {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                } = item.shape
                {
                    if eff_repulsion > 0.0 && dist < eff_repulsion {
                        let ratio = (1.0 - (dist.max(0.0) / eff_repulsion)).clamp(0.0, 1.0);
                        let shaped = ratio * (0.35 + 0.65 * ratio);
                        let penalty = (shaped * 1000.0).round() as i32;
                        if penalty > max_repulsion {
                            max_repulsion = penalty;
                        }
                        sum_repulsion = sum_repulsion.saturating_add(penalty);
                    }
                    if eff_repulsion > 0.0 && dist < squeeze_margin && close_pad_count < 16 {
                        close_pads[close_pad_count] = (min_x, min_y, max_x, max_y);
                        close_pad_count += 1;
                    }
                }
                if check_hug && !parallel_hug && slen > 1e-4 && dist <= clearance + 0.45 {
                    if let DrcShape::Segment {
                        x1: sx1,
                        y1: sy1,
                        x2: sx2,
                        y2: sy2,
                        ..
                    } = item.shape
                    {
                        let odx = sx2 - sx1;
                        let ody = sy2 - sy1;
                        let olen = (odx * odx + ody * ody).sqrt();
                        if olen > 1e-4 {
                            let dot = (sux * (odx / olen) + suy * (ody / olen)).abs();
                            if dot > 0.95 {
                                parallel_hug = true;
                            }
                        }
                    }
                }
            }
        }

        let combined_repulsion = if sum_repulsion > max_repulsion {
            max_repulsion
                .saturating_add((sum_repulsion - max_repulsion) / 4)
                .min(1400)
        } else {
            max_repulsion.min(1400)
        };

        let mut max_squeeze = 0i32;
        if close_pad_count >= 2 {
            for i in 0..close_pad_count {
                let a = close_pads[i];
                let cix = (a.0 + a.2) * 0.5;
                let ciy = (a.1 + a.3) * 0.5;
                let aw = a.2 - a.0;
                let ah = a.3 - a.1;
                for j in (i + 1)..close_pad_count {
                    let b = close_pads[j];
                    let gap_x = (a.0 - b.2).max(b.0 - a.2).max(0.0);
                    let gap_y = (a.1 - b.3).max(b.1 - a.3).max(0.0);
                    let pad_gap = (gap_x * gap_x + gap_y * gap_y).sqrt();
                    if pad_gap > 2.2 {
                        continue;
                    }
                    let cjx = (b.0 + b.2) * 0.5;
                    let cjy = (b.1 + b.3) * 0.5;
                    let cdx = cjx - cix;
                    let cdy = cjy - ciy;
                    let clen = (cdx * cdx + cdy * cdy).sqrt();
                    if clen < 1e-4 {
                        continue;
                    }
                    let ux = cdx / clen;
                    let uy = cdy / clen;
                    let bw = b.2 - b.0;
                    let bh = b.3 - b.1;
                    let half_perp = 0.25
                        * ((aw * uy.abs() + ah * ux.abs()) + (bw * uy.abs() + bh * ux.abs()));
                    let corridor_half = (half_perp + 0.15).max(0.45);
                    let d_between = dist_segment_to_segment(x1, y1, x2, y2, cix, ciy, cjx, cjy);
                    if d_between <= corridor_half {
                        let tightness = (1.0 - ((pad_gap - 0.6).max(0.0) / 1.8)).clamp(0.35, 1.0);
                        let sq = (tightness * 1000.0).round() as i32;
                        if sq > max_squeeze {
                            max_squeeze = sq;
                        }
                    }
                }
            }
        }

        StepEval {
            hard_blocked: false,
            soft_conflicts,
            pad_repulsion: combined_repulsion,
            pin_squeeze: max_squeeze,
            parallel_hug,
        }
    }

    /// Evaluate pad proximity (`(max_pin_squeeze, max_pad_repulsion)`) along a segment,
    /// trimming `trim_start_mm` and `trim_end_mm` from endpoints so own-pad exits/entries
    /// are not penalized, and chunking long segments to <= 2.0 mm.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_segment_pad_proximity(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        clearance: f64,
        pad_repulsion_mm: f64,
        layer: LayerMask,
        net_id: i32,
        extra_ignore_nets: &[i32],
        trim_start_mm: f64,
        trim_end_mm: f64,
    ) -> (i32, i32) {
        if pad_repulsion_mm <= 0.0 {
            return (0, 0);
        }
        let dx = x2 - x1;
        let dy = y2 - y1;
        let len = (dx * dx + dy * dy).sqrt();
        if len <= trim_start_mm + trim_end_mm + 1e-4 {
            return (0, 0);
        }
        let t0 = (trim_start_mm / len).clamp(0.0, 1.0);
        let t1 = (1.0 - trim_end_mm / len).clamp(0.0, 1.0);
        if t1 <= t0 + 1e-6 {
            return (0, 0);
        }
        let sx = x1 + dx * t0;
        let sy = y1 + dy * t0;
        let ex = x1 + dx * t1;
        let ey = y1 + dy * t1;
        let sub_len = ((ex - sx).powi(2) + (ey - sy).powi(2)).sqrt();
        let chunks = (sub_len / 2.0).ceil().max(1.0) as usize;
        let mut max_sq = 0i32;
        let mut max_rep = 0i32;
        for c in 0..chunks {
            let f0 = c as f64 / chunks as f64;
            let f1 = (c + 1) as f64 / chunks as f64;
            let cx1 = sx + (ex - sx) * f0;
            let cy1 = sy + (ey - sy) * f0;
            let cx2 = sx + (ex - sx) * f1;
            let cy2 = sy + (ey - sy) * f1;
            let ev = self.evaluate_step(
                cx1,
                cy1,
                cx2,
                cy2,
                width,
                clearance,
                pad_repulsion_mm,
                false,
                layer,
                net_id,
                extra_ignore_nets,
            );
            if ev.pin_squeeze > max_sq {
                max_sq = ev.pin_squeeze;
            }
            if ev.pad_repulsion > max_rep {
                max_rep = ev.pad_repulsion;
            }
        }
        (max_sq, max_rep)
    }

    /// Check point/via congestion: returns `(hard_blocked, soft_conflicts)`.
    pub fn check_point_congestion(
        &self,
        x: f64,
        y: f64,
        half_width: f64,
        clearance: f64,
        layer: LayerMask,
        net_id: i32,
        extra_ignore_nets: &[i32],
    ) -> (bool, u8) {
        if !self.outline.is_point_inside(x, y, self.edge_margin_mm) {
            return (true, 0);
        }
        let pad = half_width + clearance;
        let query = AABB::from_corners([x - pad, y - pad], [x + pad, y + pad]);
        let mut conflict_nets = [0i32; 8];
        let mut soft_conflicts = 0u8;

        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if item.net_id == net_id
                || extra_ignore_nets.contains(&item.net_id)
                || !item.layer.overlaps(layer)
            {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                } => dist_point_to_rect(x, y, min_x, min_y, max_x, max_y) - half_width,
                DrcShape::Segment {
                    x1,
                    y1,
                    x2,
                    y2,
                    half_w,
                } => dist2_point_to_segment(x, y, x1, y1, x2, y2).sqrt() - half_w - half_width,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => ((x - vx).powi(2) + (y - vy).powi(2)).sqrt() - radius - half_width,
            };
            if dist < clearance - 1e-6 {
                if !item.is_mutable {
                    return (true, soft_conflicts);
                }
                let mut seen = false;
                let count = (soft_conflicts as usize).min(8);
                for &cid in &conflict_nets[..count] {
                    if cid == item.net_id {
                        seen = true;
                        break;
                    }
                }
                if !seen {
                    if (soft_conflicts as usize) < 8 {
                        conflict_nets[soft_conflicts as usize] = item.net_id;
                    }
                    soft_conflicts = soft_conflicts.saturating_add(1);
                }
            }
        }
        (false, soft_conflicts)
    }

    /// Return ids of mutable (already-routed) nets conflicting with a via at `(x, y)`.
    pub fn conflicting_mutable_nets_for_via(
        &self,
        x: f64,
        y: f64,
        size: f64,
        clearance: f64,
        net_id: i32,
    ) -> Vec<i32> {
        let half = size * 0.5;
        let pad = half + clearance;
        let query = AABB::from_corners([x - pad, y - pad], [x + pad, y + pad]);
        let mut blockers = Vec::new();
        for item in self.tree.locate_in_envelope_intersecting(&query) {
            if !item.is_mutable || item.net_id == net_id {
                continue;
            }
            let dist = match item.shape {
                DrcShape::PadRect { .. } => continue,
                DrcShape::Segment {
                    x1,
                    y1,
                    x2,
                    y2,
                    half_w,
                } => dist2_point_to_segment(x, y, x1, y1, x2, y2).sqrt() - half_w - half,
                DrcShape::Via {
                    x: vx,
                    y: vy,
                    radius,
                } => ((x - vx).powi(2) + (y - vy).powi(2)).sqrt() - radius - half,
            };
            if dist < clearance - 1e-6 && !blockers.contains(&item.net_id) {
                blockers.push(item.net_id);
            }
        }
        blockers
    }
}
