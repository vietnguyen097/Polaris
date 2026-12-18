use std::collections::HashMap;

use crate::types::{
    ClusterInput, ClusterPlacement, PlacementRequest, PlacementResponse, Point2D,
};

#[derive(Clone)]
struct PlacedBox {
    id: String,
    x: f64,
    y: f64,
    angle: f64,
    base_w: f64,
    base_h: f64,
    is_locked: bool,
    flow_stage: i32,
}

impl PlacedBox {
    fn dims(&self) -> (f64, f64) {
        let a = ((self.angle % 360.0) + 360.0) % 360.0;
        if (a - 90.0).abs() < 45.0 || (a - 270.0).abs() < 45.0 {
            (self.base_h, self.base_w)
        } else {
            (self.base_w, self.base_h)
        }
    }

    fn dims_for_angle(&self, angle: f64) -> (f64, f64) {
        let a = ((angle % 360.0) + 360.0) % 360.0;
        if (a - 90.0).abs() < 45.0 || (a - 270.0).abs() < 45.0 {
            (self.base_h, self.base_w)
        } else {
            (self.base_w, self.base_h)
        }
    }
}

fn polygon_area(poly: &[Point2D]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let j = (i + 1) % poly.len();
        sum += poly[i].x * poly[j].y - poly[j].x * poly[i].y;
    }
    sum.abs() * 0.5
}

fn polygon_bbox(poly: &[Point2D]) -> (f64, f64, f64, f64) {
    let mut min_x = f64::MAX;
    let mut min_y = f64::MAX;
    let mut max_x = f64::MIN;
    let mut max_y = f64::MIN;
    for p in poly {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
        max_x = max_x.max(p.x);
        max_y = max_y.max(p.y);
    }
    (min_x, min_y, max_x, max_y)
}

fn point_in_polygon(px: f64, py: f64, poly: &[Point2D]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let xi = poly[i].x;
        let yi = poly[i].y;
        let xj = poly[j].x;
        let yj = poly[j].y;
        let intersect =
            ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn box_inside_outline(
    cx: f64,
    cy: f64,
    w: f64,
    h: f64,
    edge_clearance: f64,
    poly: &[Point2D],
) -> bool {
    let hw = w * 0.5 + edge_clearance;
    let hh = h * 0.5 + edge_clearance;
    let corners = [
        (cx - hw, cy - hh),
        (cx + hw, cy - hh),
        (cx + hw, cy + hh),
        (cx - hw, cy + hh),
    ];
    corners
        .iter()
        .all(|&(x, y)| point_in_polygon(x, y, poly))
}

fn boxes_overlap(
    ax: f64,
    ay: f64,
    aw: f64,
    ah: f64,
    bx: f64,
    by: f64,
    bw: f64,
    bh: f64,
    margin: f64,
) -> Option<(f64, f64)> {
    let req_x = (aw + bw) * 0.5 + margin;
    let req_y = (ah + bh) * 0.5 + margin;
    let dx = ax - bx;
    let dy = ay - by;
    let ox = req_x - dx.abs();
    let oy = req_y - dy.abs();
    if ox > 1e-4 && oy > 1e-4 {
        Some((ox, oy))
    } else {
        None
    }
}

fn lcg_next(state: &mut u64) -> f64 {
    *state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
    ((*state >> 33) as f64) / (u32::MAX as f64)
}

fn rotate_offset(dx: f64, dy: f64, angle_deg: f64) -> (f64, f64) {
    let rad = angle_deg.to_radians();
    let c = rad.cos();
    let s = rad.sin();
    (dx * c + dy * s, -dx * s + dy * c)
}

fn orient2d(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> f64 {
    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
}

fn proper_segments_cross(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    dx: f64,
    dy: f64,
) -> bool {
    if ax.max(bx) < cx.min(dx)
        || cx.max(dx) < ax.min(bx)
        || ay.max(by) < cy.min(dy)
        || cy.max(dy) < ay.min(by)
    {
        return false;
    }
    let o1 = orient2d(ax, ay, bx, by, cx, cy);
    let o2 = orient2d(ax, ay, bx, by, dx, dy);
    let o3 = orient2d(cx, cy, dx, dy, ax, ay);
    let o4 = orient2d(cx, cy, dx, dy, bx, by);
    (o1 > 1e-6 && o2 < -1e-6 || o1 < -1e-6 && o2 > 1e-6)
        && (o3 > 1e-6 && o4 < -1e-6 || o3 < -1e-6 && o4 > 1e-6)
}

fn count_ratsnest_crossings(boxes: &[PlacedBox], req: &PlacementRequest) -> usize {
    let by_id: HashMap<&str, &PlacedBox> = boxes.iter().map(|b| (b.id.as_str(), b)).collect();
    let mut segs: Vec<(i32, f64, f64, f64, f64)> = Vec::new();
    for net in &req.nets {
        if net.endpoints.len() < 2 {
            continue;
        }
        let mut pts: Vec<(f64, f64)> = Vec::with_capacity(net.endpoints.len());
        for ep in &net.endpoints {
            if let Some(b) = by_id.get(ep.cluster_id.as_str()) {
                let (rx, ry) = rotate_offset(ep.dx, ep.dy, b.angle);
                pts.push((b.x + rx, b.y + ry));
            }
        }
        for w in pts.windows(2) {
            segs.push((net.net_id, w[0].0, w[0].1, w[1].0, w[1].1));
        }
    }
    let mut crossings = 0usize;
    for i in 0..segs.len() {
        let (n1, ax, ay, bx, by) = segs[i];
        for &(n2, cx, cy, dx, dy) in segs.iter().skip(i + 1) {
            if n1 == n2 {
                continue;
            }
            if proper_segments_cross(ax, ay, bx, by, cx, cy, dx, dy) {
                crossings += 1;
            }
        }
    }
    crossings
}

fn compute_hpwl(boxes: &[PlacedBox], req: &PlacementRequest) -> f64 {
    let by_id: HashMap<&str, &PlacedBox> = boxes.iter().map(|b| (b.id.as_str(), b)).collect();
    let mut total = 0.0;
    for net in &req.nets {
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;
        let mut count = 0;
        for ep in &net.endpoints {
            if let Some(b) = by_id.get(ep.cluster_id.as_str()) {
                let (rx, ry) = rotate_offset(ep.dx, ep.dy, b.angle);
                let px = b.x + rx;
                let py = b.y + ry;
                min_x = min_x.min(px);
                min_y = min_y.min(py);
                max_x = max_x.max(px);
                max_y = max_y.max(py);
                count += 1;
            }
        }
        if count >= 2 {
            total += ((max_x - min_x) + (max_y - min_y)) * net.weight;
        }
    }
    total
}

pub fn run_auto_placer(req: PlacementRequest) -> PlacementResponse {
    if req.board_outline.len() < 3 {
        return PlacementResponse {
            fits: false,
            error_message: Some(
                "Không tìm thấy viền mạch kín (Edge.Cuts) để tự động sắp xếp linh kiện."
                    .to_string(),
            ),
            unfit_clusters: vec![],
            placements: vec![],
            total_hpwl: 0.0,
        };
    }

    let board_area = polygon_area(&req.board_outline);
    let (min_x, min_y, max_x, max_y) = polygon_bbox(&req.board_outline);
    let cx_board = (min_x + max_x) * 0.5;
    let cy_board = (min_y + max_y) * 0.5;
    let usable_w = (max_x - min_x - 2.0 * req.edge_clearance_mm).max(1.0);
    let usable_h = (max_y - min_y - 2.0 * req.edge_clearance_mm).max(1.0);

    let total_cluster_area: f64 = req
        .clusters
        .iter()
        .map(|c| (c.bbox_w + req.courtyard_margin_mm) * (c.bbox_h + req.courtyard_margin_mm))
        .sum();

    if total_cluster_area > board_area * 0.98 {
        return PlacementResponse {
            fits: false,
            error_message: Some(format!(
                "Không vừa trong Edge.Cuts: tổng diện tích linh kiện ({:.1} mm²) vượt quá diện tích bo mạch ({:.1} mm²).",
                total_cluster_area, board_area
            )),
            unfit_clusters: req
                .clusters
                .iter()
                .filter(|c| !c.is_locked)
                .map(|c| c.cluster_id.clone())
                .collect(),
            placements: vec![],
            total_hpwl: 0.0,
        };
    }

    let mut rng = req.seed.max(1);
    let mut boxes: Vec<PlacedBox> = req
        .clusters
        .iter()
        .map(|c: &ClusterInput| {
            let (ix, iy) = if c.is_locked {
                (c.x, c.y)
            } else {
                // Flow-based initial seeding (0=PowerIn -> 4=LoadTerminal)
                let stage_t = (c.flow_stage as f64 / 4.0).clamp(0.0, 1.0);
                let jx = (lcg_next(&mut rng) - 0.5) * usable_w * 0.25;
                let jy = (lcg_next(&mut rng) - 0.5) * usable_h * 0.6;
                (
                    min_x + req.edge_clearance_mm + stage_t * usable_w * 0.8 + usable_w * 0.1 + jx,
                    cy_board + jy,
                )
            };
            PlacedBox {
                id: c.cluster_id.clone(),
                x: ix,
                y: iy,
                angle: c.angle,
                base_w: c.bbox_w,
                base_h: c.bbox_h,
                is_locked: c.is_locked,
                flow_stage: c.flow_stage,
            }
        })
        .collect();

    let id_to_idx: HashMap<String, usize> = boxes
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id.clone(), i))
        .collect();

    // Force-Directed + Overlap Resolution + Boundary Clamping
    for iter in 0..350 {
        let step = 0.25 * (1.0 - iter as f64 / 400.0);
        let mut fx = vec![0.0; boxes.len()];
        let mut fy = vec![0.0; boxes.len()];

        // 1. Attractive forces along nets
        for net in &req.nets {
            for a in 0..net.endpoints.len() {
                for b in (a + 1)..net.endpoints.len() {
                    let ia = id_to_idx[&net.endpoints[a].cluster_id];
                    let ib = id_to_idx[&net.endpoints[b].cluster_id];
                    let dx = boxes[ib].x - boxes[ia].x;
                    let dy = boxes[ib].y - boxes[ia].y;
                    let f = net.weight * 0.04;
                    fx[ia] += dx * f;
                    fy[ia] += dy * f;
                    fx[ib] -= dx * f;
                    fy[ib] -= dy * f;
                }
            }
        }

        // 2. Gentle flow-stage partitioning
        for (i, b) in boxes.iter().enumerate() {
            if b.is_locked {
                continue;
            }
            let target_x = min_x
                + req.edge_clearance_mm
                + (b.flow_stage as f64 / 4.0).clamp(0.0, 1.0) * usable_w * 0.8
                + usable_w * 0.1;
            fx[i] += (target_x - b.x) * 0.03;
        }

        // 3. Repulsive overlap resolution
        for i in 0..boxes.len() {
            let (wi, hi) = boxes[i].dims();
            for j in (i + 1)..boxes.len() {
                let (wj, hj) = boxes[j].dims();
                if let Some((ox, oy)) = boxes_overlap(
                    boxes[i].x,
                    boxes[i].y,
                    wi,
                    hi,
                    boxes[j].x,
                    boxes[j].y,
                    wj,
                    hj,
                    req.courtyard_margin_mm,
                ) {
                    if ox < oy {
                        let sign = if boxes[i].x >= boxes[j].x { 1.0 } else { -1.0 };
                        let push = ox * 0.65 * sign;
                        if !boxes[i].is_locked {
                            fx[i] += push;
                        }
                        if !boxes[j].is_locked {
                            fx[j] -= push;
                        }
                    } else {
                        let sign = if boxes[i].y >= boxes[j].y { 1.0 } else { -1.0 };
                        let push = oy * 0.65 * sign;
                        if !boxes[i].is_locked {
                            fy[i] += push;
                        }
                        if !boxes[j].is_locked {
                            fy[j] -= push;
                        }
                    }
                }
            }
        }

        for i in 0..boxes.len() {
            if boxes[i].is_locked {
                continue;
            }
            boxes[i].x += fx[i].clamp(-3.0, 3.0) * step.max(0.15);
            boxes[i].y += fy[i].clamp(-3.0, 3.0) * step.max(0.15);

            // Clamp inside Edge.Cuts
            let (w, h) = boxes[i].dims();
            if !box_inside_outline(
                boxes[i].x,
                boxes[i].y,
                w,
                h,
                req.edge_clearance_mm,
                &req.board_outline,
            ) {
                boxes[i].x += (cx_board - boxes[i].x) * 0.25;
                boxes[i].y += (cy_board - boxes[i].y) * 0.25;
            }
        }
    }

    // Auto-Rotation (0, 90, 180, 270) to minimize ratsnest crossings + HPWL while remaining valid
    for _sweep in 0..2 {
        let mut changed = false;
        for i in 0..boxes.len() {
            if boxes[i].is_locked {
                continue;
            }
            let orig_angle = boxes[i].angle;
            let mut best_angle = orig_angle;
            let mut best_score =
                count_ratsnest_crossings(&boxes, &req) as f64 * 18.0 + compute_hpwl(&boxes, &req);

            for &cand in &[0.0, 90.0, 180.0, 270.0] {
                let (cw, ch) = boxes[i].dims_for_angle(cand);
                if !box_inside_outline(
                    boxes[i].x,
                    boxes[i].y,
                    cw,
                    ch,
                    req.edge_clearance_mm,
                    &req.board_outline,
                ) {
                    continue;
                }
                let collides = (0..boxes.len()).any(|j| {
                    if i == j {
                        return false;
                    }
                    let (wj, hj) = boxes[j].dims();
                    boxes_overlap(
                        boxes[i].x,
                        boxes[i].y,
                        cw,
                        ch,
                        boxes[j].x,
                        boxes[j].y,
                        wj,
                        hj,
                        req.courtyard_margin_mm,
                    )
                    .is_some()
                });
                if collides {
                    continue;
                }
                boxes[i].angle = cand;
                let score = count_ratsnest_crossings(&boxes, &req) as f64 * 18.0
                    + compute_hpwl(&boxes, &req);
                if score + 1e-4 < best_score {
                    best_score = score;
                    best_angle = cand;
                }
            }
            if (best_angle - orig_angle).abs() > 1e-3 {
                changed = true;
            }
            boxes[i].angle = best_angle;
        }
        if !changed {
            break;
        }
    }

    // Legalization pass: if any unlocked box is still overlapping or out-of-bounds, search valid grid slot & angle
    for i in 0..boxes.len() {
        if boxes[i].is_locked {
            continue;
        }
        let (wi, hi) = boxes[i].dims();
        let valid_here = box_inside_outline(
            boxes[i].x,
            boxes[i].y,
            wi,
            hi,
            req.edge_clearance_mm,
            &req.board_outline,
        ) && !(0..boxes.len()).any(|j| {
            if i == j {
                return false;
            }
            let (wj, hj) = boxes[j].dims();
            boxes_overlap(
                boxes[i].x,
                boxes[i].y,
                wi,
                hi,
                boxes[j].x,
                boxes[j].y,
                wj,
                hj,
                req.courtyard_margin_mm,
            )
            .is_some()
        });

        if !valid_here {
            let mut best_pos: Option<(f64, f64, f64)> = None;
            let mut best_dist = f64::MAX;
            let step_g = 1.0;
            let orig_a = boxes[i].angle;
            let cand_angles = [orig_a, 0.0, 90.0, 180.0, 270.0];
            for &ca in &cand_angles {
                let (cwi, chi) = boxes[i].dims_for_angle(ca);
                let mut gx = min_x + req.edge_clearance_mm + cwi * 0.5;
                while gx <= max_x - req.edge_clearance_mm - cwi * 0.5 {
                    let mut gy = min_y + req.edge_clearance_mm + chi * 0.5;
                    while gy <= max_y - req.edge_clearance_mm - chi * 0.5 {
                        if box_inside_outline(
                            gx,
                            gy,
                            cwi,
                            chi,
                            req.edge_clearance_mm,
                            &req.board_outline,
                        ) {
                            let collides = (0..boxes.len()).any(|j| {
                                if i == j {
                                    return false;
                                }
                                let (wj, hj) = boxes[j].dims();
                                boxes_overlap(
                                    gx,
                                    gy,
                                    cwi,
                                    chi,
                                    boxes[j].x,
                                    boxes[j].y,
                                    wj,
                                    hj,
                                    req.courtyard_margin_mm,
                                )
                                .is_some()
                            });
                            if !collides {
                                let d = (gx - boxes[i].x).powi(2) + (gy - boxes[i].y).powi(2);
                                if d < best_dist {
                                    best_dist = d;
                                    best_pos = Some((gx, gy, ca));
                                }
                            }
                        }
                        gy += step_g;
                    }
                    gx += step_g;
                }
                if best_pos.is_some() {
                    break;
                }
            }
            if let Some((nx, ny, na)) = best_pos {
                boxes[i].x = nx;
                boxes[i].y = ny;
                boxes[i].angle = na;
            }
        }
    }

    // Strict Final Verification
    let mut unfit: Vec<String> = Vec::new();
    for i in 0..boxes.len() {
        if boxes[i].is_locked {
            continue;
        }
        let (wi, hi) = boxes[i].dims();
        let inside = box_inside_outline(
            boxes[i].x,
            boxes[i].y,
            wi,
            hi,
            req.edge_clearance_mm,
            &req.board_outline,
        );
        let overlaps = (0..boxes.len()).any(|j| {
            if i == j {
                return false;
            }
            let (wj, hj) = boxes[j].dims();
            boxes_overlap(
                boxes[i].x,
                boxes[i].y,
                wi,
                hi,
                boxes[j].x,
                boxes[j].y,
                wj,
                hj,
                req.courtyard_margin_mm,
            )
            .is_some()
        });
        if !inside || overlaps {
            unfit.push(boxes[i].id.clone());
        }
    }

    if !unfit.is_empty() {
        return PlacementResponse {
            fits: false,
            error_message: Some(format!(
                "Không thể sắp xếp vừa trong Edge.Cuts: {} cụm linh kiện ({}) bị chồng lấn hoặc vượt ra ngoài viền mạch.",
                unfit.len(),
                unfit.join(", ")
            )),
            unfit_clusters: unfit,
            placements: vec![],
            total_hpwl: 0.0,
        };
    }

    let total_hpwl = compute_hpwl(&boxes, &req);
    let placements = boxes
        .into_iter()
        .map(|b| ClusterPlacement {
            cluster_id: b.id,
            x: (b.x * 1000.0).round() / 1000.0,
            y: (b.y * 1000.0).round() / 1000.0,
            angle: b.angle,
        })
        .collect();

    PlacementResponse {
        fits: true,
        error_message: None,
        unfit_clusters: vec![],
        placements,
        total_hpwl,
    }
}
