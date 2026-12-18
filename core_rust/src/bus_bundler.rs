use crate::drc_rtree::{dist2_point_to_segment, dist_segment_to_segment, DrcIndex, LayerMask};
use crate::grid_astar::{route_point_to_point_constrained, GridSpec};
use crate::types::{NetRouteTask, Point2D, RoutedSegment, RoutedVia};

struct BundleLane<'a> {
    task: &'a NetRouteTask,
    start_p: &'a Point2D,
    goal_p: &'a Point2D,
}

fn fanout_clear_of_bundle(
    segs: &[RoutedSegment],
    existing: &[RoutedSegment],
    clearance: f64,
) -> bool {
    for a in segs {
        let a_mask = LayerMask::from_layer_str(&a.layer);
        for b in existing {
            if a.net_id == b.net_id {
                continue;
            }
            let b_mask = LayerMask::from_layer_str(&b.layer);
            if !a_mask.overlaps(b_mask) {
                continue;
            }
            let d = dist_segment_to_segment(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2)
                - (a.width + b.width) * 0.5;
            if d < clearance - 1e-6 {
                return false;
            }
        }
    }
    true
}

fn try_fanout_segments(
    drc: &DrcIndex,
    existing_bundle_segs: &[RoutedSegment],
    p_from: (f64, f64),
    p_to: (f64, f64),
    width: f64,
    clearance: f64,
    layer: &str,
    net_id: i32,
    prefer_straight_first: bool,
) -> Option<Vec<RoutedSegment>> {
    let lmask = LayerMask::from_layer_str(layer);
    let dx = p_to.0 - p_from.0;
    let dy = p_to.1 - p_from.1;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist < 1e-4 {
        return Some(Vec::new());
    }

    let adx = dx.abs();
    let ady = dy.abs();
    let sx = if dx >= 0.0 { 1.0 } else { -1.0 };
    let sy = if dy >= 0.0 { 1.0 } else { -1.0 };
    let diag = adx.min(ady);
    let diag_first = (p_from.0 + sx * diag, p_from.1 + sy * diag);
    let straight_first = if adx >= ady {
        (p_from.0 + sx * (adx - diag), p_from.1)
    } else {
        (p_from.0, p_from.1 + sy * (ady - diag))
    };
    let elbows = if prefer_straight_first {
        [straight_first, diag_first]
    } else {
        [diag_first, straight_first]
    };

    for (ex, ey) in elbows {
        if ((ex - p_from.0).powi(2) + (ey - p_from.1).powi(2)).sqrt() < 1e-4
            || ((p_to.0 - ex).powi(2) + (p_to.1 - ey).powi(2)).sqrt() < 1e-4
        {
            continue;
        }
        if drc.is_segment_clear(p_from.0, p_from.1, ex, ey, width, clearance, lmask, net_id)
            && drc.is_segment_clear(ex, ey, p_to.0, p_to.1, width, clearance, lmask, net_id)
        {
            let cand = vec![
                RoutedSegment {
                    x1: p_from.0,
                    y1: p_from.1,
                    x2: ex,
                    y2: ey,
                    width,
                    layer: layer.to_string(),
                    net_id,
                },
                RoutedSegment {
                    x1: ex,
                    y1: ey,
                    x2: p_to.0,
                    y2: p_to.1,
                    width,
                    layer: layer.to_string(),
                    net_id,
                },
            ];
            if fanout_clear_of_bundle(&cand, existing_bundle_segs, clearance) {
                return Some(cand);
            }
        }
    }

    if drc.is_segment_clear(
        p_from.0,
        p_from.1,
        p_to.0,
        p_to.1,
        width,
        clearance,
        lmask,
        net_id,
    ) {
        let cand = vec![RoutedSegment {
            x1: p_from.0,
            y1: p_from.1,
            x2: p_to.0,
            y2: p_to.1,
            width,
            layer: layer.to_string(),
            net_id,
        }];
        if fanout_clear_of_bundle(&cand, existing_bundle_segs, clearance) {
            return Some(cand);
        }
    }

    None
}

/// Route a bus group using Virtual Thick Track bundling (River Routing):
/// W_bundle = N * W_track + (N - 1) * S_clearance
/// Canonicalizes pad ends, checks planarity, applies synchronized 45-degree corner chamfering,
/// computes continuous mitered offsets, and verifies all segments & vias against DRC.
pub fn route_bus_bundle(
    grid: &GridSpec,
    drc: &mut DrcIndex,
    tasks: &[&NetRouteTask],
    allowed_layers: LayerMask,
    allow_via: bool,
    pad_repulsion_mm: f64,
) -> Option<(Vec<RoutedSegment>, Vec<RoutedVia>)> {
    let two_pad_tasks: Vec<&NetRouteTask> = tasks
        .iter()
        .copied()
        .filter(|t| t.pads.len() == 2)
        .collect();
    if two_pad_tasks.len() < 2 {
        return None;
    }

    let n = two_pad_tasks.len();
    let w_track = two_pad_tasks
        .iter()
        .map(|t| t.track_width_mm)
        .fold(0.0_f64, f64::max);
    let clearance = two_pad_tasks
        .iter()
        .map(|t| t.clearance_mm)
        .fold(0.0_f64, f64::max);
    let pitch = w_track + clearance + 0.01;
    let w_bundle = (n as f64) * w_track + ((n - 1) as f64) * (clearance + 0.01);

    // Canonicalize start/goal pad orientation relative to tasks[0]
    let anchor_a = &two_pad_tasks[0].pads[0];
    let anchor_b = &two_pad_tasks[0].pads[1];
    let mut lanes: Vec<BundleLane<'_>> = Vec::with_capacity(n);
    for &t in &two_pad_tasks {
        let p0 = &t.pads[0];
        let p1 = &t.pads[1];
        let d_normal = (p0.x - anchor_a.x).powi(2)
            + (p0.y - anchor_a.y).powi(2)
            + (p1.x - anchor_b.x).powi(2)
            + (p1.y - anchor_b.y).powi(2);
        let d_swapped = (p1.x - anchor_a.x).powi(2)
            + (p1.y - anchor_a.y).powi(2)
            + (p0.x - anchor_b.x).powi(2)
            + (p0.y - anchor_b.y).powi(2);
        if d_swapped < d_normal {
            lanes.push(BundleLane {
                task: t,
                start_p: p1,
                goal_p: p0,
            });
        } else {
            lanes.push(BundleLane {
                task: t,
                start_p: p0,
                goal_p: p1,
            });
        }
    }

    let start_cx = lanes.iter().map(|l| l.start_p.x).sum::<f64>() / n as f64;
    let start_cy = lanes.iter().map(|l| l.start_p.y).sum::<f64>() / n as f64;
    let goal_cx = lanes.iter().map(|l| l.goal_p.x).sum::<f64>() / n as f64;
    let goal_cy = lanes.iter().map(|l| l.goal_p.y).sum::<f64>() / n as f64;

    let bdx = goal_cx - start_cx;
    let bdy = goal_cy - start_cy;
    let blen = (bdx * bdx + bdy * bdy).sqrt().max(1e-6);
    let bnx = -bdy / blen;
    let bny = bdx / blen;

    lanes.sort_by(|a, b| {
        let ka = a.start_p.x * bnx + a.start_p.y * bny;
        let kb = b.start_p.x * bnx + b.start_p.y * bny;
        ka.partial_cmp(&kb).unwrap_or(std::cmp::Ordering::Equal)
    });

    // Planarity check: goal projections along bundle normal must be monotonically non-decreasing
    let mut prev_goal_proj = f64::NEG_INFINITY;
    for lane in &lanes {
        let gp = lane.goal_p.x * bnx + lane.goal_p.y * bny;
        if gp + 0.15 < prev_goal_proj {
            return None;
        }
        prev_goal_proj = prev_goal_proj.max(gp);
    }

    let guide = lanes
        .iter()
        .find(|l| l.task.guide_path.len() >= 2)
        .map(|l| l.task.guide_path.as_slice())
        .unwrap_or(&[]);

    let bundle_net_ids: Vec<i32> = lanes.iter().map(|l| l.task.net_id).collect();

    // Route virtual thick track using net_id = -9999, ignoring the bundle's own pads at terminals
    let (center_segs, center_vias) = route_point_to_point_constrained(
        grid,
        drc,
        (start_cx, start_cy),
        (goal_cx, goal_cy),
        w_bundle,
        None,
        clearance,
        two_pad_tasks[0].via_size_mm,
        two_pad_tasks[0].via_drill_mm,
        -9999,
        &bundle_net_ids,
        guide,
        allow_via,
        two_pad_tasks[0].via_cost,
        allowed_layers,
        pad_repulsion_mm,
    )?;

    if center_segs.is_empty() {
        return None;
    }

    let start_spread = lanes
        .iter()
        .map(|l| ((l.start_p.x - start_cx).powi(2) + (l.start_p.y - start_cy).powi(2)).sqrt())
        .fold(0.0_f64, f64::max);
    let goal_spread = lanes
        .iter()
        .map(|l| ((l.goal_p.x - goal_cx).powi(2) + (l.goal_p.y - goal_cy).powi(2)).sqrt())
        .fold(0.0_f64, f64::max);

    // Build full centerline polyline and trim by cumulative arc-length from both ends
    let mut poly_pts: Vec<(f64, f64)> = Vec::with_capacity(center_segs.len() + 1);
    let mut poly_layers: Vec<String> = Vec::with_capacity(center_segs.len());
    for (i, seg) in center_segs.iter().enumerate() {
        if i == 0 {
            poly_pts.push((seg.x1, seg.y1));
        }
        poly_pts.push((seg.x2, seg.y2));
        poly_layers.push(seg.layer.clone());
    }

    let mut seg_lens: Vec<f64> = Vec::with_capacity(poly_layers.len());
    let mut total_len = 0.0_f64;
    for w in poly_pts.windows(2) {
        let l = ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt();
        seg_lens.push(l);
        total_len += l;
    }

    let start_trim = if total_len > 2.0 {
        (start_spread + 1.0).clamp(1.2, 4.5).min(total_len * 0.32)
    } else {
        0.0
    };
    let goal_trim = if total_len > 2.0 {
        (goal_spread + 1.0).clamp(1.2, 4.5).min(total_len * 0.32)
    } else {
        0.0
    };

    // Trim front by start_trim
    let mut trimmed_pts: Vec<(f64, f64)> = Vec::new();
    let mut trimmed_layers: Vec<String> = Vec::new();
    let mut acc = 0.0_f64;
    let mut started = start_trim <= 1e-6;
    if started {
        trimmed_pts.push(poly_pts[0]);
    }
    for (i, &l) in seg_lens.iter().enumerate() {
        let p0 = poly_pts[i];
        let p1 = poly_pts[i + 1];
        if !started {
            if acc + l >= start_trim - 1e-6 && l > 1e-6 {
                let remain = (start_trim - acc).clamp(0.0, l);
                let t = remain / l;
                trimmed_pts.push((p0.0 + (p1.0 - p0.0) * t, p0.1 + (p1.1 - p0.1) * t));
                if l - remain > 1e-4 {
                    trimmed_pts.push(p1);
                    trimmed_layers.push(poly_layers[i].clone());
                }
                started = true;
            }
            acc += l;
        } else if l > 1e-4 {
            trimmed_pts.push(p1);
            trimmed_layers.push(poly_layers[i].clone());
        }
    }

    // Trim back by goal_trim
    let mut raw_pts: Vec<(f64, f64)> = trimmed_pts;
    let mut raw_layers: Vec<String> = trimmed_layers;
    if goal_trim > 1e-6 && raw_pts.len() >= 2 {
        let mut rem_trim = goal_trim;
        while raw_pts.len() >= 2 && rem_trim > 1e-6 {
            let last_idx = raw_pts.len() - 1;
            let p_prev = raw_pts[last_idx - 1];
            let p_last = raw_pts[last_idx];
            let l = ((p_last.0 - p_prev.0).powi(2) + (p_last.1 - p_prev.1).powi(2)).sqrt();
            if l <= rem_trim + 1e-6 {
                raw_pts.pop();
                raw_layers.pop();
                rem_trim -= l;
            } else {
                let keep = (l - rem_trim) / l;
                raw_pts[last_idx] = (
                    p_prev.0 + (p_last.0 - p_prev.0) * keep,
                    p_prev.1 + (p_last.1 - p_prev.1) * keep,
                );
                break;
            }
        }
    }

    if raw_pts.len() < 2 {
        return None;
    }

    // Synchronized 45-degree chamfering on ~90-degree corners before computing lane offsets
    let mut pts: Vec<(f64, f64)> = Vec::with_capacity(raw_pts.len() * 2);
    let mut seg_layers: Vec<String> = Vec::with_capacity(raw_layers.len() * 2);
    pts.push(raw_pts[0]);

    for i in 1..raw_pts.len() - 1 {
        let p_prev = raw_pts[i - 1];
        let p_curr = raw_pts[i];
        let p_next = raw_pts[i + 1];
        let l1 = &raw_layers[i - 1];
        let l2 = &raw_layers[i];

        let dx1 = p_curr.0 - p_prev.0;
        let dy1 = p_curr.1 - p_prev.1;
        let len1 = (dx1 * dx1 + dy1 * dy1).sqrt();

        let dx2 = p_next.0 - p_curr.0;
        let dy2 = p_next.1 - p_curr.1;
        let len2 = (dx2 * dx2 + dy2 * dy2).sqrt();

        if l1 == l2 && len1 > 0.5 && len2 > 0.5 {
            let u1 = (dx1 / len1, dy1 / len1);
            let u2 = (dx2 / len2, dy2 / len2);
            let dot = u1.0 * u2.0 + u1.1 * u2.1;
            if dot.abs() < 0.15 {
                let chamfer = (len1 * 0.35).min(len2 * 0.35).min(w_bundle * 0.65).max(0.0);
                if chamfer > 0.15 {
                    let c1 = (p_curr.0 - u1.0 * chamfer, p_curr.1 - u1.1 * chamfer);
                    let c2 = (p_curr.0 + u2.0 * chamfer, p_curr.1 + u2.1 * chamfer);
                    pts.push(c1);
                    seg_layers.push(l1.clone());
                    pts.push(c2);
                    seg_layers.push(l1.clone());
                    continue;
                }
            }
        }
        pts.push(p_curr);
        seg_layers.push(l1.clone());
    }
    pts.push(*raw_pts.last().unwrap());
    seg_layers.push(raw_layers.last().unwrap().clone());

    if pts.len() < 2 || seg_layers.len() != pts.len() - 1 {
        return None;
    }

    let mut normals: Vec<(f64, f64)> = Vec::with_capacity(pts.len() - 1);
    for w in pts.windows(2) {
        let dx = w[1].0 - w[0].0;
        let dy = w[1].1 - w[0].1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-6 {
            normals.push((bnx, bny));
        } else {
            normals.push((-dy / len, dx / len));
        }
    }

    let mut vertex_miters: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    vertex_miters.push(normals[0]);
    for i in 1..pts.len() - 1 {
        let (n1x, n1y) = normals[i - 1];
        let (n2x, n2y) = normals[i];
        let dot = (n1x * n2x + n1y * n2y).clamp(-0.9, 1.0);
        let denom = (1.0 + dot).max(0.4);
        let mx = ((n1x + n2x) / denom).clamp(-1.5, 1.5);
        let my = ((n1y + n2y) / denom).clamp(-1.5, 1.5);
        vertex_miters.push((mx, my));
    }
    vertex_miters.push(*normals.last().unwrap());

    let mut out_segs: Vec<RoutedSegment> = Vec::new();
    let mut out_vias: Vec<RoutedVia> = Vec::new();

    for (lane_idx, lane) in lanes.iter().enumerate() {
        let task = lane.task;
        let offset = (lane_idx as f64 - (n as f64 - 1.0) * 0.5) * pitch;

        let lane_vertices: Vec<(f64, f64)> = pts
            .iter()
            .zip(vertex_miters.iter())
            .map(|(&(px, py), &(mx, my))| (px + mx * offset, py + my * offset))
            .collect();

        for (i, w) in lane_vertices.windows(2).enumerate() {
            let (sx, sy) = w[0];
            let (ex, ey) = w[1];
            if ((ex - sx).powi(2) + (ey - sy).powi(2)).sqrt() < 1e-4 {
                continue;
            }
            let layer = &seg_layers[i];
            let lmask = LayerMask::from_layer_str(layer);
            if !drc.is_segment_clear(
                sx,
                sy,
                ex,
                ey,
                task.track_width_mm,
                task.clearance_mm,
                lmask,
                task.net_id,
            ) {
                return None;
            }
            out_segs.push(RoutedSegment {
                x1: sx,
                y1: sy,
                x2: ex,
                y2: ey,
                width: task.track_width_mm,
                layer: layer.clone(),
                net_id: task.net_id,
            });
        }

        // Fanout from start_p -> first lane vertex and goal_p -> last lane vertex
        if let (Some(&first_pt), Some(&last_pt)) = (lane_vertices.first(), lane_vertices.last()) {
            let s_w = task.neck_down_width_mm.unwrap_or(task.track_width_mm);
            let first_layer = &seg_layers[0];
            let last_layer = seg_layers.last().unwrap();
            let start_diag = normals[0].0.abs() > 0.3 && normals[0].1.abs() > 0.3;
            let last_norm = *normals.last().unwrap();
            let goal_diag = last_norm.0.abs() > 0.3 && last_norm.1.abs() > 0.3;

            let start_fanout = try_fanout_segments(
                drc,
                &out_segs,
                (lane.start_p.x, lane.start_p.y),
                first_pt,
                s_w,
                task.clearance_mm,
                first_layer,
                task.net_id,
                start_diag,
            )?;
            let goal_fanout = try_fanout_segments(
                drc,
                &out_segs,
                (lane.goal_p.x, lane.goal_p.y),
                last_pt,
                s_w,
                task.clearance_mm,
                last_layer,
                task.net_id,
                goal_diag,
            )?;
            out_segs.extend(start_fanout);
            out_segs.extend(goal_fanout);
        }

        // Staggered vias: keep via on lane centerline and stagger odd/even lanes longitudinally
        for via in &center_vias {
            let mut best_seg_dir = (bdx / blen, bdy / blen);
            let mut best_norm = (bnx, bny);
            let mut best_d2 = f64::MAX;
            for (i, w) in pts.windows(2).enumerate() {
                let d2 = dist2_point_to_segment(via.x, via.y, w[0].0, w[0].1, w[1].0, w[1].1);
                if d2 < best_d2 {
                    best_d2 = d2;
                    let sdx = w[1].0 - w[0].0;
                    let sdy = w[1].1 - w[0].1;
                    let slen = (sdx * sdx + sdy * sdy).sqrt().max(1e-6);
                    best_seg_dir = (sdx / slen, sdy / slen);
                    best_norm = normals[i];
                }
            }
            let stagger = if lane_idx % 2 == 1 {
                task.via_size_mm + clearance + 0.05
            } else {
                0.0
            };
            let vx = via.x + best_norm.0 * offset + best_seg_dir.0 * stagger;
            let vy = via.y + best_norm.1 * offset + best_seg_dir.1 * stagger;
            if !drc.is_point_clear(
                vx,
                vy,
                task.via_size_mm * 0.5,
                task.clearance_mm,
                LayerMask::Both,
                task.net_id,
            ) {
                return None;
            }
            out_vias.push(RoutedVia {
                x: vx,
                y: vy,
                size: task.via_size_mm,
                drill: task.via_drill_mm,
                layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
                net_id: task.net_id,
            });
        }
    }

    // Verify inter-lane clearance among all newly generated segments
    for (i, a) in out_segs.iter().enumerate() {
        let a_mask = LayerMask::from_layer_str(&a.layer);
        for b in out_segs.iter().skip(i + 1) {
            if a.net_id == b.net_id {
                continue;
            }
            let b_mask = LayerMask::from_layer_str(&b.layer);
            if !a_mask.overlaps(b_mask) {
                continue;
            }
            let d = dist_segment_to_segment(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2)
                - (a.width + b.width) * 0.5;
            if d < clearance - 1e-6 {
                return None;
            }
        }
    }

    // Verify via-to-via and via-to-segment inter-lane clearance
    for (i, va) in out_vias.iter().enumerate() {
        for vb in out_vias.iter().skip(i + 1) {
            if va.net_id == vb.net_id {
                continue;
            }
            let d = ((va.x - vb.x).powi(2) + (va.y - vb.y).powi(2)).sqrt()
                - (va.size + vb.size) * 0.5;
            if d < clearance - 1e-6 {
                return None;
            }
        }
        for s in &out_segs {
            if s.net_id == va.net_id {
                continue;
            }
            let d = dist2_point_to_segment(va.x, va.y, s.x1, s.y1, s.x2, s.y2).sqrt()
                - (va.size + s.width) * 0.5;
            if d < clearance - 1e-6 {
                return None;
            }
        }
    }

    // Commit to DRC index
    for s in &out_segs {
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
    for v in &out_vias {
        drc.insert_via(v.x, v.y, v.size, v.net_id);
    }

    Some((out_segs, out_vias))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drc_rtree::DrcItem;

    #[test]
    fn debug_4_lane_bundle() {
        let mut items = Vec::new();
        let mut tasks = Vec::new();
        for i in 0..4 {
            let y = 17.0 + i as f64 * 1.5;
            let nid = (i + 1) as i32;
            items.push(DrcItem::pad(13.75, y - 0.25, 14.25, y + 0.25, nid, LayerMask::Front));
            items.push(DrcItem::pad(43.75, y - 0.25, 44.25, y + 0.25, nid, LayerMask::Front));
            tasks.push(NetRouteTask {
                net_id: nid,
                net_name: format!("N{nid}"),
                category: "Physical Bus".to_string(),
                bus_group: Some("PBUS".to_string()),
                track_width_mm: 0.25,
                neck_down_width_mm: None,
                clearance_mm: 0.2,
                via_size_mm: 0.6,
                via_drill_mm: 0.3,
                pads: vec![
                    Point2D { x: 14.0, y, layers: vec!["F.Cu".to_string()], is_tht: false, escape_dx: 1.0, escape_dy: 0.0 },
                    Point2D { x: 44.0, y, layers: vec!["F.Cu".to_string()], is_tht: false, escape_dx: -1.0, escape_dy: 0.0 },
                ],
                guide_path: vec![],
                priority: 90,
                via_cost: 450,
                length_match_group: None,
                length_tolerance_mm: 0.25,
                is_ground: None,
            });
        }
        let mut drc = DrcIndex::new(items);
        let grid = GridSpec::from_bbox([0.0, 0.0, 60.0, 40.0], 0.25);
        let refs: Vec<&NetRouteTask> = tasks.iter().collect();
        let res = route_bus_bundle(&grid, &mut drc, &refs, LayerMask::Both, true, 1.2);
        assert!(res.is_some(), "route_bus_bundle returned None!");
    }

    #[test]
    fn debug_4_lane_bundle_offset() {
        let mut items = Vec::new();
        let mut tasks = Vec::new();
        for i in 0..4 {
            let y1 = 15.0 + i as f64 * 1.27;
            let y2 = 22.0 + i as f64 * 1.27;
            let nid = (i + 1) as i32;
            items.push(DrcItem::pad(11.75, y1 - 0.25, 12.25, y1 + 0.25, nid, LayerMask::Front));
            items.push(DrcItem::pad(45.75, y2 - 0.25, 46.25, y2 + 0.25, nid, LayerMask::Front));
            tasks.push(NetRouteTask {
                net_id: nid,
                net_name: format!("BUS_{i}"),
                category: "Data/Address Bus".to_string(),
                bus_group: Some("BUS:BUS".to_string()),
                track_width_mm: 0.25,
                neck_down_width_mm: None,
                clearance_mm: 0.2,
                via_size_mm: 0.6,
                via_drill_mm: 0.3,
                pads: vec![
                    Point2D { x: 12.0, y: y1, layers: vec!["F.Cu".to_string()], is_tht: false, escape_dx: 1.0, escape_dy: 0.0 },
                    Point2D { x: 46.0, y: y2, layers: vec!["F.Cu".to_string()], is_tht: false, escape_dx: -1.0, escape_dy: 0.0 },
                ],
                guide_path: vec![],
                priority: 95,
                via_cost: 1100,
                length_match_group: Some("BUS:BUS".to_string()),
                length_tolerance_mm: 0.25,
                is_ground: None,
            });
        }
        let mut drc = DrcIndex::new(items);
        let grid = GridSpec::from_bbox([0.0, 0.0, 60.0, 40.0], 0.25);
        let refs: Vec<&NetRouteTask> = tasks.iter().collect();
        let res = route_bus_bundle(&grid, &mut drc, &refs, LayerMask::Both, true, 1.2);
        assert!(res.is_some(), "offset route_bus_bundle returned None!");
    }
}
