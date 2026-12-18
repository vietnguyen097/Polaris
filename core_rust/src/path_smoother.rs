use std::collections::{HashMap, HashSet};

use crate::drc_rtree::{dist2_point_to_segment, DrcIndex, LayerMask};
use crate::types::{NetRouteTask, Point2D, RoutedSegment, RoutedVia};

#[inline]
fn qkey(x: f64, y: f64) -> (i64, i64) {
    ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64)
}

#[inline]
fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt()
}

#[inline]
fn is_octilinear(a: (f64, f64), b: (f64, f64)) -> bool {
    let dx = (b.0 - a.0).abs();
    let dy = (b.1 - a.1).abs();
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-4 {
        return true;
    }
    dx < 1e-3 || dy < 1e-3 || (dx - dy).abs() < 0.015 * len.max(1.0)
}

#[inline]
fn creates_acute_angle(
    prev_opt: Option<(f64, f64)>,
    a: (f64, f64),
    b: (f64, f64),
    next_opt: Option<(f64, f64)>,
) -> bool {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-5 {
        return false;
    }
    let ux = dx / len;
    let uy = dy / len;

    if let Some(prev) = prev_opt {
        let pdx = a.0 - prev.0;
        let pdy = a.1 - prev.1;
        let plen = (pdx * pdx + pdy * pdy).sqrt();
        if plen > 1e-5 {
            // Angle between incoming (-pux, -puy) and outgoing (ux, uy):
            // dot of (prev->a) and (a->b) < -0.05 means angle between segments < 87 deg!
            let dot = (pdx / plen) * ux + (pdy / plen) * uy;
            if dot < -0.05 {
                return true;
            }
        }
    }
    if let Some(next) = next_opt {
        let ndx = next.0 - b.0;
        let ndy = next.1 - b.1;
        let nlen = (ndx * ndx + ndy * ndy).sqrt();
        if nlen > 1e-5 {
            let dot = ux * (ndx / nlen) + uy * (ndy / nlen);
            if dot < -0.05 {
                return true;
            }
        }
    }
    false
}

fn octilinear_elbows(a: (f64, f64), b: (f64, f64)) -> [(f64, f64); 2] {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let adx = dx.abs();
    let ady = dy.abs();
    let sx = if dx >= 0.0 { 1.0 } else { -1.0 };
    let sy = if dy >= 0.0 { 1.0 } else { -1.0 };
    let diag = adx.min(ady);
    let diag_first = (a.0 + sx * diag, a.1 + sy * diag);
    let straight_first = if adx >= ady {
        (a.0 + sx * (adx - diag), a.1)
    } else {
        (a.0, a.1 + sy * (ady - diag))
    };
    [diag_first, straight_first]
}

#[allow(clippy::too_many_arguments)]
fn seg_pad_pen(
    drc: &DrcIndex,
    a: (f64, f64),
    b: (f64, f64),
    width: f64,
    clearance: f64,
    pad_repulsion_mm: f64,
    lmask: LayerMask,
    net_id: i32,
    pad_keys: &HashSet<(i64, i64)>,
) -> (i32, i32) {
    if pad_repulsion_mm <= 0.0 {
        return (0, 0);
    }
    let trim_a = if pad_keys.contains(&qkey(a.0, a.1)) {
        0.65
    } else {
        0.0
    };
    let trim_b = if pad_keys.contains(&qkey(b.0, b.1)) {
        0.65
    } else {
        0.0
    };
    drc.evaluate_segment_pad_proximity(
        a.0,
        a.1,
        b.0,
        b.1,
        width,
        clearance,
        pad_repulsion_mm,
        lmask,
        net_id,
        &[],
        trim_a,
        trim_b,
    )
}

#[allow(clippy::too_many_arguments)]
fn try_octilinear_2seg(
    drc: &DrcIndex,
    a: (f64, f64),
    b: (f64, f64),
    prev_opt: Option<(f64, f64)>,
    next_opt: Option<(f64, f64)>,
    width: f64,
    clearance: f64,
    lmask: LayerMask,
    net_id: i32,
    pad_repulsion_mm: f64,
    pad_keys: &HashSet<(i64, i64)>,
    max_allowed: Option<(i32, i32)>,
) -> Option<(f64, f64)> {
    let elbows = octilinear_elbows(a, b);
    let mut best: Option<((f64, f64), i32)> = None;
    for &m in &elbows {
        if dist(a, m) < 1e-4 || dist(m, b) < 1e-4 {
            continue;
        }
        if creates_acute_angle(prev_opt, a, m, Some(b))
            || creates_acute_angle(Some(a), m, b, next_opt)
        {
            continue;
        }
        if drc.is_segment_clear_except(a.0, a.1, m.0, m.1, width, clearance, lmask, net_id, &[])
            && drc.is_segment_clear_except(m.0, m.1, b.0, b.1, width, clearance, lmask, net_id, &[])
        {
            let (sq1, rep1) = seg_pad_pen(drc, a, m, width, clearance, pad_repulsion_mm, lmask, net_id, pad_keys);
            let (sq2, rep2) = seg_pad_pen(drc, m, b, width, clearance, pad_repulsion_mm, lmask, net_id, pad_keys);
            let sq = sq1.max(sq2);
            let rep = rep1.max(rep2);
            if let Some((lim_sq, lim_rep)) = max_allowed {
                if sq > lim_sq || rep > lim_rep {
                    continue;
                }
            }
            // Prefer elbow with lower squeeze/repulsion, then collinear with neighbor
            let mut score = -sq * 100 - rep;
            if let Some(prev) = prev_opt {
                let dx1 = m.0 - a.0;
                let dy1 = m.1 - a.1;
                let dx0 = a.0 - prev.0;
                let dy0 = a.1 - prev.1;
                let l1 = (dx1 * dx1 + dy1 * dy1).sqrt().max(1e-6);
                let l0 = (dx0 * dx0 + dy0 * dy0).sqrt().max(1e-6);
                if (dx1 / l1) * (dx0 / l0) + (dy1 / l1) * (dy0 / l0) > 0.99 {
                    score += 2;
                }
            }
            if best.map(|(_, s)| score > s).unwrap_or(true) {
                best = Some((m, score));
            }
        }
    }
    best.map(|(m, _)| m)
}

/// Split segments at any interior vertex (endpoint, pad, or via) on an overlapping layer.
fn split_at_t_junctions(
    segments: Vec<RoutedSegment>,
    vias: &[RoutedVia],
    pads: &[Point2D],
) -> Vec<RoutedSegment> {
    let mut split_pts: Vec<(f64, f64, LayerMask)> = Vec::new();
    for s in &segments {
        let lm = LayerMask::from_layer_str(&s.layer);
        split_pts.push((s.x1, s.y1, lm));
        split_pts.push((s.x2, s.y2, lm));
    }
    for v in vias {
        split_pts.push((v.x, v.y, LayerMask::Both));
    }
    for p in pads {
        let lm = if p.layers.is_empty() && !p.is_tht {
            LayerMask::Both
        } else {
            LayerMask::from_layers(&p.layers, p.is_tht)
        };
        split_pts.push((p.x, p.y, lm));
    }

    let mut out = Vec::with_capacity(segments.len());
    for s in segments {
        let smask = LayerMask::from_layer_str(&s.layer);
        let dx = s.x2 - s.x1;
        let dy = s.y2 - s.y1;
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-8 {
            continue;
        }
        let len = len2.sqrt();
        let mut ts: Vec<(f64, f64, f64)> = Vec::new();
        for &(px, py, pm) in &split_pts {
            if !smask.overlaps(pm) {
                continue;
            }
            if dist((px, py), (s.x1, s.y1)) < 0.02 || dist((px, py), (s.x2, s.y2)) < 0.02 {
                continue;
            }
            if dist2_point_to_segment(px, py, s.x1, s.y1, s.x2, s.y2) < 0.02_f64.powi(2) {
                let t = ((px - s.x1) * dx + (py - s.y1) * dy) / len2;
                if t * len > 0.02 && (1.0 - t) * len > 0.02 {
                    ts.push((t, px, py));
                }
            }
        }
        if ts.is_empty() {
            out.push(s);
        } else {
            ts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut cur = (s.x1, s.y1);
            for (_, px, py) in ts {
                if dist(cur, (px, py)) > 0.01 {
                    out.push(RoutedSegment {
                        x1: cur.0,
                        y1: cur.1,
                        x2: px,
                        y2: py,
                        width: s.width,
                        layer: s.layer.clone(),
                        net_id: s.net_id,
                    });
                    cur = (px, py);
                }
            }
            if dist(cur, (s.x2, s.y2)) > 0.01 {
                out.push(RoutedSegment {
                    x1: cur.0,
                    y1: cur.1,
                    x2: s.x2,
                    y2: s.y2,
                    width: s.width,
                    layer: s.layer,
                    net_id: s.net_id,
                });
            }
        }
    }
    out
}

#[derive(Clone)]
struct Chain {
    layer: String,
    pts: Vec<(f64, f64)>,
    widths: Vec<f64>,
}

impl Chain {
    fn lmask(&self) -> LayerMask {
        LayerMask::from_layer_str(&self.layer)
    }

    fn merge_collinear(&mut self) {
        if self.pts.len() < 3 {
            return;
        }
        let mut new_pts = vec![self.pts[0]];
        let mut new_w: Vec<f64> = Vec::new();
        for i in 0..self.widths.len() {
            let p_next = self.pts[i + 1];
            let w = self.widths[i];
            let p_curr = *new_pts.last().unwrap();
            if dist(p_curr, p_next) < 1e-4 {
                continue;
            }
            if new_pts.len() >= 2 && (new_w.last().copied().unwrap_or(w) - w).abs() < 1e-4 {
                let p_prev = new_pts[new_pts.len() - 2];
                let d1x = p_curr.0 - p_prev.0;
                let d1y = p_curr.1 - p_prev.1;
                let d2x = p_next.0 - p_curr.0;
                let d2y = p_next.1 - p_curr.1;
                let l1 = (d1x * d1x + d1y * d1y).sqrt();
                let l2 = (d2x * d2x + d2y * d2y).sqrt();
                if l1 > 1e-5 && l2 > 1e-5 {
                    let dot = (d1x / l1) * (d2x / l2) + (d1y / l1) * (d2y / l2);
                    if dot > 0.9998 {
                        *new_pts.last_mut().unwrap() = p_next;
                        continue;
                    }
                }
            }
            new_pts.push(p_next);
            new_w.push(w);
        }
        self.pts = new_pts;
        self.widths = new_w;
    }

    fn smooth_octilinear(
        &mut self,
        task: &NetRouteTask,
        drc: &DrcIndex,
        grid_step: f64,
        pad_keys: &HashSet<(i64, i64)>,
        pad_repulsion_mm: f64,
    ) {
        self.merge_collinear();
        if self.pts.len() < 2 {
            return;
        }
        let lmask = self.lmask();

        // Pass A1: Slide-align non-octilinear or tiny pad stubs (only when len >= 4 so anchors are never moved)
        for at_start in [true, false] {
            if self.pts.len() >= 4 {
                if at_start
                    && pad_keys.contains(&qkey(self.pts[0].0, self.pts[0].1))
                    && (!is_octilinear(self.pts[0], self.pts[1]) || dist(self.pts[0], self.pts[1]) < 0.35)
                {
                    let p0 = self.pts[0];
                    let p1 = self.pts[1];
                    let p2 = self.pts[2];
                    let w01 = self.widths[0].max(self.widths[1]);
                    // Vertical run p1->p2
                    if (p1.0 - p2.0).abs() < 1e-3 && (p0.0 - p1.0).abs() <= 1.25 * grid_step {
                        let cand1 = (p0.0, p1.1);
                        let cand2 = (p0.0, p2.1);
                        let ok = drc.is_segment_clear_except(p0.0, p0.1, cand1.0, cand1.1, self.widths[0], task.clearance_mm, lmask, task.net_id, &[])
                            && drc.is_segment_clear_except(cand1.0, cand1.1, cand2.0, cand2.1, w01, task.clearance_mm, lmask, task.net_id, &[])
                            && drc.is_segment_clear_except(cand2.0, cand2.1, self.pts[3].0, self.pts[3].1, self.widths[2], task.clearance_mm, lmask, task.net_id, &[]);
                        if ok && !creates_acute_angle(Some(cand1), cand2, self.pts[3], None) {
                            self.pts[1] = cand1;
                            self.pts[2] = cand2;
                        }
                    } else if (p1.1 - p2.1).abs() < 1e-3 && (p0.1 - p1.1).abs() <= 1.25 * grid_step {
                        let cand1 = (p1.0, p0.1);
                        let cand2 = (p2.0, p0.1);
                        let ok = drc.is_segment_clear_except(p0.0, p0.1, cand1.0, cand1.1, self.widths[0], task.clearance_mm, lmask, task.net_id, &[])
                            && drc.is_segment_clear_except(cand1.0, cand1.1, cand2.0, cand2.1, w01, task.clearance_mm, lmask, task.net_id, &[])
                            && drc.is_segment_clear_except(cand2.0, cand2.1, self.pts[3].0, self.pts[3].1, self.widths[2], task.clearance_mm, lmask, task.net_id, &[]);
                        if ok && !creates_acute_angle(Some(cand1), cand2, self.pts[3], None) {
                            self.pts[1] = cand1;
                            self.pts[2] = cand2;
                        }
                    }
                } else if !at_start {
                    let k = self.pts.len() - 1;
                    if pad_keys.contains(&qkey(self.pts[k].0, self.pts[k].1))
                        && (!is_octilinear(self.pts[k - 1], self.pts[k])
                            || dist(self.pts[k - 1], self.pts[k]) < 0.35)
                    {
                        let pk = self.pts[k];
                        let p1 = self.pts[k - 1];
                        let p2 = self.pts[k - 2];
                        let w_run = self.widths[k - 1].max(self.widths[k - 2]);
                        if (p1.0 - p2.0).abs() < 1e-3 && (pk.0 - p1.0).abs() <= 1.25 * grid_step {
                            let cand1 = (pk.0, p1.1);
                            let cand2 = (pk.0, p2.1);
                            let ok = drc.is_segment_clear_except(cand1.0, cand1.1, pk.0, pk.1, self.widths[k - 1], task.clearance_mm, lmask, task.net_id, &[])
                                && drc.is_segment_clear_except(cand2.0, cand2.1, cand1.0, cand1.1, w_run, task.clearance_mm, lmask, task.net_id, &[])
                                && drc.is_segment_clear_except(self.pts[k - 3].0, self.pts[k - 3].1, cand2.0, cand2.1, self.widths[k - 3], task.clearance_mm, lmask, task.net_id, &[]);
                            if ok && !creates_acute_angle(None, self.pts[k - 3], cand2, Some(cand1)) {
                                self.pts[k - 1] = cand1;
                                self.pts[k - 2] = cand2;
                            }
                        } else if (p1.1 - p2.1).abs() < 1e-3 && (pk.1 - p1.1).abs() <= 1.25 * grid_step {
                            let cand1 = (p1.0, pk.1);
                            let cand2 = (p2.0, pk.1);
                            let ok = drc.is_segment_clear_except(cand1.0, cand1.1, pk.0, pk.1, self.widths[k - 1], task.clearance_mm, lmask, task.net_id, &[])
                                && drc.is_segment_clear_except(cand2.0, cand2.1, cand1.0, cand1.1, w_run, task.clearance_mm, lmask, task.net_id, &[])
                                && drc.is_segment_clear_except(self.pts[k - 3].0, self.pts[k - 3].1, cand2.0, cand2.1, self.widths[k - 3], task.clearance_mm, lmask, task.net_id, &[]);
                            if ok && !creates_acute_angle(None, self.pts[k - 3], cand2, Some(cand1)) {
                                self.pts[k - 1] = cand1;
                                self.pts[k - 2] = cand2;
                            }
                        }
                    }
                }
            }
        }
        self.merge_collinear();

        // Pass A2: Replace any remaining non-octilinear segment with an octilinear 2-segment elbow
        let mut i = 0;
        while i + 1 < self.pts.len() {
            let a = self.pts[i];
            let b = self.pts[i + 1];
            if !is_octilinear(a, b) {
                let prev = if i > 0 { Some(self.pts[i - 1]) } else { None };
                let next = if i + 2 < self.pts.len() { Some(self.pts[i + 2]) } else { None };
                let w = self.widths[i];
                if let Some(m) = try_octilinear_2seg(
                    drc,
                    a,
                    b,
                    prev,
                    next,
                    w,
                    task.clearance_mm,
                    lmask,
                    task.net_id,
                    pad_repulsion_mm,
                    pad_keys,
                    None,
                ) {
                    self.pts.insert(i + 1, m);
                    self.widths.insert(i + 1, w);
                    i += 2;
                    continue;
                }
            }
            i += 1;
        }
        self.merge_collinear();

        // Pass B: Octilinear rubber-band shortcutting (eliminates staircases, zigzags & detours)
        for _pass in 0..4 {
            let mut improved = false;
            let mut si = 0;
            while si + 2 < self.pts.len() {
                let mut found_shortcut = false;
                let max_j = self.pts.len() - 1;
                for sj in (si + 2..=max_j).rev() {
                    let a = self.pts[si];
                    let b = self.pts[sj];
                    let prev = if si > 0 { Some(self.pts[si - 1]) } else { None };
                    let next = if sj + 1 < self.pts.len() { Some(self.pts[sj + 1]) } else { None };
                    let w_req = self.widths[si..sj].iter().copied().fold(0.0_f64, f64::max);
                    let old_len: f64 = (si..sj).map(|k| dist(self.pts[k], self.pts[k + 1])).sum();
                    let (old_max_sq, old_max_rep) = if pad_repulsion_mm > 0.0 {
                        let mut msq = 0i32;
                        let mut mrep = 0i32;
                        for k in si..sj {
                            let (sq, rep) = seg_pad_pen(
                                drc,
                                self.pts[k],
                                self.pts[k + 1],
                                self.widths[k],
                                task.clearance_mm,
                                pad_repulsion_mm,
                                lmask,
                                task.net_id,
                                pad_keys,
                            );
                            msq = msq.max(sq);
                            mrep = mrep.max(rep);
                        }
                        (msq, mrep)
                    } else {
                        (0, 0)
                    };

                    // 1-seg octilinear shortcut
                    if is_octilinear(a, b)
                        && !creates_acute_angle(prev, a, b, next)
                        && drc.is_segment_clear_except(a.0, a.1, b.0, b.1, w_req, task.clearance_mm, lmask, task.net_id, &[])
                    {
                        let new_len = dist(a, b);
                        let pad_ok = if pad_repulsion_mm > 0.0 {
                            let (nsq, nrep) = seg_pad_pen(
                                drc,
                                a,
                                b,
                                w_req,
                                task.clearance_mm,
                                pad_repulsion_mm,
                                lmask,
                                task.net_id,
                                pad_keys,
                            );
                            nsq <= old_max_sq && nrep <= old_max_rep + 100
                        } else {
                            true
                        };
                        if pad_ok
                            && (new_len < old_len - 1e-3
                                || (sj - si > 1 && new_len <= old_len + 0.05))
                        {
                            self.pts.splice((si + 1)..sj, []);
                            self.widths.splice(si..sj, [w_req]);
                            improved = true;
                            found_shortcut = true;
                            break;
                        }
                    }

                    // 2-seg octilinear elbow shortcut (also fixes 2-seg acute V-hooks)
                    if sj - si >= 2 {
                        let fixes_acute = sj - si == 2
                            && creates_acute_angle(Some(a), self.pts[si + 1], b, None);
                        let limit = if pad_repulsion_mm > 0.0 {
                            Some((old_max_sq, old_max_rep + 100))
                        } else {
                            None
                        };
                        let elbow_opt = try_octilinear_2seg(
                            drc,
                            a,
                            b,
                            prev,
                            next,
                            w_req,
                            task.clearance_mm,
                            lmask,
                            task.net_id,
                            pad_repulsion_mm,
                            pad_keys,
                            limit,
                        )
                        .or_else(|| {
                            if fixes_acute && limit.is_some() {
                                try_octilinear_2seg(
                                    drc,
                                    a,
                                    b,
                                    prev,
                                    next,
                                    w_req,
                                    task.clearance_mm,
                                    lmask,
                                    task.net_id,
                                    pad_repulsion_mm,
                                    pad_keys,
                                    None,
                                )
                            } else {
                                None
                            }
                        });
                        if let Some(m) = elbow_opt {
                            let new_len = dist(a, m) + dist(m, b);
                            if new_len < old_len - 1e-3
                                || fixes_acute
                                || (sj - si > 2 && new_len <= old_len + 0.05)
                            {
                                self.pts.splice((si + 1)..sj, [m]);
                                self.widths.splice(si..sj, [w_req, w_req]);
                                improved = true;
                                found_shortcut = true;
                                break;
                            }
                        }
                    }
                }
                if !found_shortcut {
                    si += 1;
                }
            }
            self.merge_collinear();
            if !improved {
                break;
            }
        }

        // Pass C: 90-degree corner 45-degree chamfering
        let mut ci = 1;
        while ci + 1 < self.pts.len() {
            let p_prev = self.pts[ci - 1];
            let p_curr = self.pts[ci];
            let p_next = self.pts[ci + 1];
            let dx1 = p_curr.0 - p_prev.0;
            let dy1 = p_curr.1 - p_prev.1;
            let dx2 = p_next.0 - p_curr.0;
            let dy2 = p_next.1 - p_curr.1;
            let l1 = (dx1 * dx1 + dy1 * dy1).sqrt();
            let l2 = (dx2 * dx2 + dy2 * dy2).sqrt();
            if l1 >= 0.7 && l2 >= 0.7 {
                let u1 = (dx1 / l1, dy1 / l1);
                let u2 = (dx2 / l2, dy2 / l2);
                let dot = u1.0 * u2.0 + u1.1 * u2.1;
                if dot.abs() < 0.05 {
                    let w_max = self.widths[ci - 1].max(self.widths[ci]);
                    let c_big = (l1 * 0.35).min(l2 * 0.35).min(1.0);
                    for &c in &[c_big, 0.35] {
                        if c < 0.25 || c > l1 * 0.45 || c > l2 * 0.45 {
                            continue;
                        }
                        let c1 = (p_curr.0 - u1.0 * c, p_curr.1 - u1.1 * c);
                        let c2 = (p_curr.0 + u2.0 * c, p_curr.1 + u2.1 * c);
                        if drc.is_segment_clear_except(c1.0, c1.1, c2.0, c2.1, w_max, task.clearance_mm, lmask, task.net_id, &[]) {
                            let chamfer_ok = if pad_repulsion_mm > 0.0 {
                                let (sq1, rep1) = seg_pad_pen(
                                    drc,
                                    p_prev,
                                    p_curr,
                                    self.widths[ci - 1],
                                    task.clearance_mm,
                                    pad_repulsion_mm,
                                    lmask,
                                    task.net_id,
                                    pad_keys,
                                );
                                let (sq2, rep2) = seg_pad_pen(
                                    drc,
                                    p_curr,
                                    p_next,
                                    self.widths[ci],
                                    task.clearance_mm,
                                    pad_repulsion_mm,
                                    lmask,
                                    task.net_id,
                                    pad_keys,
                                );
                                let (nsq, nrep) = seg_pad_pen(
                                    drc,
                                    c1,
                                    c2,
                                    w_max,
                                    task.clearance_mm,
                                    pad_repulsion_mm,
                                    lmask,
                                    task.net_id,
                                    pad_keys,
                                );
                                nsq <= sq1.max(sq2) && nrep <= rep1.max(rep2) + 100
                            } else {
                                true
                            };
                            if chamfer_ok {
                                let w_left = self.widths[ci - 1];
                                let w_right = self.widths[ci];
                                self.pts.splice(ci..=ci, [c1, c2]);
                                self.widths.splice((ci - 1)..=ci, [w_left, w_max, w_right]);
                                ci += 1;
                                break;
                            }
                        }
                    }
                }
            }
            ci += 1;
        }
        self.merge_collinear();
    }
}

fn extract_chains(
    segments: &[RoutedSegment],
    vias: &[RoutedVia],
    pads: &[Point2D],
) -> Vec<Chain> {
    let mut fixed_f: HashSet<(i64, i64)> = HashSet::new();
    let mut fixed_b: HashSet<(i64, i64)> = HashSet::new();
    for p in pads {
        let k = qkey(p.x, p.y);
        let lm = if p.layers.is_empty() && !p.is_tht {
            LayerMask::Both
        } else {
            LayerMask::from_layers(&p.layers, p.is_tht)
        };
        if lm.overlaps(LayerMask::Front) {
            fixed_f.insert(k);
        }
        if lm.overlaps(LayerMask::Back) {
            fixed_b.insert(k);
        }
    }
    for v in vias {
        let k = qkey(v.x, v.y);
        fixed_f.insert(k);
        fixed_b.insert(k);
    }

    let mut chains = Vec::new();
    for (layer_str, fixed) in [("F.Cu", &mut fixed_f), ("B.Cu", &mut fixed_b)] {
        let layer_segs: Vec<&RoutedSegment> = segments.iter().filter(|s| s.layer == layer_str).collect();
        if layer_segs.is_empty() {
            continue;
        }
        let mut adj: HashMap<(i64, i64), Vec<(usize, (f64, f64))>> = HashMap::new();
        for (idx, s) in layer_segs.iter().enumerate() {
            let k1 = qkey(s.x1, s.y1);
            let k2 = qkey(s.x2, s.y2);
            if k1 == k2 {
                continue;
            }
            adj.entry(k1).or_default().push((idx, (s.x1, s.y1)));
            adj.entry(k2).or_default().push((idx, (s.x2, s.y2)));
        }
        for (k, nbrs) in &adj {
            if nbrs.len() != 2 {
                fixed.insert(*k);
            }
        }

        let mut used = vec![false; layer_segs.len()];
        let mut keys: Vec<(i64, i64)> = adj.keys().copied().collect();
        keys.sort_unstable();

        // Walk starting from fixed anchors first
        for &start_k in &keys {
            if !fixed.contains(&start_k) {
                continue;
            }
            for &(edge_idx, start_pt) in &adj[&start_k] {
                if used[edge_idx] {
                    continue;
                }
                let mut pts = vec![start_pt];
                let mut widths = Vec::new();
                let mut cur_edge = edge_idx;
                let mut cur_k = start_k;
                loop {
                    used[cur_edge] = true;
                    let s = layer_segs[cur_edge];
                    widths.push(s.width);
                    let k1 = qkey(s.x1, s.y1);
                    let k2 = qkey(s.x2, s.y2);
                    let (next_k, next_pt) = if k1 == cur_k {
                        (k2, (s.x2, s.y2))
                    } else {
                        (k1, (s.x1, s.y1))
                    };
                    pts.push(next_pt);
                    if fixed.contains(&next_k) || next_k == start_k {
                        break;
                    }
                    let next_edge = adj[&next_k].iter().find(|&&(ei, _)| !used[ei]).map(|&(ei, _)| ei);
                    match next_edge {
                        Some(ei) => {
                            cur_edge = ei;
                            cur_k = next_k;
                        }
                        None => break,
                    }
                }
                chains.push(Chain {
                    layer: layer_str.to_string(),
                    pts,
                    widths,
                });
            }
        }

        // Any remaining isolated cycles
        for (edge_idx, s) in layer_segs.iter().enumerate() {
            if !used[edge_idx] {
                used[edge_idx] = true;
                chains.push(Chain {
                    layer: layer_str.to_string(),
                    pts: vec![(s.x1, s.y1), (s.x2, s.y2)],
                    widths: vec![s.width],
                });
            }
        }
    }
    chains
}

/// Smooth a routed net's segments & vias in-place (with `drc` containing all OTHER nets).
pub fn smooth_net_routes(
    task: &NetRouteTask,
    segments: Vec<RoutedSegment>,
    mut vias: Vec<RoutedVia>,
    drc: &DrcIndex,
    grid_step: f64,
    allowed_layers: LayerMask,
    pad_repulsion_mm: f64,
) -> (Vec<RoutedSegment>, Vec<RoutedVia>) {
    if segments.is_empty() {
        return (segments, vias);
    }

    let pad_keys: HashSet<(i64, i64)> = task.pads.iter().map(|p| qkey(p.x, p.y)).collect();
    let tht_keys: HashSet<(i64, i64)> = task
        .pads
        .iter()
        .filter(|p| p.is_tht || p.layers.iter().any(|l| l == "*.Cu") || p.layers.is_empty())
        .map(|p| qkey(p.x, p.y))
        .collect();

    let raw_split = split_at_t_junctions(segments, &vias, &task.pads);
    let mut seen_edges: HashMap<(String, (i64, i64), (i64, i64)), usize> = HashMap::new();
    let mut split_segs: Vec<RoutedSegment> = Vec::with_capacity(raw_split.len());
    for s in raw_split {
        let k1 = qkey(s.x1, s.y1);
        let k2 = qkey(s.x2, s.y2);
        if k1 == k2 {
            continue;
        }
        let edge_k = if k1 <= k2 {
            (s.layer.clone(), k1, k2)
        } else {
            (s.layer.clone(), k2, k1)
        };
        if let Some(&idx) = seen_edges.get(&edge_k) {
            if s.width > split_segs[idx].width {
                split_segs[idx].width = s.width;
            }
        } else {
            seen_edges.insert(edge_k, split_segs.len());
            split_segs.push(s);
        }
    }
    let mut chains = extract_chains(&split_segs, &vias, &task.pads);

    for ch in &mut chains {
        ch.smooth_octilinear(task, drc, grid_step, &pad_keys, pad_repulsion_mm);
    }

    // Pass D: Redundant Via Elimination (THT terminal vias & bridge via-pairs)
    let mut removed_any_via = false;
    if !vias.is_empty() && allowed_layers == LayerMask::Both {
        let mut changed = true;
        while changed {
            changed = false;
            // D1: THT-pad terminal via removal
            for vi in 0..vias.len() {
                let vk = qkey(vias[vi].x, vias[vi].y);
                let mut f_chains: Vec<usize> = Vec::new();
                let mut b_chains: Vec<usize> = Vec::new();
                for (ci, ch) in chains.iter().enumerate() {
                    if ch.pts.len() < 2 {
                        continue;
                    }
                    let sk = qkey(ch.pts[0].0, ch.pts[0].1);
                    let ek = qkey(ch.pts.last().unwrap().0, ch.pts.last().unwrap().1);
                    if sk == vk || ek == vk {
                        if ch.layer == "F.Cu" {
                            f_chains.push(ci);
                        } else {
                            b_chains.push(ci);
                        }
                    }
                }
                for (one_side, other_layer, other_mask) in [
                    (&f_chains, "B.Cu", LayerMask::Back),
                    (&b_chains, "F.Cu", LayerMask::Front),
                ] {
                    if one_side.len() == 1 {
                        let ci = one_side[0];
                        let ch = &chains[ci];
                        let sk = qkey(ch.pts[0].0, ch.pts[0].1);
                        let ek = qkey(ch.pts.last().unwrap().0, ch.pts.last().unwrap().1);
                        let other_k = if sk == vk { ek } else { sk };
                        if tht_keys.contains(&other_k) {
                            let all_clear = ch.pts.windows(2).enumerate().all(|(idx, w)| {
                                drc.is_segment_clear_except(
                                    w[0].0,
                                    w[0].1,
                                    w[1].0,
                                    w[1].1,
                                    ch.widths[idx],
                                    task.clearance_mm,
                                    other_mask,
                                    task.net_id,
                                    &[],
                                )
                            });
                            if all_clear {
                                chains[ci].layer = other_layer.to_string();
                                vias.remove(vi);
                                changed = true;
                                removed_any_via = true;
                                break;
                            }
                        }
                    }
                }
                if changed {
                    break;
                }
            }
            if changed {
                continue;
            }

            // D2: Bridge via-pair removal (chain on L2 between two vias that both connect to L1)
            for ci in 0..chains.len() {
                if chains[ci].pts.len() < 2 {
                    continue;
                }
                let sk = qkey(chains[ci].pts[0].0, chains[ci].pts[0].1);
                let ek = qkey(chains[ci].pts.last().unwrap().0, chains[ci].pts.last().unwrap().1);
                if sk == ek {
                    continue;
                }
                let v1_opt = vias.iter().position(|v| qkey(v.x, v.y) == sk);
                let v2_opt = vias.iter().position(|v| qkey(v.x, v.y) == ek);
                if let (Some(v1), Some(v2)) = (v1_opt, v2_opt) {
                    let cur_layer = chains[ci].layer.clone();
                    let opp_layer = if cur_layer == "F.Cu" { "B.Cu" } else { "F.Cu" };
                    let opp_mask = LayerMask::from_layer_str(opp_layer);

                    let count_on = |vk: (i64, i64), lyr: &str| -> usize {
                        chains
                            .iter()
                            .filter(|c| c.layer == lyr && c.pts.len() >= 2)
                            .filter(|c| {
                                qkey(c.pts[0].0, c.pts[0].1) == vk
                                    || qkey(c.pts.last().unwrap().0, c.pts.last().unwrap().1) == vk
                            })
                            .count()
                    };
                    if count_on(sk, &cur_layer) == 1
                        && count_on(ek, &cur_layer) == 1
                        && count_on(sk, opp_layer) >= 1
                        && count_on(ek, opp_layer) >= 1
                    {
                        let all_clear = chains[ci].pts.windows(2).enumerate().all(|(idx, w)| {
                            drc.is_segment_clear_except(
                                w[0].0,
                                w[0].1,
                                w[1].0,
                                w[1].1,
                                chains[ci].widths[idx],
                                task.clearance_mm,
                                opp_mask,
                                task.net_id,
                                &[],
                            )
                        });
                        if all_clear {
                            chains[ci].layer = opp_layer.to_string();
                            let (hi, lo) = if v1 > v2 { (v1, v2) } else { (v2, v1) };
                            vias.remove(hi);
                            vias.remove(lo);
                            changed = true;
                            removed_any_via = true;
                            break;
                        }
                    }
                }
            }
        }
    }

    // Pass E: Re-emit clean segments & prune orphan vias
    let mut out_segs: Vec<RoutedSegment> = Vec::new();
    for ch in chains {
        for (idx, w) in ch.pts.windows(2).enumerate() {
            if dist(w[0], w[1]) > 1e-4 {
                out_segs.push(RoutedSegment {
                    x1: w[0].0,
                    y1: w[0].1,
                    x2: w[1].0,
                    y2: w[1].1,
                    width: ch.widths[idx],
                    layer: ch.layer.clone(),
                    net_id: task.net_id,
                });
            }
        }
    }

    if removed_any_via {
        let mut merged_chains = extract_chains(&out_segs, &vias, &task.pads);
        for ch in &mut merged_chains {
            ch.smooth_octilinear(task, drc, grid_step, &pad_keys, pad_repulsion_mm);
        }
        out_segs.clear();
        for ch in merged_chains {
            for (idx, w) in ch.pts.windows(2).enumerate() {
                if dist(w[0], w[1]) > 1e-4 {
                    out_segs.push(RoutedSegment {
                        x1: w[0].0,
                        y1: w[0].1,
                        x2: w[1].0,
                        y2: w[1].1,
                        width: ch.widths[idx],
                        layer: ch.layer.clone(),
                        net_id: task.net_id,
                    });
                }
            }
        }
    }

    // Keep only vias that actually bridge F.Cu and B.Cu (segments or single-layer SMD pads)
    vias.retain(|v| {
        let vk = qkey(v.x, v.y);
        let mut has_f = false;
        let mut has_b = false;
        for s in &out_segs {
            if qkey(s.x1, s.y1) == vk || qkey(s.x2, s.y2) == vk {
                if s.layer == "F.Cu" {
                    has_f = true;
                } else if s.layer == "B.Cu" {
                    has_b = true;
                }
            }
        }
        for p in &task.pads {
            if qkey(p.x, p.y) == vk && !p.is_tht && !p.layers.is_empty() && !p.layers.iter().any(|l| l == "*.Cu") {
                let lm = LayerMask::from_layers(&p.layers, false);
                if lm == LayerMask::Front {
                    has_f = true;
                } else if lm == LayerMask::Back {
                    has_b = true;
                }
            }
        }
        has_f && has_b
    });

    (out_segs, vias)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drc_rtree::DrcItem;

    fn dummy_task(pads: Vec<Point2D>) -> NetRouteTask {
        NetRouteTask {
            net_id: 1,
            net_name: "SIG".to_string(),
            category: "Signal".to_string(),
            bus_group: None,
            track_width_mm: 0.25,
            neck_down_width_mm: None,
            clearance_mm: 0.2,
            via_size_mm: 0.6,
            via_drill_mm: 0.3,
            pads,
            guide_path: vec![],
            priority: 20,
            via_cost: 8000,
            length_match_group: None,
            length_tolerance_mm: 0.25,
            is_ground: None,
        }
    }

    #[test]
    fn smoother_eliminates_staircase_and_non45_stub() {
        let pads = vec![
            Point2D { x: 10.1, y: 10.0, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
            Point2D { x: 20.0, y: 15.0, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
        ];
        let task = dummy_task(pads);
        let drc = DrcIndex::new(vec![]);
        let segs = vec![
            RoutedSegment { x1: 10.1, y1: 10.0, x2: 10.25, y2: 10.25, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 10.25, y1: 10.25, x2: 15.0, y2: 10.25, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 15.0, y1: 10.25, x2: 15.25, y2: 10.5, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 15.25, y1: 10.5, x2: 20.0, y2: 10.5, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 20.0, y1: 10.5, x2: 20.0, y2: 15.0, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
        ];
        let (out_segs, out_vias) = smooth_net_routes(&task, segs, vec![], &drc, 0.25, LayerMask::Both, 0.0);
        assert!(out_vias.is_empty());
        assert!(out_segs.len() <= 2, "Expected <= 2 clean octilinear segments, got {out_segs:?}");
        for s in &out_segs {
            assert!(is_octilinear((s.x1, s.y1), (s.x2, s.y2)), "Non-octilinear seg: {s:?}");
        }
    }

    #[test]
    fn smoother_removes_redundant_tht_via() {
        let pads = vec![
            Point2D { x: 10.0, y: 10.0, layers: vec!["*.Cu".into()], is_tht: true, escape_dx: 0.0, escape_dy: 0.0 },
            Point2D { x: 20.0, y: 10.0, layers: vec!["B.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
        ];
        let task = dummy_task(pads);
        let drc = DrcIndex::new(vec![
            DrcItem::pad(9.5, 9.5, 10.5, 10.5, 1, LayerMask::Both),
            DrcItem::pad(19.5, 9.5, 20.5, 10.5, 1, LayerMask::Back),
        ]);
        let segs = vec![
            RoutedSegment { x1: 10.0, y1: 10.0, x2: 14.0, y2: 10.0, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 14.0, y1: 10.0, x2: 20.0, y2: 10.0, width: 0.25, layer: "B.Cu".into(), net_id: 1 },
        ];
        let vias = vec![RoutedVia { x: 14.0, y: 10.0, size: 0.6, drill: 0.3, layers: vec!["F.Cu".into(), "B.Cu".into()], net_id: 1 }];
        let (out_segs, out_vias) = smooth_net_routes(&task, segs, vias, &drc, 0.25, LayerMask::Both, 0.0);
        assert!(out_vias.is_empty(), "Expected THT terminal via to be removed, got {out_vias:?}");
        assert_eq!(out_segs.len(), 1);
        assert_eq!(out_segs[0].layer, "B.Cu");
    }

    #[test]
    fn smoother_eliminates_acute_vhook() {
        let pads = vec![
            Point2D { x: 62.583, y: 56.017, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
            Point2D { x: 62.683, y: 47.650, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
        ];
        let task = dummy_task(pads);
        let drc = DrcIndex::new(vec![]);
        let segs = vec![
            RoutedSegment { x1: 62.583, y1: 56.017, x2: 62.583, y2: 47.550, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 62.583, y1: 47.550, x2: 62.683, y2: 47.650, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
        ];
        let (out_segs, _) = smooth_net_routes(&task, segs, vec![], &drc, 0.5, LayerMask::Both, 0.0);
        assert!(out_segs.len() <= 2, "Expected <= 2 segs, got {out_segs:?}");
        for s in &out_segs {
            assert!(is_octilinear((s.x1, s.y1), (s.x2, s.y2)));
        }
        if out_segs.len() == 2 {
            let p0 = (out_segs[0].x1, out_segs[0].y1);
            let p1 = (out_segs[0].x2, out_segs[0].y2);
            let p2 = (out_segs[1].x2, out_segs[1].y2);
            assert!(!creates_acute_angle(Some(p0), p1, p2, None), "Acute V-hook survived: {out_segs:?}");
        }
    }

    #[test]
    fn smoother_preserves_detour_around_close_pads() {
        let pads = vec![
            Point2D { x: 15.0, y: 10.0, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
            Point2D { x: 15.0, y: 20.0, layers: vec!["F.Cu".into()], is_tht: false, escape_dx: 0.0, escape_dy: 0.0 },
        ];
        let task = dummy_task(pads);
        let drc = DrcIndex::new(vec![
            DrcItem::pad(12.93, 14.2, 14.53, 15.8, 2, LayerMask::Both),
            DrcItem::pad(15.47, 14.2, 17.07, 15.8, 3, LayerMask::Both),
        ]);
        // Detour going around the left side (x=11.0)
        let segs = vec![
            RoutedSegment { x1: 15.0, y1: 10.0, x2: 11.0, y2: 14.0, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 11.0, y1: 14.0, x2: 11.0, y2: 16.0, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
            RoutedSegment { x1: 11.0, y1: 16.0, x2: 15.0, y2: 20.0, width: 0.25, layer: "F.Cu".into(), net_id: 1 },
        ];
        let (out_segs, _) = smooth_net_routes(&task, segs, vec![], &drc, 0.25, LayerMask::Both, 1.5);
        for s in &out_segs {
            let min_y = s.y1.min(s.y2);
            let max_y = s.y1.max(s.y2);
            if min_y <= 15.5 && max_y >= 14.5 {
                assert!(
                    s.x1.max(s.x2) < 12.5,
                    "Smoother collapsed detour back through close pads: {s:?}"
                );
            }
        }
    }
}
