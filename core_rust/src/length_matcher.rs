use std::collections::HashMap;

use crate::drc_rtree::{DrcIndex, LayerMask};
use crate::types::{NetRouteTask, RoutedSegment};

pub fn compute_net_lengths(segments: &[RoutedSegment]) -> HashMap<i32, f64> {
    let mut lengths: HashMap<i32, f64> = HashMap::new();
    for s in segments {
        let len = ((s.x2 - s.x1).powi(2) + (s.y2 - s.y1).powi(2)).sqrt();
        *lengths.entry(s.net_id).or_insert(0.0) += len;
    }
    lengths
}

fn is_segment_clear(
    drc: &DrcIndex,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    half_w: f64,
    clearance: f64,
    layer: LayerMask,
    net_id: i32,
    bbox: [f64; 4],
) -> bool {
    let margin = half_w + clearance;
    if x1 < bbox[0] + margin
        || x1 > bbox[2] - margin
        || y1 < bbox[1] + margin
        || y1 > bbox[3] - margin
        || x2 < bbox[0] + margin
        || x2 > bbox[2] - margin
        || y2 < bbox[1] + margin
        || y2 > bbox[3] - margin
    {
        return false;
    }
    drc.is_segment_clear(x1, y1, x2, y2, half_w * 2.0, clearance, layer, net_id)
}

/// Equalize trace lengths for nets sharing a `length_match_group` by adding
/// DRC-safe serpentine meanders to shorter nets. Returns number of matched groups.
pub fn match_net_lengths(
    tasks: &[NetRouteTask],
    segments: &mut Vec<RoutedSegment>,
    drc: &mut DrcIndex,
    bbox: [f64; 4],
) -> usize {
    let mut groups: HashMap<String, Vec<&NetRouteTask>> = HashMap::new();
    for task in tasks {
        if let Some(grp) = &task.length_match_group {
            if !grp.is_empty() {
                groups.entry(grp.clone()).or_default().push(task);
            }
        }
    }

    let mut matched_groups = 0usize;

    for (_group_name, group_tasks) in groups {
        if group_tasks.len() < 2 {
            continue;
        }

        let lengths = compute_net_lengths(segments);
        let mut routed_tasks: Vec<(&NetRouteTask, f64)> = group_tasks
            .iter()
            .filter_map(|&t| lengths.get(&t.net_id).map(|&l| (t, l)))
            .collect();

        if routed_tasks.len() < 2 {
            continue;
        }

        let target_len = routed_tasks
            .iter()
            .map(|(_, l)| *l)
            .fold(0.0_f64, f64::max);

        matched_groups += 1;

        for (task, cur_len) in routed_tasks.drain(..) {
            let tol = task.length_tolerance_mm.max(0.05);
            let mut needed = target_len - cur_len;
            if needed <= tol {
                continue;
            }

            // Collect indices of this net's segments sorted longest-first
            let mut seg_indices: Vec<(usize, f64)> = segments
                .iter()
                .enumerate()
                .filter(|(_, s)| s.net_id == task.net_id)
                .map(|(i, s)| {
                    let l = ((s.x2 - s.x1).powi(2) + (s.y2 - s.y1).powi(2)).sqrt();
                    (i, l)
                })
                .filter(|(_, l)| *l >= 2.0)
                .collect();
            seg_indices.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));

            let mut replacements: Vec<(usize, Vec<RoutedSegment>)> = Vec::new();

            for (seg_idx, seg_len) in seg_indices {
                if needed <= tol {
                    break;
                }
                let seg = segments[seg_idx].clone();
                let dx = seg.x2 - seg.x1;
                let dy = seg.y2 - seg.y1;
                let ux = dx / seg_len;
                let uy = dy / seg_len;
                let nx = -uy;
                let ny = ux;

                let end_margin = 0.8_f64.max(seg.width * 2.0);
                let usable = seg_len - 2.0 * end_margin;
                let bump_w = (seg.width * 2.0 + task.clearance_mm * 2.0).max(0.7);
                let step_advance = bump_w * 1.8;

                if usable < bump_w {
                    continue;
                }

                let layer_mask = LayerMask::from_layer_str(&seg.layer);
                let half_w = seg.width * 0.5;

                let mut new_segs: Vec<RoutedSegment> = Vec::new();
                let mut cursor_t = 0.0_f64;
                let mut t = end_margin;
                let mut dir_sign = 1.0_f64;
                let mut modified = false;

                while t + bump_w <= seg_len - end_margin && needed > tol {
                    let max_amp = (needed * 0.5).clamp(0.35, 3.5);
                    let mut placed = false;

                    let amps = [
                        max_amp,
                        (max_amp * 0.6).max(0.35),
                        0.45,
                    ];

                    'try_amp: for &amp in &amps {
                        if amp < 0.35 {
                            continue;
                        }
                        for &d in &[dir_sign, -dir_sign] {
                            let ax = seg.x1 + ux * t;
                            let ay = seg.y1 + uy * t;
                            let bx = seg.x1 + ux * (t + bump_w);
                            let by = seg.y1 + uy * (t + bump_w);

                            let a_out_x = ax + nx * d * amp;
                            let a_out_y = ay + ny * d * amp;
                            let b_out_x = bx + nx * d * amp;
                            let b_out_y = by + ny * d * amp;

                            let ok = is_segment_clear(
                                drc, ax, ay, a_out_x, a_out_y, half_w, task.clearance_mm,
                                layer_mask, task.net_id, bbox,
                            ) && is_segment_clear(
                                drc, a_out_x, a_out_y, b_out_x, b_out_y, half_w, task.clearance_mm,
                                layer_mask, task.net_id, bbox,
                            ) && is_segment_clear(
                                drc, b_out_x, b_out_y, bx, by, half_w, task.clearance_mm,
                                layer_mask, task.net_id, bbox,
                            );

                            if ok {
                                // Straight lead-in from cursor_t to t
                                if t - cursor_t > 1e-4 {
                                    new_segs.push(RoutedSegment {
                                        x1: seg.x1 + ux * cursor_t,
                                        y1: seg.y1 + uy * cursor_t,
                                        x2: ax,
                                        y2: ay,
                                        width: seg.width,
                                        layer: seg.layer.clone(),
                                        net_id: seg.net_id,
                                    });
                                }
                                let s1 = RoutedSegment {
                                    x1: ax,
                                    y1: ay,
                                    x2: a_out_x,
                                    y2: a_out_y,
                                    width: seg.width,
                                    layer: seg.layer.clone(),
                                    net_id: seg.net_id,
                                };
                                let s2 = RoutedSegment {
                                    x1: a_out_x,
                                    y1: a_out_y,
                                    x2: b_out_x,
                                    y2: b_out_y,
                                    width: seg.width,
                                    layer: seg.layer.clone(),
                                    net_id: seg.net_id,
                                };
                                let s3 = RoutedSegment {
                                    x1: b_out_x,
                                    y1: b_out_y,
                                    x2: bx,
                                    y2: by,
                                    width: seg.width,
                                    layer: seg.layer.clone(),
                                    net_id: seg.net_id,
                                };
                                for s in [&s1, &s2, &s3] {
                                    drc.insert_segment(
                                        s.x1, s.y1, s.x2, s.y2, s.width, s.net_id, layer_mask,
                                    );
                                }
                                new_segs.push(s1);
                                new_segs.push(s2);
                                new_segs.push(s3);

                                cursor_t = t + bump_w;
                                needed -= 2.0 * amp;
                                dir_sign = -d;
                                modified = true;
                                placed = true;
                                break 'try_amp;
                            }
                        }
                    }

                    if placed {
                        t += step_advance;
                    } else {
                        t += bump_w * 0.75;
                    }
                }

                if modified {
                    if seg_len - cursor_t > 1e-4 {
                        new_segs.push(RoutedSegment {
                            x1: seg.x1 + ux * cursor_t,
                            y1: seg.y1 + uy * cursor_t,
                            x2: seg.x2,
                            y2: seg.y2,
                            width: seg.width,
                            layer: seg.layer.clone(),
                            net_id: seg.net_id,
                        });
                    }
                    replacements.push((seg_idx, new_segs));
                }
            }

            // Apply replacements in reverse index order so indices stay valid
            replacements.sort_by(|a, b| b.0.cmp(&a.0));
            for (idx, repl) in replacements {
                segments.splice(idx..=idx, repl);
            }
        }
    }

    matched_groups
}
