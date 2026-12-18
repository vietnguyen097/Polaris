use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Deserialize)]
pub struct PadObstacle {
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub height: f64,
    pub net_id: i32,
    pub layers: Vec<String>,
    pub is_tht: bool,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ExistingSegment {
    pub x1: f64,
    pub y1: f64,
    pub x2: f64,
    pub y2: f64,
    pub width: f64,
    pub layer: String,
    pub net_id: i32,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub layers: Vec<String>,
    #[serde(default)]
    pub is_tht: bool,
    #[serde(default)]
    pub escape_dx: f64,
    #[serde(default)]
    pub escape_dy: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct NetRouteTask {
    pub net_id: i32,
    pub net_name: String,
    pub category: String,
    pub bus_group: Option<String>,
    pub track_width_mm: f64,
    pub neck_down_width_mm: Option<f64>,
    pub clearance_mm: f64,
    pub via_size_mm: f64,
    pub via_drill_mm: f64,
    pub pads: Vec<Point2D>,
    pub guide_path: Vec<Point2D>,
    pub priority: i32,
    #[serde(default = "default_via_cost")]
    pub via_cost: i32,
    #[serde(default)]
    pub length_match_group: Option<String>,
    #[serde(default = "default_length_tolerance")]
    pub length_tolerance_mm: f64,
    #[serde(default)]
    pub is_ground: Option<bool>,
}

fn default_via_cost() -> i32 {
    10_000
}

fn default_length_tolerance() -> f64 {
    0.25
}

#[derive(Debug, Clone, Deserialize)]
pub struct RoutingRequest {
    pub bbox: [f64; 4], // [min_x, min_y, max_x, max_y]
    #[serde(default)]
    pub board_outline: Vec<Point2D>,
    pub grid_step_mm: f64,
    #[serde(default = "default_layer_mode")]
    pub layer_mode: String,
    #[serde(default)]
    pub diy_mode: Option<bool>,
    #[serde(default)]
    pub min_trace_width_mm: Option<f64>,
    pub pads: Vec<PadObstacle>,
    pub existing_segments: Vec<ExistingSegment>,
    pub tasks: Vec<NetRouteTask>,
}

fn default_layer_mode() -> String {
    "two_layer".to_string()
}

#[derive(Debug, Clone, Serialize)]
pub struct RoutedSegment {
    pub x1: f64,
    pub y1: f64,
    pub x2: f64,
    pub y2: f64,
    pub width: f64,
    pub layer: String,
    pub net_id: i32,
}

#[derive(Debug, Clone, Serialize)]
pub struct RoutedVia {
    pub x: f64,
    pub y: f64,
    pub size: f64,
    pub drill: f64,
    pub layers: Vec<String>,
    pub net_id: i32,
}

#[derive(Debug, Clone, Serialize)]
pub struct UnroutedNetInfo {
    pub net_id: i32,
    pub net_name: String,
    pub jam_x: f64,
    pub jam_y: f64,
    pub reason: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct RoutingStats {
    pub total_nets: usize,
    pub routed_nets: usize,
    pub failed_nets: Vec<String>,
    pub bundled_groups: usize,
    pub total_segments: usize,
    pub total_vias: usize,
    #[serde(default)]
    pub length_matched_groups: usize,
    #[serde(default)]
    pub net_lengths_mm: HashMap<i32, f64>,
    #[serde(default)]
    pub unrouted_nets: Vec<UnroutedNetInfo>,
    #[serde(default)]
    pub ripup_iterations: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct RoutingResponse {
    pub segments: Vec<RoutedSegment>,
    pub vias: Vec<RoutedVia>,
    pub stats: RoutingStats,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ClusterInput {
    pub cluster_id: String,
    pub x: f64,
    pub y: f64,
    pub angle: f64,
    pub bbox_w: f64,
    pub bbox_h: f64,
    pub is_locked: bool,
    pub domain: String,
    pub flow_stage: i32,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ClusterEndpoint {
    pub cluster_id: String,
    pub dx: f64,
    pub dy: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct NetLinkInput {
    pub net_id: i32,
    pub weight: f64,
    pub endpoints: Vec<ClusterEndpoint>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PlacementRequest {
    pub board_outline: Vec<Point2D>,
    pub edge_clearance_mm: f64,
    pub courtyard_margin_mm: f64,
    pub seed: u64,
    pub clusters: Vec<ClusterInput>,
    pub nets: Vec<NetLinkInput>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ClusterPlacement {
    pub cluster_id: String,
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct PlacementResponse {
    pub fits: bool,
    pub error_message: Option<String>,
    pub unfit_clusters: Vec<String>,
    pub placements: Vec<ClusterPlacement>,
    pub total_hpwl: f64,
}
