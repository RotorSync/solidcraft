//! Independent fine-grid stock-removal simulator and CAM invariant verifier.
//!
//! Used by the aggressive CAM test suite (`vendor/solidcraft-cam/cam-core/tests/suite/`).
//! Sweeps real tool shapes (cutting flutes + unfluted shank + ER11/ATC holder) using
//! exact per-segment capsule projection on a `cell <= 0.05 mm` heightfield (or `0.025 mm`
//! for deburr/chamfer/micro tests), and checks:
//! - gouges against analytical target solid (`<= 0.01 mm` for 2.5D)
//! - remaining stock where finished
//! - zero rapids (`G0`) through remaining stock or clamps
//! - zero shank or holder collisions
//! - Carvera C1 machine travel limits and clamp/bolt keepouts
//! - climb vs conventional cutting direction and radial engagement
//! - motion-efficiency metrics (air-cut ratio, retracts, origin detours, `estimate.rs` cycle time)

#![allow(dead_code)]

use std::f64::consts::PI;

use cam_core::estimate::{self, Estimate};
use cam_core::geom::{Bounds, P2};
use cam_core::model::{Operation, Segment, Toolpath};
use cam_core::region::{point_in_polygon, InOut, Region};
use cam_core::tool::{Settings, Tool, ToolType};

/// Makera Carvera C1 working envelope (`crates/engine/machines/carvera_c1.json`).
pub const CARVERA_X_MAX: f64 = 360.0;
pub const CARVERA_Y_MAX: f64 = 240.0;
pub const CARVERA_Z_TRAVEL: f64 = 135.0;

/// Full 3D physical envelope of a cutter: cutting flutes, unfluted shank, and collet/holder.
#[derive(Clone, Debug)]
pub struct ToolEnvelope {
    pub tool: Tool,
    /// Unfluted shank radius above `flute_length`, mm.
    pub shank_radius: f64,
    /// Total tool stickout from tip to collet nut face, mm.
    pub stickout: f64,
    /// Collet nut / ATC holder outer radius (Carvera ER11/ATC ~8 mm radius), mm.
    pub holder_radius: f64,
}

impl ToolEnvelope {
    pub fn from_tool(tool: &Tool) -> Self {
        let shank_dia = tool.shank.unwrap_or(tool.diameter).max(tool.diameter);
        let stickout = (tool.flute_length + 15.0).max(25.0);
        ToolEnvelope {
            tool: tool.clone(),
            shank_radius: shank_dia / 2.0,
            stickout,
            holder_radius: 8.0,
        }
    }

    pub fn with_stickout(mut self, stickout: f64, holder_radius: f64) -> Self {
        self.stickout = stickout;
        self.holder_radius = holder_radius;
        self
    }

    /// Cutting surface height above the tool's lowest point at radial offset `r >= 0`,
    /// or `None` if `r` is outside the cutting radius.
    pub fn cut_rise(&self, r: f64) -> Option<f64> {
        let rad = self.tool.radius();
        if r > rad + 1e-9 {
            return None;
        }
        let r = r.max(0.0).min(rad);
        match self.tool.kind {
            ToolType::Flat => Some(0.0),
            ToolType::Ball => Some(rad - (rad * rad - r * r).max(0.0).sqrt()),
            ToolType::Bull => {
                let c = self.tool.corner();
                let flat = (rad - c).max(0.0);
                if r <= flat {
                    Some(0.0)
                } else {
                    let d = (r - flat).min(c);
                    Some(c - (c * c - d * d).max(0.0).sqrt())
                }
            }
            ToolType::Drill => {
                // Standard 118° twist drill point (half angle 59°).
                let half = (118.0_f64 / 2.0).to_radians();
                Some(r / half.tan())
            }
            ToolType::Cone => {
                let half = self.tool.half_angle()?;
                let tip_r = self.tool.tip_radius();
                if r <= tip_r {
                    Some(0.0)
                } else {
                    Some((r - tip_r) / half.tan())
                }
            }
            ToolType::SlotCutter | ToolType::Dovetail | ToolType::SlittingSaw | ToolType::TSlot => {
                Some(0.0)
            }
            ToolType::Lollipop => Some(rad - (rad * rad - r * r).max(0.0).sqrt()),
            ToolType::ThreadMill => {
                let half = (self.tool.thread_angle_deg.unwrap_or(60.0) / 2.0).to_radians();
                Some((rad - r).max(0.0) * half.tan())
            }
        }
    }

    /// Exact 3D vertical cutting band `[cut_lo, cut_hi]` at radial offset `r >= 0` when the
    /// cutter's lowest point stands at `z_tip`, for multi-band dexel simulation of undercuts.
    pub fn cut_band(&self, r: f64, z_tip: f64) -> Option<(f64, f64)> {
        let rad = self.tool.radius();
        if r > rad + 1e-9 {
            return None;
        }
        let r = r.max(0.0).min(rad);
        match self.tool.kind {
            ToolType::Flat | ToolType::Ball | ToolType::Bull | ToolType::Drill | ToolType::Cone => {
                let rise = self.cut_rise(r)?;
                Some((z_tip + rise, z_tip + self.tool.flute_length))
            }
            ToolType::SlotCutter | ToolType::SlittingSaw | ToolType::TSlot => {
                let th = self.tool.cut_thickness.unwrap_or(1.0);
                Some((z_tip, z_tip + th))
            }
            ToolType::Dovetail => {
                let th = self.tool.cut_thickness.unwrap_or(2.0);
                let ang = self.tool.undercut_angle_deg.unwrap_or(60.0).to_radians();
                let r_neck = self.tool.neck_diameter.unwrap_or(rad).min(self.tool.diameter) / 2.0;
                let top_h = if r <= r_neck {
                    th
                } else {
                    ((rad - r) * ang.tan()).min(th)
                };
                if top_h <= 1e-9 {
                    None
                } else {
                    Some((z_tip, z_tip + top_h))
                }
            }
            ToolType::Lollipop => {
                // Full sphere centered at `z_c = z_tip + rad` (270° effective wrap down to neck).
                let z_c = z_tip + rad;
                let dz = (rad * rad - r * r).max(0.0).sqrt();
                Some((z_c - dz, z_c + dz))
            }
            ToolType::ThreadMill => {
                // Single-form 60° V-tooth centered axially at `z_tip + tooth_half_h`.
                let half = (self.tool.thread_angle_deg.unwrap_or(60.0) / 2.0).to_radians();
                let r_neck = self.tool.neck_diameter.unwrap_or(rad).min(self.tool.diameter) / 2.0;
                let max_tooth_depth = (rad - r_neck).max(0.1);
                let tooth_half_h = max_tooth_depth * half.tan();
                let z_mid = z_tip + tooth_half_h;
                let local_half = (rad - r).max(0.0) * half.tan();
                Some((z_mid - local_half, z_mid + local_half))
            }
        }
    }
}

/// 3D obstacle representing a real bolt head or strap clamp in stock frame.
#[derive(Clone, Debug)]
pub enum Keepout {
    /// Cylindrical bolt head/washer centred at `(x, y)` with `radius`, standing from `z_min` to `z_max`.
    Cylinder {
        name: String,
        centre: P2,
        radius: f64,
        z_min: f64,
        z_max: f64,
    },
    /// Axis-aligned box clamp standing from `z_min` to `z_max`.
    Box {
        name: String,
        min: P2,
        max: P2,
        z_min: f64,
        z_max: f64,
    },
}

impl Keepout {
    pub fn top_z(&self) -> f64 {
        match self {
            Keepout::Cylinder { z_max, .. } | Keepout::Box { z_max, .. } => *z_max,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            Keepout::Cylinder { name, .. } | Keepout::Box { name, .. } => name,
        }
    }

    /// Distance from `(x, y)` to the obstacle's 2D footprint (<= 0 means inside).
    pub fn dist_xy(&self, x: f64, y: f64) -> f64 {
        match self {
            Keepout::Cylinder { centre, radius, .. } => {
                ((x - centre.x).powi(2) + (y - centre.y).powi(2)).sqrt() - radius
            }
            Keepout::Box { min, max, .. } => {
                let dx = (min.x - x).max(0.0).max(x - max.x);
                let dy = (min.y - y).max(0.0).max(y - max.y);
                if dx > 0.0 || dy > 0.0 {
                    dx.hypot(dy)
                } else {
                    -((x - min.x).min(max.x - x).min(y - min.y).min(max.y - y))
                }
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct RapidCrash {
    pub op_id: String,
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub at: [f64; 2],
    pub depth_in_stock_mm: f64,
}

#[derive(Clone, Debug)]
pub struct Collision {
    pub op_id: String,
    pub part: &'static str, // "shank", "holder", or "keepout"
    pub at: [f64; 3],
    pub penetration_mm: f64,
    pub detail: String,
}

#[derive(Clone, Debug, Default)]
pub struct MotionMetrics {
    pub cut_engaged_mm: f64,
    pub cut_air_mm: f64,
    pub rapid_mm: f64,
    pub rapid_z_mm: f64,
    pub retract_count: usize,
    pub origin_detour_count: usize,
    pub peak_radial_engagement: f64,
    pub non_entry_peak_engagement: f64,
    pub non_entry_peak_at: Option<[f64; 3]>,
    pub non_entry_peak_feed: f64,
    pub min_feed: f64,
    pub max_feed: f64,
    pub out_of_envelope_moves: usize,
    pub vertical_plunges_in_material: usize,
}

impl MotionMetrics {
    pub fn air_cut_ratio(&self) -> f64 {
        let tot = self.cut_engaged_mm + self.cut_air_mm;
        if tot <= 1e-9 {
            0.0
        } else {
            self.cut_air_mm / tot
        }
    }
}

#[derive(Clone, Debug)]
pub struct GougeReport {
    pub max_gouge_mm: f64,
    pub gouge_cells: usize,
    pub gouge_area_mm2: f64,
    pub worst_at: Option<[f64; 2]>,
}

#[derive(Clone, Debug)]
pub struct RemainingReport {
    pub max_remaining_mm: f64,
    pub p95_remaining_mm: f64,
    pub excess_cells: usize,
    pub total_checked_cells: usize,
    pub worst_at: Option<[f64; 2]>,
}

/// Fine-grid stock-removal simulator (`cell_mm <= 0.05`).
pub struct StockSim {
    pub bounds: Bounds,
    pub thickness: f64,
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    /// Current stock top Z per cell (`0.0` = top of pristine blank, `-thickness` = cut through).
    pub z: Vec<f64>,
    pub keepouts: Vec<Keepout>,
    pub rapid_crashes: Vec<RapidCrash>,
    pub collisions: Vec<Collision>,
    pub metrics: MotionMetrics,
    /// Current simulated tool position across operations.
    pub pos: Option<[f64; 3]>,
}

impl StockSim {
    /// Create a pristine rectangular stock centered at `(0, 0)` with top at `z = 0`.
    pub fn new(size: [f64; 3], cell: f64) -> Self {
        assert!(
            cell > 0.0 && cell <= 0.050_001,
            "simulator cell must be <= 0.05 mm per spec, got {cell}"
        );
        let bounds = Bounds::new(
            P2::new(-size[0] / 2.0, -size[1] / 2.0),
            P2::new(size[0] / 2.0, size[1] / 2.0),
        );
        Self::on_bounds(bounds, size[2], cell)
    }

    /// Create a pristine stock over explicit XY `bounds` (useful for high-res ROI windows).
    pub fn on_bounds(bounds: Bounds, thickness: f64, cell: f64) -> Self {
        let nx = ((bounds.width() / cell).ceil() as usize).max(2);
        let ny = ((bounds.height() / cell).ceil() as usize).max(2);
        StockSim {
            bounds,
            thickness,
            cell,
            nx,
            ny,
            z: vec![0.0; nx * ny],
            keepouts: Vec::new(),
            rapid_crashes: Vec::new(),
            collisions: Vec::new(),
            metrics: MotionMetrics {
                min_feed: f64::INFINITY,
                ..MotionMetrics::default()
            },
            pos: None,
        }
    }

    pub fn add_keepout(&mut self, k: Keepout) {
        self.keepouts.push(k);
    }

    #[inline]
    pub fn cell_xy(&self, i: usize, j: usize) -> (f64, f64) {
        (
            self.bounds.min.x + (i as f64 + 0.5) * self.cell,
            self.bounds.min.y + (j as f64 + 0.5) * self.cell,
        )
    }

    #[inline]
    pub fn height_at(&self, x: f64, y: f64) -> Option<f64> {
        let fx = (x - self.bounds.min.x) / self.cell;
        let fy = (y - self.bounds.min.y) / self.cell;
        if fx < 0.0 || fy < 0.0 {
            return None;
        }
        let i = fx.floor() as usize;
        let j = fy.floor() as usize;
        if i >= self.nx || j >= self.ny {
            return None;
        }
        Some(self.z[j * self.nx + i])
    }

    fn idx_range_x(&self, x0: f64, x1: f64) -> (usize, usize) {
        let lo = ((x0 - self.bounds.min.x) / self.cell).floor().max(0.0) as usize;
        let hi = ((x1 - self.bounds.min.x) / self.cell).ceil().max(0.0) as usize;
        (lo.min(self.nx), hi.min(self.nx))
    }

    fn idx_range_y(&self, y0: f64, y1: f64) -> (usize, usize) {
        let lo = ((y0 - self.bounds.min.y) / self.cell).floor().max(0.0) as usize;
        let hi = ((y1 - self.bounds.min.y) / self.cell).ceil().max(0.0) as usize;
        (lo.min(self.ny), hi.min(self.ny))
    }

    /// Run an entire operation through the simulator with the given tool envelope.
    pub fn run_op(&mut self, op: &Operation, env: &ToolEnvelope) {
        let mut op_started = false;
        let mut prev_was_cut = false;
        for (seg_idx, seg) in op.segments.iter().enumerate() {
            let to = seg.to();
            // Envelope travel bounds check (Carvera C1: 360 x 240 x 135 mm centered around stock).
            if to[0].abs() > CARVERA_X_MAX / 2.0
                || to[1].abs() > CARVERA_Y_MAX / 2.0
                || to[2] < -CARVERA_Z_TRAVEL
                || to[2] > CARVERA_Z_TRAVEL
            {
                self.metrics.out_of_envelope_moves += 1;
            }
            match seg {
                Segment::Rapid { to } => {
                    if let Some(from) = self.pos {
                        let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
                        let dz = to[2] - from[2];
                        let len = (dxy * dxy + dz * dz).sqrt();
                        self.metrics.rapid_mm += len;
                        self.metrics.rapid_z_mm += dz.abs();
                        if from[2] < -1e-4 && to[2] >= op.settings.safe_z - 1e-3 {
                            self.metrics.retract_count += 1;
                        }
                        // Origin detour check: rapid lands at (0,0) when previous move wasn't near (0,0)
                        // and next move isn't near (0,0).
                        if to[0].hypot(to[1]) <= 0.05 && from[0].hypot(from[1]) > 3.0 {
                            let next_near_origin = op
                                .segments
                                .get(seg_idx + 1)
                                .is_some_and(|n| n.to()[0].hypot(n.to()[1]) <= 3.0);
                            if !next_near_origin {
                                self.metrics.origin_detour_count += 1;
                            }
                        }
                        self.check_rapid(&op.id, from, *to, env);
                    } else if !op_started {
                        // First move of op: check if it needlessly went to (0,0) before going elsewhere.
                        if to[0].hypot(to[1]) <= 0.05 {
                            let next_near_origin = op
                                .segments
                                .get(seg_idx + 1)
                                .is_some_and(|n| n.to()[0].hypot(n.to()[1]) <= 3.0);
                            if !next_near_origin && op.segments.len() > 1 {
                                self.metrics.origin_detour_count += 1;
                            }
                        }
                    }
                    self.pos = Some(*to);
                    op_started = true;
                    prev_was_cut = false;
                }
                Segment::Feed { to, feed, .. } => {
                    if *feed > 0.0 {
                        self.metrics.min_feed = self.metrics.min_feed.min(*feed);
                        self.metrics.max_feed = self.metrics.max_feed.max(*feed);
                    }
                    if let Some(from) = self.pos {
                        let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
                        let dz = to[2] - from[2];
                        // Vertical plunge into solid material check
                        if dxy <= 1e-4 && dz < -0.05 {
                            if let Some(h) = self.height_at(to[0], to[1]) {
                                if to[2] < h - 0.05 && from[2] > to[2] {
                                    self.metrics.vertical_plunges_in_material += 1;
                                }
                            }
                        }
                        // Moves emitted at plunge feed rate (e.g. helical entry descent and its
                        // bottom floor-cleanup turn) are entry moves, not normal cutting passes.
                        let is_entry_feed = op.settings.plunge < op.settings.feed - 1e-6
                            && *feed <= op.settings.plunge + 1e-6;
                        let is_non_entry = prev_was_cut && !is_entry_feed;
                        self.sweep_linear(&op.id, from, *to, env, is_non_entry, *feed);
                    }
                    self.pos = Some(*to);
                    op_started = true;
                    prev_was_cut = true;
                }
                Segment::Arc { to, arc, feed } => {
                    let arc_feed = feed.unwrap_or(op.settings.feed);
                    if arc_feed > 0.0 {
                        self.metrics.min_feed = self.metrics.min_feed.min(arc_feed);
                        self.metrics.max_feed = self.metrics.max_feed.max(arc_feed);
                    }
                    if let Some(from) = self.pos {
                        let chords = chord_arc(from, *to, arc.center, arc.clockwise, 0.005);
                        let mut p = from;
                        for q in chords {
                            self.sweep_linear(&op.id, p, q, env, prev_was_cut, arc_feed);
                            p = q;
                            prev_was_cut = true;
                        }
                    }
                    self.pos = Some(*to);
                    op_started = true;
                    prev_was_cut = true;
                }
            }
        }
        // Per `vendor/solidcraft-cam/post/src/program.rs` and `crates/engine/src/cmd/cam/sim.rs`:
        // the post-processor always emits a vertical lift to `retract_z` at the end of every
        // operation before the next operation's opening rapid runs.
        if let Some(p) = self.pos {
            let rz = op.settings.retract_z.max(op.settings.safe_z);
            if p[2] < rz - 1e-4 {
                self.metrics.rapid_mm += rz - p[2];
                self.metrics.rapid_z_mm += rz - p[2];
                self.pos = Some([p[0], p[1], rz]);
            }
        }
    }

    /// Run all operations of a `Toolpath`.
    pub fn run_job(&mut self, job: &Toolpath) {
        for op in &job.operations {
            let tool = job
                .tool(&op.tool)
                .unwrap_or_else(|| panic!("op {} references unknown tool {}", op.id, op.tool));
            let env = ToolEnvelope::from_tool(tool);
            self.run_op(op, &env);
        }
    }

    fn check_rapid(&mut self, op_id: &str, from: [f64; 3], to: [f64; 3], env: &ToolEnvelope) {
        let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
        let dz = to[2] - from[2];
        // Pure vertical upward retract is always allowed.
        if dxy <= 1e-4 && dz >= -1e-6 {
            return;
        }
        // Check keepouts along rapid
        self.check_keepouts_segment(op_id, from, to, env);

        let min_z = from[2].min(to[2]);
        // Fast reject: if entire rapid stays safely above pristine stock top (z=0).
        if min_z > 0.05 {
            return;
        }
        let r = env.tool.radius();
        let (ix0, ix1) = self.idx_range_x(from[0].min(to[0]) - r, from[0].max(to[0]) + r);
        let (iy0, iy1) = self.idx_range_y(from[1].min(to[1]) - r, from[1].max(to[1]) + r);
        let dx = to[0] - from[0];
        let dy = to[1] - from[1];
        let len2 = dx * dx + dy * dy;
        let mut worst_pen = 0.0_f64;
        let mut worst_at = [0.0, 0.0];
        for j in iy0..iy1 {
            let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
            let row = j * self.nx;
            for i in ix0..ix1 {
                let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                let t = if len2 > 1e-12 {
                    (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let qx = from[0] + t * dx;
                let qy = from[1] + t * dy;
                let qz = from[2] + t * dz;
                let d = (cx - qx).hypot(cy - qy);
                if let Some(rise) = env.cut_rise(d) {
                    let tool_z = qz + rise;
                    let stock_z = self.z[row + i];
                    let pen = stock_z - tool_z;
                    if pen > 0.05 && pen > worst_pen {
                        worst_pen = pen;
                        worst_at = [cx, cy];
                    }
                }
            }
        }
        if worst_pen > 0.05 {
            self.rapid_crashes.push(RapidCrash {
                op_id: op_id.to_string(),
                from,
                to,
                at: worst_at,
                depth_in_stock_mm: worst_pen,
            });
        }
    }

    fn check_keepouts_segment(&mut self, op_id: &str, from: [f64; 3], to: [f64; 3], env: &ToolEnvelope) {
        if self.keepouts.is_empty() {
            return;
        }
        let len = ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2)).sqrt();
        let steps = ((len / 0.25).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = from[0] + t * (to[0] - from[0]);
            let y = from[1] + t * (to[1] - from[1]);
            let z = from[2] + t * (to[2] - from[2]);
            for k in &self.keepouts {
                let d = k.dist_xy(x, y);
                let ktop = k.top_z();
                // Check cutter, shank, holder
                let r_active = if z + env.stickout < ktop {
                    env.holder_radius
                } else if z + env.tool.flute_length < ktop {
                    env.shank_radius
                } else if z < ktop {
                    env.tool.radius()
                } else {
                    continue;
                };
                if d < r_active - 0.01 {
                    self.collisions.push(Collision {
                        op_id: op_id.to_string(),
                        part: "keepout",
                        at: [x, y, z],
                        penetration_mm: r_active - d,
                        detail: format!("hit keepout {} (top z={ktop:.2})", k.name()),
                    });
                    return;
                }
            }
        }
    }

    fn sweep_linear(
        &mut self,
        op_id: &str,
        from: [f64; 3],
        to: [f64; 3],
        env: &ToolEnvelope,
        is_non_entry: bool,
        seg_feed: f64,
    ) {
        let dx = to[0] - from[0];
        let dy = to[1] - from[1];
        let dz = to[2] - from[2];
        let len_xy = dx.hypot(dy);
        let len3 = (len_xy * len_xy + dz * dz).sqrt();
        if len3 <= 1e-12 {
            return;
        }

        self.check_keepouts_segment(op_id, from, to, env);

        // Estimate leading-edge radial engagement before modifying stock (for horizontal cutting moves)
        if len_xy > 0.15 && (from[2] < -0.02 || to[2] < -0.02) && dz.abs() < 0.05 {
            let ux = dx / len_xy;
            let uy = dy / len_xy;
            let mx = 0.5 * (from[0] + to[0]);
            let my = 0.5 * (from[1] + to[1]);
            let mz = 0.5 * (from[2] + to[2]);
            let r_probe = env.tool.radius() * 0.92;
            let n_ang = 17usize;
            let mut hit_count = 0usize;
            for k in 0..n_ang {
                let theta = -PI / 2.0 + PI * (k as f64 / (n_ang - 1) as f64);
                let cos_t = theta.cos();
                let sin_t = theta.sin();
                let rx = ux * cos_t - uy * sin_t;
                let ry = ux * sin_t + uy * cos_t;
                if let Some(h) = self.height_at(mx + rx * r_probe, my + ry * r_probe) {
                    if h > mz + 0.02 {
                        hit_count += 1;
                    }
                }
            }
            // Convert wetted arc fraction of 180° semicircle to ae/D = (1 - cos(arc))/2 approx via angular span
            let frac = hit_count as f64 / n_ang as f64;
            if frac > self.metrics.peak_radial_engagement {
                self.metrics.peak_radial_engagement = frac;
            }
            if is_non_entry && frac > self.metrics.non_entry_peak_engagement {
                self.metrics.non_entry_peak_engagement = frac;
                self.metrics.non_entry_peak_at = Some([mx, my, mz]);
                self.metrics.non_entry_peak_feed = seg_feed;
            }
        }

        let r = env.tool.radius();
        let check_shank = from[2].min(to[2]) + env.tool.flute_length < -0.05;
        let check_holder = from[2].min(to[2]) + env.stickout < -0.05;
        let sweep_r = if check_holder {
            r.max(env.holder_radius)
        } else if check_shank {
            r.max(env.shank_radius)
        } else {
            r
        };

        let (ix0, ix1) = self.idx_range_x(from[0].min(to[0]) - sweep_r, from[0].max(to[0]) + sweep_r);
        let (iy0, iy1) = self.idx_range_y(from[1].min(to[1]) - sweep_r, from[1].max(to[1]) + sweep_r);
        let len2 = dx * dx + dy * dy;
        let is_flat_z = dz.abs() <= 1e-9;
        let floor_limit = -self.thickness;
        let mut removed_vol = 0.0_f64;
        let cell_area = self.cell * self.cell;

        let mut worst_shank = 0.0_f64;
        let mut worst_shank_at = [0.0; 3];
        let mut worst_holder = 0.0_f64;
        let mut worst_holder_at = [0.0; 3];

        for j in iy0..iy1 {
            let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
            let row = j * self.nx;
            for i in ix0..ix1 {
                let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                let t0 = if len2 > 1e-12 {
                    (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let qx = from[0] + t0 * dx;
                let qy = from[1] + t0 * dy;
                let d_perp = (cx - qx).hypot(cy - qy);
                if d_perp > sweep_r + 1e-9 {
                    continue;
                }

                // Compute minimum cutting surface Z reached at (cx, cy) along the segment
                let mut z_cut = f64::INFINITY;
                let z_tip_at_t0 = from[2] + t0 * dz;
                if d_perp <= r + 1e-9 {
                    if is_flat_z || len2 <= 1e-12 {
                        let z_tip = if len2 <= 1e-12 { from[2].min(to[2]) } else { from[2] };
                        if let Some(rise) = env.cut_rise(d_perp) {
                            z_cut = z_tip + rise;
                        }
                    } else {
                        // Sloped move: evaluate exact envelope over the chord intersection with circle r
                        let half_chord = (r * r - d_perp * d_perp).max(0.0).sqrt();
                        let dt = half_chord / len_xy;
                        let ta = (t0 - dt).clamp(0.0, 1.0);
                        let tb = (t0 + dt).clamp(0.0, 1.0);
                        if env.tool.kind == ToolType::Flat {
                            // For a flat cutter, lowest Z is simply at the lower endpoint of [ta, tb].
                            z_cut = (from[2] + ta * dz).min(from[2] + tb * dz);
                        } else {
                            for k in 0..=4 {
                                let tk = ta + (tb - ta) * (k as f64 / 4.0);
                                let px = from[0] + tk * dx;
                                let py = from[1] + tk * dy;
                                let d = (cx - px).hypot(cy - py);
                                if let Some(rise) = env.cut_rise(d) {
                                    z_cut = z_cut.min(from[2] + tk * dz + rise);
                                }
                            }
                        }
                    }
                }

                let cur_z = self.z[row + i];
                // Check shank & holder against pre-cut stock (above the flute zone)
                if check_shank && d_perp <= env.shank_radius - 0.02 {
                    let shank_bot = z_tip_at_t0 + env.tool.flute_length;
                    let pen = cur_z - shank_bot;
                    if pen > 0.05 && d_perp > r - 0.01 && pen > worst_shank {
                        // Only if stock isn't being cut by flutes right now
                        worst_shank = pen;
                        worst_shank_at = [cx, cy, z_tip_at_t0];
                    } else if pen > 0.05 && cur_z > shank_bot + 0.05 && z_cut > cur_z - 0.01 && pen > worst_shank {
                        worst_shank = pen;
                        worst_shank_at = [cx, cy, z_tip_at_t0];
                    }
                }
                if check_holder && d_perp <= env.holder_radius - 0.02 {
                    let holder_bot = z_tip_at_t0 + env.stickout;
                    let pen = cur_z - holder_bot;
                    if pen > 0.05 && pen > worst_holder {
                        worst_holder = pen;
                        worst_holder_at = [cx, cy, z_tip_at_t0];
                    }
                }

                if z_cut < cur_z {
                    let new_z = z_cut.max(floor_limit);
                    if new_z < cur_z {
                        removed_vol += (cur_z - new_z) * cell_area;
                        self.z[row + i] = new_z;
                    }
                }
            }
        }

        if worst_shank > 0.05 {
            self.collisions.push(Collision {
                op_id: op_id.to_string(),
                part: "shank",
                at: worst_shank_at,
                penetration_mm: worst_shank,
                detail: format!("shank rubbed uncut wall by {worst_shank:.3} mm"),
            });
        }
        if worst_holder > 0.05 {
            self.collisions.push(Collision {
                op_id: op_id.to_string(),
                part: "holder",
                at: worst_holder_at,
                penetration_mm: worst_holder,
                detail: format!("holder collided with stock by {worst_holder:.3} mm"),
            });
        }

        if removed_vol > 1e-4 {
            self.metrics.cut_engaged_mm += len3;
        } else if from[2] < 0.05 || to[2] < 0.05 {
            self.metrics.cut_air_mm += len3;
        }
    }

    /// Check gouges against an analytical target solid `target_z(x, y) -> Option<f64>`.
    /// Cells where `target_z` returns `None` are waste/air and cannot be gouged.
    /// `wall_margin`: ignore cells closer than this to a vertical wall discontinuity if handled via `target_z`.
    pub fn check_gouge(
        &self,
        gouge_tol: f64,
        target_z: impl Fn(f64, f64) -> Option<f64>,
    ) -> GougeReport {
        let mut max_gouge = 0.0_f64;
        let mut gouge_cells = 0usize;
        let mut worst_at = None;
        for j in 0..self.ny {
            let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
            let row = j * self.nx;
            for i in 0..self.nx {
                let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                if let Some(zt) = target_z(cx, cy) {
                    let g = zt - self.z[row + i];
                    if g > gouge_tol {
                        gouge_cells += 1;
                        if g > max_gouge {
                            max_gouge = g;
                            worst_at = Some([cx, cy]);
                        }
                    }
                }
            }
        }
        GougeReport {
            max_gouge_mm: max_gouge,
            gouge_cells,
            gouge_area_mm2: gouge_cells as f64 * self.cell * self.cell,
            worst_at,
        }
    }

    /// Check remaining stock in a region the op claims to have finished.
    /// `expected_z(x, y)` returns `Some(z_floor)` for cells that SHOULD have been cut to `<= z_floor + tol`.
    pub fn check_remaining(
        &self,
        stock_tol: f64,
        expected_z: impl Fn(f64, f64) -> Option<f64>,
    ) -> RemainingReport {
        let mut diffs: Vec<f64> = Vec::new();
        let mut max_rem = 0.0_f64;
        let mut excess_cells = 0usize;
        let mut worst_at = None;
        for j in 0..self.ny {
            let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
            let row = j * self.nx;
            for i in 0..self.nx {
                let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                if let Some(ze) = expected_z(cx, cy) {
                    let rem = (self.z[row + i] - ze).max(0.0);
                    diffs.push(rem);
                    if rem > stock_tol {
                        excess_cells += 1;
                    }
                    if rem > max_rem {
                        max_rem = rem;
                        worst_at = Some([cx, cy]);
                    }
                }
            }
        }
        diffs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let p95 = if diffs.is_empty() {
            0.0
        } else {
            diffs[((diffs.len() - 1) as f64 * 0.95).round() as usize]
        };
        RemainingReport {
            max_remaining_mm: max_rem,
            p95_remaining_mm: p95,
            excess_cells,
            total_checked_cells: diffs.len(),
            worst_at,
        }
    }

    /// Assert standard safety invariants: zero rapid crashes, zero shank/holder/keepout collisions,
    /// zero out-of-envelope moves.
    pub fn assert_safe(&self, label: &str) {
        assert!(
            self.rapid_crashes.is_empty(),
            "{label}: {} rapid crash(es) through stock! First: {:?}",
            self.rapid_crashes.len(),
            self.rapid_crashes.first()
        );
        assert!(
            self.collisions.is_empty(),
            "{label}: {} shank/holder/keepout collision(s)! First: {:?}",
            self.collisions.len(),
            self.collisions.first()
        );
        assert_eq!(
            self.metrics.out_of_envelope_moves, 0,
            "{label}: {} moves exceeded Carvera C1 travel envelope",
            self.metrics.out_of_envelope_moves
        );
    }
}

/// Subdivide a circular/helical XY arc into linear chords within `tol` mm.
pub fn chord_arc(
    from: [f64; 3],
    to: [f64; 3],
    center: [f64; 2],
    clockwise: bool,
    tol: f64,
) -> Vec<[f64; 3]> {
    let r = (from[0] - center[0]).hypot(from[1] - center[1]);
    if r < 1e-6 {
        return vec![to];
    }
    let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
    let a1 = (to[1] - center[1]).atan2(to[0] - center[0]);
    let mut sweep = a1 - a0;
    if clockwise {
        while sweep >= -1e-9 {
            sweep -= 2.0 * PI;
        }
    } else {
        while sweep <= 1e-9 {
            sweep += 2.0 * PI;
        }
    }
    let step = if tol < r {
        2.0 * (1.0 - tol / r).clamp(-1.0, 1.0).acos()
    } else {
        PI / 4.0
    };
    let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(4, 720);
    let mut out = Vec::with_capacity(n);
    for i in 1..=n {
        let frac = i as f64 / n as f64;
        let ang = a0 + sweep * frac;
        let x = center[0] + r * ang.cos();
        let y = center[1] + r * ang.sin();
        let z = from[2] + (to[2] - from[2]) * frac;
        out.push([x, y, z]);
    }
    if let Some(last) = out.last_mut() {
        *last = to;
    }
    out
}

// ---------------------------------------------------------------------------
// Geometry builders for programmatic test designs (no external CAD files)
// ---------------------------------------------------------------------------

/// Build a closed CCW circle polyline centred at `c` with radius `r` and `n` segments.
pub fn circle_loop(c: P2, r: f64, n: usize) -> Vec<P2> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * (i as f64 / n as f64);
            P2::new(c.x + r * a.cos(), c.y + r * a.sin())
        })
        .collect()
}

/// Build a closed CCW rounded rectangle centered at `c` with full dimensions `(w, h)` and corner radius `r`.
pub fn rounded_rect_loop(c: P2, w: f64, h: f64, r: f64, arc_segs: usize) -> Vec<P2> {
    let r = r.min(w / 2.0 - 1e-3).min(h / 2.0 - 1e-3).max(0.0);
    if r <= 1e-6 {
        let hw = w / 2.0;
        let hh = h / 2.0;
        return vec![
            P2::new(c.x - hw, c.y - hh),
            P2::new(c.x + hw, c.y - hh),
            P2::new(c.x + hw, c.y + hh),
            P2::new(c.x - hw, c.y + hh),
        ];
    }
    let hw = w / 2.0 - r;
    let hh = h / 2.0 - r;
    let corners = [
        (P2::new(c.x + hw, c.y - hh), -PI / 2.0, 0.0),
        (P2::new(c.x + hw, c.y + hh), 0.0, PI / 2.0),
        (P2::new(c.x - hw, c.y + hh), PI / 2.0, PI),
        (P2::new(c.x - hw, c.y - hh), PI, 1.5 * PI),
    ];
    let mut pts = Vec::with_capacity(4 * (arc_segs + 1));
    for (cc, a0, a1) in corners {
        for k in 0..=arc_segs {
            let a = a0 + (a1 - a0) * (k as f64 / arc_segs as f64);
            pts.push(P2::new(cc.x + r * a.cos(), cc.y + r * a.sin()));
        }
    }
    pts
}

/// Build a rectangle `Region` centered at `c` of width `w` and height `h`.
pub fn rect_region(c: P2, w: f64, h: f64) -> Region {
    Region::rect(Bounds::new(
        P2::new(c.x - w / 2.0, c.y - h / 2.0),
        P2::new(c.x + w / 2.0, c.y + h / 2.0),
    ))
}

/// Minimum distance from point `p` to the boundary edges of a closed polygon `poly`.
pub fn dist_to_polygon_boundary(p: P2, poly: &[P2]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        best = best.min(cam_core::geom::point_segment_distance(p, a, b));
    }
    best
}

/// Signed distance to a closed polygon: positive inside, negative outside.
pub fn signed_dist_polygon(p: P2, poly: &[P2]) -> f64 {
    let d = dist_to_polygon_boundary(p, poly);
    match point_in_polygon(p, poly) {
        InOut::Inside => d,
        InOut::Boundary => 0.0,
        InOut::Outside => -d,
    }
}

/// Standard Carvera tools matching Austin's rack.
pub fn tool_t1_o_flute_3175() -> Tool {
    let mut t = Tool::new("T1", ToolType::Flat, 3.175);
    t.flutes = 1;
    t.flute_length = 17.0;
    t.shank = Some(3.175);
    t.rpm = 12_000.0;
    t
}

pub fn tool_flat(id: &str, dia: f64, flutes: u32, flute_len: f64) -> Tool {
    let mut t = Tool::new(id, ToolType::Flat, dia);
    t.flutes = flutes;
    t.flute_length = flute_len;
    t.shank = Some(dia.max(3.175));
    t.rpm = 12_000.0;
    t
}

pub fn tool_ball(id: &str, dia: f64) -> Tool {
    let mut t = Tool::new(id, ToolType::Ball, dia);
    t.flutes = 2;
    t.flute_length = 16.0;
    t.shank = Some(dia.max(3.175));
    t.rpm = 12_000.0;
    t
}

pub fn tool_bull(id: &str, dia: f64, corner_r: f64) -> Tool {
    let mut t = Tool::new(id, ToolType::Bull, dia);
    t.flutes = 2;
    t.flute_length = 16.0;
    t.shank = Some(dia.max(3.175));
    t.corner_radius = Some(corner_r);
    t.rpm = 12_000.0;
    t
}

pub fn tool_drill(id: &str, dia: f64, flute_len: f64) -> Tool {
    let mut t = Tool::new(id, ToolType::Drill, dia);
    t.flutes = 2;
    t.flute_length = flute_len;
    t.shank = Some(dia);
    t.rpm = 8_000.0;
    t
}

/// Austin's T6 chamfer mill: Ø6.0 mm 90° included angle, 0.20 mm tip flat (`tip_radius = 0.10 mm`).
pub fn tool_t6_chamfer_90() -> Tool {
    let mut t = Tool::cone("T6", 6.0, 90.0, 0.20);
    t.flutes = 2;
    t.flute_length = 12.0;
    t.shank = Some(6.0);
    t.rpm = 10_000.0;
    t
}

pub fn tool_cone(id: &str, dia: f64, angle_deg: f64, tip_dia: f64) -> Tool {
    let mut t = Tool::cone(id, dia, angle_deg, tip_dia);
    t.flutes = 2;
    t.flute_length = 12.0;
    t.shank = Some(dia.max(3.175));
    t.rpm = 12_000.0;
    t
}

pub fn settings_alu() -> Settings {
    Settings {
        stepover: 1.4,
        stepdown: 1.5,
        feed: 800.0,
        plunge: 200.0,
        safe_z: 3.0,
        retract_z: 10.0,
        rpm: None,
        pin_feed: false,
    }
}

pub fn estimate_job(job: &Toolpath) -> Estimate {
    estimate::estimate(job)
}

// ======================= Multi-Band Z-Interval Dexel Simulator =======================

/// Subtract open interval `(cut_lo, cut_hi)` from a sorted disjoint list of solid Z intervals.
fn subtract_z_band(bands: &mut Vec<(f64, f64)>, cut_lo: f64, cut_hi: f64) -> f64 {
    if cut_hi <= cut_lo + 1e-9 || bands.is_empty() {
        return 0.0;
    }
    let mut removed = 0.0_f64;
    let mut out = Vec::with_capacity(bands.len() + 1);
    for &(lo, hi) in bands.iter() {
        if hi <= cut_lo + 1e-9 || lo >= cut_hi - 1e-9 {
            out.push((lo, hi));
        } else {
            let ov_lo = lo.max(cut_lo);
            let ov_hi = hi.min(cut_hi);
            removed += (ov_hi - ov_lo).max(0.0);
            if lo < cut_lo - 1e-6 {
                out.push((lo, cut_lo));
            }
            if hi > cut_hi + 1e-6 {
                out.push((cut_hi, hi));
            }
        }
    }
    *bands = out;
    removed
}

/// True if any solid Z interval overlaps `(z_lo, z_hi)` by more than `tol`.
fn overlaps_z_band(bands: &[(f64, f64)], z_lo: f64, z_hi: f64, tol: f64) -> f64 {
    let mut max_ov = 0.0_f64;
    for &(lo, hi) in bands {
        let ov = hi.min(z_hi) - lo.max(z_lo);
        if ov > tol && ov > max_ov {
            max_ov = ov;
        }
    }
    max_ov
}

/// Multi-band Z-interval dexel simulator supporting overhangs, radial O-ring grooves, dovetails,
/// T-slots, lollipop undercuts, slitting saws, and thread milling, with neck/arbor/shank collision
/// detection and side-cutter plunge guards.
pub struct DexelSim {
    pub bounds: Bounds,
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    pub cells: Vec<Vec<(f64, f64)>>,
    pub rapid_crashes: Vec<RapidCrash>,
    pub collisions: Vec<Collision>,
    pub side_cutter_plunges: usize,
    pub total_removed_mm3: f64,
    pub pos: Option<[f64; 3]>,
}

impl DexelSim {
    pub fn from_fn(
        bounds: Bounds,
        cell: f64,
        init: impl Fn(f64, f64) -> Vec<(f64, f64)>,
    ) -> Self {
        let nx = ((bounds.width() / cell).ceil() as usize).max(2);
        let ny = ((bounds.height() / cell).ceil() as usize).max(2);
        let mut cells = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            let y = bounds.min.y + (j as f64 + 0.5) * cell;
            for i in 0..nx {
                let x = bounds.min.x + (i as f64 + 0.5) * cell;
                cells.push(init(x, y));
            }
        }
        DexelSim {
            bounds,
            cell,
            nx,
            ny,
            cells,
            rapid_crashes: Vec::new(),
            collisions: Vec::new(),
            side_cutter_plunges: 0,
            total_removed_mm3: 0.0,
            pos: None,
        }
    }

    pub fn intervals_at(&self, x: f64, y: f64) -> &[(f64, f64)] {
        let fx = (x - self.bounds.min.x) / self.cell;
        let fy = (y - self.bounds.min.y) / self.cell;
        if fx < 0.0 || fy < 0.0 {
            return &[];
        }
        let i = fx.floor() as usize;
        let j = fy.floor() as usize;
        if i >= self.nx || j >= self.ny {
            return &[];
        }
        &self.cells[j * self.nx + i]
    }

    pub fn is_solid(&self, x: f64, y: f64, z: f64) -> bool {
        self.intervals_at(x, y)
            .iter()
            .any(|&(lo, hi)| z >= lo - 1e-6 && z <= hi + 1e-6)
    }

    fn idx_range_x(&self, x0: f64, x1: f64) -> (usize, usize) {
        let lo = ((x0 - self.bounds.min.x) / self.cell).floor().max(0.0) as usize;
        let hi = ((x1 - self.bounds.min.x) / self.cell).ceil().max(0.0) as usize;
        (lo.min(self.nx), hi.min(self.nx))
    }

    fn idx_range_y(&self, y0: f64, y1: f64) -> (usize, usize) {
        let lo = ((y0 - self.bounds.min.y) / self.cell).floor().max(0.0) as usize;
        let hi = ((y1 - self.bounds.min.y) / self.cell).ceil().max(0.0) as usize;
        (lo.min(self.ny), hi.min(self.ny))
    }

    pub fn run_op(&mut self, op: &Operation, tool: &Tool) {
        let env = ToolEnvelope::from_tool(tool);
        for seg in &op.segments {
            match seg {
                Segment::Rapid { to } => {
                    if let Some(from) = self.pos {
                        self.check_rapid_dexel(&op.id, from, *to, &env);
                    }
                    self.pos = Some(*to);
                }
                Segment::Feed { to, .. } => {
                    if let Some(from) = self.pos {
                        self.sweep_dexel_linear(&op.id, from, *to, &env);
                    }
                    self.pos = Some(*to);
                }
                Segment::Arc { to, arc, .. } => {
                    if let Some(from) = self.pos {
                        let chords = chord_arc(from, *to, arc.center, arc.clockwise, 0.015);
                        let mut p = from;
                        for q in chords {
                            self.sweep_dexel_linear(&op.id, p, q, &env);
                            p = q;
                        }
                    }
                    self.pos = Some(*to);
                }
            }
        }
        // Post-op retract to retract_z vertically (matching post-processor semantics)
        if let Some(p) = self.pos {
            let rz = op.settings.retract_z.max(op.settings.safe_z);
            if p[2] < rz - 1e-4 {
                self.pos = Some([p[0], p[1], rz]);
            }
        }
    }

    fn check_rapid_dexel(&mut self, op_id: &str, from: [f64; 3], to: [f64; 3], env: &ToolEnvelope) {
        let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
        let dz = to[2] - from[2];
        // Pure upward retract is allowed ONLY if no overhang sits above the cutting head!
        let r = env.tool.radius();
        let steps = ((dxy.hypot(dz) / (self.cell * 1.5)).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let px = from[0] + t * (to[0] - from[0]);
            let py = from[1] + t * (to[1] - from[1]);
            let pz = from[2] + t * dz;
            if pz > 0.05 {
                continue;
            }
            let (ix0, ix1) = self.idx_range_x(px - r, px + r);
            let (iy0, iy1) = self.idx_range_y(py - r, py + r);
            for j in iy0..iy1 {
                let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
                for i in ix0..ix1 {
                    let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                    let d = (cx - px).hypot(cy - py);
                    if let Some((lo, hi)) = env.cut_band(d, pz) {
                        let ov = overlaps_z_band(&self.cells[j * self.nx + i], lo, hi, 0.05);
                        if ov > 0.05 {
                            self.rapid_crashes.push(RapidCrash {
                                op_id: op_id.to_string(),
                                from,
                                to,
                                at: [cx, cy],
                                depth_in_stock_mm: ov,
                            });
                            return;
                        }
                    }
                }
            }
        }
    }

    fn sweep_dexel_linear(&mut self, op_id: &str, from: [f64; 3], to: [f64; 3], env: &ToolEnvelope) {
        let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
        let dz = to[2] - from[2];
        let len3 = dxy.hypot(dz);
        if len3 <= 1e-12 {
            return;
        }
        let r = env.tool.radius();
        let is_side_plunge = env.tool.is_side_cutter() && dxy <= 1e-3 && dz < -0.05;
        let head_top_off = match env.tool.kind {
            ToolType::Lollipop => env.tool.diameter,
            ToolType::SlotCutter | ToolType::Dovetail | ToolType::SlittingSaw | ToolType::TSlot => {
                env.tool.cut_thickness.unwrap_or(1.0)
            }
            ToolType::ThreadMill => env.tool.diameter,
            _ => env.tool.flute_length,
        };
        let neck_r = match env.tool.kind {
            ToolType::SlittingSaw => env.tool.arbor_diameter.unwrap_or(env.shank_radius * 2.0) / 2.0,
            _ => env.tool.neck_diameter.unwrap_or(env.shank_radius * 2.0) / 2.0,
        };
        let neck_len = env.tool.neck_length.unwrap_or(env.tool.flute_length);
        let check_r = r.max(neck_r);

        let step_dist = (self.cell * 0.75).max(0.05);
        let steps = ((len3 / step_dist).ceil() as usize).max(1);
        let cell_area = self.cell * self.cell;
        let mut plunge_hit = false;
        let mut neck_hit: Option<([f64; 3], f64, &'static str)> = None;

        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let px = from[0] + t * (to[0] - from[0]);
            let py = from[1] + t * (to[1] - from[1]);
            let pz = from[2] + t * dz;

            let (ix0, ix1) = self.idx_range_x(px - check_r, px + check_r);
            let (iy0, iy1) = self.idx_range_y(py - check_r, py + check_r);
            let neck_lo = pz + head_top_off + 0.03;
            let neck_hi = pz + neck_len;

            for j in iy0..iy1 {
                let cy = self.bounds.min.y + (j as f64 + 0.5) * self.cell;
                let row = j * self.nx;
                for i in ix0..ix1 {
                    let cx = self.bounds.min.x + (i as f64 + 0.5) * self.cell;
                    let d = (cx - px).hypot(cy - py);
                    let bands = &mut self.cells[row + i];
                    if bands.is_empty() {
                        continue;
                    }
                    // Check neck / arbor collision ABOVE cutting head before subtracting
                    if neck_hit.is_none()
                        && d <= neck_r - 0.03
                        && neck_lo < 0.0
                        && neck_hi > neck_lo
                    {
                        let ov = overlaps_z_band(bands, neck_lo, neck_hi, 0.03);
                        if ov > 0.03 {
                            let part = if env.tool.kind == ToolType::SlittingSaw {
                                "arbor"
                            } else {
                                "neck"
                            };
                            neck_hit = Some(([cx, cy, neck_lo], ov, part));
                        }
                    }
                    // Subtract cutting head band
                    if d <= r + 1e-9 {
                        if let Some((lo, hi)) = env.cut_band(d, pz) {
                            let rem = subtract_z_band(bands, lo, hi);
                            if rem > 0.0 {
                                self.total_removed_mm3 += rem * cell_area;
                                if is_side_plunge && rem > 0.05 {
                                    plunge_hit = true;
                                }
                            }
                        }
                    }
                }
            }
        }

        if plunge_hit {
            self.side_cutter_plunges += 1;
        }
        if let Some((at, pen, part)) = neck_hit {
            self.collisions.push(Collision {
                op_id: op_id.to_string(),
                part,
                at,
                penetration_mm: pen,
                detail: format!("{part} collided with overhanging solid by {pen:.3} mm"),
            });
        }
    }

    pub fn assert_safe(&self, label: &str) {
        assert!(
            self.rapid_crashes.is_empty(),
            "{label}: {} rapid crash(es) in dexel sim, first: {:?}",
            self.rapid_crashes.len(),
            self.rapid_crashes.first()
        );
        assert!(
            self.collisions.is_empty(),
            "{label}: {} neck/arbor/shank collision(s) in dexel sim, first: {:?}",
            self.collisions.len(),
            self.collisions.first()
        );
        assert_eq!(
            self.side_cutter_plunges, 0,
            "{label}: side cutter plunged vertically into solid {} time(s)!",
            self.side_cutter_plunges
        );
    }
}
