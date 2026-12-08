//! Undercut & side-cutting operations:
//! - Radial O-ring grooves (external & internal, e.g. Harvey 970393 slotting cutter)
//! - Face dovetail retention grooves (AS568 dovetail O-ring glands)
//! - Linear dovetail slide grooves (open-end axial entry)
//! - Lollipop / spherical undercut back-chamfers beneath overhanging lips
//! - Slitting / cutoff saw horizontal side slits (with arbor clearance verification)
//! - T-slot / keyseat undercuts (open-end axial entry)
//!
//! ## Safety invariants enforced here
//! 1. **No vertical plunge into solid material** for side-cutting tools (`SlotCutter`, `Dovetail`,
//!    `SlittingSaw`, `TSlot`): vertical descent is permitted ONLY in open air or a verified
//!    pre-cleared cavity/bore, followed by radial/axial engagement and radial/axial retraction
//!    back to open air BEFORE lifting in Z.
//! 2. **Neck / arbor radial clearance**: every undercut verifies that the radial depth never
//!    exceeds `(diameter - neck_diameter)/2 - clearance` (or `(diameter - arbor_diameter)/2 -
//!    clearance` for slitting saws) and that `|z_bottom| <= neck_length`.

use std::f64::consts::PI;

use crate::direction::{CutMode, CutSense, DirectionPolicy, DirectionReport};
use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::finish_with;
use crate::tool::{Settings, Tool, ToolType};

/// Which radial side of a cylindrical wall a radial groove cuts into.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrooveSide {
    /// External groove on the OD of a cylindrical boss (`groove_diameter < wall_diameter`).
    External,
    /// Internal groove inside a cylindrical bore (`groove_diameter > wall_diameter`).
    Internal,
}

/// Request for a circular radial O-ring / retaining-ring groove cut by a slotting cutter.
#[derive(Clone, Debug)]
pub struct RadialGrooveRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    pub center: P2,
    pub side: GrooveSide,
    /// Boss OD (for `External`) or pre-bored hole ID (for `Internal`), mm.
    pub wall_diameter: f64,
    /// Target groove root diameter (`< wall_diameter` for `External`, `> wall_diameter` for `Internal`), mm.
    pub groove_diameter: f64,
    /// Upper face of the groove, mm in stock frame (negative).
    pub z_top: f64,
    /// Lower face of the groove, mm in stock frame (negative, `< z_top`).
    pub z_bottom: f64,
    /// Optional radial depth per pass, mm. `None` cuts in one radial pass (or uses `settings.stepover`).
    pub radial_step: Option<f64>,
    /// Minimum required radial clearance between neck/arbor and overhanging wall, mm (default 0.25).
    pub neck_clearance_mm: f64,
    /// Caller confirmation that the approach zone (outside air or open bore) is clear of solid
    /// stock. Setting `false` causes the planner to refuse the cut rather than plunge a side cutter.
    pub open_air_entry: bool,
    pub policy: DirectionPolicy,
}

impl<'a> RadialGrooveRequest<'a> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        center: P2,
        side: GrooveSide,
        wall_diameter: f64,
        groove_diameter: f64,
        z_top: f64,
        z_bottom: f64,
    ) -> Self {
        RadialGrooveRequest {
            id: id.into(),
            tool,
            settings,
            center,
            side,
            wall_diameter,
            groove_diameter,
            z_top,
            z_bottom,
            radial_step: None,
            neck_clearance_mm: 0.25,
            open_air_entry: true,
            policy: DirectionPolicy::default(),
        }
    }
}

/// Summary report for a radial groove operation.
#[derive(Clone, Debug, PartialEq)]
pub struct RadialGrooveReport {
    pub radial_depth_mm: f64,
    pub axial_width_mm: f64,
    pub z_levels: Vec<f64>,
    pub radial_passes: usize,
    pub neck_clearance_mm: f64,
}

/// Plan a circular radial O-ring groove (external boss or internal bore) using a slotting cutter.
pub fn plan_radial_groove(req: &RadialGrooveRequest<'_>) -> Result<(Operation, RadialGrooveReport)> {
    if req.id.trim().is_empty() {
        return Err(Error::config("radial_groove: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if !matches!(req.tool.kind, ToolType::SlotCutter | ToolType::TSlot | ToolType::SlittingSaw) {
        return Err(Error::config(format!(
            "{}: radial groove requires a side-cutting tool (slot_cutter/t_slot/slitting_saw), got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.open_air_entry {
        return Err(Error::config(format!(
            "{}: refusing vertical plunge with side cutter {} — radial groove requires open-air or \
             pre-cleared bore entry",
            req.id, req.tool.id
        )));
    }
    if !req.wall_diameter.is_finite()
        || !req.groove_diameter.is_finite()
        || req.wall_diameter <= 0.0
        || req.groove_diameter <= 0.0
    {
        return Err(Error::config(format!(
            "{}: wall_diameter ({}) and groove_diameter ({}) must be positive",
            req.id, req.wall_diameter, req.groove_diameter
        )));
    }
    match req.side {
        GrooveSide::External => {
            if req.groove_diameter >= req.wall_diameter {
                return Err(Error::config(format!(
                    "{}: external groove_diameter ({:.3}) must be smaller than boss wall_diameter ({:.3})",
                    req.id, req.groove_diameter, req.wall_diameter
                )));
            }
        }
        GrooveSide::Internal => {
            if req.groove_diameter <= req.wall_diameter {
                return Err(Error::config(format!(
                    "{}: internal groove_diameter ({:.3}) must exceed bore wall_diameter ({:.3})",
                    req.id, req.groove_diameter, req.wall_diameter
                )));
            }
            if req.tool.diameter >= req.wall_diameter - 0.50 {
                return Err(Error::config(format!(
                    "{}: cutter Ø{:.3} mm cannot enter bore Ø{:.3} mm with >= 0.5 mm clearance",
                    req.id, req.tool.diameter, req.wall_diameter
                )));
            }
        }
    }
    if !req.z_top.is_finite() || !req.z_bottom.is_finite() || req.z_bottom >= req.z_top || req.z_top > 0.0 {
        return Err(Error::config(format!(
            "{}: invalid groove Z span [{:.3}, {:.3}]",
            req.id, req.z_bottom, req.z_top
        )));
    }

    let cut_th = req.tool.cut_thickness.ok_or_else(|| {
        Error::config(format!("{}: tool {} is missing cut_thickness", req.id, req.tool.id))
    })?;
    let axial_width = req.z_top - req.z_bottom;
    if axial_width + 1e-6 < cut_th {
        return Err(Error::config(format!(
            "{}: groove axial width ({:.3} mm) is narrower than cutter thickness ({:.3} mm)",
            req.id, axial_width, cut_th
        )));
    }
    if let Some(reach) = req.tool.neck_length {
        if req.z_bottom.abs() > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: groove bottom Z ({:.3} mm) exceeds tool {} axial reach ({:.3} mm)",
                req.id, req.z_bottom, req.tool.id, reach
            )));
        }
    }

    let radial_depth = (req.wall_diameter - req.groove_diameter).abs() / 2.0;
    let max_reach = req.tool.max_radial_reach(req.neck_clearance_mm).ok_or_else(|| {
        Error::config(format!("{}: tool {} lacks neck/arbor diameter", req.id, req.tool.id))
    })?;
    if radial_depth > max_reach + 1e-6 {
        return Err(Error::config(format!(
            "{}: radial groove depth {:.3} mm exceeds tool {} neck/arbor clearance reach {:.3} mm \
             (clearance {:.3} mm)",
            req.id, radial_depth, req.tool.id, max_reach, req.neck_clearance_mm
        )));
    }
    let actual_neck_clearance =
        req.tool.max_radial_reach(0.0).unwrap_or(0.0) - radial_depth;

    // Build axial Z pass levels (cutter bottom Z) covering [z_bottom, z_top] exactly.
    let z_first = req.z_top - cut_th;
    let z_levels: Vec<f64> = if axial_width <= cut_th + 1e-6 {
        vec![req.z_bottom]
    } else {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n_z = ((axial_width - cut_th) / (0.85 * cut_th)).ceil().max(1.0) as usize + 1;
        let mut lvls = Vec::with_capacity(n_z);
        for k in 0..n_z {
            #[allow(clippy::cast_precision_loss)]
            let t = k as f64 / (n_z - 1) as f64;
            lvls.push(z_first + t * (req.z_bottom - z_first));
        }
        lvls
    };

    // Build radial depth steps.
    let r_step = req
        .radial_step
        .filter(|s| s.is_finite() && *s > 0.0)
        .unwrap_or(radial_depth);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n_rad = (radial_depth / r_step).ceil().max(1.0) as usize;
    let mut rad_depths = Vec::with_capacity(n_rad);
    for k in 1..=n_rad {
        #[allow(clippy::cast_precision_loss)]
        let d = (radial_depth * (k as f64 / n_rad as f64)).min(radial_depth);
        rad_depths.push(d);
    }

    let material_inside = matches!(req.side, GrooveSide::External);
    let clockwise = !req.policy.walk_counter_clockwise(material_inside);
    let cut_sense = req.policy.sense_of(material_inside, !clockwise);

    let mut b = PathBuilder::new(req.settings, req.z_bottom - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);
    let c = req.center;
    let r_wall = req.wall_diameter / 2.0;
    let r_tool = req.tool.radius();

    match req.side {
        GrooveSide::External => {
            // Pure open-air entry outside boss OD.
            let lead_r = (radial_depth + 1.0).max(1.5);
            let tan_y = if clockwise { -1.0 } else { 1.0 };
            let lead_cw = !clockwise;

            for &z_lvl in &z_levels {
                for &d_cur in &rad_depths {
                    let r_orbit = (r_wall - d_cur) + r_tool;
                    let p_east = P2::new(c.x + r_orbit, c.y);
                    let p_west = P2::new(c.x - r_orbit, c.y);
                    let lead_c = P2::new(c.x + r_orbit + lead_r, c.y);
                    let p_entry = P2::new(lead_c.x, lead_c.y - tan_y * lead_r);
                    let p_exit = P2::new(lead_c.x, lead_c.y + tan_y * lead_r);

                    // Approach vertically in pure open air outside the boss, then arc radially in.
                    if b.position().is_none() || b.xy().is_none_or(|at| at.dist(p_entry) > 1e-3) {
                        b.hop_to(p_entry)?;
                    }
                    b.feed_to(P3::at(p_entry, z_lvl), req.settings.plunge)?;
                    b.arc_to(p_entry, p_east, z_lvl, lead_c, lead_cw)?;
                    // Full 360° circular interpolation around groove.
                    b.arc_to(p_east, p_west, z_lvl, c, clockwise)?;
                    b.arc_to(p_west, p_east, z_lvl, c, clockwise)?;
                    // Tangential arc retract back into pure open air BEFORE any Z lift/change.
                    b.arc_to(p_east, p_exit, z_lvl, lead_c, lead_cw)?;
                    dir_rep.pass(cut_sense, 2.0 * PI * r_orbit);
                }
            }
            b.lift_to_safe()?;
        }
        GrooveSide::Internal => {
            // Approach vertically down the open bore center, then feed radially into groove wall.
            b.hop_to(c)?;
            for &z_lvl in &z_levels {
                // Move vertically strictly at open bore center `c`.
                b.feed_to(P3::at(c, z_lvl), req.settings.plunge)?;
                for &d_cur in &rad_depths {
                    let r_orbit = (r_wall + d_cur) - r_tool;
                    if r_orbit <= 1e-4 {
                        return Err(Error::config(format!(
                            "{}: internal groove orbit radius {:.3} mm is non-positive",
                            req.id, r_orbit
                        )));
                    }
                    let p_east = P2::new(c.x + r_orbit, c.y);
                    let p_west = P2::new(c.x - r_orbit, c.y);
                    let lead_c = P2::new(c.x + 0.5 * r_orbit, c.y);

                    // Tangential 180° arc lead-in from bore center to groove orbit.
                    b.arc_to(c, p_east, z_lvl, lead_c, clockwise)?;
                    // Full 360° circular interpolation around internal groove.
                    b.arc_to(p_east, p_west, z_lvl, c, clockwise)?;
                    b.arc_to(p_west, p_east, z_lvl, c, clockwise)?;
                    // Tangential 180° arc lead-out back to open bore center BEFORE any Z move.
                    b.arc_to(p_east, c, z_lvl, lead_c, clockwise)?;
                    dir_rep.pass(cut_sense, 2.0 * PI * r_orbit);
                }
            }
            // Lift straight out of bore center ONLY after returning to center.
            b.lift_to_safe()?;
        }
    }

    b.retract()?;
    b.validate()?;

    let report = RadialGrooveReport {
        radial_depth_mm: radial_depth,
        axial_width_mm: axial_width,
        z_levels,
        radial_passes: n_rad,
        neck_clearance_mm: actual_neck_clearance,
    };
    let op = finish_with(
        &req.id,
        OpType::Slot,
        req.tool,
        req.settings,
        b.into_segments(),
        Some(dir_rep),
    );
    Ok((op, report))
}

/// Request for an annular face dovetail O-ring retention groove (e.g. AS568 66° dovetail gland).
#[derive(Clone, Debug)]
pub struct FaceDovetailGrooveRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    pub center: P2,
    /// Mean diameter of the annular face groove, mm.
    pub mean_diameter: f64,
    /// Top mouth width of the groove at `z = 0`, mm.
    pub top_width: f64,
    /// Groove floor depth, mm (negative).
    pub depth: f64,
    /// Wall angle from horizontal, degrees (e.g. `66.0` for AS568 dovetail O-ring gland).
    pub wall_angle_deg: f64,
    /// Must be `true` confirming a center relief slot of width `>= tool.diameter` was already roughed.
    pub pre_slotted: bool,
    pub policy: DirectionPolicy,
}

/// Plan an annular face dovetail O-ring retention groove inside a pre-roughed center slot.
pub fn plan_face_dovetail_groove(req: &FaceDovetailGrooveRequest<'_>) -> Result<Operation> {
    if req.id.trim().is_empty() {
        return Err(Error::config("face_dovetail: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if req.tool.kind != ToolType::Dovetail {
        return Err(Error::config(format!(
            "{}: face dovetail groove requires a dovetail tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.pre_slotted {
        return Err(Error::config(format!(
            "{}: refusing to plunge dovetail cutter {} into un-slotted solid stock",
            req.id, req.tool.id
        )));
    }
    let tool_ang = req.tool.undercut_angle_deg.unwrap_or(0.0);
    if (tool_ang - req.wall_angle_deg).abs() > 1.0 {
        return Err(Error::config(format!(
            "{}: dovetail cutter angle ({tool_ang:.1}°) does not match groove angle ({:.1}°)",
            req.id, req.wall_angle_deg
        )));
    }
    if req.depth >= 0.0 || req.top_width <= 0.0 || req.mean_diameter <= req.top_width {
        return Err(Error::config(format!(
            "{}: invalid face dovetail dimensions (mean_d={}, top_w={}, depth={})",
            req.id, req.mean_diameter, req.top_width, req.depth
        )));
    }
    if req.tool.diameter >= req.top_width - 1e-4 {
        return Err(Error::config(format!(
            "{}: dovetail cutter Ø{:.3} mm cannot drop into {:.3} mm pre-roughed mouth without \
             clipping top lip",
            req.id, req.tool.diameter, req.top_width
        )));
    }
    let cut_th = req.tool.cut_thickness.unwrap_or(0.0);
    let abs_d = req.depth.abs();
    if abs_d > cut_th + 1e-6 {
        return Err(Error::config(format!(
            "{}: groove depth ({abs_d:.3} mm) exceeds dovetail cutter head height ({cut_th:.3} mm)",
            req.id
        )));
    }
    if let Some(reach) = req.tool.neck_length {
        if abs_d > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: groove depth ({abs_d:.3} mm) exceeds tool {} neck_length ({reach:.3} mm)",
                req.id, req.tool.id
            )));
        }
    }

    let tan_a = req.wall_angle_deg.to_radians().tan();
    let dx_flare = abs_d / tan_a;
    let r_mean = req.mean_diameter / 2.0;
    let r_mouth_in = r_mean - req.top_width / 2.0;
    let r_mouth_out = r_mean + req.top_width / 2.0;
    let r_bot_in = r_mouth_in - dx_flare;
    let r_bot_out = r_mouth_out + dx_flare;
    let r_tool = req.tool.radius();
    let r_neck = req.tool.neck_diameter.unwrap_or(req.tool.diameter) / 2.0;

    let r_orbit_out = r_bot_out - r_tool;
    let r_orbit_in = r_bot_in + r_tool;

    // Verify neck clears BOTH overhanging mouth lips on BOTH outer and inner passes!
    if r_orbit_out + r_neck > r_mouth_out + 1e-4 || r_orbit_out - r_neck < r_mouth_in - 1e-4 {
        return Err(Error::config(format!(
            "{}: dovetail cutter neck (r={r_neck:.3}) collides with top mouth [{r_mouth_in:.3}, \
             {r_mouth_out:.3}] on outer pass (orbit r={r_orbit_out:.3})",
            req.id
        )));
    }
    if r_orbit_in - r_neck < r_mouth_in - 1e-4 || r_orbit_in + r_neck > r_mouth_out + 1e-4 {
        return Err(Error::config(format!(
            "{}: dovetail cutter neck (r={r_neck:.3}) collides with top mouth [{r_mouth_in:.3}, \
             {r_mouth_out:.3}] on inner pass (orbit r={r_orbit_in:.3})",
            req.id
        )));
    }

    let mut b = PathBuilder::new(req.settings, req.depth - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);
    let c = req.center;
    let p_mid = P2::new(c.x + r_mean, c.y);

    // Drop vertically down the pre-roughed center groove at `r_mean`.
    b.hop_to(p_mid)?;
    b.feed_to(P3::at(p_mid, req.depth), req.settings.plunge)?;

    // Pass 1: Outer undercut wall (`material_inside = false`: CCW for M3 climb, CW for M3 conv / M4 climb).
    let ccw_out = req.policy.walk_counter_clockwise(false);
    let p_out_e = P2::new(c.x + r_orbit_out, c.y);
    let p_out_w = P2::new(c.x - r_orbit_out, c.y);
    b.feed(P3::at(p_out_e, req.depth))?;
    b.arc_to(p_out_e, p_out_w, req.depth, c, !ccw_out)?;
    b.arc_to(p_out_w, p_out_e, req.depth, c, !ccw_out)?;
    dir_rep.pass(req.policy.sense_of(false, ccw_out), 2.0 * PI * r_orbit_out);

    // Return to groove centerline before engaging inner undercut wall.
    b.feed(P3::at(p_mid, req.depth))?;

    // Pass 2: Inner undercut wall (`material_inside = true`: CW for M3 climb, CCW for M3 conv / M4 climb).
    let ccw_in = req.policy.walk_counter_clockwise(true);
    let p_in_e = P2::new(c.x + r_orbit_in, c.y);
    let p_in_w = P2::new(c.x - r_orbit_in, c.y);
    b.feed(P3::at(p_in_e, req.depth))?;
    b.arc_to(p_in_e, p_in_w, req.depth, c, !ccw_in)?;
    b.arc_to(p_in_w, p_in_e, req.depth, c, !ccw_in)?;
    dir_rep.pass(req.policy.sense_of(true, ccw_in), 2.0 * PI * r_orbit_in);

    // Return to pre-cleared center groove BEFORE lifting vertically out of undercut!
    b.feed(P3::at(p_mid, req.depth))?;
    b.lift_to_safe()?;
    b.retract()?;
    b.validate()?;

    Ok(finish_with(
        &req.id,
        OpType::Undercut,
        req.tool,
        req.settings,
        b.into_segments(),
        Some(dir_rep),
    ))
}

/// Request for a linear open-ended dovetail slide groove (e.g. 60° linear slide).
#[derive(Clone, Debug)]
pub struct LinearDovetailRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    pub start: P2,
    pub end: P2,
    /// Top mouth width at `z = 0`, mm.
    pub mouth_width: f64,
    /// Groove bottom Z, mm (negative).
    pub depth: f64,
    /// Wall angle from horizontal, degrees (e.g. 60°).
    pub wall_angle_deg: f64,
    /// True if the groove exits into open air at `start`.
    pub open_start: bool,
    /// True if the groove exits into open air at `end`.
    pub open_end: bool,
    /// Must be `true` confirming a center relief slot of width `mouth_width` was already roughed.
    pub pre_slotted: bool,
    /// Optional lateral stepover per pass, mm.
    pub radial_step: Option<f64>,
    pub policy: DirectionPolicy,
}

/// Plan a linear open-ended dovetail slide groove entering axially from an open end.
pub fn plan_linear_dovetail(req: &LinearDovetailRequest<'_>) -> Result<Operation> {
    if req.id.trim().is_empty() {
        return Err(Error::config("linear_dovetail: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if req.tool.kind != ToolType::Dovetail {
        return Err(Error::config(format!(
            "{}: linear dovetail requires a dovetail tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.pre_slotted || (!req.open_start && !req.open_end) {
        return Err(Error::config(format!(
            "{}: linear dovetail requires pre_slotted=true and at least one open end (refusing vertical plunge)",
            req.id
        )));
    }
    let tool_ang = req.tool.undercut_angle_deg.unwrap_or(0.0);
    if (tool_ang - req.wall_angle_deg).abs() > 1.0 {
        return Err(Error::config(format!(
            "{}: dovetail cutter angle ({tool_ang:.1}°) does not match groove angle ({:.1}°)",
            req.id, req.wall_angle_deg
        )));
    }
    let abs_d = req.depth.abs();
    if req.depth >= 0.0 || req.mouth_width <= 0.0 {
        return Err(Error::config(format!(
            "{}: invalid linear dovetail mouth_width ({}) or depth ({})",
            req.id, req.mouth_width, req.depth
        )));
    }
    let cut_th = req.tool.cut_thickness.unwrap_or(0.0);
    if abs_d > cut_th + 1e-6 {
        return Err(Error::config(format!(
            "{}: depth ({abs_d:.3}) exceeds dovetail head height ({cut_th:.3})",
            req.id
        )));
    }
    if let Some(reach) = req.tool.neck_length {
        if abs_d > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: depth ({abs_d:.3}) exceeds dovetail neck_length ({reach:.3})",
                req.id
            )));
        }
    }

    let span = req.start.dist(req.end);
    if span <= 1e-4 {
        return Err(Error::config(format!("{}: start and end coincide", req.id)));
    }
    let (a, b_end, both_open) = if req.open_start {
        (req.start, req.end, req.open_end)
    } else {
        (req.end, req.start, false)
    };
    let dir = P2::new((b_end.x - a.x) / span, (b_end.y - a.y) / span);
    let left = P2::new(-dir.y, dir.x);

    let tan_a = req.wall_angle_deg.to_radians().tan();
    let dx_flare = abs_d / tan_a;
    let mouth_half = req.mouth_width / 2.0;
    let bot_half = mouth_half + dx_flare;
    let r_tool = req.tool.radius();
    let r_neck = req.tool.neck_diameter.unwrap_or(req.tool.diameter) / 2.0;

    let max_off = (bot_half - r_tool).max(0.0);
    // Neck clearance check against overhanging mouth walls at ±mouth_half:
    if max_off + r_neck > mouth_half + 1e-4 {
        return Err(Error::config(format!(
            "{}: dovetail neck (r={r_neck:.3}) at lateral offset {max_off:.3} mm collides with \
             overhanging mouth half-width {mouth_half:.3} mm",
            req.id
        )));
    }

    let step = req
        .radial_step
        .filter(|s| s.is_finite() && *s > 0.0)
        .unwrap_or(max_off.max(0.5));
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n_lat = if max_off <= 1e-6 { 1 } else { (max_off / step).ceil().max(1.0) as usize };

    let lead_out = r_tool + 1.5;
    let p_air_start = P2::new(a.x - dir.x * lead_out, a.y - dir.y * lead_out);
    let p_end_cut = if both_open {
        P2::new(b_end.x + dir.x * lead_out, b_end.y + dir.y * lead_out)
    } else {
        P2::new(b_end.x - dir.x * r_tool, b_end.y - dir.y * r_tool)
    };

    let mut pb = PathBuilder::new(req.settings, req.depth - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);

    // Drop vertically in pure open air outside `open_start`.
    pb.hop_to(p_air_start)?;
    pb.feed_to(P3::at(p_air_start, req.depth), req.settings.plunge)?;

    let wants_right = req.policy.material_side() == crate::direction::MaterialSide::Right;
    let preferred_sense = match req.policy.mode {
        CutMode::Climb => CutSense::Climb,
        CutMode::Conventional => CutSense::Conventional,
    };
    let opposite_sense = match req.policy.mode {
        CutMode::Climb => CutSense::Conventional,
        CutMode::Conventional => CutSense::Climb,
    };
    // Travelling `a -> b_end`, the right wall (`-left`) sits on the RIGHT of travel (M3 climb)
    // and the left wall (`+left`) sits on the LEFT. Pick the wall that matches `policy.material_side()`
    // for the forward pass and cut the opposite wall on the return pass (both climb when open at both ends).
    let fwd_sign = if wants_right { -1.0_f64 } else { 1.0_f64 };

    for k in 1..=n_lat {
        #[allow(clippy::cast_precision_loss)]
        let off = (max_off * (k as f64 / n_lat as f64)).min(max_off);

        let f_start = P2::new(p_air_start.x + left.x * (fwd_sign * off), p_air_start.y + left.y * (fwd_sign * off));
        let f_end = P2::new(p_end_cut.x + left.x * (fwd_sign * off), p_end_cut.y + left.y * (fwd_sign * off));
        pb.feed(P3::at(f_start, req.depth))?;
        pb.feed(P3::at(f_end, req.depth))?;
        dir_rep.pass(preferred_sense, f_start.dist(f_end));

        if both_open {
            let r_end = P2::new(p_end_cut.x - left.x * (fwd_sign * off), p_end_cut.y - left.y * (fwd_sign * off));
            let r_start = P2::new(p_air_start.x - left.x * (fwd_sign * off), p_air_start.y - left.y * (fwd_sign * off));
            pb.feed(P3::at(r_end, req.depth))?;
            pb.feed(P3::at(r_start, req.depth))?;
            dir_rep.pass(preferred_sense, r_end.dist(r_start));
        } else {
            // Blind end: retract back to centerline before returning to open air.
            pb.feed(P3::at(p_end_cut, req.depth))?;
            pb.feed(P3::at(p_air_start, req.depth))?;
            let r_start = P2::new(p_air_start.x - left.x * (fwd_sign * off), p_air_start.y - left.y * (fwd_sign * off));
            let r_end = P2::new(p_end_cut.x - left.x * (fwd_sign * off), p_end_cut.y - left.y * (fwd_sign * off));
            pb.feed(P3::at(r_start, req.depth))?;
            pb.feed(P3::at(r_end, req.depth))?;
            pb.feed(P3::at(p_end_cut, req.depth))?;
            pb.feed(P3::at(p_air_start, req.depth))?;
            dir_rep.pass(opposite_sense, r_start.dist(r_end));
        }
    }

    // Return to open-air entry centerline before lifting vertically.
    pb.feed(P3::at(p_air_start, req.depth))?;
    pb.lift_to_safe()?;
    pb.retract()?;
    pb.validate()?;

    Ok(finish_with(
        &req.id,
        OpType::Undercut,
        req.tool,
        req.settings,
        pb.into_segments(),
        Some(dir_rep),
    ))
}

/// Request for a lollipop / spherical undercut back-chamfer beneath a linear overhanging lip.
#[derive(Clone, Debug)]
pub struct LollipopUndercutRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// Overhanging edge start & end (with solid overhanging lip on the LEFT of `start -> end` and
    /// open air on the RIGHT, or flipped via `air_on_right = false`).
    pub start: P2,
    pub end: P2,
    /// Z height of the underside of the overhanging lip, mm (negative, e.g. `-4.0` for 4 mm lip).
    pub lip_z: f64,
    /// 45° back-chamfer leg length on the underside corner, mm (e.g. `0.50` mm).
    pub chamfer_leg: f64,
    /// True when open air is on the right of `start -> end` (solid overhang on left -> M3 climb).
    pub air_on_right: bool,
    /// Minimum required radial clearance between reduced neck and the vertical edge of the lip, mm.
    pub neck_clearance_mm: f64,
    pub policy: DirectionPolicy,
}

/// Summary of the lollipop underside contact geometry.
#[derive(Clone, Debug, PartialEq)]
pub struct LollipopUndercutReport {
    pub radial_offset_mm: f64,
    pub tip_z_mm: f64,
    pub neck_clearance_mm: f64,
}

/// Plan a back-side 45° chamfer beneath an overhanging lip using a lollipop cutter's upper hemisphere.
pub fn plan_lollipop_undercut(
    req: &LollipopUndercutRequest<'_>,
) -> Result<(Operation, LollipopUndercutReport)> {
    if req.id.trim().is_empty() {
        return Err(Error::config("lollipop: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if req.tool.kind != ToolType::Lollipop {
        return Err(Error::config(format!(
            "{}: lollipop undercut requires a lollipop tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.lip_z.is_finite() || req.lip_z >= 0.0 || !req.chamfer_leg.is_finite() || req.chamfer_leg <= 0.0 {
        return Err(Error::config(format!(
            "{}: invalid lip_z ({}) or chamfer_leg ({})",
            req.id, req.lip_z, req.chamfer_leg
        )));
    }
    let span = req.start.dist(req.end);
    if span <= 1e-4 {
        return Err(Error::config(format!("{}: start and end coincide", req.id)));
    }

    let r = req.tool.radius();
    let r_neck = req.tool.neck_diameter.unwrap_or(req.tool.diameter) / 2.0;
    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;

    // Exact upper-hemisphere 45° contact math:
    // Bevel line passes through (-L, lip_z) and (0, lip_z + L); contact midpoint at (-L/2, lip_z + L/2).
    // Ball center sits at (+R/sqrt(2) - L/2, lip_z + L/2 - R/sqrt(2)); tip sits R below center.
    let x_c = r * inv_sqrt2 - 0.5 * req.chamfer_leg;
    let z_c = req.lip_z + 0.5 * req.chamfer_leg - r * inv_sqrt2;
    let z_tip = z_c - r;

    let actual_clearance = x_c - r_neck;
    if actual_clearance < req.neck_clearance_mm - 1e-6 {
        return Err(Error::config(format!(
            "{}: lollipop neck clearance ({actual_clearance:.3} mm) is below required {:.3} mm \
             (R={r:.3}, r_neck={r_neck:.3}, leg={:.3})",
            req.id, req.neck_clearance_mm, req.chamfer_leg
        )));
    }
    if let Some(reach) = req.tool.neck_length {
        if z_tip.abs() > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: lollipop tip Z ({z_tip:.3} mm) exceeds neck_length ({reach:.3} mm)",
                req.id
            )));
        }
    }

    let dir = P2::new((req.end.x - req.start.x) / span, (req.end.y - req.start.y) / span);
    let air_n = if req.air_on_right {
        P2::new(dir.y, -dir.x)
    } else {
        P2::new(-dir.y, dir.x)
    };
    let lead_out = r + 1.5;

    let p_cut_s = P2::new(req.start.x + air_n.x * x_c, req.start.y + air_n.y * x_c);
    let p_cut_e = P2::new(req.end.x + air_n.x * x_c, req.end.y + air_n.y * x_c);
    let p_air_s = P2::new(p_cut_s.x + air_n.x * lead_out, p_cut_s.y + air_n.y * lead_out);
    let p_air_e = P2::new(p_cut_e.x + air_n.x * lead_out, p_cut_e.y + air_n.y * lead_out);

    let mut b = PathBuilder::new(req.settings, z_tip - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);

    // Orient traversal along the lip so the solid overhang sits on `policy.material_side()`
    // (RIGHT for M3 climb, LEFT for M3 conventional / M4 climb).
    let mat_side_fwd = if req.air_on_right {
        crate::direction::MaterialSide::Left
    } else {
        crate::direction::MaterialSide::Right
    };
    let reverse_pass = mat_side_fwd != req.policy.material_side();
    let (enter_air, enter_cut, exit_cut, exit_air) = if reverse_pass {
        (p_air_e, p_cut_e, p_cut_s, p_air_s)
    } else {
        (p_air_s, p_cut_s, p_cut_e, p_air_e)
    };

    // Descend vertically in open air clear of the overhang lip, feed radially underneath the lip,
    // traverse the back-chamfer edge, and retract radially back to open air BEFORE lifting Z!
    b.hop_to(enter_air)?;
    b.feed_to(P3::at(enter_air, z_tip), req.settings.plunge)?;
    b.feed(P3::at(enter_cut, z_tip))?;
    b.feed(P3::at(exit_cut, z_tip))?;
    b.feed(P3::at(exit_air, z_tip))?;
    b.lift_to_safe()?;
    b.retract()?;
    b.validate()?;

    let sense = match req.policy.mode {
        CutMode::Climb => CutSense::Climb,
        CutMode::Conventional => CutSense::Conventional,
    };
    dir_rep.pass(sense, span);

    let report = LollipopUndercutReport {
        radial_offset_mm: x_c,
        tip_z_mm: z_tip,
        neck_clearance_mm: actual_clearance,
    };
    let op = finish_with(
        &req.id,
        OpType::Undercut,
        req.tool,
        req.settings,
        b.into_segments(),
        Some(dir_rep),
    );
    Ok((op, report))
}

/// Request for a horizontal side slit / cutoff cut with an arbor-mounted slitting saw.
#[derive(Clone, Debug)]
pub struct SlittingSawRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// Outer entry face segment (`start -> end`) on the workpiece perimeter.
    pub face_start: P2,
    pub face_end: P2,
    /// Inward unit/direction vector pointing FROM open air INTO the workpiece (perpendicular to face).
    pub cut_inward_dir: P2,
    /// Target radial slit depth measured inward from the face, mm.
    pub cut_depth: f64,
    /// Slit bottom Z height (blade bottom face), mm in stock frame (negative).
    pub z_bottom: f64,
    /// Slit top Z height, mm (must be `>= z_bottom + kerf`).
    pub z_top: f64,
    /// Optional radial step-in per pass, mm (default `1.5 mm`).
    pub radial_step: Option<f64>,
    /// Minimum required radial clearance between saw arbor and workpiece face, mm (default `0.5 mm`).
    pub arbor_clearance_mm: f64,
    /// Must be `true` confirming open air exists outside the entry face (never plunge a saw).
    pub open_air_entry: bool,
    pub policy: DirectionPolicy,
}

/// Summary report for a slitting saw operation.
#[derive(Clone, Debug, PartialEq)]
pub struct SlittingSawReport {
    pub radial_passes: usize,
    pub z_passes: usize,
    pub arbor_clearance_mm: f64,
}

/// Plan a horizontal side slit using a slitting saw with strict arbor clearance and radial air approach.
pub fn plan_slitting_saw(req: &SlittingSawRequest<'_>) -> Result<(Operation, SlittingSawReport)> {
    if req.id.trim().is_empty() {
        return Err(Error::config("slitting_saw: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if req.tool.kind != ToolType::SlittingSaw {
        return Err(Error::config(format!(
            "{}: slitting saw op requires a slitting_saw tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.open_air_entry {
        return Err(Error::config(format!(
            "{}: refusing vertical plunge with slitting saw {} — must approach radially from open air",
            req.id, req.tool.id
        )));
    }
    if !req.cut_depth.is_finite() || req.cut_depth <= 0.0 {
        return Err(Error::config(format!(
            "{}: cut_depth must be positive, got {}",
            req.id, req.cut_depth
        )));
    }
    let kerf = req.tool.cut_thickness.ok_or_else(|| {
        Error::config(format!("{}: slitting saw {} missing cut_thickness (kerf)", req.id, req.tool.id))
    })?;
    let slit_h = req.z_top - req.z_bottom;
    if slit_h + 1e-6 < kerf || req.z_bottom >= 0.0 {
        return Err(Error::config(format!(
            "{}: slit height ({slit_h:.3} mm) must be >= saw kerf ({kerf:.3} mm) and below z=0",
            req.id
        )));
    }

    let max_depth = req.tool.max_radial_reach(req.arbor_clearance_mm).ok_or_else(|| {
        Error::config(format!("{}: slitting saw {} missing arbor_diameter", req.id, req.tool.id))
    })?;
    if req.cut_depth > max_depth + 1e-6 {
        return Err(Error::config(format!(
            "{}: slit depth {:.3} mm exceeds slitting saw {} arbor-safe reach {:.3} mm \
             (D={:.3}, arbor={:?}, clearance={:.3})",
            req.id,
            req.cut_depth,
            req.tool.id,
            max_depth,
            req.tool.diameter,
            req.tool.arbor_diameter,
            req.arbor_clearance_mm
        )));
    }
    let actual_arbor_clearance = req.tool.max_radial_reach(0.0).unwrap_or(0.0) - req.cut_depth;

    let in_len = req.cut_inward_dir.x.hypot(req.cut_inward_dir.y);
    if in_len <= 1e-9 {
        return Err(Error::config(format!("{}: cut_inward_dir cannot be zero", req.id)));
    }
    let in_u = P2::new(req.cut_inward_dir.x / in_len, req.cut_inward_dir.y / in_len);
    let out_u = P2::new(-in_u.x, -in_u.y);
    let span = req.face_start.dist(req.face_end);

    let r_saw = req.tool.radius();
    let step = req
        .radial_step
        .filter(|s| s.is_finite() && *s > 0.0)
        .unwrap_or(1.5);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n_rad = (req.cut_depth / step).ceil().max(1.0) as usize;

    let z_first = req.z_top - kerf;
    let z_levels: Vec<f64> = if slit_h <= kerf + 1e-6 {
        vec![req.z_bottom]
    } else {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n_z = ((slit_h - kerf) / (0.85 * kerf)).ceil().max(1.0) as usize + 1;
        (0..n_z)
            .map(|k| {
                #[allow(clippy::cast_precision_loss)]
                let t = k as f64 / (n_z - 1) as f64;
                z_first + t * (req.z_bottom - z_first)
            })
            .collect()
    };

    // Orient the linear sweep along the face so the workpiece (`in_u`) lies on
    // `req.policy.material_side()` (M3 climb = material on the right: `(f_e - f_s) × in_u < 0`).
    let want_right = req.policy.material_side() == crate::direction::MaterialSide::Right;
    let raw_cross =
        (req.face_end.x - req.face_start.x) * in_u.y - (req.face_end.y - req.face_start.y) * in_u.x;
    let (face_s, face_e) = if span > 1e-4 && ((want_right && raw_cross > 0.0) || (!want_right && raw_cross < 0.0)) {
        (req.face_end, req.face_start)
    } else {
        (req.face_start, req.face_end)
    };
    let sweep_sense = match req.policy.mode {
        crate::direction::CutMode::Climb => CutSense::Climb,
        crate::direction::CutMode::Conventional => CutSense::Conventional,
    };

    let stand_off = r_saw + 2.0;
    let p_air_s = P2::new(face_s.x + out_u.x * stand_off, face_s.y + out_u.y * stand_off);
    let p_air_e = P2::new(face_e.x + out_u.x * stand_off, face_e.y + out_u.y * stand_off);

    let mut b = PathBuilder::new(req.settings, req.z_bottom - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);

    b.hop_to(p_air_s)?;
    for &z_lvl in &z_levels {
        b.feed_to(P3::at(p_air_s, z_lvl), req.settings.plunge)?;
        for k in 1..=n_rad {
            #[allow(clippy::cast_precision_loss)]
            let d = (req.cut_depth * (k as f64 / n_rad as f64)).min(req.cut_depth);
            // Saw center offset from outer face: `r_saw - d` outside the face.
            let c_off = r_saw - d;
            let p_s = P2::new(face_s.x + out_u.x * c_off, face_s.y + out_u.y * c_off);
            let p_e = P2::new(face_e.x + out_u.x * c_off, face_e.y + out_u.y * c_off);
            // Feed radially inward from air to depth `d`, sweep along face if span > 0, retract to air!
            b.feed(P3::at(p_s, z_lvl))?;
            if span > 1e-4 {
                b.feed(P3::at(p_e, z_lvl))?;
                b.feed(P3::at(p_air_e, z_lvl))?;
                b.feed(P3::at(p_air_s, z_lvl))?;
                dir_rep.pass(sweep_sense, span + 2.0 * d);
            } else {
                // Pure radial plunge-slit with no face sweep engages both sides symmetrically.
                b.feed(P3::at(p_air_s, z_lvl))?;
                dir_rep.pass(CutSense::Mixed, 2.0 * d);
            }
        }
    }
    b.lift_to_safe()?;
    b.retract()?;
    b.validate()?;

    let report = SlittingSawReport {
        radial_passes: n_rad,
        z_passes: z_levels.len(),
        arbor_clearance_mm: actual_arbor_clearance,
    };
    let op = finish_with(
        &req.id,
        OpType::Slot,
        req.tool,
        req.settings,
        b.into_segments(),
        Some(dir_rep),
    );
    Ok((op, report))
}

/// Request for a linear open-ended T-slot / keyseat undercut after neck roughing.
#[derive(Clone, Debug)]
pub struct TSlotRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    pub start: P2,
    pub end: P2,
    /// Width of the pre-roughed upper neck slot, mm (e.g. 6.0 mm for M5 T-slot).
    pub neck_slot_width: f64,
    /// Target lower T-head width, mm (e.g. 10.0 mm for M5 T-slot).
    pub head_width: f64,
    /// Upper face of the T-head cavity, mm (negative, e.g. `-4.0`).
    pub z_top: f64,
    /// Lower floor of the T-head cavity, mm (negative, e.g. `-8.0`).
    pub z_bottom: f64,
    pub open_start: bool,
    pub open_end: bool,
    pub pre_slotted: bool,
    pub neck_clearance_mm: f64,
    pub policy: DirectionPolicy,
}

/// Plan an open-ended T-slot / keyseat undercut entering axially from an open end.
pub fn plan_tslot(req: &TSlotRequest<'_>) -> Result<Operation> {
    if req.id.trim().is_empty() {
        return Err(Error::config("t_slot: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if !matches!(req.tool.kind, ToolType::TSlot | ToolType::SlotCutter) {
        return Err(Error::config(format!(
            "{}: t_slot op requires a t_slot or slot_cutter tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.pre_slotted || (!req.open_start && !req.open_end) {
        return Err(Error::config(format!(
            "{}: t_slot requires pre_slotted=true and at least one open end (refusing vertical plunge)",
            req.id
        )));
    }
    let cut_th = req.tool.cut_thickness.ok_or_else(|| {
        Error::config(format!("{}: tool {} missing cut_thickness", req.id, req.tool.id))
    })?;
    let head_h = req.z_top - req.z_bottom;
    if head_h + 1e-6 < cut_th || req.z_bottom >= req.z_top || req.z_top > 0.0 {
        return Err(Error::config(format!(
            "{}: invalid T-slot Z span [{:.3}, {:.3}] for cut_thickness {:.3}",
            req.id, req.z_bottom, req.z_top, cut_th
        )));
    }
    if req.tool.diameter > req.head_width + 1e-6 {
        return Err(Error::config(format!(
            "{}: T-slot cutter Ø{:.3} mm is wider than target head_width {:.3} mm",
            req.id, req.tool.diameter, req.head_width
        )));
    }
    if let Some(reach) = req.tool.neck_length {
        if req.z_bottom.abs() > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: T-slot bottom Z ({:.3}) exceeds neck_length ({reach:.3})",
                req.id, req.z_bottom
            )));
        }
    }

    let r_neck = req.tool.neck_diameter.unwrap_or(req.tool.diameter) / 2.0;
    let lat_off = ((req.head_width - req.tool.diameter) / 2.0).max(0.0);
    // Neck must stay strictly inside the upper `neck_slot_width` at maximum lateral offset.
    if lat_off + r_neck > req.neck_slot_width / 2.0 - req.neck_clearance_mm + 1e-6 {
        return Err(Error::config(format!(
            "{}: T-slot cutter neck (Ø{:.3}) at lateral offset {:.3} mm violates {:.3} mm \
             clearance against {:.3} mm neck slot",
            req.id,
            2.0 * r_neck,
            lat_off,
            req.neck_clearance_mm,
            req.neck_slot_width
        )));
    }

    let span = req.start.dist(req.end);
    if span <= 1e-4 {
        return Err(Error::config(format!("{}: start and end coincide", req.id)));
    }
    let (a, b_end, both_open) = if req.open_start {
        (req.start, req.end, req.open_end)
    } else {
        (req.end, req.start, false)
    };
    let dir = P2::new((b_end.x - a.x) / span, (b_end.y - a.y) / span);
    let left = P2::new(-dir.y, dir.x);
    let r_tool = req.tool.radius();
    let lead_out = r_tool + 1.5;

    let p_air_s = P2::new(a.x - dir.x * lead_out, a.y - dir.y * lead_out);
    let p_end_cut = if both_open {
        P2::new(b_end.x + dir.x * lead_out, b_end.y + dir.y * lead_out)
    } else {
        P2::new(b_end.x - dir.x * r_tool, b_end.y - dir.y * r_tool)
    };

    let z_first = req.z_top - cut_th;
    let z_levels: Vec<f64> = if head_h <= cut_th + 1e-6 {
        vec![req.z_bottom]
    } else {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n_z = ((head_h - cut_th) / (0.85 * cut_th)).ceil().max(1.0) as usize + 1;
        (0..n_z)
            .map(|k| {
                #[allow(clippy::cast_precision_loss)]
                let t = k as f64 / (n_z - 1) as f64;
                z_first + t * (req.z_bottom - z_first)
            })
            .collect()
    };

    let mut pb = PathBuilder::new(req.settings, req.z_bottom - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);

    let want_right = req.policy.material_side() == crate::direction::MaterialSide::Right;
    let wall_sense = match req.policy.mode {
        crate::direction::CutMode::Climb => CutSense::Climb,
        crate::direction::CutMode::Conventional => CutSense::Conventional,
    };

    pb.hop_to(p_air_s)?;
    for &z_lvl in &z_levels {
        pb.feed_to(P3::at(p_air_s, z_lvl), req.settings.plunge)?;
        if lat_off <= 1e-4 {
            // Cutter diameter equals T-head width: single full-width slotting pass touches both
            // walls simultaneously -> `CutSense::Mixed`.
            pb.feed(P3::at(p_end_cut, z_lvl))?;
            if !both_open {
                pb.feed(P3::at(p_air_s, z_lvl))?;
            }
            dir_rep.pass(CutSense::Mixed, p_air_s.dist(p_end_cut));
        } else {
            let l_s = P2::new(p_air_s.x + left.x * lat_off, p_air_s.y + left.y * lat_off);
            let l_e = P2::new(p_end_cut.x + left.x * lat_off, p_end_cut.y + left.y * lat_off);
            let r_e = P2::new(p_end_cut.x - left.x * lat_off, p_end_cut.y - left.y * lat_off);
            let r_s = P2::new(p_air_s.x - left.x * lat_off, p_air_s.y - left.y * lat_off);
            // Forward (`+dir`) keeps `-left` (right) wall on the RIGHT and `+left` wall on the LEFT;
            // return (`-dir`) keeps `+left` wall on the RIGHT and `-left` wall on the LEFT.
            let (fwd_s, fwd_e, ret_e, ret_s) = if want_right {
                (r_s, r_e, l_e, l_s)
            } else {
                (l_s, l_e, r_e, r_s)
            };
            pb.feed(P3::at(fwd_s, z_lvl))?;
            pb.feed(P3::at(fwd_e, z_lvl))?;
            if both_open {
                pb.feed(P3::at(ret_e, z_lvl))?;
                pb.feed(P3::at(ret_s, z_lvl))?;
            } else {
                // Blind end: step to cleared centerline at far end, cut the second wall on the
                // return stroke so BOTH walls keep material on `req.policy.material_side()`, then
                // return to centerline at the open mouth.
                pb.feed(P3::at(p_end_cut, z_lvl))?;
                pb.feed(P3::at(ret_e, z_lvl))?;
                pb.feed(P3::at(ret_s, z_lvl))?;
                pb.feed(P3::at(p_air_s, z_lvl))?;
            }
            dir_rep.pass(wall_sense, 2.0 * fwd_s.dist(fwd_e));
        }
    }
    pb.lift_to_safe()?;
    pb.retract()?;
    pb.validate()?;

    Ok(finish_with(
        &req.id,
        OpType::Slot,
        req.tool,
        req.settings,
        pb.into_segments(),
        Some(dir_rep),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> Settings {
        Settings {
            stepover: 1.0,
            stepdown: 1.0,
            feed: 400.0,
            plunge: 150.0,
            safe_z: 3.0,
            retract_z: 10.0,
            rpm: None,
            pin_feed: false,
        }
    }

    #[test]
    fn harvey_970393_external_oring_plans_multi_z_and_refuses_excessive_depth() {
        let mut harvey = Tool::slot_cutter("T8", 6.35, 1.19, 3.175, 12.7);
        harvey.flutes = 4;
        let req = RadialGrooveRequest::new(
            "oring-ext",
            &harvey,
            settings(),
            P2::ORIGIN,
            GrooveSide::External,
            50.0,
            47.2, // 1.40 mm radial depth; max_reach = (6.35-3.175)/2 - 0.25 = 1.3375 -> wait!
            -5.0,
            -7.2,
        );
        // With 0.25 mm clearance, (6.35 - 3.175)/2 - 0.25 = 1.3375 < 1.40 -> properly refused!
        assert!(plan_radial_groove(&req).is_err());

        // With 0.15 mm neck clearance (1.5875 - 1.40 = 0.1875 mm real clearance on 1/4" cutter!):
        let mut ok_req = req.clone();
        ok_req.neck_clearance_mm = 0.15;
        let (op, rep) = plan_radial_groove(&ok_req).expect("harvey 970393 plans cleanly");
        assert_eq!(op.kind, OpType::Slot);
        assert_eq!(rep.z_levels.len(), 2);
        assert!((rep.z_levels[0] - (-6.19)).abs() < 1e-6);
        assert!((rep.z_levels[1] - (-7.20)).abs() < 1e-6);
    }

    #[test]
    fn slitting_saw_enforces_arbor_clearance_and_no_plunge() {
        let saw = Tool::slitting_saw("T9", 25.0, 1.0, 10.0, 20.0);
        // Max safe depth = (25 - 10)/2 - 0.5 = 7.0 mm.
        let mut req = SlittingSawRequest {
            id: "slit-ok".to_string(),
            tool: &saw,
            settings: settings(),
            face_start: P2::new(15.0, -5.0),
            face_end: P2::new(15.0, 5.0),
            cut_inward_dir: P2::new(-1.0, 0.0),
            cut_depth: 4.0,
            z_bottom: -6.0,
            z_top: -5.0,
            radial_step: Some(1.5),
            arbor_clearance_mm: 0.5,
            open_air_entry: true,
            policy: DirectionPolicy::default(),
        };
        let (_, rep) = plan_slitting_saw(&req).expect("4mm slit plans");
        assert_eq!(rep.radial_passes, 3);
        assert!((rep.arbor_clearance_mm - 3.5).abs() < 1e-6);

        // 7.2 mm exceeds 7.0 mm arbor-safe reach -> refused!
        req.cut_depth = 7.2;
        assert!(plan_slitting_saw(&req).is_err());

        // Plunging into closed stock -> refused!
        req.cut_depth = 4.0;
        req.open_air_entry = false;
        assert!(plan_slitting_saw(&req).is_err());
    }

    #[test]
    fn face_dovetail_slitting_saw_and_tslot_honour_direction_policy_and_mixed_full_width() {
        use crate::direction::{CutMode, CutSense, DirectionPolicy, SpindleRotation};
        use crate::model::Segment;

        // 1. Face dovetail O-ring: M3 Climb => outer CCW, inner CW, Climb; M3 Conventional => flips both + Conventional.
        let dt = Tool::dovetail("T7", 6.0, 2.5, 2.0, 10.0, 66.0);
        let mk_dt = |policy: DirectionPolicy| FaceDovetailGrooveRequest {
            id: "dt".to_string(),
            tool: &dt,
            settings: settings(),
            center: P2::ORIGIN,
            mean_diameter: 30.0,
            top_width: 6.5,
            depth: -1.5,
            wall_angle_deg: 66.0,
            pre_slotted: true,
            policy,
        };
        let dt_climb = plan_face_dovetail_groove(&mk_dt(DirectionPolicy::new(
            SpindleRotation::Clockwise,
            CutMode::Climb,
        )))
        .expect("dt climb");
        let dt_conv = plan_face_dovetail_groove(&mk_dt(DirectionPolicy::new(
            SpindleRotation::Clockwise,
            CutMode::Conventional,
        )))
        .expect("dt conv");
        let dt_m4 = plan_face_dovetail_groove(&mk_dt(DirectionPolicy::new(
            SpindleRotation::CounterClockwise,
            CutMode::Climb,
        )))
        .expect("dt m4 climb");
        let arc_cws = |op: &Operation| -> Vec<bool> {
            op.segments
                .iter()
                .filter_map(|s| match s {
                    Segment::Arc { arc, .. } => Some(arc.clockwise),
                    _ => None,
                })
                .collect()
        };
        assert_eq!(arc_cws(&dt_climb), vec![false, false, true, true], "M3 climb: outer CCW, inner CW");
        assert_eq!(arc_cws(&dt_conv), vec![true, true, false, false], "M3 conv: outer CW, inner CCW");
        assert_eq!(arc_cws(&dt_m4), vec![true, true, false, false], "M4 climb: outer CW, inner CCW");
        assert!(dt_climb.direction.as_ref().unwrap().climb_mm > 1.0);
        assert!(dt_conv.direction.as_ref().unwrap().conventional_mm > 1.0);
        assert!(dt_m4.direction.as_ref().unwrap().climb_mm > 1.0);

        // 2. Slitting saw: swept face pass follows policy material_side; zero-span radial plunge reports Mixed.
        let saw = Tool::slitting_saw("T9", 25.0, 1.0, 10.0, 20.0);
        let mk_saw = |face_end: P2, policy: DirectionPolicy| SlittingSawRequest {
            id: "slit".to_string(),
            tool: &saw,
            settings: settings(),
            face_start: P2::new(15.0, -5.0),
            face_end,
            cut_inward_dir: P2::new(-1.0, 0.0), // workpiece is -X (LEFT of +Y, RIGHT of -Y)
            cut_depth: 2.0,
            z_bottom: -6.0,
            z_top: -5.0,
            radial_step: Some(2.0),
            arbor_clearance_mm: 0.5,
            open_air_entry: true,
            policy,
        };
        let (saw_climb, _) = plan_slitting_saw(&mk_saw(
            P2::new(15.0, 5.0),
            DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Climb),
        ))
        .expect("saw climb");
        // For M3 climb (material on RIGHT) with in_u = (-1, 0), sweep must go -Y (+5 -> -5)!
        let mut sweep_dy = 0.0;
        let mut prev: Option<[f64; 3]> = None;
        for s in &saw_climb.segments {
            if let (Some(p), Segment::Feed { to, .. }) = (prev, s) {
                if (to[0] - p[0]).abs() < 1e-4 && (to[1] - p[1]).abs() > 5.0 && to[0] < 27.0 {
                    sweep_dy = to[1] - p[1];
                }
            }
            prev = Some(s.to());
        }
        assert!(sweep_dy < -5.0, "M3 climb slitting saw with in_u=(-1,0) must sweep -Y (got dy={sweep_dy})");
        assert!(saw_climb.direction.as_ref().unwrap().climb_mm > 1.0);

        let (saw_plunge, _) = plan_slitting_saw(&mk_saw(
            P2::new(15.0, -5.0),
            DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Climb),
        ))
        .expect("saw zero-span");
        assert!(
            saw_plunge.direction.as_ref().unwrap().mixed_mm > 1.0
                && saw_plunge.direction.as_ref().unwrap().climb_mm <= 1e-6,
            "zero-span radial slitting saw must report CutSense::Mixed: {:?}",
            saw_plunge.direction
        );

        // 3. T-slot: lat_off > 0 keeps material on RIGHT for M3 climb (forward along -left/right wall),
        //    and full-width lat_off == 0 reports CutSense::Mixed!
        let tslot_tool = Tool::t_slot("T10", 8.0, 3.0, 4.0, 12.0);
        let mk_tslot = |head_width: f64, policy: DirectionPolicy| TSlotRequest {
            id: "ts".to_string(),
            tool: &tslot_tool,
            settings: settings(),
            start: P2::new(0.0, 0.0),
            end: P2::new(20.0, 0.0), // dir = +X, left = +Y, right (-left) = -Y
            neck_slot_width: 6.0,
            head_width,
            z_top: -4.0,
            z_bottom: -7.0,
            open_start: true,
            open_end: true,
            pre_slotted: true,
            neck_clearance_mm: 0.25,
            policy,
        };
        let ts_wide_climb = plan_tslot(&mk_tslot(
            9.0,
            DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Climb),
        ))
        .expect("ts wide climb");
        // First axial forward pass (+X) must run at y = -0.5 (-left/right wall, material on RIGHT)!
        let mut first_fwd_y = None;
        let mut prev_t: Option<[f64; 3]> = None;
        for s in &ts_wide_climb.segments {
            if let (Some(p), Segment::Feed { to, .. }) = (prev_t, s) {
                if to[0] - p[0] > 10.0 && (to[1] - p[1]).abs() < 1e-4 {
                    first_fwd_y = Some(to[1]);
                    break;
                }
            }
            prev_t = Some(s.to());
        }
        assert!(
            first_fwd_y.is_some_and(|y| y < -0.4),
            "M3 climb T-slot forward (+X) must cut -Y (right) wall so material is on RIGHT, got y={first_fwd_y:?}"
        );
        assert!(ts_wide_climb.direction.as_ref().unwrap().climb_mm > 1.0);

        let ts_wide_conv = plan_tslot(&mk_tslot(
            9.0,
            DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Conventional),
        ))
        .expect("ts wide conv");
        assert!(ts_wide_conv.direction.as_ref().unwrap().conventional_mm > 1.0);
        let _ = CutSense::Mixed;

        let ts_full = plan_tslot(&mk_tslot(
            8.0,
            DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Climb),
        ))
        .expect("ts full width");
        assert!(
            ts_full.direction.as_ref().unwrap().mixed_mm > 1.0
                && ts_full.direction.as_ref().unwrap().climb_mm <= 1e-6,
            "full-width T-slot (lat_off==0) must report CutSense::Mixed: {:?}",
            ts_full.direction
        );
    }
}
