//! Helical thread milling: internal and external, right-hand and left-hand, single- or
//! multi-pass radial infeed with tangential arc lead-in/lead-out.
//!
//! ## Universal Helix & Climb-Milling Kinematics (M3 CW spindle)
//!
//! Looking down the `+Z` axis (from spindle toward table):
//! - A **right-hand** helix rises (`+Z`) when traversed **CCW** and descends (`-Z`) when traversed
//!   **CW**.
//! - A **left-hand** helix descends (`-Z`) when traversed **CCW** and rises (`+Z`) when traversed
//!   **CW**.
//! - For **climb milling** with an `M3` (CW) spindle:
//!   - **Internal** threads (material outside the cutter orbit) are cut **CCW**:
//!     - Right-hand internal -> **CCW, bottom-up** (`dz/dθ = +pitch / 2π`).
//!     - Left-hand internal  -> **CCW, top-down** (`dz/dθ = -pitch / 2π`).
//!   - **External** threads (material inside the cutter orbit) are cut **CW**:
//!     - Right-hand external -> **CW, top-down** (`dz/dθ = -pitch / 2π`).
//!     - Left-hand external  -> **CW, bottom-up** (`dz/dθ = +pitch / 2π`).

use std::f64::consts::PI;

use crate::direction::{DirectionPolicy, DirectionReport};
use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::finish_with;
use crate::tool::{Settings, Tool, ToolType};

/// Whether the thread is cut inside a pre-drilled bore or outside a cylindrical boss.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThreadKind {
    Internal,
    External,
}

/// Thread screw handedness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handedness {
    Right,
    Left,
}

/// Specification for a single-form (or multi-turn) helical thread milling operation.
#[derive(Clone, Debug)]
pub struct ThreadMillRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    pub center: P2,
    pub kind: ThreadKind,
    pub handedness: Handedness,
    /// Major diameter of the thread, mm (outer diameter of internal thread or boss OD of external thread).
    pub major_diameter: f64,
    /// Minor diameter of the thread, mm (pre-drilled bore ID for internal, root diameter for external).
    pub minor_diameter: f64,
    /// Axial thread pitch, mm per full revolution.
    pub pitch: f64,
    /// Thread top Z, mm in the stock frame (usually `0.0`).
    pub top_z: f64,
    /// Thread bottom Z, mm in the stock frame (negative, `< top_z`).
    pub depth: f64,
    /// Fractional radial infeed schedule summing to `1.0` (e.g., `&[0.65, 0.25, 0.10]`).
    /// Empty slice means a single full-depth radial pass (`[1.0]`).
    pub radial_passes: Vec<f64>,
    /// When true, executes one final spring pass at 100% radial depth to eliminate tool deflection.
    pub spring_pass: bool,
    /// Cutting direction policy (default M3 climb milling).
    pub policy: DirectionPolicy,
    /// Minimum radial clearance required between tool neck and minor bore/major crest, mm.
    pub neck_clearance_mm: f64,
}

impl<'a> ThreadMillRequest<'a> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        center: P2,
        kind: ThreadKind,
        handedness: Handedness,
        major_diameter: f64,
        minor_diameter: f64,
        pitch: f64,
        depth: f64,
    ) -> Self {
        ThreadMillRequest {
            id: id.into(),
            tool,
            settings,
            center,
            kind,
            handedness,
            major_diameter,
            minor_diameter,
            pitch,
            top_z: 0.0,
            depth,
            radial_passes: vec![1.0],
            spring_pass: false,
            policy: DirectionPolicy::default(),
            neck_clearance_mm: 0.05,
        }
    }
}

/// Summary of the planned thread milling passes.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadMillReport {
    /// True when helical cuts run clockwise (XY plane).
    pub clockwise: bool,
    /// True when helical cuts climb from `depth` upward to `top_z`; false when descending top-down.
    pub bottom_up: bool,
    /// Radial orbit radius of the final (100% depth) pass, mm.
    pub final_orbit_radius: f64,
    /// Cumulative radial fractions cut (including any trailing spring pass at `1.0`).
    pub pass_fractions: Vec<f64>,
    /// Number of full-turn helical revolutions per pass.
    pub turns_per_pass: usize,
    /// Effective `dz / dtheta` signed slope during helical interpolation, mm/rad.
    pub dz_per_rad: f64,
}

pub fn plan(req: &ThreadMillRequest<'_>) -> Result<(Operation, ThreadMillReport)> {
    if req.id.trim().is_empty() {
        return Err(Error::config("thread_mill: operation id must not be empty".to_string()));
    }
    req.tool.validate()?;
    req.settings.validate()?;
    if req.tool.kind != ToolType::ThreadMill {
        return Err(Error::config(format!(
            "{}: thread milling requires a thread_mill tool, got {} ({})",
            req.id,
            req.tool.kind.as_str(),
            req.tool.id
        )));
    }
    if !req.major_diameter.is_finite()
        || !req.minor_diameter.is_finite()
        || req.minor_diameter <= 0.0
        || req.major_diameter <= req.minor_diameter
    {
        return Err(Error::config(format!(
            "{}: major_diameter ({:.3}) must exceed minor_diameter ({:.3}) > 0",
            req.id, req.major_diameter, req.minor_diameter
        )));
    }
    if !req.pitch.is_finite() || req.pitch <= 0.0 {
        return Err(Error::config(format!(
            "{}: thread pitch must be positive, got {}",
            req.id, req.pitch
        )));
    }
    if !req.top_z.is_finite() || !req.depth.is_finite() || req.depth >= req.top_z {
        return Err(Error::config(format!(
            "{}: thread depth ({:.3}) must be below top_z ({:.3})",
            req.id, req.depth, req.top_z
        )));
    }
    let thread_len = req.top_z - req.depth;
    if let Some(reach) = req.tool.neck_length {
        if thread_len > reach + 1e-6 {
            return Err(Error::config(format!(
                "{}: thread depth {:.3} mm exceeds tool {} neck_length {:.3} mm",
                req.id, thread_len, req.tool.id, reach
            )));
        }
    }
    if let Some(p_min) = req.tool.thread_pitch_min {
        if req.pitch + 1e-6 < p_min {
            return Err(Error::config(format!(
                "{}: pitch {:.3} mm is finer than tool {} minimum pitch {:.3} mm",
                req.id, req.pitch, req.tool.id, p_min
            )));
        }
    }
    if let Some(p_max) = req.tool.thread_pitch_max {
        if req.pitch - 1e-6 > p_max {
            return Err(Error::config(format!(
                "{}: pitch {:.3} mm is coarser than tool {} maximum pitch {:.3} mm",
                req.id, req.pitch, req.tool.id, p_max
            )));
        }
    }

    let radial_depth = (req.major_diameter - req.minor_diameter) / 2.0;
    if let Some(max_rad) = req.tool.max_radial_reach(req.neck_clearance_mm) {
        if radial_depth > max_rad + 1e-6 {
            return Err(Error::config(format!(
                "{}: radial thread depth {:.3} mm exceeds tool {} neck clearance reach {:.3} mm \
                 (D={:.3}, neck={:?}, clearance={:.3})",
                req.id,
                radial_depth,
                req.tool.id,
                max_rad,
                req.tool.diameter,
                req.tool.neck_diameter,
                req.neck_clearance_mm
            )));
        }
    }

    match req.kind {
        ThreadKind::Internal => {
            if req.tool.diameter >= req.minor_diameter - 0.10 {
                return Err(Error::config(format!(
                    "{}: thread mill Ø{:.3} mm cannot fit inside pre-drilled minor bore Ø{:.3} mm",
                    req.id, req.tool.diameter, req.minor_diameter
                )));
            }
        }
        ThreadKind::External => {
            if req.tool.diameter <= 0.0 {
                return Err(Error::config(format!(
                    "{}: external thread mill diameter must be positive",
                    req.id
                )));
            }
        }
    }

    // Build cumulative radial pass fractions in (0, 1].
    let mut cumulative: Vec<f64> = Vec::new();
    if req.radial_passes.is_empty() {
        cumulative.push(1.0);
    } else {
        let mut sum = 0.0_f64;
        for &w in &req.radial_passes {
            if !w.is_finite() || w <= 0.0 {
                return Err(Error::config(format!(
                    "{}: radial_passes weights must be positive, got {w}",
                    req.id
                )));
            }
            sum += w;
        }
        if sum <= 1e-9 {
            return Err(Error::config(format!("{}: radial_passes sum must be positive", req.id)));
        }
        let mut acc = 0.0_f64;
        for &w in &req.radial_passes {
            acc += w / sum;
            cumulative.push(acc.min(1.0));
        }
        if let Some(last) = cumulative.last_mut() {
            *last = 1.0;
        }
    }
    if req.spring_pass {
        cumulative.push(1.0);
    }

    // Determine exact circular sense (CW/CCW) from unified `DirectionPolicy`,
    // then derive axial direction (bottom-up vs top-down) from the universal helix law.
    let material_inside = matches!(req.kind, ThreadKind::External);
    let clockwise = !req.policy.walk_counter_clockwise(material_inside);

    // Universal helix law:
    //   Right-hand: CCW -> bottom-up (+Z), CW -> top-down (-Z)
    //   Left-hand:  CCW -> top-down (-Z),  CW -> bottom-up (+Z)
    let bottom_up = match req.handedness {
        Handedness::Right => !clockwise,
        Handedness::Left => clockwise,
    };

    // Turns needed to cover full thread length cleanly.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let turns = (thread_len / req.pitch).ceil().max(1.0) as usize;
    let total_z_span = turns as f64 * req.pitch;
    // Anchor bottom at `req.depth` so the thread reaches full depth without exceeding it.
    // For top-down passes (`!bottom_up`), start `0.125 * pitch` above `z_bot + total_z_span` so
    // the tangential lead-in drops onto `z_bot + total_z_span` and EVERY main half-turn drops by
    // exact `-0.5 * pitch` down to `z_bot` without clipping the final turn.
    let z_bot = req.depth;
    let lead_dz = req.pitch * 0.125;
    let z_start = if bottom_up {
        z_bot
    } else {
        z_bot + total_z_span + lead_dz
    };
    let z_dir = if bottom_up { 1.0 } else { -1.0 };
    let half_pitch = 0.5 * req.pitch;

    // Allow PathBuilder to cut up to z_bot (exact depth).
    let mut b = PathBuilder::new(req.settings, z_bot - 1e-4).with_arc_fitting(false);
    let mut dir_rep = DirectionReport::new(&req.policy);
    let cut_sense = req.policy.sense_of(material_inside, !clockwise);

    let tool_r = req.tool.radius();
    let final_orbit_radius = match req.kind {
        ThreadKind::Internal => (req.major_diameter - req.tool.diameter) / 2.0,
        ThreadKind::External => (req.minor_diameter + req.tool.diameter) / 2.0,
    };

    let c = req.center;
    let lead_r_ext = (tool_r * 0.6).clamp(1.2, 3.0);

    for &frac in &cumulative {
        let r_orbit = match req.kind {
            ThreadKind::Internal => (req.minor_diameter - req.tool.diameter) / 2.0 + frac * radial_depth,
            ThreadKind::External => (req.major_diameter + req.tool.diameter) / 2.0 - frac * radial_depth,
        };
        let p_east = P2::new(c.x + r_orbit, c.y);
        let p_west = P2::new(c.x - r_orbit, c.y);

        match req.kind {
            ThreadKind::Internal => {
                // Rapid to open bore center at safe_z, drop vertically down center (zero wall contact).
                b.hop_to(c)?;
                b.feed_to(P3::at(c, z_start), req.settings.plunge)?;
                // Tangential 180° arc lead-in from center `c` to `p_east` on thread orbit.
                // Semicircle center is midpoint between `c` and `p_east`.
                let lead_c = P2::new(c.x + 0.5 * r_orbit, c.y);
                let z_lead_in = (z_start + z_dir * (req.pitch * 0.125)).max(z_bot);
                // Match the main helix rotation sense so the transition at `p_east` is G1-tangent!
                b.helical_arc_to(c, p_east, z_lead_in, lead_c, clockwise)?;

                // Full helical turns (emitted as 180° half-turn helical arcs).
                let mut cur_z = z_lead_in;
                for _ in 0..turns {
                    let z_mid = (cur_z + z_dir * half_pitch).max(z_bot);
                    b.helical_arc_to(p_east, p_west, z_mid, c, clockwise)?;
                    let z_next = (z_mid + z_dir * half_pitch).max(z_bot);
                    b.helical_arc_to(p_west, p_east, z_next, c, clockwise)?;
                    cur_z = z_next;
                }

                // Tangential 180° arc lead-out from `p_east` back to open bore center `c` BEFORE Z lift.
                let z_lead_out = (cur_z + z_dir * (req.pitch * 0.125)).max(z_bot);
                b.helical_arc_to(p_east, c, z_lead_out, lead_c, clockwise)?;
                b.lift_to_safe()?;
            }
            ThreadKind::External => {
                // External lead-in/out from pure outside air tangent to `p_east`.
                // For CW external cut, tangent at `p_east` points `-Y`; for CCW, `+Y`.
                let tan_y = if clockwise { -1.0 } else { 1.0 };
                let lead_c = P2::new(c.x + r_orbit + lead_r_ext, c.y);
                // 90° lead-in starts at `(lead_c.x, lead_c.y - tan_y * lead_r_ext)` and sweeps
                // in the opposite curvature (`!clockwise`? Wait: check tangency at `p_east`!):
                // At `p_east = (lead_c.x - lead_r_ext, lead_c.y)`:
                //   If arc sweeps CW around `lead_c`: radius vector at `p_east` is `(-1, 0)`,
                //   CW tangent at `(-1, 0)` is `(0, +1)`.
                //   If arc sweeps CCW around `lead_c`: CCW tangent at `(-1, 0)` is `(0, -1)`!
                // Therefore, to arrive at `p_east` moving along `(0, tan_y)`, the arc around
                // `lead_c` must have `lead_cw = !clockwise`!
                let lead_cw = !clockwise;
                let p_entry = P2::new(lead_c.x, lead_c.y - tan_y * lead_r_ext);
                let p_exit = P2::new(lead_c.x, lead_c.y + tan_y * lead_r_ext);

                // Rapid to pure outside air point `p_entry`, descend vertically in air to `z_start`.
                b.hop_to(p_entry)?;
                b.feed_to(P3::at(p_entry, z_start), req.settings.plunge)?;
                let z_lead_in = (z_start + z_dir * (req.pitch * 0.125)).max(z_bot);
                b.helical_arc_to(p_entry, p_east, z_lead_in, lead_c, lead_cw)?;

                // Full helical turns (180° half-turn helical arcs).
                let mut cur_z = z_lead_in;
                for _ in 0..turns {
                    let z_mid = (cur_z + z_dir * half_pitch).max(z_bot);
                    b.helical_arc_to(p_east, p_west, z_mid, c, clockwise)?;
                    let z_next = (z_mid + z_dir * half_pitch).max(z_bot);
                    b.helical_arc_to(p_west, p_east, z_next, c, clockwise)?;
                    cur_z = z_next;
                }

                // Tangential 90° arc lead-out from `p_east` away into pure outside air `p_exit`.
                let z_lead_out = (cur_z + z_dir * (req.pitch * 0.125)).max(z_bot);
                b.helical_arc_to(p_east, p_exit, z_lead_out, lead_c, lead_cw)?;
                b.lift_to_safe()?;
            }
        }

        let helix_len = (turns as f64) * (2.0 * PI * r_orbit).hypot(req.pitch);
        dir_rep.pass(cut_sense, helix_len);
    }

    b.retract()?;
    b.validate()?;

    let dz_per_rad = z_dir * req.pitch / (2.0 * PI);
    let report = ThreadMillReport {
        clockwise,
        bottom_up,
        final_orbit_radius,
        pass_fractions: cumulative,
        turns_per_pass: turns,
        dz_per_rad,
    };
    let op = finish_with(
        &req.id,
        OpType::ThreadMill,
        req.tool,
        req.settings,
        b.into_segments(),
        Some(dir_rep),
    );
    Ok((op, report))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tm_tool(dia: f64, neck: f64, reach: f64) -> Tool {
        let mut t = Tool::thread_mill("T7", dia, neck, reach, 60.0);
        t.flutes = 3;
        t.rpm = 12_000.0;
        t
    }

    fn settings() -> Settings {
        Settings {
            stepover: 0.5,
            stepdown: 1.5,
            feed: 400.0,
            plunge: 150.0,
            safe_z: 3.0,
            retract_z: 10.0,
            rpm: None,
            pin_feed: false,
        }
    }

    #[test]
    fn internal_rh_is_ccw_bottom_up_and_external_rh_is_cw_top_down() {
        let tool = tm_tool(6.0, 3.8, 16.0);
        let req_in = ThreadMillRequest::new(
            "tm-in",
            &tool,
            settings(),
            P2::ORIGIN,
            ThreadKind::Internal,
            Handedness::Right,
            10.0,
            8.376,
            1.5,
            -10.0,
        );
        let (op_in, rep_in) = plan(&req_in).expect("internal RH plans");
        assert_eq!(op_in.kind, OpType::ThreadMill);
        assert!(!rep_in.clockwise, "internal RH climb must be CCW");
        assert!(rep_in.bottom_up, "internal RH climb must be bottom-up");
        assert!((rep_in.final_orbit_radius - 2.0).abs() < 1e-6);

        let req_ex = ThreadMillRequest::new(
            "tm-ex",
            &tool,
            settings(),
            P2::ORIGIN,
            ThreadKind::External,
            Handedness::Right,
            24.0,
            22.16,
            1.5,
            -10.0,
        );
        let (_, rep_ex) = plan(&req_ex).expect("external RH plans");
        assert!(rep_ex.clockwise, "external RH climb must be CW");
        assert!(!rep_ex.bottom_up, "external RH climb must be top-down");
    }

    #[test]
    fn internal_lh_is_ccw_top_down() {
        let tool = tm_tool(8.0, 5.0, 18.0);
        let req = ThreadMillRequest::new(
            "tm-lh",
            &tool,
            settings(),
            P2::ORIGIN,
            ThreadKind::Internal,
            Handedness::Left,
            12.0,
            10.106,
            1.75,
            -10.0,
        );
        let (_, rep) = plan(&req).expect("internal LH plans");
        assert!(!rep.clockwise, "internal LH climb must be CCW");
        assert!(!rep.bottom_up, "internal LH climb must be top-down");
    }

    #[test]
    fn refuses_oversized_internal_tool_and_non_thread_mill() {
        let big = tm_tool(9.0, 6.0, 16.0);
        let req = ThreadMillRequest::new(
            "tm-too-big",
            &big,
            settings(),
            P2::ORIGIN,
            ThreadKind::Internal,
            Handedness::Right,
            10.0,
            8.376,
            1.5,
            -10.0,
        );
        assert!(plan(&req).is_err());

        let flat = Tool::new("T1", ToolType::Flat, 6.0);
        let req_flat = ThreadMillRequest::new(
            "tm-flat",
            &flat,
            settings(),
            P2::ORIGIN,
            ThreadKind::Internal,
            Handedness::Right,
            10.0,
            8.376,
            1.5,
            -10.0,
        );
        assert!(plan(&req_flat).is_err());
    }
}
