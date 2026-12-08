//! Tools and cutting settings.
//!
//! A tool is described the way the contract describes it, and carries the derived
//! geometry the planners need (radius, and whether the cutter is flat — a ball or bull
//! nose cannot hold a given depth with its flanks, which matters for stepdown checks).
//!
//! ## The one cone
//!
//! A V-bit, a chamfer mill and an engraving bit are one shape: a cone that reaches
//! [`Tool::diameter`] at some depth below a point which may itself be truncated to a flat
//! ([`Tool::tip_diameter`]). [`ToolType::Cone`] is that shape and it is the **only** cone in
//! the build — engraving, V-carving and deburring all read the same outline from
//! [`Tool::half_width_at`] and [`Tool::depth_for_half_width`], so the planner, the simulation
//! and the verifier cannot disagree about what the cutter looks like. A cone planned as a flat
//! (which is what a V-bit used to be) is a cut whose depth is commanded rather than derived,
//! which is exactly the thing that makes lettering unmachinable.

use serde::{Deserialize, Serialize};

use crate::error::{Error, Result};

/// `tools[].type` in the contract.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ToolType {
    #[default]
    Flat,
    Ball,
    Bull,
    Drill,
    /// A cone: a V-bit, a chamfer mill, an engraving bit. Needs [`Tool::tip_angle`].
    Cone,
    /// Single-form or multi-form helical thread mill.
    ThreadMill,
    /// Radial/Woodruff/O-ring slotting cutter (e.g. Harvey 970393 1/4" 4-flute).
    SlotCutter,
    /// Angled dovetail undercut cutter.
    Dovetail,
    /// Spherical undercut ball cutter (>180° wrap on a reduced neck).
    Lollipop,
    /// Arbor-mounted slitting / cutoff saw.
    SlittingSaw,
    /// T-slot / keyseat undercut cutter.
    TSlot,
}

impl ToolType {
    pub fn as_str(self) -> &'static str {
        match self {
            ToolType::Flat => "flat",
            ToolType::Ball => "ball",
            ToolType::Bull => "bull",
            ToolType::Drill => "drill",
            ToolType::Cone => "cone",
            ToolType::ThreadMill => "thread_mill",
            ToolType::SlotCutter => "slot_cutter",
            ToolType::Dovetail => "dovetail",
            ToolType::Lollipop => "lollipop",
            ToolType::SlittingSaw => "slitting_saw",
            ToolType::TSlot => "t_slot",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tool {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: ToolType,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// The shank the spindle's collet holds, mm, when the job says which it is.
    ///
    /// Not the cutting diameter: a 1 mm cutter on a 1/8 in (3.175 mm) shank is ordinary, and a
    /// machine whose collets are a fixed table (the Carvera's S1..S6) cannot grip a shank it has
    /// no collet for. `None` means the job does not say, and a post must not infer a collet from
    /// the cutting diameter — it writes no collet operand at all.
    #[serde(default)]
    pub shank: Option<f64>,
    #[serde(default = "default_flutes")]
    pub flutes: u32,
    #[serde(default = "default_flute_length")]
    pub flute_length: f64,
    #[serde(default = "default_rpm")]
    pub rpm: f64,
    /// The full included angle of a [`ToolType::Cone`]'s point, degrees.
    ///
    /// `None` on every other shape, and refused by [`Tool::validate`] on a cone that has none:
    /// a cone without its angle is a tool whose groove width cannot be derived from its depth
    /// (or the other way round), which is the whole reason the shape exists.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    /// The flat left at a cone's point, mm: the truncated tip of the V-bits that are sold with
    /// one. 0 is a sharp point, which is what every other shape has and what a flat field means.
    #[serde(default, skip_serializing_if = "is_zero_tip")]
    pub tip_diameter: f64,
    /// **The radius at a bull nose's corner**, mm: the round between the cutter's flat underside
    /// and its flank.
    ///
    /// This is the number that decides what a finishing pass can reach. `0` is a square corner —
    /// a flat end mill, which leaves a step wherever the surface is not flat. `diameter / 2` is a
    /// full ball nose, whose whole tip is that corner. Anything between is a bull nose: flat out
    /// to `radius − corner_radius`, then rounded away.
    ///
    /// `None` on a cutter whose corner nobody stated, and then it is planned as its square-cornered
    /// self — the reading that never cuts outside what the real cutter would. A ball nose's corner
    /// is not a field: it *is* the radius, and [`Tool::corner_radius`] answers that whether or not
    /// the document says so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_radius: Option<f64>,
    /// Reduced neck diameter behind the cutting head, mm (`SlotCutter`, `Dovetail`, `Lollipop`,
    /// `TSlot`, `ThreadMill`). Governs radial undercut depth and overhang wall clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_diameter: Option<f64>,
    /// Axial reach from tip/bottom of head to the shank shoulder, mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_length: Option<f64>,
    /// Axial head thickness / kerf width, mm (`SlotCutter`, `SlittingSaw`, `TSlot`, `Dovetail`,
    /// `ThreadMill`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cut_thickness: Option<f64>,
    /// Arbor / hub diameter, mm (`SlittingSaw`). Bounds radial slit depth to
    /// `(diameter - arbor_diameter) / 2 - clearance`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arbor_diameter: Option<f64>,
    /// Flank angle from horizontal, degrees, for [`ToolType::Dovetail`] (e.g. 60°, 66°).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub undercut_angle_deg: Option<f64>,
    /// Included thread form angle, degrees, for [`ToolType::ThreadMill`] (default 60° ISO/UN).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread_angle_deg: Option<f64>,
    /// Minimum supported thread pitch, mm, for [`ToolType::ThreadMill`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread_pitch_min: Option<f64>,
    /// Maximum supported thread pitch, mm, for [`ToolType::ThreadMill`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread_pitch_max: Option<f64>,
}

/// `0.0` is a sharp point, and writing it would be writing a field that says nothing.
fn is_zero_tip(d: &f64) -> bool {
    d.abs() <= 0.0
}

fn default_flutes() -> u32 {
    2
}

fn default_flute_length() -> f64 {
    12.0
}

fn default_rpm() -> f64 {
    12_000.0
}

impl Tool {
    pub fn new(id: impl Into<String>, kind: ToolType, diameter: f64) -> Self {
        Tool {
            id: id.into(),
            kind,
            diameter,
            shank: None,
            flutes: default_flutes(),
            flute_length: default_flute_length(),
            rpm: default_rpm(),
            tip_angle: None,
            tip_diameter: 0.0,
            corner_radius: None,
            neck_diameter: None,
            neck_length: None,
            cut_thickness: None,
            arbor_diameter: None,
            undercut_angle_deg: None,
            thread_angle_deg: None,
            thread_pitch_min: None,
            thread_pitch_max: None,
        }
    }

    /// Single-form or multi-form helical thread mill.
    pub fn thread_mill(
        id: impl Into<String>,
        diameter: f64,
        neck_diameter: f64,
        neck_length: f64,
        thread_angle_deg: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::ThreadMill, diameter);
        t.neck_diameter = Some(neck_diameter);
        t.neck_length = Some(neck_length);
        t.flute_length = neck_length;
        t.thread_angle_deg = Some(thread_angle_deg);
        t
    }

    /// Radial/Woodruff/O-ring slotting cutter (e.g. Harvey 970393 1/4" 4-flute:
    /// `diameter=6.35`, `cut_thickness=1.19`, `neck_diameter=3.175`, `neck_length=12.7`).
    pub fn slot_cutter(
        id: impl Into<String>,
        diameter: f64,
        cut_thickness: f64,
        neck_diameter: f64,
        neck_length: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::SlotCutter, diameter);
        t.cut_thickness = Some(cut_thickness);
        t.neck_diameter = Some(neck_diameter);
        t.neck_length = Some(neck_length);
        t.flute_length = neck_length;
        t
    }

    /// Angled dovetail undercut cutter (`undercut_angle_deg` measured from horizontal, e.g. 60° or 66°).
    pub fn dovetail(
        id: impl Into<String>,
        diameter: f64,
        cut_thickness: f64,
        neck_diameter: f64,
        neck_length: f64,
        undercut_angle_deg: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::Dovetail, diameter);
        t.cut_thickness = Some(cut_thickness);
        t.neck_diameter = Some(neck_diameter);
        t.neck_length = Some(neck_length);
        t.flute_length = neck_length;
        t.undercut_angle_deg = Some(undercut_angle_deg);
        t
    }

    /// Spherical undercut ball cutter (>180° wrap on a reduced neck).
    pub fn lollipop(
        id: impl Into<String>,
        diameter: f64,
        neck_diameter: f64,
        neck_length: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::Lollipop, diameter);
        t.neck_diameter = Some(neck_diameter);
        t.neck_length = Some(neck_length);
        t.flute_length = neck_length;
        t
    }

    /// Arbor-mounted slitting / cutoff saw.
    pub fn slitting_saw(
        id: impl Into<String>,
        diameter: f64,
        kerf: f64,
        arbor_diameter: f64,
        reach: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::SlittingSaw, diameter);
        t.cut_thickness = Some(kerf);
        t.arbor_diameter = Some(arbor_diameter);
        t.neck_length = Some(reach);
        t.flute_length = reach;
        t
    }

    /// T-slot / keyseat undercut cutter.
    pub fn t_slot(
        id: impl Into<String>,
        diameter: f64,
        cut_thickness: f64,
        neck_diameter: f64,
        neck_length: f64,
    ) -> Self {
        let mut t = Tool::new(id, ToolType::TSlot, diameter);
        t.cut_thickness = Some(cut_thickness);
        t.neck_diameter = Some(neck_diameter);
        t.neck_length = Some(neck_length);
        t.flute_length = neck_length;
        t
    }

    /// True for side-cutting undercut tools that must never plunge vertically into solid stock.
    pub fn is_side_cutter(&self) -> bool {
        matches!(
            self.kind,
            ToolType::SlotCutter | ToolType::Dovetail | ToolType::SlittingSaw | ToolType::TSlot
        )
    }

    /// True for specialized undercut / thread-milling tools that require dedicated kinematics.
    pub fn is_undercut_or_thread(&self) -> bool {
        matches!(
            self.kind,
            ToolType::ThreadMill
                | ToolType::SlotCutter
                | ToolType::Dovetail
                | ToolType::Lollipop
                | ToolType::SlittingSaw
                | ToolType::TSlot
        )
    }

    /// Maximum safe radial cut depth behind the cutting rim before the neck or arbor contacts the
    /// overhanging wall, leaving at least `clearance` mm of radial margin.
    pub fn max_radial_reach(&self, clearance: f64) -> Option<f64> {
        let c = clearance.max(0.0);
        match self.kind {
            ToolType::SlittingSaw => {
                let arbor = self.arbor_diameter?;
                Some(((self.diameter - arbor) / 2.0 - c).max(0.0))
            }
            ToolType::SlotCutter
            | ToolType::Dovetail
            | ToolType::Lollipop
            | ToolType::TSlot
            | ToolType::ThreadMill => {
                let neck = self.neck_diameter?;
                Some(((self.diameter - neck) / 2.0 - c).max(0.0))
            }
            _ => None,
        }
    }

    /// **The radius at the cutter's corner**, mm: `0` for a square corner, `radius()` for a ball
    /// nose, and whatever a bull nose states in between.
    ///
    /// One number, one place. A ball nose answers its own radius because that is what a ball's
    /// corner *is* — a document that omits the field for a ball is not a document that says the
    /// ball has a square corner. A bull nose with no stated corner answers `0`, the reading that
    /// never cuts outside the real cutter, and a note says so where one is planned.
    pub fn corner(&self) -> f64 {
        let r = self.radius();
        match self.kind {
            ToolType::Ball => r.max(0.0),
            ToolType::Bull => self.corner_radius.filter(|c| c.is_finite() && *c > 0.0).unwrap_or(0.0).clamp(0.0, r.max(0.0)),
            _ => 0.0,
        }
    }

    /// A cone cutter: a V-bit, a chamfer mill or an engraving bit.
    ///
    /// `diameter` is the waist — the widest the cone ever cuts, which is what a library lists —
    /// and `tip_angle` the **full included** angle of the point, degrees. `tip_diameter` is the
    /// flat the point is truncated to, mm; 0 is a sharp point.
    pub fn cone(id: impl Into<String>, diameter: f64, tip_angle: f64, tip_diameter: f64) -> Self {
        let mut t = Tool::new(id, ToolType::Cone, diameter);
        t.tip_angle = Some(tip_angle);
        t.tip_diameter = tip_diameter.max(0.0);
        t
    }

    /// The flat left at the point, mm.
    pub fn with_tip_diameter(mut self, tip_diameter: f64) -> Self {
        self.tip_diameter = tip_diameter.max(0.0);
        self
    }

    /// The shank this tool is held by, mm, for a machine whose collets are a fixed table.
    pub fn with_shank(mut self, shank: f64) -> Self {
        self.shank = Some(shank);
        self
    }

    /// Flat 6 mm three-flute, the default cutter for a small aluminium part.
    pub fn default_flat() -> Self {
        let mut t = Tool::new("T1", ToolType::Flat, 6.0);
        t.flutes = 3;
        t
    }

    pub fn radius(&self) -> f64 {
        self.diameter / 2.0
    }

    /// Flute count, for an advisor or a command line that knows better than the default.
    pub fn with_flutes(mut self, flutes: u32) -> Self {
        self.flutes = flutes;
        self
    }

    /// Spindle speed, for an advisor or a command line that knows better than the default.
    pub fn with_rpm(mut self, rpm: f64) -> Self {
        self.rpm = rpm;
        self
    }

    pub fn is_flat(&self) -> bool {
        matches!(self.kind, ToolType::Flat)
    }

    pub fn is_drill(&self) -> bool {
        matches!(self.kind, ToolType::Drill)
    }

    /// Whether this cutter is a cone — a V-bit, a chamfer mill, an engraving bit.
    pub fn is_cone(&self) -> bool {
        matches!(self.kind, ToolType::Cone)
    }

    /// The **half** angle of a cone's point, radians: `tip_angle / 2`, which is the angle every
    /// formula here is written against. `None` on a shape that is not a cone, and on a cone whose
    /// angle is missing or out of range (the same condition [`Tool::validate`] refuses).
    pub fn half_angle(&self) -> Option<f64> {
        let deg = self.tip_angle?;
        if !deg.is_finite() || deg <= 0.0 || deg >= 180.0 {
            return None;
        }
        Some(deg.to_radians() / 2.0)
    }

    /// The radius of the flat at a cone's point, mm: 0 for a sharp point.
    pub fn tip_radius(&self) -> f64 {
        if self.is_cone() { (self.tip_diameter / 2.0).max(0.0) } else { 0.0 }
    }

    /// How far below its point a cone reaches its full [`Tool::diameter`] — the waist, mm.
    ///
    /// Past this depth the cutter is a cylinder: a library lists a V-bit's *waist* as its
    /// diameter, and the cone ends where the flutes stop reaching it. `None` for a sharp cone of
    /// zero *waist* taper (impossible in practice) and for a shape that is not a cone.
    pub fn cone_depth(&self) -> Option<f64> {
        let half = self.half_angle()?;
        let tan = half.tan();
        if tan <= 1e-9 {
            return None;
        }
        Some(((self.radius() - self.tip_radius()).max(0.0)) / tan)
    }

    /// The half-width of the groove a cone leaves at `depth` mm **below the point** (a positive
    /// number of millimetres into the material), mm.
    ///
    /// This is the outline every consumer reads: the planner offsets by it, the simulation sweeps
    /// it and the verifier measures against it. Below the waist it stops growing, because past
    /// [`Tool::cone_depth`] the cutter is a cylinder of its own diameter and cannot cut wider than
    /// that however deep it goes.
    pub fn half_width_at(&self, depth: f64) -> Option<f64> {
        let half = self.half_angle()?;
        if !depth.is_finite() || depth < 0.0 {
            return None;
        }
        let tip = self.tip_radius();
        let waist = self.cone_depth().unwrap_or(0.0);
        Some((tip + depth.min(waist) * half.tan()).min(self.radius()))
    }

    /// The depth below a cone's point at which it is exactly `half_width` mm wide, mm.
    ///
    /// `None` when the flat at the point is already wider than that (the cone cannot cut a
    /// groove narrower than its own tip, and pretending it can is a gouge), and on a shape that
    /// is not a cone.
    pub fn depth_for_half_width(&self, half_width: f64) -> Option<f64> {
        let half = self.half_angle()?;
        let tan = half.tan();
        if !half_width.is_finite() || tan <= 1e-9 {
            return None;
        }
        let tip = self.tip_radius();
        if half_width + 1e-12 < tip {
            return None;
        }
        let waist = self.cone_depth().unwrap_or(f64::INFINITY);
        Some(((half_width - tip) / tan).min(waist))
    }

    /// The depth below a cone's point at which its groove is `width` mm wide, mm: the V-carve
    /// formula, `depth = (width / 2 − tip_radius) / tan(α / 2)`.
    pub fn depth_for_width(&self, width: f64) -> Option<f64> {
        self.depth_for_half_width(width / 2.0)
    }

    /// **The depth a commanded edge break needs, mm below the surface** — the relation a deburr
    /// pass is planned from, and the one number its simulation and its check are judged against.
    ///
    /// `width` is the break measured **across the corner**: the groove the pass leaves is that wide,
    /// centred on the edge, so `width/2` of the top face comes off and the wall loses
    /// [`Tool::edge_break_legs`]' wall leg. One relation per shape, both read from the same outline
    /// the offset and the simulation use:
    ///
    /// * a **cone** of included angle θ: `depth = (width/2 − tip_radius) / tan(θ/2)` — the same
    ///   `depth_for_width` an engraving uses, because it is the same groove;
    /// * a **ball nose** of radius `r`: `depth = r − sqrt(r² − (width/2)²)`, the chord's sagitta —
    ///   the ball's surface reaches `width/2` from its axis at that depth and at no other;
    /// * anything else: `None`. A flat-ended cutter's corner is square whatever depth it is sent to,
    ///   so no depth makes a bevel out of it.
    pub fn edge_break_depth(&self, width: f64) -> Option<f64> {
        if !width.is_finite() || width <= 0.0 {
            return None;
        }
        match self.kind {
            // **A cone: the relation itself, with no cap at the waist.** `depth_for_width` clamps
            // to the point's own cone, which is right for a V-carve — a carve deeper than the
            // flank would be a slot, and a carve has no reason to ask for one. A deburr is asked
            // for a *break*, and a break this bit's flank cannot reach is not something the
            // relation may quietly shrink: the pass is driven to the depth the width asks for,
            // the waist finding (`ops::deburr`) says the flank runs out there, and `cam.verify`
            // then measures the square corner the pass really left. Clamping here would plan half
            // a bevel, call it done and leave the operator to discover the rest on the part.
            ToolType::Cone => {
                let tan = self.half_angle()?.tan();
                if tan <= 1e-9 {
                    return None;
                }
                let half_width = width / 2.0;
                let tip = self.tip_radius();
                if half_width + 1e-12 < tip {
                    return None;
                }
                Some((half_width - tip) / tan)
            }
            ToolType::Ball => {
                let half = width / 2.0;
                let r = self.radius();
                if half > r + 1e-12 {
                    return None;
                }
                Some(r - (r * r - half * half).max(0.0).sqrt())
            }
            _ => None,
        }
    }

    /// Default radial tip offset into the air side for flank-engagement chamfering, mm.
    ///
    /// A real chamfer mill carries a flat tip (`tip_diameter > 0`) where surface speed is zero
    /// and the bottom is not a cutting flute. Offsetting the cutter centerline into open air by
    /// `tip_offset > tip_radius` keeps the dead flat tip safely clear below the bevel while the
    /// angled cutting flutes engage the arris cleanly at full bevel geometry.
    ///
    /// Sharp zero-tip V-bits (`tip_diameter == 0`) and ball noses return `0.0`.
    pub fn default_chamfer_tip_offset(&self, top_leg: f64) -> f64 {
        if self.kind != ToolType::Cone {
            return 0.0;
        }
        let tip = self.tip_radius();
        if tip <= 1e-6 {
            return 0.0;
        }
        let leg = top_leg.max(0.0);
        // Scale radial flank clearance by tan²(half_angle) so 90° chamfer mills keep a full
        // 0.55 mm radial flank offset (clearing concave uncut fillets cleanly), while steep 60°/30°
        // V-bits keep axial immersion modest so they don't dive deep enough to clip holding tabs.
        let tan = self.half_angle().map_or(1.0, f64::tan).max(0.1);
        let flank_margin = (0.55 * tan * tan).clamp(0.10, 0.55);
        // Leave the full bevel leg below the cone waist when the tool radius permits.
        let waist_room = (self.radius() - leg - 0.05).max(0.0);
        let target = tip + flank_margin;
        if waist_room <= tip {
            waist_room
        } else {
            target.min(waist_room)
        }
    }

    /// Depth below the upper face needed for an edge break of `width` (`top_leg = width / 2`)
    /// when the cutter axis is offset radially into the air side by `tip_offset` mm.
    ///
    /// For a cone of half-angle `α/2`:
    /// `depth = (tip_offset + width/2 − tip_radius) / tan(α/2)`.
    /// When `tip_offset == 0.0`, this reduces identically to [`Tool::edge_break_depth`].
    /// When `tip_offset >= tip_radius`, the flat tip sits completely in open air and the bevel
    /// cut into the part has exact legs `top_leg = width/2` and `wall_leg = top_leg / tan(α/2)`
    /// with zero tip-flat loss.
    pub fn edge_break_depth_at_offset(&self, width: f64, tip_offset: f64) -> Option<f64> {
        if !width.is_finite() || width <= 0.0 || !tip_offset.is_finite() || tip_offset < 0.0 {
            return None;
        }
        match self.kind {
            ToolType::Cone => {
                let tan = self.half_angle()?.tan();
                if tan <= 1e-9 {
                    return None;
                }
                let reach = width / 2.0 + tip_offset;
                let tip = self.tip_radius();
                if reach + 1e-12 < tip {
                    return None;
                }
                Some((reach - tip) / tan)
            }
            ToolType::Ball => self.edge_break_depth(width),
            _ => None,
        }
    }

    /// The `(top_leg, wall_leg)` bevel dimensions produced on the part at radial air-side offset
    /// `tip_offset` mm.
    pub fn edge_break_legs_at_offset(&self, width: f64, tip_offset: f64) -> Option<(f64, f64)> {
        let depth = self.edge_break_depth_at_offset(width, tip_offset)?;
        match self.kind {
            ToolType::Cone => {
                let tan = self.half_angle()?.tan();
                let off = tip_offset.max(0.0);
                let waist = self.cone_depth().unwrap_or(f64::INFINITY);
                let top_radius = self.half_width_at(depth).unwrap_or(self.radius());
                let top_leg = (top_radius - off).max(0.0).min(width / 2.0);
                let wall_z = if off >= self.tip_radius() {
                    depth - (off - self.tip_radius()) / tan
                } else {
                    depth
                };
                let wall_leg = wall_z.clamp(0.0, waist);
                Some((top_leg, wall_leg))
            }
            ToolType::Ball => self.edge_break_legs(width),
            _ => None,
        }
    }

    /// **The two legs of the bevel a break of `width` leaves**, mm: `(along the top face, down the
    /// wall)`, or `None` for a cutter that cannot cut one.
    ///
    /// The groove is centred on the edge, so the top face always loses exactly half the commanded
    /// width — that half is the command's own definition, whatever the shape. The wall leg is the
    /// depth: the flank's own reach down the wall at the axis, which for a cone is
    /// `tip_radius + depth · tan(α/2)` from the axis out to the surface and for a ball is the
    /// sagitta again. These are the two numbers the mesh can be measured against and the two the
    /// plan's note prints, so the sentence and the picture cannot disagree.
    pub fn edge_break_legs(&self, width: f64) -> Option<(f64, f64)> {
        let depth = self.edge_break_depth(width)?;
        // **The top face loses what the shape can reach sideways, which is not always half the
        // break.** A cone whose flank has run out at its waist (a break deeper than the point's own
        // cone) is a cylinder above the waist: it breaks the surface back by the waist radius and
        // no further, whatever depth the pass is driven to. Printing the commanded half there
        // would promise a bevel the pass cannot cut — the number in the note and the number the
        // mesh measures have to be the same number.
        let top = match self.kind {
            ToolType::Cone => self.half_width_at(depth).map_or(width / 2.0, |reach| reach.min(width / 2.0)),
            _ => width / 2.0,
        };
        Some((top, depth))
    }

    /// The radius a planner offsets a path by, at `depth` mm below the point, mm.
    ///
    /// A cone is offset by its groove half-width at that depth — a V-bit follows a line with its
    /// *tip* on it, and at 0.5 mm down it is 0.5 mm × tan(α/2) wide, not its waist. Every other
    /// shape is offset by its radius, which is what every program in this build was planned with.
    pub fn cut_radius(&self, depth: f64) -> f64 {
        if self.is_cone() {
            self.half_width_at(depth.abs()).unwrap_or_else(|| self.radius())
        } else {
            self.radius()
        }
    }

    pub fn validate(&self) -> Result<()> {
        if !self.diameter.is_finite() || self.diameter <= 0.0 {
            return Err(Error::config(format!(
                "tool {}: diameter must be positive, got {}",
                self.id, self.diameter
            )));
        }
        if self.flutes == 0 {
            return Err(Error::config(format!("tool {}: flutes must be >= 1", self.id)));
        }
        if !self.flute_length.is_finite() || self.flute_length <= 0.0 {
            return Err(Error::config(format!(
                "tool {}: flute_length must be positive",
                self.id
            )));
        }
        if !self.rpm.is_finite() || self.rpm <= 0.0 {
            return Err(Error::config(format!("tool {}: rpm must be positive", self.id)));
        }
        // A cone is a shape whose every useful number comes from its angle, so a cone without a
        // usable one is refused here rather than planned as a cylinder nobody asked for.
        if self.is_cone() {
            if self.half_angle().is_none() {
                return Err(Error::config(format!(
                    "tool {}: a cone (V-bit, chamfer mill, engraving bit) needs an included tip angle \
                     between 0 and 180°, and this one has {}",
                    self.id,
                    self.tip_angle.map_or_else(|| "none".to_string(), |a| format!("{a}°"))
                )));
            }
            if !self.tip_diameter.is_finite() || self.tip_diameter < 0.0 {
                return Err(Error::config(format!(
                    "tool {}: the flat at a cone's point is a width in millimetres, so it is zero or \
                     positive, not {}",
                    self.id, self.tip_diameter
                )));
            }
            if self.tip_diameter >= self.diameter {
                return Err(Error::config(format!(
                    "tool {}: the flat at the point ({:.3} mm) is as wide as the cutter ({:.3} mm), so \
                     there is no cone at all — that is a flat cutter",
                    self.id, self.tip_diameter, self.diameter
                )));
            }
        } else if self.tip_angle.is_some() {
            return Err(Error::config(format!(
                "tool {}: a tip angle describes a cone, and this tool is a {} — give it \
                 `type: \"cone\"` or drop the angle",
                self.id,
                self.kind.as_str()
            )));
        }
        match self.kind {
            ToolType::SlotCutter | ToolType::TSlot => {
                let th = self.cut_thickness.unwrap_or(0.0);
                if !th.is_finite() || th <= 0.0 {
                    return Err(Error::config(format!(
                        "tool {}: {} requires positive cut_thickness, got {:?}",
                        self.id,
                        self.kind.as_str(),
                        self.cut_thickness
                    )));
                }
                let neck = self.neck_diameter.unwrap_or(0.0);
                if !neck.is_finite() || neck <= 0.0 || neck >= self.diameter {
                    return Err(Error::config(format!(
                        "tool {}: {} requires neck_diameter in (0, diameter={:.3}), got {:?}",
                        self.id,
                        self.kind.as_str(),
                        self.diameter,
                        self.neck_diameter
                    )));
                }
                if let Some(len) = self.neck_length {
                    if !len.is_finite() || len < th {
                        return Err(Error::config(format!(
                            "tool {}: neck_length ({len:.3}) must be >= cut_thickness ({th:.3})",
                            self.id
                        )));
                    }
                }
            }
            ToolType::Dovetail => {
                let th = self.cut_thickness.unwrap_or(0.0);
                if !th.is_finite() || th <= 0.0 {
                    return Err(Error::config(format!(
                        "tool {}: dovetail requires positive cut_thickness, got {:?}",
                        self.id, self.cut_thickness
                    )));
                }
                let neck = self.neck_diameter.unwrap_or(0.0);
                if !neck.is_finite() || neck <= 0.0 || neck >= self.diameter {
                    return Err(Error::config(format!(
                        "tool {}: dovetail requires neck_diameter in (0, diameter={:.3}), got {:?}",
                        self.id, self.diameter, self.neck_diameter
                    )));
                }
                let ang = self.undercut_angle_deg.unwrap_or(0.0);
                if !ang.is_finite() || ang <= 10.0 || ang >= 89.0 {
                    return Err(Error::config(format!(
                        "tool {}: dovetail requires undercut_angle_deg in (10, 89), got {:?}",
                        self.id, self.undercut_angle_deg
                    )));
                }
            }
            ToolType::Lollipop => {
                let neck = self.neck_diameter.unwrap_or(0.0);
                if !neck.is_finite() || neck <= 0.0 || neck >= self.diameter {
                    return Err(Error::config(format!(
                        "tool {}: lollipop requires neck_diameter in (0, diameter={:.3}), got {:?}",
                        self.id, self.diameter, self.neck_diameter
                    )));
                }
            }
            ToolType::SlittingSaw => {
                let th = self.cut_thickness.unwrap_or(0.0);
                if !th.is_finite() || th <= 0.0 {
                    return Err(Error::config(format!(
                        "tool {}: slitting_saw requires positive cut_thickness (kerf), got {:?}",
                        self.id, self.cut_thickness
                    )));
                }
                let arbor = self.arbor_diameter.unwrap_or(0.0);
                if !arbor.is_finite() || arbor <= 0.0 || arbor >= self.diameter {
                    return Err(Error::config(format!(
                        "tool {}: slitting_saw requires arbor_diameter in (0, diameter={:.3}), got {:?}",
                        self.id, self.diameter, self.arbor_diameter
                    )));
                }
            }
            ToolType::ThreadMill => {
                if let Some(neck) = self.neck_diameter {
                    if !neck.is_finite() || neck <= 0.0 || neck >= self.diameter {
                        return Err(Error::config(format!(
                            "tool {}: thread_mill neck_diameter ({neck:.3}) must be in (0, {:.3})",
                            self.id, self.diameter
                        )));
                    }
                }
                if let Some(ang) = self.thread_angle_deg {
                    if !ang.is_finite() || ang <= 20.0 || ang >= 120.0 {
                        return Err(Error::config(format!(
                            "tool {}: thread_angle_deg ({ang:.1}) out of valid range (20..120)",
                            self.id
                        )));
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// `operations[].settings` in the contract, and the numbers the planners use.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Radial engagement between passes, mm.
    pub stepover: f64,
    /// Axial depth per pass, mm (positive).
    pub stepdown: f64,
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge / entry feed, mm/min.
    pub plunge: f64,
    /// Clearance plane the tool hops to between nearby features, mm above stock top.
    pub safe_z: f64,
    /// Full retract plane, mm above stock top. Never below `safe_z`.
    pub retract_z: f64,
    /// Spindle speed this operation runs at, rpm, when it is not the tool's own.
    ///
    /// A per-operation speed exists because two passes of one job need not run at one speed:
    /// a 6 mm roughing pass and a 1 mm finishing pass on the same cutter are the ordinary
    /// case. `None` is "the tool's `rpm`", which is what every job with no per-operation
    /// number has always run at, so a post writes no second `M3` line for it.
    pub rpm: Option<f64>,
    /// True when the operator explicitly pinned `feed` for this operation: engagement/chip-thinning
    /// scaling must never alter a pinned feed (neither derating it down nor accelerating it up).
    #[serde(default, skip_serializing_if = "is_false")]
    pub pin_feed: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            stepover: 2.0,
            stepdown: 1.0,
            feed: 800.0,
            plunge: 200.0,
            safe_z: 5.0,
            retract_z: 10.0,
            rpm: None,
            pin_feed: false,
        }
    }
}

impl Settings {
    pub fn validate(&self) -> Result<()> {
        for (name, v) in [
            ("stepover", self.stepover),
            ("stepdown", self.stepdown),
            ("feed", self.feed),
            ("plunge", self.plunge),
            ("safe_z", self.safe_z),
            ("retract_z", self.retract_z),
        ] {
            if !v.is_finite() {
                return Err(Error::config(format!("settings.{name} is not a number")));
            }
        }
        if self.stepover <= 0.0 {
            return Err(Error::config("settings.stepover must be positive"));
        }
        if self.stepdown <= 0.0 {
            return Err(Error::config("settings.stepdown must be positive"));
        }
        if self.feed <= 0.0 || self.plunge <= 0.0 {
            return Err(Error::config("settings.feed and settings.plunge must be positive"));
        }
        if self.safe_z <= 0.0 {
            return Err(Error::config("settings.safe_z must be above the stock top"));
        }
        if self.retract_z < self.safe_z {
            return Err(Error::config(format!(
                "settings.retract_z ({}) must be at or above settings.safe_z ({})",
                self.retract_z, self.safe_z
            )));
        }
        if let Some(rpm) = self.rpm {
            if !rpm.is_finite() || rpm <= 0.0 {
                return Err(Error::config(
                    "settings.rpm must be a positive spindle speed (or absent for the tool's own)",
                ));
            }
        }
        Ok(())
    }

    /// Largest stepover that still clears material with a cutter of this radius.
    pub fn effective_stepover(&self, tool: &Tool) -> f64 {
        self.stepover.min(tool.diameter * 0.95).max(0.05)
    }
}

/// Tool + settings: what one operation needs in order to plan.
#[derive(Clone, Debug)]
pub struct Cut<'a> {
    pub tool: &'a Tool,
    pub settings: Settings,
}

impl<'a> Cut<'a> {
    pub fn new(tool: &'a Tool, settings: Settings) -> Self {
        Cut { tool, settings }
    }

    pub fn radius(&self) -> f64 {
        self.tool.radius()
    }

    pub fn stepover(&self) -> f64 {
        self.settings.effective_stepover(self.tool)
    }

    pub fn stepdown(&self) -> f64 {
        self.settings.stepdown
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_the_brief_example() {
        let s = Settings::default();
        assert_eq!(s.stepover, 2.0);
        assert_eq!(s.stepdown, 1.0);
        assert_eq!(s.feed, 800.0);
        assert_eq_f64(s.plunge, 200.0);
        assert_eq_f64(s.safe_z, 5.0);
        assert_eq_f64(s.retract_z, 10.0);
        s.validate().expect("defaults are valid");
    }

    fn assert_eq_f64(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-12, "{a} != {b}");
    }

    #[test]
    fn retract_below_safe_is_rejected() {
        let s = Settings {
            safe_z: 10.0,
            retract_z: 5.0,
            ..Settings::default()
        };
        assert!(s.validate().is_err());
    }

    #[test]
    fn zero_stepover_is_rejected() {
        let s = Settings {
            stepover: 0.0,
            ..Settings::default()
        };
        assert!(s.validate().is_err());
    }

    /// No per-operation speed is the default, and a bad one is refused where the job is made
    /// rather than posted as a dead `M3 S0`.
    #[test]
    fn a_per_operation_rpm_is_optional_and_positive() {
        assert_eq!(Settings::default().rpm, None);
        let mut s = Settings { rpm: Some(9_000.0), ..Settings::default() };
        s.validate().expect("a positive speed is valid");
        s.rpm = Some(0.0);
        assert!(s.validate().is_err());
        s.rpm = Some(f64::NAN);
        assert!(s.validate().is_err());
        s.rpm = None;
        s.validate().expect("absent is the tool's own speed");
    }

    /// **The edge-break relation, one shape at a time.** A 90° V-bit needs `width/2` of depth for a
    /// break of `width`; a ball nose needs the chord's sagitta, which is shallower than the V's for
    /// the same width; a flat has no relation at all, because it has no flank.
    #[test]
    fn an_edge_break_derives_its_depth_from_the_shape_that_cuts_it() {
        // 90° chamfer mill with a 0.1 mm flat: half of 0.5 is 0.25, so the depth is
        // (0.25 − 0.05) / tan45° = 0.20. (The flat at the point is material the cone does not cut.)
        let v = Tool::cone("T2", 6.0, 90.0, 0.1);
        let d = v.edge_break_depth(0.5).expect("a 90° bit breaks an edge");
        assert!((d - 0.20).abs() < 1e-9, "{d}");
        assert!((v.edge_break_legs(0.5).expect("legs").0 - 0.25).abs() < 1e-9, "the top face always loses half the break");
        // The 60° bit of the same waist is steeper: (0.25 − 0.05) / tan30° = 0.3464.
        let steep = Tool::cone("T4", 6.0, 60.0, 0.1);
        let s = steep.edge_break_depth(0.5).expect("a 60° bit too");
        assert!((s - 0.2 / 30.0_f64.to_radians().tan()).abs() < 1e-9, "{s}");
        assert!(s > d, "a steeper point needs more depth for the same width");
        // A ball nose: r − sqrt(r² − (w/2)²), 1.5875 − sqrt(1.5875² − 0.0625) = 0.0198.
        let ball = Tool::new("T3", ToolType::Ball, 3.175);
        ball.validate().expect("a ball");
        let b = ball.edge_break_depth(0.5).expect("a ball breaks an edge");
        let want = 3.175 / 2.0 - ((3.175 / 2.0_f64).powi(2) - 0.0625).sqrt();
        assert!((b - want).abs() < 1e-12, "{b} vs {want}");
        assert!(b < d, "a ball is shallower than a 90° V for the same break: {b} vs {d}");
        // A flat has no flank and no relation: no depth makes a bevel.
        assert_eq!(Tool::default_flat().edge_break_depth(0.5), None, "a flat cannot chamfer");
        assert_eq!(Tool::default_flat().edge_break_legs(0.5), None);
        // A break wider than the ball's own diameter has no chord.
        assert_eq!(ball.edge_break_depth(4.0), None, "wider than the ball");
        // And a break narrower than the cone's own flat is already cut by the flat.
        let blunt = Tool::cone("T5", 6.0, 90.0, 0.6);
        assert_eq!(blunt.edge_break_depth(0.4), None, "a 0.6 mm flat cannot cut a 0.4 mm groove");
    }

    /// The three shapes' rises are the one outline the planner, the simulation and the check read:
    /// at the commanded break's half-width, a cone's surface stands exactly `depth` above its point
    /// and a ball's exactly the sagitta above its lowest point.
    #[test]
    fn each_shape_rises_to_the_break_it_was_planned_for() {
        let width = 0.5;
        let v = Tool::cone("T2", 6.0, 90.0, 0.0);
        let d = v.edge_break_depth(width).expect("depth");
        let half = v.half_width_at(d).expect("half width");
        assert!((half - width / 2.0).abs() < 1e-9, "the cone is {half} wide at {d} mm");
        // A ball: the surface at half the break above the lowest point is `depth` below it.
        let ball = Tool::new("T3", ToolType::Ball, 3.175);
        let bd = ball.edge_break_depth(width).expect("depth");
        let r = ball.radius();
        let rise = r - (r * r - (width / 2.0) * (width / 2.0)).max(0.0).sqrt();
        assert!((bd - rise).abs() < 1e-12, "the ball's surface reaches the break at the sagitta");
    }
}