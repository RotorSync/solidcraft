//! The `toolpath.json` document, exactly as `docs/BRIEF.md` defines it.
//!
//! Rules this module enforces by construction:
//!
//! - `segments[].to` is an absolute `[x, y, z]` in the stock frame;
//! - a `feed` segment always carries its own rate (an `arc` does not: the contract's arc
//!   example has no rate, and the operation's `settings.feed` is the rate for every
//!   cutting arc — this crate never varies it within an operation);
//! - optional fields are defaulted on read and unknown fields are ignored, so an older
//!   viewer keeps working against a newer generator.

use serde::{Deserialize, Serialize};

use crate::tool::{Settings, Tool};
use crate::SCHEMA;

/// `operations[].type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OpType {
    Face,
    Pocket,
    Contour,
    Drill,
    /// Circle milling: a round hole cut by a cutter smaller than the hole.
    Bore,
    /// Adaptive clearing: a constant-engagement spiral that never slots.
    Adaptive,
    /// **Level-set roughing: Z levels stepped down through the part's own height map**, each one
    /// cleared adaptively to a stock allowance and welded into one operation. The bulk-removal pass
    /// a relief gets before the finishing passes follow its surface.
    Rough3D,
    /// A path the caller drew: the cutter follows the line and arcs it was given, on the
    /// line or offset from it, instead of clearing an area.
    Trace,
    /// A cone following a region's own boundary at one depth: a groove whose width is the cone's
    /// width at that depth, and whose walls are the cone's own slope.
    Engrave,
    /// A cone widening into a region: the depth at each point is derived from how wide the region
    /// is there, so the cone's upper edge meets the boundary the whole way round.
    VCarve,
    /// **Constant-Z finishing: planar passes at a series of Z heights, each following the part's
    /// own cross-section there.** The pass that finishes a wall too steep for a raster to reach.
    Waterline,
    /// **Parallel finishing: evenly spaced passes across a surface**, the tool's point riding the
    /// part's own surface along each one. The pass that finishes the shallow ground a constant-Z
    /// contour leaves as steps.
    Parallel,
    /// **Pencil finishing: a pass along what the passes before it could not reach** — the internal
    /// corners and fillets at or below the cutter's own corner radius.
    Pencil,
    /// **Deburring: a chamfer mill or a ball nose on the rim a cut left standing**, one level, with
    /// the depth derived from the commanded edge break (`Tool::edge_break_depth`).
    Deburr,
    /// **Thread milling: helical interpolation of internal or external threads** with exact pitch
    /// and handedness.
    ThreadMill,
    /// **Radial or horizontal slotting**: O-ring grooves, cutoff slits, and T-slots cut with
    /// side-cutting tools entering strictly from open air or a pre-cleared cavity.
    Slot,
    /// **Undercut milling**: dovetail grooves and lollipop back-chamfers beneath overhanging lips.
    Undercut,
}

impl OpType {
    pub fn as_str(self) -> &'static str {
        match self {
            OpType::Face => "face",
            OpType::Pocket => "pocket",
            OpType::Contour => "contour",
            OpType::Drill => "drill",
            OpType::Bore => "bore",
            OpType::Adaptive => "adaptive",
            OpType::Rough3D => "rough3d",
            OpType::Trace => "trace",
            OpType::Engrave => "engrave",
            OpType::VCarve => "vcarve",
            OpType::Waterline => "waterline",
            OpType::Parallel => "parallel",
            OpType::Pencil => "pencil",
            OpType::Deburr => "deburr",
            OpType::ThreadMill => "thread_mill",
            OpType::Slot => "slot",
            OpType::Undercut => "undercut",
        }
    }

    /// Whether this operation follows the part's **surface** rather than a face, a level or a loop:
    /// the ones that read a [`crate::surface::HeightMap`] instead of a [`crate::region::Region`].
    /// Level-set roughing is one of them: it is planned on the same map the finishing passes follow,
    /// one level at a time.
    pub fn follows_a_surface(self) -> bool {
        matches!(self, OpType::Waterline | OpType::Parallel | OpType::Pencil | OpType::Rough3D)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Toolpath {
    #[serde(default = "default_schema")]
    pub schema: String,
    #[serde(default = "default_units")]
    pub units: String,
    #[serde(default)]
    pub machine: Machine,
    pub stock: Stock,
    #[serde(default)]
    pub tools: Vec<Tool>,
    #[serde(default)]
    pub operations: Vec<Operation>,
    #[serde(default)]
    pub meta: Meta,
}

fn default_schema() -> String {
    SCHEMA.to_string()
}

fn default_units() -> String {
    "mm".to_string()
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Machine {
    #[serde(default = "default_post")]
    pub post: String,
    #[serde(default = "default_offset")]
    pub work_offset: String,
    /// Which way the spindle turns: `"m3"` (clockwise seen from the spindle, the default and what
    /// every document written before a rotation existed means) or `"m4"`.
    ///
    /// It matters beyond the `M` word itself: a plan whose passes were walked for `M3` runs them
    /// conventional on an `M4` machine, so the planner reads the job's rotation and the program
    /// writes the word this field says. Absent is `M3`, which is what keeps every document posted
    /// before the choice existed byte-identical.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle: Option<String>,
}

fn default_post() -> String {
    "carvera".to_string()
}

fn default_offset() -> String {
    "G54".to_string()
}

impl Default for Machine {
    fn default() -> Self {
        Machine {
            post: default_post(),
            work_offset: default_offset(),
            spindle: None,
        }
    }
}

impl Machine {
    /// The `M` word the program starts the spindle with.
    pub fn spindle_word(&self) -> &'static str {
        match self.spindle.as_deref().map(str::trim) {
            Some(w) if w.eq_ignore_ascii_case("m4") => "M4",
            _ => "M3",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Stock {
    /// X, Y, Z sizes in mm.
    pub size: [f64; 3],
    #[serde(default = "default_origin")]
    pub origin: String,
    /// Where the work zero sits in the stock frame, mm, when the job picked it: a face, a hole's
    /// axis, an edge, a bed hole. `None` is the zero `origin` names — the blank's bottom-left
    /// corner at its top — and is what every job planned before an origin could be picked carries,
    /// so those documents are unchanged.
    ///
    /// The planner never reads it (a toolpath is planned in the stock frame either way); the post
    /// subtracts it into every coordinate, which is what "the origin" means on a machine whose
    /// dialect has no work offset.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero: Option<[f64; 3]>,
    /// Where that zero is, in the operator's words, for the program's header and the setup sheet.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub zero_note: String,
    /// The zero's distance from the machine's two L-bracket anchors, mm — the number the
    /// Carvera's own zero entry asks the operator to type ("X/Y distance from anchor 1 or 2").
    ///
    /// Empty — which is every document written before anchors existed, including the pinned
    /// E13g job — writes nothing extra into the header, so those programs are byte-identical.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub anchors: Vec<Anchor>,
    #[serde(default = "default_material")]
    pub material: String,
}

/// One anchor and the offset the controller wants typed for it, mm.
///
/// The offset is the program's work zero minus the anchor's own corner, in the plate's frame:
/// positive X toward the plate's right edge, positive Y away from the operator. That is what the
/// Carvera adds to its calibrated anchor position, so the operator types these two numbers rather
/// than deriving them on the keypad.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Anchor {
    /// Makera's own number for it: 1 (front-left bracket) or 2 (middle bracket).
    pub id: u32,
    /// X of the work zero from this anchor, mm.
    pub x: f64,
    /// Y of the work zero from this anchor, mm.
    pub y: f64,
    /// Which corner of the plate it is, in the sheet's words ("front-left").
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub corner: String,
}

fn default_origin() -> String {
    "top_center".to_string()
}

fn default_material() -> String {
    "aluminum_6061".to_string()
}

impl Stock {
    pub fn new(size: [f64; 3], material: impl Into<String>) -> Self {
        Stock {
            size,
            origin: default_origin(),
            zero: None,
            zero_note: String::new(),
            anchors: Vec::new(),
            material: material.into(),
        }
    }

    /// Top of the stock in the stock frame, which is always z = 0.
    pub fn top_z(&self) -> f64 {
        0.0
    }

    pub fn xy_bounds(&self) -> crate::geom::Bounds {
        let (w, h) = (self.size[0] / 2.0, self.size[1] / 2.0);
        crate::geom::Bounds::new(
            crate::geom::P2::new(-w, -h),
            crate::geom::P2::new(w, h),
        )
    }

    pub fn validate(&self) -> crate::error::Result<()> {
        for (i, v) in self.size.iter().enumerate() {
            if !v.is_finite() || *v <= 0.0 {
                return Err(crate::error::Error::config(format!(
                    "stock.size[{i}] must be positive, got {v}"
                )));
            }
        }
        if !matches!(self.origin.as_str(), "top_center" | "corner" | "face" | "hole" | "edge" | "feature") {
            return Err(crate::error::Error::unsupported(format!(
                "stock.origin {:?}: this generator writes \"top_center\", or one of the picked origins \
                 (\"corner\", \"face\", \"hole\", \"edge\", \"feature\") with the point in `stock.zero`",
                self.origin
            )));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Operation {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: OpType,
    pub tool: String,
    pub settings: Settings,
    #[serde(default)]
    pub segments: Vec<Segment>,
    /// Which passes are climb and which are conventional, and why where the geometry forced
    /// it. Absent on an operation that cuts no wall (a drill), on a document written before the
    /// planner knew the difference, and on the `face` raster's handful of moves, which are
    /// reported as `mixed` when they are planned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<crate::direction::DirectionReport>,
    /// **How the cutter got into the material, one record per descent**, with the numbers it took
    /// and the reason each other mode was not used (see [`crate::entry::EntryRecord`]). A bore
    /// records one per hole; an operation that does not report its entry leaves this empty rather
    /// than pretending a mode.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub entries: Vec<crate::entry::EntryRecord>,
}

impl Operation {
    /// Total cutting length, mm. Useful for estimating run time and for tests.
    pub fn feed_length(&self) -> f64 {
        let mut total = 0.0;
        let mut prev: Option<[f64; 3]> = None;
        for seg in &self.segments {
            if let Some(p) = prev {
                match seg {
                    Segment::Feed { to, .. } | Segment::Arc { to, .. } => {
                        total += dist3(p, *to);
                    }
                    Segment::Rapid { .. } => {}
                }
            }
            prev = Some(seg.to());
        }
        total
    }

    /// Lowest Z any segment reaches.
    pub fn min_z(&self) -> f64 {
        self.segments.iter().fold(f64::INFINITY, |acc, s| {
            let z = s.to()[2];
            if z < acc {
                z
            } else {
                acc
            }
        })
    }
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn is_false(b: &bool) -> bool {
    !*b
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum Segment {
    /// Never cuts.
    Rapid { to: [f64; 3] },
    /// Always carries its rate.
    ///
    /// `air_reentry` is `true` **only** when the planner has proven the vertical column down to
    /// `to[2]` is already cleared air (e.g. `PathBuilder::reenter`), so the post-processor may
    /// keep `feed` instead of clamping a pure `-Z` descent to `settings.plunge`. Any segment with
    /// `air_reentry == false` (the default) is clamped to `settings.plunge` on a pure `-Z` descent.
    Feed {
        to: [f64; 3],
        feed: f64,
        #[serde(default, skip_serializing_if = "is_false")]
        air_reentry: bool,
    },
    /// Circular in XY. The post must interpolate this, a viewer may chord it.
    /// Optional `feed` overrides `operation.settings.feed` for per-pass engagement scaling.
    Arc {
        to: [f64; 3],
        arc: ArcSpec,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        feed: Option<f64>,
    },
}

impl Segment {
    pub fn to(&self) -> [f64; 3] {
        match self {
            Segment::Rapid { to } | Segment::Feed { to, .. } | Segment::Arc { to, .. } => *to,
        }
    }

    pub fn kind(&self) -> &'static str {
        match self {
            Segment::Rapid { .. } => "rapid",
            Segment::Feed { .. } => "feed",
            Segment::Arc { .. } => "arc",
        }
    }

    pub fn is_cut(&self) -> bool {
        !matches!(self, Segment::Rapid { .. })
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArcSpec {
    pub center: [f64; 2],
    #[serde(default)]
    pub clockwise: bool,
    #[serde(default = "default_plane")]
    pub plane: String,
}

fn default_plane() -> String {
    "xy".to_string()
}

impl ArcSpec {
    pub fn new(center: [f64; 2], clockwise: bool) -> Self {
        ArcSpec {
            center,
            clockwise,
            plane: default_plane(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Meta {
    #[serde(default = "default_generator")]
    pub generator: String,
    #[serde(default)]
    pub generated_at: String,
    #[serde(default)]
    pub warnings: Vec<String>,
}

fn default_generator() -> String {
    "solidcraft-cam".to_string()
}

impl Toolpath {
    pub fn new(stock: Stock, tools: Vec<Tool>) -> Self {
        Toolpath {
            schema: SCHEMA.to_string(),
            units: "mm".to_string(),
            machine: Machine::default(),
            stock,
            tools,
            operations: Vec::new(),
            meta: Meta {
                generator: default_generator(),
                generated_at: crate::util::iso8601_now(),
                warnings: Vec::new(),
            },
        }
    }

    pub fn tool(&self, id: &str) -> Option<&Tool> {
        self.tools.iter().find(|t| t.id == id)
    }

    pub fn warn(&mut self, message: impl Into<String>) {
        self.meta.warnings.push(message.into());
    }

    pub fn to_json(&self) -> crate::error::Result<String> {
        Ok(serde_json::to_string_pretty(self)?)
    }

    pub fn from_json(text: &str) -> crate::error::Result<Self> {
        Ok(serde_json::from_str(text)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serialises_the_documented_shape() {
        let mut job = Toolpath::new(Stock::new([100.0, 60.0, 12.0], "aluminum_6061"), vec![
            Tool::default_flat()
        ]);
        job.operations.push(Operation {
            id: "op1".into(),
            kind: OpType::Pocket,
            tool: "T1".into(),
            settings: Settings::default(),
            segments: vec![
                Segment::Rapid { to: [10.0, 10.0, 10.0] },
                Segment::Feed { to: [10.0, 10.0, -1.0], feed: 200.0, air_reentry: false },
                Segment::Arc {
                    to: [20.0, 10.0, -1.0],
                    arc: ArcSpec::new([15.0, 10.0], false),
                    feed: None,
                },
            ],
            direction: None,
            entries: Vec::new(),
        });
        let json = job.to_json().expect("serialises");
        let v: serde_json::Value = serde_json::from_str(&json).expect("valid json");
        assert_eq!(v["schema"], SCHEMA);
        assert_eq!(v["units"], "mm");
        assert_eq!(v["stock"]["origin"], "top_center");
        assert_eq!(v["stock"]["size"][2], 12.0);
        assert_eq!(v["tools"][0]["type"], "flat");
        assert_eq!(v["operations"][0]["type"], "pocket");
        assert_eq!(v["operations"][0]["settings"]["safe_z"], 5.0);
        assert_eq!(v["operations"][0]["segments"][0]["kind"], "rapid");
        assert_eq!(v["operations"][0]["segments"][1]["kind"], "feed");
        assert_eq!(v["operations"][0]["segments"][1]["feed"], 200.0);
        assert_eq!(v["operations"][0]["segments"][2]["kind"], "arc");
        assert_eq!(v["operations"][0]["segments"][2]["arc"]["center"][0], 15.0);
        assert_eq!(v["operations"][0]["segments"][2]["arc"]["plane"], "xy");
    }

    #[test]
    fn round_trips_and_defaults_missing_optionals() {
        let json = r#"{
            "stock": {"size": [100.0, 60.0, 12.0]},
            "tools": [{"id": "T1", "type": "flat", "diameter": 6.0}],
            "operations": [{"id": "op1", "type": "face", "tool": "T1",
                            "settings": {"feed": 500.0},
                            "segments": [{"kind": "rapid", "to": [0.0, 0.0, 5.0], "extra": 1}]}]
        }"#;
        let job = Toolpath::from_json(json).expect("parses");
        assert_eq!(job.schema, SCHEMA);
        assert_eq!(job.units, "mm");
        assert_eq!(job.stock.material, "aluminum_6061");
        assert_eq!(job.machine.post, "carvera");
        assert_eq!(job.operations[0].settings.feed, 500.0);
        assert_eq!(job.operations[0].settings.safe_z, 5.0);
        assert_eq!(job.tools[0].flutes, 2);
    }

    #[test]
    fn tool_and_settings_are_validated() {
        let bad = Stock::new([0.0, 60.0, 12.0], "aluminum_6061");
        assert!(bad.validate().is_err());
    }
}