//! `toolpath.json` as defined in `docs/BRIEF.md`.
//!
//! The contract rules this module implements (brief, lines 74-80):
//!
//! - `segments` are absolute positions in the **stock frame**, always three components.
//! - a `rapid` never cuts; a `feed` always carries its rate in mm/min.
//! - `arc` is optional geometry (`plane` defaults to `xy`).
//! - unknown fields are ignored, missing optional fields are defaulted.
//!
//! Nothing here validates geometry — that is the generator's job. This module only
//! refuses a document it cannot honestly turn into G-code, and says which field was
//! wrong.

use serde::Deserialize;

/// The only schema this crate understands.
pub const SCHEMA: &str = "solidcraft-cam/toolpath/1";

fn default_units() -> String {
    "mm".to_string()
}

fn default_origin() -> String {
    "top_center".to_string()
}

#[derive(Debug, Clone, Deserialize)]
pub struct Toolpath {
    #[serde(default)]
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
    /// The zeroing routine this program starts with, if the job has one: the probing block that
    /// finds the work zero and writes it with `G10 L2`.
    ///
    /// `None` — which is every document written before a zeroing routine existed, including the
    /// pinned E13g job — posts the program it always did, byte for byte: nothing is spliced.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zeroing: Option<Zeroing>,
    /// The 4th axis this program turns between setups, when the job is held in one.
    ///
    /// `None` — every document written before a rotary existed, including the pinned E13g job —
    /// writes no `A` word at all and is byte-identical to what it was. Present, an operation whose
    /// `a` differs from the index the program is at turns the axis with the reference post's safe
    /// moves: retract Z, clear to the machine-Y park, rotate, and come back on the next approach.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary: Option<Rotary>,
    /// Which setup of a two-sided job this program cuts, in one line, when the job has more than
    /// one: `setup B of 2 — the blank turned over`, and the manual re-zero that goes with it.
    ///
    /// `None` — every one-setup job, and every document written before a job could hold two —
    /// writes nothing here and stays byte-identical. Two-sided work is two programs, and a file on
    /// a bench has to say which one it is before an operator runs it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup: Option<String>,
}

/// How the post turns the 4th axis between setups.
#[derive(Debug, Clone, PartialEq, serde::Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Rotary {
    /// The axis letter (`A`).
    pub axis: String,
    /// The machine-Y the program parks at before a rotation, mm, in **machine** coordinates —
    /// Makera's own `yAxisSafePosition` (−100), which clears the chuck rather than the part.
    pub safe_y: f64,
    /// Z the program retracts to before the park, mm above the stock top.
    pub clearance: f64,
    /// The machine-Z the park itself goes to, mm, in the machine's own coordinates: `G53 G0
    /// Z<park_z>`. −3 is the C1 firmware's `coordinate.z_clearance`
    /// (`ATCHandler.cpp:1532`), i.e. 3 mm below the top of the 135 mm Z travel — **not** a
    /// work-frame height. It is a firmware setting the operator can change, so it is a number the
    /// document states rather than one the post remembers: a program that always parked at −3 would
    /// stop being the top of travel the day someone edited that setting, and the top of travel is
    /// the whole reason an index turn is safe.
    ///
    /// Defaulted, so every document written before the field existed parks where it always did.
    #[serde(default = "default_park_z")]
    pub park_z: f64,
    /// The macro that checks the module's rotation limits (`check_4th`), when the document states
    /// one. The post never writes it — switching hardware on behind the operator's back is the one
    /// thing a program must not do — but the header names it, because a program on an SD card
    /// travels to the machine without the sheet that would otherwise say so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub check: Option<String>,
    /// The macro that switches the module on (`enable_4th`). See [`Rotary::check`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub enable: Option<String>,
}

impl Default for Rotary {
    fn default() -> Self {
        Rotary {
            axis: "A".to_string(),
            safe_y: -100.0,
            clearance: 25.0,
            park_z: default_park_z(),
            check: None,
            enable: None,
        }
    }
}

/// The firmware's own clearance height, mm in machine Z (`coordinate.z_clearance`, −3 on a C1).
fn default_park_z() -> f64 {
    -3.0
}

/// The probing block at the head of a program: what to find, and the numbers that bound the
/// search.
///
/// Every field has a default, because the routine's *numbers* are a policy (slow feed, short
/// travel, a small stand-off) and only `kind` and `at` are the job's own. The defaults are the
/// firmware's: 60 mm/min is `atc.probe.slow_rate` (`ATCHandler.cpp:1761`), 2 mm of retract is
/// `atc.probe.retract_mm`, and a 3.175 mm tip is the wireless probe's own stylus.
#[derive(Debug, Clone, PartialEq, serde::Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Zeroing {
    /// `corner | face | bore | boss | rotary`. See [`crate::zeroing`].
    pub kind: String,
    /// `corner`: which corner of the blank — `bottom_left` (default), `bottom_right`,
    /// `top_left`, `top_right`, seen from above with X to the right.
    pub corner: String,
    /// The zero point in the **stock frame**, mm: the corner, the point on the face, the bore's
    /// nominal centre, or the 4th axis's nominal centreline. The routine walks out from it.
    pub at: [f64; 3],
    /// `bore` / `boss`: the feature's nominal diameter, mm.
    pub diameter: f64,
    /// `rotary`: how far the part reaches from the axis to the face being probed, in Y and Z, mm.
    /// The stand-off sits one part-radius beyond the face.
    pub radius: [f64; 2],
    /// Where below the zero the side faces are probed, mm (negative is below). A corner is probed
    /// a couple of millimetres down the wall, and a bore inside it, so the tip is off the edge.
    pub work_z: f64,
    /// How far clear of the expected face the probe stands before a hit, mm. This is the number
    /// that makes the routine readable: every hit travels exactly this far to a face that is
    /// where the model says it is.
    pub gap: f64,
    /// The most a single hit may travel, mm — the bound. `travel - gap` is how far the job's zero
    /// may be wrong before the machine stops (ALARM: Probe fail) instead of the probe running on.
    pub travel: f64,
    /// Probing feed, mm/min. Slow on purpose: the firmware's own is 60.
    pub feed: f64,
    /// Retract after each hit, mm.
    pub retract: f64,
    /// Z to lift to between moves, mm above the zero.
    pub clearance: f64,
    /// The probe tip's diameter, mm — the stylus ball, not the shank.
    pub tip: f64,
    /// `hand` (default) writes `M493.2 T0`, which declares a probe already in the collet with no
    /// motion; `atc` writes `M6 T<n>`, which fetches it from the rack and measures it.
    pub declare: String,
    /// The rack position the probe lives at: T0.
    pub slot: i64,
    /// `rotary`: the index between the two faces, degrees. Half a turn, or the midpoint is not
    /// the axis.
    pub index_deg: f64,
    /// `rotary`: the axis letter.
    pub axis: String,
    /// The work coordinate system the zero is written to: `0` is the current one, `1` is `G54`.
    pub wcs: u32,
}

impl Default for Zeroing {
    fn default() -> Self {
        Zeroing {
            kind: "corner".to_string(),
            corner: "bottom_left".to_string(),
            at: [0.0; 3],
            diameter: 0.0,
            radius: [0.0, 0.0],
            work_z: -2.0,
            gap: 2.0,
            travel: 6.0,
            feed: 60.0,
            retract: 2.0,
            clearance: 10.0,
            tip: 3.175,
            declare: "hand".to_string(),
            slot: 0,
            index_deg: 180.0,
            axis: "A".to_string(),
            wcs: 0,
        }
    }
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Machine {
    /// `"carvera"` or `"grbl"`. Advisory: the post actually used is the one you
    /// constructed. The brief's own example says `"carvera"`.
    #[serde(default)]
    pub post: String,
    /// Accepted and, for the Carvera, deliberately **not emitted** — see
    /// `docs/carvera-dialect.md` §3. GRBL posts emit it.
    #[serde(default)]
    pub work_offset: Option<String>,
    /// Which way the spindle turns: `"m3"` (clockwise seen from the spindle, the default and
    /// what every document written before a rotation existed means) or `"m4"`.
    ///
    /// It matters beyond the `M` word itself: a plan whose passes were walked for `M3` runs
    /// them conventional on an `M4` machine, so the planner reads this field and the post
    /// writes the word it says. Absent is `M3`.
    #[serde(default)]
    pub spindle: Option<String>,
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

#[derive(Debug, Clone, Deserialize)]
pub struct Stock {
    /// X, Y, Z in mm.
    pub size: [f64; 3],
    /// `top_center` (default) or `bottom_left`. Decides how stock-frame XY maps to
    /// work XY. See `emit::Frame`.
    #[serde(default = "default_origin")]
    pub origin: String,
    /// Where the work zero is **in the stock frame**, mm, when the job says so instead of
    /// leaving it to `origin`.
    ///
    /// The CAM frame is centred on the blank with Z = 0 at its top, and this post writes
    /// `work = stock − zero`. `origin: top_center` is exactly `zero = [−size.x/2, −size.y/2, 0]`
    /// spelled the old way, so a document that only has `origin` posts the same bytes it always
    /// did; a document whose zero is a picked face, hole, edge or bed hole carries the point here
    /// and the post subtracts it into every coordinate. There is no work offset to lean on: the
    /// Carvera's dialect has no `G54` (`docs/carvera-dialect.md` §3), so the subtraction *is* the
    /// origin.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero: Option<[f64; 3]>,
    /// Where the zero is, in the words the setup sheet and the program's header print, so an
    /// operator can check at the machine that the file and the part agree before the first cut
    /// ("at hole Ø3.400 on face 26"). Empty on a document whose `origin` is all it has.
    #[serde(default)]
    pub zero_note: String,
    /// The zero's distance from each of the machine's L-bracket anchors, mm — the numbers the
    /// Carvera's zero entry asks the operator to type ("X/Y distance from anchor 1 or 2"), written
    /// into the header so the file itself carries them. Empty on a document with no anchors, which
    /// writes nothing and stays byte-identical.
    #[serde(default)]
    pub anchors: Vec<Anchor>,
    #[serde(default)]
    pub material: String,
}

/// One anchor and the offset the controller wants typed for it, mm: the work zero minus the
/// anchor's own corner, positive X toward the plate's right edge and positive Y away from the
/// operator.
#[derive(Debug, Clone, Deserialize)]
pub struct Anchor {
    /// Makera's own number: 1 (front-left bracket) or 2 (middle bracket).
    pub id: u32,
    pub x: f64,
    pub y: f64,
    /// Which corner of the plate it is, in words.
    #[serde(default)]
    pub corner: String,
}

impl Stock {
    /// Where the work zero sits in the stock frame, mm: the point the old `origin` names, or the
    /// job's own pick.
    ///
    /// The legacy spellings are kept for the documents that use them — every program posted before
    /// an origin could be picked, including the pinned E13g job — so `top_center` maps to exactly
    /// the numbers `origin: bottom_left` did before `zero` existed.
    pub fn zero_in_frame(&self) -> Option<[f64; 3]> {
        if let Some(z) = self.zero {
            return Some(z);
        }
        match self.origin.as_str() {
            "top_center" | "" => Some([-self.size[0] / 2.0, -self.size[1] / 2.0, 0.0]),
            "bottom_left" | "origin" => Some([0.0, 0.0, 0.0]),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct Tool {
    /// `"T1"`, `"T2"`, ... — the post writes the number after `T`.
    pub id: String,
    /// The name the rack gives the cutter (`1/8 in spiral O-flute, 25 mm`), when the job carries
    /// one. Not derived from anything: an entry nobody named prints no name rather than a second
    /// copy of its slot number.
    #[serde(default)]
    pub name: Option<String>,
    /// `flat | ball | bull | drill`, as the document states it. Absent is a document that says
    /// nothing about the shape, and the header then prints no shape word — `flat` is a claim about
    /// a cutter, not a default.
    #[serde(rename = "type", default)]
    pub kind: String,
    pub diameter: f64,
    /// The shank the spindle's collet grips, mm, when the job states it — the machine profile's
    /// collet table is a table of *shanks*, and a 1 mm cutter on a 1/8 in shank is ordinary. Not
    /// the cutting diameter, and never inferred from it: absent, the post writes no collet
    /// operand at all rather than guess which collet the machine would need.
    #[serde(default)]
    pub shank: Option<f64>,
    #[serde(default)]
    pub flutes: Option<u32>,
    #[serde(default)]
    pub flute_length: Option<f64>,
    /// Spindle speed for this tool. Defaulted to `DEFAULT_RPM` when absent, because
    /// every machine-proven kstudio file runs at 12 000 (`cam.py`, all `.nc`).
    #[serde(default)]
    pub rpm: Option<f64>,
    /// This cutter is fitted **by hand**, not fetched from the ATC.
    ///
    /// True, the change block is written with the fetch removed — `M5`, the dwell, a comment saying
    /// no length is measured, `M3 S…` — because the operator already has it in the spindle and has
    /// zeroed Z with it. There is no `G43` in this dialect and the `M6` is what drives the fixed
    /// setter, so a hand-loaded tool is never measured: the zero somebody touched off is its only
    /// length. Defaulted, so every document written before the field existed posts byte for byte
    /// the program it posted.
    #[serde(default)]
    pub hand_loaded: bool,
    /// This cutter is **not in the ATC rack**: its `T` number lies outside `T1..T{slots}`, so the
    /// firmware takes `M6 T<n>` as a manual change. The program still writes the `M6` — that is the
    /// word that stops the machine and starts the setter — but says beside it, and on the first
    /// page, that the operator fits this cutter by hand and that no pocket fetches it.
    ///
    /// Absent (`false`) is every document that predates the field, and its programs stay byte for
    /// byte what they were.
    #[serde(default)]
    pub manual_change: bool,
}

/// kstudio's spindle speed for every milling pass it has ever emitted.
pub const DEFAULT_RPM: f64 = 12_000.0;

impl Tool {
    /// The ATC slot number, from the `T<n>` id. `None` when the id is not `T<digits>`.
    pub fn slot(&self) -> Option<u32> {
        self.id.strip_prefix('T').and_then(|n| n.parse().ok())
    }

    pub fn rpm(&self) -> f64 {
        self.rpm.unwrap_or(DEFAULT_RPM)
    }

    /// The cutter as the header states it for an operation: `"name" · flat · Ø3.175 · 1 fl ·
    /// flute 25 · 12000 rpm`.
    ///
    /// The same words as [`Tool::describe`] except the speed, which is the number the program
    /// **actually commands** ([`Operation::spindle_rpm`]) rather than the rack entry's nominal
    /// one. An operation that runs the cutter at its own speed writes an `M3` of its own, so a
    /// banner quoting the tool's nominal speed advertises a number the machine never reaches —
    /// 15 000 in the header over an `M3 S12000` in the body.
    pub fn describe_at(&self, rpm: f64) -> String {
        let mut parts: Vec<String> = Vec::new();
        if let Some(name) = self.name_word() {
            parts.push(name);
        }
        if let Some(kind) = self.shape_word() {
            parts.push(kind.to_string());
        }
        parts.push(self.body_word());
        if let Some(flutes) = self.flutes_word() {
            parts.push(flutes);
        }
        if let Some(reach) = self.reach_word() {
            parts.push(reach);
        }
        parts.push(format!("{} rpm", trim_num(rpm)));
        parts.join(" · ")
    }

    /// The cutter as the header states it: `"name" · flat · Ø3.175 · 1 fl · flute 25 · 12000 rpm`.
    ///
    /// Diameter alone does not name a cutter. Two entries can share a Ø3.175 body and differ in
    /// everything the operator loads one by — a spiral O-flute and a two-flute flat, 17 mm of flute
    /// against 25 — and the program is what gets checked against the rack at the machine, so the
    /// rack's own `name` is printed whenever the document carries one, and the `flute_length` (the
    /// reach the shank stops being the cutter at) whenever it states one.
    ///
    /// A field the document does not state prints **nothing**: no shape word for a tool whose kind
    /// nobody wrote down — an absent kind is a document that says nothing, not one that says
    /// `flat` — and no flute length for a cutter nobody measured. The rpm always prints, because
    /// the post always knows it ([`DEFAULT_RPM`] when the document is silent).
    ///
    /// Assembled from the same words as [`Tool::rack`], so the banner over the program and the
    /// comment beside the `M6` that loads the cutter cannot name it two different ways. A program
    /// always describes a cutter **in an operation**, so the post calls [`Tool::describe_at`] with
    /// [`Operation::spindle_rpm`]; this is the same wording at the rack's own nominal speed.
    pub fn describe(&self) -> String {
        self.describe_at(self.rpm())
    }

    /// The cutter as the **tool-change comment** names it:
    /// `"1/8 in spiral O-flute, 25 mm" · Ø3.175 · 1 fl`.
    ///
    /// This is the line the operator reads standing at the tool changer, so it answers the one
    /// question that moment asks: *which cutter comes out of the rack*. The rack's own name does
    /// that; `3.175 mm flat` does not, because a spiral O-flute and a two-flute flat share both of
    /// those words — which is how one program came to name the same cutter two different ways, a
    /// quoted O-flute in its banner and a bare `3.175 mm flat` beside its `M6`. Built from the
    /// same words [`Tool::describe`] opens with — the quoted name, the body diameter, the flute
    /// count — so a rename, a re-diameter or a re-flute moves both lines together.
    ///
    /// Three fields are deliberately absent, and their absence is not a loss: the shape word
    /// (`flat` over an O-flute is exactly the wrong answer at the changer), the flute length and
    /// the rpm. Those belong to the banner one screen up, next to the operation they qualify;
    /// repeating them here would put a second, independently maintained copy of the same facts at
    /// the machine.
    pub fn rack(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if let Some(name) = self.name_word() {
            parts.push(name);
        }
        parts.push(self.body_word());
        if let Some(flutes) = self.flutes_word() {
            parts.push(flutes);
        }
        parts.join(" · ")
    }

    /// `"1/8 in spiral O-flute, 25 mm"` — the rack's own label, quoted, when the document carries
    /// one. An entry nobody named prints nothing rather than a second copy of its slot number.
    fn name_word(&self) -> Option<String> {
        self.name
            .as_deref()
            .map(str::trim)
            .filter(|n| !n.is_empty())
            .map(|n| format!("\"{n}\""))
    }

    /// `Ø3.175` — the body two cutters in one rack routinely share, and never enough on its own.
    fn body_word(&self) -> String {
        format!("Ø{}", trim_num(self.diameter))
    }

    /// `1 fl`, when the document states a flute count. Zero or absent is a document that says
    /// nothing.
    fn flutes_word(&self) -> Option<String> {
        self.flutes.filter(|f| *f > 0).map(|f| format!("{f} fl"))
    }

    /// `flat`, when the document says what the cutter is — `None` is a document that never said,
    /// not a cutter that is flat.
    fn shape_word(&self) -> Option<&str> {
        let kind = self.kind.trim();
        if kind.is_empty() { None } else { Some(kind) }
    }

    /// `flute 25` — the reach the shank stops being the cutter at, when the document states one.
    fn reach_word(&self) -> Option<String> {
        self.flute_length
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|reach| format!("flute {}", trim_num(reach)))
    }
}

/// What keeps the cut cool and the chips moving, for one operation.
///
/// These machines have **no flood coolant**: `M8` has no pump behind it on a Carvera, so a
/// program that asks for flood and gets none is the program that burns up in aluminium. What
/// the firmware does have is four documented controls (`docs/carvera-dialect.md` §2.9, from
/// the wiki's supported-code table and Makera's own `Carvera.cps`):
///
/// | this word | on | off |
/// |---|---|---|
/// | `air` | `M7` — compressed air | `M9` |
/// | `vacuum` | `M801 S100` — internal vacuum at 100 % | `M802` |
/// | `auto_vacuum` | `M331` — vacuum follows the spindle | `M332` |
/// | `external` | `M851 S100` — external port PWM | `M852` |
///
/// It is a per-operation choice and nothing else: absent (or `off`) writes no code at all, so
/// every document written before this field existed posts the same bytes it always did.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Coolant {
    /// Nothing: the program runs exactly as it would without this field.
    #[default]
    Off,
    /// Compressed air through the machine's pushlock inlet — the one that survives aluminium.
    Air,
    /// The internal vacuum at full power.
    Vacuum,
    /// Vacuum that follows the spindle: on while it turns, off when it stops.
    AutoVacuum,
    /// The external port's PWM output, for an extractor wired to it.
    External,
}

impl Coolant {
    /// The word the document and the setup sheet use.
    pub fn word(self) -> &'static str {
        match self {
            Coolant::Off => "off",
            Coolant::Air => "air",
            Coolant::Vacuum => "vacuum",
            Coolant::AutoVacuum => "auto_vacuum",
            Coolant::External => "external",
        }
    }

    /// What a person at the machine calls it.
    pub fn label(self) -> &'static str {
        match self {
            Coolant::Off => "off",
            Coolant::Air => "compressed air",
            Coolant::Vacuum => "vacuum",
            Coolant::AutoVacuum => "vacuum with the spindle",
            Coolant::External => "external port",
        }
    }

    /// The code that turns it on, or `None` for [`Coolant::Off`].
    ///
    /// `M801` and `M851` carry the power the machine's docs give them (`S100` = 100 %). Both
    /// are written explicitly rather than left to whatever the last program set: a level that
    /// depends on history is a level nobody can read off this file.
    pub fn on(self) -> Option<&'static str> {
        match self {
            Coolant::Off => None,
            Coolant::Air => Some("M7"),
            Coolant::Vacuum => Some("M801 S100"),
            Coolant::AutoVacuum => Some("M331"),
            Coolant::External => Some("M851 S100"),
        }
    }

    /// The code that turns it off again, or `None` for [`Coolant::Off`].
    pub fn off(self) -> Option<&'static str> {
        match self {
            Coolant::Off => None,
            Coolant::Air => Some("M9"),
            Coolant::Vacuum => Some("M802"),
            Coolant::AutoVacuum => Some("M332"),
            Coolant::External => Some("M852"),
        }
    }

    /// The word as a document spells it, or `None` when it is not one of the five.
    pub fn of_word(word: &str) -> Option<Coolant> {
        match word.trim().to_ascii_lowercase().as_str() {
            "off" | "" => Some(Coolant::Off),
            "air" => Some(Coolant::Air),
            "vacuum" => Some(Coolant::Vacuum),
            "auto_vacuum" | "auto_vac" => Some(Coolant::AutoVacuum),
            "external" | "ext" => Some(Coolant::External),
            _ => None,
        }
    }

    /// `air · M7 … M9`, the line the setup sheet and the program's header print.
    pub fn describe(self) -> Option<String> {
        Some(format!("{} · {} … {}", self.label(), self.on()?, self.off()?))
    }

    /// Whether this is the do-nothing setting, i.e. a document that says nothing.
    pub fn is_off(self) -> bool {
        self == Coolant::Off
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct Operation {
    pub id: String,
    /// `face | pocket | contour | drill`.
    #[serde(rename = "type")]
    pub kind: String,
    /// Tool id, e.g. `"T1"`.
    pub tool: String,
    #[serde(default)]
    pub settings: Settings,
    #[serde(default)]
    pub segments: Vec<Segment>,
    /// The 4th-axis index this operation runs at, degrees. `None` — and every operation written
    /// before a rotary existed — is the part at A0 and writes no `A` word; the post writes one
    /// when a rotary job's index changes.
    #[serde(default)]
    pub a: Option<f64>,
    /// What keeps this operation cool, turned on before its first move and off again at the end
    /// of it. Absent is [`Coolant::Off`], which writes nothing.
    #[serde(default)]
    pub coolant: Coolant,
    /// Literal blocks the operator put at the start of this operation, written after the spindle
    /// is running and before its first move.
    ///
    /// The post does not read them: it writes them. What may appear here is settled before the
    /// operation joins the job (`cam.toolpath.add` refuses a line that would move the machine), so
    /// a block that reaches the post is one that cannot take the cutter anywhere the check has not
    /// judged. Empty — every operation written before a block existed — writes nothing.
    #[serde(default)]
    pub before: Vec<String>,
    /// The same, after the operation's last move and before its coolant goes off.
    #[serde(default)]
    pub after: Vec<String>,
}

impl Operation {
    /// The spindle speed this operation **actually runs at**, rpm: its own `settings.rpm` when it
    /// states a usable one, otherwise the tool's nominal speed.
    ///
    /// This is the one place the two routines that write a speed agree. The post commands an `M3`
    /// at this number whenever it differs from [`Tool::rpm`] (see `program::program`), so it is
    /// also the only truthful number for an op banner — the rack entry's nominal speed is what
    /// the tool *can* run at, not what this cut runs at. The filter mirrors the `M3` condition
    /// exactly: absent, non-finite or non-positive means "the tool's speed".
    pub fn spindle_rpm(&self, tool: &Tool) -> f64 {
        self.settings
            .rpm
            .filter(|r| r.is_finite() && *r > 0.0)
            .unwrap_or_else(|| tool.rpm())
    }
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Settings {
    #[serde(default)]
    pub stepover: Option<f64>,
    #[serde(default)]
    pub stepdown: Option<f64>,
    #[serde(default)]
    pub feed: Option<f64>,
    #[serde(default)]
    pub plunge: Option<f64>,
    /// Height to fly at between cuts. Defaulted per post.
    #[serde(default)]
    pub safe_z: Option<f64>,
    /// Height to retreat to at the end of the operation.
    #[serde(default)]
    pub retract_z: Option<f64>,
    /// Spindle speed this operation runs at, rpm, when it is not the tool's own. `None` is the
    /// tool's own speed — which is what every document written before this field existed means,
    /// so no second `M3` line appears for it.
    #[serde(default)]
    pub rpm: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Segment {
    /// `rapid | feed | arc`.
    pub kind: String,
    /// Absolute stock-frame position, always three components.
    pub to: [f64; 3],
    /// Required by contract on a `feed`; carried by `arc` too.
    #[serde(default)]
    pub feed: Option<f64>,
    #[serde(default)]
    pub arc: Option<Arc>,
    /// True only when the planner explicitly marked a pure `-Z` descent as an air re-entry down
    /// an already-cleared column. Every unmarked downward Z move is clamped to `settings.plunge`.
    #[serde(default)]
    pub air_reentry: bool,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Arc {
    /// Arc centre, XY, **absolute stock-frame** (same frame as `to`).
    pub center: [f64; 2],
    #[serde(default)]
    pub clockwise: bool,
    /// `"xy"` only. Anything else is refused rather than silently treated as XY.
    #[serde(default)]
    pub plane: Option<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Meta {
    #[serde(default)]
    pub generator: String,
    #[serde(default)]
    pub generated_at: String,
    #[serde(default)]
    pub warnings: Vec<String>,
}

/// What a program is, as one of the three things the application can post.
///
/// A dry run and a preview are not the cutting file, and a file that does not say which one it
/// is invites the operator to find out at the machine. The post cannot infer this: the caller
/// knows whether it asked for a lift or a preview, so the caller states it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Role {
    /// The program that cuts.
    Cut,
    /// An air cut: the same program with every Z word lifted, `lift_mm` higher.
    DryRun { lift_mm: f64 },
    /// The program the Export button would write, whose bytes are not (yet) a file.
    Preview,
}

impl Role {
    /// The role in the words the header carries: `cut`, `dry run` or `preview`.
    #[must_use]
    pub fn words(&self) -> String {
        match self {
            Role::Cut => "cut".to_string(),
            Role::DryRun { lift_mm } => {
                format!("dry run — nothing is cut, every Z word lifted +{} mm", trim_num(*lift_mm))
            }
            Role::Preview => "preview — the program the button would write, no file yet".to_string(),
        }
    }
}

/// Who wrote a program, which job it is, when, and what the file is for.
///
/// The post knows none of this on its own: it renders a [`Toolpath`] and nothing else. The
/// application holds the version, the build identity, the open document's id and revision, and
/// the clock, so it passes them here and the program writes one comment per field before the
/// first G word. The file then identifies itself wherever it is read — at the machine, in a
/// folder of programs, a day after the window that posted it was closed.
///
/// `None` (*no* `Provenance`) writes no lines at all: every document that predates this feature
/// renders byte-identically, and a caller with nothing to say stays silent rather than inventing
/// a version.
#[derive(Clone, Debug, PartialEq)]
pub struct Provenance {
    /// The application version that posted the file, e.g. `0.27.0`.
    pub version: String,
    /// The identity of the binary: a commit, a `git describe`, or `unrecorded` said out loud.
    pub build: String,
    /// The job's id: the design's own name.
    pub job: String,
    /// The open document's id (`document.revision`'s `document_id`).
    pub document: String,
    /// The document's revision the program was posted from (`document.revision`).
    pub revision: u64,
    /// When the document was last saved, ISO 8601 with its zone.
    pub updated: String,
    /// When the program was written, ISO 8601 with its zone.
    pub exported: String,
    /// What this file is: the cut, a dry run, or a preview.
    pub role: Role,
}

impl Provenance {
    /// The identity as the card prints it: one line, the same values the header carries.
    #[must_use]
    pub fn summary(&self) -> String {
        format!(
            "{} · build {} · {} rev {} · updated {} · {} · exported {}",
            self.version,
            self.build,
            self.job,
            self.revision,
            self.updated,
            self.role.words(),
            self.exported
        )
    }

    /// The comment lines the program's header carries, in order, one field per idea.
    #[must_use]
    pub fn lines(&self) -> Vec<String> {
        vec![
            format!("version {}", self.version),
            format!("build {}", self.build),
            format!("job {} — document {}", self.job, self.document),
            format!("revision {} — updated {}", self.revision, self.updated),
            format!("exported {}", self.exported),
            format!("file role {}", self.role.words()),
        ]
    }
}

/// The opening of the comment a program writes immediately before an operation's first move — the
/// line an operator `goto`s to resume there.
///
/// `resume <id> <kind> :: tool <tool>,` and then the cutter's own description, which the post
/// appends. The prefix stops at the comma so a caller that only knows the ids (the setup sheet,
/// which never builds a [`Tool`]) can match a rendered line without reproducing the description.
pub fn resume_prefix(id: &str, kind: &str, tool: &str) -> String {
    format!("resume {id} {kind} :: tool {tool},")
}

/// `3.175`, `2`, `0.4` — a number with trailing zeros removed, for prose.
pub fn trim_num(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" {
        "0".to_string()
    } else {
        s.to_string()
    }
}