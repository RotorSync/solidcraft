//! What the machine calls zero for this operation.
//!
//! A job used to have one answer — the blank's bottom-left corner at its top face (`Frame::for_stock`
//! in the vendored post) — which is right for a first face and wrong for every second operation:
//! after a flip the part is not where the blank was, and the operator re-zeroes by hand and hopes.
//!
//! This module is the other answer. It resolves a [`CamOrigin`](solidcraft_doc::cam::CamOrigin)
//! pick — a blank corner, the centre of a face, a hole's axis (of the part, or of the machine's own
//! bed), the midpoint of an edge, or a feature already cut — into:
//!
//! * the zero **in the stock frame**, which is the one number the post needs (`work = stock − zero`);
//! * the point **in the model**, which is where the viewport draws it;
//! * the words the program's header and the setup sheet print, so the operator can check the file
//!   against the part at the machine ("zero at hole Ø3.400 on face 26").
//!
//! ## Why the pick is stored, and not the point
//!
//! [`CamOrigin`](solidcraft_doc::cam::CamOrigin) keeps *what was picked*: a body and a face, a
//! loop of that face, an edge, a feature. Every plan resolves it again against the model as it
//! stands. That is the whole of the two-setup story: a hole binds to the model's hole, so when the
//! part has been turned over (a `solid.move` in the design — which is what the operator does to
//! the part) the same pick lands on the same physical feature, and the second program's zero is
//! the first program's zero without a probe.

use serde_json::Value;
use solidcraft_doc::ModelBody;

use crate::cmd::cam::{area_in, circle_of, face_geometry, setup_choice, StockFrame};
use crate::cmd::CommandSpec;
use crate::machine::BlankPlacement;
use crate::params::bad;
use crate::schema::cam::CamOriginParams;
use crate::schema::output_schema_for;
use crate::{EngineError, Result, Session};

/// Where the job's zero is, resolved: the one answer the post, the viewport and the sheet share.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedOrigin {
    /// `stock_corner`, `face`, `hole`, `edge` or `feature`.
    pub kind: String,
    /// What the toolpath document's `stock.origin` carries, so anything reading the file knows
    /// which kind of point `stock.zero` is.
    pub token: String,
    /// Where zero sits in the stock frame, mm: the CAM frame is centred on the blank with Z = 0 at
    /// its top, and every posted coordinate is `stock − zero`.
    pub zero: [f64; 3],
    /// The same point in the model, mm — where the viewport draws the marker.
    pub at: [f64; 3],
    /// The words the program's header and the sheet print, starting with "at": `at hole Ø3.400 on
    /// face 26`.
    pub label: String,
    /// Whether this is the zero every job had before an origin could be picked. The default keeps
    /// the program and its header byte-for-byte what they were.
    pub default: bool,
}

impl ResolvedOrigin {
    /// The blank's bottom-left corner at its top face, in a stock of `size`, mm.
    pub fn default_for(size: [f64; 3]) -> Self {
        ResolvedOrigin {
            kind: "stock_corner".to_string(),
            token: "top_center".to_string(),
            zero: [-size[0] / 2.0, -size[1] / 2.0, 0.0],
            at: [0.0; 3],
            label: "at the blank's front-left corner, Z0 on its top face".to_string(),
            default: true,
        }
    }

    /// The 4th axis's centreline: X 0 at the blank's chuck end, Y and Z on the axis.
    ///
    /// This is the one origin a rotary job can honestly have: every index turns about this line,
    /// so a coordinate that is not measured from it changes meaning when A turns. `axis` is where
    /// that line is in the stock frame, mm — half the blank's height below the top for round stock
    /// and a square bar, and wherever the bar's own section puts it for a bar whose face is not
    /// the top of the frame.
    pub fn rotary(size: [f64; 3], frame: &crate::cmd::cam::StockFrame, axis: [f64; 2]) -> Self {
        ResolvedOrigin {
            kind: "rotary".to_string(),
            token: "rotary".to_string(),
            zero: [-size[0] / 2.0, axis[0], axis[1]],
            at: [frame.centre.x - size[0] / 2.0, frame.centre.y + axis[0], frame.top + axis[1]],
            label: "on the 4th-axis centreline at the blank's chuck end, A0".to_string(),
            default: false,
        }
    }

    /// The header sentence this origin prints, or `None` for the default (whose `origin
    /// top_center` line already says it, and which has to keep posting the same bytes).
    pub fn note(&self) -> Option<String> {
        (!self.default).then(|| self.label.clone())
    }
}

/// Resolve a job's origin pick against the model and the machine.
///
/// `body` is the job's own body (what an empty `origin.body` means), `frame` and `size` are the
/// stock frame the job is planned in, `blank` is where the blank sits on the plate (which is the
/// frame the machine's bed holes are published in), and `profile` is the machine under the job.
pub(crate) fn resolve(
    s: &Session,
    bodies: &[ModelBody],
    job_body: &str,
    pick: &solidcraft_doc::cam::CamOrigin,
    frame: &StockFrame,
    size: [f64; 3],
    blank: &BlankPlacement,
    profile: &crate::machine::MachineProfile,
    cmd: &'static str,
) -> Result<ResolvedOrigin> {
    if pick.is_default() {
        let mut origin = ResolvedOrigin::default_for(size);
        origin.at = [frame.centre.x - size[0] / 2.0, frame.centre.y - size[1] / 2.0, frame.top];
        return Ok(origin);
    }
    // A feature is a **binding**, not a point: it says which feature cut the zero so the operator
    // can find the same place again. The point is the face it cut or the edge it left — which is
    // what a click in the viewport gives — so a feature pick with neither is refused by name
    // instead of guessed at, because a guessed zero is the thing this command exists to prevent.
    let mut kind = pick.kind_name();
    if kind == "feature" {
        kind = match (pick.face.is_some(), pick.edge.is_some()) {
            (true, _) => "face",
            (false, true) => "edge",
            (false, false) => {
                return Err(bad(
                    cmd,
                    "a `feature` origin binds to a point of something already cut: give the `face` it cut or the \
                     `edge` it left (a pick in the viewport sets whichever was clicked), so the zero is found again \
                     after the part moves",
                ));
            }
        };
    }
    match kind {
        "stock_corner" => {
            let corner = if pick.corner.trim().is_empty() {
                solidcraft_doc::cam::CamCorner::FrontLeft
            } else if let Some(c) = solidcraft_doc::cam::CamCorner::parse(&pick.corner) {
                c
            } else {
                return Err(bad(
                    cmd,
                    format!(
                        "`{}` is not a corner of the blank: {} — front is the edge nearest the operator \
                         (the machine's −Y), left is the machine's −X. The older `bottom_left`/`top_left` \
                         spelling is read as `front_left`/`back_left`, so a design saved by an older build still opens",
                        pick.corner, solidcraft_doc::cam::CORNER_TOKENS
                    ),
                ));
            };
            let z = match pick.side.as_str() {
                "" | "top" => 0.0,
                "bottom" => -size[2],
                other => {
                    return Err(bad(cmd, format!("`{other}` is not a face of the blank to zero on: top or bottom")));
                }
            };
            let signs = corner.signs();
            let zero = [signs[0] * size[0] / 2.0, signs[1] * size[1] / 2.0, z];
            Ok(ResolvedOrigin {
                kind: "stock_corner".to_string(),
                token: "corner".to_string(),
                zero,
                at: model_of(zero, frame),
                label: format!(
                    "at the blank's {} corner, Z0 on its {} face",
                    corner.words(),
                    if z == 0.0 { "top" } else { "bottom" }
                ),
                default: false,
            })
        }
        "face" => {
            let (name, holder) = named_body(bodies, job_body, pick, cmd)?;
            let index = pick.face.ok_or_else(|| bad(cmd, "a face origin needs `face`: the face's index in the body's face order"))?;
            let (centroid, z) = planar_face(&holder, index, &name, cmd)?;
            let zero = stock_of([centroid.x, centroid.y, z], frame);
            let label = match feature_name(s, pick) {
                Some(feature) => format!("at the centre of face {index} of `{name}`, cut by {feature}"),
                None => format!("at the centre of face {index} of `{name}`"),
            };
            Ok(ResolvedOrigin {
                kind: if pick.feature.is_some() { "feature".to_string() } else { "face".to_string() },
                token: if pick.feature.is_some() { "feature".to_string() } else { "face".to_string() },
                zero,
                at: [centroid.x, centroid.y, z],
                label,
                default: false,
            })
        }
        "hole" if !pick.bed_hole.is_empty() => {
            let hole = profile
                .bed
                .holes
                .iter()
                .find(|h| h.id.eq_ignore_ascii_case(pick.bed_hole.trim()))
                .ok_or_else(|| {
                    let ids = if profile.bed.holes.is_empty() {
                        "this machine's profile publishes no bed holes".to_string()
                    } else {
                        format!(
                            "its plate's holes are {}",
                            profile.bed.holes.iter().map(|h| h.id.as_str()).collect::<Vec<_>>().join(", ")
                        )
                    };
                    bad(cmd, format!("`{}` is not a hole of the {} plate: {ids}", pick.bed_hole.trim(), profile.name))
                })?;
            // The plate's own frame (front-left corner) -> the blank's stock frame: the zero is a
            // point of the machine, so it moves with the blank's placement, not with the part.
            let zero = [
                hole.x - blank.centre[0],
                hole.y - blank.centre[1],
                -size[2],
            ];
            Ok(ResolvedOrigin {
                kind: "hole".to_string(),
                token: "hole".to_string(),
                zero,
                at: model_of(zero, frame),
                label: format!(
                    "at bed hole {} (Ø{}) of the {} plate, X{} Y{} mm on the plate",
                    hole.id,
                    trimmed(hole.d),
                    profile.name,
                    trimmed(hole.x),
                    trimmed(hole.y)
                ),
                default: false,
            })
        }
        "hole" => {
            let (name, holder) = named_body(bodies, job_body, pick, cmd)?;
            let index = pick.face.ok_or_else(|| {
                bad(cmd, "a hole origin needs `face` (the face the hole opens on) and `hole` (its loop on that face), or `bed_hole` for a hole of the machine's plate")
            })?;
            let ordinal = pick.hole.ok_or_else(|| bad(cmd, "a hole origin needs `hole`: the ordinal of the hole's loop on its face, as `cam.job` lists `loops[].ordinal`"))?;
            let geometry = face_geometry(&holder, usize::try_from(index).unwrap_or(usize::MAX), cmd)?;
            let area = area_in(&geometry, frame, &name, cmd)?;
            let i = usize::try_from(ordinal.saturating_sub(1)).unwrap_or(usize::MAX);
            if ordinal == 0 || i >= area.loops.len() {
                return Err(bad(
                    cmd,
                    format!("face {index} of `{name}` has {} loop(s), so there is no hole {ordinal}", area.loops.len()),
                ));
            }
            if !area.loops.is_hole(i) {
                return Err(bad(
                    cmd,
                    format!("loop {ordinal} of face {index} of `{name}` is the face's own outline, not a hole: a hole origin is a loop this face's boundary goes round"),
                ));
            }
            let points = area.loops.loop_at(i).ok_or_else(|| bad(cmd, format!("loop {ordinal} of face {index} of `{name}` could not be read")))?;
            let Some(hole) = circle_of(points) else {
                return Err(bad(
                    cmd,
                    format!("loop {ordinal} of face {index} of `{name}` is not round: a hole origin needs a round hole's axis, and this loop is a slot or an opening of another shape"),
                ));
            };
            // The loop is already in the stock frame, so its centre is the zero as it stands; Z is
            // the face the hole opens on.
            let zero = [hole.centre.x, hole.centre.y, area.z];
            Ok(ResolvedOrigin {
                kind: "hole".to_string(),
                token: "hole".to_string(),
                zero,
                at: model_of(zero, frame),
                label: format!(
                    "at hole Ø{} on face {index}{}",
                    trimmed(hole.diameter),
                    if pick.feature.is_some() { format!(" of `{name}`") } else { String::new() }
                ),
                default: false,
            })
        }
        "edge" => {
            let (name, holder) = named_body(bodies, job_body, pick, cmd)?;
            let index = pick.edge.ok_or_else(|| bad(cmd, "an edge origin needs `edge`: the edge's index in the body's edge order"))?;
            let tol = (holder.body.size() * 2e-3).max(1e-9);
            let edges = holder.body.edges(tol).map_err(|e| bad(cmd, format!("the edges of `{name}` could not be read: {e}")))?;
            let edge = edges.get(usize::try_from(index).unwrap_or(usize::MAX)).ok_or_else(|| {
                bad(cmd, format!("`{name}` has {} edges, so there is no edge {index}", edges.len()))
            })?;
            let mid = edge.mid;
            let zero = stock_of([mid.x, mid.y, mid.z], frame);
            let label = match feature_name(s, pick) {
                Some(feature) => format!("at the midpoint of edge {index} of `{name}`, cut by {feature}"),
                None => format!("at the midpoint of edge {index} of `{name}`"),
            };
            Ok(ResolvedOrigin {
                kind: if pick.feature.is_some() { "feature".to_string() } else { "edge".to_string() },
                token: if pick.feature.is_some() { "feature".to_string() } else { "edge".to_string() },
                zero,
                at: [mid.x, mid.y, mid.z],
                label,
                default: false,
            })
        }
        other => Err(bad(
            cmd,
            format!(
                "`{other}` is not a kind of origin: stock_corner, face, hole, edge or feature"
            ),
        )),
    }
}

/// The body a pick names, or the job's own when it names none, with the name to say in a message.
fn named_body<'a>(bodies: &'a [ModelBody], job_body: &str, pick: &solidcraft_doc::cam::CamOrigin, cmd: &'static str) -> Result<(String, &'a ModelBody)> {
    let name = if pick.body.trim().is_empty() { job_body } else { pick.body.trim() };
    match bodies.iter().find(|b| b.name == name) {
        Some(b) => Ok((name.to_string(), b)),
        None => {
            let known: Vec<&str> = bodies.iter().map(|b| b.name.as_str()).collect();
            Err(bad(
                cmd,
                format!("there is no body named `{name}`: the design has {}", if known.is_empty() { "none".to_string() } else { known.join(", ") }),
            ))
        }
    }
}

/// A planar face's centre and its height in the model, mm.
fn planar_face(body: &ModelBody, index: u64, name: &str, cmd: &'static str) -> Result<(solidcore_record::Vec3, f64)> {
    let i = usize::try_from(index).map_err(|_| bad(cmd, "the face index is too large"))?;
    if i >= body.body.face_count() {
        return Err(bad(cmd, format!("`{name}` has {} faces, so there is no face {index}", body.body.face_count())));
    }
    let tol = (body.body.size() * 2e-3).max(1e-9);
    let faces = body.body.faces(tol).map_err(|e| bad(cmd, format!("the faces of `{name}` could not be read: {e}")))?;
    let face = faces
        .iter()
        .find(|f| f.index == i)
        .ok_or_else(|| bad(cmd, format!("face {index} of `{name}` is not in the body's face list")))?;
    if face.plane_normal.is_none() {
        return Err(bad(cmd, format!("face {index} of `{name}` is not flat: a face origin is the centre of a planar face, and this one is curved")));
    }
    Ok((face.centroid, face.centroid.z))
}

/// The name of a feature an origin is bound to, refused by name when the design has none.
fn feature_name(s: &Session, pick: &solidcraft_doc::cam::CamOrigin) -> Option<String> {
    let id = pick.feature?;
    s.doc.features.iter().find(|f| f.id == id).map(|f| format!("`{}`", f.name))
}

/// A model point in the stock frame, mm.
fn stock_of(p: [f64; 3], frame: &StockFrame) -> [f64; 3] {
    [p[0] - frame.centre.x, p[1] - frame.centre.y, p[2] - frame.top]
}

/// A stock-frame point in the model, mm.
fn model_of(p: [f64; 3], frame: &StockFrame) -> [f64; 3] {
    [p[0] + frame.centre.x, p[1] + frame.centre.y, p[2] + frame.top]
}

/// A number with its trailing zeros off, for prose.
fn trimmed(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// `cam.job.origin`: what the machine calls zero for this job.
fn set_origin(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.job.origin";
    let q: CamOriginParams = serde_json::from_value(p.clone()).map_err(|e| EngineError::BadParams { cmd: CMD.to_string(), msg: e.to_string() })?;
    crate::cmd::cam::ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job to give an origin to: run `cam.job.create` first, with the face to machine selected".to_string(),
        ));
    };
    // **A zero that belongs to one side of a two-sided job.** The blank that cannot be registered
    // on the same physical corner twice is the ordinary case on a machine with a plate you clamp
    // to, and the answer cannot be "shift the posted file by hand": each side states the corner it
    // zeroes on, and the program for that side is posted through that corner.
    if let Some(raw) = q.setup.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
        let index = side_index(raw, job.setup.setup_count(), CMD)?;
        if let Some(side) = q.side.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
            if !matches!(side, "top") {
                return Err(bad(
                    CMD,
                    format!(
                        "`side: {side}` is the whole job's zero face, not one side's: give it without `setup`, or set this side's corner only — \
                         a turned-over blank's Z0 is the new top face and the sheet says so"
                    ),
                ));
            }
        }
        if let Some(kind) = q.kind.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
            if !matches!(kind, "stock_corner" | "corner") {
                return Err(bad(
                    CMD,
                    format!(
                        "`kind: {kind}` cannot be one side's own zero: a face, hole, edge or feature is a point of the job and both programs read it. \
                         One side's own zero is a corner of the blank (`{}`), which is what `setup` + `corner` sets",
                        solidcraft_doc::cam::CORNER_TOKENS
                    ),
                ));
            }
        }
        let corner = match q.corner.as_deref().map(str::trim).filter(|c| !c.is_empty()).and_then(solidcraft_doc::cam::CamCorner::parse) {
            Some(c) => c,
            None => {
                return Err(bad(
                    CMD,
                    format!(
                        "a per-side zero needs a `corner` of the blank ({}): nothing is guessed about where a program is zeroed",
                        solidcraft_doc::cam::CORNER_TOKENS
                    ),
                ));
            }
        };
        let mut setup = job.setup.clone();
        while setup.placements.len() <= index {
            setup.placements.push(Default::default());
        }
        setup.placements[index].zero_corner = corner.token().to_string();
        let job = crate::cmd::cam::plan_setup(s, &setup, None, CMD)?;
        s.cam = Some(job);
        crate::cmd::cam::job_changed(s);
        crate::cmd::cam::write_setup(s);
        return crate::cmd::cam::job_value(s);
    }
    let pick = pick_from(s, &q, &job.body, CMD)?;
    let mut setup = job.setup.clone();
    setup.origin = pick;
    // Planned before anything is written: a refused origin leaves the job, and its program, alone.
    let job = crate::cmd::cam::plan_setup(s, &setup, None, CMD)?;
    s.cam = Some(job);
    crate::cmd::cam::job_changed(s);
    crate::cmd::cam::write_setup(s);
    crate::cmd::cam::job_value(s)
}

/// The setup index a `setup: a|b|side_a|side_b|0|1|…` parameter names — the one selector every CAM
/// command takes, resolved against this job's own count.
fn side_index(raw: &str, count: usize, cmd: &'static str) -> Result<usize> {
    Ok(usize::from(setup_choice(Some(raw), count, cmd)?.unwrap_or(0)))
}

/// The document's origin for a call: either the selection's own pick, or what the caller named.
///
/// A caller may name the kind (`kind: "hole"`), or leave it out and let what it named decide
/// (`bed_hole` is a hole, `corner` is a stock corner, `face` a face). A pick from the selection is
/// the same pick a click in the viewport makes.
fn pick_from(s: &Session, q: &CamOriginParams, job_body: &str, cmd: &'static str) -> Result<solidcraft_doc::cam::CamOrigin> {
    use solidcraft_doc::cam::CamOrigin;
    let mut pick = CamOrigin { kind: q.kind.clone().unwrap_or_default().trim().to_ascii_lowercase(), ..CamOrigin::default() };
    if pick.kind == "default" || pick.kind == "none" {
        return Ok(CamOrigin::default());
    }
    if q.from_selection {
        // The last pick wins, the way every other command reads a selection: the operator's most
        // recent click is the one they mean.
        for sel in s.selection.iter().rev() {
            match sel {
                crate::Sel::Face { body, index, .. } => {
                    pick.body.clone_from(body);
                    pick.face = Some(*index as u64);
                    if pick.kind.is_empty() {
                        pick.kind = if q.feature.is_some() { "feature".into() } else { "face".into() };
                    }
                    break;
                }
                crate::Sel::Edge { body, index, .. } => {
                    pick.body.clone_from(body);
                    pick.edge = Some(*index as u64);
                    if pick.kind.is_empty() {
                        pick.kind = if q.feature.is_some() { "feature".into() } else { "edge".into() };
                    }
                    break;
                }
                crate::Sel::Feature { id } => {
                    pick.feature = Some(*id);
                    pick.kind = "feature".into();
                    break;
                }
                _ => {}
            }
        }
        if pick.kind.is_empty() {
            return Err(bad(
                cmd,
                "`from_selection` is set but nothing is selected: pick a face, an edge or a feature first, or name the origin (`corner`, `face` + `hole`, `edge`, `bed_hole`)",
            ));
        }
    }
    if let Some(corner) = q.corner.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
        // One spelling in the file: whatever alias the caller used, the job stores the canonical
        // token, so a reloaded design and a rendered sheet say the same words.
        pick.corner = solidcraft_doc::cam::CamCorner::parse(corner).map_or_else(|| corner.to_ascii_lowercase(), |c| c.token().to_string());
        if pick.kind.is_empty() {
            pick.kind = "stock_corner".into();
        }
    }
    if let Some(side) = q.side.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
        pick.side = side.to_ascii_lowercase();
        if pick.kind.is_empty() {
            pick.kind = "stock_corner".into();
        }
    }
    if let Some(body) = q.body.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
        pick.body = body.to_string();
    }
    if let Some(face) = q.face {
        pick.face = Some(face);
    }
    if let Some(hole) = q.hole {
        pick.hole = Some(hole);
        if pick.kind.is_empty() {
            pick.kind = "hole".into();
        }
    }
    if let Some(bed) = q.bed_hole.as_deref().map(str::trim).filter(|c| !c.is_empty()) {
        pick.bed_hole = bed.to_string();
        pick.kind = "hole".into();
        pick.body = job_body.to_string();
    }
    if let Some(edge) = q.edge {
        pick.edge = Some(edge);
        if pick.kind.is_empty() {
            pick.kind = "edge".into();
        }
    }
    if let Some(feature) = q.feature {
        pick.feature = Some(feature);
        if pick.kind.is_empty() || pick.kind == "face" || pick.kind == "edge" {
            pick.kind = "feature".into();
        }
    }
    if pick.kind.is_empty() {
        return Err(bad(
            cmd,
            "nothing to set: name a kind of origin — `corner` (any of the blank's four, and `side` top or bottom), `face`, `hole` (a face + its `hole`, or a `bed_hole`), `edge`, or `feature` — or pick one with `from_selection`; `kind: \"default\"` puts the zero back on the blank's bottom-left corner",
        ));
    }
    Ok(pick)
}

/// The commands of the job's origin.
pub const COMMANDS: &[CommandSpec] = &[CommandSpec::new("cam.job.origin", "Set Work Origin", crate::checked!("cam.job.origin", set_origin))
    .at("MANUFACTURE", "SETUP")
    .icon("origin")
    .contract(&ORIGIN_CONTRACT)
    .output(output_schema_for::<crate::schema::cam::CamJobResult>)
    .params(
        "kind?: stock_corner | face | hole | edge | feature | default — what the machine calls zero, or `default` for the \
         blank's front-left corner at its top face (which is what every job had before, and what posts the same program); \
         corner?: front_left | front_right | back_left | back_right (a `stock_corner`), the words the setup sheet prints and the job \
         file stores — `bottom_*`/`top_*` are read as aliases of `front_*`/`back_*`; side?: top | bottom — which face \
         of the blank Z0 is on (a `stock_corner`); setup?: a | b (0 | 1) — set **that side's own** zero corner in a \
         two-sided job instead of the whole job's origin, which is the re-zero a blank that cannot be registered on the \
         same physical corner twice needs; body?: the body a face, hole, edge or feature is on (default: the \
         job's own); face?: the face's index in that body's face order; hole?: the ordinal of the hole's loop on that face \
         (a `hole` of the part); bed_hole?: a plate hole's id (`P3`) — a hole of the machine's own bed table, so the zero \
         is a point of the machine and moves with the blank; edge?: the edge's index in the body's edge order; feature?: \
         the id of the feature that cut the point, for `feature` (the origin an operator re-picks after a flip); \
         from_selection?: true reads the pick from the selection instead of naming it → sets the job's zero, re-plans \
         every operation and returns the job with the origin, its point in the stock frame and in the model, and the \
         words the program's header and the setup sheet print; refuses a face that is not flat, a loop that is not a \
         hole or is not round, an edge or bed hole that does not exist, naming the ones that do",
    )];

const ORIGIN_CONTRACT: crate::schema::TypedContract<CamOriginParams> = crate::schema::TypedContract::new();

#[cfg(test)]
#[path = "cam_origin_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests;