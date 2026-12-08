//! The CAM exchange: the app's side of the file boundary with an independent CAM toolchain.
//!
//! The CAM toolchain is a separate program. It reads standard drawings and writes a
//! `toolpath.json` contract; it knows nothing about this app, this app's design format or
//! this app's commands. That is the point: it can ship on its own schedule, and a design
//! opened here in a year still machines the same way.
//!
//! So the three commands here never link it, never call it in process and never hand it a
//! design:
//!
//! - [`export`] (`cam.exchange.export`) writes the boundary of the picked body's up-facing
//!   face as a DXF: `AC1015`, millimetres, exact `LINE`/`ARC`/`CIRCLE` entities, the outer
//!   loop on `OUTLINE` and its holes on `CUT`. That file is the whole interface, because a
//!   drawing is a standard and standards do not change when either side does.
//! - [`plan`] (`cam.exchange.plan`) starts the toolchain on that file and reads the
//!   `toolpath.json` it writes back. It reports the job, never its own geometry: what is cut
//!   is what the drawing holds.
//! - [`watch`] (`cam.exchange.watch`) writes one page with the job inside it, which plays the
//!   cut in a browser from `file://` with no server. The page is the toolchain's own
//!   simulator, so what is watched is what the toolchain will run.
//!
//! ## Why a face and not a silhouette
//!
//! A 2.5D job clears a flat area. Here that area is a face's own boundary, holes included, so
//! what gets cut is what was picked rather than an outline guessed from the shadow. A body
//! with no face pointing up has no such area, and the commands say so.
//!
//! ## In the browser
//!
//! There is nothing to start there, so `export` still writes (into the web host's file store)
//! while `plan` and `watch` refuse, naming what they need. Nothing in the app requires a
//! program to exist.

use std::path::{Path, PathBuf};
use std::time::Instant;

use serde_json::Value;
use solidcraft_geom::prelude::*;
use solidcore_record::{Loop2, Plane, Seg2, Vec2};

use crate::cmd::CommandSpec;
use crate::params::bad;
use crate::schema::cam_exchange::{
    ExchangeExportParams, ExchangeExportResult, ExchangeFace, ExchangePlanParams, ExchangePlanResult, ExchangeWatchParams,
    ExchangeWatchResult,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

/// Chord tolerance the face is tessellated at to find its edges, mm.
const MESH_TOLERANCE: f64 = 0.01;
/// How far apart two ends may be and still be the same point, mm.
const JOIN_TOLERANCE: f64 = 1e-4;
/// Largest file read back from the toolchain, bytes.
const MAX_READ: usize = 64 << 20;
/// The key the advisor is asked for when **nobody** names a material: the toolchain's own
/// conservative row, the one it reports at `low` confidence.
///
/// Deliberately not a real material. This constant used to read `pvc_foam` — the material this
/// workshop cuts most — and was passed to the advisor before resolution, so a call that named
/// nothing was planned on foam-board feeds (15 000 rpm, 1530 mm/min, 4.00 mm deep) while the
/// design's own blank said rigid PVC, and the reply announced that guess as `confidence high`.
/// A guess is now spelled as a guess: see [`MaterialChoice`].
const ASSUMED_MATERIAL: &str = "_default";
/// The toolchain's program, as it is named on a machine that installed it.
const CLI_NAME: &str = "solidcraft-cam";
/// Where a sibling checkout of the toolchain keeps its program, relative to the home folder:
/// a development machine's copy, looked at only after `PATH`.
const SIBLING_CLI: &[&str] = &[
    "solidcraft-cam/crates/target/debug/solidcraft-cam",
    "solidcraft-cam/crates/target/release/solidcraft-cam",
];
/// Where a sibling checkout keeps the simulator page, relative to the home folder.
const SIBLING_VIEWER: &str = "solidcraft-cam/viewer/cam-sim.html";
/// The markers the simulator page keeps its own sample between; the job goes there.
const EMBED_START: &str = "/*EMBED_SAMPLE_START*/";
const EMBED_END: &str = "/*EMBED_SAMPLE_END*/";
/// The folder under the temporary folder the exchange writes in.
const FOLDER: &str = "solidcraft-cam-exchange";
/// The file that names the most recently planned job.
const LAST: &str = "last.json";

const EXPORT_CONTRACT: TypedContract<ExchangeExportParams> = TypedContract::new();
const PLAN_CONTRACT: TypedContract<ExchangePlanParams> = TypedContract::new();
const WATCH_CONTRACT: TypedContract<ExchangeWatchParams> = TypedContract::new();

/// The commands of the exchange: a drawing out, a toolpath back, and the page that plays it.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.exchange.export", "Export DXF for CAM", crate::checked!("cam.exchange.export", export))
        .at("MANUFACTURE", "SETUP")
        .icon("dxf")
        .noundo()
        .contract(&EXPORT_CONTRACT)
        .output(output_schema_for::<ExchangeExportResult>)
        .params(
            "body?: the body to write (default: the selected body, else the only body in the design); face?: \
             {body, index} to write that face's boundary instead of the body's highest up-facing face; path?: the \
             .dxf to write (default: the exchange folder for that body); tolerance?: mm for curves that are not \
             circles or lines (default 0.01) → writes the face's closed loops as an AutoCAD 2000 DXF in millimetres, \
             the outer loop on OUTLINE and its holes on CUT, exact LINE/ARC/CIRCLE entities; fails when the body is a \
             mesh, has no face facing up, or the face's boundary does not close",
        ),
    CommandSpec::new("cam.exchange.plan", "Plan CAM Toolpath", crate::checked!("cam.exchange.plan", plan))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("import")
        .noundo()
        .contract(&PLAN_CONTRACT)
        .output(output_schema_for::<ExchangePlanResult>)
        .params(
            "dxf?: the drawing to plan (default: export the selected body first, so one call goes from a body to a \
             toolpath); body?: the body to export when there is no dxf; out_dir?: where the job is written; material?: \
             else the job's blank own material, else the advisor's conservative default (said as assumed); stock?: \
             [x, y, z] mm; thickness?: mm; depth?: mm; tool_diameter?: mm; flutes?: int; \
             tabs?: `count:width:height` mm; advise?: bool (default true, sizes the tool and speeds for the material); \
             program?: bool (default true, posts G-code as well) → starts the CAM toolchain on the drawing, reads the \
             toolpath.json it writes and reports the job: operations, segments, tools, stock, the material it was \
             advised for and where that material came from, warnings and the program's own messages; fails when the \
             toolchain is not installed, refuses the drawing, or writes nothing, saying which",
        ),
    CommandSpec::new("cam.exchange.watch", "Watch CAM Simulation", crate::checked!("cam.exchange.watch", watch))
        .at("MANUFACTURE", "SIMULATE")
        .icon("play")
        .noundo()
        .contract(&WATCH_CONTRACT)
        .output(output_schema_for::<ExchangeWatchResult>)
        .params(
            "job?: the toolpath.json to play (default: the last job planned); path?: where to write the page (default: \
             cam-sim.html beside the job) → writes one page with the job inside it that plays the cut in a browser \
             from file:// with no server, and returns its file:// URL; fails when there is no job yet or the simulator \
             page is not installed",
        ),
];

// ---------------------------------------------------------------------------------------
// The drawing: one up-facing face as exact loops in world millimetres.
// ---------------------------------------------------------------------------------------

/// One face, written out.
struct Drawing {
    /// Closed loops: the outer one first, then holes, largest first.
    loops: Vec<Loop2>,
    /// The face's index in its body.
    face: usize,
    /// The height of the face above the world origin, mm.
    plane_z: f64,
    /// Boundary chains that did not close, and so are not in the drawing.
    open: usize,
}

/// A horizontal plane's frame as a rotation and a shift in world XY: the point `p` in the
/// plane is `offset + (cos·p.x − sin·p.y, sin·p.x + cos·p.y)` in the world. `None` when the
/// plane does not face up, where no flat drawing exists.
fn xy_frame(plane: &Plane) -> Option<(f64, f64, Vec2)> {
    let n = plane.normal();
    if n.z < 0.999 {
        return None;
    }
    let (c, s) = (plane.x.x, plane.x.y);
    if !(c.is_finite() && s.is_finite()) || (c * c + s * s - 1.0).abs() > 1e-6 {
        return None;
    }
    Some((c, s, Vec2::new(plane.origin.x, plane.origin.y)))
}

/// A point of the plane in world XY.
fn to_world_xy(p: Vec2, (c, s, offset): (f64, f64, Vec2)) -> Vec2 {
    Vec2::new(offset.x + c * p.x - s * p.y, offset.y + s * p.x + c * p.y)
}

/// One plane segment in world XY. Exact: the map is a rotation about Z and a shift, so a line
/// stays a line and an arc keeps its radius and sweep.
fn seg_to_world_xy(seg: &Seg2, frame: (f64, f64, Vec2)) -> Seg2 {
    let (c, s, _) = frame;
    let angle = s.atan2(c);
    let map = |p: Vec2| to_world_xy(p, frame);
    match *seg {
        Seg2::Line { a, b } => Seg2::Line { a: map(a), b: map(b) },
        Seg2::Arc { center, radius, start, sweep } => Seg2::Arc { center: map(center), radius, start: start + angle, sweep },
        Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: map(p0), p1: map(p1), p2: map(p2), p3: map(p3) },
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: map(a), apex: map(apex), b: map(b), w },
        Seg2::Bezier { n, p } => {
            let mut q = p;
            for v in q.iter_mut() {
                *v = map(*v);
            }
            Seg2::Bezier { n, p: q }
        }
    }
}

/// Chain segments that share endpoints into closed loops, allowing any segment to be
/// reversed. A chain that never comes back to its own start is counted, not drawn.
fn chain_loops(mut pieces: Vec<Seg2>, tol: f64) -> (Vec<Loop2>, usize) {
    let mut loops: Vec<Loop2> = Vec::new();
    let mut open = 0_usize;
    while let Some(first) = pieces.pop() {
        let start = first.start();
        let mut segs = vec![first];
        loop {
            let Some(end) = segs.last().map(Seg2::end) else { break };
            if end.dist(start) <= tol {
                break;
            }
            let hit = pieces.iter().position(|s| s.start().dist(end) <= tol || s.end().dist(end) <= tol);
            match hit {
                Some(i) => {
                    let mut next = pieces.remove(i);
                    if next.start().dist(end) > tol {
                        next = next.reversed();
                    }
                    segs.push(next);
                }
                None => break,
            }
        }
        let closed = segs.last().is_some_and(|s| s.end().dist(start) <= tol);
        if closed && !segs.is_empty() {
            loops.push(Loop2 { segs });
        } else {
            open += 1;
        }
    }
    // The outline first, then the holes, each largest first: a reader that cuts inners before
    // outers does the right thing, and the toolchain classifies by containment anyway.
    loops.sort_by(|a, b| b.signed_area().abs().total_cmp(&a.signed_area().abs()));
    (loops, open)
}

/// The boundary of one face of a body, in world XY millimetres.
fn face_drawing(body: &solidcraft_doc::ModelBody, index: usize, tolerance: f64) -> Result<Drawing> {
    let name = body.name.clone();
    let bod = &body.body;
    if bod.is_mesh() {
        return Err(bad("cam.exchange.export", format!("`{name}` is a mesh body: its faces have no exact boundary to draw")));
    }
    if index >= bod.face_count() {
        return Err(bod_too_few_faces(&name, index, bod.face_count()));
    }
    let Some(plane) = bod.face_plane(index) else {
        return Err(bad(
            "cam.exchange.export",
            format!("face {index} of `{name}` is not flat: a 2.5D drawing is one flat face's boundary"),
        ));
    };
    let normal = plane.normal();
    if normal.z < 0.999 {
        return Err(bad(
            "cam.exchange.export",
            format!(
                "face {index} of `{name}` does not face up (normal {:.2}, {:.2}, {:.2}): a 2.5D job machines the top of a part",
                normal.x, normal.y, normal.z
            ),
        ));
    }
    let Some(frame) = xy_frame(&plane) else {
        return Err(bad(
            "cam.exchange.export",
            format!("face {index} of `{name}` is not parallel to the drawing plane XY, so its boundary cannot be drawn flat"),
        ));
    };
    let size = bod.size();
    let mesh = bod
        .mesh(&solidcraft_kernel::MeshTolerance::chord(tolerance.max(MESH_TOLERANCE * 0.1)))
        .map_err(|e| EngineError::Other(format!("`{name}` could not be tessellated to read its faces: {e}")))?;
    let face = u32::try_from(index).map_err(|_| bad("cam.exchange.export", "the face index is too large"))?;
    let edges = mesh.face_edges(face);
    if edges.is_empty() {
        return Err(bad(
            "cam.exchange.export",
            format!("face {index} of `{name}` has no boundary edges: there is nothing to draw"),
        ));
    }
    let projected = bod.planar_edges(&plane, &edges);
    let mut segs: Vec<Seg2> = Vec::new();
    for (i, edge) in projected.iter().enumerate() {
        let Some(pieces) = edge else {
            let which = edges.get(i).copied().unwrap_or(i);
            return Err(bad(
                "cam.exchange.export",
                format!(
                    "edge {which} of face {index} of `{name}` is not an exact curve in that face's plane, so its boundary cannot be read"
                ),
            ));
        };
        // The kernel hands each piece back as an exact segment or as a free-form spline (a boundary
        // its certificate keeps as one B-spline). A spline is sampled to a chain of lines at the
        // drawing's own tolerance; the exact segments pass through unchanged.
        for piece in pieces {
            match piece {
                solidcraft_kernel::PlanarPiece::Seg(seg) => segs.push(seg_to_world_xy(seg, frame)),
                solidcraft_kernel::PlanarPiece::Spline(sp) => {
                    let Ok(degree) = u8::try_from(sp.degree) else { continue };
                    let steps = match sp.points.len() * (usize::from(degree) + 1) {
                        0 => continue,
                        n => n,
                    };
                    let nurbs = solidcraft_sketch::Nurbs { knots: sp.knots.clone(), weights: sp.weights.clone() };
                    let world: Vec<Vec2> = (0..=steps)
                        .filter_map(|i| nurbs.point(&sp.points, degree, (i as f64 / steps as f64).min(1.0)))
                        .map(|p| to_world_xy(p, frame))
                        .collect();
                    for w in world.windows(2) {
                        segs.push(Seg2::Line { a: w[0], b: w[1] });
                    }
                }
            }
        }
    }
    let (mut loops, open) = chain_loops(segs, JOIN_TOLERANCE.max(size * 1e-9));
    loops.retain(|l| l.signed_area().abs() > 1e-9);
    if loops.is_empty() {
        return Err(bad(
            "cam.exchange.export",
            format!("face {index} of `{name}` encloses no closed area: there is nothing to cut out"),
        ));
    }
    Ok(Drawing { loops, face: index, plane_z: plane.origin.z, open })
}

fn bod_too_few_faces(name: &str, index: usize, count: usize) -> EngineError {
    bad("cam.exchange.export", format!("`{name}` has {count} faces, so there is no face {index}"))
}

/// The up-facing face of a body with the most area to cut: the one a flat drawing of the
/// body is made from when the caller does not name a face.
fn highest_face(body: &solidcraft_doc::ModelBody, tolerance: f64) -> Result<Drawing> {
    let bod = &body.body;
    if bod.is_mesh() {
        return Err(bad(
            "cam.exchange.export",
            format!("`{}` is a mesh body: it has no exact faces to draw", body.name),
        ));
    }
    let mut best: Option<(f64, Drawing)> = None;
    for index in 0..bod.face_count() {
        let Some(plane) = bod.face_plane(index) else { continue };
        if plane.normal().z < 0.999 {
            continue;
        }
        let Ok(d) = face_drawing(body, index, tolerance) else { continue };
        let area: f64 = d.loops.first().map(|l| l.signed_area().abs()).unwrap_or(0.0);
        if best.as_ref().is_none_or(|(a, _)| area > *a) {
            best = Some((area, d));
        }
    }
    match best {
        Some((_, d)) => Ok(d),
        None => Err(bad(
            "cam.exchange.export",
            format!(
                "`{}` has no face facing up with a closed boundary: turn the part so the side to machine faces up",
                body.name
            ),
        )),
    }
}

// ---------------------------------------------------------------------------------------
// Where things live.
// ---------------------------------------------------------------------------------------

/// A name for a folder that is safe on every file system: lower case, letters, digits and
/// dashes, at most 40 characters.
fn slug(name: &str) -> String {
    let mut out = String::new();
    for ch in name.chars() {
        let c = ch.to_ascii_lowercase();
        if c.is_ascii_alphanumeric() {
            out.push(c);
        } else if !out.ends_with('-') {
            out.push('-');
        }
        if out.len() >= 40 {
            break;
        }
    }
    let trimmed = out.trim_matches('-').to_string();
    if trimmed.is_empty() { "part".to_string() } else { trimmed }
}

/// The exchange folder, under the temporary folder.
fn exchange_root() -> PathBuf {
    solidcraft_io::vfs::temp_dir().join(FOLDER)
}

/// The folder a body's job is written in.
fn job_folder(body: &str) -> PathBuf {
    exchange_root().join(slug(body))
}

/// The body a command works on: the one named, else the selected one, else the only one.
fn pick_body(s: &Session, named: Option<&str>, cmd: &str) -> Result<String> {
    if let Some(name) = named.map(str::trim).filter(|n| !n.is_empty()) {
        let state = s.model.state();
        if state.bodies.iter().any(|b| b.name == name) {
            return Ok(name.to_string());
        }
        return Err(bad(cmd, format!("there is no body named `{name}`")));
    }
    for sel in s.selection.iter().rev() {
        match sel {
            crate::Sel::Body { name } => return Ok(name.clone()),
            crate::Sel::Face { body, .. } => return Ok(body.clone()),
            _ => {}
        }
    }
    let state = s.model.state();
    match state.bodies.as_slice() {
        [only] => Ok(only.name.clone()),
        [] => Err(bad(cmd, "there is no body to work on: make one first")),
        many => {
            let names: Vec<&str> = many.iter().map(|b| b.name.as_str()).take(6).collect();
            Err(bad(cmd, format!("select the body to machine first: this design has {} ({})", many.len(), names.join(", "))))
        }
    }
}

/// The body's model entry, by name.
fn body_named(s: &Session, name: &str) -> Result<solidcraft_doc::ModelBody> {
    s.model
        .state()
        .bodies
        .iter()
        .find(|b| b.name == name)
        .cloned()
        .ok_or_else(|| bad("cam.exchange.export", format!("there is no body named `{name}`")))
}

/// Write bytes where a command says, making the folder.
fn write_at(path: &Path, bytes: &[u8]) -> Result<()> {
    if let Some(dir) = path.parent() {
        solidcraft_io::vfs::create_dir_all(&dir.to_string_lossy())
            .map_err(|e| EngineError::Other(format!("the folder `{}` could not be made: {e}", dir.display())))?;
    }
    solidcraft_io::vfs::write(&path.to_string_lossy(), bytes)
        .map_err(|e| EngineError::Other(format!("`{}` could not be written: {e}", path.display())))
}

// ---------------------------------------------------------------------------------------
// cam.exchange.export
// ---------------------------------------------------------------------------------------

fn export(s: &mut Session, p: &Value) -> Result<Value> {
    let q: ExchangeExportParams = serde_json::from_value(p.clone())
        .map_err(|e| EngineError::BadParams { cmd: "cam.exchange.export".to_string(), msg: e.to_string() })?;
    let tolerance = q.tolerance.unwrap_or(MESH_TOLERANCE);
    if !(tolerance.is_finite() && tolerance > 0.0 && tolerance <= 1.0) {
        return Err(bad("cam.exchange.export", "`tolerance` must be more than 0 and at most 1 mm"));
    }
    let (body_name, wanted) = match &q.face {
        Some(ExchangeFace { body, index }) => {
            let index = usize::try_from(*index).map_err(|_| bad("cam.exchange.export", "the face index is too large"))?;
            (body.clone(), Some(index))
        }
        None => (pick_body(s, q.body.as_deref(), "cam.exchange.export")?, None),
    };
    let body = body_named(s, &body_name)?;
    let drawing = match wanted {
        Some(index) => face_drawing(&body, index, tolerance)?,
        None => highest_face(&body, tolerance)?,
    };
    let (text, entities, bounds, bytes) = drawing_dxf(&drawing)?;
    let path = match q.path.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
        Some(p) => PathBuf::from(p),
        None => job_folder(&body_name).join(format!("{}.dxf", slug(&body_name))),
    };
    write_at(&path, text.as_bytes())?;
    Ok(serde_json::json!(ExchangeExportResult {
        path: path.to_string_lossy().to_string(),
        body: body_name,
        face: drawing.face as u64,
        plane_z: drawing.plane_z,
        loops: drawing.loops.len() as u64,
        holes: drawing.loops.len().saturating_sub(1) as u64,
        entities,
        bytes,
        bounds,
        open_chains: drawing.open as u64,
    }))
}

/// A `PathBuf` from a string, kept in one place so the conversion reads once.

/// The drawing as DXF text, with how many entities it holds, its extents and its size.
///
/// Upstream replaced the multi-shape `loop_shapes` helper with `loop_lwpolyline`, which draws one
/// loop as one bulged polyline instead of splitting it into line and arc entities. The geometry is
/// the same loop; the entity count is now one per boundary loop rather than one per piece of it.
fn drawing_dxf(d: &Drawing) -> Result<(String, u64, [f64; 4], u64)> {
    use solidcraft_io::{DxfEntity, DxfLayer};

    /// `$INSUNITS` 4, the DXF code for millimetres: the drawing is in the CAM frame's mm.
    const UNITS_MM: i32 = 4;

    let layers = vec![DxfLayer::new("OUTLINE", 7), DxfLayer::new("CUT", 1)];
    let mut entities: Vec<DxfEntity> = Vec::new();
    for (i, lp) in d.loops.iter().enumerate() {
        // The outer loop is what a profile cuts; the rest are holes and pockets inside it.
        let layer = if i == 0 { "OUTLINE" } else { "CUT" }.to_string();
        entities.push(DxfEntity { layer, shape: solidcraft_io::loop_lwpolyline(lp) });
    }
    let text = solidcraft_io::write_dxf_drawing_units(&layers, &entities, UNITS_MM)
        .map_err(|e| EngineError::Other(format!("the drawing could not be written as DXF: {e}")))?;
    let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for lp in &d.loops {
        for p in lp.polyline(MESH_TOLERANCE) {
            if !(p.x.is_finite() && p.y.is_finite()) {
                continue;
            }
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    if !(lo.x.is_finite() && hi.x.is_finite()) {
        return Err(EngineError::Other("the drawing has no finite points to place".to_string()));
    }
    let bytes = text.len() as u64;
    let count = entities.len() as u64;
    Ok((text, count, [lo.x, lo.y, hi.x, hi.y], bytes))
}

// ---------------------------------------------------------------------------------------
// cam.exchange.plan
// ---------------------------------------------------------------------------------------

/// The CAM toolchain's program: the one `SOLIDCRAFT_CAM_CLI` names, else the one on `PATH`,
/// else a sibling checkout's own build. `None` in the browser, where nothing runs.
fn cam_cli() -> Option<PathBuf> {
    #[cfg(target_arch = "wasm32")]
    {
        None
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        if let Some(named) = std::env::var_os("SOLIDCRAFT_CAM_CLI") {
            let path = PathBuf::from(named);
            if path.is_file() {
                return Some(path);
            }
        }
        let exe = format!("{CLI_NAME}{}", std::env::consts::EXE_SUFFIX);
        if let Some(paths) = std::env::var_os("PATH") {
            for dir in std::env::split_paths(&paths) {
                let candidate = dir.join(&exe);
                if candidate.is_file() {
                    return Some(candidate);
                }
            }
        }
        let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE"))?;
        SIBLING_CLI.iter().map(|rel| PathBuf::from(&home).join(rel)).find(|p| p.is_file())
    }
}

/// Start the toolchain with `args`: what it printed, or why it refused.
#[cfg(not(target_arch = "wasm32"))]
fn run_cli(program: &Path, args: &[String]) -> std::result::Result<String, String> {
    use std::process::{Command, Stdio};
    let out = Command::new(program).args(args).stdin(Stdio::null()).output().map_err(|e| {
        format!(
            "the CAM toolchain could not be started at `{}` ({e}); set SOLIDCRAFT_CAM_CLI to it, or install it on PATH",
            program.display()
        )
    })?;
    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    if out.status.success() {
        return Ok(stdout);
    }
    let stderr = String::from_utf8_lossy(&out.stderr);
    let said: Vec<&str> = stderr.lines().chain(stdout.lines()).map(str::trim).filter(|l| !l.is_empty()).collect();
    let why = said.iter().rev().take(3).rev().copied().collect::<Vec<_>>().join("; ");
    Err(format!(
        "the CAM toolchain refused the drawing{}",
        if why.is_empty() { String::new() } else { format!(": {why}") }
    ))
}

/// What a `toolpath.json` holds, as far as a report needs to say.
struct JobSummary {
    contract: String,
    operations: u64,
    segments: u64,
    tools: u64,
    stock: [f64; 3],
    warnings: Vec<String>,
}

impl JobSummary {
    /// Read a job written by any version of the toolchain: a field this build does not know
    /// is ignored, and one it expects but finds missing reads as nothing, never as a failure.
    fn of(job: &Value) -> JobSummary {
        let array = |v: Option<&Value>| v.and_then(Value::as_array).map(|a| a.len()).unwrap_or(0);
        let operations_value = job.get("operations");
        let operations = array(operations_value);
        let segments: usize = operations_value
            .and_then(Value::as_array)
            .map(|ops| ops.iter().map(|o| array(o.get("segments"))).sum())
            .unwrap_or(0);
        let size = job.get("stock").and_then(|s| s.get("size")).and_then(Value::as_array);
        let mut stock = [0.0_f64; 3];
        if let Some(values) = size {
            for (slot, value) in stock.iter_mut().zip(values) {
                *slot = value.as_f64().unwrap_or(0.0);
            }
        }
        let warnings = job
            .get("meta")
            .and_then(|m| m.get("warnings"))
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_str).map(str::to_string).collect())
            .unwrap_or_default();
        JobSummary {
            contract: job.get("schema").and_then(Value::as_str).unwrap_or_default().to_string(),
            operations: operations as u64,
            segments: segments as u64,
            tools: array(job.get("tools")) as u64,
            stock,
            warnings,
        }
    }
}

/// Which of the three ways the material the advisor is asked for was chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MaterialFrom {
    /// The call named it, so the advisor is answering the caller's own question.
    Call,
    /// The call named none and the job's blank did: the material the design is filed under.
    Blank,
    /// Neither named one: the numbers come from the advisor's conservative row, and the
    /// choice is nobody's but this fallback's.
    Assumed,
}

impl MaterialFrom {
    /// The word the reply files the choice under, for a reader that wants it machine-readable.
    fn name(self) -> &'static str {
        match self {
            MaterialFrom::Call => "call",
            MaterialFrom::Blank => "blank",
            MaterialFrom::Assumed => "assumed",
        }
    }
}

/// The material key the advisor is asked for, and **who named it**.
///
/// This is the whole reason the type exists. The toolchain resolves a key into a row and reports
/// how sure it is of that row, but certainty in the row is not certainty in the choice: a key
/// this app picked for a caller it heard nothing from is an assumption of ours, however well the
/// table knows the material. So the choice is made once, here, and the sentence that travels with
/// the job says which of the three ways it was made — a caller's word, the job's blank, or an
/// assumption — instead of dressing the last one up as a resolution.
struct MaterialChoice {
    /// The key handed to the advisor.
    key: String,
    /// The caller's or the blank's own word for it, as it was written. Empty when assumed.
    named: String,
    /// Who named it.
    from: MaterialFrom,
}

impl MaterialChoice {
    /// Decide the key: the call's word, else the job's blank's, else the conservative row.
    ///
    /// A word of blanks is no word at all in either place, which is why both are trimmed and
    /// emptied before they are considered.
    fn of(asked: Option<&str>, blank: Option<&str>) -> MaterialChoice {
        if let Some(word) = asked.map(str::trim).filter(|w| !w.is_empty()) {
            return MaterialChoice { key: word.to_string(), named: word.to_string(), from: MaterialFrom::Call };
        }
        if let Some(word) = blank.map(str::trim).filter(|w| !w.is_empty()) {
            return MaterialChoice { key: word.to_string(), named: word.to_string(), from: MaterialFrom::Blank };
        }
        MaterialChoice { key: ASSUMED_MATERIAL.to_string(), named: String::new(), from: MaterialFrom::Assumed }
    }

    /// Where the material came from, in the reply's own words.
    ///
    /// Carried ahead of the toolchain's messages, because the toolchain cannot say this: it is
    /// handed a key and knows nothing about the call or the design the key came out of.
    fn sentence(&self) -> String {
        match self.from {
            MaterialFrom::Call => {
                format!("material: {} — named by the call, so the advisor's row answers what was asked", self.key)
            }
            MaterialFrom::Blank => format!("material: {} — resolved from the job's blank {:?}", self.key, self.named),
            // The one case that must never read like a resolution: nobody asked for a material,
            // so the advisor's safest row is used and the reply says by whom it was not chosen.
            MaterialFrom::Assumed => format!(
                "material: {} — assumed: neither the call nor the job's blank named a material, so the advisor's \
                 conservative default row was used, at low confidence. Name one with `material`, or set the blank's \
                 material on the job",
                self.key
            ),
        }
    }
}

fn plan(s: &mut Session, p: &Value) -> Result<Value> {
    let q: ExchangePlanParams = serde_json::from_value(p.clone())
        .map_err(|e| EngineError::BadParams { cmd: "cam.exchange.plan".to_string(), msg: e.to_string() })?;
    let (dxf, dir) = match q.dxf.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
        Some(path) => {
            let path = PathBuf::from(path);
            let dir = match q.out_dir.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
                Some(d) => PathBuf::from(d),
                None => path.parent().map(Path::to_path_buf).unwrap_or_else(exchange_root),
            };
            (path, dir)
        }
        None => {
            // One call from a selected body to a toolpath: the drawing is written first, so
            // what the toolchain reads is always a file this app produced.
            let body = pick_body(s, q.body.as_deref(), "cam.exchange.plan")?;
            let model = body_named(s, &body)?;
            let drawing = highest_face(&model, MESH_TOLERANCE)?;
            let (text, _, _, _) = drawing_dxf(&drawing)?;
            let dir = match q.out_dir.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
                Some(d) => PathBuf::from(d),
                None => job_folder(&body),
            };
            let path = dir.join(format!("{}.dxf", slug(&body)));
            write_at(&path, text.as_bytes())?;
            (path, dir)
        }
    };
    if !solidcraft_io::vfs::is_file(&dxf.to_string_lossy()) {
        return Err(bad("cam.exchange.plan", format!("there is no drawing at `{}`", dxf.display())));
    }
    // The material, decided once: the caller's word when they gave one, else the one the job's
    // blank is filed under — never a material of our own invention. What neither names is the
    // advisor's conservative row, and the reply says so (see `MaterialChoice`).
    let blank = s.doc.cam.as_ref().map(|job| job.stock.material.trim().to_string()).filter(|m| !m.is_empty());
    let material = MaterialChoice::of(q.material.as_deref(), blank.as_deref());
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (&dir, &q, &material);
        return Err(EngineError::Other(
            "the CAM toolchain can't be started from the browser: open the design in the desktop app".to_string(),
        ));
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        plan_native(&dxf, &dir, &q, &material)
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn plan_native(dxf: &Path, dir: &Path, q: &ExchangePlanParams, material: &MaterialChoice) -> Result<Value> {
    let started = Instant::now();
    solidcraft_io::vfs::create_dir_all(&dir.to_string_lossy())
        .map_err(|e| EngineError::Other(format!("the job folder could not be made: {e}")))?;
    let toolpath = dir.join("job.toolpath.json");
    let program = dir.join("job.nc");
    let cli = cam_cli().ok_or_else(|| {
        EngineError::Other(format!(
            "the CAM toolchain is not installed: `{CLI_NAME}` is not on PATH, and SOLIDCRAFT_CAM_CLI names no program"
        ))
    })?;
    let mut args: Vec<String> = vec![
        "run".to_string(),
        dxf.to_string_lossy().to_string(),
        "--out".to_string(),
        toolpath.to_string_lossy().to_string(),
        "--material".to_string(),
        material.key.clone(),
    ];
    if q.advise.unwrap_or(true) {
        args.push("--advise".to_string());
    }
    if let Some(s) = q.stock {
        args.push("--stock".to_string());
        args.push(format!("{}x{}x{}", s[0], s[1], s[2]));
    }
    for (flag, value) in [
        ("--thickness", q.thickness),
        ("--depth", q.depth),
        ("--tool-diameter", q.tool_diameter),
    ] {
        if let Some(v) = value {
            args.push(flag.to_string());
            args.push(format!("{v}"));
        }
    }
    if let Some(n) = q.flutes {
        args.push("--flutes".to_string());
        args.push(format!("{n}"));
    }
    if let Some(t) = q.tabs.as_deref().map(str::trim).filter(|t| !t.is_empty()) {
        args.push("--tabs".to_string());
        args.push(t.to_string());
    }
    let messages = run_cli(&cli, &args).map_err(EngineError::Other)?;
    let posted = if q.program.unwrap_or(true) {
        let args = vec![
            "gcode".to_string(),
            toolpath.to_string_lossy().to_string(),
            "--out".to_string(),
            program.to_string_lossy().to_string(),
        ];
        run_cli(&cli, &args).map_err(EngineError::Other)?;
        solidcraft_io::vfs::is_file(&program.to_string_lossy()).then(|| program.to_string_lossy().to_string())
    } else {
        None
    };
    let bytes = solidcraft_io::vfs::read(&toolpath.to_string_lossy(), MAX_READ)
        .map_err(|e| EngineError::Other(format!("the toolchain wrote no readable job at `{}`: {e}", toolpath.display())))?;
    let job: Value =
        serde_json::from_slice(&bytes).map_err(|e| EngineError::Other(format!("the toolchain's job is not JSON: {e}")))?;
    let summary = JobSummary::of(&job);
    if summary.contract.is_empty() {
        return Err(EngineError::Other(format!(
            "`{}` is not a toolpath: it declares no contract",
            toolpath.display()
        )));
    }
    // The most recent job, so `cam.exchange.watch` with no parameters plays this one.
    let pointer = serde_json::json!(
        {"job": toolpath.to_string_lossy(), "program": posted, "dxf": dxf.to_string_lossy(), "toolpath_schema": summary.contract}
    );
    let _ = solidcraft_io::vfs::write(&exchange_root().join(LAST).to_string_lossy(), pointer.to_string().as_bytes());
    // Our own line leads: the toolchain can say which row it resolved and how well it knows that
    // row, but only this side knows whether anybody asked for it.
    let mut said: Vec<String> = vec![material.sentence()];
    said.extend(messages.lines().map(str::trim).filter(|l| !l.is_empty()).map(str::to_string).take(11));
    Ok(serde_json::json!(ExchangePlanResult {
        dxf: dxf.to_string_lossy().to_string(),
        toolpath: toolpath.to_string_lossy().to_string(),
        program: posted,
        toolpath_schema: summary.contract,
        operations: summary.operations,
        segments: summary.segments,
        tools: summary.tools,
        stock: summary.stock,
        material: material.key.clone(),
        material_from: material.from.name().to_string(),
        warnings: summary.warnings,
        messages: said,
        cli: cli.to_string_lossy().to_string(),
        millis: started.elapsed().as_millis() as u64,
    }))
}

// ---------------------------------------------------------------------------------------
// cam.exchange.watch
// ---------------------------------------------------------------------------------------

/// The simulator page: the one `SOLIDCRAFT_CAM_VIEWER` names, else a sibling checkout's.
fn viewer_page() -> Option<PathBuf> {
    if let Some(named) = std::env::var_os("SOLIDCRAFT_CAM_VIEWER") {
        let path = PathBuf::from(named);
        if path.is_file() {
            return Some(path);
        }
    }
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE"))?;
    let path = PathBuf::from(&home).join(SIBLING_VIEWER);
    path.is_file().then_some(path)
}

fn watch(_s: &mut Session, p: &Value) -> Result<Value> {
    let q: ExchangeWatchParams = serde_json::from_value(p.clone())
        .map_err(|e| EngineError::BadParams { cmd: "cam.exchange.watch".to_string(), msg: e.to_string() })?;
    let job = match q.job.as_deref().map(str::trim).filter(|j| !j.is_empty()) {
        Some(j) => PathBuf::from(j),
        None => {
            let pointer = exchange_root().join(LAST);
            let bytes = solidcraft_io::vfs::read(&pointer.to_string_lossy(), 1 << 20)
                .map_err(|_| EngineError::Other(
                    "there is no job to play yet: run `cam.exchange.plan` first, or name one with `job`".to_string(),
                ))?;
            let value: Value = serde_json::from_slice(&bytes).unwrap_or(Value::Null);
            match value.get("job").and_then(Value::as_str) {
                Some(j) => PathBuf::from(j),
                None => {
                    return Err(EngineError::Other(
                        "there is no job to play yet: run `cam.exchange.plan` first, or name one with `job`".to_string(),
                    ));
                }
            }
        }
    };
    let job_bytes = solidcraft_io::vfs::read(&job.to_string_lossy(), MAX_READ)
        .map_err(|e| EngineError::Other(format!("there is no readable job at `{}`: {e}", job.display())))?;
    let value: Value = serde_json::from_slice(&job_bytes)
        .map_err(|e| EngineError::Other(format!("`{}` is not a toolpath: {e}", job.display())))?;
    let summary = JobSummary::of(&value);
    if summary.contract.is_empty() {
        return Err(EngineError::Other(format!("`{}` declares no toolpath contract, so nothing can play it", job.display())));
    }
    let viewer = viewer_page().ok_or_else(|| {
        EngineError::Other(format!(
            "the CAM simulator is not installed: set SOLIDCRAFT_CAM_VIEWER to its cam-sim.html (a sibling checkout keeps one at ~/{SIBLING_VIEWER})"
        ))
    })?;
    let page = solidcraft_io::vfs::read(&viewer.to_string_lossy(), MAX_READ)
        .map_err(|e| EngineError::Other(format!("the simulator page could not be read: {e}")))?;
    let html = String::from_utf8_lossy(&page).to_string();
    let (Some(start), Some(end)) = (html.find(EMBED_START), html.find(EMBED_END)) else {
        return Err(EngineError::Other(format!(
            "`{}` is not a simulator page: it has no `{EMBED_START}` marker to put the job in",
            viewer.display()
        )));
    };
    if end < start {
        return Err(EngineError::Other(format!("`{}` has its markers the wrong way round", viewer.display())));
    }
    let job_text = String::from_utf8_lossy(&job_bytes);
    let mut out = String::with_capacity(html.len() + job_text.len());
    out.push_str(&html[..start + EMBED_START.len()]);
    // The job goes **inside** the JSON script element, so it must not close it.
    out.push_str(&job_text.replace("</", "<\\/"));
    out.push_str(&html[end..]);
    let path = match q.path.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
        Some(p) => PathBuf::from(p),
        None => job.parent().map(|d| d.join("cam-sim.html")).unwrap_or_else(|| exchange_root().join("cam-sim.html")),
    };
    write_at(&path, out.as_bytes())?;
    let bytes = out.len() as u64;
    // A file the browser opens as it is: percent-encoding only the characters a URL cannot
    // carry, which in practice is a space in a folder name.
    let url = format!("file://{}", path.to_string_lossy().replace(' ', "%20"));
    Ok(serde_json::json!(ExchangeWatchResult {
        path: path.to_string_lossy().to_string(),
        url,
        job: job.to_string_lossy().to_string(),
        operations: summary.operations,
        segments: summary.segments,
        bytes,
    }))
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use crate::Session;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    fn error(s: &mut Session, id: &str, p: Value) -> String {
        match s.execute(id, &p) {
            Ok(v) => panic!("{id} {p} should have failed, got {v}"),
            Err(e) => e.to_string(),
        }
    }

    /// A 100 x 60 x 10 box, selected whole.
    fn boxed() -> Session {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
        let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
        s.selection = vec![crate::Sel::Body { name: body }];
        s
    }

    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("solidcraft-cam-exchange-{}-{name}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        dir
    }

    #[test]
    fn export_writes_a_drawing_a_standard_reader_agrees_with() {
        let mut s = boxed();
        let dir = scratch("export");
        let path = dir.join("box.dxf");
        let out = run(
            &mut s,
            "cam.exchange.export",
            json!({"body": "Body1", "path": path.to_string_lossy()}),
        );
        assert_eq!(out["loops"], 1, "{out}");
        assert_eq!(out["holes"], 0, "{out}");
        // The tag numbers a box's faces top first; the campaign's kernel called the same face 5.
        assert_eq!(out["face"], 0, "the top of a box is the first face the tag numbers, {out}");
        // One bulged polyline per loop is what the tag's DXF writer emits (the campaign's era
        // split a loop into a LINE/ARC per piece, which is why this once demanded four).
        assert_eq!(out["entities"], out["loops"], "one entity per boundary loop: {out}");
        assert!(out["entities"].as_u64().unwrap_or(0) >= 1);
        let bounds: Vec<f64> = out["bounds"].as_array().expect("bounds").iter().filter_map(Value::as_f64).collect();
        assert_eq!(bounds.len(), 4);
        for (got, want) in [(0.0, bounds[0]), (0.0, bounds[1]), (100.0, bounds[2]), (60.0, bounds[3])] {
            assert!((got - want).abs() < 1e-6, "bounds {bounds:?}");
        }
        let text = std::fs::read_to_string(&path).expect("the drawing was written");
        assert!(text.contains("AC1015"), "an AutoCAD 2000 drawing");
        // The reader on the other side of the boundary, run here on our own output: the
        // drawing means the same thing to both sides or it is not a boundary.
        let read = solidcraft_io::read_dxf(&text).expect("a standard reader accepts it");
        assert_eq!(read.len(), 4, "the four sides of the rectangle read back exactly");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn export_says_what_is_missing_rather_than_writing_an_empty_drawing() {
        let mut s = Session::default();
        run(&mut s, "solid.sphere", json!({"radius": 20.0}));
        let name = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
        s.selection = vec![crate::Sel::Body { name: name.clone() }];
        let said = error(&mut s, "cam.exchange.export", json!({}));
        assert!(said.contains("facing up"), "{said}");
    }

    #[test]
    fn plan_names_the_drawing_it_cannot_find() {
        let mut s = boxed();
        let said = error(&mut s, "cam.exchange.plan", json!({"dxf": "/nowhere/at/all.dxf"}));
        assert!(said.contains("there is no drawing"), "{said}");
    }

    #[test]
    fn watch_refuses_a_file_that_is_not_a_toolpath() {
        let mut s = boxed();
        let dir = scratch("watch");
        let path = dir.join("not-a-job.json");
        std::fs::write(&path, b"{\"hello\": 1}").expect("write");
        let said = error(&mut s, "cam.exchange.watch", json!({"job": path.to_string_lossy()}));
        assert!(said.contains("contract"), "{said}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The whole slice, when a toolchain is installed: a body in, a drawing out, a toolpath
    /// back, and a page that plays it. Skips where no toolchain is installed, because the
    /// exchange is optional to the app.
    #[test]
    fn a_body_becomes_a_toolpath_and_a_page_that_plays_it() {
        if super::cam_cli().is_none() {
            panic!("PROBE: no toolchain was found");
        }
        let mut s = boxed();
        let dir = scratch("end-to-end");
        let out = run(
            &mut s,
            "cam.exchange.plan",
            json!({"body": "Body1", "out_dir": dir.to_string_lossy()}),
        );
        assert!(out["operations"].as_u64().unwrap_or(0) > 0, "{out}");
        assert!(out["segments"].as_u64().unwrap_or(0) > 0, "{out}");
        assert!(!out["toolpath_schema"].as_str().unwrap_or_default().is_empty(), "{out}");
        let toolpath = out["toolpath"].as_str().expect("a toolpath path");
        assert!(std::path::Path::new(toolpath).is_file());
        let watched = run(
            &mut s,
            "cam.exchange.watch",
            json!({"job": toolpath, "path": dir.join("cam-sim.html").to_string_lossy()}),
        );
        let page = std::fs::read_to_string(watched["path"].as_str().expect("a page path")).expect("the page was written");
        assert!(page.contains("\"operations\""), "the job is inside the page");
        assert!(watched["url"].as_str().unwrap_or_default().starts_with("file://"), "{watched}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // -----------------------------------------------------------------------------------
    // Where the material came from.
    //
    // The toolchain resolves a key into a row and reports how well it knows that row, but it
    // cannot know whether anybody asked for the material: it is handed a key and nothing else.
    // That question is this command's, so this command answers it — and a material it picked
    // itself is never reported as a resolution.
    // -----------------------------------------------------------------------------------

    /// Every message the reply carried, as one blob, the way a reader sees them.
    fn messages(out: &Value) -> String {
        out["messages"]
            .as_array()
            .map(|a| a.iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n"))
            .unwrap_or_default()
    }

    #[test]
    fn a_blank_filed_as_rigid_pvc_is_asked_for_by_the_blank_s_own_word() {
        let choice = super::MaterialChoice::of(None, Some("pvc"));
        assert_eq!(choice.key, "pvc", "the blank's own word is what the advisor is asked for");
        assert_eq!(choice.from.name(), "blank");
        let said = choice.sentence();
        assert!(said.contains("resolved from the job's blank \"pvc\""), "{said}");
        assert!(!said.contains("pvc_foam"), "a blank of solid PVC must never become foam board: {said}");
    }

    #[test]
    fn a_material_the_call_names_is_not_a_guess_and_beats_the_blank() {
        for blank in [None, Some("pvc")] {
            let choice = super::MaterialChoice::of(Some("hardwood"), blank);
            assert_eq!(choice.key, "hardwood", "blank {blank:?}");
            assert_eq!(choice.from.name(), "call", "blank {blank:?}");
            assert!(choice.sentence().contains("named by the call"), "blank {blank:?}");
        }
        // Blanks are not a word: they fall through to the blank (or to the assumption).
        let spaced = super::MaterialChoice::of(Some("   "), Some(" pvc "));
        assert_eq!((spaced.key.as_str(), spaced.from), ("pvc", super::MaterialFrom::Blank));
    }

    #[test]
    fn nothing_named_anywhere_is_an_assumption_and_reads_at_low_confidence() {
        let choice = super::MaterialChoice::of(None, None);
        assert_eq!(choice.key, super::ASSUMED_MATERIAL, "the conservative row, not a material of ours");
        assert_eq!(choice.from.name(), "assumed");
        let said = choice.sentence().to_lowercase();
        assert!(said.contains("assumed"), "{said}");
        assert!(said.contains("low confidence"), "an unasked assumption may not read as certain: {said}");
        assert!(!said.contains("confidence high"), "{said}");
        assert_eq!(super::MaterialChoice::of(None, Some("   ")).from.name(), "assumed", "a blank word is no word");
    }

    /// The cap job's story, end to end: the blank is solid PVC pipe stock, the call names no
    /// material, and the job must be planned for that blank rather than for the foam board this
    /// command used to assume — with the reply naming the blank as the source.
    #[test]
    fn a_cap_job_with_no_material_argument_is_planned_for_its_rigid_pvc_blank() {
        if super::cam_cli().is_none() {
            eprintln!("SKIP a_cap_job_with_no_material_argument_is_planned_for_its_rigid_pvc_blank: no CAM toolchain");
            return;
        }
        let mut s = boxed();
        // The tag numbers a box's faces top first; the campaign's kernel numbered the same face 5.
        // A job is set up on the face that faces up, which is index 0 here.
        run(&mut s, "cam.job.create", json!({"face": {"body": "Body1", "index": 0}, "material": "pvc"}));
        let dir = scratch("blank-pvc");
        let out = run(&mut s, "cam.exchange.plan", json!({"body": "Body1", "out_dir": dir.to_string_lossy()}));
        assert_eq!(out["material"], "pvc", "the blank's word, not a material of ours: {out}");
        assert_eq!(out["material_from"], "blank", "{out}");
        let said = messages(&out);
        assert!(said.contains("resolved from the job's blank \"pvc\""), "where the material came from: {said}");
        assert!(!said.to_ascii_lowercase().contains("pvc_foam"), "foam-board numbers must not be in play at all: {said}");
        assert!(!said.contains("confidence high"), "a blank's material is not a certainty this call may claim: {said}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The caller's own word still wins, and the reply says the material was theirs.
    #[test]
    fn a_material_the_call_names_is_carried_through_as_the_call_s() {
        if super::cam_cli().is_none() {
            eprintln!("SKIP a_material_the_call_names_is_carried_through_as_the_call_s: no CAM toolchain");
            return;
        }
        let mut s = boxed();
        // The tag numbers a box's faces top first; the campaign's kernel numbered the same face 5.
        // A job is set up on the face that faces up, which is index 0 here.
        run(&mut s, "cam.job.create", json!({"face": {"body": "Body1", "index": 0}, "material": "pvc"}));
        let dir = scratch("named-material");
        let out = run(
            &mut s,
            "cam.exchange.plan",
            json!({"body": "Body1", "material": "hardwood", "out_dir": dir.to_string_lossy()}),
        );
        assert_eq!(out["material"], "hardwood", "{out}");
        assert_eq!(out["material_from"], "call", "{out}");
        assert!(messages(&out).contains("named by the call"), "{out}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Nothing named anywhere: the conservative default, and the reply says it was assumed.
    #[test]
    fn with_no_job_and_no_argument_the_conservative_default_is_labelled_assumed() {
        if super::cam_cli().is_none() {
            eprintln!("SKIP with_no_job_and_no_argument_the_conservative_default_is_labelled_assumed: no CAM toolchain");
            return;
        }
        let mut s = boxed();
        let dir = scratch("no-material");
        let out = run(&mut s, "cam.exchange.plan", json!({"body": "Body1", "out_dir": dir.to_string_lossy()}));
        assert_eq!(out["material"], super::ASSUMED_MATERIAL, "{out}");
        assert_eq!(out["material_from"], "assumed", "{out}");
        let said = messages(&out);
        assert!(said.contains("assumed"), "{said}");
        assert!(said.contains("conservative default"), "{said}");
        assert!(!said.contains("confidence high"), "no unasked claim of certainty: {said}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}