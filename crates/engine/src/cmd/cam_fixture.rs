//! Non-mutating clamp and tab planning.
use crate::cmd::CommandSpec;
use crate::schema::output_schema_for;
use crate::{Result, Session};
use serde_json::{Value, json};

pub const COMMANDS: &[CommandSpec] = &[CommandSpec::new(
    "cam.fixture.suggest",
    "Suggest Fixtures and Tabs",
    crate::checked!("cam.fixture.suggest", suggest),
)
.contract(&crate::schema::TypedContract::<
    crate::schema::cam::FixtureSuggestParams,
>::new())
.output(output_schema_for::<crate::schema::cam::FixtureSuggestReply>)
.noundo()];
use super::{
    cam::{self, CamJob, StockModel},
    cam_hold,
    cam_keepout::Section,
};
use crate::{params::bad, schema::cam::FixtureSuggestParams};
use cam_core::{geom::P2, model::Segment, ops::contour::Side};

const CMD: &str = "cam.fixture.suggest";
type Box3 = [f64; 6];

// Slab intersection, including tangencies. Parameter bounds also give the
// exact interval on a boundary segment shadowed by an obstacle.
fn clip<const N: usize>(a: [f64; N], b: [f64; N], lo: [f64; N], hi: [f64; N]) -> Option<[f64; 2]> {
    let (mut l, mut h) = (0.0_f64, 1.0_f64);
    for i in 0..N {
        let d = b[i] - a[i];
        if d == 0. {
            if a[i] < lo[i] || a[i] > hi[i] {
                return None;
            }
            continue;
        }
        let u = (lo[i] - a[i]) / d;
        let v = (hi[i] - a[i]) / d;
        l = l.max(u.min(v));
        h = h.min(u.max(v));
        if l > h {
            return None;
        }
    }
    Some([l, h])
}

fn hits(a: [f64; 3], b: [f64; 3], zone: Box3, section: &Section, pad: f64) -> bool {
    use super::cam_keepout::SectionShape;
    let (rx, ry, cx, cy) = match section.shape {
        SectionShape::Disc { radius } => (radius + pad, radius + pad, 0., 0.),
        SectionShape::Rect { half, centre } => (half[0] + pad, half[1] + pad, centre[0], centre[1]),
    };
    clip(
        a,
        b,
        [
            zone[0] - rx - cx,
            zone[1] - ry - cy,
            zone[2] - section.z1 - pad,
        ],
        [
            zone[3] + rx - cx,
            zone[4] + ry - cy,
            zone[5] - section.z0 + pad,
        ],
    )
    .is_some()
}

// Cover the entire arc (including nonplanar Z) with inflated chords.
// The cap affects tightness only, never coverage.
fn chords(
    from: [f64; 3],
    seg: &Segment,
    mut test: impl FnMut([f64; 3], [f64; 3], f64) -> bool,
) -> bool {
    let to = seg.to();
    let Segment::Arc { arc, .. } = seg else {
        return test(from, to, 0.);
    };
    let [x, y] = arc.center;
    let r = (from[0] - x).hypot(from[1] - y);
    let start = (from[1] - y).atan2(from[0] - x);
    let sign = if arc.clockwise { -1. } else { 1. };
    let mut angle =
        (((to[1] - y).atan2(to[0] - x) - start) * sign).rem_euclid(std::f64::consts::TAU);
    if angle == 0. || (to[0] - from[0]).hypot(to[1] - from[1]) < 1e-8 {
        angle = std::f64::consts::TAU
    }
    let n = (r * angle / 0.5).ceil().clamp(4., 4096.) as u32;
    let pad =
        r * (1. - (angle / (2. * f64::from(n))).cos()) + (r - (to[0] - x).hypot(to[1] - y)).abs();
    let mut a = from;
    for k in 1..=n {
        let t = f64::from(k) / f64::from(n);
        let u = start + t * sign * angle;
        let b = if k == n {
            to
        } else {
            [
                x + r * u.cos(),
                y + r * u.sin(),
                from[2] + (to[2] - from[2]) * t,
            ]
        };
        if test(a, b, pad) {
            return true;
        }
        a = b;
    }
    false
}

// Replay the post's actual zeroing blocks in stock coordinates. A trigger can
// occur anywhere on the search segment. Propagate its whole coordinate range
// through relative retracts, then collapse each axis on absolute positioning.
// Unknown machine-coordinate legs and unmodelled mounts never earn clearance.
fn probe_sweep(job: &CamJob, zone: Box3) -> Option<bool> {
    let Some(z) = super::cam_probe::block(job) else {
        return (job.machine.probe.style == "off").then_some(false);
    };
    let frame = cam_post::emit::Frame {
        dx: 0.,
        dy: 0.,
        dz: 0.,
    };
    let lines = cam_post::zeroing::render(&z, &frame).ok()?;
    let mut bounds = [None::<[f64; 2]>; 3];
    let mut relative = false;
    let padded = grow(zone, z.tip / 2. + 0.005);
    for line in lines {
        if line.starts_with("G10 ") {
            break;
        }
        if !line.starts_with('G') || line.starts_with("G4 ") {
            continue;
        }
        if line.starts_with("G53 ") {
            bounds = [None; 3];
            continue;
        }
        let from = bounds;
        let search = line.starts_with("G38.2 ");
        let mut motion = false;
        for word in line.split_ascii_whitespace() {
            match word {
                "G90" => relative = false,
                "G91" => relative = true,
                _ => {
                    let Some(axis) = "XYZ".find(word.chars().next()?) else {
                        continue;
                    };
                    let x = word.get(1..)?.parse::<f64>().ok()?;
                    bounds[axis] = if search || relative {
                        let [lo, hi] = bounds[axis]?;
                        Some(if search {
                            [lo + x.min(0.), hi + x.max(0.)]
                        } else {
                            [lo + x, hi + x]
                        })
                    } else {
                        Some([x, x])
                    };
                    motion = true;
                }
            }
        }
        if motion
            && (0..3).all(|i| {
                // Initial XY is unknown. Check the first known endpoint and
                // withhold verification for the unbounded approach.
                bounds[i].is_some_and(|[lo, hi]| {
                    let [a, b] = from[i].unwrap_or([lo, hi]);
                    lo.min(a) <= padded[i + 3] && hi.max(b) >= padded[i]
                })
            })
        {
            return Some(true);
        }
    }
    None
}

fn sweep(job: &CamJob, setup: u8, zone: Box3) -> (&'static str, String) {
    let probe = probe_sweep(job, zone);
    if probe == Some(true) {
        return ("blocked", "probe approach, touch or retract".into());
    }
    let mut unknown_stickout = false;
    let mut prior: Option<[f64; 3]> = None;
    let mut known = job.declined_ids.is_empty()
        && job.rebuild_declines.is_empty()
        && job.machine.spindle.holder.is_some();
    for op in job.operations_of(setup) {
        let Some(tool) = job.tools.iter().find(|t| t.tool.id == op.tool) else {
            return ("unverified", "missing tool".into());
        };
        unknown_stickout |= !tool
            .calibration
            .stickout_mm
            .is_some_and(|x| x.is_finite() && x > 0.);
        known &= tool.flute_length.is_some();
        let env = cam::plan::envelope_of(tool, &job.machine);
        known &= !env.is_empty();
        let Some(first) = op.segments.first().map(Segment::to) else {
            known = false;
            continue;
        };
        let mut cur = [first[0], first[1], op.settings.safe_z];
        let collide = |a, b, pad| env.iter().any(|s| hits(a, b, zone, s, pad + 0.005));
        if let Some(prev) = prior {
            let lift = [prev[0], prev[1], cur[2].max(prev[2])];
            let across = [cur[0], cur[1], lift[2]];
            if collide(prev, lift, 0.)
                || collide(lift, across, 0.)
                || collide(across, cur, 0.)
                || collide(prev, cur, 0.)
            {
                return ("blocked", format!("link to {}", op.id));
            }
        } else if zone[5] >= cur[2] {
            known = false
        }
        for seg in &op.segments {
            if chords(cur, seg, collide) {
                return ("blocked", format!("tool assembly on {}", op.id));
            }
            cur = seg.to();
        }
        let end = [cur[0], cur[1], op.settings.retract_z];
        if collide(cur, end, 0.) {
            return ("blocked", format!("retract from {}", op.id));
        }
        prior = Some(end);
    }
    if unknown_stickout {
        (
            "unverified",
            "mounted stickout_mm is unknown, overall length cannot certify holder clearance".into(),
        )
    } else if probe.is_none() {
        (
            "unverified",
            "probe mount, initial approach or machine park is unbounded".into(),
        )
    } else if prior.is_none() {
        ("provisional", "no posted motion yet".into())
    } else if !known {
        (
            "unverified",
            "incomplete assembly, approach or operation data".into(),
        )
    } else {
        ("verified_clear", "planned motion and assembly clear".into())
    }
}

fn grow(mut b: Box3, d: f64) -> Box3 {
    for i in 0..3 {
        b[i] -= d;
        b[i + 3] += d
    }
    b
}
fn overlap(a: Box3, b: Box3) -> bool {
    (0..3).all(|i| a[i] <= b[i + 3] && b[i] <= a[i + 3])
}
fn part_box(job: &CamJob, side: u8) -> Box3 {
    let [x, y, _] = cam::part_offset_of(job, side);
    let [w, h, _] = job.part_size;
    [
        x - w / 2.,
        y - h / 2.,
        -job.stock.size[2],
        x + w / 2.,
        y + h / 2.,
        0.,
    ]
}
// A prismatic solid projects to the union of its upward-facing lands.
// For slopes, unknown trim or open chains retain the entire body box.
fn silhouette(s: &Session, job: &CamJob, side: u8) -> Option<cam_core::region::Region> {
    if job.is_rotary() {
        return None;
    }
    let body = cam::plan::body_for_setup(s, job, side, CMD).ok()?;
    let faces = body.body.faces((body.body.size() * 2e-3).max(1e-9)).ok()?;
    if faces.len() > 256 || faces.len() != body.body.face_count() {
        return None;
    }
    let mut region = cam_core::region::Region::empty();
    for face in faces {
        match face.plane_normal {
            Some(n) if n.z > 1. - 1e-9 => {
                let land = cam::operation_face(&body, face.index, &job.frame).ok()?;
                if land.open_chains != 0 {
                    return None;
                }
                region = if region.is_empty() {
                    land.outer
                } else {
                    region.union(&land.outer).ok()?
                };
            }
            Some(n) if n.z.abs() < 1e-9 || n.z < -1. + 1e-9 => (),
            None if matches!(solidcraft_kernel::face_surface(&body.body,face.index),Some(solidcraft_kernel::FaceSurface::Cylinder{axis,..}) if axis.vec().z.abs()>1.-1e-9) => {
                ()
            }
            _ => return None,
        }
    }
    (!region.is_empty()).then_some(region)
}

// An indexed move sweeps the complete eccentric section, even if only
// endpoints were programmed. Exclude the full jaw and tailstock ends.
fn rotary_exclusion(job: &CamJob, b: Box3) -> Option<&'static str> {
    let rotary = job.setup.rotary.as_ref()?;
    let Some(blank) = job.blank_section() else {
        return Some("unknown rotary section");
    };
    let Some(chuck) = job.machine.rotary.as_ref().and_then(|r| r.chuck.as_ref()) else {
        return Some("unknown chuck");
    };
    let end = job.stock.size[0] / 2.;
    if b[0] <= -end + chuck.jaws.proud {
        return Some("chuck and jaw sweep");
    }
    if rotary.tailstock && b[3] >= end {
        return Some("tailstock");
    }
    let distance = |a: f64, lo: f64, hi: f64| (lo - a).max(a - hi).max(0.);
    let y = distance(job.rotary_axis_y(), b[1], b[4]);
    let z = distance(job.rotary_axis_z(), b[2], b[5]);
    (y.hypot(z) <= blank.swept_radius()).then_some("rotating stock sweep")
}

// A perimeter flood can certify two different pieces of scrap. Instead
// flood once per setup from a single surviving interior point on the CAD
// face. Only join side neighbours sharing a real thickness of material.
// Shrink bands for subcell cuts, even when a thin kerf misses all centres.
fn part_island(
    stock: &StockModel,
    face: &cam_core::region::Region,
    mirror: (bool, bool),
    face_depth: f64,
) -> Option<Vec<bool>> {
    let f = stock.field();
    if stock.has_split_columns() || !f.oblique_cuts.is_empty() || !f.oblique_regions.is_empty() {
        return None;
    }
    let [dx, dy] = f.cell_size();
    let mut bands = vec![[0., 0.]; f.depth.len()];
    for (k, band) in bands.iter_mut().enumerate() {
        stock.for_each_cell_interval(k, |lo, hi| *band = [lo, hi]);
    }
    // A box around a partial swept cut can discard possible paths, but
    // cannot invent a bridge. Include both faces of carried stock.
    let mut remove = |a: [f64; 2], b: [f64; 2], pad: f64, lo: f64, hi: f64| {
        let range = |axis: usize, size: f64, step: f64, count: usize| {
            let l = ((a[axis].min(b[axis]) - pad + size / 2.) / step).floor() as usize;
            let h = ((a[axis].max(b[axis]) + pad + size / 2.) / step).ceil() as usize;
            l.min(count)..h.min(count)
        };
        for j in range(1, f.height, dy, f.ny) {
            for i in range(0, f.width, dx, f.nx) {
                let band = &mut bands[j * f.nx + i];
                if hi <= band[0] || lo >= band[1] {
                    continue;
                }
                if lo <= band[0] {
                    band[0] = hi;
                } else if hi >= band[1] {
                    band[1] = lo;
                } else {
                    *band = [0., 0.];
                }
            }
        }
    };
    for &(p, r, lo, hi) in &f.subcell_holes {
        remove(p, p, r, lo, hi);
    }
    for cut in &f.subcell_capsules {
        remove(
            cut.a,
            cut.b,
            cut.radius + cut.chord_err,
            cut.d_lo_a.min(cut.d_lo_b),
            cut.d_hi_a.max(cut.d_hi_b),
        );
    }
    for (region, lo, hi) in &f.subcell_regions {
        let b = region.bounds()?;
        remove(b.min.to_array(), b.max.to_array(), 0., *lo, *hi);
    }
    let join = cam_hold::JOIN_MM;
    let seed = bands.iter().enumerate().position(|(k, &[lo, hi])| {
        if hi - lo < join || face_depth < lo - 1e-6 || face_depth > hi + 1e-6 {
            return false;
        }
        let [x, y] = f.cell_centre(k % f.nx, k / f.nx);
        let x = if mirror.0 { -x } else { x };
        let y = if mirror.1 { -y } else { y };
        face.contains(P2::new(x, y))
            && super::cam_stock::region_strictly_covers_box_exact(
                face,
                x - dx / 2.,
                y - dy / 2.,
                x + dx / 2.,
                y + dy / 2.,
            )
    })?;
    let mut seen = vec![false; bands.len()];
    let mut stack = vec![seed];
    seen[seed] = true;
    while let Some(k) = stack.pop() {
        let [lo, hi] = bands[k];
        let mut visit = |n: usize| {
            if !seen[n] && hi.min(bands[n][1]) - lo.max(bands[n][0]) >= join {
                seen[n] = true;
                stack.push(n);
            }
        };
        if k % f.nx > 0 {
            visit(k - 1);
        }
        if k % f.nx + 1 < f.nx {
            visit(k + 1);
        }
        if k >= f.nx {
            visit(k - f.nx);
        }
        if k + f.nx < bands.len() {
            visit(k + f.nx);
        }
    }
    // The entire pad needs uncut material, not just a path to one corner.
    for (ok, [lo, hi]) in seen.iter_mut().zip(bands) {
        *ok &= lo <= 1e-6 && hi >= f.stock - 1e-6;
    }
    Some(seen)
}

fn intact(stock: &StockModel, b: Box3, island: Option<&[bool]>) -> bool {
    let f = stock.field();
    let [dx, dy] = f.cell_size();
    for j in 0..f.ny {
        let y = f.cell_centre(0, j)[1];
        if y + dy / 2. < b[1] || y - dy / 2. > b[4] {
            continue;
        }
        for i in 0..f.nx {
            let x = f.cell_centre(i, j)[0];
            if x + dx / 2. >= b[0]
                && x - dx / 2. <= b[3]
                && (stock.remaining_at_cell(j * f.nx + i) < f.stock - 1e-6
                    || island.is_some_and(|mask| !mask[j * f.nx + i]))
            {
                return false;
            }
        }
    }
    true
}

fn replay(
    s: &Session,
    job: &CamJob,
    side: u8,
    stock: &mut StockModel,
    mut check: impl FnMut(&StockModel, &str) -> bool,
) -> Result<bool> {
    for spec in job.setup.operations.iter().filter(|o| o.setup == side) {
        let Some(place) = job.placement.get(&spec.id) else {
            return Ok(false);
        };
        let Some(op) = job.operations.iter().find(|o| o.id == spec.id) else {
            return Ok(false);
        };
        let face = if spec.face.is_some() && side == 0 {
            cam::operation_area(s, job, spec.face, CMD)?
        } else {
            None
        };
        cam::take_material(stock, job, spec, place, face.as_ref(), &op.segments);
        if !check(stock, &spec.id) {
            return Ok(false);
        }
    }
    Ok(true)
}

fn rank(word: &str) -> u8 {
    match word {
        "verified_clear" => 0,
        "provisional" => 1,
        "unverified" => 2,
        _ => 3,
    }
}

fn suggest(s: &mut Session, v: &Value) -> Result<Value> {
    let q: FixtureSuggestParams =
        serde_json::from_value(v.clone()).map_err(|e| bad(CMD, e.to_string()))?;
    let setup = s
        .doc
        .cam
        .as_ref()
        .ok_or_else(|| bad(CMD, "create a CAM job first"))?;
    let job = cam::job::plan_setup(s, setup, None, CMD)?;
    let active = q.setup.unwrap_or_else(|| {
        s.cam_sim
            .as_ref()
            .and_then(|sim| u8::try_from(sim.setup).ok())
            .unwrap_or(0)
    });
    let sides = match q.scope.as_deref().unwrap_or("current") {
        "current" if usize::from(active) < job.setup_count() => vec![active],
        "all" => (0..job.setup_count())
            .filter_map(|i| u8::try_from(i).ok())
            .collect(),
        _ => return Err(bad(CMD, "invalid scope or setup")),
    };
    let first_side = *sides.first().ok_or_else(|| bad(CMD, "missing setup"))?;
    let [w, h, z] = q.size.unwrap_or([6., 6., 4.]);
    let margin = q.margin.unwrap_or(1.);
    if ![w, h, z].into_iter().all(|v| (0.01..=500.).contains(&v)) || !(0.0..=100.).contains(&margin)
    {
        return Err(bad(CMD, "invalid clamp dimensions"));
    }
    let [sx, sy, sz] = job.stock.size;
    let views = super::cam_flip::setup_views(&job);
    let mut candidates = Vec::new();
    let source = q.source.as_deref().unwrap_or("free");
    let mut zones = Vec::new();
    let mut add = |x: f64, y: f64, name: String| {
        zones.push((
            [x - w / 2., y - h / 2., 0., x + w / 2., y + h / 2., z],
            name,
            None,
            margin,
        ));
    };
    match source {
        "free" => {
            for i in 1..=9 {
                let t = f64::from(i) / 10. - 0.5;
                for sign in [-1., 1.] {
                    add(t * (sx - w), sign * (sy - h) / 2., format!("Y {sign} {i}"));
                    add(sign * (sx - w) / 2., t * (sy - h), format!("X {sign} {i}"));
                }
            }
        }
        "plate_holes" => {
            for hole in &job.machine.bed.holes {
                let centre = views
                    .get(usize::from(first_side))
                    .map_or(job.blank.centre, |a| a.blank_xy);
                add(hole.x - centre[0], hole.y - centre[1], hole.id.clone());
            }
        }
        "t_slots" => {
            for (i, &[x, y]) in q
                .t_slots
                .as_ref()
                .filter(|t| !t.is_empty() && t.len() <= 128)
                .ok_or_else(|| bad(CMD, "explicit t_slots positions required"))?
                .iter()
                .enumerate()
            {
                if x.abs() > 10000. || y.abs() > 10000. {
                    return Err(bad(CMD, "invalid mounting point"));
                }
                add(x, y, format!("slot {i}"));
            }
        }
        "existing" => {
            for (i, k) in job.keepouts.iter().chain(&job.fixtures).enumerate() {
                zones.push((k.bounds(), k.name.clone(), Some(i), k.margin))
            }
        }
        _ => return Err(bad(CMD, "unknown clamp source")),
    }
    let mut stocks = Vec::new();
    for &side in &sides {
        let mut stock = cam::start_stock(s, &job, side, CMD)?;
        let full = replay(s, &job, side, &mut stock, |_, _| true)?;
        let b = part_box(&job, side);
        let read = cam_hold::read_for_job(
            &job,
            &stock,
            &|x, y| x > b[0] && x < b[3] && y > b[1] && y < b[4],
            stock.cell_mm(),
            cam_hold::Limits::default(),
        );
        let attachment = cam::job::job_stock_attachment(s, &job, side, &stock);
        let shape = silhouette(s, &job, side);
        let island = if job.is_rotary() {
            None
        } else {
            let mirror = if side == 0 {
                (false, false)
            } else {
                super::cam_flip::stock_axes(
                    &job.frame,
                    sz,
                    job.setup.placement(usize::from(side)).mirrors_y(),
                )
            };
            let depth = if side == 0 {
                -job.face_z
            } else {
                sz + job.face_z
            };
            part_island(&stock, &job.region, mirror, depth)
        };
        stocks.push((
            stock,
            island,
            shape,
            full && !matches!(attachment, cam::job::Attachment::Indeterminate(_)),
            read.connected && !matches!(attachment, cam::job::Attachment::Detached),
        ));
    }
    for (b, name, existing, pad) in zones {
        let zone = grow(b, pad);
        let mut status = "verified_clear";
        let mut reasons = Vec::new();
        let mut score = f64::INFINITY;
        for (&side, (stock, island, shape, full, connected)) in sides.iter().zip(&stocks) {
            let part = part_box(&job, side);
            let view = views.get(usize::from(side));
            let centre = view.map_or(job.blank.centre, |a| a.blank_xy);
            let dx = (part[0] - b[3]).max(b[0] - part[3]).max(0.);
            let dy = (part[1] - b[4]).max(b[1] - part[4]).max(0.);
            score = score.min(dx.hypot(dy));
            let why = if b[0] < -sx / 2. || b[3] > sx / 2. || b[1] < -sy / 2. || b[4] > sy / 2. {
                "off stock"
            } else if let Some(reason) = rotary_exclusion(&job, zone) {
                reason
            } else if overlap(zone, part)
                && shape.as_ref().is_none_or(|region| {
                    !super::cam_stock::region_strictly_disjoint_from_box_exact(
                        region,
                        zone[0] - 0.05,
                        zone[1] - 0.05,
                        zone[3] + 0.05,
                        zone[4] + 0.05,
                    )
                })
            {
                "part envelope"
            } else if view.is_some_and(|v| {
                v.pin_points.iter().any(|p| {
                    let x = p[0] - centre[0];
                    let y = p[1] - centre[1];
                    overlap(zone, [x - 4., y - 4., -sz, x + 4., y + 4., z])
                })
            }) {
                "registration pin"
            } else if job
                .keepouts
                .iter()
                .chain(&job.fixtures)
                .enumerate()
                .any(|(i, k)| Some(i) != existing && overlap(zone, grow(k.bounds(), k.margin)))
            {
                "existing fixture"
            } else if !intact(stock, b, None) {
                "cut stock"
            } else if !intact(stock, b, island.as_deref()) {
                "no intact stock path from clamp to finished part"
            } else if !connected {
                "released stock"
            } else {
                ""
            };
            let check = if why.is_empty() {
                sweep(&job, side, zone)
            } else {
                ("blocked", why.to_string())
            };
            let (word, reason) = if matches!(check.0, "blocked" | "unverified") {
                check
            } else if island.is_none() && !job.is_rotary() {
                (
                    "unverified",
                    "no surviving CAD face witness for clamp island".into(),
                )
            } else if !full
                || view.is_some_and(|v| !v.problems.is_empty())
                || source == "plate_holes"
                    && views
                        .get(usize::from(first_side))
                        .is_some_and(|v| v.blank_xy != centre)
            {
                ("unverified", "setup or mounting position unresolved".into())
            } else if job.is_rotary() {
                (
                    "unverified",
                    "confirm stationary mounting and machine-coordinate index parks".into(),
                )
            } else {
                check
            };
            if rank(word) > rank(status) {
                status = word
            }
            reasons.push(json!({"setup":side,"status":word,"reason":reason}));
        }
        let spec = json!({"kind":"box","name":name,"min":&b[..3],"max":&b[3..],"margin":pad});
        let mut entry =
            json!({"status":status,"name":name,"bounds":b,"score":score,"checks":reasons});
        if existing.is_none() && rank(status) < 2 {
            let mut keep = json!(setup.keepouts);
            let mut fixtures = json!(setup.fixtures);
            for list in [&mut keep, &mut fixtures] {
                if let Some(a) = list.as_array_mut() {
                    a.push(spec.clone())
                }
            }
            entry["keepout_set"] = json!({"keepouts":keep});
            entry["fixture_set"] = json!({"fixtures":fixtures});
        }
        candidates.push(entry);
    }
    candidates.sort_by(|a, b| {
        rank(a["status"].as_str().unwrap_or(""))
            .cmp(&rank(b["status"].as_str().unwrap_or("")))
            .then_with(|| {
                b["score"]
                    .as_f64()
                    .unwrap_or_default()
                    .total_cmp(&a["score"].as_f64().unwrap_or_default())
            })
    });
    let tabs = tab_suggestions(s, &job, &q, &sides)?;
    Ok(json!({"setups":sides,"candidates":candidates,"tabs":tabs}))
}

// Project expanded closed exclusions modulo one pitch. A complement
// component's midpoint maximises its minimum arc-distance to an exclusion.
fn phases(perimeter: f64, count: u64, width: f64, blocked: &[[f64; 2]]) -> Vec<(f64, f64)> {
    let pitch = perimeter / count as f64;
    if pitch <= width || !pitch.is_finite() {
        return vec![];
    }
    let mut intervals = Vec::new();
    for &[a, b] in blocked {
        let span = b - a + width;
        if span >= pitch {
            return vec![];
        }
        let l = (a - width / 2.).rem_euclid(pitch);
        intervals.push((l, (l + span).min(pitch)));
        if l + span > pitch {
            intervals.push((0., l + span - pitch))
        }
    }
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
    let first = intervals.first().map_or(0., |p| p.0);
    let mut last = first;
    let mut options = Vec::new();
    for (l, h) in intervals
        .into_iter()
        .chain([(first + pitch, first + pitch)])
    {
        if l - last > 1e-7 {
            options.push((
                ((l + last) / 2.).rem_euclid(pitch) * 360. / perimeter,
                (l - last) / 2.,
            ));
        }
        last = last.max(h);
    }
    options.sort_by(|a, b| b.1.total_cmp(&a.1));
    options
}

fn shadow(poly: &[P2], width: f64, boxes: &[Box3], blocked: &mut Vec<[f64; 2]>) -> f64 {
    let n = poly.len();
    let mut arc = 0.;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let before = poly[(i + n - 1) % n];
        let len = a.dist(b);
        let dot = (a - before).unit().dot((b - a).unit());
        // Protect both reentrant and projecting corners, including a short
        // chamfer between two turns. Smooth chord chains remain usable.
        if dot < 0.985 {
            blocked.push([arc - width / 2., arc + width / 2.])
        }
        if len < width && dot < 0.999 {
            blocked.push([arc, arc + len])
        }
        let mut intersect = |lo, hi| {
            if let Some([u, v]) = clip(a.to_array(), b.to_array(), lo, hi) {
                blocked.push([arc + len * u, arc + len * v])
            }
        };
        for z in boxes {
            intersect([z[0], z[1]], [z[3], z[4]])
        }
        // Opposing, non-neighbouring edges of a narrow neck.
        for j in 0..n {
            if j == i || j == (i + 1) % n || i == (j + 1) % n {
                continue;
            }
            let c = poly[j];
            let d = poly[(j + 1) % n];
            if (b - a).dot(d - c) >= 0. {
                continue;
            }
            intersect(
                [c.x.min(d.x) - width, c.y.min(d.y) - width],
                [c.x.max(d.x) + width, c.y.max(d.y) + width],
            );
        }
        arc += len;
    }
    arc
}

// Use the trimmed sloped faces themselves, including an unprogrammed
// bevel. Project short edge spans separately so a ring does not exclude
// its entire bounding rectangle.
fn bevels(s: &Session, job: &CamJob, side: u8, boxes: &mut Vec<Box3>) -> Result<()> {
    let body = cam::plan::body_for_setup(s, job, side, CMD)?;
    let faces = body
        .body
        .faces((body.body.size() * 2e-3).max(1e-9))
        .map_err(|_| bad(CMD, "unresolved bevel geometry"))?;
    let mut sloped = std::collections::BTreeSet::new();
    for face in faces {
        if face
            .plane_normal
            .is_some_and(|n| (1e-6..1. - 1e-6).contains(&n.z.abs()))
            || matches!(
                solidcraft_kernel::face_surface(&body.body, face.index),
                Some(solidcraft_kernel::FaceSurface::Cone { .. })
            )
        {
            sloped.insert(face.index);
        }
    }
    if !sloped.is_empty() {
        let c = job.frame.centre;
        for (ids, points) in body.body.edge_faces_and_points() {
            if ids.iter().any(|i| sloped.contains(&(*i as usize))) {
                for pair in points.windows(2) {
                    let (a, b) = (pair[0], pair[1]);
                    boxes.push(grow(
                        [
                            a.x.min(b.x) - c.x,
                            a.y.min(b.y) - c.y,
                            0.,
                            a.x.max(b.x) - c.x,
                            a.y.max(b.y) - c.y,
                            0.,
                        ],
                        0.05,
                    ));
                }
            }
        }
    }
    Ok(())
}

fn tab_suggestions(
    s: &Session,
    job: &CamJob,
    q: &FixtureSuggestParams,
    sides: &[u8],
) -> Result<Vec<Value>> {
    let Some(t) = &q.tabs else { return Ok(vec![]) };
    let id =
        q.id.as_deref()
            .ok_or_else(|| bad(CMD, "tabs require a contour id"))?;
    let p = job
        .placement
        .get(id)
        .filter(|p| p.contour_side == Some(Side::Outside))
        .ok_or_else(|| bad(CMD, "expected an outside contour"))?;
    let side = job.setup_of(id);
    if !sides.contains(&side)
        || job.is_rotary()
        || !(2..=64).contains(&t.count)
        || !(0.05..=500.).contains(&t.width)
        || !(t.height > 0. && t.height < p.depth)
    {
        return Err(bad(
            CMD,
            "invalid tab dimensions, setup or non-flat contour",
        ));
    }
    let release = match q.retention.as_deref().unwrap_or("keep") {
        "keep" => false,
        "release_last" if job.setup_count() > 1 => true,
        _ => return Err(bad(CMD, "unknown retention policy or no flip")),
    };
    let mut boundaries = p
        .planned
        .loops()
        .iter()
        .enumerate()
        .filter(|(i, _)| !p.planned.is_hole(*i));
    let Some((_, poly)) = boundaries.next() else {
        return Err(bad(CMD, "one connected contour boundary required"));
    };
    if boundaries.next().is_some() || !(3..=2048).contains(&poly.len()) {
        return Err(bad(CMD, "unsupported boundary complexity"));
    }
    let mut blocked = q.forbidden.clone().unwrap_or_default();
    if blocked.len() > 4096
        || blocked
            .iter()
            .any(|[a, b]| a > b || a.abs() > 1e6 || b.abs() > 1e6)
    {
        return Err(bad(CMD, "invalid boundary intervals"));
    }
    blocked.push([0., 0.]);
    let mut boxes: Vec<_> = job
        .keepouts
        .iter()
        .chain(&job.fixtures)
        .map(|k| grow(k.bounds(), k.margin + t.width / 2.))
        .collect();
    bevels(s, job, side, &mut boxes)?;
    let mut group = Vec::new();
    for spec in &job.setup.operations {
        if spec.setup != side {
            continue;
        }
        let Some(other) = job.placement.get(&spec.id) else {
            continue;
        };
        let same = other.contour_side == Some(Side::Outside) && other.planned == p.planned;
        if same && other.depth > p.depth - t.height {
            group.push(spec.id.clone())
        }
        let Some(op) = job.operations.iter().find(|o| o.id == spec.id) else {
            continue;
        };
        let radius = job
            .tool_for(Some(other.tool))
            .map_or(0., |t| t.tool.diameter / 2.);
        // Project cuts capable of removing bridge material, lead seams and
        // bevel spans. A matching rough/finish contour gets the same bridges.
        let mut prev: Option<[f64; 3]> = None;
        let lead_pad = spec
            .lead_in
            .iter()
            .chain(&spec.lead_out)
            .map(|lead| lead.size * 2.)
            .fold(0., f64::max);
        let mut seam = true;
        for seg in &op.segments {
            let to = seg.to();
            if let Some(a) = prev {
                let low = to[2].min(a[2]);
                if low >= 0. {
                    seam = true;
                }
                if boxes.len().saturating_mul(poly.len()) > 4_000_000 {
                    return Err(bad(CMD, "too many projected obstacles"));
                }
                if low < 0.
                    && (same && seam
                        || !same
                            && (low < -p.depth + t.height
                                || spec.op == "deburr"
                                || spec.op == "chamfer"))
                {
                    chords(a, seg, |a, b, pad| {
                        let (ax, ay) = if same { (b[0], b[1]) } else { (a[0], a[1]) };
                        boxes.push(grow(
                            [
                                ax.min(b[0]),
                                ay.min(b[1]),
                                0.,
                                ax.max(b[0]),
                                ay.max(b[1]),
                                0.,
                            ],
                            radius + pad + 0.01 + if same { lead_pad } else { 0. },
                        ));
                        false
                    });
                    seam = false;
                }
            }
            prev = Some(to);
        }
    }
    if boxes.len().saturating_mul(poly.len()) > 4_000_000 {
        return Err(bad(CMD, "too many projected obstacles"));
    }
    let len = shadow(poly, t.width, &boxes, &mut blocked);
    let mut out = Vec::new();
    for (phase, clearance) in phases(len, t.count, t.width, &blocked).into_iter().take(6) {
        let mut setup = job.setup.clone();
        let mut edits = Vec::new();
        for spec in &mut setup.operations {
            if !group.contains(&spec.id) {
                continue;
            }
            let Some(matched) = job.placement.get(&spec.id) else {
                continue;
            };
            let height = t.height + matched.depth - p.depth;
            let tabs = solidcraft_doc::cam::CamTabs {
                count: t.count,
                width: t.width,
                height,
                start_deg: phase,
            };
            edits.push(json!({"id":spec.id,"tabs":tabs}));
            spec.tabs = Some(tabs);
        }
        let Ok(trial) = cam::job::plan_setup(s, &setup, None, CMD) else {
            continue;
        };
        let Some(place) = trial.placement.get(id) else {
            continue;
        };
        if place.tab_keepouts.len() < t.count as usize
            || !trial.rebuild_declines.is_empty()
            || !trial.declined_ids.is_empty()
        {
            continue;
        }
        let mut strength = f64::INFINITY;
        let mut ok = true;
        let limits = cam_hold::Limits::default();
        for ix in usize::from(side)..trial.setup_count() {
            let index = ix as u8;
            let mut stock = cam::start_stock(s, &trial, index, CMD)?;
            let flip = ix != usize::from(side);
            let mirror_y = trial.setup.placement(1).mirrors_y();
            let map = |x: f64, y: f64| {
                if !flip {
                    (x, y)
                } else if mirror_y {
                    (x, -y)
                } else {
                    (-x, y)
                }
            };
            let footprint = |x, y| {
                let (u, v) = map(x, y);
                p.planned.contains(P2::new(u, v))
            };
            let last = trial.operations_of(index).last().map(|o| o.id.as_str());
            let mut started = flip;
            ok &= replay(s, &trial, index, &mut stock, |stock, row| {
                started |= group.iter().any(|name| name == row);
                if !started || release && flip && ix + 1 == trial.setup_count() && Some(row) == last
                {
                    return true;
                }
                let reading =
                    cam_hold::read_for_job(&trial, stock, &footprint, stock.cell_mm(), limits);
                strength = strength.min(reading.width_mm);
                reading.held(limits)
                    && !cam::job::job_stock_attachment(s, &trial, index, stock).blocks_followup()
                    && place.tab_keepouts.iter().all(|bridge| {
                        let mid = bridge.from.lerp(bridge.to, 0.5);
                        let steps =
                            (bridge.kerf_width / stock.cell_mm()).ceil().clamp(2., 512.) as usize;
                        (1..steps).all(|i| {
                            let pt = mid
                                + bridge.kerf_normal
                                    * (bridge.kerf_width * i as f64 / steps as f64);
                            let (x, y) = map(pt.x, pt.y);
                            stock.material_at(x, y) + 0.001 >= t.height
                        })
                    })
            })?;
            if !ok {
                break;
            }
        }
        if ok && strength.is_finite() {
            out.push(json!({"start_deg":phase,"clearance_mm":clearance,"bridge_mm":strength,"toolpath_set":edits,"retention":if release{"release_last"}else{"keep"}}));
        }
    }
    out.sort_by(|a, b| {
        b["bridge_mm"]
            .as_f64()
            .unwrap_or_default()
            .total_cmp(&a["bridge_mm"].as_f64().unwrap_or_default())
    });
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wave20_thin_obstacle_rapid_holder() {
        use super::super::cam_keepout::Part;
        let zone = [0.017, 6., 10., 0.018, 6.001, 11.];
        let a = [-120., 0., 2.];
        let b = [120., 0., 2.];
        assert!(!hits(
            a,
            b,
            zone,
            &Section::disc(0., 7., 1., Part::Flute),
            0.
        ));
        assert!(hits(
            a,
            b,
            zone,
            &Section::disc(7., 20., 8., Part::Holder),
            0.
        ));
        assert!(hits(
            a,
            b,
            [0.017, 0., 2., 0.018, 0.001, 2.1],
            &Section::disc(0., 0.1, 0.001, Part::Flute),
            0.
        ));
    }
    #[test]
    fn wave20_phase_wrap_and_narrow_window() {
        let p = phases(100., 4, 1., &[[0., 11.999], [13.001, 25.]]);
        assert_eq!(p.len(), 1);
        assert!((p[0].0 - 45.).abs() < 1e-9);
        assert!(phases(100., 4, 1., &[[0., 24.]]).is_empty());
    }
    #[test]
    fn wave20_bevel_neck_and_clamp_shadows() {
        let pts = [
            [0., 0.],
            [19., 0.],
            [20., 1.],
            [20., 10.],
            [11., 10.],
            [11., 2.],
            [9., 2.],
            [9., 10.],
            [0., 10.],
        ]
        .map(|[x, y]| P2::new(x, y));
        let mut b = Vec::new();
        shadow(&pts, 2.1, &[[2., -1., 0., 3., 1., 5.]], &mut b);
        for a in [2.5, 19.5, 38., 44.] {
            assert!(b.iter().any(|[l, h]| *l <= a && *h >= a), "{a}: {b:?}")
        }
    }
    #[test]
    fn wave20_clamp_rejects_separated_scrap() {
        let mut stock = StockModel::blank([60., 60., 10.]);
        let face = cam_core::region::Region::new(vec![vec![
            P2::new(-5., -5.),
            P2::new(5., -5.),
            P2::new(5., 5.),
            P2::new(-5., 5.),
        ]]);
        // Both sides touch stock edges. Only one carries the intended part.
        stock.cut_along(&[P2::new(-15., -31.), P2::new(-15., 31.)], 1., 10.);
        let mask = part_island(&stock, &face, (false, false), 0.).unwrap();
        let scrap = [-28., -3., 0., -22., 3., 4.];
        assert!(intact(&stock, scrap, None));
        assert!(!intact(&stock, scrap, Some(&mask)));
        assert!(intact(&stock, [22., -3., 0., 28., 3., 4.], Some(&mask)));
    }

    #[test]
    fn wave20_probe_approach_and_unknown_stickout() {
        let mut s = Session::default();
        s.execute(
            "solid.box",
            &json!({"length":40,"width":30,"height":6,"body_name":"Plate"}),
        )
        .unwrap();
        s.execute(
            "select.set",
            &json!({"items":[{"type":"body","name":"Plate"}]}),
        )
        .unwrap();
        s.execute(
            "cam.job.create",
            &json!({"tool_diameter":3.175,"stock":[70,60,6],"face_allowance":0}),
        )
        .unwrap();
        let f = &s.cam.as_ref().unwrap().frame;
        let at = [f.centre.x + 30., f.centre.y, f.top];
        s.execute("cam.probe", &json!({"kind":"face","at":at}))
            .unwrap();
        let q = json!({"source":"t_slots","t_slots":[[30.,0.]]});
        let answer = s.execute(CMD, &q).unwrap();
        let site = &answer["candidates"][0];
        assert_eq!(site["status"], "blocked", "{site}");
        assert!(
            site["checks"][0]["reason"]
                .as_str()
                .unwrap()
                .contains("probe")
        );
        assert!(site.get("fixture_set").is_none());
        s.execute("cam.probe", &json!({"clear":true})).unwrap();
        s.execute(
            "cam.toolpath.add",
            &json!({"op":"contour","id":"rim","side":"outside","depth":1.}),
        )
        .unwrap();
        let job = s.cam.as_mut().unwrap();
        for tool in &mut job.tools {
            tool.overall_length = Some(50.);
            tool.calibration.stickout_mm = None;
        }
        let result = sweep(job, 0, [30., 0., 0., 32., 2., 2.]);
        assert_eq!(result.0, "unverified", "{result:?}");
        assert!(result.1.contains("stickout"));
    }

    #[test]
    fn wave20_real_contour_and_non_mutation() {
        let mut s = Session::default();
        for (id, v) in [
            (
                "solid.box",
                json!({"length":40,"width":30,"height":6,"body_name":"Plate"}),
            ),
            (
                "select.set",
                json!({"items":[{"type":"body","name":"Plate"}]}),
            ),
            (
                "cam.job.create",
                json!({"tool_diameter":3.175,"stock":[70,60,6],"face_allowance":0,"material":"aluminum_6061"}),
            ),
            (
                "cam.toolpath.add",
                json!({"op":"contour","id":"rim","side":"outside","depth":6.}),
            ),
        ] {
            s.execute(id, &v).unwrap();
        }
        let before = s.doc.cam.clone();
        let revision = s.cam.as_ref().unwrap().program_revision.clone();
        for id in [CMD, "cam.probe.plan", "cam.probe.solve"] {
            assert!(!crate::cmd::find_command(id).unwrap().undoable)
        }
        assert!(s.execute(CMD, &json!({"source":"t_slots"})).is_err());
        let plate = s.execute(CMD, &json!({"source":"plate_holes"})).unwrap();
        assert!(!plate["candidates"].as_array().unwrap().is_empty());
        let slots = s
            .execute(CMD, &json!({"source":"t_slots","t_slots":[[0.,0.]]}))
            .unwrap();
        assert_eq!(slots["candidates"][0]["status"], "blocked");
        let q = json!({"scope":"all","id":"rim","tabs":{"width":4.,"height":1.5,"count":4},"forbidden":[[2.,5.]]});
        let result = s.execute(CMD, &q).unwrap();
        assert_eq!(before, s.doc.cam);
        assert!(std::sync::Arc::ptr_eq(
            &revision,
            &s.cam.as_ref().unwrap().program_revision
        ));
        assert_eq!(result["candidates"].as_array().unwrap().len(), 36);
        assert!(
            result["tabs"][0]["start_deg"]
                .as_f64()
                .is_some_and(|v| (0.0..90.).contains(&v)),
            "{}",
            result["tabs"]
        );
        s.execute("cam.toolpath.set", &result["tabs"][0]["toolpath_set"][0])
            .unwrap();
    }
}
