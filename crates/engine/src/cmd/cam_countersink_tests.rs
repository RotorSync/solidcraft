//! **Modelled countersinks**: a cone the design states is a chamfer, and a chamfer is not a hole.
//!
//! A countersink's mouth is a circle, so the round pass reads it exactly as it reads a drilled
//! hole: the widest mill goes through it, or a bit of the mouth's own diameter, and either one
//! destroys the funnel and the neck under it. What separates the two is in the design — a coaxial
//! cone face — and these tests hold the planner to it, both ways round:
//!
//! * with a cutter of the wall's own angle on the rack the mouth is **spotted**: one plunge whose
//!   tip stops on the cone's apex, a depth the design states rather than one the operator types,
//!   and no row that bores the mouth out;
//! * with only flat cutters on the rack the planner **refuses by name**, and the refusal names the
//!   cutter that would cut it: a flat disc cannot follow a 90° wall at any constant depth.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A plate with a modelled countersink: a Ø2.2 hole opened to a 90° funnel whose mouth
/// is Ø4.0 at the top face. `solid.hole` states the cone, so the wall is geometry and not an
/// operator's note.
pub(super) fn plate_with_a_countersink() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 30.0, "height": 4.0, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [20.0, 15.0, 4.0],
            "diameter": 2.2,
            "type": "countersink",
            "cs_diameter": 4.0,
            "cs_angle": 90.0
        }),
    );
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// The plate's top face: the upward one with the largest area.
pub(super) fn top_face(s: &mut Session) -> u64 {
    let faces = run(s, "model.faces", json!({"body": "Plate"}));
    let mut best = (0_u64, f64::MIN);
    for f in faces["faces"].as_array().expect("faces") {
        let up = f["plane_normal"].as_array().map(|n| n[2].as_f64().unwrap_or(0.0)).unwrap_or(0.0);
        let area = f["area"].as_f64().unwrap_or(0.0);
        if up > 0.75 && area > best.1 {
            best = (f["index"].as_u64().expect("an index"), area);
        }
    }
    best.0
}

pub(super) fn job(s: &mut Session, tools: Value) {
    let face = top_face(s);
    run(
        s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": face},
            "stock": [40.0, 30.0, 4.0],
            "material": "aluminum_6061",
            "tools": tools
        }),
    );
}

/// The flat the rack always carries, and — when asked for — a spot drill of the wall's own angle.
pub(super) fn rack(with_spot: bool) -> Value {
    let flat = json!({
        "number": 1, "diameter": 1.1, "shank": 3.175, "flute_length": 8.0,
        "overall_length": 16.0, "rpm": 8100.0, "feed": 81.0, "plunge": 40.0,
        "stepdown": 0.45, "stepover": 0.55
    });
    if !with_spot {
        return json!([flat]);
    }
    let spot = json!({
        "number": 2, "kind": "chamfer", "diameter": 4.0, "shank": 3.175,
        "tip_angle": 90.0, "flute_length": 8.0, "overall_length": 16.0,
        "rpm": 8100.0, "feed": 81.0, "plunge": 40.0,
        "stepdown": 0.45, "stepover": 0.45
    });
    json!([flat, spot])
}

/// The rows the plan named, by id.
fn ids(reply: &Value) -> Vec<String> {
    reply["ops"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|o| o["id"].as_str().map(str::to_string))
        .collect()
}

#[test]
fn a_modelled_countersink_is_spotted_on_its_own_cone_and_never_bored_out() {
    let mut s = plate_with_a_countersink();
    job(&mut s, rack(true));
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));

    let rows = ids(&plan);
    let spotted: Vec<&String> = rows.iter().filter(|id| id.ends_with("-chamfer")).collect();
    assert_eq!(spotted.len(), 1, "one row per countersink mouth: {rows:?}");

    let mut seen = 0;
    for op in plan["ops"].as_array().expect("ops") {
        let id = op["id"].as_str().unwrap_or("");
        if !id.ends_with("-chamfer") { continue; }
        seen += 1;
        let depth = op["depth"].as_f64().expect("a depth");
        assert!(
            near(depth, 1.8, 0.5),
            "the spot drill's tip runs on the cone's apex, 1.8 mm below the face: {op}"
        );
        assert_eq!(op["tool"], json!(2), "the spot drill cuts it, not a flat: {op}");
    }
    assert!(seen >= 1, "the countersink is planned: {plan}");

    // Nothing bores the mouth out afterwards: a Ø4.0 bore would take the funnel and the neck
    // with it, which is the shape of the failure this row exists to prevent.
    for op in plan["ops"].as_array().expect("ops") {
        assert!(
            !op["holes"].to_string().contains("Ø4.0"),
            "no row cuts the mouth's own diameter: {op}"
        );
    }
}

#[test]
fn a_countersink_the_rack_cannot_cut_is_refused_by_name_and_names_the_cutter() {
    let mut s = plate_with_a_countersink();
    job(&mut s, rack(false));
    // Either the planner declines it as a row it cannot make (a face with other work on it) or it
    // refuses the whole plan (a face whose only feature this is): both carry the same sentence,
    // so the test reads whichever came back.
    let refused = match s.execute("cam.plan", &json!({"auto_load": false})) {
        Ok(plan) => {
            let rows = ids(&plan);
            assert!(
                rows.iter().all(|id| !id.ends_with("-chamfer")),
                "no cutter of the wall's angle plans it: {rows:?}"
            );
            plan["skipped"].to_string()
        }
        Err(e) => e.to_string(),
    };
    assert!(refused.contains("countersink"), "the refusal names the feature: {refused}");
    assert!(refused.contains("spot drill"), "and the cutter that would cut it: {refused}");
    assert!(refused.contains("90°"), "with the wall's own angle: {refused}");
}

/// A plate with **two** modelled countersinks, so a row that spreads to every mouth it can see
/// has another mouth to spread to.
fn plate_with_two_countersinks() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 30.0, "height": 4.0, "body_name": "Plate"}));
    for (x, y) in [(12.0, 9.0), (28.0, 21.0)] {
        run(
            &mut s,
            "solid.hole",
            json!({
                "position": [x, y, 4.0],
                "diameter": 2.2,
                "type": "countersink",
                "cs_diameter": 4.0,
                "cs_angle": 90.0
            }),
        );
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// **A chamfer row spots the mouth it names, and no other.**
///
/// `cam.plan` proposed one row per countersink, but its spec carried only the mouth's diameter
/// and no region. `cam.plan.accept` plans the row again through the drill arm, which selects
/// holes by diameter across the whole face when the operation names no region — so on the board
/// bracket's side B each of the two rows plunged on **both** Ø4 mouths, four plunges for two
/// countersinks (t_4bfe06d1). Naming the loop in the spec is the fix; this holds it, on two
/// mouths so there is something to spread to.
#[test]
fn each_chamfer_row_spots_only_the_mouth_it_names() {
    let mut s = plate_with_two_countersinks();
    job(&mut s, rack(true));
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = ids(&plan);
    let spotted: Vec<&String> = rows.iter().filter(|id| id.ends_with("-chamfer")).collect();
    assert_eq!(spotted.len(), 2, "one row per countersink mouth: {rows:?}");

    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let ops = job["job"]["operations"].as_array().expect("operations");
    let mut saw = 0;
    for op in ops {
        let id = op["id"].as_str().unwrap_or("");
        if !id.ends_with("-chamfer") {
            continue;
        }
        saw += 1;
        let holes = op["holes"].as_str().unwrap_or("");
        assert!(
            holes.starts_with("1 ×"),
            "a chamfer row spots only the mouth it names, not every countersink on the face: {op}"
        );
    }
    assert_eq!(saw, 2, "both rows joined the job: {job}");
}

/// The mounted drill bits of a rack: the flat-only and flat-plus-spot racks below are the two
/// angles this file has always tested, and a neck is the one feature they both owe.
fn with_neck_drill(rack: Value) -> Value {
    let mut tools = rack.as_array().cloned().expect("a rack is a list");
    tools.push(json!({
        "number": 3, "kind": "drill", "diameter": 2.2, "shank": 3.175,
        "flute_length": 12.0, "overall_length": 38.0, "rpm": 4800.0, "plunge": 100.0
    }));
    Value::Array(tools)
}

/// The file's rack with its Ø1.1 flat replaced by a wide one: a countersink's 2.2 mm neck is
/// narrower than any cutter on the bench, so the plan can name the opening and the cutter it wants
/// but cannot cut it. What it may never do is leave the opening unmentioned.
fn wide_only_rack() -> Value {
    let mut tools = rack(true).as_array().cloned().expect("a rack is a list");
    for t in tools.iter_mut() {
        if t["number"] == json!(1) {
            *t = json!({
                "number": 1, "diameter": 3.975, "shank": 3.175, "flute_length": 8.0,
                "overall_length": 16.0, "rpm": 6100.0, "feed": 208.0, "plunge": 122.0,
                "stepdown": 0.602, "stepover": 0.559
            });
        }
    }
    Value::Array(tools)
}

/// Every row of a `cam.plan` reply that cuts a hole at this diameter, by its own claimed holes.

/// A plate with **six** modelled countersinks on its top face — the operator's lid's six M3 mouths,
/// reduced to the shape that carries the fault (t_5fc2fb23). Positions are fractions of the plate,
/// so they stay inside it whatever the dimensions are.
fn plate_with_six_countersinks() -> Session {
    let mut s = Session::default();
    let (plate_x, plate_y, plate_t) = (60.0, 30.0, 4.0);
    run(
        &mut s,
        "solid.box",
        json!({"length": plate_x, "width": plate_y, "height": plate_t, "body_name": "Plate"}),
    );
    for fx in [-0.32, 0.0, 0.32] {
        for fy in [-0.24, 0.24] {
            run(
                &mut s,
                "solid.hole",
                json!({
                    "position": [(fx + 0.5) * plate_x, (fy + 0.5) * plate_y, plate_t],
                    "diameter": 2.2,
                    "type": "countersink",
                    "cs_diameter": 4.0,
                    "cs_angle": 90.0
                }),
            );
        }
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// [`job`], but on a blank of the caller's own size — the one knob a job has for standing proud of
/// the part's machined face — and with the planner allowed onto a tessellation that carries a sliver
/// (a drilled point's lens faces do, and this file's negatives are about the cone, not the mesh).
fn job_over_stock(s: &mut Session, tools: Value, stock: [f64; 3], allow_degenerate: bool) {
    let face = top_face(s);
    run(
        s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": face},
            "stock": stock,
            "material": "aluminum_6061",
            "tools": tools,
            "allow_degenerate": allow_degenerate
        }),
    );
}

fn rows_cutting<'a>(plan: &'a Value, diameter: &str) -> Vec<&'a Value> {
    plan["ops"]
        .as_array()
        .map(|ops| ops.iter().filter(|o| o["holes"].to_string().contains(diameter)).collect())
        .unwrap_or_default()
}

/// **The bore under a countersink's wall is planned as its own through hole.**
///
/// The countersink phase spots the mouth with the wall's own cutter and withholds the mouth's loop
/// from every pass below, because the bore under the wall ought to be somebody's hole. On the
/// operator's bracket it is: side A taps it through from the other side. On a part cut in **one**
/// setup there is no such row, and the Ø2.2 column stood in the blank — `cam.verify` charged the
/// plan `missed_material` at the neck, which is the one place the plan could not answer because
/// the design draws that bore as a *cylinder face*, never as a loop of the machined face
/// (t_be097478).
///
/// Both racks owe it, and they cut it differently: a Ø2.2 bit drills it where one is mounted, and
/// a mill that fits bores it where none is. What neither may do is leave it standing, or clear it
/// as a pocket — there is no mouth on the face for a clearing pass to follow.
#[test]
fn the_neck_under_a_countersink_is_planned_as_its_own_through_hole() {
    for (rack_name, tools, drilled) in [
        ("a mill that fits", rack(true), false),
        ("a Ø2.2 bit", with_neck_drill(rack(true)), true),
    ] {
        let mut s = plate_with_a_countersink();
        job(&mut s, tools);
        let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let necks = rows_cutting(&plan, "Ø2.2");
        assert_eq!(
            necks.len(),
            1,
            "with {rack_name} the neck is one row: {}",
            serde_json::to_string(&plan).expect("the plan serialises")
        );
        let neck = necks[0];
        assert!(
            neck["advisory"].as_str().unwrap_or("").contains("under the countersink"),
            "the row says which hole it is: {neck}"
        );
        assert!(
            neck["id"].as_str().unwrap_or("").ends_with(if drilled { "-drill" } else { "-bore" }),
            "with {rack_name} the neck is cut the way that rack can cut it: {neck}"
        );
        assert_eq!(neck["tool"], json!(if drilled { 3 } else { 1 }), "the cutter: {neck}");
        // The plate is 4.00 mm thick and the bore runs the whole way: a hole through the blank, not
        // a pocket floor and not a hole that stops inside the material.
        let depth = neck["depth"].as_f64().expect("a depth");
        assert!(near(depth, 4.0, 0.02), "the neck runs the plate's whole 4.00 mm: {depth} in {neck}");

        // And the plan the operator is offered comes out clean: accepted, the neck is cut, and the
        // check has nothing standing in it.
        run(&mut s, "cam.plan.accept", json!({}));
        let check = run(&mut s, "cam.verify", json!({"limit": 80}));
        let missed: Vec<&Value> = check["findings"]
            .as_array()
            .map(|all| all.iter().filter(|f| f["kind"] == "missed_material").collect())
            .unwrap_or_default();
        assert!(
            missed.is_empty(),
            "with {rack_name} the accepted plan leaves nothing standing: {}",
            serde_json::to_string(&missed).expect("the findings serialise")
        );

        // **And it posts.** A row that is planned and verified but cannot be written as a program is
        // not a plan an operator can run: the neck's plunge is in the file, at the bore's z.
        let dir = std::env::temp_dir().join(format!("solidcraft-cam-neck-{}-{drilled}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("neck.nc");
        let out = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
        let text = std::fs::read_to_string(&path).expect("the program was written");
        let _ = std::fs::remove_file(&path);
        assert!(out["bytes"].as_u64().unwrap_or(0) > 100, "with {rack_name}: {out}");
        assert!(
            text.contains("Z-4.0"),
            "with {rack_name} the neck's cut reaches the plate's underside: {text}"
        );
    }

    // **And where the rack has no cutter that reaches it, the plan names the neck.** The wide-only
    // rack's flat is 3.175 mm across — wider than the 2.2 mm bore — so nothing on the bench can
    // enter it; that is a refusal the operator can act on (mount the bit), never a silent drop.
    let mut s = plate_with_a_countersink();
    job(&mut s, wide_only_rack());
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    assert!(rows_cutting(&plan, "Ø2.2").is_empty(), "nothing in this rack cuts it: {plan}");
    let named = plan["skipped"].to_string().contains("Ø2.2");
    assert!(named, "so the plan says which opening it could not cut: {plan}");
}

/// **A neck the carried stock already carries open is not cut a second time.**
///
/// The bracket's shape: the countersink opens on the face side B machines, and side A has already
/// taken the Ø2.2 bore through from the other side. The neck row exists for the case where nobody
/// did; on a carried setup the stock itself says the column is air, and a second drill down an open
/// hole is air at best and a re-entry that rubs the finished wall at worst. So exactly one of the
/// two setups cuts the Ø2.2 — the one that finds material in it — and the other reports it.
#[test]
fn a_neck_the_carried_stock_holds_open_is_not_cut_twice() {
    let mut s = plate_with_a_countersink();
    let face = top_face(&mut s);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": face},
            "stock": [40.0, 30.0, 4.0],
            "material": "aluminum_6061",
            "placements": [{}, {"flip": true}],
            "tools": with_neck_drill(rack(true))
        }),
    );

    let mut cut = 0;
    for setup in 0..2 {
        // The carried setup may find nothing left to cut and refuse the plan outright — that is
        // the answer this test is looking for, so its refusal is read rather than panicked on.
        match s.execute("cam.plan", &json!({"setup": setup, "auto_load": false})) {
            Ok(plan) => {
                let necks = rows_cutting(&plan, "Ø2.2");
                eprintln!(
                    "NECK setup {setup}: {} row(s); ops {}",
                    necks.len(),
                    serde_json::to_string(&plan["ops"]).expect("the rows serialise")
                );
                run(&mut s, "cam.plan.accept", json!({}));
                cut += necks.len();
            }
            Err(e) => {
                let said = e.to_string();
                assert!(
                    said.contains("already opened it through"),
                    "setup {setup} is refused because the other side opened it, not for another reason: {said}"
                );
                assert_eq!(cut, 1, "and the setup that could cut it already has: {said}");
            }
        }
    }
    assert_eq!(cut, 1, "the Ø2.2 column is cut once across the two setups, not once per side");
}

/// **A blank left proud of the part's face still shows its countersinks** (t_5fc2fb23).
///
/// The operator's cover lid carries six countered M3 mouths on a face he leaves 0.50 mm of stock
/// over: the job's blank is taller than the part, so the machined face sits below the blank's top.
/// The cone the design states crosses the *face* at the mouth's radius (3.30 mm); 0.50 mm higher,
/// at the blank's top, the same 90° cone is already 3.80 mm across. The planner measured the cone
/// at the blank's top, so every mouth failed the radius test by exactly `allowance · tan(half)` and
/// was dropped **silently** — no row, no refusal — while the mounted chamfer bit sat in the rack
/// with `used_by: []`. Six mouths, six rows: that is the regression, and it is the geometry that
/// states it, not a face number or a loop index.
#[test]
fn six_mouths_on_a_face_below_the_blank_top_are_each_spotted() {
    let mut s = plate_with_six_countersinks();
    let (plate_x, plate_y, plate_t) = (60.0, 30.0, 4.0);
    // The facing allowance is the whole fault: the blank is 0.50 mm taller than the part.
    job_over_stock(&mut s, rack(true), [plate_x, plate_y, plate_t + 0.5], false);

    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = ids(&plan);
    let spotted: Vec<&String> = rows.iter().filter(|id| id.ends_with("-chamfer")).collect();
    assert_eq!(
        spotted.len(),
        6,
        "one chamfer row per counted mouth, on a blank proud of the face: {rows:?}"
    );

    for op in plan["ops"].as_array().expect("ops") {
        if !op["id"].as_str().unwrap_or("").ends_with("-chamfer") {
            continue;
        }
        let dia = op["hole_diameter"].as_f64().expect("a mouth diameter");
        let depth = op["depth"].as_f64().expect("a depth");
        assert_eq!(op["tool"], json!(2), "the chamfer bit cuts it, not a flat: {op}");
        // A 90° spot drill's tip runs to the cone's own apex, half the mouth's diameter below the
        // face: 2.00 mm for a Ø4.0 mouth. Read off the row's own diameter, so it holds for any size.
        assert!(
            near(depth - 0.50, dia / 2.0, 0.2),
            "the plunge is the blank's 0.50 mm facing stock plus the design's apex depth, half the {dia} mouth ({depth}): {op}"
        );
    }
}

/// **Neither a plain through hole nor a blind pocket is a countersink** (t_5fc2fb23).
///
/// The radius test is read at the part's face, and a drilled blind hole's point is a coaxial cone
/// below that face — the exact shape a slackened test could mistake for a mouth. It cannot: the
/// cone crosses the face at `(depth + r) · tan`, not at `r`, so the mouth's own radius is what
/// keeps the two apart. A through hole has no cone at all, and a counterbore's floor is a
/// cylinder's end.
#[test]
fn a_through_hole_and_a_blind_pocket_are_not_countersinks() {
    let mut s = Session::default();
    let (plate_x, plate_y, plate_t) = (60.0, 30.0, 4.0);
    run(
        &mut s,
        "solid.box",
        json!({"length": plate_x, "width": plate_y, "height": plate_t, "body_name": "Plate"}),
    );
    // A plain Ø3.3 hole right through.
    run(
        &mut s,
        "solid.hole",
        json!({"position": [0.2 * plate_x, 0.5 * plate_y, plate_t], "diameter": 3.3, "type": "simple"}),
    );
    // A blind hole with a 90° point: a coaxial cone under the face, and not a countersink.
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [0.5 * plate_x, 0.75 * plate_y, plate_t],
            "diameter": 3.3, "type": "simple", "depth": 2.0, "tip_angle": 90.0
        }),
    );
    // A blind pocket with a flat floor: a counterbore whose wall is a cylinder throughout.
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [0.8 * plate_x, 0.25 * plate_y, plate_t],
            "diameter": 3.3, "type": "counterbore", "cb_diameter": 6.0, "cb_depth": 1.2
        }),
    );
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];

    job_over_stock(&mut s, rack(true), [plate_x, plate_y, plate_t + 0.5], true);
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "allow_degenerate": true}));
    let rows = ids(&plan);
    assert!(
        rows.iter().all(|id| !id.ends_with("-chamfer")),
        "no plain hole or pocket is spotted as a countersink: {rows:?}"
    );
    assert!(!rows.is_empty(), "and the face's work is still planned: {plan}");
    // The drilled point is not ignored, it is *declined* — and in words that say what it is (a cone
    // under the face, cut by nothing on this rack), never spotted as a countersink mouth.
    let spoken = plan["skipped"].to_string();
    assert!(
        spoken.contains("drawn on a cone or a dish"),
        "the blind point is refused for what it is: {spoken}"
    );
}

/// The library's own 1/8 in 90° chamfer bit, as `makera_tools.json` states it: the numbers the
/// orbit is planned from are the measured ones, never a fixture's invention.
fn library_chamfer_bit() -> Value {
    let path = format!("{}/tools/makera_tools.json", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let all: Value = serde_json::from_str(&text).unwrap_or_else(|e| panic!("{path}: {e}"));
    let entry = all["tools"]
        .as_array()
        .expect("the library holds tools")
        .iter()
        .find(|t| t["id"] == json!("other-tools/chamfering-bit-1-8-shank"))
        .cloned()
        .expect("the library's chamfering bit");
    let alu = entry["presets"]
        .as_array()
        .expect("presets")
        .iter()
        .find(|p| p["material"] == json!("Aluminum"))
        .cloned()
        .expect("the aluminium preset");
    json!({
        "number": 2,
        "library": "other-tools/chamfering-bit-1-8-shank",
        "kind": "chamfer",
        "name": "Chamfering Bit - 1/8\" Shank",
        "diameter": entry["diameter"],
        "tip_angle": entry["tip_angle"],
        "tip_diameter": entry["tip_diameter"],
        "shank": entry["shaft"],
        "flutes": entry["flutes"],
        "flute_length": entry["flute_length"],
        "overall_length": entry["overall_length"],
        "rpm": alu["rpm"],
        "feed": alu["feed"],
        "plunge": alu["plunge"],
        "stepdown": alu["stepdown"],
        "stepover": alu["stepover"],
    })
}

/// A 2 mm plate with a **modelled Ø6 countersink** on its top face over a Ø2.2 bore: the
/// operator's M3 mouth, wider than any single plunge of his 1/8 in bit can open.
fn plate_with_a_six_mouth() -> Session {
    plate_with_a_six_mouth_in(2.0)
}

/// The same fixture on a plate of the caller's thickness: a plunge to a Ø6 cone's apex reaches
/// 3 mm below the face, so proving the *plunge* path still exists needs a plate deeper than that.
fn plate_with_a_six_mouth_in(height: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 30.0, "height": height, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [20.0, 15.0, height],

            "diameter": 2.2,
            "type": "countersink",
            "cs_diameter": 6.0,
            "cs_angle": 90.0
        }),
    );
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

fn rack_with(bit: Value) -> Value {
    let mut tools = rack(false).as_array().cloned().expect("a rack is a list");
    tools.push(bit);
    json!(tools)
}

fn chamfer_ops(plan: &Value) -> Vec<&Value> {
    plan["ops"]
        .as_array()
        .map(|ops| ops.iter().filter(|o| o["id"].as_str().unwrap_or("").ends_with("-chamfer")).collect())
        .unwrap_or_default()
}

/// **A mouth wider than the cutter is orbited, lap by lap, and the laps cut the design's own
/// cone** (t_9c172d79).
///
/// The bit's widest circle is its waist, so one plunge can open at most a Ø(waist) mouth: on a Ø6
/// mouth it leaves the rim standing and the check charges it. The orbit walks the tip round the
/// mouth, each lap's depth derived from the 90° wall, outermost (shallowest) first. The plan says
/// how many laps, at what radius and depth, and the accepted-and-checked plan leaves nothing.
#[test]
fn a_mouth_wider_than_the_cutter_is_orbited_in_laps() {
    let mut s = plate_with_a_six_mouth();
    let bit = library_chamfer_bit();
    let waist = bit["diameter"].as_f64().expect("a diameter");
    job_over_stock(&mut s, rack_with(bit.clone()), [40.0, 30.0, 2.0], false);
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = chamfer_ops(&plan);
    assert_eq!(rows.len(), 1, "one row for the one mouth: {plan}");
    let row = rows[0];
    assert_eq!(row["tool"], json!(2), "the chamfer bit cuts it: {row}");
    let depth = row["depth"].as_f64().expect("a depth");
    let mouth = row["hole_diameter"].as_f64().expect("the mouth's diameter");
    assert!(mouth > waist + 1e-9, "the fixture's mouth is wider than the bit: {row}");
    // The orbit stops on the bore's rim, not on the cone's virtual apex: the apex is `M/tan`
    // below the face and lies below this 2 mm plate, which is the geometric reason a plunge is
    // not merely wasteful here but would drive the tip through the part.
    let apex = mouth / 2.0;
    assert!(depth < apex - 1e-6, "the deepest lap stops on the bore's rim ({depth}), above the virtual apex ({apex}): {row}");
    let words = row["advisory"].as_str().unwrap_or("");
    assert!(words.contains("orbit"), "the row says it is orbited: {row}");
    assert!(words.contains("laps"), "and how many: {row}");

    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let ops = job["job"]["operations"].as_array().expect("operations");
    let op = ops
        .iter()
        .find(|o| o["id"].as_str().is_some_and(|id| id.ends_with("-chamfer")))
        .unwrap_or_else(|| panic!("the chamfer row joined the job: {job}"));
    // One circle per lap is two half-arcs. More than one lap is the whole point: a single
    // plunge is what this card exists to stop.
    let levels = op["segments"].as_u64().unwrap_or(0);
    assert!(levels > 2, "the mouth is cut in more than one lap: {op}");
    assert!(
        (op["min_z"].as_f64().unwrap_or(0.0) + depth).abs() < 1e-6,
        "no cut goes deeper than the plan's deepest lap: {op}"
    );
    assert!(
        (op["depth"].as_f64().unwrap_or(0.0) - depth).abs() < 1e-6,
        "the posted row keeps the planned depth: {op}"
    );

    let check = run(&mut s, "cam.verify", json!({"limit": 80}));
    let missed: Vec<&Value> = check["findings"]
        .as_array()
        .map(|all| all.iter().filter(|f| f["kind"] == "missed_material").collect())
        .unwrap_or_default();
    assert!(missed.is_empty(), "the orbit leaves no wall uncut: {}", serde_json::to_string(&missed).expect("json"));
    assert_eq!(check["checked"]["gouge_moves"], json!(0), "and cuts nothing of the part: {check}");
}

/// **A cutter wide enough still plunges in one, exactly as before** (t_9c172d79).
///
/// The orbit is the fallback for a mouth the bit cannot span, never a replacement for the plunge:
/// a chamfer bit whose waist is wider than the mouth is driven to the cone's apex in one move, and
/// nothing about the row changes.
#[test]
fn a_cutter_wide_enough_still_plunges_in_one() {
    let height = 4.866;
    let mut s = plate_with_a_six_mouth_in(height);
    let mut bit = library_chamfer_bit();
    bit["diameter"] = json!(9.142);
    bit["flute_length"] = json!(12.713);
    job_over_stock(&mut s, rack_with(bit), [40.128, 30.073, height], false);
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = chamfer_ops(&plan);
    assert_eq!(rows.len(), 1, "the mouth is planned: {plan}");
    let row = rows[0];
    let mouth = row["hole_diameter"].as_f64().expect("the mouth's diameter");
    let depth = row["depth"].as_f64().expect("a depth");
    assert!((depth - mouth / 2.0).abs() < 0.598, "the tip runs to the cone's apex, half the mouth: {row}");
    let words = row["advisory"].as_str().unwrap_or("");
    assert!(!words.contains("orbit"), "a wide bit is not orbited: {row}");

    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let op = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"].as_str().is_some_and(|id| id.ends_with("-chamfer")))
        .cloned()
        .unwrap_or_else(|| panic!("the chamfer row joined the job: {job}"));
    // A plunge is a straight move in and out — no arcs at all. The orbit's ladder is the only
    // thing this pass may never grow: `segments` 4 is entry, plunge, retract, done.
    assert_eq!(op["segments"], json!(4), "one plunge, one cut: {op}");
    assert!(
        (op["min_z"].as_f64().unwrap_or(0.0) + depth).abs() < 1e-6,
        "the tip reaches the apex the plan named: {op}"
    );
}

/// A TEST chamfer bit half the mouth's width: the rack `t_bc4e91a7` was measured with.
fn narrow_chamfer_rack() -> Value {
    let mut tools = rack(true).as_array().cloned().expect("a rack is a list");
    for t in tools.iter_mut() {
        if t["kind"] == json!("chamfer") {
            t["name"] = json!("TEST narrow chamfer - not the operator's bit");
            t["diameter"] = json!(2.0);
            t["tip_diameter"] = json!(0.1);
            t["flute_length"] = json!(8.0);
            t["shank"] = json!(3.175);
        }
    }
    json!(tools)
}

/// The `missed_material` places of a check, as `(x, y, standing mm)` in the stock frame.
fn missed_places(check: &Value) -> Vec<(f64, f64, f64)> {
    check["findings"]
        .as_array()
        .map(|all| {
            all.iter()
                .filter(|f| f["kind"] == json!("missed_material"))
                .filter_map(|f| {
                    let at = f["at"].as_array()?;
                    Some((
                        at.first()?.as_f64()?,
                        at.get(1)?.as_f64()?,
                        f["into_mm"].as_f64().or_else(|| f["into"].as_f64()).unwrap_or(0.0),
                    ))
                })
                .collect()
        })
        .unwrap_or_default()
}

/// **The funnel's wall is a surface, and what stands on it is standing material** (t_bc4e91a7).
///
/// The path card (`t_6f95ac44`) filed this as `cam.verify` failing to charge the ring a bit
/// narrower than the mouth leaves behind: a Ø4.0 mouth on a Ø2.0-bit program, `cam.verify` `OK`,
/// 0 missed places, at 0.15 mm cells and again at 0.05. Its reading was that the ring between the
/// bore's rim (r = 1.1) and the mouth (r = 2.0) is stock the program never touches. **It is not**,
/// and this holds both halves of the truth.
///
/// A chamfer bit narrower than the mouth is not plunged: `cam.plan` **orbits** it
/// (`cam_core::ops::orbit::laps`), and the orbit's geometry is exact rather than approximate — with
/// the cutter's axis offset `R` and its tip at `d(R) = (M − R − t) / tan α`, the flank that faces
/// the wall lies **on** the design's own cone for its whole span, so the ring is cut flush by a
/// single lap (`vendor/solidcraft-cam/cam-core/src/ops/orbit.rs`, "there is no scallop on the 45°
/// wall at all"). A Ø2.0 bit with 0.986 mm of flank on a Ø4.0 mouth therefore spans the wall
/// [1.119, 2.068] from one lap at R = 1.021, and the check is right to pass it. Charging it would
/// demand a failure for a wall that is not standing.
///
/// What the check *did* miss is the wall on a program that never cuts it: accept only the bore and
/// the whole funnel stands, and until this card `cam.verify` called that clean (0 findings, verdict
/// `OK` — measured at HEAD). The reason is in the missed-material field's own wall band: it excused
/// any cell whose design neighbour *one cell in* stood a level lower, which on a 45° wall is every
/// cell of it, so a cone was read as a discontinuity the two rasters could not agree on and never
/// as ground the drawing says must come off. It is calibrated against the **opposite** neighbour
/// now, where a straight lean cancels and a step does not, so the cone is charged and the wall's
/// own band is untouched (see `uncut_places_declining`).
///
/// Frame: a finding's `at` is in the job frame, which on this fixture is centred on the plate — so
/// on the funnel's own axis, and the ring is `hypot(x, y)` in `(1.1, 2.0)`.
#[test]
fn a_funnel_wall_left_standing_is_charged_but_an_orbited_narrow_bit_is_clean() {
    // --- the narrow bit: orbited, and it does cut the wall --------------------------------
    for cell in [0.15_f64, 0.078] {
        let mut s = plate_with_a_countersink();
        job(&mut s, narrow_chamfer_rack());
        let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let rows = chamfer_ops(&plan);
        assert_eq!(rows.len(), 1, "the mouth is planned on the Ø2.0 bit: {plan}");
        let words = rows[0]["advisory"].as_str().unwrap_or("");
        assert!(words.contains("orbit") || rows[0]["depth"].as_f64().unwrap_or(9.0) < 1.0, "the row is a lap, not a plunge: {plan}");
        run(&mut s, "cam.plan.accept", json!({}));
        let check = run(&mut s, "cam.verify", json!({"limit": 490, "cell_mm": cell}));
        let placed = missed_places(&check);
        assert!(
            placed.is_empty(),
            "the orbit's flank lies on the design's own cone, so no ring stands (cell {cell}): {}",
            serde_json::to_string(&check["findings"]).expect("json")
        );
        assert_eq!(check["verdict"], json!("OK"), "and the program posts (cell {cell}): {check}");
    }

    // --- a wall nobody cuts: the bore alone, and the funnel stands ---------------------------
    for cell in [0.1582_f64, 0.0791] {
        let mut s = plate_with_a_countersink();
        job(&mut s, narrow_chamfer_rack());
        let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let bores: Vec<String> = ids(&plan).into_iter().filter(|id| !id.ends_with("-chamfer")).collect();
        assert_eq!(bores.len(), 1, "the plan proposes the bore: {plan}");
        run(&mut s, "cam.plan.accept", json!({"ids": bores}));
        let check = run(&mut s, "cam.verify", json!({"limit": 490, "cell_mm": cell}));
        let placed = missed_places(&check);
        let ring: Vec<(f64, f64, f64)> = placed
            .iter()
            .copied()
            .filter(|&(x, y, _)| {
                let r = x.hypot(y);
                r > 1.111 - 2.5 * cell && r < 1.985 + 2.5 * cell
            })
            .collect();
        assert!(
            !ring.is_empty(),
            "the funnel's wall stands and the check must say so (cell {cell}): {}",
            serde_json::to_string(&check["findings"]).expect("json")
        );
        assert!(
            ring.iter().any(|p| p.2 > 0.4),
            "the charge is a wall, not a dusting: {ring:?}"
        );
        assert!(
            ring.iter().any(|p| p.0.abs() < 1.999 && p.1.abs() < 1.59),
            "the place is named on the ring, inside the mouth: {ring:?}"
        );
    }

    // --- the bit that spans the mouth plunges and stays clean ------------------------------
    let mut s = plate_with_a_countersink();
    job(&mut s, rack(true));
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    assert_eq!(chamfer_ops(&plan).len(), 1, "the mouth is planned on the Ø4.0 bit: {plan}");
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.verify", json!({"limit": 490}));
    assert!(
        missed_places(&check).is_empty(),
        "a Ø4.0 bit opens the Ø4.0 mouth: {}",
        serde_json::to_string(&check["findings"]).expect("json")
    );
    assert_eq!(check["verdict"], json!("OK"), "and the check passes it: {check}");
}

/// **The refusal's flute figure is the one the filter applies** (t_bc4e91a7).
///
/// The sentence used to hand the operator the wall's own depth, `(M − neck)/tan`, for the bit that
/// spans the mouth — and then promise that same bit would plunge to the apex `M/tan` below the
/// face, which on a Ø4.0 mouth at 90° is more than twice as far. `countersink_rows` holds a
/// spanning bit to `plunge_mm`, so a cutter bought to that sentence is refused by the very filter
/// that wrote it: the words and the filter disagreed. Here the sentence's figure is read back
/// against the plan's own geometry, and then imposed on the filter with a margin either side — the
/// flute it asks for plans, the flute just under it does not.
#[test]
fn the_refusal_asks_for_the_flute_its_own_filter_applies() {
    let floor_with = rack(true).as_array().cloned().expect("a rack is a list");
    let with = |diameter: f64, flute: f64| {
        let mut tools = floor_with.clone();
        for t in tools.iter_mut() {
            if t["kind"] == json!("chamfer") {
                t["diameter"] = json!(diameter);
                t["flute_length"] = json!(flute);
            }
        }
        json!(tools)
    };
    // What the same rack does when the flute is long enough: the mouth's own numbers, from the
    // planner rather than from this test.
    let mut s = plate_with_a_countersink();
    job(&mut s, with(4.4, 8.0));
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = chamfer_ops(&plan);
    assert_eq!(rows.len(), 1, "a Ø4.4 bit with 8 mm of flute opens the mouth in one plunge: {plan}");
    let _mouth = rows[0]["hole_diameter"].as_f64().expect("the mouth's diameter");
    let plunge = rows[0]["depth"].as_f64().expect("the plunge to the apex");

    // The same bit with too little flute: refused, and the sentence must ask for the plunge the
    // filter applies — not the wall, which is what it used to ask for.
    let mut s = plate_with_a_countersink();
    job(&mut s, with(4.4, 1.0));
    let (refused, wall) = match s.execute("cam.plan", &json!({"auto_load": false})) {
        Ok(plan) => {
            assert!(
                chamfer_ops(&plan).is_empty(),
                "a spanning bit with 1 mm of flute cannot reach the apex: {plan}"
            );
            let skip = plan["skipped"].as_array().and_then(|a| a.first()).cloned().unwrap_or(Value::Null);
            (
                skip["why"].as_str().unwrap_or("").to_string(),
                skip["depth_mm"].as_f64().expect("the wall's depth"),
            )
        }
        Err(e) => panic!("the face carries the bore too, so this is a skip and not a refusal: {e}"),
    };
    assert!(
        refused.contains(&format!("with {plunge:.2} mm of flute")),
        "the spanning route asks for the plunge to the apex ({plunge:.2} mm), and the wall's {wall:.2} mm is not enough: {refused}"
    );
    assert!(
        !refused.contains(&format!("with {wall:.2} mm of flute")),
        "and it no longer asks for the wall's own depth, which its own filter refuses: {refused}"
    );
    assert!(
        refused.contains(&format!("or {wall:.2} mm where the last lap stops on the neck's own rim")),
        "the narrow route's floor is the wall the plan itself wrote ({wall:.2} mm): {refused}"
    );
    assert!(
        refused.contains("half its widest diameter less its tip flat"),
        "with the rule for a narrow bit's deepest lap beside it, since that one depends on the bit: {refused}"
    );

    // The figure the sentence asks for is the one the filter honours: at it the mouth is planned,
    // plainly under it the rack is refused.
    for (flute, planned) in [(plunge + 0.2214, true), (plunge - 0.4812, false)] {
        let mut s = plate_with_a_countersink();
        job(&mut s, with(4.2525, flute));
        let planned_now = match s.execute("cam.plan", &json!({"auto_load": false})) {
            Ok(plan) => !chamfer_ops(&plan).is_empty(),
            Err(_) => false,
        };
        assert_eq!(
            planned_now, planned,
            "a Ø4.2525 bit with {flute:.2} mm of flute is {}planned, and the sentence asks for {punge:.2}",
            if planned { "" } else { "not " },
            punge = plunge
        );
    }
}

/// **A neck only reaches the ground the counterbore keeps** (t_f2f84b35).
///
/// The operator's board bracket, reduced to the shape that carries the fault: a Ø1.5 bore through
/// the middle of a Ø8.0 counterbore 1.2 mm deep, with a 90Ø countersink on the counterbore's mouth.
/// The mouth's centre is air, because the part has its own hole there — so a single ray down the
/// neck reads "nothing of the part", the cut was priced at the blank's underside, and the row bored
/// Ø8.0 straight through the floor the design keeps round it.
///
/// The whole-mouth reading the loop path already trusts says what the neck opens into: where the
/// part stands inside the neck's own circle, that ground is the row's floor.
#[test]
fn a_neck_whose_centre_is_the_parts_own_bore_stops_on_the_ground_round_it() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30.0, "width": 30.0, "height": 6.0, "body_name": "Plate"}));
    // The part's own bore, straight down the counterbore's axis.
    run(&mut s, "solid.hole", json!({"position": [15.0, 15.0, 6.0], "diameter": 1.5, "type": "simple"}));
    // The counterbore round it: a floor 1.2 mm down, which is the ground the neck must stop on.
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [15.0, 15.0, 6.0],
            "diameter": 1.5, "type": "counterbore",
            "cb_diameter": 8.3, "cb_depth": 1.2
        }),
    );
    // And the chamfer on the counterbore's mouth: a cone the design draws, so the mouth is a
    // countersink and the cylinder standing under it is read as its neck.
    run(
        &mut s,
        "solid.hole",
        json!({
            "position": [15.0, 15.0, 6.0], "diameter": 8.3, "depth": 0.1,
            "type": "countersink", "cs_diameter": 8.5, "cs_angle": 90.0
        }),
    );
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // A blank standing 0.5 mm proud of the part's own top face.
    job_over_stock(&mut s, rack(true), [30.0, 30.0, 6.5], true);
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "allow_degenerate": true}));
    let necks = rows_cutting(&plan, "Ø8.3");
    assert_eq!(necks.len(), 1, "the countersink's bore is one row: {plan}");
    // **The mechanism is asserted too**, or a plan that simply dropped countersink support would
    // read the same: the chamfer row is replaced by a refusal that names the floor it would cut.
    let refusals: Vec<_> = plan["skipped"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|k| k["why"].as_str().is_some_and(|w| w.contains("opens inside a recess")))
        .collect();
    assert_eq!(
        refusals.len(),
        1,
        "the countersink row is refused for the recess floor under it, not quietly dropped: {plan}"
    );
    if std::env::var("SC_CAM_SHOW_REFUSAL").is_ok() {
        eprintln!("\n--- refusal verbatim ---\n{}\n--- end ---", refusals[0]["why"].as_str().unwrap_or(""));
    }

    let depth = necks[0]["depth"].as_f64().expect("a depth");
    assert!(
        depth < 2.5,
        "the row stops on the counterbore's floor, 1.7 mm down the 6.5 mm blank, never at the
blank's underside: {plan}"
    );
    assert!(depth > 1.1, "and it does reach that floor: {plan}");

    // And the check agrees about the whole mouth: neither the bore below the neck nor the chamfer
    // orbit above it cuts into the ground the design keeps (t_1476cc81). This mouth has two floors
    // — the face's mouth ring and the counterbore's floor standing under the cone — and the orbit
    // above is priced against the second one before it is allowed to exist: laying a 90° flank
    // across the whole lip would put its tip below that floor, so the row is refused by name
    // rather than planned to dive through it.
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.verify", json!({"limit": 426612}));
    let gouged = check["checked"]["gouge_cells"].as_u64().unwrap_or(u64::MAX);
    assert_eq!(
        gouged,
        0,
        "nothing this plan cuts lies under the ground the design keeps: {}",
        serde_json::to_string(&check).expect("json")
    );
}

#[test]
fn wave12_countersink_drill_and_orbit_credit_their_own_mouth() {
    for wide in [false, true] {
        let mut s = if wide { plate_with_a_six_mouth() } else { plate_with_a_countersink() };
        if wide {
            job_over_stock(&mut s, rack_with(library_chamfer_bit()), [40., 30., 2.], false);
        } else {
            job(&mut s, rack(true));
        }
        let plan = run(&mut s, "cam.plan", json!({"auto_load":false}));
        let counters = |a: &Value| a.as_array().unwrap().iter().filter(|f| f["kind"] == "countersink").count();
        assert_eq!(counters(&plan["required_features"]), 1);
        assert_eq!(counters(&plan["unmachined_features"]), 0, "{wide} {:?}", plan["unmachined_features"]);
        run(&mut s, "cam.plan.accept", json!({}));
        let job = s.cam.as_ref().unwrap();
        let checked = crate::cmd::cam_access::report(&s, job, &job.setup.operations, true);
        assert!(!checked.unmachined_features.iter().any(|f| f.kind == "countersink"), "{wide} {:?}", checked.unmachined_features);
    }
}
