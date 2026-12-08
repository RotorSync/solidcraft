//! Tests for the machine profile: the data a job is planned against, the commands that read and
//! choose it, and the refusals it makes.
//!
//! Every refusal is checked for the *field* it names, not only for failing: the point of the
//! profile is that a caller is told which of the machine's numbers the job broke.

use serde_json::{json, Value};

use crate::machine::{self, Firmware};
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

/// A 100 x 60 x 10 box, selected whole: a job comes from its top face, over a stock of
/// 105.175 x 65.175 x 10.5 mm.
fn boxed() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

fn job(s: &mut Session) -> Value {
    run(s, "cam.job", json!({}))
}

#[test]
fn the_build_ships_the_carvera_on_both_firmwares_and_says_which_is_active() {
    let mut s = Session::default();
    let list = run(&mut s, "machine.list", json!({}));
    let ids: Vec<&str> = list["machines"].as_array().expect("machines").iter().map(|m| m["id"].as_str().unwrap_or("")).collect();
    assert_eq!(ids, ["carvera_c1", "carvera_c1_stock"], "{list}");
    assert_eq!(list["active"], "carvera_c1", "the default machine is Austin's own: {list}");

    let community = &list["machines"][0];
    assert_eq!(community["firmware"], "community");
    assert_eq!(community["model"], "Makera Carvera C1");
    assert_eq!(community["envelope"], json!([360.0, 240.0, 140.0]));
    // 135, not the marketed 140: the firmware's soft limit is what a job is held to.
    assert_eq!(community["z_check"], 135.0);
    assert_eq!(community["spindle_rpm"], json!([1000.0, 15000.0]));
    assert_eq!(community["max_shank_dia"], 8.0);
    assert_eq!(community["atc_slots"], 6);
    assert_eq!(community["max_feed_xy"], 3000.0);
    assert_eq!(community["active"], true);

    let stock = &list["machines"][1];
    assert_eq!(stock["firmware"], "stock");
    assert_eq!(stock["active"], false);
}

#[test]
fn a_profile_carries_the_numbers_and_says_which_ones_nobody_publishes() {
    let mut s = Session::default();
    let get = run(&mut s, "machine.get", json!({}));
    assert_eq!(get["active"], true, "{get}");
    let machine = &get["machine"];

    // The planner's two numbers are published — from the firmware's own configuration, not from
    // a dump of this machine's card — because the cycle-time model cannot say how long a program
    // runs without them. Everything the profile still does not know stays null.
    assert_eq!(machine["feeds"]["acceleration_xyz"], 150.0, "the firmware's `acceleration 150`: {machine}");
    assert_eq!(machine["feeds"]["junction_deviation_mm"], 0.01, "the firmware's `junction_deviation 0.01`: {machine}");
    assert!(machine["feeds"]["acceleration_a"].is_null());
    let source = machine["feeds"]["planner_source"].as_str().expect("where the two numbers came from");
    assert!(source.contains("config2.default") && source.contains("acceleration 150"), "{source}");
    // The only config dump found is a Carvera Air file, so the C1 has no Z rate of its own.
    assert!(machine["feeds"]["max_feed_z"].is_null());
    assert_eq!(machine["feeds"]["max_feed_xy"], 3000.0, "Makera's own post clamp");
    assert_eq!(machine["feeds"]["max_rapid"], 3000.0);

    // Naming what is unknown is part of the profile, not a comment: it is what `machine.get`
    // reports, so a UI can show it and nobody reads a null as a zero.
    let unknowns = machine["unknowns"].as_object().expect("unknowns");
    for field in ["feeds.acceleration_a", "feeds.max_feed_z", "spindle.torque_curve"] {
        assert!(unknowns.contains_key(field), "{field} is not named in the unknowns: {unknowns:?}");
    }
    // And a number the profile now publishes is not still called unknown.
    for field in ["feeds.acceleration_xyz", "feeds.junction_deviation_mm"] {
        assert!(!unknowns.contains_key(field), "{field} is published, so it is not unknown: {unknowns:?}");
    }

    // No G43 anywhere: a tool length is probed.
    assert_eq!(machine["tool_length"]["mode"], "probe");
    assert_eq!(machine["tool_length"]["g43"], false);

    // Makera's own quick-change collets, S1..S6, not ER11 — and the 8 mm one is S6.
    assert_eq!(machine["spindle"]["tool_holder"], "makera_quick_change");
    let collets = machine["spindle"]["collets"].as_array().expect("collets");
    assert_eq!(collets.len(), 6);
    assert_eq!(collets[1]["index"], 2);
    assert_eq!(collets[1]["dia"], 3.175, "1/8 in");
    assert_eq!(collets[5]["dia"], 8.0);

    // The firmware's own facts: six rack pockets, the probe dock at T0, the empty spindle at T-1.
    assert_eq!(machine["atc"]["slots"], 6);
    assert_eq!(machine["atc"]["probe_slot"], 0);
    assert_eq!(machine["atc"]["empty_slot"], -1);
    assert_eq!(machine["atc"]["max_tool_number"], 1000000, "Community lifts the ceiling");
}

#[test]
fn a_profile_this_build_does_not_have_is_refused_naming_the_ones_it_does() {
    let mut s = Session::default();
    let why = error(&mut s, "machine.get", json!({"profile": "carvera_air"}));
    assert!(why.contains("carvera_air"), "{why}");
    assert!(why.contains("carvera_c1"), "and lists what it has: {why}");
    assert!(why.contains("carvera_c1_stock"), "{why}");
    assert!(error(&mut s, "machine.set", json!({"profile": "nope"})).contains("carvera_c1"));
}

#[test]
fn every_reply_from_the_job_commands_carries_the_active_machine() {
    let mut s = Session::default();
    let before = job(&mut s);
    assert!(before["job"].is_null(), "{before}");
    assert_eq!(before["machine"]["id"], "carvera_c1", "the profile is reported with no job too: {before}");

    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let created = run(&mut s, "cam.job.create", json!({}));
    assert_eq!(created["machine"]["id"], "carvera_c1");
    assert_eq!(created["machine"]["envelope"]["z_check"], 135.0);
    // The job's tool is a pocket in the machine's ATC, held by a collet the firmware can change.
    assert_eq!(created["job"]["tool"]["number"], 1);
    assert_eq!(created["job"]["tool"]["shank"], 3.175);
    assert_eq!(created["job"]["tool"]["collet"], 2, "S2, the 1/8 in collet: {created}");
    assert_eq!(cam_job_machine(&mut s), "carvera_c1");
}

fn cam_job_machine(s: &mut Session) -> String {
    job(s)["machine"]["id"].as_str().unwrap_or("").to_string()
}

#[test]
fn a_shank_no_collet_holds_is_refused_naming_the_collets() {
    let mut s = boxed();
    // 5 mm is between the 4 mm and 6 mm collets: nothing on this machine grips it, and the
    // firmware would say nothing until the tool spun in the holder.
    let why = error(&mut s, "cam.job.create", json!({"tool_diameter": 5.0}));
    assert!(why.contains("spindle.collets"), "names the field: {why}");
    assert!(why.contains("S1 3.000 mm"), "and the collets it does have: {why}");
    assert!(s.cam.is_none(), "no job was left behind");
}

#[test]
fn a_shank_wider_than_the_holder_is_refused_naming_the_max_shank() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({"tool_diameter": 10.0}));
    assert!(why.contains("spindle.max_shank_dia"), "names the field: {why}");
    assert!(why.contains("8.0 mm"), "and the limit: {why}");
}

#[test]
fn a_thin_cutter_on_a_one_eighth_shank_is_accepted() {
    let mut s = boxed();
    // A 1 mm cutter on a 1/8 in shank: the cutter's own diameter is no collet bore, but the
    // shank is, which is why the two are separate numbers.
    let view = run(&mut s, "cam.job.create", json!({"tool_diameter": 1.0, "shank": 3.175}));
    assert_eq!(view["job"]["tool"]["diameter"], 1.0);
    assert_eq!(view["job"]["tool"]["shank"], 3.175);
    assert_eq!(view["job"]["tool"]["collet"], 2);
}

#[test]
fn the_eight_millimetre_collet_is_accepted_and_the_dropped_change_is_reported() {
    // S6 exists and holds an 8 mm shank, so the job is allowed — but Community 2.2.0c clamps `S`
    // to 1..5 on the `M6` path, so the change the post asks for is dropped by the firmware. A job
    // that would run with last job's collet says so instead of finding out at the spindle.
    let mut s = boxed();
    let view = run(&mut s, "cam.job.create", json!({"tool_diameter": 8.0}));
    assert_eq!(view["job"]["tool"]["shank"], 8.0);
    assert!(view["job"]["tool"]["collet"].is_null(), "S6 cannot be asked for: {view}");
    let warnings: Vec<&str> = view["job"]["warnings"].as_array().expect("warnings").iter().filter_map(|w| w.as_str()).collect();
    assert!(
        warnings.iter().any(|w| w.contains("S6") && w.contains("dropped")),
        "the dropped collet change is reported: {warnings:?}"
    );
}

#[test]
fn a_stock_taller_than_the_z_travel_is_refused() {
    // A 140 mm tall part with 0.5 mm of facing allowance is 140.5 mm of stock; a 135 mm travel
    // cannot reach the top of it, let alone cut the bottom.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 140}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let why = error(&mut s, "cam.job.create", json!({}));
    assert!(why.contains("envelope.z_check"), "names the field: {why}");
    assert!(why.contains("135"), "{why}");
    assert!(why.contains("140.5"), "and the stock it could not fit: {why}");
}

#[test]
fn a_feed_above_the_clamp_is_refused_rather_than_clipped() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({"feed": 4000}));
    assert!(why.contains("feeds.max_feed_xy"), "names the field: {why}");
    assert!(why.contains("3000"), "and the clamp: {why}");
    // The plunge has no published Z rate on a C1, so the feed clamp holds it too.
    let why = error(&mut s, "cam.job.create", json!({"plunge": 4000}));
    assert!(why.contains("feeds.max_feed_xy"), "{why}");
    // At the clamp it is fine, and so is Makera's own 3000 mm/min rapid.
    let view = run(&mut s, "cam.job.create", json!({"feed": 3000, "plunge": 1000}));
    assert_eq!(view["job"]["tool"]["feed"], 3000.0);
}

#[test]
fn a_spindle_speed_outside_the_spindle_is_refused() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({"rpm": 24000}));
    assert!(why.contains("spindle.max_rpm"), "{why}");
    let why = error(&mut s, "cam.job.create", json!({"rpm": 400}));
    assert!(why.contains("spindle.min_rpm"), "below the floor the firmware would raise it silently: {why}");
}

#[test]
fn a_cut_deeper_than_the_stock_is_refused_naming_the_stock() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 12}));
    assert!(why.contains("stock.size[2]"), "names the field: {why}");
    assert!(job(&mut s)["job"]["operations"].as_array().map(Vec::len) == Some(0), "no operation was added");
}

#[test]
fn a_cut_past_the_z_travel_is_refused_naming_the_envelope() {
    let mut s = boxed();
    // A stock 134 mm tall fits the travel; a floor 135.5 mm below its top does not.
    run(&mut s, "cam.job.create", json!({"stock": [100.0, 60.0, 134.0]}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 135.5}));
    assert!(why.contains("envelope.z_check"), "names the field: {why}");
    assert!(why.contains("135"), "{why}");
}

#[test]
fn stock_firmware_refuses_a_tool_the_rack_does_not_have_and_community_calls_it_manual() {
    // Community: T7 is a manual change, so the job is accepted and says so.
    let mut s = boxed();
    let welcoming = run(&mut s, "cam.job.create", json!({"tool_number": 7}));
    assert_eq!(welcoming["job"]["tool"]["number"], 7);
    let warnings: Vec<&str> = welcoming["job"]["warnings"].as_array().expect("warnings").iter().filter_map(|w| w.as_str()).collect();
    assert!(warnings.iter().any(|w| w.contains("manual change")), "{warnings:?}");

    // Stock firmware: the same job ALARMs the machine, so it is refused here instead.
    let mut s = boxed();
    run(&mut s, "machine.set", json!({"profile": "carvera_c1_stock"}));
    let why = error(&mut s, "cam.job.create", json!({"tool_number": 7}));
    assert!(why.contains("atc.slots"), "names the field: {why}");
    assert!(why.contains("Invalid tool"), "and what the machine would say: {why}");
}

#[test]
fn the_probe_dock_is_not_a_cutter() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({"tool_number": 0}));
    assert!(why.contains("atc.probe_slot"), "names the field: {why}");
    assert!(why.contains("probe"), "{why}");
}

#[test]
fn switching_to_a_machine_the_job_cannot_run_on_is_refused_and_keeps_the_job() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_number": 7}));
    let why = error(&mut s, "machine.set", json!({"profile": "carvera_c1_stock"}));
    assert!(why.contains("atc.slots"), "names the field the job breaks: {why}");
    // Nothing was thrown away, and nothing changed.
    assert_eq!(cam_job_machine(&mut s), "carvera_c1");
    assert_eq!(job(&mut s)["job"]["tool"]["number"], 7);
}

#[test]
fn switching_machines_re_points_the_job_and_the_collet_disappears_on_stock_firmware() {
    let mut s = boxed();
    let created = run(&mut s, "cam.job.create", json!({}));
    assert_eq!(created["job"]["tool"]["collet"], 2, "Community firmware can change to S2");

    let set = run(&mut s, "machine.set", json!({"profile": "carvera_c1_stock"}));
    assert_eq!(set["changed"], true);
    assert_eq!(set["job_kept"], true);
    assert_eq!(set["machine"]["firmware"], "stock");
    assert_eq!(set["machine"]["atc"]["max_tool_number"], 6);

    let after = job(&mut s);
    assert_eq!(after["machine"]["id"], "carvera_c1_stock");
    // Stock firmware's M6 has no S operand at all, so the machine has no collet change to make.
    assert!(after["job"]["tool"]["collet"].is_null(), "{after}");
    assert!(set["machine"]["atc"]["operands"]["s"].as_bool() == Some(false));

    // And a profile switch is not a mistake when repeated: nothing changes the second time.
    let again = run(&mut s, "machine.set", json!({"profile": "carvera_c1_stock"}));
    assert_eq!(again["changed"], false);
}

#[test]
fn a_job_planned_for_one_machine_stays_on_it_when_another_is_chosen_next_time() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"machine": "carvera_c1_stock"}));
    assert_eq!(cam_job_machine(&mut s), "carvera_c1_stock");
    // The next job is planned for the same machine unless it names one.
    let mut fresh = boxed();
    run(&mut fresh, "machine.set", json!({"profile": "carvera_c1_stock"}));
    let view = run(&mut fresh, "cam.job.create", json!({}));
    assert_eq!(view["machine"]["id"], "carvera_c1_stock");
}

#[test]
fn the_post_is_configured_from_the_profile_the_job_has() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2}));
    let dir = std::env::temp_dir().join(format!("solidcraft-machine-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let out = dir.join("profile.nc");
    let path = out.to_string_lossy().to_string();
    // Forced: the fixture pockets a solid box, which `cam.verify` rightly calls a gouge. What this
    // test asserts is the post's dialect for the job's profile, not whether the cut is safe.
    let written = run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    assert!(written["lines"].as_u64().unwrap_or(0) > 5, "{written}");
    let text = std::fs::read_to_string(&out).expect("the program was written");
    // The Carvera dialect, as the profile's `post` says.
    assert!(text.contains("G21 G90 G94 G17"), "{text}");
    assert!(text.contains("M6 T1"), "the job's pocket is the T word: {text}");
    assert!(!text.contains("G43"), "a tool length is probed, never G43: {text}");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn the_collet_table_the_post_is_given_is_the_profiles() {
    // The post is configured, not guessed: the S indices come from the profile's collets, and
    // the ceiling from the firmware that clamps them. S4 is the 6 mm collet; S6 (8 mm) is
    // present in the table but above the ceiling, so the post will not write it.
    let community = machine::profile("carvera_c1").expect("the community profile");
    let post = crate::cmd::cam::post_for(&community);
    assert_eq!(post.machine.collet_for(6.0), Some(4));
    assert_eq!(post.machine.collet_for(3.175), Some(2));
    assert_eq!(post.machine.collet_for(8.0), None, "2.2.0c clamps S to 1..=5");
    assert_eq!(post.machine.collets.len(), 6);

    // Stock firmware has no `S` operand at all, so its post is given no table and writes the
    // bare `M6 T<n>` every machine-proven file contains.
    let stock = machine::profile("carvera_c1_stock").expect("the stock profile");
    let post = crate::cmd::cam::post_for(&stock);
    assert!(post.machine.collets.is_empty());
    assert_eq!(post.machine.collet_for(3.175), None);
}

#[test]
fn the_two_profiles_differ_only_where_the_firmware_does() {
    let community = machine::profile("carvera_c1").expect("the community profile");
    let stock = machine::profile("carvera_c1_stock").expect("the stock profile");
    assert_eq!(community.firmware, Firmware::Community);
    assert_eq!(stock.firmware, Firmware::Stock);
    // The machine is the same; the firmware is not.
    assert_eq!(community.envelope, stock.envelope);
    assert_eq!(community.spindle, stock.spindle);
    // The feed numbers are the machine's, so they are equal — including the planner's two, which
    // are the same published `config2.default` on both. Their *provenance* is not: the two files
    // name the branch each number was read from, so the whole `Feeds` is compared field by field
    // rather than as a struct.
    assert_eq!(community.feeds.max_feed_xy, stock.feeds.max_feed_xy);
    assert_eq!(community.feeds.max_feed_z, stock.feeds.max_feed_z);
    assert_eq!(community.feeds.max_rapid, stock.feeds.max_rapid);
    assert_eq!(community.feeds.default_feed, stock.feeds.default_feed);
    assert_eq!(community.feeds.default_rapid, stock.feeds.default_rapid);
    assert_eq!(community.feeds.acceleration_xyz, stock.feeds.acceleration_xyz);
    assert_eq!(community.feeds.junction_deviation_mm, stock.feeds.junction_deviation_mm);
    assert_eq!(community.feeds.acceleration_a, stock.feeds.acceleration_a);
    for feeds in [&community.feeds, &stock.feeds] {
        assert!(feeds.planner_source.contains("config2.default"), "both name the file the planner's numbers came from: {feeds:?}");
    }
    assert_eq!(community.atc.slots, stock.atc.slots);
    assert_ne!(community.atc.max_tool_number, stock.atc.max_tool_number);
    assert_ne!(community.atc.operands, stock.atc.operands);
    assert!(!stock.atc.operands.c);
    assert_eq!(stock.atc.collet_change_max_index, 0);
    assert!(community.tool_length.calibrate.is_some());
    assert!(stock.tool_length.calibrate.is_none());
    // Both carry the same envelope and the same six pockets, so the difference a test sees is
    // the firmware's and nothing else.
    assert_eq!(community.atc.slots, 6);
}

#[test]
fn a_profile_that_contradicts_itself_is_not_shipped() {
    // The built-in profiles are checked when they are read: a collet table whose widest bore is
    // not the stated maximum shank, or an `S` operand the firmware does not have, cannot ship.
    for p in machine::catalogue().expect("the built-in profiles read") {
        assert_eq!(p.problem(), None, "{} is not usable", p.id);
    }
    let mut broken = machine::profile("carvera_c1").expect("the community profile");
    broken.spindle.max_shank_dia = 12.0;
    assert!(broken.problem().is_some(), "a 12 mm shank with 8 mm collets is a contradiction");
}

/// **A holder section's word leads with the size its own shape sweeps.**
///
/// The card: the C1's head section swept `half: [53, 83]` — 106 × 166 mm — and said `the 84.8 ×
/// 130 mm spindle head`, the casting's own size, which is the number the clearance line prints for
/// the box. An operator read 84.8 × 130 beside a drawing and a check that were 106 × 166.
///
/// The half-sizes are not the error. 106 × 166 is the union of the measured 84.84 × 130 mm block
/// over the four placements the unverified assembly transform leaves open — `max(|−53|, |31.84|)`
/// and `max(|−47|, |83|)` about the axis — and a symmetric box cannot under-report a collision,
/// which the off-axis box would the day the transform mirrors. The word can be exact where the box
/// cannot, so it names the box it sweeps and the head inside it.
///
/// This holds every built-in profile to that rule: the size a section's word prints first is the
/// size its shape sweeps, to the tenth of a millimetre the word shows.
#[test]
fn a_holder_sections_word_leads_with_the_size_its_shape_sweeps() {
    use crate::cmd::cam_keepout::SectionShape;
    // The sizes a word leads with: `the Ø16.6 mm collet collar` → [16.6], `the 41.6 × 41.8 mm
    // cartridge boss` → [41.6, 41.8], `the 106 × 166 mm …` → [106, 166]. The `mm` ends the size
    // the word leads with; anything after it is the section's own prose.
    fn leading_sizes(word: &str) -> Vec<f64> {
        let text = word.trim().strip_prefix("the ").unwrap_or(word.trim());
        let text = text.strip_prefix('Ø').unwrap_or(text);
        let mut out = Vec::new();
        for token in text.split_whitespace() {
            if token == "×" {
                continue;
            }
            if token == "mm" {
                break;
            }
            match token.parse::<f64>() {
                Ok(mm) => out.push(mm),
                Err(_) => break,
            }
        }
        out
    }
    for p in machine::catalogue().expect("the built-in profiles read") {
        let Some(holder) = p.spindle.holder.as_ref() else { continue };
        for (i, s) in holder.sections.iter().enumerate() {
            let swept: Vec<f64> = match s.shape() {
                SectionShape::Disc { radius } => vec![radius * 2.0],
                SectionShape::Rect { half, .. } => vec![half[0] * 2.0, half[1] * 2.0],
            };
            let printed = leading_sizes(&s.word);
            assert!(
                !printed.is_empty(),
                "{} section {i} prints no size, so its word cannot be checked against its shape: {:?}",
                p.id,
                s.word
            );
            for (k, mm) in swept.iter().enumerate() {
                let said = printed.get(k).copied().unwrap_or_else(|| {
                    panic!("{} section {i} sweeps {} sizes and its word prints {}: {:?}", p.id, swept.len(), printed.len(), s.word)
                });
                assert!(
                    (said - mm).abs() <= 0.06,
                    "{} section {i} sweeps {mm:.2} mm and its word says {said} mm: {:?}",
                    p.id,
                    s.word
                );
            }
        }
    }
    // The head specifically, in both C1 profiles: the box it sweeps leads, the casting inside it
    // is said after, and the two machines keep one text for the nose.
    for id in ["carvera_c1", "carvera_c1_stock"] {
        let p = machine::profile(id).expect("the C1 profile");
        let head = p.spindle.holder.as_ref().expect("the measured holder").sections.last().expect("the head section");
        assert_eq!(head.half, Some([53.0, 83.0]), "{id}: the box the check sweeps");
        assert!(head.word.contains("106 × 166"), "{id}: {:?}", head.word);
        assert!(head.word.contains("84.8 × 130"), "{id}: the head inside it is still named: {:?}", head.word);
    }
}

/// **The profile carries the size the picture draws as well as the box the check sweeps.**
///
/// The sweep's box may only over-report a collision, so it is the union of the head's four open
/// placements: 106 × 166 mm. A viewport drawing that box beside a 41.6 mm cartridge is drawing a
/// machine nobody has — so the profile states the STEP body's own block too, `drawn`, and the
/// viewport draws it. The two are the same machine: what is drawn reaches exactly the envelope the
/// sweep walks about the axis, and a drawn body that poked outside it is a contradiction the
/// profile refuses by name.
#[test]
fn the_heads_drawn_body_is_the_step_block_inside_the_envelope_the_check_sweeps() {
    for id in ["carvera_c1", "carvera_c1_stock"] {
        let p = machine::profile(id).expect("the C1 profile");
        assert!(p.problem().is_none(), "{id}: a contradictory profile: {:?}", p.problem());
        let head = p
            .spindle
            .holder
            .as_ref()
            .expect("the measured holder")
            .sections
            .last()
            .expect("the head section");
        let drawn = head.drawn.as_ref().unwrap_or_else(|| panic!("{id}: the head carries no drawn body"));
        assert_eq!(drawn.half, [42.42, 65.0], "{id}: half of the STEP body's 84.84 × 130 mm block");
        assert_eq!(drawn.centre, Some([-10.58, 18.0]), "{id}: the axis sits off its centre, as the body measures");
        assert_eq!(drawn.reach(), [53.0, 83.0], "{id}: as far as the envelope the check sweeps, and no farther");
        assert!(
            drawn.word.as_deref().is_some_and(|w| w.contains("84.84 × 130")),
            "{id}: the drawing names its own size: {:?}",
            drawn.word
        );
    }

    // Bigger than its own envelope is refused, with both numbers: the picture may be smaller than
    // the sweep, never larger.
    let mut p = machine::profile("carvera_c1").expect("the C1 profile");
    let head = p.spindle.holder.as_mut().expect("the measured holder").sections.last_mut().expect("the head section");
    head.drawn = Some(crate::machine::HolderDrawn { half: [60.0, 65.0], centre: None, word: None });
    let why = p.problem().expect("a body wider than the envelope it is swept by");
    assert!(why.contains("picture cannot be bigger than the sweep"), "{why}");
    assert!(why.contains("120.00") && why.contains("106.00"), "both widths, in mm: {why}");
}
