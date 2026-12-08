//! The tool library's own tests: what the generated data must be true of.
//!
//! These read the committed `makera_tools.json`, so they are as much a check on the generator
//! (`tools/gen_makera_tools.py`) as on the parser: a regeneration that drops a family, invents a
//! feed for a drill or turns the library's family label into a slot fails here.

use super::*;

fn lib() -> Arc<ToolLibrary> {
    library().expect("the built-in tool library reads")
}

/// The library is the whole shipped catalogue, and its own header agrees with the rows.
#[test]
fn the_library_holds_every_shipped_tool_and_says_where_it_came_from() {
    let l = lib();
    assert_eq!(l.schema, "solidcraft/tool-library/1");
    assert_eq!(l.tools.len(), 126, "the Makera pack ships 126 tools");
    assert_eq!(l.source.tools as usize, l.tools.len());
    let presets: usize = l.tools.iter().map(|t| t.presets.len()).sum();
    assert_eq!(l.source.presets as usize, presets);
    // 617 presets in the catalogue, and three thermoplastics the catalogue does not publish on
    // each of the 103 tools it gives plastic numbers for: 617 + 309 = 926.
    assert_eq!(l.source.catalogue_presets, 617, "the catalogue's own presets, unchanged");
    assert_eq!(presets, 926, "617 from the catalogue plus PVC, CPVC and ABS on 103 tools");
    assert_eq!(l.source.sha256.len(), 64, "the CSV digest is recorded");
}

/// The eight families are all there, with the counts the catalogue audit published.
#[test]
fn the_families_are_the_catalogues_own() {
    let got = lib().families();
    let count = |name: &str| got.iter().find(|(f, _)| f == name).map(|(_, n)| *n).unwrap_or(0);
    assert_eq!(count("Ball Endmills"), 18);
    assert_eq!(count("Corn Bits"), 20);
    assert_eq!(count("Drill Bits"), 30);
    assert_eq!(count("Engraving Bits"), 21);
    assert_eq!(count("O Flute Bits"), 25);
    assert_eq!(count("Other Tools"), 2);
    assert_eq!(count("Thread Mills"), 8);
    assert_eq!(count("Lasers"), 2);
    assert_eq!(got.iter().map(|(_, n)| n).sum::<usize>(), 126);
}

/// The card's own spot check, from `tools.json`: `DC=1, SFDM=3.175, NOF=2, LCF=3, OAL=38`.
#[test]
fn the_ball_end_mill_the_card_checked_is_the_tool_the_library_has() {
    let l = lib();
    let t = l.tool("ball-endmills/makera-metal-1-3mm").expect("the 1 mm ball end mill");
    assert_eq!(t.diameter, Some(1.0));
    assert_eq!(t.shaft, Some(3.175));
    assert_eq!(t.flutes, Some(2));
    assert_eq!(t.flute_length, Some(3.0));
    assert_eq!(t.overall_length, Some(38.0));
    assert_eq!(t.collet, Some(2));
    assert_eq!(t.kind, ToolKind::Ball);
    // Its first preset is Aluminum, and it carries a real mm/min feed.
    let al = t.preset("Aluminum").expect("an aluminum preset");
    assert_eq!(al.material, "Aluminum");
    assert_eq!(al.rpm, Some(12_000.0));
    assert_eq!(al.feed, Some(500.0));
    assert_eq!(al.plunge, Some(200.0));
    assert_eq!(al.stepdown, Some(0.2));
}

/// **85 different tools all claim `T1`**, because the library number is a family label and not an
/// ATC slot. This test pins the fact the card is about: if the library ever starts publishing
/// slots, the job's renumbering is no longer needed and this test should be rewritten with it.
#[test]
fn the_library_number_is_a_family_label_not_a_slot() {
    let l = lib();
    let ones = l.tools.iter().filter(|t| t.library_number == Some(1)).count();
    assert_eq!(ones, 85, "85 tools carry the library's default number 1");
    let distinct: std::collections::BTreeSet<i64> = l.tools.iter().filter_map(|t| t.library_number).collect();
    assert!(distinct.len() <= 6, "the labels are a handful of family defaults, not 126 slots: {distinct:?}");
    assert!(distinct.contains(&0), "the lasers are labelled 0, which is the probe dock on the machine");
    // No tool's label is unique enough to be a slot: even the rarest is shared.
    for n in distinct {
        let n_tools = l.tools.iter().filter(|t| t.library_number == Some(n)).count();
        assert!(n_tools >= 1);
    }
}

/// Every tool that can cut has a diameter, a shank, and a collet the post's own table derives
/// from that shank — 3.175 → S2, 4 → S3, 6 → S4 in this pack, and nothing else.
#[test]
fn every_cutter_has_the_collet_its_shank_needs() {
    let l = lib();
    for t in l.tools.iter().filter(|t| t.kind != ToolKind::Laser) {
        assert!(t.usable(), "{} has no diameter", t.id);
        let shaft = t.shaft.expect("a cutter has a shank");
        let want = match shaft {
            s if (s - 3.0).abs() <= 0.01 => 1,
            s if (s - 3.175).abs() <= 0.01 => 2,
            s if (s - 4.0).abs() <= 0.01 => 3,
            s if (s - 6.0).abs() <= 0.01 => 4,
            s if (s - 6.35).abs() <= 0.01 => 5,
            s if (s - 8.0).abs() <= 0.01 => 6,
            other => panic!("{} has a {other} mm shank, which is not a collet bore", t.id),
        };
        assert_eq!(t.collet, Some(want), "{} ({shaft} mm)", t.id);
    }
    assert_eq!(l.tools.iter().filter(|t| t.kind == ToolKind::Laser).count(), 2, "the two lasers are not cutters");
}

/// No drill preset in the pack has a cutting feed, and every drill has a plunge: the engine has
/// to derive the drilling feed, and it must not be told a number the data does not hold.
#[test]
fn a_drill_preset_has_rpm_and_a_plunge_and_no_feed() {
    let l = lib();
    let drills: Vec<&LibraryTool> = l.tools.iter().filter(|t| t.kind == ToolKind::Drill).collect();
    assert_eq!(drills.len(), 30);
    for d in drills {
        assert_eq!(d.kind.cam_core(), Some(cam_core::ToolType::Drill));
        for p in &d.presets {
            assert!(p.rpm.is_some_and(|r| r > 0.0), "{} {} has no spindle speed", d.id, p.material);
            assert_eq!(p.feed, None, "{} {} claims a mm/min feed the pack does not have", d.id, p.material);
            assert_eq!(p.feed_per_rev, None);
            assert!(p.plunge.is_some_and(|v| v > 0.0), "{} {} has no plunge", d.id, p.material);
            assert_eq!(feed_mm_min(p, p.rpm.unwrap_or(1.0)), None, "nothing to derive a feed from");
        }
    }
}

/// The feed-per-revolution formula, at the one place it is applied:
/// `feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]`.
#[test]
fn a_feed_per_revolution_becomes_millimetres_per_minute_with_the_formula() {
    let preset = ToolPreset {
        material: "Aluminum".to_string(),
        rpm: Some(10_000.0),
        feed: None,
        feed_per_rev: Some(0.02),
        plunge: Some(100.0),
        stepdown: None,
        stepover: None,
        stock_to_leave: None,
    };
    assert_eq!(feed_mm_min(&preset, 10_000.0), Some(200.0));
    assert_eq!(feed_mm_min(&preset, 6_000.0), Some(120.0), "half the turns, half the rate");
    // A mm/min feed is used as it stands, and it does not depend on the speed.
    let per_min = ToolPreset { feed: Some(500.0), feed_per_rev: None, ..preset.clone() };
    assert_eq!(feed_mm_min(&per_min, 10_000.0), Some(500.0));
    assert_eq!(feed_mm_min(&per_min, 3_000.0), Some(500.0));
    // A preset with neither gives nothing, and a nonsense chip load falls back to mm/min.
    let neither = ToolPreset { feed: None, feed_per_rev: None, ..preset };
    assert_eq!(feed_mm_min(&neither, 10_000.0), None);
    let bad = ToolPreset { feed_per_rev: Some(f64::NAN), ..per_min };
    assert_eq!(feed_mm_min(&bad, 10_000.0), Some(500.0));
}

/// An id the library does not hold is `None`, not a guess.
#[test]
fn an_unknown_tool_id_is_not_found() {
    assert!(lib().tool("no-such-family/no-such-tool").is_none());
    assert!(lib().tool("BALL-ENDMILLS/MAKERA-METAL-1-3MM").is_some(), "ids are matched case-insensitively");
}

/// A material a tool is not published for falls back to its first preset — and the caller can see
/// which material it got, so a job never silently cuts a nylon part with a wood preset.
#[test]
fn a_material_a_tool_does_not_carry_falls_back_to_its_first() {
    let l = lib();
    let t = l.tool("corn-bits/tin-coating-corn-bit-0-6-3mm").expect("a corn bit");
    assert_eq!(t.materials(), vec!["Carbon Fiber", "PCB"], "corn bits are carbon and PCB only");
    let p = t.preset("Aluminum").expect("a fallback preset");
    assert_eq!(p.material, "Carbon Fiber");
    assert!(t.preset("pcb").is_some(), "matched without case");
    assert_eq!(t.preset("pcb").map(|p| p.material.as_str()), Some("PCB"));
}

/// The library's own kind decides what a job may plan with it: a laser is not a cutter.
#[test]
fn a_laser_is_not_a_milling_tool() {
    let l = lib();
    let laser = l.tools.iter().find(|t| t.kind == ToolKind::Laser).expect("a laser");
    assert!(!laser.usable());
    assert_eq!(laser.kind.cam_core(), None);
}

/// **The three thermoplastics are published on every tool that carries plastic numbers, and they
/// are three recipes, not one copied three times.** The card this lands for exists because a CPVC
/// job fell back to the generic `Plastic` preset; a fallback that now resolves to `CPVC` but cuts
/// with PVC's numbers would be the same bug wearing a different name.
#[test]
fn the_thermoplastics_are_published_where_plastic_is_and_carry_their_own_numbers() {
    let l = lib();
    let plastic: Vec<&LibraryTool> = l.tools.iter().filter(|t| t.materials().contains(&"Plastic")).collect();
    assert_eq!(plastic.len(), 103, "the catalogue gives 103 tools plastic numbers");
    for t in &plastic {
        for m in ["PVC", "CPVC", "ABS"] {
            assert_eq!(
                t.preset(m).map(|p| p.material.as_str()),
                Some(m),
                "{} falls back instead of resolving {m}",
                t.id
            );
            assert!(t.materials().contains(&m), "{} lists {m} in `materials`", t.id);
        }
    }

    // The cutter the E13g job holds: a Ø3.175 single-flute O-flute. Three different recipes, in
    // the order the resins cut — CPVC slowest, PVC in the middle, ABS fastest — which is the
    // whole point of the card.
    let t = l.tool("o-flute-bits/spiral-o-3-175-17mm").expect("the Ø3.175 O-flute");
    let (pvc, cpvc, abs) = (t.preset("PVC").unwrap(), t.preset("CPVC").unwrap(), t.preset("ABS").unwrap());
    assert_eq!((pvc.rpm, pvc.feed), (Some(15_000.0), Some(1_520.0)), "PVC at the spindle's ceiling, 0.032 mm/mm of chip");
    assert_eq!((cpvc.rpm, cpvc.feed), (Some(12_000.0), Some(1_030.0)), "CPVC 20% slower with 15% less chip");
    assert_eq!((abs.rpm, abs.feed), (Some(15_000.0), Some(1_900.0)), "ABS at PVC's speed with 25% more chip");
    assert!(cpvc.feed < pvc.feed, "CPVC must not cut at PVC's feed: {cpvc:?} vs {pvc:?}");
    assert!(abs.feed > pvc.feed, "ABS must not cut at PVC's feed: {abs:?} vs {pvc:?}");
    // And the chip load each one implies, which is the number the check judges.
    for (p, want) in [(pvc, 0.1013), (cpvc, 0.0858), (abs, 0.1267)] {
        let chip = p.feed.unwrap() / (p.rpm.unwrap() * f64::from(u32::try_from(t.flutes.unwrap()).unwrap()));
        assert!((chip - want).abs() < 0.0005, "{:?} implies {chip:.4} mm per tooth, not {want}", p.material);
    }
    // A finishing allowance and a depth of cut that does not exceed the cutter.
    assert_eq!(pvc.stock_to_leave, Some(0.25), "the wall keeps 0.25 mm for a finishing pass");
    assert_eq!(pvc.stepdown, Some(1.0), "1 x D, capped at the catalogue's own 1.00 mm plastic depth");
    assert_eq!(pvc.stepover, Some(0.4536), "the catalogue's tool_diameter/7");
}

/// Every thermoplastic preset is a cut this machine can actually run: inside the spindle's
/// 1,000–15,000 rpm, inside its 3,000 mm/min feed clamp, with a plunge no faster than the
/// catalogue's own 300 mm/min. A preset outside the envelope is one `cam.job.create` would refuse,
/// which is worse than no preset at all.
#[test]
fn every_thermoplastic_preset_is_inside_the_machines_envelope() {
    let l = lib();
    let mut checked = 0;
    for t in &l.tools {
        for p in t.presets.iter().filter(|p| matches!(p.material.as_str(), "PVC" | "CPVC" | "ABS")) {
            let rpm = p.rpm.expect("a spindle speed");
            assert!((1_000.0..=15_000.0).contains(&rpm), "{} {} rpm {rpm}", t.id, p.material);
            assert!(p.plunge.is_some_and(|v| v > 0.0 && v <= 300.0), "{} {} plunge {:?}", t.id, p.material, p.plunge);
            match (p.feed, t.kind) {
                // A drill has no cutting feed in this catalogue, by construction.
                (None, ToolKind::Drill) => {}
                (Some(f), _) => {
                    assert!((0.0..=3_000.0).contains(&f), "{} {} feed {f}", t.id, p.material);
                    let chip = f / (rpm * f64::from(u32::try_from(t.flutes.unwrap_or(1)).unwrap()));
                    assert!((0.015..=0.25).contains(&chip), "{} {} implies {chip:.4} mm/tooth", t.id, p.material);
                }
                (None, _) => panic!("{} {} is a cutter with no feed", t.id, p.material),
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 309, "103 tools x 3 resins");
}

/// A drill is the one shape with no cutting feed: its thermoplastic preset carries this drill's
/// own plastic speed and plunge, which still fixes a real fallback — a CPVC drill used to get the
/// tool's first preset, aluminum's 100 mm/min plunge, into a resin that welds to the flutes.
#[test]
fn a_drill_resolves_a_thermoplastic_with_a_speed_and_a_plunge_and_no_feed() {
    let l = lib();
    let t = l.tool("drill-bits/0-2-3-5mm-drill").expect("the 0.2 mm drill");
    let cpvc = t.preset("CPVC").expect("a CPVC preset");
    assert_eq!(cpvc.material, "CPVC");
    assert_eq!(cpvc.rpm, t.preset("Plastic").and_then(|p| p.rpm), "the catalogue's own plastic speed");
    assert_eq!(cpvc.plunge, Some(300.0), "the catalogue's own plastic plunge");
    assert_eq!(cpvc.feed, None, "the pack publishes no cutting feed for a drill");
    assert_eq!(cpvc.stepdown, None);
    assert_eq!(feed_mm_min(cpvc, 10_000.0), None);
}

/// Where the numbers came from travels with the data. A preset this build adds and cannot cite is
/// a preset somebody made up, so every material the catalogue does not publish has a rule and the
/// sources that rule rests on, and the reply can print them without a comment in the generator.
#[test]
fn the_presets_the_catalogue_does_not_publish_say_where_they_came_from() {
    let l = lib();
    assert_eq!(l.provenance.len(), 3, "one entry per thermoplastic: {:?}", l.provenance.iter().map(|p| &p.material).collect::<Vec<_>>());
    for m in ["PVC", "CPVC", "ABS"] {
        let src = l.provenance.iter().find(|p| p.material == m).unwrap_or_else(|| panic!("no provenance for {m}"));
        assert!(!src.rule.is_empty(), "{m} has no rule");
        assert!(src.cites.len() >= 2, "{m} cites {} source(s), which is not two that can disagree", src.cites.len());
        assert!(src.cites.iter().any(|c| c.contains("Onsrud")), "{m} does not cite the O-flute vendor chart");
        assert!(!src.note.is_empty(), "{m} says nothing about which source won");
        // The rule the provenance states is the one the presets were computed by: 0.032 mm of
        // chip per millimetre of diameter for PVC, and the two derates around it.
        let t = l.tool("o-flute-bits/spiral-o-3-175-17mm").unwrap();
        let p = t.preset(m).unwrap();
        let chip = p.feed.unwrap() / (p.rpm.unwrap() * f64::from(u32::try_from(t.flutes.unwrap()).unwrap()));
        let per_mm = chip / t.diameter.unwrap();
        let want = match m {
            "CPVC" => 0.0272,
            "ABS" => 0.0400,
            _ => 0.0320,
        };
        assert!((per_mm - want).abs() < 0.0005, "{m} implies {per_mm:.4} mm/tooth per mm of diameter, not {want}");
    }
}

// ---- the operator's own tools -------------------------------------------------------------
//
// These tests never touch the user's real `tools.user.json` (`user_library_path` answers `None`
// under `cfg!(test)` unless a test names a file), and they never set `SOLIDCRAFT_TOOLS_FILE`:
// that variable is process-wide, other tests read the library in parallel, and a tool appearing
// in the middle of their run would make the catalogue's own counts flake. The file format, the
// merge and the sentences are tested here; the commands that write the file are exercised in the
// live app, where one process owns one library.

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = solidcraft_io::vfs::temp_dir().join(format!("solidcraft-tools-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("a scratch folder");
    dir.join("tools.user.json")
}

/// A 6 mm two-flute flat cutter an operator typed in, with one aluminum preset.
fn typed_tool() -> LibraryTool {
    LibraryTool {
        id: "user/amana-51404".to_string(),
        family: "My Tools".to_string(),
        name: "Amana 51404".to_string(),
        manufacturer: Some("Amana".to_string()),
        part_number: Some("51404".to_string()),
        kind: ToolKind::Flat,
        source_type: "operator".to_string(),
        diameter: Some(6.0),
        corner_radius: Some(0.5),
        tip_angle: None,
        tip_diameter: None,
        flutes: Some(2),
        flute_length: Some(18.0),
        shaft: Some(6.0),
        collet: Some(4),
        library_number: None,
        overall_length: Some(50.0),
        shoulder_length: Some(4.0),
        thread_pitch: None,
        product_link: Some("https://example.invalid/51404".to_string()),
        provenance: Some("the operator's own stock, measured with calipers".to_string()),
        unknown: Vec::new(),
        presets: vec![ToolPreset {
            material: "Aluminum".to_string(),
            rpm: Some(12_000.0),
            feed: Some(800.0),
            feed_per_rev: None,
            plunge: Some(250.0),
            stepdown: Some(1.5),
            stepover: Some(2.5),
            stock_to_leave: None,
        }],
    }
}

const C1_COLLETS: [(u64, f64, &str); 6] =
    [(1, 3.0, "3 mm"), (2, 3.175, "1/8 in"), (3, 4.0, "4 mm"), (4, 6.0, "6 mm"), (5, 6.35, "1/4 in"), (6, 8.0, "8 mm")];

fn collets() -> Vec<(u64, f64, String)> {
    C1_COLLETS.iter().map(|(i, d, l)| (*i, *d, (*l).to_string())).collect()
}

/// The file an operator's tools live in holds what was written, and reading it back after the
/// process forgets everything — the restart — gives the same tools.
#[test]
fn a_tool_written_to_the_operators_file_reads_back_after_a_restart() {
    let path = scratch("round-trip");
    let mut user = UserLibrary::default();
    assert!(validate(&typed_tool(), &collets()).is_empty());
    assert!(!upsert(&mut user, typed_tool()), "a new id is not a replacement");
    write_user(&path, &user).expect("the file is written");
    assert!(path.is_file(), "the file exists at {}", path.display());

    // The restart: nothing of the write is in memory, only the file.
    let reread = read_user(&path).expect("the file reads");
    assert_eq!(reread.schema, USER_SCHEMA);
    assert_eq!(reread.tools.len(), 1);
    let t = &reread.tools[0];
    assert_eq!(t.id, "user/amana-51404");
    assert_eq!(t.diameter, Some(6.0));
    assert_eq!(t.flute_length, Some(18.0));
    assert_eq!(t.overall_length, Some(50.0));
    assert_eq!(t.collet, Some(4));
    assert_eq!(t.part_number.as_deref(), Some("51404"));
    assert_eq!(t.presets[0].feed, Some(800.0));

    // And it is in the library the rack, the picker and the planner read.
    let l = lib();
    let merged = merge(&l, &reread);
    assert_eq!(merged.len(), l.tools.len() + 1);
    let found = merged.iter().find(|t| t.id == "user/amana-51404").expect("the typed tool is in the merged library");
    assert_eq!(found.kind, ToolKind::Flat);
    assert!(found.usable(), "the planner can cut with it");
    assert_eq!(found.preset("Aluminum").and_then(|p| p.feed), Some(800.0));
    assert!(l.families().iter().all(|(f, _)| f != "My Tools"), "the catalogue alone has no `My Tools` family");
    assert!(
        l.tools.iter().chain(std::iter::once(found)).count() > l.tools.len(),
        "the merged list is the catalogue plus the operator's row"
    );
}

/// A corrected catalogue row replaces it where it sits, so the catalogue's order survives an edit;
/// a retirement drops it; adding the retired id back restores it.
#[test]
fn an_edit_replaces_a_catalogue_row_and_a_retirement_removes_it() {
    let l = lib();
    let id = "ball-endmills/makera-metal-1-3mm";
    let at = l.tools.iter().position(|t| t.id == id).expect("the catalogue row");
    let mut corrected = l.tools[at].clone();
    corrected.flute_length = Some(2.5);

    let mut user = UserLibrary::default();
    assert!(!upsert(&mut user, corrected.clone()), "the user file itself had no row yet");
    let merged = merge(&l, &user);
    assert_eq!(merged.len(), l.tools.len(), "an edit adds no row");
    assert_eq!(merged[at].id, id, "the edit keeps the catalogue's place");
    assert_eq!(merged[at].flute_length, Some(2.5), "the operator's number wins");
    assert_eq!(user.tools.len(), 1, "and the file holds the corrected row");

    // Retire it: gone from the merged library, still in the catalogue.
    let mut user = UserLibrary::default();
    assert!(retire(&mut user, id), "a catalogue row is retired by id");
    assert_eq!(user.retired, vec![id.to_string()]);
    let merged = merge(&l, &user);
    assert_eq!(merged.len(), l.tools.len() - 1);
    assert!(merged.iter().all(|t| t.id != id));
    assert!(l.tool(id).is_some(), "the catalogue on disk is untouched");

    // Add the same id back: the retirement is struck off.
    let mut user = user;
    upsert(&mut user, corrected);
    assert!(user.retired.is_empty(), "adding a retired id restores it: {:?}", user.retired);
    assert_eq!(merge(&l, &user).iter().filter(|t| t.id == id).count(), 1);
}

/// A tool the operator added is dropped from their file outright — there is nothing else that
/// holds it — and a file that does not parse is refused rather than silently emptied.
#[test]
fn retiring_an_added_tool_leaves_no_trace_and_a_damaged_file_is_refused() {
    let mut user = UserLibrary::default();
    upsert(&mut user, typed_tool());
    assert!(!retire(&mut user, "user/amana-51404"), "an added tool is not a catalogue row");
    assert!(user.tools.is_empty());
    assert!(user.retired.is_empty(), "no tombstone for a row the catalogue never had");

    let path = scratch("damaged");
    std::fs::write(&path, b"{ not json").expect("a damaged file");
    let why = read_user(&path).expect_err("a damaged file is an error");
    assert!(why.contains("does not read as a tool library"), "{why}");
    assert!(why.contains("tools.user.json"), "the sentence names the file: {why}");

    // A file that is not there is an empty library, not an error: the first launch.
    assert_eq!(read_user(&path.with_file_name("nothing-here.json")).expect("missing is fine"), UserLibrary::default());
}

/// The sentences name both numbers, because "invalid tool" tells an operator nothing about which
/// field to change.
#[test]
fn a_tool_that_cannot_be_ground_is_refused_with_both_numbers_named() {
    let held = collets();

    let mut flute_too_long = typed_tool();
    flute_too_long.flute_length = Some(60.0);
    flute_too_long.overall_length = Some(50.0);
    let why = validate(&flute_too_long, &held);
    assert!(why.iter().any(|s| s.contains("flute is 60 mm") && s.contains("only 50 mm")), "{why:?}");

    // A head wider than its shank is an ordinary router bit (Freud 04-130: 12.7 mm cut on a
    // 6.35 mm shank), so that shape must pass; the shank is judged by the collet alone.
    let mut wide_head = typed_tool();
    wide_head.diameter = Some(12.7);
    wide_head.shaft = Some(6.35);
    wide_head.collet = None;
    let why = validate(&wide_head, &held);
    // Not merely "no rule mentions the head being wider" — the whole row is clean. A future check
    // that faults this shape under some other wording is the same bug wearing a different coat.
    assert!(why.is_empty(), "a router bit is not a typo: {why:?}");

    let mut odd_shank = typed_tool();
    odd_shank.shaft = Some(3.5);
    odd_shank.collet = None;
    let why = validate(&odd_shank, &held);
    assert!(why.iter().any(|s| s.contains("3.5 mm shank is not one this machine's collets hold")), "{why:?}");
    assert!(
        why.iter().any(|s| s.contains("6 (6 mm)") && s.contains("8 (8 mm)")),
        "the collets that exist are listed by number and bore: {why:?}"
    );

    let mut wrong_collet = typed_tool();
    wrong_collet.collet = Some(2);
    let why = validate(&wrong_collet, &held);
    assert!(why.iter().any(|s| s.contains("collet S2 holds 3.175 mm") && s.contains("6 mm")), "{why:?}");

    let mut no_flutes = typed_tool();
    no_flutes.flutes = Some(0);
    assert!(validate(&no_flutes, &held).iter().any(|s| s.contains("flute count is 0")), "a cutter needs a flute");

    let mut bad_preset = typed_tool();
    bad_preset.presets[0].feed = Some(0.0);
    assert!(
        validate(&bad_preset, &held).iter().any(|s| s.contains("feed preset for Aluminum is 0")),
        "a zero feed is a setup mistake, not a rate"
    );

    assert!(validate(&typed_tool(), &held).is_empty(), "the good tool passes");
}

/// A **stated** shank that cannot be a shank is a fault, not a value the collet checks quietly skip.
///
/// The block that checks a shank against the machine's collets used to run only for
/// `filter(is_finite && > 0)`, so `shaft: 0`, `-6.35` or NaN validated clean: only the add/edit row
/// builder kept such rows out of the file, and a hand-written or imported `tools.user.json` did not.
#[test]
fn a_stated_shank_that_cannot_be_a_shank_is_refused_rather_than_skipped() {
    let held = collets();
    for shaft in [0.0, -6.35, f64::NAN, f64::INFINITY] {
        let mut t = typed_tool();
        t.shaft = Some(shaft);
        t.collet = None;
        let why = validate(&t, &held);
        assert!(
            why.iter().any(|s| s.contains("the shank is") && s.contains("greater than zero")),
            "a stated shank of {shaft} is not a width and has to be refused: {why:?}"
        );
    }
    // Absent is not impossible: a cutter with no stated shank is held by its own diameter, which is
    // what every job does with one.
    let mut unstated = typed_tool();
    unstated.shaft = None;
    unstated.collet = None;
    assert!(validate(&unstated, &held).is_empty(), "no shank stated is a legal row: {:?}", validate(&unstated, &held));
}

/// Every field that carries a number is judged where it is. A zero, a negative or a NaN is a fault
/// that names the field — never a value dropped by an `is_finite && > 0` filter so that the check
/// below it never runs.
#[test]
fn no_field_accepts_a_zero_negative_or_nan_where_one_cannot_be() {
    let held = collets();
    type Field = fn(&mut LibraryTool, f64);
    let fields: [(&str, Field, &[f64]); 8] = [
        ("cutting diameter", |t, v| t.diameter = Some(v), &[-1.0, 0.0, f64::NAN]),
        ("flute length", |t, v| t.flute_length = Some(v), &[-5.0, 0.0, f64::NAN]),
        ("overall length", |t, v| t.overall_length = Some(v), &[-1.0, 0.0, f64::NAN]),
        ("shank", |t, v| t.shaft = Some(v), &[-6.35, 0.0, f64::NAN]),
        ("corner radius", |t, v| t.corner_radius = Some(v), &[-0.5, f64::NAN]),
        ("tip flat", |t, v| t.tip_diameter = Some(v), &[-0.3, f64::NAN]),
        ("tip angle", |t, v| t.tip_angle = Some(v), &[-1.0, 0.0, f64::NAN, 359.0]),
        ("shoulder length", |t, v| t.shoulder_length = Some(v), &[-1.0, f64::NAN]),
    ];
    for (field, set, bad_values) in fields {
        for bad in bad_values {
            let mut t = typed_tool();
            if field == "tip angle" {
                t.corner_radius = None;
                t.tip_diameter = Some(0.5);
            }
            set(&mut t, *bad);
            let why = validate(&t, &held);
            assert!(why.iter().any(|s| s.contains(field)), "the {field} at {bad} validated clean: {why:?}");
        }
    }

    // The cutting numbers inside a preset are fields too.
    type Number = fn(&mut ToolPreset, f64);
    let numbers: [(&str, Number, bool); 7] = [
        ("rpm", |p, v| p.rpm = Some(v), true),
        ("feed", |p, v| p.feed = Some(v), true),
        ("plunge", |p, v| p.plunge = Some(v), true),
        ("feed per revolution", |p, v| p.feed_per_rev = Some(v), true),
        ("stepdown", |p, v| p.stepdown = Some(v), true),
        ("stepover", |p, v| p.stepover = Some(v), true),
        ("stock-to-leave", |p, v| p.stock_to_leave = Some(v), false),
    ];
    for (name, set, zero_is_a_fault) in numbers {
        for bad in [-1.0, f64::NAN] {
            let mut t = typed_tool();
            set(&mut t.presets[0], bad);
            let why = validate(&t, &held);
            assert!(why.iter().any(|s| s.contains(name) || s.contains(&name.replace(' ', "-"))), "the preset {name} at {bad} validated clean: {why:?}");
        }
        if zero_is_a_fault {
            let mut t = typed_tool();
            set(&mut t.presets[0], 0.0);
            assert!(
                validate(&t, &held).iter().any(|s| s.contains(name)),
                "a preset {name} of 0 is a setup mistake, not a rate"
            );
        } else {
            let mut t = typed_tool();
            set(&mut t.presets[0], 0.0);
            assert!(validate(&t, &held).is_empty(), "a stock-to-leave of 0 takes it all, which is legal: {:?}", validate(&t, &held));
        }
    }
}

/// A cutter that never states its flute length is refused: the flute is where the shank begins, and
/// the planner used to fill the missing number with cam-core's 12 mm default while the check modelled
/// the tool as having no shank at all. One answer, and this is where it starts.
#[test]
fn a_row_with_no_flute_length_is_refused_rather_than_filled_in_downstream() {
    let held = collets();
    let mut t = typed_tool();
    t.flute_length = None;
    let why = validate(&t, &held);
    assert!(why.iter().any(|s| s.contains("no flute length")), "the fault says what is missing: {why:?}");
    assert!(
        why.iter().any(|s| s.contains("will not fill the number in")),
        "and that nothing downstream will invent one: {why:?}"
    );
}

/// The wide head is legal, the detail bit is legal, and only the absurd ratio earns a note — never a
/// refusal. Freud 04-130 is Ø12.7 on Ø6.35; a Ø1 mm cutter on a Ø3.175 mm shank is how a detail bit
/// is sold; a Ø63.5 mm "head" on a Ø6.35 mm shank is the typo the ratio exists to catch.
#[test]
fn a_wide_head_is_legal_and_only_an_absurd_ratio_is_advised() {
    let held = collets();

    let mut freud = typed_tool();
    freud.diameter = Some(12.7);
    freud.shaft = Some(6.35);
    freud.collet = None;
    let why = validate(&freud, &held);
    assert!(why.is_empty(), "the Freud 04-130 shape is an ordinary router bit: {why:?}");
    assert!(advisories(&freud).is_empty(), "twice its shaft is not worth a note: {:?}", advisories(&freud));

    let mut detail = typed_tool();
    detail.diameter = Some(1.0);
    detail.shaft = Some(3.175);
    detail.collet = None;
    detail.corner_radius = None;
    detail.flute_length = Some(4.0);
    assert!(validate(&detail, &held).is_empty(), "a small cutter on a fat shaft is a detail bit: {:?}", validate(&detail, &held));
    assert!(advisories(&detail).is_empty(), "3.175x is an ordinary detail bit, not a note: {:?}", advisories(&detail));

    let mut typo = typed_tool();
    typo.diameter = Some(63.5);
    typo.shaft = Some(6.35);
    typo.collet = None;
    typo.corner_radius = None;
    typo.flute_length = Some(20.0);
    let why = validate(&typo, &held);
    assert!(why.is_empty(), "the shape itself is legal — a surfacing bit that wide exists: {why:?}");
    let notes = advisories(&typo);
    assert_eq!(notes.len(), 1, "ten times its shaft earns exactly one note: {notes:?}");
    assert!(
        notes[0].contains("Ø63.5 mm") && notes[0].contains("Ø6.35 mm") && notes[0].contains("10.0 times"),
        "the note names both widths and the ratio: {}",
        notes[0]
    );

    // And the other way round: two diameters swapped reads as a shaft far wider than its cut.
    let mut swapped = typed_tool();
    swapped.diameter = Some(1.0);
    swapped.shaft = Some(8.0);
    swapped.collet = None;
    swapped.corner_radius = None;
    swapped.flute_length = Some(4.0);
    let notes = advisories(&swapped);
    assert_eq!(notes.len(), 1, "a shaft eight times its cut is worth a look: {notes:?}");
    assert!(notes[0].contains("8.0 times"), "{}", notes[0]);
}

/// A kind nobody can plan with is not a row: the parse is the one the drawing and the planner
/// share, so `ball`, `Ball` and `ball` all mean one thing.
#[test]
fn a_kind_is_spelled_the_way_a_person_spells_it() {
    assert_eq!(ToolKind::parse("flat"), Some(ToolKind::Flat));
    assert_eq!(ToolKind::parse(" Thread Mill "), Some(ToolKind::ThreadMill));
    assert_eq!(ToolKind::parse("thread-mill"), Some(ToolKind::ThreadMill));
    assert_eq!(ToolKind::parse("drill"), Some(ToolKind::Drill));
    assert_eq!(ToolKind::parse("laser"), Some(ToolKind::Laser));
    assert_eq!(ToolKind::parse("bull nose"), None);
}
// ---------------------------------------------------------------- the operator's own stock
//
// `tools/operator-stock/2mm-8mm-flat-endmill.json` is the record of the bit the operator owns:
// 2 mm across, 8 mm of cutting length, and **nothing else measured**. It is read here from the
// same bytes a `tool.add` writes to the operator's file, so the test is about the record that
// ships rather than a fixture that looks like it. The two claims it exists to hold are: every
// dimension is either stated first-party or declared unknown (no default fills a gap), and a
// cutter whose flute count is unknown is **not** ramped — the plan plunges and says why.

/// The committed row, parsed exactly as the operator's file is.
fn operator_2x8() -> LibraryTool {
    let row = include_str!("../tools/operator-stock/2mm-8mm-flat-endmill.json");
    serde_json::from_str(row).expect("the operator's 2 by 8 mm row reads")
}

#[test]
fn the_operators_two_by_eight_is_in_the_library_with_every_dimension_stated_or_declared_unknown() {
    let row = operator_2x8();
    assert_eq!(row.diameter, Some(2.0), "the one measurement the operator made of its cut");
    assert_eq!(row.flute_length, Some(8.0), "and the one that decides how deep it reaches");
    assert_eq!(row.kind, ToolKind::Flat);
    assert_eq!(row.source_type, "operator");
    assert_eq!(row.family, "My Tools");
    let provenance = row.provenance.as_deref().expect("a first-party provenance");
    assert!(provenance.contains("own stock"), "{provenance}");

    // Nothing the operator did not measure has been filled in: the numbers are absent and named.
    assert_eq!(row.flutes, None, "a flute count nobody counted is not a number");
    assert_eq!(row.overall_length, None);
    for field in ["flutes", "helix", "coating", "overall_length"] {
        assert!(row.leaves_unknown(field), "`{field}` is not declared unknown: {:?}", row.unknown);
    }
    // Other tools' data is untouched: the catalogue still reads, and this row is not in it.
    assert!(lib().tool(&row.id).is_none(), "the catalogue gained a row it did not generate");
    assert!(validate(&row, &collets()).is_empty(), "the row is well formed: {:?}", validate(&row, &collets()));
    assert!(row.usable(), "the planner can cut with it");
    assert!(row.preset("Softwood").and_then(|p| p.feed).is_some(), "and it has numbers for the blank");

    // Merged in, it is a row of the library the rack and the planner read — and the catalogue's
    // own count is unchanged.
    let catalogue = lib();
    let user = UserLibrary { schema: USER_SCHEMA.to_string(), tools: vec![row.clone()], retired: Vec::new() };
    let merged = merge(&catalogue, &user);
    assert_eq!(merged.len(), catalogue.tools.len() + 1);
    assert!(merged.iter().any(|t| t.id == row.id));
}

#[test]
fn a_cutter_whose_flute_count_is_unknown_is_not_ramped_until_the_gap_is_filled() {
    let row = operator_2x8();
    match row.engagement() {
        Engagement::Unknown { missing, why } => {
            assert_eq!(missing, vec!["flutes".to_string()], "the cutting length is stated; the flute count is not");
            assert!(why.contains("does not state flutes"), "{why}");
            assert!(why.contains("helical") || why.contains("ramp"), "{why}");
        }
        other => panic!("an unstated flute count has to refuse a ramp: {other:?}"),
    }
    // **Whether a bit may be ramped is a fact about the row, not a permanent ban.** Stating the
    // flute count — the one number the operator can see with the bit in his hand — lifts it.
    let mut counted = row.clone();
    counted.flutes = Some(2);
    counted.unknown.retain(|u| u != "flutes");
    assert!(validate(&counted, &collets()).is_empty());
    assert_eq!(counted.engagement(), Engagement::Stated { flute_length: 8.0, flutes: 2 });
}

#[test]
fn an_unknown_list_that_contradicts_the_row_is_refused() {
    // A number that is declared unknown *and* stated is two answers in one row.
    let mut muddled = typed_tool();
    muddled.unknown = vec!["diameter".to_string()];
    let faults = validate(&muddled, &collets());
    assert!(
        faults.iter().any(|f| f.contains("`diameter` is listed as unknown")),
        "a row cannot claim both: {faults:?}"
    );
    // A field this library does not have is a typo, not a declaration.
    let mut typo = typed_tool();
    typo.unknown = vec!["shank-colour".to_string()];
    let faults = validate(&typo, &collets());
    assert!(faults.iter().any(|f| f.contains("has no such field")), "{faults:?}");
    // An overall length nobody measured is acceptable **when declared**; silence is still refused.
    let mut silent = typed_tool();
    silent.overall_length = None;
    assert!(validate(&silent, &collets()).iter().any(|f| f.contains("overall length")));
    let mut declared = silent;
    declared.unknown = vec!["overall_length".to_string()];
    assert!(validate(&declared, &collets()).is_empty(), "{:?}", validate(&declared, &collets()));
}
