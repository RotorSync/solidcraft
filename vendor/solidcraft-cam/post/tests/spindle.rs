//! The spindle plan against the file — the one thing this module has to keep true.
//!
//! [`spindle_plan`](post::spindle::spindle_plan) describes the `M3`/`M4`/`M5` words and the dwells
//! the post writes, so a checker can hold a program to the spindle it declares. That is only worth
//! anything if the plan *is* what the file says, on every document shape: one tool, several tools,
//! an operation with a speed of its own, and a tool that states no speed at all.

use post::carvera::DWELL_S;
use post::model::{Operation, Toolpath};
use post::spindle::{spindle_plan, SpindleWord};
use post::{load, CarveraPost, GrblPost, PostError, PostProcessor};

/// The plan for one document, built from its own fields exactly as the engine builds it.
fn plan_of(job: &Toolpath) -> Vec<SpindleWord> {
    spindle_plan(
        job.operations.iter().map(|o: &Operation| (o.tool.as_str(), o.settings.rpm)),
        job.tools.iter().map(|t| (t.id.as_str(), t.rpm())),
        DWELL_S,
    )
}

/// Every spindle word in `text`, in order, with the dwell line the post writes after it.
fn words_in(text: &str) -> Vec<(String, Option<String>)> {
    let mut out = Vec::new();
    let mut lines = text.lines().peekable();
    while let Some(line) = lines.next() {
        if line == "M5" || line.starts_with("M3 ") || line.starts_with("M4 ") {
            let next = lines.peek().filter(|l| l.starts_with("G4 ")).map(|l| (*l).to_string());
            if next.is_some() {
                lines.next();
            }
            out.push((line.to_string(), next));
        }
    }
    out
}

/// The plan for this document is exactly the spindle words both posts write, dwell and all.
fn plan_is_the_file(json: &str) {
    let job = load(json).expect("the document loads");
    let plan = plan_of(&job);
    let want: Vec<String> = plan.iter().map(SpindleWord::line).collect();
    assert!(!want.is_empty(), "a plan with no words would make every program vacuously clean");
    for (name, text) in [
        ("carvera", CarveraPost::new().render(&job).expect("the carvera post renders it")),
        ("grbl", GrblPost::new().render(&job).expect("the grbl post renders it")),
    ] {
        let got = words_in(&text);
        let got_words: Vec<String> = got.iter().map(|(w, _)| w.clone()).collect();
        assert_eq!(got_words, want, "{name}: the plan and the file disagree:\n{text}");
        for (word, dwell) in &got {
            assert!(dwell.is_some(), "{name}: `{word}` is written with no dwell after it:\n{text}");
        }
    }
}

/// One tool, one operation: stop, change, start, and stop at the end — the sequence the pinned
/// `proof-28611.nc` opens with.
#[test]
fn a_single_tool_program_stops_starts_and_stops() {
    plan_is_the_file(
        &std::fs::read_to_string(format!("{}/tests/fixtures/square20.json", env!("CARGO_MANIFEST_DIR")))
            .expect("the fixture"),
    );
}

/// Two tools and an operation that runs faster than its tool: a change writes its own `M5`/`M3`,
/// and the second tool's second operation writes the `M3` of its own speed — nothing else does.
#[test]
fn a_tool_change_and_a_per_operation_speed_each_write_their_own_m3() {
    plan_is_the_file(
        r#"{
          "schema": "solidcraft-cam/toolpath/1",
          "units": "mm",
          "machine": { "post": "carvera", "work_offset": "G54" },
          "stock": { "size": [40.0, 40.0, 10.0], "origin": "top_center", "material": "aluminium_6061" },
          "tools": [
            { "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2, "rpm": 12000 },
            { "id": "T2", "type": "flat", "diameter": 1.0, "flutes": 2, "rpm": 15000 }
          ],
          "operations": [
            { "id": "rough", "type": "pocket", "tool": "T1",
              "settings": { "feed": 800.0, "plunge": 200.0 },
              "segments": [ { "kind": "feed", "to": [0.0, 0.0, -1.0] } ] },
            { "id": "finish", "type": "contour", "tool": "T2",
              "settings": { "feed": 400.0, "plunge": 100.0 },
              "segments": [ { "kind": "feed", "to": [0.0, 0.0, -1.0] } ] },
            { "id": "skim", "type": "contour", "tool": "T2",
              "settings": { "feed": 200.0, "plunge": 100.0, "rpm": 6000.0 },
              "segments": [ { "kind": "feed", "to": [0.0, 0.0, -1.0] } ] }
          ],
          "meta": { "generator": "test", "generated_at": "2026-11-04", "warnings": [] }
        }"#,
    );
}

/// The document below with its one operation's feed stated — exactly what a postable program has.
///
/// The feed is *stated*, not defaulted: `toolpath.json`'s contract is that a `feed` segment always
/// carries its rate ("a `feed` always carries its `feed` rate in mm/min"), and the post refuses a
/// feed move with no rate instead of cutting at whatever the machine had last. The subject of the
/// tests below is the *speed*, so the feed is the boring part the fixture has to get right first;
/// [`a_feed_less_operation_is_refused_rather_than_cut_at_an_unknown_rate`] pins the refusal.
const ONE_TOOL_NO_SPEED: &str = r#"{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera", "work_offset": "G54" },
  "stock": { "size": [40.0, 40.0, 10.0], "origin": "top_center", "material": "aluminium_6061" },
  "tools": [ { "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2 } ],
  "operations": [
    { "id": "cut", "type": "contour", "tool": "T1",
      "settings": { "feed": 800.0, "plunge": 200.0 },
      "segments": [ { "kind": "feed", "to": [0.0, 0.0, -1.0] } ] }
  ],
  "meta": { "generator": "test", "generated_at": "2026-11-04", "warnings": [] }
}"#;

/// A tool that states no speed is written at the post's own default (`Tool::rpm`), not left to the
/// machine: the plan says the number the file does, so a checker is never told "unknown" about a
/// word the post wrote.
#[test]
fn a_tool_with_no_speed_is_planned_at_the_posts_default() {
    let json = ONE_TOOL_NO_SPEED;
    let job = load(json).expect("the document loads");
    let words: Vec<String> = plan_of(&job).iter().map(SpindleWord::line).collect();
    assert_eq!(words, vec!["M5", "M3 S12000", "M5"], "{words:?}");
    plan_is_the_file(json);
}

/// The decision the fixture above encodes, pinned: a feed move with no rate is *not* postable, so
/// no default is invented for it (unlike the speed, which is the post's own documented number).
///
/// A feed is a cutting decision — it follows material, tool and chipload — while the speed is one
/// the post owns, so defaulting the feed would silently cut at a rate nobody chose. Both posts say
/// so by name instead of emitting a program.
#[test]
fn a_feed_less_operation_is_refused_rather_than_cut_at_an_unknown_rate() {
    // The same document with the one *rate* that makes it postable removed. The operation keeps
    // its plunge, so what is missing is only the feed — a document with no `settings` block at all
    // is a different refusal. Rewritten by content, so re-indenting the fixture cannot quietly
    // leave the feed in place and make this vacuous.
    let json = ONE_TOOL_NO_SPEED.replace(
        r#""settings": { "feed": 800.0, "plunge": 200.0 }"#,
        r#""settings": { "plunge": 200.0 }"#,
    );
    assert!(
        json.contains(r#""plunge": 200.0"#) && !json.contains(r#""feed":"#),
        "the fixture's settings line moved: this test would prove nothing"
    );
    let job = load(&json).expect("the document still loads: it is well-formed JSON, just not postable");
    let want = PostError::MissingFeed {
        operation: "cut".into(),
    };
    for (name, err) in [
        ("carvera", CarveraPost::new().render(&job)),
        ("grbl", GrblPost::new().render(&job)),
    ] {
        assert_eq!(err, Err(want.clone()), "{name} must refuse it, not cut blind");
    }
}

#[test]
fn same_tool_rpm_override_restores_nominal_on_following_op() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1",
      "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" },
      "tools": [{ "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 }],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-1] }] },
        { "id": "op2", "type": "contour", "tool": "T1", "settings": { "rpm": 8000, "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-2] }] },
        { "id": "op3", "type": "contour", "tool": "T1", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-3] }] }
      ]
    }"#;
    let job = load(json).expect("loads");
    let g = CarveraPost::new().render(&job).expect("renders");
    let m3s: Vec<&str> = g.lines().filter(|l| l.starts_with("M3 S")).collect();
    assert_eq!(
        m3s,
        vec!["M3 S12000", "M3 S8000", "M3 S12000"],
        "returning to nominal RPM on the same tool must re-emit M3 S12000: {g}"
    );
}

#[test]
fn raw_m5_in_after_block_invalidates_spindle_rpm_cache() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1",
      "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" },
      "tools": [{ "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 }],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1", "after": ["M5"], "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-1] }] },
        { "id": "op2", "type": "contour", "tool": "T1", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-2] }] }
      ]
    }"#;
    let job = load(json).expect("loads");
    let g = CarveraPost::new().render(&job).expect("renders");
    let m3s: Vec<&str> = g.lines().filter(|l| l.starts_with("M3 S")).collect();
    assert_eq!(
        m3s,
        vec!["M3 S12000", "M3 S12000"],
        "op2 must restart spindle after op1 emitted M5 in after-block: {g}"
    );
}

#[test]
fn post_refuses_hand_loaded_tool_after_another_tool() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1",
      "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" },
      "tools": [
        { "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 },
        { "id": "T2", "diameter": 6.0, "type": "cone", "flutes": 2, "rpm": 12000, "hand_loaded": true }
      ],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-1] }] },
        { "id": "op2", "type": "deburr", "tool": "T2", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-0.2] }] }
      ]
    }"#;
    let job = load(json).expect("loads");
    let err = CarveraPost::new().render(&job).expect_err("must refuse hand-loaded after T1");
    assert!(err.to_string().contains("hand-loaded"), "{err}");
}

#[test]
fn post_refuses_before_m5_and_handles_compact_words() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1",
      "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" },
      "tools": [{ "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 }],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1", "before": ["N10M5"], "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-1] }] }
      ]
    }"#;
    let job = load(json).expect("loads");
    let err = CarveraPost::new().render(&job).expect_err("must refuse M5 in before block");
    assert!(err.to_string().contains("spindle-stop"), "{err}");

    // Compact `M3S6000` in after-block must also invalidate RPM cache so next op restores 12000.
    let json2 = r#"{
      "schema": "solidcraft-cam/toolpath/1",
      "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" },
      "tools": [{ "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 }],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1", "after": ["M3S6000"], "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-1] }] },
        { "id": "op2", "type": "contour", "tool": "T1", "settings": { "feed": 500, "plunge": 200 }, "segments": [{ "kind": "rapid", "to": [0,0,5] }, { "kind": "feed", "to": [10,0,-2] }] }
      ]
    }"#;
    let job2 = load(json2).expect("loads");
    let g2 = CarveraPost::new().render(&job2).expect("renders");
    let m3s: Vec<&str> = g2.lines().filter(|l| l.starts_with("M3 S")).collect();
    assert_eq!(m3s, vec!["M3 S12000", "M3 S12000"], "compact M3S6000 must invalidate cache: {g2}");
}


#[test]
fn post_refuses_before_spindle_overrides_decimals_spaces_and_compact_pauses() {
    for bad_line in ["S0", "M3S0", "M4S6000", "M3S100", "M5.0", "M 5", "N10M0", "N10M25"] {
        let json = format!(
            r#"{{
              "schema": "solidcraft-cam/toolpath/1",
              "units": "mm",
              "stock": {{ "size": [40, 40, 10], "origin": "top_center", "material": "aluminum_6061" }},
              "tools": [{{ "id": "T1", "diameter": 3.175, "type": "flat", "flutes": 2, "rpm": 12000 }}],
              "operations": [
                {{ "id": "op1", "type": "contour", "tool": "T1", "before": ["{bad_line}"], "settings": {{ "feed": 500, "plunge": 200 }}, "segments": [{{ "kind": "rapid", "to": [0,0,5] }}, {{ "kind": "feed", "to": [10,0,-1] }}] }}
              ]
            }}"#
        );
        let job = load(&json).expect("loads");
        assert!(
            CarveraPost::new().render(&job).is_err(),
            "Carvera post must refuse `{bad_line}` in before block"
        );
    }
}

#[test]
fn wave9_spindle_restores_once_and_dwells_in_the_dialect() {
    let mut job = load(r#"{
        "schema":"solidcraft-cam/toolpath/1","units":"mm","stock":{"size":[40,40,5],"origin":"top_center","material":"cpvc"},
        "tools":[{"id":"T1","type":"flat","diameter":3,"rpm":12000}],
        "operations":[{"id":"a","type":"contour","tool":"T1","settings":{"feed":500,"plunge":200},
        "segments":[{"kind":"rapid","to":[0,0,5]},{"kind":"feed","to":[10,0,-1]}]}]
    }"#).unwrap();
    let template = job.operations[0].clone();
    for (id, rpm) in [("b", Some(8000.)), ("c", Some(8000.)), ("d", None)] {
        let mut op = template.clone();
        op.id = id.into();
        op.settings.rpm = rpm;
        job.operations.push(op);
    }
    let expected: Vec<_> = plan_of(&job).iter().map(SpindleWord::line).collect();
    assert_eq!(expected, ["M5", "M3 S12000", "M3 S8000", "M3 S12000", "M5"]);
    for (g, dwell) in [
        (CarveraPost::new().render(&job).unwrap(), "G4 S3"),
        (GrblPost::new().render(&job).unwrap(), "G4 P3"),
    ] {
        let words = words_in(&g);
        assert_eq!(words.iter().map(|w| &w.0).collect::<Vec<_>>(), expected.iter().collect::<Vec<_>>());
        assert!(words.iter().all(|w| w.1.as_deref() == Some(dwell)));
    }
}

#[test]
fn wave11_first_speed_is_the_only_start_after_change() {
    let mut job = load(include_str!("fixtures/square20.json")).unwrap();
    job.operations.truncate(1);
    job.operations[0].settings.rpm = Some(8150.0);
    let file = CarveraPost::new().render(&job).unwrap();
    let words = words_in(&file);
    let starts: Vec<_> = words
        .into_iter()
        .filter(|(w, _)| w.starts_with("M3 "))
        .collect();
    assert_eq!(starts, vec![("M3 S8150".into(), Some("G4 S3".into()))]);
    assert_eq!(
        plan_of(&job)
            .iter()
            .filter(|w| w.on)
            .map(|w| w.rpm)
            .collect::<Vec<_>>(),
        vec![8150.]
    );
}
