//! Aggressive SolidCraft CAM Test Suite — Post-Processor Rules (Categories J & O).
//!
//! Specification: `docs/cam/CAM-TEST-SUITE-SPEC.md`
//! Run via: `/home/austin/agent-tools/antigravity/camjob/cargo.sh test --manifest-path vendor/solidcraft-cam/post/Cargo.toml --test cam_suite_post`

use post::{load, CarveraPost, PostProcessor, ProbeConfig, ProbeStyle};

/// Strip parenthesized `(...)` comments and `;` comments from a G-code line.
fn strip_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut depth = 0usize;
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            ';' if depth == 0 => break,
            _ if depth == 0 => out.push(ch),
            _ => {}
        }
    }
    out
}

/// Find every forbidden `A`-prefixed token (case-sensitive!) outside comments and `M118` message payloads.
fn find_a_tokens(gcode: &str) -> Vec<(usize, String)> {
    let mut bad = Vec::new();
    for (idx, raw) in gcode.lines().enumerate() {
        let code = strip_comments(raw);
        let trimmed = code.trim();
        if trimmed.is_empty() {
            continue;
        }
        // M118 sends a console message whose payload text is free-form (may contain 'A').
        if trimmed.starts_with("M118") {
            continue;
        }
        for tok in trimmed.split_whitespace() {
            if tok.starts_with('A') {
                bad.push((idx + 1, format!("{tok}  (in: {raw})")));
            }
        }
    }
    bad
}

/// Find any forbidden operator-pause codes (`M0`, `M00`, `M1`, `M01`, `M25`, `PAUSE`) outside comments.
fn find_operator_pauses(gcode: &str) -> Vec<(usize, String)> {
    let mut bad = Vec::new();
    for (idx, raw) in gcode.lines().enumerate() {
        let code = strip_comments(raw);
        let trimmed = code.trim();
        if trimmed.is_empty() || trimmed.starts_with("M118") {
            continue;
        }
        for tok in trimmed.split_whitespace() {
            let up = tok.to_ascii_uppercase();
            if matches!(up.as_str(), "M0" | "M00" | "M1" | "M01" | "M25" | "PAUSE") {
                bad.push((idx + 1, format!("{tok}  (in: {raw})")));
            }
        }
    }
    bad
}

fn multi_op_3axis_json() -> String {
    r#"{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera", "work_offset": "G54" },
  "stock": { "size": [80.0, 60.0, 10.0], "origin": "top_center", "material": "aluminum_6061" },
  "tools": [
    { "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 1, "flute_length": 17.0, "rpm": 12000 },
    { "id": "T2", "type": "drill", "diameter": 3.2, "flutes": 2, "flute_length": 16.0, "rpm": 8000 },
    { "id": "T6", "type": "cone", "diameter": 6.0, "flutes": 2, "flute_length": 12.0, "rpm": 10000, "tip_angle": 90.0, "tip_diameter": 0.2 }
  ],
  "operations": [
    {
      "id": "op1-face", "type": "face", "tool": "T1",
      "settings": { "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [-30.0, -20.0, 5.0] },
        { "kind": "feed", "to": [-30.0, -20.0, -0.5], "feed": 200.0 },
        { "kind": "feed", "to": [30.0, -20.0, -0.5], "feed": 800.0 }
      ]
    },
    {
      "id": "op2-drill", "type": "drill", "tool": "T2",
      "settings": { "feed": 400.0, "plunge": 150.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [10.0, 10.0, 5.0] },
        { "kind": "feed", "to": [10.0, 10.0, -10.5], "feed": 150.0 },
        { "kind": "rapid", "to": [10.0, 10.0, 5.0] }
      ]
    },
    {
      "id": "op3-pocket", "type": "pocket", "tool": "T1",
      "settings": { "feed": 850.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [-10.0, -10.0, 5.0] },
        { "kind": "feed", "to": [-10.0, -10.0, -4.0], "feed": 200.0 },
        { "kind": "arc", "to": [10.0, -10.0, -4.0], "arc": { "center": [0.0, -10.0], "clockwise": false, "plane": "xy" } },
        { "kind": "feed", "to": [10.0, 10.0, -4.0], "feed": 850.0 }
      ]
    },
    {
      "id": "op4-contour", "type": "contour", "tool": "T1",
      "settings": { "feed": 750.0, "plunge": 180.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [-20.0, -15.0, 5.0] },
        { "kind": "feed", "to": [-20.0, -15.0, -10.0], "feed": 180.0 },
        { "kind": "feed", "to": [20.0, -15.0, -10.0], "feed": 750.0 },
        { "kind": "feed", "to": [20.0, 15.0, -10.0], "feed": 750.0 }
      ]
    },
    {
      "id": "op5-deburr", "type": "deburr", "tool": "T6",
      "settings": { "feed": 600.0, "plunge": 150.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [-20.5, -15.5, 5.0] },
        { "kind": "feed", "to": [-20.5, -15.5, -0.65], "feed": 150.0 },
        { "kind": "feed", "to": [20.5, -15.5, -0.65], "feed": 600.0 }
      ]
    }
  ],
  "meta": { "generator": "cam-suite", "generated_at": "2026-11-28", "warnings": [] }
}"#
    .to_string()
}

fn rotary_4_index_json(with_anchors: bool) -> String {
    let anchors = if with_anchors {
        r#", "anchors": [{ "id": 1, "x": 45.0, "y": 20.0, "corner": "front-left" }]"#
    } else {
        ""
    };
    format!(
        r#"{{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": {{ "post": "carvera" }},
  "stock": {{ "size": [60.0, 30.0, 30.0], "origin": "top_center", "material": "aluminum_6061"{anchors} }},
  "rotary": {{ "axis": "A", "safe_y": -100.0, "clearance": 25.0 }},
  "tools": [
    {{ "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2, "rpm": 12000 }}
  ],
  "operations": [
    {{ "id": "face-a0", "type": "pocket", "tool": "T1", "a": 0.0,
       "settings": {{ "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 }},
       "segments": [
         {{ "kind": "rapid", "to": [-10.0, -5.0, 5.0] }},
         {{ "kind": "feed", "to": [-10.0, -5.0, -2.0], "feed": 200.0 }},
         {{ "kind": "feed", "to": [10.0, -5.0, -2.0], "feed": 800.0 }}
       ] }},
    {{ "id": "face-a90", "type": "pocket", "tool": "T1", "a": 90.0,
       "settings": {{ "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 }},
       "segments": [
         {{ "kind": "rapid", "to": [-10.0, -5.0, 5.0] }},
         {{ "kind": "feed", "to": [-10.0, -5.0, -2.0], "feed": 200.0 }},
         {{ "kind": "feed", "to": [10.0, -5.0, -2.0], "feed": 800.0 }}
       ] }},
    {{ "id": "face-a180", "type": "pocket", "tool": "T1", "a": 180.0,
       "settings": {{ "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 }},
       "segments": [
         {{ "kind": "rapid", "to": [-10.0, -5.0, 5.0] }},
         {{ "kind": "feed", "to": [-10.0, -5.0, -2.0], "feed": 200.0 }},
         {{ "kind": "feed", "to": [10.0, -5.0, -2.0], "feed": 800.0 }}
       ] }},
    {{ "id": "face-a270", "type": "pocket", "tool": "T1", "a": 270.0,
       "settings": {{ "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 }},
       "segments": [
         {{ "kind": "rapid", "to": [-10.0, -5.0, 5.0] }},
         {{ "kind": "feed", "to": [-10.0, -5.0, -2.0], "feed": 200.0 }},
         {{ "kind": "feed", "to": [10.0, -5.0, -2.0], "feed": 800.0 }}
       ] }}
  ],
  "meta": {{ "generator": "cam-suite", "generated_at": "2026-11-28", "warnings": [] }}
}}"#
    )
}

// ============================= Category J =============================

#[test]
fn j01_rotary_4_index_bar_safe_park_order() {
    let job = load(&rotary_4_index_json(false)).expect("4-index rotary loads");
    let g = CarveraPost::new().render(&job).expect("4-index rotary renders");
    let lines: Vec<&str> = g.lines().collect();

    let expected_a = ["G0 A0.000", "G0 A90.000", "G0 A180.000", "G0 A270.000"];
    let mut prev_pos = 0usize;
    for a_line in expected_a {
        let pos = lines
            .iter()
            .position(|l| *l == a_line)
            .unwrap_or_else(|| panic!("j01: missing index line {a_line}\n{g}"));
        assert!(pos >= prev_pos, "j01: {a_line} out of order");
        assert!(
            pos >= 2 && lines[pos - 1] == "G53 G0 Y-100.000" && lines[pos - 2] == "G53 G0 Z-3.000",
            "j01: {a_line} not immediately preceded by separate G53 Z then G53 Y park! Got: {:?}",
            &lines[pos.saturating_sub(3)..=pos]
        );
        prev_pos = pos;
    }
    // Never emit a diagonal G53 Y+Z block
    assert!(
        !lines.iter().any(|l| l.starts_with("G53") && l.contains(" Y") && l.contains(" Z")),
        "j01: found diagonal G53 Y+Z park move!"
    );
    // Header declares all 4 indices
    let header_rotary = lines.iter().take(15).find(|l| l.contains("4th axis ::")).expect("rotary header");
    for tok in ["A0", "A90", "A180", "A270"] {
        assert!(header_rotary.contains(tok), "j01: rotary header missing {tok}: {header_rotary}");
    }
}

#[test]
fn j02_rotary_header_omits_xy_anchor_offsets() {
    // Per carvera-dialect.md §2.3: "A 4th-axis program writes none: the rotary zero is the chuck end
    // of the centreline and the controller's anchor entry is an X-only distance there, so there is no X/Y pair to type."
    let job = load(&rotary_4_index_json(true)).expect("rotary with anchors loads");
    let g = CarveraPost::new().render(&job).expect("rotary with anchors renders");
    assert!(
        !g.contains("Y Offset"),
        "j02: 4th-axis rotary program emitted a 3-axis XY anchor 'Y Offset' header line!\n{g}"
    );
}

#[test]
fn j03_non_rotary_zero_a_or_b_tokens() {
    let job = load(&multi_op_3axis_json()).expect("3-axis job loads");
    for (mode, post) in [("chord", CarveraPost::new()), ("arcs", CarveraPost::new().with_arcs())] {
        let g = post.render(&job).expect("renders");
        let bad_a = find_a_tokens(&g);
        assert!(
            bad_a.is_empty(),
            "j03 ({mode}): 3-axis program contains A-axis token(s) outside comments/M118: {bad_a:#?}"
        );
        // Also check no bare B-axis word
        for (idx, raw) in g.lines().enumerate() {
            let code = strip_comments(raw);
            let t = code.trim();
            if t.is_empty() || t.starts_with("M118") {
                continue;
            }
            for tok in t.split_whitespace() {
                assert!(
                    !tok.starts_with('B'),
                    "j03 ({mode}): line {} contains B token '{tok}' in 3-axis file: {raw}",
                    idx + 1
                );
            }
        }
    }
}

#[test]
fn j04_non_rotary_in_file_probe_a_b_guard() {
    // Per carvera-dialect.md §9.2 and Austin's Category O rule:
    // Any `A` or `B` word in a 3-axis Carvera `.nc` file makes the controller classify the ENTIRE job
    // as 4-AXIS! In-file `M495 ... A.. B..` poisons 3-axis files; either it must be refused on 3-axis
    // or never emit `A`/`B` words in the posted file.
    let job = load(&multi_op_3axis_json()).expect("3-axis job loads");
    let res = CarveraPost::new()
        .with_probe(ProbeStyle::InFile, ProbeConfig::default())
        .render(&job);
    if let Ok(g) = res {
        let bad_a = find_a_tokens(&g);
        assert!(
            bad_a.is_empty(),
            "j04: CarveraPost with ProbeStyle::InFile emitted bare A-word(s) in a 3-axis file \
             (poisons Carvera Controller into 4-AXIS mode!): {bad_a:#?}"
        );
    }
}

#[test]
fn j05_rotary_continuous_simultaneous_4axis() {
    panic!(
        "UNSUPPORTED: continuous simultaneous 4th-axis cylindrical wrap toolpaths (simultaneous X+A \
         interpolation for helical flutes / wrapped slots) — post::model::Segment only has 3D [x,y,z] \
         coordinates and only indexed per-operation `a` positioning exists"
    );
}

// ============================= Category O =============================

#[test]
fn o01_header_in_order_operation_summary() {
    // Austin's rule: every G-code file comes with a short in-order list (header comments) of what it does!
    let job = load(&multi_op_3axis_json()).expect("loads");
    let g = CarveraPost::new().render(&job).expect("renders");
    let lines: Vec<&str> = g.lines().collect();
    let mode_idx = lines
        .iter()
        .position(|l| *l == "G21 G90 G94 G17")
        .expect("o01: missing mode line G21 G90 G94 G17");
    let header = &lines[..mode_idx];

    let expected_ops = [
        ("op1-face", "face"),
        ("op2-drill", "drill"),
        ("op3-pocket", "pocket"),
        ("op4-contour", "contour"),
        ("op5-deburr", "deburr"),
    ];
    let mut last_hdr_pos = None;
    for (op_id, op_kind) in expected_ops {
        let pos = header
            .iter()
            .position(|l| l.starts_with('(') && l.contains(op_id) && l.contains(op_kind))
            .unwrap_or_else(|| {
                panic!("o01: header comments missing in-order summary line for '{op_id} {op_kind}':\n{}", header.join("\n"))
            });
        if let Some(prev) = last_hdr_pos {
            assert!(
                pos > prev,
                "o01: header operation summary out of order: '{op_id}' at line {pos} <= prev {prev}"
            );
        }
        last_hdr_pos = Some(pos);
    }

    // Verify resume banners appear in the exact same order
    let resumes: Vec<&str> = lines.iter().copied().filter(|l| l.starts_with("( resume ")).collect();
    assert_eq!(resumes.len(), expected_ops.len(), "o01: resume banner count mismatch");
    for (r, (op_id, _)) in resumes.iter().zip(expected_ops.iter()) {
        assert!(r.contains(op_id), "o01: resume banner '{r}' does not match expected order '{op_id}'");
    }
}

#[test]
fn o02_no_m0_m1_pause_only_m112_guards() {
    // 1. Normal multi-op program must contain ZERO M0/M1/M25/PAUSE
    let job = load(&multi_op_3axis_json()).expect("loads");
    let g = CarveraPost::new().render(&job).expect("renders");
    let pauses = find_operator_pauses(&g);
    assert!(
        pauses.is_empty(),
        "o02: standard Carvera program emitted forbidden operator pause(s): {pauses:#?}"
    );

    // 2. Hostile test: if an op's `before` block tries to inject an interactive `M0` or `PAUSE`,
    // CarveraPost MUST refuse (only automatic M112 guards allowed, never operator pause checks!).
    let hostile = multi_op_3axis_json().replacen(
        r#""id": "op2-drill","#,
        r#""id": "op2-drill", "before": ["M0", "M112"],"#,
        1,
    );
    let hjob = load(&hostile).expect("hostile json loads");
    if let Ok(hg) = CarveraPost::new().render(&hjob) {
        let hpauses = find_operator_pauses(&hg);
        assert!(
            hpauses.is_empty(),
            "o02 [Austin Rule O]: CarveraPost allowed interactive operator pause M0/M1/PAUSE through \
             instead of rejecting it (only automatic M112 guards permitted): {hpauses:#?}"
        );
    }
}

#[test]
fn o03_no_sentinel_or_air_check_probing_unless_asked() {
    let job = load(&multi_op_3axis_json()).expect("loads");
    let g = CarveraPost::new().render(&job).expect("renders");

    for (idx, raw) in g.lines().enumerate() {
        let code = strip_comments(raw);
        let t = code.trim();
        for forbidden in ["G38.", "M495", "M493.2", "M491"] {
            assert!(
                !t.contains(forbidden),
                "o03: unrequested probing command '{forbidden}' emitted on line {}: {raw}",
                idx + 1
            );
        }
    }
    // Also verify Carvera dialect basics: M2 end (never M30), G4 S3 (never G4 P3), M6 Tn combined
    assert!(g.lines().last() == Some("M2"), "o03: program must end with M2");
    assert!(!g.contains("M30"), "o03: M30 must never be emitted for Carvera");
}

#[test]
fn o04_wireless_probe_is_z_only() {
    // Austin's rule: the Carvera wireless probe (T0 / M493.2 T0) is Z-ONLY!
    // (Only a wired 3D touch probe T999990 can probe X/Y!)
    // 1. Z-only face zeroing with hand-loaded wireless probe MUST succeed and emit ONLY G38.2 Z...
    let base = multi_op_3axis_json();
    let z_face = base.replacen(
        "\"meta\":",
        r#""zeroing": { "kind": "face", "declare": "hand", "slot": 0, "at": [0.0, 0.0, 0.0], "feed": 60.0, "travel": 10.0, "gap": 3.0 }, "meta":"#,
        1,
    );
    let job_z = load(&z_face).expect("z face zeroing loads");
    assert!(CarveraPost::new().render(&job_z).unwrap_err().to_string().contains("Community firmware"));
    let community = CarveraPost::new().with_register_zeroing();
    let g_z = community.render(&job_z).expect("Z-only face probe renders");
    assert!(g_z.contains("G38.2 Z"), "o04: expected G38.2 Z probe move:\n{g_z}");
    assert!(
        !g_z.contains("G38.2 X") && !g_z.contains("G38.2 Y"),
        "o04: Z-only face routine emitted XY probe moves:\n{g_z}"
    );

    // 2. Corner / bore / boss XY probing with wireless probe (declare: "hand" / slot 0) MUST BE REFUSED!
    let xy_corner = base.replacen(
        "\"meta\":",
        r#""zeroing": { "kind": "corner", "declare": "hand", "slot": 0, "corner": "bottom_left", "at": [-40.0, -30.0, 0.0], "tip": 3.175, "feed": 60.0, "travel": 10.0, "gap": 3.0 }, "meta":"#,
        1,
    );
    let job_xy = load(&xy_corner).expect("xy corner zeroing json loads");
    let res = community.render(&job_xy);
    assert!(
        res.is_err(),
        "o04 [Austin Rule O]: wireless probe (M493.2 T0) is Z-ONLY, yet CarveraPost emitted \
         G38.2 X/Y probing moves for corner zeroing!\n{}",
        res.unwrap()
    );
}

#[test]
fn o08_no_a_token_outside_comments_or_m118_on_3axis() {
    // Test with an M118 status message containing words starting with 'A' (allowed!)
    // plus normal 3-axis operations (zero A-tokens allowed outside comments or M118).
    let with_m118 = multi_op_3axis_json().replacen(
        r#""id": "op1-face","#,
        r#""id": "op1-face", "before": ["M118 Aluminum face pass starting"],"#,
        1,
    );
    let job = load(&with_m118).expect("loads with M118");
    let g = CarveraPost::new().render(&job).expect("renders with M118");
    assert!(g.contains("M118 Aluminum"), "o08: M118 message preserved");
    let bad_a = find_a_tokens(&g);
    assert!(
        bad_a.is_empty(),
        "o08: found forbidden A-token outside comments/M118 in 3-axis program: {bad_a:#?}"
    );

    // Verify our lexer DOES catch a stray A token if one were injected into a 3-axis op
    let injected = multi_op_3axis_json().replacen(
        r#""id": "op1-face","#,
        r#""id": "op1-face", "before": ["G0 A15.000"],"#,
        1,
    );
    if let Ok(bad_job) = load(&injected) {
        if let Ok(bad_g) = CarveraPost::new().render(&bad_job) {
            assert!(
                !find_a_tokens(&bad_g).is_empty(),
                "o08 sanity: lexer failed to detect injected G0 A15.000"
            );
            // Actually CarveraPost itself SHOULD refuse bare A-axis tokens in a non-rotary job!
            panic!(
                "o08 [Austin Rule O]: CarveraPost emitted a bare A-axis token (G0 A15.000) in a \
                 non-4th-axis 3-axis job instead of refusing it!"
            );
        }
    }
}
