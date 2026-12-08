//! Category E — Engraving and V-Carve (text-like strokes, sharp corners, varying width, flat depth cap).

use cam_core::geom::P2;
use cam_core::ops::engrave::{self, EngraveRequest};
use cam_core::ops::vcarve::{self, VCarveRequest};
use cam_core::region::Region;

use crate::sim::{
    circle_loop, rect_region, settings_alu, signed_dist_polygon, tool_cone, StockSim, ToolEnvelope,
};

#[test]
fn e01_engrave_text_strokes_width_driven() {
    let vbit = tool_cone("T5", 3.175, 60.0, 0.10); // tip_r = 0.05, half_angle = 30°
    let settings = settings_alu();

    // Three closed glyph-like outlines ("H" bar, "A" triangle, "O" circle)
    let g_h = rect_region(P2::new(-12.0, 0.0), 4.0, 10.0).loops()[0].clone();
    let g_a = vec![
        P2::new(-3.0, -5.0),
        P2::new(3.0, -5.0),
        P2::new(0.0, 5.0),
    ];
    let g_o = circle_loop(P2::new(11.0, 0.0), 4.0, 48);
    let region = Region::new(vec![g_h, g_a, g_o]);

    let mut req = EngraveRequest::new("e01-engrave", &vbit, settings, &region);
    req.width = Some(0.60); // expected depth = (0.30 - 0.05) / tan(30°) = 0.4330 mm
    let rep = engrave::plan(&req).expect("width-driven engraving plans");

    assert_eq!(rep.loops, 3, "e01: expected 3 engraved glyphs, got {}", rep.loops);
    let expected_depth = (0.30 - 0.05) / (30.0_f64.to_radians().tan());
    assert!(
        (rep.depth - expected_depth).abs() <= 0.01,
        "e01: derived depth {:.4} mm != expected {expected_depth:.4} mm",
        rep.depth
    );

    let mut sim = StockSim::new([40.0, 20.0, 5.0], 0.025);
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&vbit));
    sim.assert_safe("e01");

    // Measure groove width at Z=0 across the left vertical stroke of "H" at (x ~ -14.0, y = 0.0)
    let mut cut_cells = 0usize;
    for k in -40..=40 {
        let x = -14.0 + k as f64 * 0.025;
        if let Some(z) = sim.height_at(x, 0.0) {
            if z < -0.015 {
                cut_cells += 1;
            }
        }
    }
    let measured_width = cut_cells as f64 * 0.025;
    assert!(
        (measured_width - 0.60).abs() <= 0.075,
        "e01: measured surface groove width = {measured_width:.3} mm (expected 0.60 +/- 0.075 mm)"
    );

    // Check between letters (x = -6.0, y = 0.0) is untouched (no drag between glyphs)
    let between_z = sim.height_at(-6.0, 0.0).unwrap();
    assert!(
        between_z >= -0.005,
        "e01: cutter dragged between glyphs at (-6, 0): z={between_z:.4} mm"
    );
}

#[test]
fn e02_vcarve_variable_width_wedge() {
    let vbit = tool_cone("T5", 6.0, 90.0, 0.10); // tip_r = 0.05, tan(45°)=1
    let mut settings = settings_alu();
    settings.stepover = 0.15;

    // Tapered wedge along X from x=-12 (width 4.0 mm, R=2.0) to x=+12 (width 0.4 mm, R=0.2)
    let wedge = vec![
        P2::new(-12.0, -2.0),
        P2::new(12.0, -0.2),
        P2::new(12.0, 0.2),
        P2::new(-12.0, 2.0),
    ];
    let region = Region::new(vec![wedge.clone()]);
    let mut req = VCarveRequest::new("e02-wedge", &vbit, settings, &region);
    req.step = Some(0.15);
    let rep = vcarve::plan(&req).expect("vcarve wedge plans");

    let mut sim = StockSim::new([34.0, 14.0, 6.0], 0.025);
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&vbit));
    sim.assert_safe("e02");

    // Depth must vary continuously along centerline y=0: deeper at wide end (-8), shallower at narrow end (+8)
    let z_wide = sim.height_at(-8.0, 0.0).unwrap();
    let z_mid = sim.height_at(0.0, 0.0).unwrap();
    let z_narrow = sim.height_at(8.0, 0.0).unwrap();
    assert!(
        z_wide < z_mid - 0.3 && z_mid < z_narrow - 0.3,
        "e02: V-carve depth did not taper with stroke width: z(-8)={z_wide:.3}, z(0)={z_mid:.3}, z(+8)={z_narrow:.3}"
    );
    // Theoretical depth at x=0 (half-width ~ 1.1 mm): -(1.1 - 0.05) = -1.05 mm
    assert!(
        (z_mid - (-1.05)).abs() <= 0.15,
        "e02: V-carve midpoint depth {z_mid:.3} mm deviates from theoretical -1.05 +/- 0.15 mm"
    );

    // Zero outside bleed beyond 0.05 mm outside wedge boundary
    let bleed = sim.check_gouge(0.015, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &wedge) < -0.05 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        bleed.max_gouge_mm <= 0.015,
        "e02: V-carve bled outside wedge boundary by {:.4} mm at {:?}",
        bleed.max_gouge_mm,
        bleed.worst_at
    );
}

#[test]
fn e03_vcarve_sharp_corners_letter_m() {
    let vbit = tool_cone("T5", 6.0, 60.0, 0.0); // sharp point 60° V-bit
    let mut settings = settings_alu();
    settings.stepover = 0.20;

    // Chevron / block M-like polygon with sharp 35° vertices
    let poly = vec![
        P2::new(-10.0, -8.0),
        P2::new(-7.0, -8.0),
        P2::new(-7.0, 2.0),
        P2::new(0.0, -4.0),
        P2::new(7.0, 2.0),
        P2::new(7.0, -8.0),
        P2::new(10.0, -8.0),
        P2::new(10.0, 8.0),
        P2::new(7.0, 8.0),
        P2::new(0.0, 0.5),
        P2::new(-7.0, 8.0),
        P2::new(-10.0, 8.0),
    ];
    let region = Region::new(vec![poly.clone()]);
    let mut req = VCarveRequest::new("e03-letter-m", &vbit, settings, &region);
    req.step = Some(0.20);
    let rep = vcarve::plan(&req).expect("vcarve letter M plans");

    let mut sim = StockSim::new([30.0, 26.0, 8.0], 0.05);
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&vbit));
    sim.assert_safe("e03");

    // Must not blow past the letter outline anywhere
    let bleed = sim.check_gouge(0.02, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &poly) < -0.06 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        bleed.max_gouge_mm <= 0.02,
        "e03: V-carve letter M cut outside boundary by {:.4} mm at {:?}",
        bleed.max_gouge_mm,
        bleed.worst_at
    );

    // Medial spine of left vertical stem (x = -8.5, y = 0.0) must be carved deep (~1.5 / tan(30°) = 2.60 mm)
    let z_stem = sim.height_at(-8.5, 0.0).unwrap();
    assert!(
        z_stem < -2.0,
        "e03: V-carve stem too shallow: z(-8.5, 0) = {z_stem:.3} mm (expected ~ -2.60 mm)"
    );
}

#[test]
fn e04_vcarve_flat_depth_cap() {
    let vbit = tool_cone("T5", 12.0, 90.0, 0.0);
    let mut settings = settings_alu();
    settings.stepover = 0.25;
    // Wide 8x20 channel: uncapped depth would be 4.0 mm, cap to 1.5 mm
    let region = rect_region(P2::new(0.0, 0.0), 8.0, 20.0);
    let mut req = VCarveRequest::new("e04-capped", &vbit, settings, &region);
    req.flat_depth = Some(1.5);
    req.step = Some(0.25);
    let rep = vcarve::plan(&req).expect("flat-capped vcarve plans");

    assert!(
        rep.cut_depth <= 1.505 && rep.operation.min_z() >= -1.505,
        "e04: flat_depth cap 1.5 violated: cut_depth={:.4}, min_z={:.4}",
        rep.cut_depth,
        rep.operation.min_z()
    );
    assert!(
        !rep.findings.is_empty(),
        "e04: expected finding reporting flat_depth cap"
    );

    let mut sim = StockSim::new([20.0, 30.0, 6.0], 0.05);
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&vbit));
    sim.assert_safe("e04");

    // Center floor should be flat at -1.50 (neither deeper nor leaving uncut island in center!)
    for y_i in -6..=6 {
        let z = sim.height_at(0.0, y_i as f64).unwrap();
        assert!(
            (z - (-1.5)).abs() <= 0.05,
            "e04: capped V-carve center at (0, {y_i}) is z={z:.3} mm, expected flat floor -1.50 +/- 0.05 mm"
        );
    }
}

#[test]
fn e05_vcarve_narrower_than_tip_refusal() {
    let blunt = tool_cone("T5", 6.0, 90.0, 0.50); // 0.50 mm flat tip
    let settings = settings_alu();
    // 0.30 mm wide hairline stroke — narrower than tip flat!
    let hairline = rect_region(P2::new(0.0, 0.0), 0.30, 15.0);
    let req = VCarveRequest::new("e05-hairline", &blunt, settings, &hairline);
    assert!(
        vcarve::plan(&req).is_err(),
        "e05: V-carve MUST refuse a region narrower than the cone's tip flat"
    );
}
