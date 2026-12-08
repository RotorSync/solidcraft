//! Category K — Thin Walls and Tiny Features vs Tool Size (must refuse or leave stock, never gouge).

use cam_core::geom::P2;
use cam_core::ops::contour::{self, ContourRequest, Side};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::Reach;

use crate::sim::{
    rect_region, settings_alu, tool_flat, tool_t1_o_flute_3175, StockSim, ToolEnvelope,
};

#[test]
fn k01_thin_wall_0_8mm_between_two_pockets() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();

    // Two 20x16 pockets separated by an exact 0.80 mm thin wall along x in [-0.40, +0.40]
    let left = rect_region(P2::new(-10.4, 0.0), 20.0, 16.0);
    let right = rect_region(P2::new(10.4, 0.0), 20.0, 16.0);

    let op_l = pocket::plan(&PocketRequest::new("k01-left", &tool, settings, &left, -5.0))
        .expect("left pocket plans");
    let op_r = pocket::plan(&PocketRequest::new("k01-right", &tool, settings, &right, -5.0))
        .expect("right pocket plans");

    let mut sim = StockSim::new([50.0, 28.0, 8.0], 0.025);
    let env = ToolEnvelope::from_tool(&tool);
    sim.run_op(&op_l, &env);
    sim.run_op(&op_r, &env);
    sim.assert_safe("k01");

    // Check every row along y in [-7.0, +7.0] that the standing thin wall measures >= 0.75 mm wide at full Z=0 height!
    let mut min_wall_w = f64::INFINITY;
    for y_i in -28..=28 {
        let y = y_i as f64 * 0.25;
        let mut intact_cells = 0usize;
        for x_i in -40..=40 {
            let x = x_i as f64 * 0.025;
            if sim.height_at(x, y).unwrap_or(-5.0) >= -0.01 {
                intact_cells += 1;
            }
        }
        let w = intact_cells as f64 * 0.025;
        min_wall_w = min_wall_w.min(w);
    }
    assert!(
        min_wall_w >= 0.75,
        "k01: 0.80 mm thin wall between pockets thinned/gouged down to {min_wall_w:.3} mm (limit >= 0.75 mm)"
    );
}

#[test]
fn k02_thin_box_wall_0_5mm_with_allowance() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();

    // 12x12 mm square cup with 0.50 mm wall -> inside pocket is 11x11 mm (x,y in [-5.5, 5.5]), outside is 12x12 ([-6, 6])
    let inside = rect_region(P2::new(0.0, 0.0), 11.0, 11.0);
    let outside = rect_region(P2::new(0.0, 0.0), 12.0, 12.0);

    let mut p_rough = PocketRequest::new("k02-in-rough", &tool, settings, &inside, -4.0);
    p_rough.radial_stock = 0.15;
    let op_in_r = pocket::plan(&p_rough).expect("inside rough plans");
    let op_in_f = pocket::plan(&PocketRequest::new("k02-in-fin", &tool, settings, &inside, -4.0))
        .expect("inside finish plans");

    let mut c_rough = ContourRequest::new("k02-out-rough", &tool, settings, &outside, Side::Outside, -4.0);
    c_rough.radial_stock = 0.15;
    let op_out_r = contour::plan(&c_rough).expect("outside rough plans");
    let op_out_f = contour::plan(&ContourRequest::new("k02-out-fin", &tool, settings, &outside, Side::Outside, -4.0))
        .expect("outside finish plans");

    let mut sim = StockSim::new([26.0, 26.0, 6.0], 0.025);
    let env = ToolEnvelope::from_tool(&tool);
    sim.run_op(&op_in_r, &env);
    sim.run_op(&op_in_f, &env);
    sim.run_op(&op_out_r, &env);
    sim.run_op(&op_out_f, &env);
    sim.assert_safe("k02");

    // Measure 0.50 mm wall on +X side (x in [5.5, 6.0], y = 0.0)
    let mut wall_cells = 0usize;
    for k in 0..40 {
        let x = 5.25 + k as f64 * 0.025;
        if sim.height_at(x, 0.0).unwrap_or(-4.0) >= -0.01 {
            wall_cells += 1;
        }
    }
    let measured_wall = wall_cells as f64 * 0.025;
    assert!(
        (measured_wall - 0.50).abs() <= 0.05,
        "k02: 0.50 mm thin box wall measured {measured_wall:.3} mm (expected 0.50 +/- 0.05 mm)"
    );
}

#[test]
fn k03_tiny_pocket_narrower_than_tool_refuses() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // 2.5 x 12 mm slot pocket requested with Ø3.175 mm tool -> physically impossible without gouging!
    let tiny = rect_region(P2::new(0.0, 0.0), 2.5, 12.0);
    let res = pocket::plan(&PocketRequest::new("k03-tiny", &tool, settings, &tiny, -4.0));
    assert!(
        res.is_err(),
        "k03: 2.5 mm pocket with Ø3.175 mm tool MUST return Err (refuse), not gouge or silently succeed"
    );
}

#[test]
fn k04_tiny_island_preserved_in_pocket() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let outer = rect_region(P2::new(0.0, 0.0), 30.0, 30.0);
    let pin = rect_region(P2::new(0.0, 0.0), 1.5, 1.5);
    let reg = outer.difference(&pin).expect("pocket minus tiny pin");

    let op = pocket::plan(&PocketRequest::new("k04-pin", &tool, settings, &reg, -4.0))
        .expect("pocket with tiny 1.5 mm island plans");

    let mut sim = StockSim::new([40.0, 40.0, 6.0], 0.025);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("k04");

    // Entire 1.5x1.5 mm pin interior (within ±0.72 mm) must remain uncut at Z = 0!
    let gouge = sim.check_gouge(0.01, |x, y| {
        if x.abs() <= 0.72 && y.abs() <= 0.72 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "k04: tiny 1.5x1.5 mm standing pin gouged/erased by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
}

#[test]
fn k05_shank_and_holder_clearance_deep_cut() {
    // Ø3.175 cutter with only 12.0 mm flute_length attempting a 22.0 mm deep cut
    let short_flute = tool_flat("T1", 3.175, 2, 12.0);
    let settings = settings_alu();
    let slot = rect_region(P2::new(0.0, 0.0), 4.0, 20.0);

    // 1. Narrow gorge (default Reach: clearance = 0.0 < 0.5 mm) MUST be refused!
    let req_narrow = PocketRequest::new("k05-narrow-deep", &short_flute, settings, &slot, -22.0);
    assert!(
        pocket::plan(&req_narrow).is_err(),
        "k05: 22 mm deep cut with 12 mm flute length and 0 mm shank clearance MUST be refused"
    );

    // 2. Wide cavity (clearance = 8.0 mm > 0.5 mm) allowed by flute check; verify simulator sees 0 shank collisions!
    let wide = rect_region(P2::new(0.0, 0.0), 26.0, 26.0);
    let mut req_wide = PocketRequest::new("k05-wide-deep", &short_flute, settings, &wide, -14.0);
    req_wide.reach = Reach::at_stock_top(8.0);
    let op_wide = pocket::plan(&req_wide).expect("wide deep cavity with clearance plans");

    // Use a cutter with larger shank (6.0 mm shank on 3.175 mm flutes) to stress-test simulator shank collision!
    let mut stepped = short_flute.clone();
    stepped.shank = Some(6.0);
    let env_stepped = ToolEnvelope::from_tool(&stepped).with_stickout(28.0, 8.0);
    let mut sim = StockSim::new([36.0, 36.0, 20.0], 0.05);
    sim.run_op(&op_wide, &env_stepped);
    // Note: stepped 6 mm shank going 14 mm deep next to vertical pocket wall at offset R=1.5875 DOES rub the wall!
    // Verify our simulator genuinely catches that shank collision!
    assert!(
        !sim.collisions.is_empty(),
        "k05: simulator failed to detect Ø6.0 mm stepped shank rubbing vertical wall at z=-14 mm with 12 mm flutes!"
    );

    // Meanwhile, straight 3.175 mm shank at -10 mm (within 12 mm flute length) has ZERO collisions!
    let mut req_ok = PocketRequest::new("k05-ok-depth", &short_flute, settings, &wide, -10.0);
    req_ok.reach = Reach::default();
    let op_ok = pocket::plan(&req_ok).expect("10 mm pocket within 12 mm flute plans");
    let mut sim_ok = StockSim::new([36.0, 36.0, 14.0], 0.05);
    sim_ok.run_op(&op_ok, &ToolEnvelope::from_tool(&short_flute));
    sim_ok.assert_safe("k05-ok");
}
