//! The keep-outs: the envelope that catches a shank the tip clears, the volume outside the stock
//! that does nothing, the region that is routed round, and the cut that is refused by name.

use cam_core::geom::P2;
use cam_core::model::{OpType, Operation, Segment};
use cam_core::region::Region;
use cam_core::Settings;
use solidcraft_doc::cam::CamKeepOut;

use super::*;

/// A one-cutter tool: Ø3 mm, 8 mm shank, 12 mm of flute on a 30 mm length, Ø8 mm holder. The
/// numbers matter: they are what makes "the tip clears, the shank does not" a real test.
fn env() -> Vec<Section> {
    sections(1.5, 4.0, Some(12.0), Some(30.0), 4.0)
}

fn box_at(name: &str, min: [f64; 3], max: [f64; 3], margin: f64) -> KeepOut {
    KeepOut { name: name.to_string(), shape: Shape::Box { min, max }, role: Role::KeepOut, plate_hole: String::new(), margin }
}

/// [`super::resolve`] as the keep-out tests call it: every one of them is resolving a *keep-out*,
/// the volume the planner routes around. The fixtures are the same function with the other role,
/// and have their own tests below.
fn resolve(
    specs: &[CamKeepOut],
    stock: [f64; 3],
    model_to_stock: &dyn Fn([f64; 3]) -> [f64; 3],
    body_box: &dyn Fn(&str) -> Option<([f64; 3], [f64; 3])>,
    holes: &[crate::cmd::cam_verify::Hole],
) -> Result<Vec<KeepOut>, String> {
    super::resolve(specs, stock, model_to_stock, body_box, holes, Role::KeepOut)
}

fn spec(name: &str) -> CamKeepOut {
    CamKeepOut { name: name.to_string(), ..CamKeepOut::default() }
}

fn no_bodies(_: &str) -> Option<([f64; 3], [f64; 3])> {
    None
}

fn stock_frame(p: [f64; 3]) -> [f64; 3] {
    p
}

fn op(segments: Vec<Segment>) -> Operation {
    Operation {
        id: "pocket-1".to_string(),
        kind: OpType::Pocket,
        tool: "T1".to_string(),
        settings: Settings::default(),
        segments,
        // A fixture that never asked the planner which way to go: `None` is the state every
        // operation was in before the field existed, so the test keeps testing what it tested.
        direction: None,
        entries: Vec::new(),
    }
}

// ---------------------------------------------------------------------------------------------
// the envelope, not the axis

/// The card's own test: a move whose **tip** clears a keep-out and whose **shank** does not is
/// caught. The keep-out sits from 8 mm to 20 mm above the stock top, 1.5 mm outside the cutter's
/// radius: the cutter (radius 1.5) passes under and beside it, the shank (radius 4) is inside it.
#[test]
fn a_move_whose_tip_clears_but_whose_shank_does_not_is_caught() {
    // The cutter's tip at z = -2: the flutes run -2 .. 10, the shank 10 .. 28, the holder above.
    let at = [2.5, 0.0, -2.0];
    // A block from x = 4 to 12, z = 8 to 20: 1.5 mm from the axis (2.5) — the cutter's 1.5 mm
    // radius stops short of it, but the shank's 4 mm radius overlaps it by 2.5 mm in the 10 .. 20
    // band. Vertically it is 10 mm deep, so sideways is the way out.
    let block = box_at("rear clamp", [4.0, -5.0, 8.0], [12.0, 5.0, 20.0], 0.0);
    let hit = block.hit(at, &env()).expect("the shank is inside the clamp");
    assert!((hit.into - 2.5).abs() < 1e-9, "2.5 mm of the Ø8 shank inside a block 1.5 mm from the axis: {hit:?}");
    // And it is the *shank* that is in it: the same block at the cutter's own height, below the
    // flutes' top, is met by the cutter's 1.5 mm radius instead — which does not reach 1.5 mm.
    let low = box_at("rear clamp", [4.0, -5.0, -3.0], [12.0, 5.0, 6.0], 0.0);
    assert!(low.hit(at, &env()).is_none(), "the cutter's own radius does not reach it: {low:?}");

    // The same block, moved 3 mm further out, is clear of every part of the tool.
    let clear = box_at("rear clamp", [7.0, -5.0, 8.0], [15.0, 5.0, 20.0], 0.0);
    assert!(clear.hit(at, &env()).is_none(), "the whole tool clears it: {clear:?}");
}

/// And the margin is what makes a near miss a hit: the same 4.5 mm gap, with a 3.5 mm margin.
#[test]
fn the_stated_margin_is_part_of_the_volume() {
    let at = [2.5, 0.0, -2.0];
    let clear = box_at("rear clamp", [7.0, -5.0, 8.0], [15.0, 5.0, 20.0], 0.0);
    assert!(clear.hit(at, &env()).is_none());
    // The face stands 4.5 mm from the axis. A margin of 3.5 holds the Ø8 shank out to 7.5 mm from
    // the axis, so the block is 3 mm inside the volume the tool must keep clear of.
    let held = box_at("rear clamp", [7.0, -5.0, 8.0], [15.0, 5.0, 20.0], 3.5);
    let hit = held.hit(at, &env()).expect("held 3.5 mm clear, so the 4 mm shank is inside it");
    assert!((hit.into - 3.0).abs() < 1e-9, "3 mm in: {hit:?}");
}

/// A keep-out the job never reaches does nothing at all: no hit, no finding, no change to the
/// plan. This is the card's "a keep-out outside the stock footprint does nothing" test.
#[test]
fn a_keep_out_outside_the_stock_footprint_does_nothing() {
    let far = box_at("chuck", [180.0, 180.0, 0.0], [220.0, 220.0, 40.0], 2.0);
    let moves = [
        ([0.0, 0.0, 5.0], [30.0, 0.0, 5.0]),
        ([30.0, 0.0, -3.0], [-30.0, 20.0, -3.0]),
        ([0.0, 0.0, 20.0], [0.0, 0.0, -5.0]),
    ];
    for (from, to) in moves {
        assert!(sweep_hit(&[far.clone()], from, to, &env()).is_none(), "a move near the blank met a volume across the table: {from:?} -> {to:?}");
    }
}

/// The envelope is a solid of revolution from the tip **up to the spindle**, not to the end of the
/// cutter: above the flutes it is the shank, and above the stated overall length it is the collet
/// nut and holder. So there is no height over the work where the tool is not there, and the only
/// way a volume is clear is sideways — which is why a clamp bolted *beside* a deep pass is the
/// dangerous one and a tall clamp is worse than a short one.
#[test]
fn the_envelope_reaches_from_the_tip_to_the_spindle_so_only_sideways_distance_clears_a_volume() {
    // A volume above everything the cutter is: the holder is still there at 40 mm above the tip.
    let high = box_at("gantry", [-20.0, -20.0, 40.0], [20.0, 20.0, 60.0], 0.0);
    let hit = sweep_hit(&[high], [0.0, 0.0, -2.0], [10.0, 0.0, -2.0], &env());
    assert!(hit.is_some(), "the Ø8 holder is at 40 mm above the tip, so this is inside it");

    // The same volume past the holder's own 4 mm radius is clear: the move ends at x = 10, and
    // the widest part of the tool is 4 mm across from there.
    let beside = box_at("gantry", [20.0, -20.0, 40.0], [40.0, 20.0, 60.0], 0.0);
    assert!(
        sweep_hit(&[beside], [0.0, 0.0, -2.0], [10.0, 0.0, -2.0], &env()).is_none(),
        "10 mm past the last point of the move is outside the holder"
    );
}

// ---------------------------------------------------------------------------------------------
// resolve: what a job will not accept

#[test]
fn a_keep_out_needs_a_name_and_its_own_name() {
    let unnamed = [CamKeepOut::default()];
    let e = resolve(&unnamed, [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("no name");
    assert!(e.contains("has no name"), "{e}");

    let mut a = spec("rear clamp");
    a.min = [-10.0, -10.0, 0.0];
    a.max = [-5.0, -5.0, 10.0];
    let mut b = a.clone();
    b.name = "REAR CLAMP".to_string();
    let e = resolve(&[a, b], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("two names");
    assert!(e.contains("two keep-outs are called"), "{e}");
}

#[test]
fn a_box_inside_out_and_a_margin_below_zero_are_refused_by_name() {
    let mut inside_out = spec("rear clamp");
    inside_out.min = [0.0, 0.0, 0.0];
    inside_out.max = [-5.0, 10.0, 10.0];
    let e = resolve(&[inside_out], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("inside out");
    assert!(e.contains("inside out"), "{e}");

    let mut negative = spec("rear clamp");
    negative.min = [-10.0, -10.0, 0.0];
    negative.max = [-5.0, -5.0, 10.0];
    negative.margin = -1.0;
    let e = resolve(&[negative], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("negative margin");
    assert!(e.contains("cannot be negative"), "{e}");

    let mut unknown = spec("rear clamp");
    unknown.kind = "wedge".to_string();
    let e = resolve(&[unknown], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("unknown kind");
    assert!(e.contains("is not a shape this build knows"), "{e}");
}

#[test]
fn a_body_that_is_the_fixture_becomes_its_own_box() {
    let mut body = spec("fixture plate");
    body.kind = "body".to_string();
    body.body = "clamp".to_string();
    let find = |name: &str| (name == "clamp").then_some(([40.0, 40.0, 10.0], [60.0, 50.0, 20.0]));
    let out = resolve(&[body.clone()], [160.0, 160.0, 26.0], &stock_frame, &find, &[]).expect("resolved");
    assert_eq!(out[0].bounds(), [40.0, 40.0, 10.0, 60.0, 50.0, 20.0]);

    let e = resolve(&[body], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &[]).expect_err("no such body");
    assert!(e.contains("no body by that name"), "{e}");
}

#[test]
fn a_keep_out_that_covers_the_whole_blank_is_refused_rather_than_cutting_nothing() {
    // A box round the whole 100 x 100 x 20 blank: no program can cut the part without entering
    // it, so it is refused where it is declared instead of refusing every operation later.
    let mut everywhere = spec("fixture");
    everywhere.min = [-50.0, -50.0, -20.0];
    everywhere.max = [50.0, 50.0, 20.0];
    let e = resolve(&[everywhere], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect_err("covers the blank");
    assert!(e.contains("covers the whole blank"), "{e}");

    // A clamp over one corner of the same blank is exactly what a keep-out is for.
    let mut corner = spec("front clamp");
    corner.min = [-50.0, -50.0, -20.0];
    corner.max = [-20.0, -20.0, 20.0];
    let out = resolve(&[corner], [100.0, 100.0, 20.0], &stock_frame, &no_bodies, &[]).expect("a corner clamp is fine");
    assert_eq!(out.len(), 1);
}

#[test]
fn a_clamp_bolted_into_a_plate_hole_takes_its_axis_from_the_plate() {
    use crate::cmd::cam_verify::Hole;
    // The plate's own table says where Q6 is. A clamp declared on it does not restate that
    // position — it states how wide and how tall the clamp's body is, and the hole supplies the
    // rest. The id is carried through on the resolved volume, because that is what tells the
    // check the hole is occupied.
    let holes = [Hole { id: "Q6".to_string(), x: -82.5, y: 10.0, d: 5.5 }];
    let mut clamp = spec("rear clamp");
    clamp.plate_hole = "q6".to_string();
    clamp.diameter = 12.0;
    clamp.z = [-2.0, 20.0];
    let out = resolve(&[clamp.clone()], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect("a clamp in a hole");
    assert_eq!(out[0].plate_hole, "q6", "the hole is carried on the volume");
    assert_eq!(out[0].bounds(), [-88.5, 4.0, -2.0, -76.5, 16.0, 20.0], "the axis is the hole's, not a retyped number");
    assert_eq!(out[0].view().plate_hole, "q6", "and the sheet and viewport see it too");

    // A hole the plate does not have is refused by name, with the plate's own ids to choose from.
    let mut lost = clamp.clone();
    lost.plate_hole = "Q9".to_string();
    let e = resolve(&[lost], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect_err("no such hole");
    assert!(e.contains("Q9") && e.contains("its holes are Q6"), "{e}");

    // A shape that is not a cylinder standing in the hole cannot be bolted into one.
    let mut boxed = clamp.clone();
    boxed.kind = "box".to_string();
    let e = resolve(&[boxed], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect_err("a box in a hole");
    assert!(e.contains("vertical cylinder"), "{e}");

    // A clamp whose width or height is unsaid is not a volume anything can be kept out of.
    let mut thin = clamp.clone();
    thin.diameter = 0.0;
    let e = resolve(&[thin], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect_err("no width");
    assert!(e.contains("no `diameter`"), "{e}");
    let mut flat = clamp.clone();
    flat.z = [3.0, 3.0];
    let e = resolve(&[flat], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect_err("no height");
    assert!(e.contains("bottom and top"), "{e}");

    // A centre that disagrees with the hole is two answers to one question.
    let mut two_places = clamp;
    two_places.centre = [0.0, 10.0];
    let e = resolve(&[two_places], [160.0, 160.0, 26.0], &stock_frame, &no_bodies, &holes).expect_err("two centres");
    assert!(e.contains("drop `centre`"), "{e}");
}

// ---------------------------------------------------------------------------------------------
// the plan: round an area, over a rapid, never through a cut

#[test]
fn clip_cuts_the_footprint_out_of_a_region_so_the_path_goes_round() {
    let square = Region::new(vec![vec![P2::new(-20.0, -20.0), P2::new(20.0, -20.0), P2::new(20.0, 20.0), P2::new(-20.0, 20.0)]]);
    let before = square.area().abs();
    let keep = box_at("rear clamp", [-15.0, 10.0, -5.0], [-2.0, 25.0, 8.0], 1.0);
    let (cut, took) = clip(&square, &[keep.clone()], &env(), 5.0, 1.5).expect("clipped");
    assert_eq!(took, vec!["rear clamp".to_string()]);
    assert!(cut.area().abs() < before - 1.0, "the region kept its full area: {} vs {before}", cut.area().abs());
    // The region the operation clears no longer contains the corner the keep-out stands on, and
    // the rest of it is untouched.
    assert!(!cut.contains(P2::new(-10.0, 15.0)), "the keep-out's own corner is still in the region");
    assert!(cut.contains(P2::new(10.0, -10.0)), "the rest of the region went with it");

    // A keep-out no part of the tool can reach over this pass changes nothing at all: this one is
    // under the work table, where nothing the spindle holds goes.
    let under = box_at("bed", [-15.0, 10.0, -200.0], [-2.0, 25.0, -180.0], 1.0);
    let (same, took) = clip(&square, &[under], &env(), 5.0, 1.5).expect("clipped");
    assert!(took.is_empty());
    assert!((same.area().abs() - before).abs() < 1e-9);
}

#[test]
fn a_rapid_that_would_cross_a_keep_out_is_retracted_over_it() {
    let keep = box_at("rear clamp", [-5.0, -5.0, 0.0], [5.0, 5.0, 12.0], 1.0);
    let mut o = op(vec![
        // Plunge to cutting depth, rapid straight across the clamp at that depth.
        Segment::Rapid { to: [-20.0, 0.0, -2.0] },
        Segment::Rapid { to: [20.0, 0.0, -2.0] },
    ]);
    let lifted = route(&mut o, &[keep.clone()], &env(), 100.0, 0.0).expect("routed");
    assert_eq!(lifted, 1, "the crossing rapid was retracted: {:?}", o.segments);
    // The plunge is one move, and the crossing becomes three: up, across, down.
    assert_eq!(o.segments.len(), 4, "{:?}", o.segments);
    let across = o.segments[2].to();
    assert!(across[2] > 12.0 + 1.0, "the crossing is over the top of the clamp, margin included: {across:?}");
    assert!((across[0] - 20.0).abs() < 1e-9, "it crosses to where the segment was going: {across:?}");
    // And it comes back down to exactly the point the program asked for, not to the clearance.
    let down = o.segments[3].to();
    assert!((down[0] - 20.0).abs() < 1e-9 && (down[2] + 2.0).abs() < 1e-9, "the last leg puts the tool where it was going: {down:?}");
    // And nothing is left inside it.
    assert!(first_hit(&o, &[keep], &env()).is_none());
}

#[test]
fn a_feed_in_the_air_is_lifted_over_a_volume_and_the_same_feed_below_the_top_is_refused() {
    // A clamp standing 12 mm proud with 1 mm of margin, and a feed that crosses it at +5: the
    // approach to a face is a feed in air, and refusing it would refuse every job with a clamp on
    // the table.
    let keep = box_at("rear clamp", [-5.0, -5.0, 0.0], [5.0, 5.0, 12.0], 1.0);
    let mut air = op(vec![
        Segment::Feed { to: [-20.0, 0.0, 5.0], feed: 1200.0, air_reentry: false },
        Segment::Feed { to: [20.0, 0.0, 5.0], feed: 1200.0, air_reentry: false },
    ]);
    let lifted = route(&mut air, &[keep.clone()], &env(), 100.0, 0.0).expect("a feed in air is routed");
    assert_eq!(lifted, 1);
    // The crossing is a rapid over the top, and the leg that lands is still the feed it was.
    assert!(matches!(air.segments[2], Segment::Rapid { .. }), "over the top at a rapid: {:?}", air.segments);
    assert!(matches!(air.segments[3], Segment::Feed { .. }), "and it lands at the feed it had: {:?}", air.segments);
    assert!(first_hit(&air, &[keep.clone()], &env()).is_none(), "{:?}", air.segments);

    // The same feed at -1 is below the top of the blank: it is cutting, and a cut through steel is
    // refused by name rather than lifted.
    let mut cut = op(vec![
        Segment::Feed { to: [-20.0, 0.0, -1.0], feed: 900.0, air_reentry: false },
        Segment::Feed { to: [20.0, 0.0, -1.0], feed: 900.0, air_reentry: false },
    ]);
    let e = route(&mut cut, &[keep], &env(), 100.0, 0.0).expect_err("a cut through the clamp");
    assert!(e.contains("rear clamp"), "{e}");
}

#[test]
fn a_cut_that_has_to_enter_a_keep_out_is_refused_by_name() {
    let keep = box_at("rear clamp", [-5.0, -5.0, -8.0], [5.0, 5.0, 2.0], 0.5);
    let mut o = op(vec![
        Segment::Feed { to: [-20.0, 0.0, -3.0], feed: 900.0, air_reentry: false },
        Segment::Feed { to: [20.0, 0.0, -3.0], feed: 900.0, air_reentry: false },
    ]);
    let e = route(&mut o, &[keep], &env(), 100.0, 0.0).expect_err("a cut through the clamp");
    assert!(e.contains("in the way of `pocket-1`"), "{e}");
    assert!(e.contains("rear clamp"), "the volume is named: {e}");
    assert!(e.contains("refused rather than cut around"), "and so is the refusal: {e}");
}

#[test]
fn a_lift_past_the_spindle_clearance_is_refused_too() {
    // A clamp 140 mm tall: crossing it needs a lift above the 135 mm the spindle has.
    let keep = box_at("chuck", [-100.0, -5.0, 0.0], [100.0, 5.0, 140.0], 1.0);
    let mut o = op(vec![Segment::Rapid { to: [-20.0, 0.0, -2.0] }, Segment::Rapid { to: [20.0, 0.0, -2.0] }]);
    let e = route(&mut o, &[keep], &env(), 135.0, 0.0).expect_err("no way over it");
    assert!(e.contains("would have to lift"), "{e}");
    assert!(e.contains("past the 135.0 mm the spindle has"), "{e}");
    assert!(e.contains("chuck"), "the volume is named: {e}");
}

#[test]
fn a_cylinder_is_its_own_footprint() {
    let keep = KeepOut {
        name: "chuck".to_string(),
        shape: Shape::Cylinder { centre: [0.0, 30.0], radius: 4.0, z: [-2.0, 20.0] },
        role: Role::KeepOut,
        plate_hole: String::new(),
        margin: 1.0,
    };
    // Straight over its axis, below its top: inside.
    assert!(sweep_hit(&[keep.clone()], [-10.0, 30.0, -1.0], [10.0, 30.0, -1.0], &env()).is_some());
    // A move 3 mm off the axis: the tip's own radius stops short of the 4 mm radius, but the Ø8
    // shank above it does not, and the whole tool is what is checked.
    assert!(sweep_hit(&[keep.clone()], [-10.0, 33.0, -1.0], [10.0, 33.0, -1.0], &env()).is_some());
    // 10 mm away it clears the widest part of the tool (4 mm) and its margin (1 mm).
    assert!(sweep_hit(&[keep], [-10.0, 40.0, -1.0], [10.0, 40.0, -1.0], &env()).is_none());
}

// ---------------------------------------------------------------------------------------------
// the fixtures: the same algebra, the other question

/// **A vise jaw is an L, not its box.** A jaw declared as a prism is solid exactly where its
/// profile is solid, so the step the parallel sits on is empty above it: a cut over the step
/// clears the jaw that the box around the profile would refuse. That difference is the whole
/// reason a setup declares the solid instead of an axis-aligned box it guessed at.
#[test]
fn a_vise_jaw_declared_as_a_prism_is_the_l_it_is_and_not_its_box() {
    // `[x, z]` for a jaw running front to back: a 2 mm back wall standing from the table to 8 mm
    // above the blank's top, and a 4 mm step at its foot that reaches 4 mm further into the work.
    let profile = vec![[-8.0, -10.0], [-2.0, -10.0], [-2.0, -2.0], [-6.0, -2.0], [-6.0, 8.0], [-8.0, 8.0]];
    let jaw = KeepOut {
        name: "vise jaw".to_string(),
        shape: Shape::Prism { profile: profile.clone(), axis: Axis::Y, span: [-20.0, 20.0] },
        role: Role::Fixture,
        plate_hole: String::new(),
        margin: 0.0,
    };
    // The tip 2 mm above the step, its axis 4 mm inside the jaw's footprint — over the step, where
    // there is no steel above z = −2 except the back wall, 2 mm away and clear of the cutter.
    let over_the_step = [-4.0, 0.0, 0.0];
    assert!(jaw.hit(over_the_step, &env()).is_none(), "the step is empty above z = -2: {jaw:?}");
    let boxed = box_at("vise jaw", [-8.0, -20.0, -10.0], [-2.0, 20.0, 8.0], 0.0);
    assert!(
        boxed.hit(over_the_step, &env()).is_some(),
        "the box around the L refuses a cut the real jaw allows — which is what a guessed box costs"
    );

    // Six millimetres lower the same axis is in the step itself: the cutter meets the jaw's face.
    let step = jaw.hit([-4.0, 0.0, -6.0], &env()).expect("the step is solid below z = -2");
    assert!((step.into - 2.0).abs() < 1e-9, "the widest section decides how deep it goes: {step:?}");
    assert_eq!(step.part, Part::Shank, "the Ø8 shank reaches the jaw's face further than the Ø3 cutter: {step:?}");

    // And a pass further in, beside the back wall, is met by it too.
    assert!(jaw.hit([-7.0, 0.0, 4.0], &env()).is_some(), "the back wall stands 14 mm proud of the step");

    // The prism's own extents are the profile's, and its footprint is the box the planner would
    // subtract: a plan that clears the box clears the jaw.
    assert_eq!(jaw.bounds(), [-8.0, -20.0, -10.0, -2.0, 20.0, 8.0]);
    let foot = jaw.footprint(0.0);
    assert_eq!(foot.len(), 4, "a prism's footprint is one rectangle: {foot:?}");
    assert!(foot.contains(&P2::new(-8.0, -20.0)) && foot.contains(&P2::new(-2.0, 20.0)), "{foot:?}");
}

/// A fixture is resolved into the job's frame with the **fixture** role, which is what keeps it out
/// of the planner's routing list: the planner routes round a keep-out, and the check sweeps the
/// whole tool against a fixture. Same shape, same algebra, a different reader.
#[test]
fn a_fixture_is_resolved_with_the_fixture_role_so_the_planner_never_routes_round_it() {
    let mut jaw = spec("vise jaw");
    jaw.kind = "box".to_string();
    jaw.min = [-60.0, -30.0, -10.0];
    jaw.max = [-52.0, 30.0, 8.0];
    let out = super::resolve(&[jaw.clone()], [100.0, 60.0, 10.0], &stock_frame, &no_bodies, &[], Role::Fixture)
        .expect("a jaw off the blank's edge");
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].role, Role::Fixture, "the check's list, not the planner's");
    assert_eq!(out[0].name, "vise jaw");

    // The same declaration as a keep-out is the same volume with the other role: the geometry is
    // not duplicated, so the two can never disagree about where the steel is.
    let kept = super::resolve(&[jaw], [100.0, 60.0, 10.0], &stock_frame, &no_bodies, &[], Role::KeepOut).expect("a keep-out");
    assert_eq!(kept[0].role, Role::KeepOut);
    assert_eq!(kept[0].bounds(), out[0].bounds(), "one geometry, two readers");
}

#[test]
fn arc_bulge_rejects_clear_endpoint_chord() {
    let clamp = [box_at("jaw", [-0.05, 9.95, -2.0], [0.05, 10.05, 1.0], 0.0)];
    let mut path = op(vec![
        Segment::Rapid { to: [-10., 0., 0.] },
        Segment::Arc {
            to: [10., 0., -1.],
            arc: cam_core::model::ArcSpec::new([0., 0.], true),
            feed: None,
        },
    ]);
    assert!(sweep_hit(&clamp, [-10., 0., 0.], [10., 0., -1.], &env()).is_none());
    assert!(first_hit(&path, &clamp, &env()).is_some());
    assert!(route(&mut path, &clamp, &env(), 50., 0.).is_err());
    if let Segment::Arc { arc, .. } = &mut path.segments[1] {
        arc.clockwise = false;
    }
    assert!(first_hit(&path, &clamp, &env()).is_none());
}

#[test]
fn viewer_helix_uses_operation_feed_and_absolute_start_z() {
    let mut path = op(vec![
        Segment::Feed {
            to: [-10., 0., 0.],
            feed: 100.,
            air_reentry: false,
        },
        Segment::Arc {
            to: [10., 0., -2.],
            arc: cam_core::model::ArcSpec::new([0., 0.], true),
            feed: None,
        },
    ]);
    path.settings.feed = 800.;
    let mut moves = Vec::new();
    crate::cmd::cam::push_moves(&path, 1, 1., &mut None, 0.01, &mut moves, &mut Vec::new());
    let arcs: Vec<_> = moves.iter().filter(|m| m.kind == "arc").collect();
    assert!(arcs.len() > 3);
    for (i, m) in arcs.iter().enumerate() {
        assert_eq!(m.feed, 800.);
        assert!((m.end[2] + 2. * (i + 1) as f64 / arcs.len() as f64).abs() < 1e-8);
    }
}

#[test]
fn full_circle_viewer_turns_in_the_commanded_direction() {
    for cw in [true, false] {
        let path = op(vec![
            Segment::Rapid { to: [10., 0., 0.] },
            Segment::Arc { to: [10., 0., -2.], arc: cam_core::model::ArcSpec::new([0., 0.], cw), feed: None },
        ]);
        let mut moves = Vec::new();
        crate::cmd::cam::push_moves(&path, 1, 1., &mut None, 0.01, &mut moves, &mut Vec::new());
        assert_eq!(moves.iter().find(|m| m.kind == "arc").unwrap().end[1] < 0., cw);
        assert!((moves.last().unwrap().end[2] + 2.).abs() < 1e-9);
    }
}

#[test]
fn wave21_overhead_keepout_blocks_thermal_lift() {
    use cam_core::ops::thermal::{Channel, evacuate};
    let mut cut = op(vec![
        Segment::Feed { to: [0., 0., -2.], feed: 240., air_reentry: false },
        Segment::Feed { to: [24., 0., -2.], feed: 240., air_reentry: false },
    ]);
    // The clamp clears the narrow shank at cutting height. The wider flute enters on ascent.
    let clamp = [box_at("overhead", [15., 0.6, 14.], [17., 0.7, 16.], 0.)];
    let env = sections(0.75, 0.5, Some(12.), Some(30.), 3.);
    assert!(first_hit(&cut, &clamp, &env).is_none());
    evacuate(&mut cut.segments, 5., 240., 120., |_| Some(Channel { crest: 0., band: 1.5 })).unwrap();
    assert!(first_hit(&cut, &clamp, &env).is_some());
}
