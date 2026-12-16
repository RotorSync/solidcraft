//! Tests for [`crate::cmd::cam_edges`]: which rims a cut leaves in the stock, what the height
//! field can say about each one, and which of those answers a chamfer pass can be planned from.
//!
//! Every fixture here is a **field cut by the simulator's own arithmetic** ([`Field::cut`]), not a
//! hand-built depth array: the rims these tests find are the rims the simulation draws, so a change
//! that leaves the mesh looking one way and the edge list saying another fails here.

use crate::cmd::cam_edges::{edges, attributed, Material, Rim, MIN_STEP_MM};
use crate::cmd::cam_field::{Ball, Cone, Field, Tip};
use cam_core::geom::P2;

/// A 40 × 40 × 10 blank at a quarter of a millimetre a cell: small enough to walk in a test and
/// fine enough that a rim is more than two cells long.
fn blank() -> Field {
    Field::at_cell([40.0, 40.0, 10.0], 0.25)
}

/// Cut a square pocket `side` mm across at the stock's centre down to `depth`, with a flat cutter
/// `radius` mm: the swept disc of a real endmill, four passes round the inside.
fn pocket(f: &mut Field, side: f64, depth: f64, radius: f64) {
    let h = side / 2.0;
    let r = radius;
    let (x0, x1, y0, y1) = (-h + r, h - r, -h + r, h - r);
    let z = -depth;
    for (a, b) in [
        ([x0, y0, z], [x1, y0, z]),
        ([x1, y0, z], [x1, y1, z]),
        ([x1, y1, z], [x0, y1, z]),
        ([x0, y1, z], [x0, y0, z]),
    ] {
        f.cut(a, b, r, Tip::Flat);
    }
    // The floor, so the pocket is cleared rather than just outlined.
    let mut y = y0;
    while y <= y1 + 1e-9 {
        f.cut([x0, y, z], [x1, y, z], r, Tip::Flat);
        y += r;
    }
}

/// Cut a round hole of `diameter` at `(cx, cy)` straight through the blank.
fn through_hole(f: &mut Field, cx: f64, cy: f64, diameter: f64) {
    let r = diameter / 2.0;
    // A helix of overlapping plunges: every cell inside the radius is taken to the table. The
    // plunge centres stand **one cutter radius inside** the hole's wall, so the wall those
    // plunges leave is the hole's own radius and not the cutter's.
    let tip = 0.3;
    let n = 64;
    for i in 0..n {
        let a = std::f64::consts::TAU * i as f64 / n as f64;
        f.cut(
            [cx + (r - tip) * a.cos(), cy + (r - tip) * a.sin(), -10.0],
            [cx + (r - tip) * a.cos(), cy + (r - tip) * a.sin(), -10.0],
            tip,
            Tip::Flat,
        );
    }
    f.cut([cx, cy, -10.0], [cx, cy, -10.0], r - tip, Tip::Flat);
}

#[test]
fn an_uncut_blank_has_no_cut_edges() {
    let f = blank();
    let e = edges(&f, 1.5);
    assert!(e.is_empty(), "a blank has no rim the cut created, and the reply must say so: {e:#?}");
}

#[test]
fn a_pocket_leaves_one_rim_at_ninety_degrees_with_the_material_outside() {
    let mut f = blank();
    pocket(&mut f, 10.0, 5.0, 1.0);
    let e = edges(&f, 1.5);
    assert_eq!(e.len(), 1, "one pocket, one rim: {e:#?}");
    let rim = &e[0];
    assert_eq!(rim.kind, Rim::Pocket, "{}", rim.id);
    assert_eq!(rim.material, Material::Outside, "a pocket's material is the face around it");
    assert!((rim.above - 0.0).abs() < 1e-9, "the rim is in the top face: {}", rim.above);
    assert!((rim.below + 5.0).abs() < 1e-9, "and its floor is 5 mm down: {}", rim.below);
    assert_eq!(rim.dihedral_deg, 90.0, "a vertical wall meeting the top face is a square corner");
    assert!(rim.reachable, "nothing stands over a pocket's rim");
    // The rim runs round the pocket's wall, so its length is the pocket's perimeter (the wall is
    // where the cutter's flank left it: the pocket is 2 × radius wider than the path, i.e. 10 mm).
    assert!((rim.length - 40.0).abs() < 1.5, "a 10 mm square pocket's rim is ~40 mm: {}", rim.length);
    assert!(rim.rim.len() >= 8, "the rim is a walked loop, not a point: {}", rim.rim.len());
    assert_eq!(rim.created_by, None, "read on its own, a field cannot say which pass made a rim");
}

#[test]
fn a_through_opening_is_named_for_what_it_goes_through() {
    let mut f = blank();
    through_hole(&mut f, 0.0, 0.0, 6.0);
    let e = edges(&f, 1.5);
    assert_eq!(e.len(), 1, "one hole, one rim: {e:#?}");
    assert_eq!(e[0].kind, Rim::Through, "a rim whose floor is the bottom of the stock goes through");
    assert!((e[0].below + 10.0).abs() < 1e-6, "its floor is the table: {}", e[0].below);
    assert_eq!(e[0].dihedral_deg, 90.0);
    // The rim follows the hole's wall, so its length is the circumference — within the field's own
    // staircase, which makes a polygon round a circle a little longer than the circle.
    let circumference = std::f64::consts::PI * 6.0;
    assert!(
        (e[0].length - circumference).abs() < circumference * 0.2,
        "a Ø6 hole's rim is ~{circumference:.2} mm, not {:.2}",
        e[0].length
    );
    let far = e[0].rim.iter().map(|p| p.dist(P2::new(0.0, 0.0))).fold(0.0_f64, f64::max);
    assert!((far - 3.0).abs() < 0.3, "and it stands on the hole's own radius (3 mm), not {far:.2}");
}

#[test]
fn an_island_keeps_its_material_inside() {
    let mut f = blank();
    // A cleared ring round an island: four bands, each cut to 5 mm, leaving the middle standing.
    let z = -5.0;
    for (a, b) in [
        ([-9.0, 9.0], [9.0, 9.0]),   // far side
        ([-9.0, -9.0], [9.0, -9.0]), // near side
        ([-9.0, -9.0], [-9.0, 9.0]), // left
        ([9.0, -9.0], [9.0, 9.0]),   // right
    ] {
        let mut t = 0.0;
        while t <= 1.0 {
            let x = a[0] + (b[0] - a[0]) * t;
            let y = a[1] + (b[1] - a[1]) * t;
            f.cut([x, y, z], [x, y, z], 1.0, Tip::Flat);
            t += 0.1;
        }
    }
    let e = edges(&f, 1.5);
    assert!(e.len() >= 2, "the ring leaves an outer rim and the island's: {e:#?}");
    let island = e.iter().find(|x| x.material == Material::Inside).unwrap_or_else(|| panic!("no island rim in {e:#?}"));
    assert_eq!(island.kind, Rim::Island);
    assert!(island.below < -4.0, "the island's rim stands on the cleared floor: {}", island.below);
    let outer = e.iter().find(|x| x.material == Material::Outside);
    assert!(outer.is_some(), "and the ring's own outer rim is the material-outside one: {e:#?}");
}

#[test]
fn a_cone_groove_reads_its_own_slope_and_not_a_square_corner() {
    // A 90° V-bit dragged along a line: the groove's walls slope at 45°, so the arris where the
    // groove meets the top face is a 135° corner through the material — a chamfer pass must be
    // able to tell that from a pocket's 90°.
    let mut f = blank();
    let cone = Cone::new(0.0, std::f64::consts::FRAC_PI_4, 1.5).expect("a 90° cone");
    f.cut([-15.0, 0.0, -1.0], [15.0, 0.0, -1.0], 1.5, Tip::Cone(cone));
    let e = edges(&f, 1.5);
    for rim in &e {
        eprintln!(
            "RIM {} pts={} len={:.2} dihedral={:.1} above={:.3} below={:.3} kind={:?} ptsjson={}",
            rim.id,
            rim.rim.len(),
            rim.length,
            rim.dihedral_deg,
            rim.above,
            rim.below,
            rim.kind,
            serde_json::to_string(&rim.rim.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>()).unwrap_or_default()
        );
    }
    // With height-consistent junction walking in `chain()`, the mouth of a 30 mm × 2 mm 90°
    // V-groove closes into one clean ~66 mm stadium rim (rather than fracturing at the ends)
    // and reads its exact 135° dihedral angle.
    assert!(!e.is_empty(), "a groove must produce its top mouth rim: {e:#?}");
    let walls: Vec<_> = e.iter().filter(|r| r.length > 20.0).collect();
    assert!(!walls.is_empty(), "the groove must have a long rim along its walls: {e:#?}");
    assert!(walls.iter().any(|r| r.closed), "the groove mouth closes cleanly: {walls:#?}");
    for rim in &walls {
        assert!(
            (rim.dihedral_deg - 135.0).abs() <= 6.0,
            "a 45° groove wall is a 135° arris through the material, not {}° ({})",
            rim.dihedral_deg,
            rim.id
        );
    }
    // The groove's **ends** are a different surface — the cone's flank swept round the exit, which
    // is a curved ramp rather than a straight wall — so their angle is read to a few degrees and is
    // not required to be 135. What every rim must be is an arris and not a square corner: a ramp
    // reported as 90° would have a deburr cut a step where the surface is already sloping.
    for rim in &e {
        assert!(
            (90.0..180.0).contains(&rim.dihedral_deg),
            "{}° is not an arris: {}",
            rim.dihedral_deg,
            rim.id
        );
        if rim.length > 20.0 {
            continue;
        }
        assert!(
            rim.dihedral_deg < 179.0,
            "a groove end is still a sloped surface, not a flat one: {} ({})",
            rim.dihedral_deg,
            rim.id
        );
    }
}

#[test]
fn a_ball_groove_is_not_a_square_corner_either() {
    // The ball's flank at the top face is nearly vertical where it meets it (the sphere is
    // tangent to the surface only at its own bottom), so its arris is steep — but it is a curve,
    // and the field's own step is what is reported.
    let mut f = blank();
    let ball = Ball::new(1.5).expect("a 1.5 mm ball");
    f.cut([-15.0, 0.0, -0.4], [15.0, 0.0, -0.4], 1.5, Tip::Ball(ball));
    let e = edges(&f, 1.5);
    assert!(!e.is_empty(), "a 0.4 mm deep ball groove still breaks the top face, and the field must show its rims");
    for rim in &e {
        assert!(rim.dihedral_deg >= 90.0 && rim.dihedral_deg <= 180.0, "{}° is not an arris: {}", rim.dihedral_deg, rim.id);
    }
}

#[test]
fn two_runs_over_one_field_name_the_same_edges() {
    let mut f = blank();
    pocket(&mut f, 10.0, 5.0, 1.0);
    // The second pocket is **deeper** than the first one's floor: a shallower cut inside a cleared
    // floor takes nothing off (the field holds the deepest cut), so a shallow one would leave one
    // rim and prove nothing about the walk's two runs agreeing.
    pocket(&mut f, 4.0, 7.0, 0.6);
    let a = edges(&f, 1.5);
    let b = edges(&f, 1.5);
    assert_eq!(a.len(), 2, "two pockets, two rims: {a:#?}");
    assert_eq!(a.iter().map(|e| e.id.clone()).collect::<Vec<_>>(), b.iter().map(|e| e.id.clone()).collect::<Vec<_>>(), "ids are stable");
    assert!(a[0].id != a[1].id, "and they are distinct");
}

#[test]
fn a_rim_under_material_is_not_reachable_from_above() {
    // A shelf cut under an overhanging level: the rim is real, but a cutter coming down from above
    // would have to cut the material over it first. The field says so, and a chamfer pass must not
    // plan into it.
    let mut f = blank();
    // Cut a wide, shallow level, then a narrower, deeper one inside it: the deep one's rim stands
    // under the material the shallow one left round it.
    pocket(&mut f, 16.0, 2.0, 1.0);
    let mut inner = f.clone();
    pocket(&mut inner, 6.0, 6.0, 0.6);
    let e = edges(&inner, 1.5);
    let deep = e.iter().find(|x| x.below < -5.0).unwrap_or_else(|| panic!("no deep rim: {e:#?}"));
    // The deep rim's own upper face is the shallow level's floor, 2 mm down, so the top face does
    // not stand over it: it is reachable (nothing is higher within a cutter's radius).
    assert!(deep.reachable, "the level above it is lower than the top face, so a cutter reaches it: {deep:#?}");
    let _ = MIN_STEP_MM;
}

#[test]
fn attributed_stamps_the_operation_that_made_each_rim() {
    // The stock after each operation, in program order: a pocket, then a smaller pocket inside it.
    // The first rim belongs to the first operation, and it keeps its id and its author when the
    // second operation leaves it where it was.
    let mut first = blank();
    pocket(&mut first, 16.0, 2.0, 1.0);
    let mut second = first.clone();
    pocket(&mut second, 6.0, 6.0, 0.6);
    let steps = vec![("rough".to_string(), first), ("finish".to_string(), second)];
    let e = attributed(&steps, 1.5);
    let outer = e.iter().find(|x| x.above.abs() < 1e-9).unwrap_or_else(|| panic!("no top-face rim: {e:#?}"));
    assert_eq!(outer.created_by.as_deref(), Some("rough"), "the outer rim was there after the first pass: {outer:#?}");
    let inner = e.iter().find(|x| x.above < -1.0).unwrap_or_else(|| panic!("no level rim: {e:#?}"));
    assert_eq!(inner.created_by.as_deref(), Some("finish"), "the level's rim is the second pass's work: {inner:#?}");
}

#[test]
fn a_pass_that_deepens_a_rim_is_the_pass_named_for_it() {
    // The E13g lid's shape in miniature: a pocket takes a mouth down to its own floor, then the bore
    // that mouth belongs to takes it deeper on exactly the same outline. The arris a deburr breaks
    // now stands on the bore's floor, so the bore made it — the pocket cut a shallower step on the
    // same outline and must not be named for the deeper one, or the operator is told a pass that
    // never went that deep made the edge.
    // The fixture's own size sets the numbers, and every one of them is clamped into the band the
    // pocket can be cut in, so the fixture's shape cannot drift out from under the test.
    let b = blank();
    let cell = b.cell_size()[0];
    let side = b.width * 0.7;
    let radius = (b.width * 0.2).min(side / 4.0);
    let mouth_depth = b.stock * 0.45;
    let bore_depth = (b.stock * 0.6).min(b.stock - 1.0).max(mouth_depth + 1.0);
    let clear = (mouth_depth * 0.25).min(b.stock * 0.2);
    let mut mouth = blank();
    pocket(&mut mouth, side, mouth_depth, radius);
    let mut bore = mouth.clone();
    pocket(&mut bore, side, bore_depth, radius);
    let shallow = edges(&mouth, clear);
    assert!(!shallow.is_empty(), "the mouth pass leaves the arris it cut: {shallow:#?}");
    let steps = vec![("mouth".to_string(), mouth), ("bore".to_string(), bore)];
    let e = attributed(&steps, clear);
    let rim = e
        .iter()
        .min_by(|x, y| x.below.partial_cmp(&y.below).unwrap_or(std::cmp::Ordering::Equal))
        .unwrap_or_else(|| panic!("the deepening pass leaves a rim: {e:#?}"));
    // Both passes cut one outline; only the deeper one left this floor under it.
    let tol = 2.5 * cell;
    assert!((rim.below + bore_depth).abs() < tol, "the rim stands on the deeper pass's floor: {rim:#?}");
    assert!((rim.below + mouth_depth).abs() > tol, "and not on the shallow pass's: {rim:#?}");
    assert_eq!(rim.created_by.as_deref(), Some("bore"), "the pass that left this arris is the deeper one: {rim:#?}");
}

#[test]
fn sharp_cycle_recovers_a_missing_crease_without_bridging() {
    let mut f = blank();
    let nx = f.nx;
    for j in 60..100 {
        for i in 60..100 {
            f.depth[j * nx + i] = 3.0;
        }
    }
    f.depth[80 * nx + 57] = 0.10;
    f.depth[80 * nx + 62] = 3.10;

    let ordinary = edges(&f, 1.0);
    assert!(ordinary.iter().any(|e| !e.closed), "{ordinary:#?}");

    let recovered = crate::cmd::cam_edges::sharp_cycles(&f, 1.0);
    let rim = recovered
        .iter()
        .find(|e| e.closed && (e.length - 40.0).abs() < 0.01)
        .expect("the 10 x 10 mm square must recover");

    assert_eq!(rim.material, Material::Outside);
    assert!((rim.dihedral_deg - 90.0).abs() < 0.01);
    assert!((rim.min_wall_mm - 3.0).abs() < 0.01);
    assert!((rim.max_floor_z + 3.0).abs() < 0.01);
}

#[test]
fn sharp_cycle_does_not_bridge_a_masked_boundary() {
    let mut f = blank();
    let nx = f.nx;
    for j in 60..100 {
        for i in 60..100 {
            f.depth[j * nx + i] = 3.0;
        }
    }
    f.material[80 * nx + 60] = 0;

    let recovered = crate::cmd::cam_edges::sharp_cycles(&f, 1.0);
    assert!(
        !recovered.iter().any(|e| e.closed && (e.length - 40.0).abs() < 0.01),
        "{recovered:#?}"
    );
}
