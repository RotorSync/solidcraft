//! Temporary probe: count clearance lifts per op at N depth levels. Deleted before handoff.

use cam_core::geom::{Bounds, P2, P3};
use cam_core::model::Segment;
use cam_core::ops::{adaptive, contour, face, pocket, trace};
use cam_core::region::Region;
use cam_core::tool::{Settings, Tool, ToolType};

fn square(side: f64) -> Region {
    Region::rect(Bounds::new(
        P2::new(-side / 2.0, -side / 2.0),
        P2::new(side / 2.0, side / 2.0),
    ))
}

fn tb() -> Tool {
    Tool::new("T1", ToolType::Flat, 6.0)
}

fn report(name: &str, segs: &[Segment], safe: f64) {
    let mut prev: Option<P3> = None;
    let mut lifts = 0;
    let mut z_above = 0;
    let mut round_trips = 0;
    let mut rapids: Vec<(usize, P3, P3)> = Vec::new();
    for (i, s) in segs.iter().enumerate() {
        let to = P3::from_array(s.to());
        let from = prev.unwrap_or(P3::new(0.0, 0.0, 0.0));
        if let Segment::Rapid { .. } = s {
            rapids.push((i, from, to));
            if to.z > 1e-9 {
                z_above += 1;
                if from.z < safe - 1e-6 {
                    lifts += 1;
                }
            }
        }
        prev = Some(to);
    }
    println!("--- {name}: {} segs", segs.len());
    for (i, from, to) in &rapids {
        let next = segs.get(i + 1).map(|s| P3::from_array(s.to()));
        let back_down_in_place = next.is_some_and(|n| {
            n.z < to.z - 1e-6 && n.xy().dist(to.xy()) <= 1e-6 && to.z >= safe - 1e-6
        });
        if back_down_in_place {
            round_trips += 1;
        }
        println!(
            "  rapid {i}: ({:.4},{:.4},{:.4}) -> ({:.4},{:.4},{:.4}){}",
            from.x,
            from.y,
            from.z,
            to.x,
            to.y,
            to.z,
            if back_down_in_place {
                "   <-- RETURNS DOWN IN PLACE"
            } else {
                ""
            }
        );
    }
    println!("  lifts={lifts} z_above={z_above} round_trips={round_trips}");
}

fn main() {
    let tool = tb();
    let mut st = Settings::default();
    st.safe_z = 5.0;
    st.retract_z = 10.0;
    st.stepdown = 3.0;
    println!(
        "settings: safe_z={} retract_z={} stepdown={} plunge={} feed={}",
        st.safe_z, st.retract_z, st.stepdown, st.plunge, st.feed
    );

    let part = square(40.0);
    let req = contour::ContourRequest::new("c1", &tool, st, &part, contour::Side::Outside, -12.0);
    let op = contour::plan(&req).expect("contour");
    report("contour 4 levels", &op.segments, st.safe_z);

    let preq = pocket::PocketRequest::new("p1", &tool, st, &part, -12.0);
    let pop = pocket::plan(&preq).expect("pocket");
    report("pocket 4 levels", &pop.segments, st.safe_z);

    let stock = Bounds::new(P2::new(-50.0, -30.0), P2::new(50.0, 30.0));
    let mut st1 = st;
    st1.stepdown = 1.0;
    let freq = face::FaceRequest::new("f1", &tool, st1, stock, -3.0);
    let fop = face::plan(&freq).expect("face");
    report("face 3 levels", &fop.segments, st.safe_z);

    let mut areq = adaptive::AdaptiveRequest::new("a1", &tool, st, &part, -12.0);
    areq.axial_depth = Some(3.0);
    let aop = adaptive::plan(&areq).expect("adaptive");
    report("adaptive 4 levels", &aop.segments, st.safe_z);

    use cam_core::geom::Prim;
    let path = vec![
        Prim::line(P2::new(-20.0, -20.0), P2::new(20.0, -20.0)),
        Prim::line(P2::new(20.0, -20.0), P2::new(20.0, 20.0)),
        Prim::line(P2::new(20.0, 20.0), P2::new(-20.0, 20.0)),
        Prim::line(P2::new(-20.0, 20.0), P2::new(-20.0, -20.0)),
    ];
    let treq = trace::TraceRequest::new("t1", &tool, st, &path, -12.0);
    let top = trace::plan(&treq).expect("trace");
    report("trace 4 levels", &top.segments, st.safe_z);
}