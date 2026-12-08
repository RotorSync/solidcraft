//! Measurement harness: how many clearance moves does each op emit per depth level?
//!
//! Counts three things over an emitted path:
//!
//! * `up`     — rapid segments that end above the stock top (z > 0).
//! * `lift`   — a rapid that starts below `safe_z` and ends at or above it: the cutter was in
//!              the material and is now clear.
//! * `air`    — a `lift` that the next move undoes at the same X/Y: up, and straight back down.
//!
//! `air` is the reported bug. `up` is what a program's cost grows with.

use cam_core::geom::{Bounds, P2, P3};
use cam_core::model::Segment;
use cam_core::ops::{adaptive, contour, face, pocket, trace};
use cam_core::region::Region;
use cam_core::tool::{Settings, Tool, ToolType};

const EPS: f64 = 1e-6;

fn square(side: f64) -> Region {
    Region::rect(Bounds::new(
        P2::new(-side / 2.0, -side / 2.0),
        P2::new(side / 2.0, side / 2.0),
    ))
}

fn tool() -> Tool {
    let mut t = Tool::new("T1", ToolType::Flat, 6.0);
    // Eight passes of 3 mm is 24 mm deep; the default 12 mm flute would be refused.
    t.flute_length = 40.0;
    t
}

struct Counts {
    segs: usize,
    up: usize,
    lift: usize,
    air: usize,
    air_at: Vec<usize>,
}

fn count(segs: &[Segment], safe: f64) -> Counts {
    let mut prev = P3::new(0.0, 0.0, 0.0);
    let mut c = Counts {
        segs: segs.len(),
        up: 0,
        lift: 0,
        air: 0,
        air_at: Vec::new(),
    };
    for (i, s) in segs.iter().enumerate() {
        let to = P3::from_array(s.to());
        if matches!(s, Segment::Rapid { .. }) && to.z > 1e-9 {
            c.up += 1;
            let is_lift = prev.z < safe - EPS && to.z >= safe - EPS && prev.xy().dist(to.xy()) <= EPS;
            if is_lift {
                c.lift += 1;
                // does the very next move put the cutter back down at this same X/Y?
                if let Some(next) = segs.get(i + 1) {
                    let n = P3::from_array(next.to());
                    if n.z < to.z - EPS && n.xy().dist(to.xy()) <= EPS {
                        c.air += 1;
                        c.air_at.push(i);
                    }
                }
            }
        }
        prev = to;
    }
    c
}

fn report(name: &str, segs: &[Segment], safe: f64) {
    let c = count(segs, safe);
    println!(
        "{name:<34} segs={:<4} up={:<3} lift={:<3} air={:<3} air_at={:?}",
        c.segs, c.up, c.lift, c.air, c.air_at
    );
}

fn main() {
    let t = tool();
    let mut st = Settings::default();
    st.safe_z = 5.0;
    st.retract_z = 10.0;
    st.stepdown = 3.0;
    println!(
        "safe_z={} retract_z={} stepdown={} plunge={} feed={}",
        st.safe_z, st.retract_z, st.stepdown, st.plunge, st.feed
    );

    let part = square(40.0);
    let stock = Bounds::new(P2::new(-50.0, -30.0), P2::new(50.0, 30.0));

    for levels in [1.0_f64, 2.0, 4.0, 8.0] {
        let depth = -3.0 * levels;
        println!("--- {levels} level(s), depth {depth}");
        let req = contour::ContourRequest::new("c", &t, st, &part, contour::Side::Outside, depth);
        report("contour", &contour::plan(&req).expect("contour").segments, st.safe_z);

        let preq = pocket::PocketRequest::new("p", &t, st, &part, depth);
        report("pocket", &pocket::plan(&preq).expect("pocket").segments, st.safe_z);

        let mut st1 = st;
        st1.stepdown = 1.0;
        let freq = face::FaceRequest::new("f", &t, st1, stock, depth.min(-3.0));
        report("face", &face::plan(&freq).expect("face").segments, st.safe_z);

        let mut areq = adaptive::AdaptiveRequest::new("a", &t, st, &part, depth);
        areq.axial_depth = Some(3.0);
        report("adaptive", &adaptive::plan(&areq).expect("adaptive").segments, st.safe_z);

        use cam_core::geom::Prim;
        let path = vec![
            Prim::line(P2::new(-20.0, -20.0), P2::new(20.0, -20.0)),
            Prim::line(P2::new(20.0, -20.0), P2::new(20.0, 20.0)),
            Prim::line(P2::new(20.0, 20.0), P2::new(-20.0, 20.0)),
            Prim::line(P2::new(-20.0, 20.0), P2::new(-20.0, -20.0)),
        ];
        let treq = trace::TraceRequest::new("t", &t, st, &path, depth);
        report("trace", &trace::plan(&treq).expect("trace").segments, st.safe_z);
    }
}