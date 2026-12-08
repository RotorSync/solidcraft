//! Dump the emitted segments of one op at one level count: `cargo run --example dump_segs -- pocket 2`

use cam_core::geom::{Bounds, P2, P3};
use cam_core::model::{Operation, Segment};
use cam_core::ops::{adaptive, contour, face, pocket, trace};
use cam_core::region::Region;
use cam_core::tool::{Settings, Tool, ToolType};

fn square(side: f64) -> Region {
    Region::rect(Bounds::new(
        P2::new(-side / 2.0, -side / 2.0),
        P2::new(side / 2.0, side / 2.0),
    ))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let which = args.get(1).cloned().unwrap_or_else(|| "pocket".into());
    let levels: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(2.0);

    let mut tool = Tool::new("T1", ToolType::Flat, 6.0);
    tool.flute_length = 40.0;
    let mut st = Settings::default();
    st.stepdown = 3.0;
    let part = square(40.0);
    let depth = -3.0 * levels;

    let op: Operation = match which.as_str() {
        "contour" => {
            let req = contour::ContourRequest::new("c", &tool, st, &part, contour::Side::Outside, depth);
            contour::plan(&req).expect("contour")
        }
        "contour-lead" => {
            let mut req =
                contour::ContourRequest::new("c", &tool, st, &part, contour::Side::Outside, depth);
            req.lead_in = Some(trace::Lead {
                kind: trace::LeadKind::Line,
                size: 3.0,
                side: None,
            });
            contour::plan(&req).expect("contour with a lead")
        }
        "pocket" => {
            let mut req = pocket::PocketRequest::new("p", &tool, st, &part, depth);
            req.entry = cam_core::entry::EntryMode::Plunge;
            pocket::plan(&req).expect("pocket")
        }
        "adaptive" => {
            let mut req = adaptive::AdaptiveRequest::new("a", &tool, st, &part, depth);
            req.entry = cam_core::entry::EntryMode::Plunge;
            req.engagement = 1.5;
            adaptive::plan(&req).expect("adaptive")
        }
        "face" => {
            let stock = Bounds::new(P2::new(-50.0, -30.0), P2::new(50.0, 30.0));
            let req = face::FaceRequest::new("f", &tool, st, stock, depth);
            face::plan(&req).expect("face")
        }
        _ => {
            use cam_core::geom::Prim;
            let path = vec![
                Prim::line(P2::new(0.0, 0.0), P2::new(20.0, 0.0)),
                Prim::line(P2::new(20.0, 0.0), P2::new(20.0, 20.0)),
                Prim::line(P2::new(20.0, 20.0), P2::new(0.0, 20.0)),
                Prim::line(P2::new(0.0, 20.0), P2::new(0.0, 0.0)),
            ];
            let req = trace::TraceRequest::new("t", &tool, st, &path, depth);
            trace::plan(&req).expect("trace")
        }
    };

    let mut prev = P3::new(0.0, 0.0, 0.0);
    for (i, s) in op.segments.iter().enumerate() {
        let to = P3::from_array(s.to());
        println!(
            "{i:>4} {:<5} ({:>8.4},{:>8.4},{:>8.4}) -> ({:>8.4},{:>8.4},{:>8.4})",
            s.kind(),
            prev.x,
            prev.y,
            prev.z,
            to.x,
            to.y,
            to.z
        );
        prev = to;
    }
    let _ = Segment::Rapid {
        to: [0.0, 0.0, 0.0],
    };
}