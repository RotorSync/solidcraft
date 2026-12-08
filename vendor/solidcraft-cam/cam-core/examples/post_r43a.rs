//! Reproduce the r43a blank job (`~/3d-design/r43a-blank/r43a_blank_job.solidcraft`) at the
//! cam-core level and write the `toolpath.json` the post consumes, plus the numbers the card asks
//! for: `cut_mm`, `min_z` and the modelled clock.
//!
//! The job document (`document.json` in the `.solidcraft` zip) is the source of every number here:
//!
//! ```text
//! stock    47.824 x 25.673 x 9.525 mm, material aluminum_6061, part_offset 0
//! part     42.649 x 20.498 x 9.525 box  (features[0])
//! tool     T1 3.175 mm flat, 2 flutes, 12000 rpm
//! cut      feed 800, plunge 200, stepdown 1.0 (per-op 3.0), stepover 2.0
//! contour-1 outside, depth 9.525, tabs 4 x 3.0 wide x 0.4 high, start 45 deg
//! safe_z 5.0, retract_z 10.0
//! ```
//!
//! `cargo run --example post_r43a -- <out.json>`

use cam_core::geom::{Bounds, P2};
use cam_core::model::{Stock, Toolpath, Segment};
use cam_core::ops::contour::{self, Side, Tabs};
use cam_core::region::Region;
use cam_core::tool::{Settings, Tool, ToolType};

fn main() {
    let out = std::env::args().nth(1).unwrap_or_else(|| "/tmp/r43a.json".into());

    let tool = Tool::new("T1", ToolType::Flat, 3.175)
        .with_flutes(2)
        .with_rpm(12_000.0);
    let mut settings = Settings::default();
    settings.feed = 800.0;
    settings.plunge = 200.0;
    settings.stepdown = 3.0;
    settings.stepover = 2.0;
    settings.safe_z = 5.0;
    settings.retract_z = 10.0;

    let stock = Stock::new([47.824, 25.673, 9.525], "aluminum_6061");
    let part = Region::rect(Bounds::new(
        P2::new(-42.649 / 2.0, -20.498 / 2.0),
        P2::new(42.649 / 2.0, 20.498 / 2.0),
    ));

    let mut req = contour::ContourRequest::new("contour-1", &tool, settings, &part, Side::Outside, -9.525);
    req.tabs = Some(Tabs {
        count: 4,
        width: 3.0,
        height: 0.4,
        start_deg: 45.0,
    });
    let op = contour::plan(&req).expect("the job's own contour plans");

    let mut job = Toolpath::new(stock, vec![tool.clone()]);
    job.operations.push(op.clone());

    let json = serde_json::to_string_pretty(&job).expect("serialises");
    std::fs::write(&out, json).expect("writes the toolpath");

    let est = cam_core::estimate::estimate(&job);
    let rapids = op
        .segments
        .iter()
        .filter(|s| matches!(s, Segment::Rapid { .. }))
        .count();
    let lifts = {
        let mut n = 0;
        let mut prev = P2::new(0.0, 0.0);
        let mut z = 0.0_f64;
        for s in &op.segments {
            let to = s.to();
            let at = P2::new(to[0], to[1]);
            if matches!(s, Segment::Rapid { .. }) && at.dist(prev) <= 1e-6 && to[2] > z + 1e-6 {
                n += 1;
            }
            prev = at;
            z = to[2];
        }
        n
    };
    println!("segments    {}", op.segments.len());
    println!("rapids      {rapids}");
    println!("vertical lifts {lifts}");
    println!("cut_mm      {:.6}", op.feed_length());
    println!("min_z       {:.6}", op.min_z());
    println!("clock       {}", est.clock());
    println!("seconds     {:.3}", est.minutes() * 60.0);
    println!("toolpath    {out}");
}