//! Render a `toolpath.json` with the Carvera post: `cargo run --example post_json -- in.json out.nc`

use post::model::Toolpath;
use post::{CarveraPost, PostProcessor};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let src = args.get(1).expect("in.json");
    let out = args.get(2).expect("out.nc");
    let text = std::fs::read_to_string(src).expect("reads the toolpath");
    let job: Toolpath = serde_json::from_str(&text).expect("parses the toolpath");
    let gcode = CarveraPost::new().render(&job).expect("posts");
    std::fs::write(out, &gcode).expect("writes the program");
    println!("wrote {out}: {} lines", gcode.lines().count());
}