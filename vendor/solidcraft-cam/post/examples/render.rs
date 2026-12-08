//! Render a `toolpath.json` to G-code on stdout.
//!
//! ```sh
//! cargo run -p post --example render -- <file.json> [carvera|grbl] [--arcs] [--chords] [--g54]
//! ```
//!
//! `--arcs` / `--chords` override the post's own arc default, and `--g54` asks the Carvera
//! post to select `G54` once at the top. The point of the flags is measurement: the same
//! job through both arc modes is the only honest way to say what linearising costs.

use post::{load, CarveraPost, GrblPost, PostProcessor};

fn main() {
    let mut which: Option<String> = None;
    let mut path: Option<String> = None;
    let mut arcs: Option<bool> = None;
    let mut g54 = false;
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--arcs" => arcs = Some(true),
            "--chords" => arcs = Some(false),
            "--g54" => g54 = true,
            other if other.starts_with("--") => fail(&format!("unknown flag {other:?}")),
            other if path.is_none() => path = Some(other.to_string()),
            other => which = Some(other.to_string()),
        }
    }
    let path = path.unwrap_or_else(usage);
    let which = which.unwrap_or_else(|| "carvera".to_string());

    let json = std::fs::read_to_string(&path).unwrap_or_else(|e| fail(&format!("{path}: {e}")));
    let job = load(&json).unwrap_or_else(|e| fail(&e.to_string()));

    let post: Box<dyn PostProcessor> = match which.as_str() {
        "grbl" => Box::new(match arcs {
            Some(false) => GrblPost::new().with_chords(),
            Some(true) | None => GrblPost::new(),
        }),
        "carvera" => {
            let mut p = match arcs {
                Some(true) => CarveraPost::new().with_arcs(),
                Some(false) | None => CarveraPost::new(),
            };
            if g54 {
                p = p.with_work_offset("G54");
            }
            Box::new(p)
        }
        other => fail(&format!("unknown post {other:?}: expected carvera or grbl")),
    };

    let text = match post.render(&job) {
        Ok(t) => t,
        Err(e) => fail(&e.to_string()),
    };
    print!("{text}");

    for line in post.prerun(&job).unwrap_or_default() {
        eprintln!("prerun: {line}");
    }
}

fn usage() -> String {
    fail("usage: render <toolpath.json> [carvera|grbl] [--arcs|--chords] [--g54]")
}

fn fail(msg: &str) -> ! {
    eprintln!("render: {msg}");
    std::process::exit(2);
}