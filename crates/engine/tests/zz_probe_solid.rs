//! TEMPORARY probe: what the E13g solid really has under the Ø26.6 opening.
//! Not part of the suite; deleted before the fix lands.

use serde_json::{Value, json};
use solidcraft_engine::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

type Tri = [[f64; 3]; 3];

/// Möller–Trumbore: distance along `dir` (unit) from `o` to the triangle, if any.
fn hit(o: [f64; 3], dir: [f64; 3], t: &Tri) -> Option<f64> {
    let e1 = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
    let e2 = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
    let p = [dir[1] * e2[2] - dir[2] * e2[1], dir[2] * e2[0] - dir[0] * e2[2], dir[0] * e2[1] - dir[1] * e2[0]];
    let det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = [o[0] - t[0][0], o[1] - t[0][1], o[2] - t[0][2]];
    let u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) * inv;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = [s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2], s[0] * e1[1] - s[1] * e1[0]];
    let v = (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    Some((e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv)
}

#[test]
fn probe_the_solid_under_the_opening() {
    let mut s = Session::default();
    let dir = std::env::temp_dir().join(format!("solidcraft-probe-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("scratch");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("cam/e13g-setupA.solidcraft")).expect("write");
    run(&mut s, "doc.open", json!({ "path": design }));

    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    println!("JOB frame: {}", job.get("frame").cloned().unwrap_or(Value::Null));
    println!("JOB face_z: {:?}", job.get("face_z"));
    let body_name = job["body"].as_str().unwrap_or("").to_string();

    let state = s.world_state().expect("world state");
    let body = state
        .bodies
        .iter()
        .find(|b| b.name == body_name || b.name.contains("Open CASCADE"))
        .unwrap_or_else(|| panic!("bodies: {:?}", state.bodies.iter().map(|b| b.name.clone()).collect::<Vec<_>>()));
    println!("BODY {} size={:?}", body.name, body.body.size());
    let mesh = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord(0.05)).expect("mesh");
    println!("MESH positions={} triangles={}", mesh.positions.len(), mesh.triangles.len());

    let (fx, fy, ftop) = match job.get("frame") {
        Some(f) => (
            f["centre"][0].as_f64().unwrap_or(0.0),
            f["centre"][1].as_f64().unwrap_or(0.0),
            f["top"].as_f64().unwrap_or(0.0),
        ),
        None => (0.0, 0.0, 0.0),
    };
    println!("SOLIDFRAME centre=({fx:.3},{fy:.3}) top={ftop:.3}");

    let tris: Vec<Tri> = mesh
        .triangles
        .iter()
        .filter_map(|t| {
            let a = mesh.positions.get(t[0] as usize)?;
            let b = mesh.positions.get(t[1] as usize)?;
            let c = mesh.positions.get(t[2] as usize)?;
            Some([[a.x, a.y, a.z], [b.x, b.y, b.z], [c.x, c.y, c.z]])
        })
        .collect();

    // The opening's centre in the stock frame, from the planner's own debug output.
    let (lx, ly) = (3.31_f64, -0.70_f64);

    // Vertical rays straight down: every crossing, ^ = up-facing (enter), v = down-facing (leave).
    for r in [0.0, 2.0, 5.0, 8.0, 11.0, 12.5, 13.0, 13.5, 14.0, 15.0, 16.0, 17.0, 17.6, 18.5, 21.0, 25.0, 30.0, 40.0] {
        let o = [fx + lx + r, fy + ly, ftop + 20.0];
        let mut hits: Vec<(f64, f64)> = Vec::new();
        for t in &tris {
            if let Some(d) = hit(o, [0.0, 0.0, -1.0], t) {
                let z = o[2] - d;
                let nz = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
                hits.push((z, nz));
            }
        }
        hits.sort_by(|p, q| q.0.total_cmp(&p.0));
        let list: Vec<String> = hits
            .iter()
            .map(|(z, nz)| format!("{:.2}{}", z - ftop, if *nz > 0.0 { "^" } else { "v" }))
            .collect();
        println!("r={r:5.1} hits(stock_z): {}", list.join(" "));
    }

    // Slices across the part at z levels: '#' where the solid is, one glyph per 2 mm in x.
    for z_stock in [-8.0_f64, -12.0, -16.5, -17.5, -18.0, -20.0, -24.0] {
        let z = ftop + z_stock;
        let mut glyphs = String::new();
        let mut x = fx - 70.0;
        while x <= fx + 70.0 {
            let o = [x, fy + ly, z];
            let mut n = 0i32;
            for t in &tris {
                if let Some(d) = hit(o, [1.0, 0.0, 0.0], t) {
                    if d > 1e-9 {
                        n += 1;
                    }
                }
            }
            glyphs.push(if n % 2 != 0 { '#' } else { '.' });
            x += 2.0;
        }
        println!("SLICE z={z_stock:6.1}: {glyphs}");
    }
}