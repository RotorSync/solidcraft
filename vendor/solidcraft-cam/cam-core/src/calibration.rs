//! Pure ball-centre metrology. All lengths share one Cartesian frame (mm).
use serde::Deserialize;
use serde_json::{json, Value};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measurements {
    pub kind: String,
    pub tip: f64,
    pub tolerance: f64,
    pub corner: Option<String>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    pub bottom: Option<f64>,
    pub nominal: Option<f64>,
    pub hits: Option<[f64; 4]>,
    pub search: Option<[f64; 4]>,
    pub points: Option<[[f64; 2]; 4]>,
    pub edge: Option<Vec<[f64; 2]>>,
    pub rotary: Option<Vec<[f64; 3]>>,
    pub half_size: Option<[f64; 2]>,
    pub reference: Option<[f64; 2]>,
    pub dialect: Option<String>,
}

type Answer = Result<(Value, f64, bool), &'static str>;
fn sane(x: f64) -> bool {
    x.is_finite() && x.abs() <= 1e6
}
fn peak(a: impl Iterator<Item = f64>) -> f64 {
    a.map(f64::abs).fold(0., f64::max)
}

impl Measurements {
    /// Corner signs come from the document corner vocabulary.
    pub fn solve(&self, signs: Option<[f64; 2]>) -> Value {
        let r = self.tip / 2.;
        let answer = if !(r > 0. && sane(r) && self.tolerance > 0. && sane(self.tolerance))
            || [self.x, self.y, self.z, self.bottom, self.nominal]
                .into_iter()
                .flatten()
                .any(|x| !sane(x))
            || self.nominal.is_some_and(|x| x <= 0.)
        {
            Err("invalid measurement, tip or tolerance")
        } else {
            match self.kind.as_str() {
                "corner" | "center" | "centre" | "flat" | "z_top" | "skew" => self.flat(r, signs),
                "bore" | "boss" | "pin" => self.round(r),
                "rotary" => self.axis(r),
                _ => Err("unknown calibration kind"),
            }
        };
        match answer {
            Err(reason) => json!({"status":"refused","reason":reason,"adjustment":null}),
            Ok((data, error, partial)) => {
                let status = if error > self.tolerance {
                    "out_of_tolerance"
                } else if partial {
                    "partial"
                } else {
                    "solved"
                };
                let adjustment = if status != "solved" {
                    None
                } else if self.kind == "rotary" {
                    Some("Review machine axis alignment using dY and dZ. Keep blank eccentricity unchanged.")
                } else {
                    match self.dialect.as_deref().unwrap_or("carvera_community"){
 "carvera_community"=>Some("Review G10 L2 P0 absolute work offset in machine coordinates, including tool length for Z."),
 "grbl"=>Some("Review G10 L2 P1 absolute G54 offset in machine coordinates."),
 "carvera_stock"=>Some("Confirm Z at the controller after tool length calibration."),
 _=>None}
                };
                json!({"status":status,"result":data,"max_error":error,"adjustment":adjustment})
            }
        }
    }

    fn flat(&self, r: f64, signs: Option<[f64; 2]>) -> Answer {
        let top = self.z.map(|z| z - r);
        let thickness = top.zip(self.bottom).map(|(a, b)| a - b);
        if thickness.is_some_and(|h| h <= 0.) {
            return Err("bottom must lie below top");
        }
        let mut error = thickness
            .zip(self.nominal)
            .map_or(0., |(h, n)| (h - n).abs());
        let mut data = json!({"z_top":top,"thickness":thickness});
        let mut partial = self.nominal.is_some() && thickness.is_none();
        let mut any = top.is_some();
        if let Some([xl, xh, yl, yh]) = self.hits {
            if ![xl, xh, yl, yh].into_iter().all(sane) || xh - xl <= 2. * r || yh - yl <= 2. * r {
                return Err("invalid outside contacts");
            }
            data["center"] = json!([(xl + xh) / 2., (yl + yh) / 2.]);
            data["size"] = json!([xh - xl - 2. * r, yh - yl - 2. * r]);
            any = true;
        } else if matches!(self.kind.as_str(), "center" | "centre") {
            return Err("four outside hits required");
        }
        let [sx, sy] = signs.ok_or("unknown corner")?;
        let mut corner = self.x.zip(self.y).map(|(x, y)| [x - sx * r, y - sy * r]);
        if let Some(edge) = &self.edge {
            if !(2..=4096).contains(&edge.len()) || !edge.iter().flatten().copied().all(sane) {
                return Err("invalid edge samples");
            }
            let n = edge.len() as f64;
            let mx = edge.iter().map(|p| p[0]).sum::<f64>() / n;
            let my = edge.iter().map(|p| p[1]).sum::<f64>() / n;
            let xx = edge.iter().map(|p| (p[0] - mx).powi(2)).sum::<f64>();
            if xx < 1e-10 {
                return Err("edge needs X baseline");
            }
            let slope = edge.iter().map(|p| (p[0] - mx) * (p[1] - my)).sum::<f64>() / xx;
            let scale = slope.hypot(1.);
            let intercept = my - slope * mx;
            let residuals: Vec<_> = edge
                .iter()
                .map(|[x, y]| (y - slope * x - intercept) / scale)
                .collect();
            error = error.max(peak(residuals.iter().copied()));
            let face = intercept - sy * r * scale;
            data["edge"] = json!({"skew_deg":slope.atan().to_degrees(),"slope":slope,"intercept":face,"normal":[-slope/scale,1./scale],"residuals":residuals});
            // Intersect the compensated line with its perpendicular through the
            // measured ball centre on the adjacent edge.
            if let Some([x, y]) = self.x.zip(self.y).map(|(x, y)| [x, y]) {
                let cx = (x + slope * y - sx * r * scale - slope * face) / (scale * scale);
                corner = Some([cx, slope * cx + face]);
            }
            any = true;
        } else if self.kind == "skew" {
            return Err("edge samples required");
        }
        data["corner"] = json!(corner);
        partial |=
            self.kind == "corner" && corner.is_none() || self.kind == "z_top" && top.is_none();
        if !any && corner.is_none() {
            return Err("missing contacts");
        }
        Ok((data, error, partial))
    }

    fn round(&self, r: f64) -> Answer {
        let h = self
            .points
            .map(|p| [p[0][0], p[1][0], p[2][1], p[3][1]])
            .or(self.hits)
            .ok_or("four contacts required")?;
        let [xl, xh, yl, yh] = h;
        if !h.into_iter().all(sane) || xl >= xh || yl >= yh || self.hits.is_some_and(|a| a != h) {
            return Err("invalid opposed contacts");
        }
        let dr = if self.kind == "bore" { r } else { -r };
        let mut center = [(xl + xh) / 2., (yl + yh) / 2.];
        let mut diam = [xh - xl + 2. * dr, yh - yl + 2. * dr];
        let mut residuals = Vec::new();
        let mut chord = "assumed diametral";
        if let Some(p) = self.points {
            if !p.iter().flatten().copied().all(sane) {
                return Err("invalid XY point");
            }
            // Centred algebraic least squares: 2 q dot offset = |q|² - mean(|q|²).
            let mean = [0, 1].map(|i| p.iter().map(|q| q[i]).sum::<f64>() / 4.);
            let mut xx = 0.;
            let mut yy = 0.;
            let mut xy = 0.;
            let mut bx = 0.;
            let mut by = 0.;
            for [u, v] in p {
                let x = u - mean[0];
                let y = v - mean[1];
                let b = (x * x + y * y) / 2.;
                xx += x * x;
                yy += y * y;
                xy += x * y;
                bx += x * b;
                by += y * b;
            }
            let det = xx * yy - xy * xy;
            if det <= 1e-10 * (xx + yy).powi(2) {
                return Err("ill-conditioned circle");
            }
            center = [
                mean[0] + (bx * yy - by * xy) / det,
                mean[1] + (by * xx - bx * xy) / det,
            ];
            if !(xl < center[0] && center[0] < xh && yl < center[1] && center[1] < yh) {
                return Err("contacts do not straddle centre");
            }
            let radii = p.map(|[x, y]| (x - center[0]).hypot(y - center[1]) + dr);
            let mean = radii.iter().sum::<f64>() / 4.;
            residuals = radii.map(|v| v - mean).to_vec();
            diam = [radii[0] + radii[1], radii[2] + radii[3]];
            chord = "circle fit";
        }
        if diam.iter().any(|d| *d <= 0.) {
            return Err("nonpositive diameter");
        }
        let mean = (diam[0] + diam[1]) / 2.;
        let delta = self.nominal.map(|n| mean - n);
        let disagreement = (diam[0] - diam[1]).abs();
        if self.search.is_some_and(|a| !a.into_iter().all(sane)) {
            return Err("invalid search readings");
        }
        let repeat = self
            .search
            .map(|a| peak(a.into_iter().zip(h).map(|(s, p)| s - p)));
        let error = peak(residuals.iter().copied().chain([
            disagreement,
            delta.unwrap_or_default(),
            repeat.unwrap_or_default(),
        ]));
        Ok((
            json!({"center":center,"diameter_x":diam[0],"diameter_y":diam[1],"diameter":mean,"nominal_deviation":delta,"xy_disagreement":disagreement,"repeatability":repeat,"qualification":chord,"residuals":residuals}),
            error,
            false,
        ))
    }

    fn axis(&self, r: f64) -> Answer {
        let rows = self.rotary.as_ref().ok_or("missing rotary hits")?;
        let [hy, hz] = self
            .half_size
            .ok_or("pin radius or square half sizes required")?;
        let [ry, rz] = self.reference.ok_or("missing nominal machine centreline")?;
        if ![hy, hz, ry, rz].into_iter().all(sane)
            || hy <= 0.
            || hz <= 0.
            || rows.is_empty()
            || rows.len() > 4
        {
            return Err("invalid rotary dimensions");
        }
        let mut samples = Vec::new();
        let mut mask = 0;
        for &[a, y, z] in rows {
            if ![a, y, z].into_iter().all(sane) || ![0., 90., 180., 270.].contains(&a) {
                return Err("expected quadrant angles");
            }
            let i = (a / 90.) as u32;
            if mask & (1 << i) != 0 {
                return Err("duplicate angle");
            }
            mask |= 1 << i;
            let (w, h) = if i % 2 == 0 { (hy, hz) } else { (hz, hy) };
            let (s, c) = a.to_radians().sin_cos();
            samples.push([c, s, y + w + r - ry, z - h - r - rz]);
        }
        if mask & 5 != 5 {
            return Ok((json!({"missing":"A0/A180"}), 0., true));
        }
        // Balanced opposite pairs remove runout. Inverse rotate the deviations
        // to estimate a single eccentricity vector in the A0 frame.
        let n = samples.len() as f64;
        let avg = |i: usize| samples.iter().map(|v| v[i]).sum::<f64>() / n;
        let (mc, ms, my, mz) = (avg(0), avg(1), avg(2), avg(3));
        let den = n * (1. - mc * mc - ms * ms);
        let ey = samples
            .iter()
            .map(|[c, s, y, z]| (c - mc) * y + (s - ms) * z)
            .sum::<f64>()
            / den;
        let ez = samples
            .iter()
            .map(|[c, s, y, z]| (c - mc) * z - (s - ms) * y)
            .sum::<f64>()
            / den;
        let dy = my - mc * ey + ms * ez;
        let dz = mz - ms * ey - mc * ez;
        let residuals: Vec<_> = samples
            .iter()
            .map(|[c, s, y, z]| [y - dy - c * ey + s * ez, z - dz - s * ey - c * ez])
            .collect();
        let err = residuals
            .iter()
            .map(|[y, z]| y.hypot(*z))
            .fold(ey.hypot(ez).max(dy.hypot(dz)), f64::max);
        Ok((
            json!({"dY":dy,"dZ":dz,"eccentricity":[ey,ez],"runout_radius":ey.hypot(ez),"residuals":residuals,"redundant":n>2.}),
            err,
            mask != 5 && mask != 15,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn solve(v: Value) -> Value {
        serde_json::from_value::<Measurements>(v)
            .unwrap()
            .solve(Some([-1., -1.]))
    }
    #[test]
    fn wave20_flat_corner_center_thickness() {
        let a = solve(
            json!({"kind":"flat","tip":2,"tolerance":0.1,"x":-1,"y":-1,"z":7,"bottom":0,"hits":[-1,21,-1,11]}),
        );
        assert_eq!(a["result"]["corner"], json!([0., 0.]));
        assert_eq!(a["result"]["center"], json!([10., 5.]));
        assert_eq!(a["result"]["thickness"], 6.);
        assert!(
            solve(json!({"kind":"z_top","tip":2,"tolerance":0.1,"z":7}))["result"]["thickness"]
                .is_null()
        );
    }
    #[test]
    fn wave20_skew_normal_noise() {
        let a = solve(
            json!({"kind":"skew","tip":2,"tolerance":0.01,"edge":[[0,-1.414],[1,-0.415],[2,0.586]]}),
        );
        assert_eq!(a["status"], "solved");
        assert!((a["result"]["edge"]["skew_deg"].as_f64().unwrap() - 45.).abs() < 1e-8);
        assert!(a["result"]["edge"]["intercept"].as_f64().unwrap().abs() < 0.001);
    }
    #[test]
    fn wave20_bore_boss_pin() {
        for (kind, d) in [("pin", 8.), ("boss", 8.), ("bore", 12.)] {
            let a = solve(
                json!({"kind":kind,"tip":2,"tolerance":0.1,"points":[[-4,3],[4,3],[3,-4],[3,4]],"search":[-4.01,4,-4,4]}),
            );
            assert_eq!(a["result"]["diameter"], d);
            assert_eq!(a["status"], "solved");
        }
        let a = solve(json!({"kind":"bore","tip":2,"tolerance":0.1,"hits":[-4,4,-5,5]}));
        assert_eq!(a["status"], "out_of_tolerance");
        assert!(a["adjustment"].is_null());
        assert_eq!(
            solve(json!({"kind":"pin","tip":2,"tolerance":0.1,"hits":[0,1,0,1]}))["status"],
            "refused"
        );
    }
    #[test]
    fn wave20_rotary_quadrants() {
        let mut v = json!({"kind":"rotary","tip":2,"tolerance":0.5,"reference":[0,0],"half_size":[4,4],"rotary":[[0,-4.7,5.3],[180,-5.1,5.1]]});
        for four in [false, true] {
            if four {
                v["rotary"] = json!([
                    [0, -4.7, 5.3],
                    [180, -5.1, 5.1],
                    [90, -5., 5.401],
                    [270, -4.8, 5.]
                ])
            }
            let a = solve(v.clone());
            assert_eq!(a["status"], "solved");
            for (x, w) in [
                (&a["result"]["dY"], 0.1),
                (&a["result"]["dZ"], 0.2),
                (&a["result"]["eccentricity"][0], 0.2),
            ] {
                assert!((x.as_f64().unwrap() - w).abs() < 0.001)
            }
        }
        v["tolerance"] = json!(0.01);
        assert_eq!(solve(v)["status"], "out_of_tolerance");
    }
}
