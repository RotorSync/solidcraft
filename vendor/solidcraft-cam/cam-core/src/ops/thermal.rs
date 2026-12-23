//! Thermoplastic identity is independent of the availability of cutting data.
use crate::model::Segment;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resin {
    Cpvc,
    Pvc,
    Hdpe,
    Acrylic,
    Acetal,
    Abs,
    Polycarbonate,
    Nylon,
    Other,
}

pub fn resin(name: &str) -> Option<Resin> {
    use Resin::*;
    let lower = name.to_ascii_lowercase();
    let tokens = lower.split(|c: char| !c.is_ascii_alphanumeric());
    let has = |keys: &[&str]| tokens.clone().any(|t| keys.contains(&t));
    if has(&["aluminum", "aluminium", "6061", "7075", "steel", "wood", "mdf"]) {
        return None;
    }
    if has(&["cpvc"]) || has(&["chlorinated"]) && has(&["pvc"]) {
        return Some(Cpvc);
    }
    if has(&["pvc", "vinyl"]) {
        return Some(Pvc);
    }
    if has(&["hdpe"]) {
        return Some(Hdpe);
    }
    if has(&["acrylic", "pmma"]) {
        return Some(Acrylic);
    }
    if has(&["pom", "delrin", "acetal"]) {
        return Some(Acetal);
    }
    if has(&["abs"]) {
        return Some(Abs);
    }
    if has(&["polycarbonate", "polycarb", "pc"]) {
        return Some(Polycarbonate);
    }
    if has(&["nylon", "pa6", "pa66"]) {
        return Some(Nylon);
    }
    has(&["plastic", "ldpe", "uhmwpe", "ptfe", "petg", "polyethylene"]).then_some(Other)
}

impl Resin {
    /// Screening target for lateral engagement. Keep axial thrust limits independent.
    pub fn target(self, nominal: f64) -> f64 {
        if self == Self::Cpvc {
            nominal.min(0.040)
        } else {
            nominal * 0.8
        }
    }
}

pub const SHED_SECONDS: f64 = 4.0;

#[derive(Clone, Copy, Debug)]
pub struct Channel {
    pub crest: f64,
    pub band: f64,
}

/// Probe opposing local walls, including diagonal slots. The caller excludes
/// through cuts and returns the surviving wall height, never the blank bounds.
pub fn channel(x: f64, y: f64, floor: f64, d: f64, wall: impl Fn(f64, f64) -> Option<f64>) -> Option<Channel> {
    if !(0.0..=2.5).contains(&d) || d == 0.0 {
        return None;
    }
    let mut best: Option<Channel> = None;
    for i in 0..8 {
        let (sy, cx) = (f64::from(i) * std::f64::consts::PI / 8.).sin_cos();
        let side = |sign: f64| {
            (5..=35).find_map(|k| {
                let r = f64::from(k) / 10.;
                let z = wall(x + cx * r * d * sign, y + sy * r * d * sign)?;
                (z - floor >= d - 1e-6).then_some((r, z))
            })
        };
        let (Some((a, l)), Some((b, r))) = (side(1.), side(-1.)) else {
            continue;
        };
        let crest = l.min(r);
        let depth = (crest - floor) / d;
        let width = a + b;
        // A deep tail can be wider than 2D yet deeper than its opening.
        // Bound the search so a broad open pocket stays outside the screen.
        if width > depth.max(2.0) + 0.1 || depth < 2. && width > 1.8 + 1e-6 {
            continue;
        }
        let band = if depth >= 3. || width <= 1.5 + 1e-6 { d * 0.5 } else { d };
        best = Some(best.map_or(Channel { crest, band }, |old| Channel { crest: old.crest.max(crest), band: old.band.min(band) }));
    }
    best
}

/// One post-planning pass for pocket, rest, adaptive and bore paths. Never
/// split an arc or a descending helix partway round. A flat-ended cutter
/// has swept the entire vertical column at every selected restart point.
pub fn evacuate(
    path: &mut Vec<Segment>,
    safe: f64,
    feed: f64,
    plunge: f64,
    mut local: impl FnMut([f64; 3]) -> Option<Channel>,
) -> crate::error::Result<()> {
    let mut origin = None;
    let mut helical = false;
    let mut start = None;
    let mut checkpoint = None;
    let mut time = 0.;
    let mut breaks = Vec::new();
    for (i, pair) in path.windows(2).enumerate() {
        let p = pair[0].to();
        let q = pair[1].to();
        let rate = match &pair[1] {
            Segment::Rapid { .. } | Segment::Feed { air_reentry: true, .. } => {
                if q[2] >= safe || p[2] >= safe {
                    start = None;
                    checkpoint = None;
                    time = 0.;
                }
                origin = None;
                continue;
            }
            Segment::Feed { feed, .. } => *feed,
            Segment::Arc { feed: f, .. } => f.unwrap_or(feed),
        };
        let xy = (q[0] - p[0]).hypot(q[1] - p[1]);
        let descending = q[2] < p[2] - 1e-9;
        let boundary = if descending && xy > 1e-8 {
            // Entry helices return to the initial XY after at least eight
            // descending chords. Ordinary linear ramps never close a turn.
            if origin.is_none() {
                helical = path[i..]
                    .windows(2)
                    .take_while(|w| matches!(w[1], Segment::Feed { air_reentry: false, .. }) && w[1].to()[2] < w[0].to()[2] - 1e-9)
                    .skip(7)
                    .any(|w| (w[1].to()[0] - p[0]).hypot(w[1].to()[1] - p[1]) < 1e-7);
            }
            let a = origin.get_or_insert(p);
            !helical || (a[0] - p[0]).hypot(a[1] - p[1]) < 1e-7
        } else {
            origin = None;
            true
        };
        if p[2] >= safe {
            continue;
        }
        let linear = matches!(pair[1], Segment::Feed { .. }) && xy > 1e-8 && (!descending || !helical);
        let point = |t: f64| std::array::from_fn::<_, 3, _>(|k| p[k] + (q[k] - p[k]) * t);
        if boundary {
            if let Some(c) = local(p) {
                let top = *start.get_or_insert(p[2].min(c.crest));
                if p[2] < c.crest {
                    // If the last complete turn crossed a limit, prefer the
                    // preceding legal checkpoint. Never divide a helix chord.
                    if top - p[2] > c.band + 1e-6 || time > SHED_SECONDS + 1e-6 {
                        if let Some((at, z, elapsed)) = checkpoint.take() {
                            breaks.push((at, None));
                            start = Some(z);
                            time -= elapsed;
                        }
                    }
                    if start.is_some_and(|z| z - p[2] >= c.band - 1e-6) || time >= SHED_SECONDS {
                        breaks.push((i, None));
                        start = Some(p[2]);
                        time = 0.;
                        checkpoint = None;
                    } else {
                        checkpoint = Some((i, p[2], time));
                    }
                }
            } else {
                // Do not charge an open head pocket to a later narrow tail.
                start = None;
                checkpoint = None;
                time = 0.;
                if !linear {
                    continue;
                }
            }
        }
        let run = if let Segment::Arc { arc, .. } = &pair[1] {
            let [x, y] = arc.center;
            let a = (p[1] - y).atan2(p[0] - x);
            let b = (q[1] - y).atan2(q[0] - x);
            let turn = if arc.clockwise { a - b } else { b - a }.rem_euclid(std::f64::consts::TAU);
            let angle = if turn < 1e-9 { std::f64::consts::TAU } else { turn };
            (p[0] - x).hypot(p[1] - y) * angle
        } else {
            xy
        };
        let seconds = run.hypot(q[2] - p[2]) * 60. / rate;
        if !seconds.is_finite() || seconds < 0. {
            return Err(crate::Error::geometry("invalid thermal cut duration"));
        }
        if linear && seconds > 1e-9 {
            // Walk the entire linear stroke so open-confined-open-confined
            // rasters reset across open spans without abandoning later slots.
            let stations = (xy / 0.25).ceil().clamp(1., 16384.) as usize;
            let dt = seconds / stations as f64;
            for j in 1..=stations {
                let t0 = (j - 1) as f64 / stations as f64;
                let t1 = j as f64 / stations as f64;
                let mid = point(0.5 * (t0 + t1));
                if let Some(c) = local(mid).filter(|c| mid[2] < c.crest) {
                    let prev_time = time;
                    let top = *start.get_or_insert(point(t0)[2].min(c.crest));
                    let next_time = prev_time + dt;
                    let end_pt = point(t1);
                    let time_hit = next_time >= SHED_SECONDS - 1e-9;
                    let band_hit = top - end_pt[2] >= c.band - 1e-6;
                    if time_hit || band_hit {
                        let frac_t = if time_hit {
                            ((SHED_SECONDS - prev_time) / dt).clamp(0., 1.)
                        } else {
                            1.
                        };
                        let dz_step = point(t0)[2] - end_pt[2];
                        let frac_b = if band_hit && dz_step > 1e-9 {
                            ((c.band - (top - point(t0)[2])) / dz_step).clamp(0., 1.)
                        } else {
                            1.
                        };
                        let frac = frac_t.min(frac_b);
                        let t_exact = t0 + (t1 - t0) * frac;
                        if t_exact > 1e-9 && t_exact < 1. - 1e-9 {
                            let split_at = point(t_exact);
                            if local(split_at).is_some_and(|cs| split_at[2] < cs.crest) {
                                if breaks.len() >= 100_000 {
                                    return Err(crate::Error::geometry("too many chip-clearing lifts"));
                                }
                                breaks.push((i, Some((split_at, rate))));
                                start = Some(split_at[2]);
                                checkpoint = None;
                                time = dt * (1. - frac);
                                continue;
                            }
                        }
                    }
                    time = next_time;
                } else {
                    start = None;
                    checkpoint = None;
                    time = 0.;
                }
            }
            continue;
        }
        time += seconds;
    }
    if breaks.is_empty() {
        return Ok(());
    }
    let mut out = Vec::with_capacity(path.len() + 3 * breaks.len());
    let mut next = breaks.into_iter().peekable();
    for (i, seg) in path.drain(..).enumerate() {
        let p = seg.to();
        out.push(seg);
        while let Some((_, split)) = next.next_if(|(at, _)| *at == i) {
            if let Some((to, feed)) = split {
                out.push(Segment::Feed { to, feed, air_reentry: false });
            }
            crate::emit::shed_chips(&mut out, split.map_or(p, |(to, _)| to), safe, plunge);
        }
    }
    *path = out;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wave21_material_families() {
        for m in [
            "CPVC",
            "PVC",
            "vinyl",
            "HDPE",
            "LDPE",
            "UHMWPE",
            "Acrylic",
            "PMMA",
            "POM-C",
            "Delrin",
            "acetal",
            "ABS",
            "polycarbonate",
            "PC",
            "nylon",
            "PA6",
            "PA66",
            "PTFE",
            "PETG",
        ] {
            assert!(resin(m).is_some(), "{m}");
        }
        for m in ["PCB", "aluminum_6061", "steel", "wood", "abstract", "pocket"] {
            assert_eq!(resin(m), None);
        }
        assert_eq!(resin("chlorinated PVC"), Some(Resin::Cpvc));
    }
    #[test]
    fn wave21_tail_vs_open_head() {
        let at = |x, z| channel(x, 0., z, 1.5, |u, v| (u.hypot(v) > 5.5 && v.abs() > 1.).then_some(0.));
        assert_eq!(at(9., -5.9).unwrap().band, 0.75);
        let tail = channel(0., 0., -5.9, 1.5, |_, y| (y.abs() >= 2.85).then_some(0.));
        assert!(tail.is_some());
        assert!(at(0., -5.9).is_none() && at(9., -0.9).is_none());
    }
}

#[cfg(test)]
mod evacuation_tests {
    use super::*;
    use crate::{
        emit::PathBuilder,
        entry::{helix, EntryMode, EntryPlan},
        geom::P2,
        tool::Settings,
    };

    #[test]
    fn wave21_long_helix_evacuation() {
        let settings = Settings::default();
        let mut b = PathBuilder::new(settings, -3.52);
        let ep = EntryPlan {
            mode: EntryMode::Helix,
            point: P2::new(0., 0.),
            helix_radius: 0.2,
            helix_pitch: 0.02,
            ramp_length: 0.,
            ramp_direction: P2::new(1., 0.),
            clearance: 1.,
        };
        b.reenter(ep.arrival(), 0.).unwrap();
        helix(&mut b, &ep, 0., -3.52).unwrap();
        let mut path = b.into_segments();
        let original = path.clone();
        evacuate(&mut path, settings.safe_z, 500., 240., |_| Some(Channel { crest: 0., band: 0.75 })).unwrap();
        assert!(path.len() >= original.len() + 8);
        let mut j = 0;
        for seg in path {
            if original.get(j) == Some(&seg) {
                j += 1;
            } else {
                assert!((seg.to()[0] - 0.2).abs() < 1e-7 && seg.to()[1].abs() < 1e-7);
            }
        }
        assert_eq!(j, original.len());
    }

    #[test]
    fn wave21_open_head_into_confined_tail() {
        for end in [24., 28.] {
            let mut path = [-8., end].map(|x| Segment::Feed { to: [x, 0., -2.], feed: 240., air_reentry: false }).to_vec();
            evacuate(&mut path, 5., 240., 120., |[x, _, _]| (0.0..=24.).contains(&x).then_some(Channel { crest: 0., band: 1.5 })).unwrap();
            assert_eq!(path.len(), 5);
            assert_eq!(path[2], Segment::Rapid { to: [16., 0., 5.] });
            assert_eq!(path[3], Segment::Feed { to: [16., 0., -2.], feed: 120., air_reentry: true });
        }
    }

    #[test]
    fn wave21_timed_linear_evacuation() {
        for dz in [0.0_f64, -1.2] {
            let mut path = vec![
                Segment::Feed { to: [0., 0., -2.], feed: 240., air_reentry: false },
                Segment::Feed { to: [24., 0., -2. + dz], feed: 240., air_reentry: false },
            ];
            evacuate(&mut path, 5., 240., 120., |_| Some(Channel { crest: 0., band: 1.5 })).unwrap();
            assert_eq!(path.len(), 5);
            let at = path[1].to();
            assert!((at[0].hypot(at[2] + 2.) - 16.).abs() < 1e-8);
            assert!((at[2] + 2. - at[0] * dz / 24.).abs() < 1e-8);
            assert_eq!(path[2], Segment::Rapid { to: [at[0], 0., 5.] });
            assert_eq!(path[3], Segment::Feed { to: at, feed: 120., air_reentry: true });
            assert_eq!(path[4].to(), [24., 0., -2. + dz]);
        }
    }

    #[test]
    fn wave21_multi_slot_open_gap_evacuation() {
        let mut path = vec![
            Segment::Feed { to: [0., 0., -2.], feed: 240., air_reentry: false },
            Segment::Feed { to: [52., 0., -2.], feed: 240., air_reentry: false },
        ];
        evacuate(&mut path, 5., 240., 120., |[x, _, _]| {
            ((4.0..=8.0).contains(&x) || (24.0..=48.0).contains(&x))
                .then_some(Channel { crest: 0., band: 1.5 })
        }).unwrap();
        assert_eq!(path.len(), 5);
        assert_eq!(path[2], Segment::Rapid { to: [40., 0., 5.] });
        assert_eq!(path[3], Segment::Feed { to: [40., 0., -2.], feed: 120., air_reentry: true });
        assert_eq!(path[4].to(), [52., 0., -2.]);
    }

    #[test]
    fn wave21_safe_air_return() {
        let mut path = vec![];
        crate::emit::shed_chips(&mut path, [2., 3., -4.], 2., 240.);
        assert_eq!(path[0], Segment::Rapid { to: [2., 3., 2.] });
        assert_eq!(path[1], Segment::Feed { to: [2., 3., -4.], feed: 240., air_reentry: true });
    }
}
