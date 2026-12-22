//! Standalone calibration only. No cutter, levelling, expression or offset
//! instruction exists in this instruction set. Coordinates are G54 mm.
use serde::{Deserialize, Serialize};

pub fn wired(n: i64) -> bool {
    n == 9999 || (999990..=1_000_000).contains(&n)
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Dialect {
    CarveraCommunity,
    CarveraStock,
    Grbl,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Preview,
    DryRun,
    Program,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
pub enum Axis {
    X,
    Y,
    Z,
}
impl Axis {
    pub fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
    pub fn letter(self) -> char {
        match self {
            Self::X => 'X',
            Self::Y => 'Y',
            Self::Z => 'Z',
        }
    }
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Contact {
    pub at: [f64; 3],
    pub axis: Axis,
    pub direction: i8,
    pub a: Option<f64>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CalibrationManifest {
    pub dialect: Dialect,
    pub mode: Mode,
    pub slot: Option<i64>,
    pub contacts: Vec<Contact>,
    pub clearance: f64,
    pub top_z: f64,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub gap: f64,
    pub travel: f64,
    pub uncertainty: f64,
    pub overtravel: f64,
    pub stopping: f64,
    pub search_feed: f64,
    pub precision_feed: f64,
    pub radius: f64,
    pub corridors_confirmed: bool,
    pub stock_g38_confirmed: Option<bool>,
    pub chuck_face_x: Option<f64>,
    pub assembly_radius: Option<f64>,
}
#[derive(Clone, Copy)]
pub struct Limits {
    pub travel: [f64; 3],
    pub accel: f64,
    pub park: Option<[f64; 2]>,
    pub jaw: Option<f64>,
}

#[derive(Debug)]
enum Step {
    Stop,
    Declare,
    Clear,
    Park([f64; 2]),
    Index(f64),
    Position(f64, f64),
    Approach(f64),
    Probe(Axis, f64, f64),
    Retract(Axis, f64),
    Release,
    End,
}

impl CalibrationManifest {
    fn sequence(&self, limits: Limits) -> Result<Vec<Step>, &'static str> {
        use Step::*;
        let grbl = self.dialect == Dialect::Grbl;
        match self.dialect {
            Dialect::CarveraCommunity if self.slot.is_some_and(|t| t == 0 || wired(t)) => (),
            Dialect::CarveraStock
                if self.slot == Some(0) && self.stock_g38_confirmed == Some(true) =>
            {
                ()
            }
            Dialect::Grbl if self.slot.is_none() => (),
            _ => return Err("invalid probe or unconfirmed stock G38.2 capability"),
        }
        if self.contacts.is_empty() || self.contacts.len() > 128 || !self.corridors_confirmed {
            return Err("confirm clear G54 approach corridors and supply 1..128 contacts");
        }
        let pos = |x: f64| x.is_finite() && (0.001..=10000.).contains(&x);
        let coord = |x: f64| {
            x.is_finite() && x.abs() <= 10000. && (x * 1000. - (x * 1000.).round()).abs() < 1e-7
        };
        if ![
            self.gap,
            self.travel,
            self.uncertainty,
            self.overtravel,
            self.stopping,
            self.search_feed,
            self.precision_feed,
            self.radius,
        ]
        .into_iter()
        .all(|x| pos(x) && coord(x))
            || !coord(self.clearance)
            || !coord(self.top_z)
            || self.clearance < self.top_z + self.radius + self.uncertainty + 1.
            || self.precision_feed >= self.search_feed
            || self.search_feed > 300.
            || self.travel > 25.
            || self.gap <= self.uncertainty + self.stopping
            || self.travel <= self.gap + self.uncertainty
            || self.travel - self.gap + self.uncertainty + self.stopping > self.overtravel
            || !(limits.accel > 0.)
            || self.stopping < (self.search_feed / 60.).powi(2) / (2. * limits.accel)
        {
            return Err(
                "unsafe clearance, feed, release distance, stopping allowance or overtravel",
            );
        }
        for i in 0..3 {
            if !coord(self.min[i])
                || !coord(self.max[i])
                || self.max[i] <= self.min[i]
                || self.max[i] - self.min[i] > limits.travel[i]
            {
                return Err("invalid work travel window");
            }
        }
        if self.clearance > self.max[2] {
            return Err("clearance outside travel");
        }
        let rotary = self.contacts.iter().any(|h| h.a.is_some());
        let mut steps = vec![Stop, Declare, Clear];
        for h in &self.contacts {
            if !matches!(h.direction, -1 | 1)
                || h.axis == Axis::Z && h.direction != -1
                || self.slot == Some(0) && h.axis != Axis::Z
            {
                return Err("invalid direction or lateral T0 probe");
            }
            let i = h.axis.index();
            let sign = f64::from(h.direction);
            let mut start = h.at;
            start[i] -= sign * self.gap;
            let mut end = start;
            end[i] += sign * (self.travel + self.stopping);
            if h.at[2] > self.top_z + self.radius
                || start[2] > self.clearance
                || (0..3).any(|j| {
                    !coord(h.at[j])
                        || start[j].min(end[j]) < self.min[j]
                        || start[j].max(end[j]) > self.max[j]
                })
            {
                return Err("touch or retract outside corridor");
            }
            if rotary {
                let a = h.a.ok_or("all rotary contacts need A")?;
                let face = self.chuck_face_x.ok_or("supply chuck face X")?;
                let body = self.assembly_radius.ok_or("supply assembly radius")?;
                if grbl
                    || self.dialect != Dialect::CarveraCommunity
                    || ![0., 90., 180., 270.].contains(&a)
                    || !coord(face)
                    || !pos(body)
                    || body < self.radius
                    || start[0].min(end[0]) - body
                        <= face + limits.jaw.ok_or("unknown jaw envelope")?
                {
                    return Err("chuck/jaw interference or unsupported index");
                }
                steps.extend([Park(limits.park.ok_or("unknown park")?), Index(a), Clear]);
            }
            steps.extend([
                Position(start[0], start[1]),
                Approach(start[2]),
                Probe(h.axis, sign * self.travel, self.search_feed),
                Retract(h.axis, start[i]),
                Release,
                Probe(h.axis, sign * self.travel, self.precision_feed),
                Retract(h.axis, start[i]),
                Clear,
            ]);
        }
        if rotary {
            steps.push(Park(limits.park.ok_or("unknown park")?));
        }
        steps.push(End);
        Ok(steps)
    }

    pub fn render(&self, limits: Limits) -> Result<String, &'static str> {
        use Step::*;
        let steps = self.sequence(limits)?;
        if self.mode == Mode::DryRun {
            return Ok("(dry run - no motion)\n".into());
        }
        let grbl = self.dialect == Dialect::Grbl;
        let mut lines = Vec::new();
        for step in steps {
            lines.push(match step {
                Stop => format!("M5\nG4 {}3\nG21 G90 G94 G54", if grbl { "P" } else { "S" }),
                Declare => match self.slot {
                    Some(t) => format!("M493.2 T{t}"),
                    None => "(manual 3D probe)".into(),
                },
                Clear => format!("G0 Z{:.3}", self.clearance),
                Park([z, y]) => format!("G53 G0 Z{z:.3}\nG53 G0 Y{y:.3}"),
                Index(a) => format!("G0 A{a:.3}"),
                Position(x, y) => format!("G0 X{x:.3} Y{y:.3}"),
                Approach(z) => format!("G1 Z{z:.3} F{:.3}", self.search_feed),
                Probe(axis, d, f) => {
                    let line = format!("G38.2 {}{d:.3} F{f:.3}", axis.letter());
                    if grbl {
                        format!("G91\n{line}\nG90")
                    } else {
                        line
                    }
                }
                Retract(axis, x) => format!("G1 {}{x:.3} F{:.3}", axis.letter(), self.search_feed),
                Release if grbl => "M0 (confirm probe released before resume)".into(),
                // Carvera forbids operator pauses. Settle after withdrawal, then
                // G38.2 aborts before movement if the input remains triggered.
                Release => "G4 S1".into(),
                End => "G90\nM2".into(),
            });
        }
        let text = lines.join("\n") + "\n";
        if !grbl {
            crate::program::validate_carvera_output(&text, self.contacts.iter().any(|c| c.a.is_some()))
                .map_err(|_| "unsafe Carvera calibration block")?;
        }
        Ok(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wave20_post_dialect_and_release() {
        let limits = Limits {
            travel: [371., 250., 135.],
            accel: 150.,
            park: None,
            jaw: None,
        };
        let mut m = CalibrationManifest {
            dialect: Dialect::CarveraCommunity,
            mode: Mode::Preview,
            slot: Some(9999),
            contacts: vec![Contact {
                at: [2., 0., -1.],
                axis: Axis::X,
                direction: -1,
                a: None,
            }],
            clearance: 5.,
            top_z: 0.,
            min: [-10.; 3],
            max: [10.; 3],
            gap: 2.,
            travel: 3.,
            uncertainty: 0.2,
            overtravel: 1.5,
            stopping: 0.1,
            search_feed: 60.,
            precision_feed: 15.,
            radius: 1.,
            corridors_confirmed: true,
            stock_g38_confirmed: None,
            chuck_face_x: None,
            assembly_radius: None,
        };
        let text = m.render(limits).unwrap();
        assert!(text.starts_with("M5\nG4 S3"));
        assert!(text.contains("G38.2 X-3.000 F60.000\nG1 X4.000 F60.000\nG4 S1\nG38.2"));
        assert!(!text.contains("M495"));
        m.slot = Some(0);
        assert!(m.render(limits).is_err());
        m.slot = None;
        m.dialect = Dialect::Grbl;
        m.mode = Mode::Program;
        let text = m.render(limits).unwrap();
        assert_eq!(text.matches("G91\nG38.2").count(), 2);
        assert_eq!(text.matches("\nG90\nG1 X4.000").count(), 2);
        m.corridors_confirmed = false;
        assert!(m.render(limits).is_err());
    }
}
