//! Per-window load screening. Only the final per-operation summaries allocate strings.
use super::{Bench, Field, Finding, Program, VerifyMove, power_for};
use crate::cmd::cam_field::Removal;
use crate::cmd::cam_hold::{DynamicSections, FLEX_LIMIT_MM, ToolBeam, milling_load};
use crate::cmd::cam_stock::StockModel;
use crate::schema::cam::{CamFlexPeak, CamFlexTool};

pub(crate) struct FlexSetup<'a> {
    pub setup: u8,
    pub tools: &'a [CamFlexTool],
    pub cantilever: bool,
    pub stock: Option<&'a StockModel>,
    pub modulus: Option<f64>,
}

#[derive(Clone, Copy)]
struct Peak {
    at: [f64; 3],
    index: usize,
    slot: usize,
    line: u32,
    force: f64,
    ap: f64,
    ae: f64,
    chip: f64,
    tool: f64,
    part: Option<f64>,
}

impl Peak {
    fn total(self) -> f64 {
        self.tool + self.part.unwrap_or_default()
    }
}

#[derive(Default)]
struct Window {
    volume: f64,
    ap: f64,
    distance: f64,
    at: [f64; 3],
    index: usize,
    line: u32,
}

pub(super) struct Monitor<'a> {
    program: &'a Program,
    config: FlexSetup<'a>,
    beams: Vec<Option<ToolBeam>>,
    part: Option<DynamicSections>,
    peaks: Vec<Option<Peak>>,
    kc: f64,
    cw: f64,
    ch: f64,
    current: Option<&'a VerifyMove>,
    rate: f64,
    rpm: f64,
    window: Window,
    removed: f64,
}

impl<'a> Monitor<'a> {
    pub(super) fn new(program: &'a Program, bench: &Bench, field: &Field, config: FlexSetup<'a>) -> Option<Self> {
        let kc = power_for(&bench.material)?.kc;
        let beams = program
            .tools
            .iter()
            .map(|t| {
                let input = config.tools.iter().find(|v| v.tool == t.number);
                ToolBeam::new(
                    2. * t.radius,
                    2. * t.shank_radius,
                    t.flute_length?,
                    t.overall_length,
                    input.and_then(|v| v.stickout_mm),
                    input.and_then(|v| v.substrate.as_deref()) == Some("hss"),
                )
            })
            .collect();
        // Physical stock clips the load even when the workpiece cannot be modelled as a cantilever.
        let part = config.stock.map(|stock| DynamicSections::new(stock, field, config.cantilever && config.modulus.is_some()));
        let [cw, ch] = field.cell_size();
        Some(Self {
            program,
            config,
            beams,
            part,
            peaks: vec![None; program.ops.len()],
            kc,
            cw,
            ch,
            current: None,
            rate: 0.,
            rpm: 0.,
            window: Window::default(),
            removed: 0.,
        })
    }

    /// Flush at a break in contact or a cutting-rate change. Even a pure plunge
    /// can change the next rotary section, though it carries no transverse load.
    pub(super) fn begin(&mut self, m: &'a VerifyMove, rpm: f64, rate: f64, engaged: bool) -> bool {
        // The contact scan already excludes vertical moves. An uphill finish can still cut.
        let cutting = engaged && !m.rapid && rate > 0. && rpm > 0.;
        if self.current.is_some_and(|p| !cutting || p.op != m.op || p.slot != m.slot || rate != self.rate || rpm != self.rpm) {
            self.flush();
        }
        self.current = cutting.then_some(m);
        self.rate = rate;
        self.rpm = rpm;
        cutting || self.part.is_some()
    }

    fn flush(&mut self) {
        let w = std::mem::take(&mut self.window);
        if w.volume > 0.
            && w.distance > 1e-9
            && w.ap > 0.
            && let Some(m) = self.current
            && let Some(Some(beam)) = self.beams.get(m.slot)
            && let Some(peak) = self.peaks.get_mut(m.op)
        {
            let d = 2. * m.radius;
            let ae = (w.volume / (w.ap * w.distance.max(self.cw.max(self.ch)))).min(d);
            if let Some(force) = milling_load(self.kc, w.ap, ae, self.rate, d, self.rpm) {
                let tool = force * beam.compliance;
                let part = if self.config.cantilever {
                    self.part.as_ref().zip(self.config.modulus).and_then(|(b, e)| b.flex_at_x(w.at[0], force, e))
                } else {
                    Some(0.)
                };
                let chip = self.rate / self.rpm / f64::from(self.program.tools[m.slot].thermal_flutes().max(1));
                let next = Peak { at: w.at, index: w.index, slot: m.slot, line: w.line, force, ap: w.ap, ae, chip, tool, part };
                if next.total().is_finite() && peak.is_none_or(|old| old.total() < next.total()) {
                    *peak = Some(next);
                }
            }
        }
        if let Some(b) = &mut self.part {
            b.refresh();
        }
    }

    pub(super) fn finish(mut self, findings: &mut Vec<Finding>) -> Vec<CamFlexPeak> {
        self.flush();
        let mut rows = Vec::new();
        for (op, peak) in self.peaks.into_iter().enumerate() {
            let Some(p) = peak else { continue };
            let Some(b) = self.beams[p.slot] else { continue };
            let id = &self.program.ops[op].id;
            let total_um = p.total() * 1000.;
            let part_um = p.part.map(|v| v * 1000.);
            let tool_um = p.tool * 1000.;
            // A depth difference reconstructed from adjacent Z levels can drift by a few ulps.
            if p.total() > FLEX_LIMIT_MM + 1e-12 {
                let severity = if total_um > 75. + 1e-9 { "severe " } else { "" };
                let work = part_um.map_or_else(|| "part unavailable".to_string(), |v| format!("part {v:.1}"));
                findings.push(Finding {
                    kind: "flex", severity: "warning", op, op_name: None, mover: p.index, line: p.line, at: p.at,
                    into: p.total(), obstacle: None, fixture: None, part: None,
                    why: format!("{id} — {severity}estimated flex {total_um:.1} µm (tool {tool_um:.1} + {work}), {:.1} mm stickout", b.length),
                    fix: if part_um.is_some_and(|v| v > tool_um) {
                        "Support the free end or rough before thinning the neck. Leave 0.15 mm for a light finish and repeat at zero offset.".into()
                    } else {
                        format!("Check actual projection, shorten stickout if clearance allows, or reduce axial engagement toward {:.3} mm at the same chip load.", p.ap*FLEX_LIMIT_MM/p.total())
                    },
                });
            }
            rows.push(CamFlexPeak {
                op: id.clone(),
                op_index: op,
                setup: self.config.setup,
                r#move: p.index,
                at: p.at,
                tool: self.program.tools[p.slot].number,
                stickout_mm: b.length,
                measured_stickout: b.measured,
                substrate: if b.hss { "hss" } else { "carbide" }.into(),
                force_n: p.force,
                ap_mm: p.ap,
                ae_mm: p.ae,
                feed_per_tooth_mm: p.chip,
                tool_um,
                part_um,
                total_um,
            });
        }
        rows
    }
}

impl Removal for Monitor<'_> {
    #[inline]
    fn removed_bands(&mut self, cell: usize, bands: impl Iterator<Item = (f64, f64)> + Clone) {
        let (volume, ap) = if let Some(stock) = &mut self.part {
            stock.remove(cell, bands)
        } else {
            let ap: f64 = bands.map(|(lo, hi)| hi - lo).sum();
            (ap * self.cw * self.ch, ap)
        };
        if volume > 0. && self.current.is_some() {
            self.removed += volume;
            self.window.ap = self.window.ap.max(ap);
        }
    }

    fn advanced(&mut self, from: [f64; 3], to: [f64; 3]) {
        let Some(m) = self.current else {
            if let Some(beam) = &mut self.part {
                beam.refresh();
            }
            return;
        };
        let w = &mut self.window;
        if self.removed > 0. {
            w.volume += std::mem::take(&mut self.removed);
            let outboard = if from[0] > to[0] { from } else { to };
            if w.distance == 0. || outboard[0] >= w.at[0] {
                w.at = outboard;
                w.index = m.index;
                w.line = m.line;
            }
        }
        if w.volume > 0. {
            let dx = to[0] - from[0];
            let dy = to[1] - from[1];
            w.distance += (dx * dx + dy * dy).sqrt();
            if w.distance >= m.radius.max(2. * self.cw.max(self.ch)) {
                self.flush();
            }
        }
    }
}

impl super::Report {
    pub(crate) fn append_flex(&mut self, other: &mut Self, base_moves: usize, operation: impl Fn(usize) -> usize) {
        for peak in &mut other.flex {
            peak.op_index = operation(peak.op_index);
            peak.r#move += base_moves;
        }
        self.flex.append(&mut other.flex);
    }
}
