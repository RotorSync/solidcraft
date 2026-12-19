//! Per-window load screening. Only the final per-operation summaries allocate strings.
use super::{Bench, Field, Finding, Program, VerifyMove, power_for};
use crate::cmd::cam_field::Removal;
use crate::cmd::cam_hold::{DynamicSections, FLEX_LIMIT_MM, ToolBeam, milling_load};
use crate::cmd::cam_stock::StockModel;
use crate::schema::cam::{CamFlexPeak, CamWallSensitivity};

pub(crate) struct FlexSetup<'a> {
    pub setup: u8,
    /// Per verification move. None excludes auxiliary geometry from wall telemetry only.
    pub walls: &'a [Option<bool>],
    pub tools: &'a [crate::cmd::cam_hold::ResolvedToolFlex],
    pub fail_um: Option<f64>,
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
    // A window may straddle the tangent point of a peel or lead. Keep
    // those chips in the scalar load but out of the wall force estimate.
    wall_volume: f64,
    wall_distance: f64,
    wall_ap: f64,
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
    // Keep the scalar load window unchanged. Resolve each engaged heading
    // separately so opposite sides of a small arc cannot cancel.
    headings: Vec<([f64; 3], usize, [f64; 2])>,
    walls: Vec<Option<(f64, CamWallSensitivity)>>,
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
                config.tools.iter().find(|v| v.tool == t.number)?
                    .beam(2. * t.radius, 2. * t.shank_radius, t.flute_length?)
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
            headings: Vec::new(),
            walls: vec![None; program.ops.len()],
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
                if self.config.cantilever && w.wall_ap > 0. && !self.headings.is_empty()
                    && let (Some(beam_part), Some(e), Some(slot)) =
                        (&self.part, self.config.modulus, self.walls.get_mut(m.op))
                {
                    let ae = (w.wall_volume / (w.wall_ap * w.wall_distance.max(self.cw.max(self.ch)))).min(d);
                    let force = milling_load(self.kc, w.wall_ap, ae, self.rate, d, self.rpm).unwrap_or_default();
                    for &(at, index, [nx, ny]) in &self.headings {
                        let Some([yy, yz]) = beam_part.flex_vector_at_x(at[0], 1., 0., e) else { continue };
                        // Workpiece load along feed. Tool compliance in XY is
                        // isotropic, so its tangential displacement projects to zero.
                        let Some(Some(left)) = self.config.walls.get(index) else { continue };
                        let ty = if *left { nx } else { -nx };
                        let signed = -ny * yy * force * ty * 1000.;
                        if slot.as_ref().is_some_and(|(best, _)| best.abs() >= signed.abs()) { continue; }
                        let Some([_, zz]) = beam_part.flex_vector_at_x(at[0], 0., 1., e) else { continue };
                        let spread = (yy - zz).hypot(2. * yz);
                        let weak = (yy + zz + spread) / 2.;
                        let stiff = (yy + zz - spread) / 2.;
                        if stiff <= 0. { continue; }
                        *slot = Some((signed, CamWallSensitivity {
                            at, r#move: index, normal_xy: [nx, ny], force_n: force,
                            outward_um: (beam.compliance + ny * ny * yy) * force * 1000.,
                            stiffness_n_mm: [weak.recip(), stiff.recip()],
                            weak_axis_deg: (spread > weak * 1e-9).then(|| 0.5 * (2. * yz).atan2(yy - zz).to_degrees()),
                            assumption: "Feed-directed workpiece load, local contour normal. Sensitivity, not calibrated ovality.".into(),
                        }));
                    }
                }
                let chip = self.rate / self.rpm / f64::from(self.program.tools[m.slot].thermal_flutes().max(1));
                let next = Peak { at: w.at, index: w.index, slot: m.slot, line: w.line, force, ap: w.ap, ae, chip, tool, part };
                if next.total().is_finite() && peak.is_none_or(|old| old.total() < next.total()) {
                    *peak = Some(next);
                }
            }
        }
        self.headings.clear();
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
            let blocked = b.mount.measured && self.config.fail_um.is_some_and(|limit| total_um > limit);
            if blocked || p.total() > FLEX_LIMIT_MM + 1e-12 {
                let target = self.config.fail_um.filter(|_| blocked).map_or(FLEX_LIMIT_MM, |um| um / 1000.);
                let severity = if total_um > 75. + 1e-9 { "severe " } else { "" };
                let limit = if blocked { format!(" exceeds the measured-projection limit of {} µm", target * 1000.) } else { String::new() };
                let work = part_um.map_or_else(|| "part unavailable".to_string(), |v| format!("part {v:.1}"));
                findings.push(Finding {
                    kind: "flex", severity: if blocked { "failure" } else { "warning" }, op, op_name: None, mover: p.index, line: p.line, at: p.at,
                    into: p.total(), obstacle: None, fixture: None, part: None,
                    why: format!("{id} — {severity}estimated flex {total_um:.1} µm{limit} (tool {tool_um:.1} + {work}), {:.1} mm stickout", b.mount.length),
                    fix: if part_um.is_some_and(|v| v > tool_um) {
                        "Support the free end or rough before thinning the neck. Leave 0.15 mm for a light finish and repeat at zero offset.".into()
                    } else {
                        format!("Check actual projection, shorten stickout if clearance allows, or reduce axial engagement toward {:.3} mm at the same chip load.", p.ap*target/p.total())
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
                stickout_mm: b.mount.length,
                measured_stickout: b.mount.measured,
                substrate: if b.mount.hss { "hss" } else { "carbide" }.into(),
                basis: if b.mount.measured { "measured" } else { "estimated" }.into(),
                core_ratio: b.mount.core,
                holder_compliance_um_per_n: b.mount.holder,
                beam_um: p.force * b.beam * 1000.,
                holder_um: p.force * b.mount.holder,
                force_n: p.force,
                ap_mm: p.ap,
                ae_mm: p.ae,
                feed_per_tooth_mm: p.chip,
                tool_um,
                part_um,
                total_um,
                radial_wall_error_um: self.walls[op].as_ref().map(|v| v.0),
                directional: self.walls[op].take().map(|v| v.1),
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
            if self.current.is_some_and(|m| matches!(self.config.walls.get(m.index), Some(Some(_)))) {
                self.window.wall_ap = self.window.wall_ap.max(ap);
                self.window.wall_volume += volume;
            }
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
            if self.config.cantilever && (from[2] - to[2]).abs() < 1e-9
                && self.program.ops[m.op].kind == "contour"
                && let Some(Some(left)) = self.config.walls.get(m.index)
            {
                let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
                let len = dx.hypot(dy);
                if len > 1e-9 {
                    let s = if *left { 1. } else { -1. } / len;
                    self.headings.push((to, m.index, [dy * s, -dx * s]));
                }
            }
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
            let distance = (dx * dx + dy * dy).sqrt();
            w.distance += distance;
            if matches!(self.config.walls.get(m.index), Some(Some(_))) {
                w.wall_distance += distance;
            }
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
            if let Some(wall) = &mut peak.directional {
                wall.r#move += base_moves;
            }
        }
        self.flex.append(&mut other.flex);
    }
}
