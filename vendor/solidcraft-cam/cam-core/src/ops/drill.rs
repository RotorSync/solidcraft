//! Drilling with peck cycles.
//!
//! A peck is: feed down, back out, feed down further. The retract clears the chips, which
//! is the entire reason a peck cycle exists. Two flavours are offered:
//!
//! - [`PeckMode::FullRetract`] — back to `safe_z` between pecks (a G83-style deep-hole
//!   cycle). Slow, never jams.
//! - [`PeckMode::ChipBreak`] — back out one peck's worth, just enough to break the chip
//!   (G73 style).
//!
//! The descent back into the hole is a **feed**, not a rapid. The contract allows a rapid
//! only at or above `safe_z`, and a rapid at `safe_z` back down to depth would be a rapid
//! through the stock. Costing a few seconds per peck is the cheap half of that trade.

use serde::{Deserialize, Serialize};

use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{Contour, P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{Reach, check, finish};
use crate::order;
use crate::tool::{Settings, Tool};

/// How far to clear chips between pecks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PeckMode {
    /// Full retract to `safe_z` (G83).
    #[default]
    FullRetract,
    /// Retract one peck only (G73).
    ChipBreak,
}

impl PeckMode {
    pub fn as_str(self) -> &'static str {
        match self {
            PeckMode::FullRetract => "full_retract",
            PeckMode::ChipBreak => "chip_break",
        }
    }
}

#[derive(Clone, Debug)]
pub struct DrillRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// Hole centres in the stock frame.
    pub holes: &'a [P2],
    /// Depth of the hole, negative. Usually a little past the through-hole.
    pub depth: f64,
    /// Peck depth, or `None` for a single plunge.
    pub peck: Option<f64>,
    pub peck_mode: PeckMode,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
    /// End of the previous operation in this setup, when known.
    pub incoming: Option<P2>,
}

impl<'a> DrillRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        holes: &'a [P2],
        depth: f64,
    ) -> Self {
        DrillRequest {
            id: id.into(),
            tool,
            settings,
            holes,
            depth,
            peck: None,
            peck_mode: PeckMode::default(),
            reach: Reach::default(),
            incoming: None,
        }
    }
}

/// Coincident holes from a drawing with doubled entities. Sorting by centre is not enough:
/// two centres a micron apart are the same hole cut twice, which snaps a drill.
fn dedupe(holes: &[P2], tol: f64) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::with_capacity(holes.len());
    for h in holes {
        if !out.iter().any(|o| o.dist(*h) <= tol) {
            out.push(*h);
        }
    }
    out
}

pub fn plan(req: &DrillRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let settings = req.settings;
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    if req.holes.is_empty() {
        return Err(Error::geometry(format!(
            "{}: no holes to drill",
            req.id
        )));
    }
    if let Some(peck) = req.peck {
        if !peck.is_finite() || peck <= 0.0 {
            return Err(Error::config(format!(
                "{}: peck depth must be positive, got {peck}",
                req.id
            )));
        }
    }

    let holes = dedupe(req.holes, 1e-3);
    // Nearest-neighbour from the first hole, so the drill does not tour the plate.
    let order =
        order::nearest_neighbour_order(req.incoming.or_else(|| holes.first().copied()), &holes);

    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(false);
    b.retract()?;

    let peck = req.peck.filter(|p| *p > 0.0);
    for i in order {
        let Some(centre) = holes.get(i).copied() else {
            continue;
        };
        b.hop_to(centre)?;
        drill_one(&mut b, centre, req.depth, peck, req.peck_mode)?;
    }
    b.retract()?;
    b.validate()?;
    Ok(finish(
        &req.id,
        OpType::Drill,
        tool,
        settings,
        b.into_segments(),
    ))
}

fn drill_one(
    b: &mut PathBuilder,
    centre: P2,
    depth: f64,
    peck: Option<f64>,
    mode: PeckMode,
) -> Result<()> {
    let plunge = b.settings().plunge;
    let safe = b.settings().safe_z;
    let Some(step) = peck else {
        // Single plunge: straight to depth at the plunge rate.
        return b.feed_to(P3::at(centre, depth), plunge);
    };
    if (-depth / step).ceil() > 100_000.0 {
        return Err(Error::config("too many pecks".to_string()));
    }
    let mut z = 0.0_f64;
    loop {
        // Only the preceding peck proves this column. Resume plunge at
        // least 0.5 mm above its bottom, even after a chip-break lift.
        let approach = z + 0.5;
        if z < 0.0 && b.z_or_safe() > approach + 0.1 && b.settings().feed > plunge {
            b.air_reenter_to(P3::at(centre, approach))?;
        }
        let next = (z - step).max(depth);
        b.feed_to(P3::at(centre, next), plunge)?;
        if next <= depth + 1e-9 {
            break;
        }
        match mode {
            PeckMode::FullRetract => {
                b.rapid_to(P3::at(centre, safe))?;
            }
            PeckMode::ChipBreak => {
                let out = (next + step).min(0.0);
                b.rapid_to(P3::at(centre, out))?;
            }
        }
        z = next;
    }
    // Final retract out of the hole.
    b.rapid_to(P3::at(centre, safe))?;
    Ok(())
}

/// The polygon a hole occupies, useful for assigning a drill tool by diameter.
pub fn hole_region(centre: P2, diameter: f64, tol: f64) -> crate::region::Region {
    crate::region::Region::from_contours(
        &[Contour {
            prims: vec![crate::geom::Prim::Arc(crate::geom::Arc::circle(
                centre,
                diameter / 2.0,
            ))],
            closed: true,
        }],
        tol,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Segment;
    use crate::tool::{Tool, ToolType};

    fn drill_tool() -> Tool {
        Tool::new("T2", ToolType::Drill, 5.0)
    }

    fn holes() -> Vec<P2> {
        vec![
            P2::new(0.0, 0.0),
            P2::new(20.0, 0.0),
            P2::new(20.0, 20.0),
            P2::new(0.0, 20.0),
        ]
    }

    #[test]
    fn a_full_retract_peck_cycle_reaches_the_floor_in_three_pecks() {
        let tool = drill_tool();
        let settings = Settings::default();
        let h = holes();
        let mut req = DrillRequest::new("d1", &tool, settings, &h, -12.0);
        req.peck = Some(4.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Drill);

        let feeds: Vec<[f64; 3]> = op
            .segments
            .iter()
            .filter(|s| {
                matches!(
                    s,
                    Segment::Feed {
                        air_reentry: false,
                        ..
                    }
                )
            })
            .map(Segment::to)
            .collect();
        // Three pecks per hole, four holes.
        assert_eq!(feeds.len(), 12, "{feeds:?}");
        assert!((op.min_z() + 12.0).abs() < 1e-9);
        // The first hole is pecked at -4, -8, -12 with a retract in between.
        let first_three: Vec<f64> = feeds.iter().take(3).map(|p| p[2]).collect();
        assert_eq!(first_three, vec![-4.0, -8.0, -12.0]);
        for seg in &op.segments {
            if let Segment::Rapid { to } = seg {
                assert!(to[2] >= settings.safe_z - 1e-9, "rapid at z={}", to[2]);
            }
        }
    }

    #[test]
    fn wave11_peck_returns_in_air_from_the_nearest_hole() {
        let tool = drill_tool();
        let h = holes();
        let mut req = DrillRequest::new("pecks", &tool, Settings::default(), &h, -9.);
        req.incoming = Some(h[2]);
        req.peck = Some(3.);
        let op = plan(&req).unwrap();
        let air: Vec<_> = op
            .segments
            .iter()
            .filter_map(|s| match s {
                Segment::Feed {
                    to,
                    feed,
                    air_reentry: true,
                } if *feed > req.settings.plunge => Some(*to),
                _ => None,
            })
            .collect();
        assert_eq!(air.len(), 8);
        assert_eq!(air[0], [20., 20., -2.5]);
        assert_eq!(air[1][2], -5.5);
    }

    #[test]
    fn every_peck_is_straight_down_the_same_hole() {
        let tool = drill_tool();
        let settings = Settings::default();
        let h = vec![P2::new(5.0, -7.0)];
        let mut req = DrillRequest::new("d1", &tool, settings, &h, -10.0);
        req.peck = Some(3.0);
        let op = plan(&req).expect("plan");
        for seg in &op.segments {
            if seg.is_cut() {
                let to = seg.to();
                assert!((to[0] - 5.0).abs() < 1e-9 && (to[1] + 7.0).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn a_chip_break_cycle_only_comes_up_one_peck() {
        let tool = drill_tool();
        let settings = Settings::default();
        let h = vec![P2::ORIGIN];
        let mut req = DrillRequest::new("d1", &tool, settings, &h, -9.0);
        req.peck = Some(3.0);
        req.peck_mode = PeckMode::ChipBreak;
        let op = plan(&req).expect("plan");
        let rapids: Vec<f64> = op
            .segments
            .iter()
            .filter_map(|s| match s {
                Segment::Rapid { to } => Some(to[2]),
                _ => None,
            })
            .collect();
        // Lifts to 0 after the first peck, never to safe_z until the end.
        assert!(rapids.contains(&0.0), "{rapids:?}");
        assert!((op.min_z() + 9.0).abs() < 1e-9);
    }

    #[test]
    fn no_peck_means_one_plunge() {
        let tool = drill_tool();
        let h = vec![P2::ORIGIN];
        let req = DrillRequest::new("d1", &tool, Settings::default(), &h, -12.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.segments.iter().filter(|s| s.is_cut()).count(), 1);
    }

    #[test]
    fn holes_are_visited_by_nearest_neighbour_not_by_file_order() {
        let tool = drill_tool();
        // Deliberately out of order: the far corner is listed before its neighbour.
        let h = vec![
            P2::new(0.0, 0.0),
            P2::new(50.0, 50.0),
            P2::new(5.0, 0.0),
            P2::new(0.0, 5.0),
        ];
        let req = DrillRequest::new("d1", &tool, Settings::default(), &h, -5.0);
        let op = plan(&req).expect("plan");
        let visited: Vec<[f64; 3]> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(Segment::to)
            .collect();
        let first = visited.first().copied().unwrap_or_default();
        assert!((first[0]).abs() < 1e-9 && first[1].abs() < 1e-9);
        // The next hole is a neighbour, not the far corner.
        let second = visited.get(1).copied().unwrap_or_default();
        assert!(second[0] < 25.0 && second[1] < 25.0, "{second:?}");
    }

    #[test]
    fn duplicate_holes_are_drilled_once() {
        let tool = drill_tool();
        let h = vec![P2::new(1.0, 1.0), P2::new(1.0 + 1e-9, 1.0)];
        let req = DrillRequest::new("d1", &tool, Settings::default(), &h, -5.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.segments.iter().filter(|s| s.is_cut()).count(), 1);
    }

    #[test]
    fn no_holes_is_an_error() {
        let tool = drill_tool();
        let h: Vec<P2> = Vec::new();
        let req = DrillRequest::new("d1", &tool, Settings::default(), &h, -5.0);
        assert!(matches!(plan(&req), Err(Error::Geometry(_))));
    }
}