//! DXF import: entities to primitives, primitives to closed contours, and units to mm.
//!
//! Only 2D drawing entities are read: `LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE` and the old
//! `POLYLINE`/`VERTEX` form. Everything else — text, dimensions, hatches, 3D solids,
//! splines — is annotation or out of scope for 2.5D, and is reported rather than guessed
//! at.
//!
//! `$INSUNITS` is honoured (inches become millimetres) and an unset drawing unit is
//! assumed to be millimetres with a warning, because a silent 25.4x scale error is the
//! classic way to scrap a block.

use std::path::{Path, PathBuf};

use dxf::entities::EntityType;
use dxf::enums::Units;
use dxf::Drawing;

use crate::contour::{bulge_prim, chain, JOIN_TOL};
use crate::error::{Error, Result};
use crate::geom::{Arc, Contour, Prim, P2, CHORD_TOL};

/// A drilled hole found in the drawing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hole {
    pub center: P2,
    pub diameter: f64,
}

/// Everything the importer got out of one DXF.
#[derive(Clone, Debug, Default)]
pub struct DxfImport {
    /// Closed contours, in millimetres, in the drawing's own coordinates.
    pub contours: Vec<Contour>,
    /// Circles, which are both contours and candidate drill targets.
    pub holes: Vec<Hole>,
    /// Unit scale applied to get to millimetres.
    pub unit_scale: f64,
    /// Human name of the drawing unit, for messages.
    pub unit_name: String,
    pub warnings: Vec<String>,
}

impl DxfImport {
    /// Bounding box of all geometry, in mm.
    pub fn bounds(&self) -> Option<crate::geom::Bounds> {
        let mut out: Option<crate::geom::Bounds> = None;
        for c in &self.contours {
            if let Some(b) = c.bounds() {
                out = Some(match out {
                    None => b,
                    Some(prev) => prev.union(b),
                });
            }
        }
        out
    }

    /// Shift the geometry so that `offset` becomes the origin.
    ///
    /// The job planner passes the part's centre here, which puts the part in the middle of
    /// the stock frame, the frame every coordinate in the contract is expressed in.
    pub fn translate(&mut self, offset: P2) -> Result<()> {
        if !offset.x.is_finite() || !offset.y.is_finite() {
            return Err(Error::geometry("non-finite translation"));
        }
        for h in &mut self.holes {
            h.center = h.center - offset;
        }
        for c in &mut self.contours {
            c.prims = c
                .prims
                .iter()
                .map(|p| match *p {
                    Prim::Line { a, b } => Prim::Line {
                        a: a - offset,
                        b: b - offset,
                    },
                    Prim::Arc(arc) => Prim::Arc(Arc::new(
                        arc.c - offset,
                        arc.r,
                        arc.a0,
                        arc.sweep,
                    )),
                })
                .collect();
        }
        Ok(())
    }

}

/// Read a DXF file from disk.
pub fn load(path: impl AsRef<Path>) -> Result<DxfImport> {
    let path: PathBuf = path.as_ref().to_path_buf();
    let drawing = Drawing::load_file(&path).map_err(|e| Error::Dxf(format!("{}: {e}", path.display())))?;
    import(&drawing)
}

/// Convert a parsed drawing.
pub fn import(drawing: &Drawing) -> Result<DxfImport> {
    let (unit_scale, unit_name, mut warnings) = units(drawing)?;
    let mut prims: Vec<Prim> = Vec::new();
    let mut holes: Vec<Hole> = Vec::new();
    let mut contours: Vec<Contour> = Vec::new();
    let mut skipped: Vec<String> = Vec::new();

    for entity in drawing.entities() {
        match &entity.specific {
            EntityType::Line(line) => {
                let a = scale_point(line.p1.x, line.p1.y, unit_scale);
                let b = scale_point(line.p2.x, line.p2.y, unit_scale);
                if a.dist(b) > 1e-9 {
                    prims.push(Prim::line(a, b));
                }
            }
            EntityType::Arc(arc) => {
                if arc.radius <= 0.0 {
                    warnings.push("ignored a zero-radius arc".to_string());
                    continue;
                }
                prims.push(Prim::Arc(Arc::from_degrees(
                    scale_point(arc.center.x, arc.center.y, unit_scale),
                    arc.radius * unit_scale,
                    arc.start_angle,
                    arc.end_angle,
                )));
            }
            EntityType::Circle(circle) => {
                if circle.radius <= 0.0 {
                    warnings.push("ignored a zero-radius circle".to_string());
                    continue;
                }
                let c = scale_point(circle.center.x, circle.center.y, unit_scale);
                let r = circle.radius * unit_scale;
                holes.push(Hole {
                    center: c,
                    diameter: 2.0 * r,
                });
                contours.push(Contour {
                    prims: vec![Prim::Arc(Arc::circle(c, r))],
                    closed: true,
                });
            }
            EntityType::LwPolyline(poly) => {
                let pts: Vec<P2> = poly
                    .vertices
                    .iter()
                    .map(|v| scale_point(v.x, v.y, unit_scale))
                    .collect();
                let bulges: Vec<f64> = poly.vertices.iter().map(|v| v.bulge).collect();
                let closed = poly.flags & 1 == 1;
                push_polyline(&mut prims, &mut contours, &pts, &bulges, closed);
            }
            EntityType::Polyline(poly) => {
                let verts: Vec<&dxf::entities::Vertex> =
                    poly.__vertices_and_handles.iter().map(|(v, _)| v).collect();
                let pts: Vec<P2> = verts
                    .iter()
                    .map(|v| scale_point(v.location.x, v.location.y, unit_scale))
                    .collect();
                let bulges: Vec<f64> = verts.iter().map(|v| v.bulge).collect();
                let closed = poly.flags & 1 == 1;
                push_polyline(&mut prims, &mut contours, &pts, &bulges, closed);
            }
            EntityType::Spline(_) => {
                // A spline could be flattened, but not without deciding a tolerance the
                // part never asked for. Refuse loudly.
                skipped.push("SPLINE".to_string());
            }
            EntityType::Ellipse(_) => skipped.push("ELLIPSE".to_string()),
            _ => {}
        }
    }

    if !skipped.is_empty() {
        skipped.sort();
        skipped.dedup();
        warnings.push(format!(
            "ignored unsupported entity types: {} (export from SolidCraft as LWPOLYLINE/ARC)",
            skipped.join(", ")
        ));
    }

    let chained = chain(prims, JOIN_TOL);
    contours.extend(chained.contours);
    warnings.extend(chained.warnings);

    if contours.is_empty() {
        return Err(Error::Dxf(
            "no closed contours found: nothing to machine".to_string(),
        ));
    }

    Ok(DxfImport {
        contours,
        holes,
        unit_scale,
        unit_name,
        warnings,
    })
}

fn push_polyline(
    prims: &mut Vec<Prim>,
    contours: &mut Vec<Contour>,
    pts: &[P2],
    bulges: &[f64],
    closed: bool,
) {
    if pts.len() < 2 {
        return;
    }
    let mut out: Vec<Prim> = Vec::new();
    let n = pts.len();
    for (i, a) in pts.iter().enumerate() {
        if !closed && i + 1 == n {
            break;
        }
        let Some(b) = pts.get((i + 1) % n.max(1)) else {
            continue;
        };
        let bulge = bulges.get(i).copied().unwrap_or(0.0);
        out.push(bulge_prim(*a, *b, bulge));
    }
    let local = out;
    if closed {
        contours.push(Contour {
            prims: local,
            closed: true,
        });
    } else {
        prims.extend(local);
    }
}

fn scale_point(x: f64, y: f64, scale: f64) -> P2 {
    P2::new(x * scale, y * scale)
}

/// `$INSUNITS` to a millimetre scale factor.
fn units(drawing: &Drawing) -> Result<(f64, String, Vec<String>)> {
    let mut warnings = Vec::new();
    let units = drawing.header.default_drawing_units;
    let (scale, name): (f64, &str) = match units {
        Units::Millimeters => (1.0, "mm"),
        Units::Inches => (25.4, "in"),
        Units::Feet => (304.8, "ft"),
        Units::Centimeters => (10.0, "cm"),
        Units::Meters => (1000.0, "m"),
        Units::Microns => (0.001, "um"),
        Units::Mils => (0.0254, "mil"),
        Units::Yards => (914.4, "yd"),
        Units::Unitless => {
            warnings.push(
                "DXF has no $INSUNITS; assuming millimetres. Pass --dxf-units to override."
                    .to_string(),
            );
            (1.0, "mm")
        }
        other => {
            return Err(Error::unsupported(format!(
                "DXF drawing units {other:?}: export the sketch in mm or inches"
            )))
        }
    };
    if (scale - 1.0).abs() > 1e-12 {
        warnings.push(format!(
            "DXF is in {name}: scaled geometry by {scale} to millimetres"
        ));
    }
    Ok((scale, name.to_string(), warnings))
}

/// Discretisation tolerance used when a contour has to become a polygon.
pub const IMPORT_CHORD_TOL: f64 = CHORD_TOL;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::polygon_signed_area;
    use std::io::Write;

    /// Minimal ASCII DXF: a 40 x 40 square inside a 100 x 60 rectangle, millimetres.
    fn sample_dxf(units: i16) -> String {
        let mut s = String::new();
        s.push_str("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n");
        s.push_str(&format!("{units}\n"));
        s.push_str("0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
        // Outer rectangle as four LINEs, deliberately out of order and partly reversed.
        let corners = [
            (-50.0, -30.0),
            (50.0, -30.0),
            (50.0, 30.0),
            (-50.0, 30.0),
        ];
        for (a, b) in [(2, 1), (0, 1), (3, 0), (2, 3)] {
            s.push_str(&format!(
                "0\nLINE\n8\n0\n10\n{}\n20\n{}\n11\n{}\n21\n{}\n",
                corners[a].0, corners[a].1, corners[b].0, corners[b].1
            ));
        }
        // Inner 40 x 40 square as a closed LWPOLYLINE.
        s.push_str("0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n");
        for (x, y) in [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)] {
            s.push_str(&format!("10\n{x}\n20\n{y}\n"));
        }
        s.push_str("0\nCIRCLE\n8\n0\n10\n0.0\n20\n0.0\n40\n2.0\n");
        s.push_str("0\nENDSEC\n0\nEOF\n");
        s
    }

    /// Every call gets its own file: the test harness runs these in parallel inside one
    /// process, so a shared name means one test deletes the file another is reading.
    fn parse(text: &str) -> DxfImport {
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let dir = std::env::temp_dir();
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = dir.join(format!("cam-core-test-{}-{n}.dxf", std::process::id()));
        let mut f = std::fs::File::create(&path).expect("create temp dxf");
        f.write_all(text.as_bytes()).expect("write dxf");
        drop(f);
        let out = load(&path).expect("load dxf");
        let _ = std::fs::remove_file(&path);
        out
    }

    #[test]
    fn reads_lines_polylines_and_circles() {
        let import = parse(&sample_dxf(4));
        assert_eq!(import.unit_scale, 1.0);
        // Outer rect, inner square, circle.
        assert_eq!(import.contours.len(), 3, "{:?}", import.warnings);
        let mut areas: Vec<f64> = import
            .contours
            .iter()
            .map(|c| c.area())
            .filter(|a| *a > 0.0)
            .collect();
        areas.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        assert!((areas[0] - 12.566).abs() < 0.05, "circle area {}", areas[0]);
        assert!((areas[1] - 1600.0).abs() < 1e-6, "square {}", areas[1]);
        assert!((areas[2] - 6000.0).abs() < 1e-6, "rect {}", areas[2]);
        assert_eq!(import.holes.len(), 1);
        assert!((import.holes[0].diameter - 4.0).abs() < 1e-9);
    }

    #[test]
    fn inches_are_scaled_to_millimetres() {
        let import = parse(&sample_dxf(1));
        assert!((import.unit_scale - 25.4).abs() < 1e-12);
        let b = import.bounds().expect("bounds");
        assert!((b.width() - 100.0 * 25.4).abs() < 1e-6);
        assert!(import.warnings.iter().any(|w| w.contains("scaled")));
    }

    #[test]
    fn translation_moves_geometry() {
        let mut import = parse(&sample_dxf(4));
        let before = import.bounds().expect("bounds");
        import.translate(P2::new(50.0, 30.0)).expect("translate");
        let after = import.bounds().expect("bounds");
        // The point (50, 30) becomes the origin, so everything moves by (-50, -30).
        assert!((after.min.x - (before.min.x - 50.0)).abs() < 1e-9, "{after:?}");
        assert!((after.min.y - (before.min.y - 30.0)).abs() < 1e-9, "{after:?}");
        assert!((after.width() - before.width()).abs() < 1e-9);
        assert!((after.height() - before.height()).abs() < 1e-9);
        assert!(import.translate(P2::new(f64::NAN, 0.0)).is_err());
    }

    #[test]
    fn empty_drawing_is_an_error_not_an_empty_job() {
        let text = "0\nSECTION\n2\nENTITIES\n0\nENDSEC\n0\nEOF\n";
        let dir = std::env::temp_dir();
        let path = dir.join(format!("cam-core-empty-{}.dxf", std::process::id()));
        std::fs::write(&path, text).expect("write");
        let out = load(&path);
        let _ = std::fs::remove_file(&path);
        assert!(matches!(out, Err(Error::Dxf(_))));
    }

    #[test]
    fn contour_orientation_is_preserved_from_dxf() {
        // The LWPOLYLINE square was cut CCW in the file.
        let import = parse(&sample_dxf(4));
        let square = import
            .contours
            .iter()
            .find(|c| (c.area() - 1600.0).abs() < 1e-6)
            .expect("square");
        assert!(polygon_signed_area(&square.to_polyline(0.01)) > 0.0);
    }
}