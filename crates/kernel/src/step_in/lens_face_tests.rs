//! A mesh written as a solid: the faces a write can carry that enclose nothing, and what the
//! kernel measures for the solid that holds them.
//!
//! Kept out of `tests.rs`: this is the port's own regression, and the file it used to sit in is
//! rewritten wholesale by upstream often enough that a block inside it is a merge conflict
//! every time.

use crate::measure;

use super::*;

/// A mesh written as a solid carries faces that are a lens between two edges meeting at both
/// ends. `tests/step-regressions/faceted_lens_face.step` is a 10 mm box with one: its top edge
/// is written twice, and a face joins the copies. Such a face encloses no area, and the box
/// still encloses its own. The mesher used to replace its trim with the surface's whole
/// parameter range — for a plane its nominal unit box — so the face measured a square
/// millimetre: this box read 601 mm² and 1001.7 mm³, and every mesh-written solid carried the
/// error once per lens. Austin's r43a plugs each have 768 of them: the rehearsal one read
/// 2 012.251 mm² and 93.907 mm³ against FreeCAD's 1 244.265 and 618.950, and the real smooth7
/// one 2 654.054 mm² and 414.596 mm³ against 1 886.067 and 939.642. FreeCAD's volumes are
/// confirmed by a tetra sum over its triangles (618.956 and 939.653), so the kernel's numbers
/// are the ones checked here.
#[test]
fn a_zero_area_lens_face_adds_nothing_to_the_box() {
    let imp = step_import(include_str!("../../../../tests/step-regressions/faceted_lens_face.step")).unwrap();
    assert_eq!(imp.bodies.len(), 1, "{:?}", imp.warnings);
    let b = &imp.bodies[0];
    assert!(b.closed, "the shell is a valid closed shell: {:?}", imp.warnings);
    // v0.47's import drops the zero-area lens face outright, so six of the seven written
    // faces arrive; the measure below is what this test guards.
    assert_eq!(b.file_faces, 6, "the zero-area lens is not carried in");
    let m = measure(&b.body).unwrap();
    assert!((m.volume - 1000.0).abs() < 1e-6, "volume {}", m.volume);
    assert!((m.area - 600.0).abs() < 1e-6, "area {}", m.area);
    // The lens face is not in the file's faces any more either (v0.47 drops it at import), so
    // the measure holds exactly what the file supplies: no phantom square from a trim.
    assert_eq!(m.faces, b.file_faces, "no measured face that the file did not supply");
}
