# CAM test fixtures

These files are **pins**, not scratch documents. Six pinned tests read
`e13g-setupA.solidcraft` and two more read `e13g-sequence.solidcraft`; they are opened at the
format this tree writes, and the program they plan is compared move for move.

## The rule

**Do not re-save a file in this directory from a build other than this branch's.** A file saved by
a build carrying a newer format does not open here, and every test that reads it fails inside
`doc.open` — before a line of CAM code runs — which looks exactly like a CAM regression. That
happened once: `e13g-setupA.solidcraft` was re-saved by a build with three format steps this branch
does not have (39 KB, format 44 → 8.2 MB, format 48), and six pinned tests went red.

If a change needs a differently-shaped fixture, add a **new** file with a name that says what it
is. Leave the pins alone.

`the_pinned_e13g_fixtures_open_in_this_build` (in `crates/engine/src/cmd/cam_tests.rs`) is the
canary: if a pin stops opening, that one test says so by name instead of six tests failing in the
planner.

## What is here

| File | What it pins |
|---|---|
| `e13g-setupA.solidcraft` | The E13g setup-A job: three softwood operations (`face-top`, `pocket-boss`, `bore-spindle`) on a rack of two Ø3.175 O-flutes, on a Ø70×15 blank. The pin for the posted program, the material-left-standing report, the CPVC retool, the keep-out routing and the readback check. |
| `e13g-sequence.solidcraft` | The same document, frozen at the same moment — kept as the second copy the ordering work reads. Today it is byte-identical to `e13g-setupA.solidcraft` (`fc055f9c…`); that is expected, they were saved together. |
| `e13g-face26.step` | The face-26 solid the CAM planning tests import. |
| `r43a-blank-strip-12in.solidcraft` | The reported 12-inch blank strip (`r43a_blank_strip_12in`, solidcraft/45): a 42.651 × 20.499 × 9.525 mm box (`Box1`) on a 304.8 × 240.0 × 10.025 mm blank, one operation — `contour-2` contour outside 10.025 mm deep, four 5.0 × 1.25 mm tabs. `explore_rough_finish_live_doc` opens it and puts a rough and its finish over that contour. Byte-identical (`md5 a8fdcfb42ef221adbf0e87024e3d81cf`) to `crates/ui-egui/tests/fixtures/r43a-blank-strip-12in.solidcraft`; if one is replaced, replace both. |

## Why the rack has no Ø6

`e13g-setupA.solidcraft` holds two Ø3.175 cutters and nothing else. The pinned program was planned
with that rack and its hash depends on it, so a test that needs a Ø6 mounts one with
`cam.tools.set` rather than expecting the file to carry it.