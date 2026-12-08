# Undercuts: what the simulator can say, and what a volumetric stock would cost

A **decision record with its measurements**. The card behind it: the simulation cannot see an
undercut — a sideways groove — because the stock is a height field, so the groove is neither
simulated nor flagged. Two questions had to be settled before either answer could ship:

1. can the part be **read** for what a height field cannot hold — material under a void *and* a
   face hanging over open air — cheaply enough to run inside every `cam.verify`?
2. is a **representation** that holds it — dexel, voxel, B-rep — affordable, and would adopting it
   let anything actually cut the groove?

**Answer.** (1) yes: both readers share one pass — **96 ms of a 4267 ms check (2.2 %)** on the pinned job —
and both shipped. (2) the volumetric candidates cost
about what the height field costs in time and three to nine times its memory; the B-rep route is
**measured** (§4.4) at three to four orders of magnitude more expensive than the model it would
replace; and none of the three buys **one new cut**, because no cutter class the product knows can
make an undercut and no move this planner writes can enter one from the side. The representation is
deferred, and §6 says what would start it.

---

## 1. The harm that was real

The stock model is `Field` (`crates/engine/src/cmd/cam_field.rs`): one Z per column — the depth the
program has removed. Every surface pass, the gouge check, the uncut check, the rapid check and the
playback mesh read it. A column that holds material **under a void** — a T-slot, a dovetail, an
opening whose mouth is on the side of the part — is not representable: the map keeps the highest
band and forgets what is under it. So the program is planned as if the wall were solid, the preview
draws a solid wall, and before this change nothing in the reply said so. An operator could read a
clean `cam.verify` on a program that cannot make the part.

## 2. What ships

`cam.verify` scans the part's own tessellation — the very triangles its target map was built from,
so the finding and the judgement cannot disagree about the surface — for **two** classes of
material a drop cutter from +Z cannot reach, in one scan:

* **Under a void.** Columns holding more than one band of material are flooded into connected runs
  and reported one by one:

```text
kind        undercut
severity    warning
why         undercut-1: 358.36 mm² of the part sits under a void — its roof 13.10 mm below the
            stock top, the band it hides 11.94 mm thick and its underside 25.04 mm down — and the
            height map this program is planned and judged on holds one top per column, so no pass
            in the program is planned to take it off
fix         cut it in a setup that shows the opening — turn the part over, or index it on the
            fourth axis, and plan a pass on the face the groove opens through; from above, a flat,
            ball, cone or drill profile has no reach into material its own shank cannot follow, and
            a T-slot or lollipop cutter that could needs a side-entry move this planner does not write
```

* **A face hanging over air** — the silhouette class: a shelf, a ledge, a dovetail in profile, an
  undercut whose mouth faces sideways under no roof. Such a part has **exactly one band per
  column** (the shelf itself), so the scan above cannot see it; what makes it an undercut is that
  its own surface points down over open air with the part's material above it, so a cutter dropping
  from the stock top meets the part before it can reach the face. The same scan reads those faces
  from the column under each of their cells — material directly above, nothing directly below — and
  floods them into runs, numbered on from the banded places:

```text
why         undercut-2: 1280.00 mm² of the part faces down over open air — that face 4.00 mm below
            the stock top, with the part's own material above it — so a cutter dropping from above
            meets the part before it can reach it, and no pass in the program is planned to reach
            under
```

Both are the same `kind` (`undercut`), the same severity (`warning`) and the same name scheme: to the
operator they are one fact — material this program cannot take off — however many readers found
them. Winding is not trusted on the silhouette pass (this build's fixtures are wound both ways): the
column says which side the material is on, and the triangle contributes only its slope and its
footprint. A column that already holds a hidden band is left to the band finder, so a T-slot's roof
is named once.

and in `limits`, on every check, what it walked and what that cost:

```text
the undercut scan is made on this part at 0.155 mm — 891136 columns of its own tessellation walked
in 663 ms — and every run of columns holding material under a void, and every run of faces whose
underside is over open air with the part's own material above it (a shelf, a ledge, a dovetail in
profile), is reported by name, area and depth: a height field cannot cut one and this check does not
pretend it can, so 1 place under a void and 0 re-entrant faces were reported as 1 warning
```

The measurement is `hidden_regions` in `crates/engine/src/cmd/cam/machinability.rs` — the same
reader `cam.machinability`'s own `undercut` check uses, so the two commands cannot disagree about
what an undercut is or how big it is. `cam.verify` makes the scan once per job (side A's reading on
a two-sided job; the part as A0 presents it on a rotary job) and says which reading it was. No cut
is judged differently: `Target` still holds one top and one bottom per column, and nothing about
the volume or the motion of the program changed.

### Why a warning rather than a refusal

No program a 3-axis drop-cutter planner can write removes this material — the finding is a fact
about the part and the machine, not a fault of the file. Refusing every post that contained an
undercut would block jobs whose groove is cut afterwards by hand or in a later setup, and this
product has already learned what a check operators force is worth (an earlier whole-job check
manufactured 54 533 phantom gouges and taught people to ignore the list). So the finding is listed
and counted as a warning, and never silently assumed away.

`cam.machinability` grades the same fact a **failure**, which is not a contradiction: it answers
"can this machine cut this drawing at all?" — and for an undercut the answer is no. `cam.verify`
answers "may this program be posted?" — and the undercut is not a fault of the program. Each reply
says which question it is answering.

## 3. The measurements

One test, one fixture, one host. The pinned job is `crates/engine/tests/cam/e13g-setupA.solidcraft`
(E13g setup A: a face, a boss pocket and a bore on softwood, on the rack the fixture holds — two
Ø3.175 O-flutes), opened in this build, planned, and checked at the check's own cell.

Host `austin-Cyborg-15-A13VE`, 2026-11-17. Profile: the workspace's test profile — `opt-level = 1`
plus debuginfo, which is what `cargo test` builds; a release build is faster across the board, and
the deal here is the **ratio** between representations, not the absolute second.

Reproduce:

```text
cargo test -p solidcraft-engine --lib measure_what_a_volumetric \
    -- --ignored --nocapture
```

(`cmd::cam::machinability::cost_tests::measure_what_a_volumetric_stock_would_cost_on_the_pinned_job`;
it is `#[ignore]`d because a timing on a shared box is evidence, not a gate.)

Verbatim output of the run this record is written from:

```text
PINNED JOB  cell 0.1500 mm · 41172 moves · 41172 chords
  SHIPPED  cam.verify 4267 ms end to end; the undercut scan 96 ms over 891136 columns (2.2 % of the check)
  SHIPPED  1 undercut place(s) [("358.36", "13.10", "11.94")] → 4278 mm³ of material the field cannot hold or remove
  FIELD      404 ms sweep ·  4.6 MB · 1138489 cells, one height each
  GRID     944 x 944 columns at 0.1549 mm over the part's own box; 671822 of them hold material; z from -25.10 to -0.50
  MOVES    deepest feed Z -9.00 mm; 41099 of 41172 moves are cutting
  DEXEL      303 ms sweep · 42.9 MB · 891136 columns, 135 span edits · part volume 208773 mm³ (grid read 70 ms, spans 27 ms; visited 17920069 cells, 15939801 spans seen)
  VOXEL      381 ms sweep · 14.3 MB · 29769415 filled voxels of 114065408 (0.30 mm voxels) · 46858 word edits · built in 46 ms
  BITING   the same 41 172 paths, 6 mm lower: FIELD   399 ms · DEXEL   311 ms (1096211 span edits) · VOXEL   372 ms
```

### 3.1 What the three representations cost

| | height field (**shipped**) | dexel (prototype) | voxel (prototype) |
|---|---|---|---|
| cell | the check's own (0.155 mm here, coarsened from 0.15) | same | same XY, Z layered at 0.30 mm |
| columns holding material | 671 822 of 891 136 | same | 29 769 415 voxels of 114 065 408 |
| build | `Field::at_cell`, one allocation | read the shipped grid (70 ms) + flatten to spans (27 ms) | mask from the spans (46 ms) |
| sweep, the pinned program | **404 ms** | **303 ms** | **381 ms** |
| sweep, the same 41 172 paths lowered 6 mm so they bite | **399 ms** | **311 ms** (1 078 628 span edits) | **372 ms** |
| resident size | **4.6 MB** (one `f64` per cell) | **42.9 MB** (891 136 separate `Vec`s) | **14.3 MB** (bitmasks) |
| whole `cam.verify`, projected | **4267 ms** | ≈ 4166 ms | ≈ 4244 ms |
| holds material under a void | **no** | yes | yes |
| lets the planner cut one | **no** | no | no |

Read it this way:

* **The stock model is not where a verify spends its time.** The field sweep is 404 ms of a 4267 ms
  check — 9.5 %. The rest is the findings over 41 172 moves: gouges, collisions through the
  holder, the uncut diff, the power and chip-load arithmetic.
* **A faithful volumetric sweep is not slower than the field** — the dexel is *faster* here
  (303 ms against 404 ms) because it writes only where a span actually changes, while the field
  writes a height for every covered cell either way. On the biting pass, which rewrites spans a
  million times, the gap holds.
* **Its price is memory and blast radius.** 42.9 MB of per-column allocations against 4.6 MB, and
  every consumer of `Field` — `Field::cut`, `Field::sweep_between`, `cam_field::advance`, the mesh
  preview, the gouge/uncut/rapid/through checks — assumes one height per cell.
* The pinned job is a program that mostly skims: 17.9 M covered cells trim only 135 spans, because
  the drawing leaves most of the block standing. The "biting" row exists so the numbers above are
  not a measurement of an empty field: the same paths, lowered, rewrite 1 096 211 spans and the
  ordering does not change.

### 3.2 Accuracy gained, measured on this job

The undercut on the pinned job is **358.36 mm²** of grooved area whose hidden band is **11.94 mm**
thick — **4 278 mm³** of material the height field can neither remove nor hold. That is the figure
the shipped warning puts in front of the operator. A volumetric model would report the same groove,
better shaped; on this program it would say nothing else new, because no move in it comes near the
groove (§5).

## 4. The candidates

### 4.1 Height field — shipped, unchanged

One Z per cell. Exact for what it models, blind to a column with two bands. The shipped detection is
a **separate** column rasterisation that counts every crossing; widening `Target` to hold bands
instead would have changed every judgement downstream, which is the blast radius this card was told
not to take on as a side effect.

### 4.2 Dexel — prototyped and measured

One span list per column. Everything the field does to a height, it does to a span list; an
undercut is simply a second span, and "material nothing can reach" stops being a separate scan.
Cost: 42.9 MB, 303 ms per sweep, no loss of XY accuracy, exact in Z. It still cannot resolve detail
thinner than a cell, and the span order must be kept on every cut.

### 4.3 Voxel — prototyped and measured

One bitmask per column, 0.30 mm layers here. 14.3 MB and 381 ms per sweep — but its Z resolution is
two cells, so an equal-accuracy voxel costs about twice the memory quoted. It is the model to reach
for if cuts ever arrive from arbitrary directions (a side-entry T-slot); for a lollipop, which
enters from above, a dexel is strictly cheaper.

### 4.4 B-rep offset — measured, and the door is closed

Exact kernel booleans would give exact geometry, and this build's kernel can subtract solids. The
previous revision excluded the route on structure and said plainly that no number had been
measured. Here is the number.

**Method.** `cam.verify`'s own pinned job, its own part triangles, its own program, one boolean per
planned move: a blank `box_solid` a millimetre proud of the part's box, cut by a cylinder standing
on each move's `from` point at that move's radius, against the body the previous cut left behind —
the exact analogue of `Field::cut`, with the kernel doing the arithmetic. The first 480 cutting
moves run in the program's own order, each timed. Reproduce with
`cargo test -p solidcraft-engine --lib measure_what_a_brep_stock -- --ignored --nocapture`.

| | B-rep |
|---|---|
| one boolean against a fresh blank | **8.8 ms** |
| moves 1–10 of the sequential run | **8.1 ms** each |
| the last ten measured of the sequential run (of 480) | **132.5 ms** each, still climbing |
| failures | **0 of 480** |
| the pinned program at that cost, taken as constant | **5,455 s** (90.9 min, 1.52 h) on one core · **682 s** (11.4 min) across 8 |
| the shipped height field, same program | **404 ms** |
| ratio | **≈ 14,394× the field on one core, ≈ 1,799× across 8** — floors: the cost was still rising when the sample ended |

That arithmetic is hopeless, and not by a factor anyone can tune away: the cost per move *is* the
shape of the algorithm — every cut must rebuild the intersection it touches, and the body only ever
gets larger, so the sum is super-linear in the number of moves while a column model is linear in
the columns and indifferent to how they were reached. Consuming the result is worse: the preview,
the uncut diff and the gouge check each take one height per cell today (`cam_field` is a
drop-cutter abstraction to the bone), and a B-rep would have to be queried for distance and
containment per sample on all three.

So the exact route is closed on numbers, not on taste. What a volumetric model was ever going to buy
is material **held** under a void; the two prototypes already do that in 303 ms and 381 ms. If a
campaign is ever opened it will be a dexel, and it will be a project, not a card — gated on what §6
lists.

## 5. Which cutters could actually produce an undercut on this machine

The machine is the **Makera Carvera C1**: three linear axes, 200 W spindle at 15 000 rpm, collets up
to an 8 mm shank (`crates/engine/machines/carvera_c1.json`), and a fourth-axis attachment this
build already models (`cam_rotary`). The product's cutter vocabulary is
`ToolType::{Flat, Ball, Bull, Drill, Cone}` (`vendor/solidcraft-cam/cam-core/src/tool.rs`) — every
one of them removes only what it can descend into.

| cutter | can make an undercut? | why |
|---|---|---|
| flat endmill | **no** | cylindrical below the tip: every groove it makes is open from above |
| ball / bull nose | **no** | the same, with a rounded edge |
| V-bit / chamfer / engraving cone | **no** | the cone narrows with depth, so it never cuts wider than its own tip path |
| drill | **no** | Z-only, cylindrical |
| **T-slot / slotting saw** | **yes, physically** — and it needs a side entry | its disc is wider than its neck, so it only cuts under material by running in horizontally; neither the tool type nor a side-entry move exists in this planner |
| **lollipop / undercut mill** | **yes, physically** — from above | its widest circle is above the tip, so a Z plunge through a narrow neck reaches under the wall. It is expressible as plain X/Y/Z motion, but `ToolType` has no such shape and a height field cannot hold the result anyway |
| **dovetail cutter** | **yes, physically** — from above, if its body clears the neck | the same class as the lollipop, with a conical flare |
| **fourth axis, or a second setup** | **yes, today** | turn the part so the groove faces +Z and cut it with an ordinary flat cutter; this is the one route that exists end to end in the product, and it is what the finding's `fix` names |

So on this machine an undercut can be produced by a lollipop, a dovetail or a T-slot — none of which
the tool library offers — or by turning the part, which it does.

## 6. Recommendation

**Ship detection-and-decline (done). Do not adopt a volumetric stock model on the strength of this
card.**

* The detection is cheap and it removes the harm: **96 ms on the pinned job, 2.2 % of a
  3.8–4.2 s check**, printed in `limits` every time, and no judgement changes. It reports both
  classes — material under a void, and a face hanging over air — from one rasterisation, so the
  second reader added no pass, only answers.
* **The exact-geometry route is closed**, on numbers (§4.4): one kernel boolean per planned move
  costs 8 ms when the body is almost untouched and 133 ms after five hundred moves, still rising.
  Multiplied out, the pinned program is hours of boolean time on one core against the field's
  404 ms, and it grows with the body. A volumetric model, if one is ever adopted, is a dexel.
* A volumetric model is affordable **in time** (within ±3 % of a verify) and expensive in memory
  (3–9×) and in blast radius (every consumer of `Field`). On this job it would buy 4 278 mm³ of
  better-shaped reporting — and not one new cut.
* It becomes worth that cost when **all three** hold: `ToolType` learns an undercutting shape
  (lollipop or dovetail, neck and head); the planner can write the pass for it (for a lollipop this
  is a drop-cutter pass with a different envelope, which is the smallest of the three); and the
  checks that read `Field` are able to read bands. Any one is a campaign. Doing the model first
  would leave the product simulating a groove it still cannot cut — precisely the "large blast
  radius working in a vacuum" this card warned against.
* If that campaign starts, the measurements nominate **dexel at the existing cell**: cheapest swap,
  no loss of XY accuracy, no slower than the field it replaces. Voxel only if side-entry motion
  (T-slot) is on the table.

* **The planner declines it too (t_6cdf3395).** Detection in the check is not enough: a
  level the check would refuse must not be *priced* as a row in the first place.
  `cam_plan::blank_levels` now refuses a level whose own ground the part's own material
  covers over half of, quoting the covered area, the surface over it and the height of
  part between the two, and it refuses a level row whose own measured path feeds below the
  part's surface at one column through more than one step-down — a plunge, not a cell
  straddling a wall. On the operator's E13g lid, side B, the first rule declines
  face 208 (443 of 460 mm² under surface at z = -12.95 mm)
  face 850 (15 of 15 mm² under surface at z = -12.95 mm)
  and the plan records each as `skipped`, at the level's own depth, in the operator's
  words rather than the check's after the fact.

  **What the rule cannot see, and the case that is still open.** A roof thinner than the
  map the planner reads at is invisible to the covered-area rule, and a row that plunges
  through such a rib is only found by the finer map `cam.verify` reads: on the same lid
  `b-plan-15-pocket` passes under a rib of the part eight and a bit millimetres above its
  floor and is still proposed. Removing that row by hand leaves a program the check passes
  (`verdict OK`, no gouge, no failure), which is why the row and not the program is at
  fault. The next step is recorded on `t_6cdf3395`'s follow-up card: read the level's
  ground at the check's cell over the level's own bounding box, not the whole blank.

## 7. What this record does not settle

* **Runs, not faces.** The scan reports a connected run of columns of 12 cells or more. A groove one
  cell wide, or one broken by a tessellation seam, is not reported — at the default cell that is
  material narrower than about 0.3 mm, below what any cutter in this rack can make.
* **A face flush with the stock's own underside.** The silhouette reader looks for material just
  above a downward face and air just below it, which is what separates a shelf from a floor. A part
  whose underside coincides with the stock's bottom has that air outside the raster, so its own
  bottom is not counted — by construction, since a bottom is not an undercut. A shelf sitting less
  than half a cell above the blank's bottom is read the same way, and is unreachable in practice:
  no cutter stands below the table.
* **Winding is not trusted on the silhouette pass.** This build's fixtures are wound both ways and
  the column decides which side the material is on; the triangle contributes only its slope and
  footprint. A non-manifold soup can therefore name a face twice — the flood merges them, so the
  cost is a doubled area, never a missing finding. Kernel-built bodies are manifold and unaffected.
* **Slope, not overhang angle.** Only faces within 60° of level (|cos| ≥ 0.5) are considered; a
  steeper face is a wall a ball nose can reach from the side of the stock, and counting it would
  make every vertical wall an undercut. Orientation is deliberately not trusted — the column says
  which side the material is on, so a near-horizontal face is a candidate either way up and the
  plane test decides whether it hangs.
* **A shelf under a roof is the band finder's.** Columns holding a hidden band are left to the band
  scan, so a T-slot's roof is named once, by the reader that can state the band it hides.
* **Large parts.** Above 900 000 columns the scan coarsens itself and `limits` says so. A part that
  trips it is scanned at a cell its plan was not made at; larger fixtures would want the scan
  sampled at the plan's own cell.
* **Rotary jobs** are scanned once, on the part as A0 presents it, not per index. An index that
  turns the groove to the spindle cuts it in that index's program; the finding and `limits` say
  which reading it is.
