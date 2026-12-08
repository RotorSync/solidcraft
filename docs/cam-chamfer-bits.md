# Chamfer bits: the numbers to measure, and the ones the planner needs

A countersink is a cone cut into the rim of a hole. A flat cutter cannot follow that wall — at every
constant depth its disc crosses the wall above it — so `cam.plan` plans a countersunk mouth with a
**chamfer cutter** (`kind: "chamfer"`), one plunge whose tip stops on the cone's own apex. This page
is the measurement sheet for such a cutter: what to put on it, and which numbers the planner
actually reads.

> **Test values are not a bit.** While a cutter is unmeasured nothing may be stored for it with
> guessed geometry. The row in the rack should carry `TEST` in its name until every required number
> below has been taken off the real part of it. The pathway is proved with exactly such a TEST row
> (see *The proof* at the foot of this page); the programme the machine runs must come from the
> operator's own numbers.

## What a chamfer bit is asked to do here

* a **countersunk hole** the design models as a cone (`solid.hole {type: "countersink"}`);
* a **deburr** pass on a released edge (`cam.deburr`), where the same shape matters but the depth is
  set by the burr rather than by a drawn wall.

## Where a cutter is defined

Two doors, one rack row:

* **Manufacture → Rack** in the app: the row's *kind* is a chip row (`flat`, `ball`, `drill`,
  `engraving`, **`chamfer`**, `thread_mill`), the tip angle and the tip flat have their own fields,
  and *by hand* ticks the cutter as one that is chucked by the operator instead of fetched from a
  pocket. The tool number field is the `T` word the programme writes.
* **`cam.job.create`** with a `tools` entry (or `cam.tools.set` to edit the rack in place):

  ```json
  cam.job.create {"tools": [
    {"number": 7, "kind": "chamfer", "name": "TEST chamfer — NOT measured",
     "diameter": 4.0, "tip_angle": 90, "tip_diameter": 0.1,
     "flute_length": 8.0, "overall_length": 16.0, "shank": 3.175, "flutes": 2,
     "rpm": 8100, "feed": 81, "plunge": 40, "stepdown": 0.45, "stepover": 0.45}
  ]}
  ```

`kind` and `tip_angle` are what make it a chamfer bit at all; without the angle a `chamfer` row is
planned as a flat cutter of its waist and the countersink rows are refused.

## The measurements

Take every number with the bit **out of the machine**, on the bench. The instruments column is what
is usually to hand; nothing exotic is required.

| # | Measurement | Instrument | Field | Needed? |
|---|---|---|---|---|
| 1 | **Included tip angle** — the full angle across the cone, both flanks | machinist's protractor or an angle gauge on the flanks; or derive it (§ below) | `tip_angle` | **Required** — it is the shape |
| 2 | **Largest cutting diameter** — across the widest part of the flutes | calipers | `diameter` | **Required** — must reach the mouth's rim |
| 3 | **Usable flute length** — from the tip to where the flutes stop clearing chips | calipers, or the maker's drawing | `flute_length` | **Required** for a countersink: the plunge to the cone's apex is bounded by it |
| 4 | **Shank diameter** — the part the collet grips | calipers | `shank` | **Required in practice** — it must be a collet the machine has |
| 5 | **Tip flat** — the small flat ground at the very point, zero on a true V | calipers, magnifier; a nip of the caliper jaws on the point | `tip_diameter` | Optional for planning; **used** by the drawn cutter and by `cam.verify` |
| 6 | **Flute count** | eye / maker's drawing | `flutes` | Optional — feeds the chipload |
| 7 | **Overall length** — tip to the end of the shank | calipers | `overall_length` | Optional — the simulation draws the bit to it |
| 8 | **Slot** — the `T` number, and whether it sits in a pocket or is fitted by hand | the rack you are building | `number`, `hand_loaded` | **Required** — it is the `M6 T…` the programme writes |

The **five numbers the planner genuinely needs** are therefore 1–4 and 8. The other three describe
the bit to the operator, the drawing and the chipload, and may be left blank; a blank is drawn as a
plain cone of the stated angle and no length is invented for it.

### Deriving the angle when there is no protractor

Hold the bit point-down on a flat, mark two points on the flanks at a known height, and measure
across them:

```
included angle α = 2 · atan( (R − r) / h )
```

with `R` the half-width at the lower mark, `r` the half-width at the upper mark, `h` the height
between them. Measuring two diameters `D₁`, `D₂` a distance `h` apart is the same arithmetic with
`R = D₁/2`, `r = D₂/2`. On a 90° bit `R − r = h`; on a 60° bit the difference is `h/√3`.

Measuring the cone directly (widest diameter `D`, and the distance `h` from that diameter to the
point) gives `α = 2 · atan( D / (2h) )` when the point is a true V; subtract the tip flat's radius
first (`(D/2 − tip/2) / h`) when it is not.

## How each number is used, and what a bad one costs

`cam.plan` finds a countersink by looking for a cone face standing on a mouth (`CSINK_COAXIAL_MM`
0.05 mm of the loop's centre, opening downwards). It then looks down the rack for a cutter with:

* `kind: "chamfer"` and a `tip_angle` — otherwise it is not a cone and cannot match the wall;
* **half the included angle within 0.5° of the wall's** — a 90° wall takes a 90° bit;
* **`flute_length` at least the depth its own route needs** — the plunge to the apex
  (`mouth radius ÷ tan(half angle)`) for a bit that spans the mouth, or the wall's own depth
  (`(mouth radius − neck radius) ÷ tan(half angle)`) for a narrower bit, whose innermost lap stops on
  the neck's rim rather than at the apex. A Ø6.6 mouth at 90° on a 1 mm neck is 3.3 mm to the apex
  and 2.8 mm to the rim: a bit with 2 mm of usable flute cannot spot it on either route, and one
  with 2.8 mm can — in laps.

When no cutter in the rack matches, the plan does not silently cut it flat: the mouth is listed
under `skipped` with the sentence an operator can act on —

> … It takes a cutter of the wall's own angle: mount a 90° countersink or spot drill
> (`kind: "chamfer"`, `tip_angle: 90`) at least Ø6.6 across with 3.3 mm of flute, and the plan spots
> this mouth in one plunge 3.3 mm below the face — the tip runs on the cone's own apex. Or mount a
> narrower bit of the same angle with 2.8 mm of flute and the plan orbits it round the mouth in laps,
> the innermost one stopping on the neck's own rim …

**Diameter** is what decides *how* the mouth is cut, not whether it is. A bit whose waist spans
the mouth is driven to the cone's apex in one plunge. A bit narrower than the mouth is **orbited**
round it, lap by lap, and that is exact rather than approximate: the planner puts each lap's tip
`d(R) = (M − R − t)/tan α` below the face, which lays the outward flank **on** the design's own
cone across its whole span, so consecutive laps re-cut the same wall and leave no scallop on the 45°
wall at all (`vendor/solidcraft-cam/cam-core/src/ops/orbit.rs`). A Ø2.0 bit, whose flank spans about
1 mm, therefore opens a Ø4.0 mouth flush in a single lap — measured, `cam.verify` `OK`, 0 missed
places, and *correctly* so: nothing on that wall is left standing.

So **a narrower bit is a slower route to the same wall, not a wrong one**. What it costs is laps;
what it needs is flute that reaches the **deepest lap of its own ladder** — the lap that grazes the
rim sinks its tip `d/2 − tip flat` below the face (half its own widest diameter, less its tip flat),
and the innermost lap stops on the neck's own rim at `(M − neck)/tan`, whichever is deeper. A
crushing plunge to the virtual apex `M/tan` is not needed by either route, and the refusal sentence
names both figures for the route the rack is missing.

This page used to say the mouth's wall could stand uncharged, the check blind to a narrow bit. That
gap is closed, and it was never about the bit's width: a programme that leaves the funnel uncut (the
bore accepted without its chamfer row) is now charged for the ring, at the ring's own coordinate and
depth. Size the bit by the mouth anyway — the plunge is one move and the orbit is many.

**Shank** is held against the machine profile's collets (Carvera: S1 3.000, S2 3.175, S3 4.000,
S4 6.000, S5 6.350, S6 8.000 mm). A shank no collet grips is refused by name when the rack is
written, not when the programme is posted.

**Tip flat** does not move the planned depth — the planner drives the *tip* to the apex, which is
conservative for a flat-tipped bit — but it is what the drawn cutter and the verification's cone
model are made of. Leave it at zero for a true V bit; write the real flat for a bit that has one.

## The programme the row produces

A chamfer row posts like a drill: the tool is changed, the spindle runs at the row's speed, the bit
is rapid-positioned over the mouth, dropped to the safe plane, and plunged once to the row's depth.
Two ways the same row reaches the spindle, both of them exercised (see *The proof*):

* **In a pocket** (`number: 1..6` on the Carvera): the programme writes `M6 T2` and the changer
  fetches it.
* **Outside the rack** (`number: 7` or above): the programme writes `M6 T7` with no collet operand,
  preceded by a manual-change line naming the cutter, and the setup sheet's *STAGING* block lists it
  under **hand change** rather than **rack-loaded**. The machine stops at that `M6` for the operator
  to fit the bit.
* **By hand with `hand_loaded: true`**: the fetch is removed from the change block altogether — no
  `M6` is written, because there is no `G43` in this firmware and the `M6` is what drives the fixed
  setter. Such a bit is the operator's own Z zero, and `cam.verify` says so in `limits`. One
  hand-loaded cutter per programme, and it must be the one that runs first.

## The proof

`t_6f95ac44` exercised this whole path with a row that is labelled TEST everywhere it is written:

| what | value | where it came from |
|---|---|---|
| plate, countersink | 40 × 30 × 4 mm, Ø2.2 bore, Ø4.0 mouth at 90°, 0.9 mm of wall | the CAM suite's own countersink fixture |
| TEST chamfer row | `kind: "chamfer"`, Ø4.0, `tip_angle` 90, `tip_diameter` 0.1, `flute_length` 8.0, `overall_length` 16.0, shank 3.175, 2 flutes | the countersink fixture's spot cutter, with the tip flat from the library's chamfering bit |
| rack case | T2 in a pocket | `M6 T2` in the programme |
| hand case | T7, outside the 6-pocket rack | bare `M6 T7` plus the manual-change line |
| hand-loaded case | T7 with `hand_loaded: true` | no `M6` at all; the change block says so |

Saved, reloaded and compared: the job's CAM block (every cutter field — angle, tip flat, both
diameters, flute and overall length, the slot and the hand-loaded flag) came back **byte-identical**,
and the programme planned from the reloaded document carried **the same motion blocks** as the first
one. Both posts passed `cam.verify` (verdict `OK`, `missed_material_places` 0, `gouge_moves` 0) and
the readback (`round_trip: true`, `faults: []`) with no `force`.

An operator filling in a real bit replaces the TEST row's numbers with measurements 1–4 and 8 and
renames the row to the bit it is. Nothing else in the pathway changes.
