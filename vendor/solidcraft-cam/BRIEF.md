# solidcraft-cam — project brief and contracts

Status: phase 1 build. Started 2026-10-29.

## What this is

A CAM (computer-aided manufacturing) tool that takes parts modelled in **SolidCraft**
(open-source parametric CAD, Rust, truck B-rep kernel, MIT/Apache-2.0) and produces
verified G-code for Austin's **Makera Carvera** CNC, with a **playable material-removal
simulation** so a cut can be watched before it is run on metal.

Fusion 360's Manufacturing workspace is the reference point for what "CAM" means here.

## Hard requirements (from Austin, 2026-10-29)

1. **Simulation is not optional and not a static render.** Austin must be able to press
   play and watch the stock get cut away, scrub back and forth, and see for himself that
   nothing crashes. A "trust me, it's fine" report is not a deliverable.
2. **Designed for future SolidCraft releases.** SolidCraft ships several releases a day
   and defers CAM entirely. Therefore: never depend on SolidCraft internals, its crates,
   or its command registry. Consume only **stable interchange formats** (DXF, STEP, STL,
   3MF) and treat SolidCraft as an external producer. Integration into its UI comes later,
   and only through that same boundary.
3. **Do not fork his existing production tooling.** Austin already has a working
   Carvera toolchain inside his EDA app (kstudio). Reuse its G-code dialect and probing
   conventions; do not invent a second, subtly different post-processor.
4. Austin's UI preference: **single-file HTML viewer**, Three.js, high contrast, never
   grey-on-grey, controls that work with one hand on a laptop trackpad.

## Scope for phase 1

2.5D only: facing, pocket clearing, contour/profile with holding tabs, drilling/peck, circle milling (bore), and adaptive (constant-engagement) clearing, which is opt-in per job.
Input: DXF (from SolidCraft sketch export or sheet-metal flat pattern) and STOCK reference.
Output: `toolpath.json` (machine-specific only at the post stage, never in the core).

## Austin's answers, 2026-10-29 (after dispatch — treat as authoritative)

**Cutting setup.** 1/8" (3.175 mm) **single flute "O"-flute** end mill in **PVC foam
board**. Single flute + our material means: high RPM, generous chipload, few passes in foam,
and ramped or helical entry as the default rather than a vertical plunge. Do not default to
the conservative aluminum numbers you find in the usual feeds/speeds tables.

**Work origin:**
- The exact G54 convention on the Carvera is unresolved — Austin will pin it down later. Do
  not bake any assumption into the toolpath core: the work offset is an explicit field.
- More useful than a fixed origin: let the stock be any size and shape, let Austin pick which
  corner (or point) of the stock to place the part against, and compute the offset from that
  choice. The sheet corner is a UX decision, not a kernel one.

## Phase 2 requirements (from Austin, do not lose these)

1. **Sheet / stock definition UI-level concept.** Tell the tool the size and shape of the
   workpiece I have; pick which corner to start from; the tool places the part on it.
2. **Sheet state tracking.** Remember a sheet between jobs: if a region was already cut,
   the next job automatically moves to fresh unused space on that same sheet. This implies
   a small persistent store per sheet (size, material, used regions, operations placed).
3. **Auto-arrange / nesting.** Given several parts and one sheet, pack them automatically
   and tell me the layout before it cuts. Bounding-box packing first (with 90°/180°/free
   rotation), true polygon nesting second.
4. **Tooling advisor.** Recommend tooling from material and job type — diameter, flute
   count, RPM, chipload, feed per tooth, stepdown/stepover — and say why. Must be
   conservative-but-real for foam and plastic, and must know the Carvera's spindle limits.

### Design consequence for the core

Operation settings (feed, plunge, RPM, stepdown, stepover, entry style) are **inputs** that
an advisor fills in, never hardcoded constants — the tooling advisor and the nesting layout
must both be able to drive a job without touching the CAM core.

3D roughing and finishing (waterline, drop-cutter, rest machining) is phase 2.

## The one interface that matters

`toolpath.json` is the contract between the CAM core and the viewer. Both sides are built
independently against this document — do not change it without updating this file.

```jsonc
{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera", "work_offset": "G54" },
  "stock": {
    "size": [100.0, 60.0, 12.0],      // X, Y, Z
    "origin": "top_center",            // stock coordinate convention
    "material": "aluminum_6061"
  },
  "tools": [
    { "id": "T1", "type": "flat|ball|bull|drill", "diameter": 3.175,
      "flutes": 2, "flute_length": 12.0, "rpm": 12000 }
  ],
  "operations": [
    {
      "id": "op1", "type": "face|pocket|contour|drill|bore|adaptive", "tool": "T1",
      "settings": { "stepover": 2.0, "stepdown": 1.0, "feed": 800.0,
                    "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [10.0, 10.0, 10.0] },
        { "kind": "feed",  "to": [10.0, 10.0, -1.0], "feed": 200.0 },
        { "kind": "arc",   "to": [20.0, 10.0, -1.0],
          "arc": { "center": [15.0, 10.0], "clockwise": false, "plane": "xy" } }
      ]
    }
  ],
  "meta": { "generator": "solidcraft-cam", "generated_at": "ISO8601", "warnings": [] }
}
```

Rules for the contract:
- `segments` are absolute positions in the stock frame, always three components.
- A `rapid` never cuts; a `feed` always carries its `feed` rate in mm/min.
- `arc` is optional geometry; viewers may approximate it as line segments, the post-processor
  must not.
- Unknown fields are ignored, missing optional fields are defaulted — this is what keeps the
  viewer working against older and newer generators.

## Layout

```
~/solidcraft-cam/
  crates/        Rust workspace: geometry, toolpath generation, post processors, CLI
  viewer/        single-file HTML + Three.js simulation (reads toolpath.json + stock)
  fixtures/      sample parts, DXFs, expected outputs, tests
  docs/          this brief, the Carvera dialect notes, format research
```

## Verification standard

Nothing is "done" because it compiles. Every operation needs a test part with a known
correct result, and the G-code needs to survive the simulator without gouging the part or
driving the toolholder into the stock. Real-machine verification is Austin's call, on scrap.