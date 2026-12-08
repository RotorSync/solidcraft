# SolidCraft CAM Test Suite Specification

**Target machine:** Makera Carvera C1 (Community firmware 2.2.0c)  
**Scope:** End-to-end verification of `vendor/solidcraft-cam/cam-core`, `vendor/solidcraft-cam/post`, and `crates/engine/src/cmd/cam/` (planner, sequencer, verifier, flip/setup, keepouts, feeds & speeds).  
**Philosophy:** Every test is objective, automated, and machine-checkable against physical stock-removal simulation, geometric truth, G-code lexical rules, and Carvera machine limits. Tests are deliberately strict; thresholds are physically justified and must never be weakened without a written physical derivation. Unsupported capabilities are encoded as active failing tests (`UNSUPPORTED: <reason>`), never `#[ignore]`d, so coverage gaps remain visible until implemented.

---

## 1. Machine & Physical Reference Constants (Makera Carvera C1)

All limits and timing baselines derive from `crates/engine/machines/carvera_c1.json`, `vendor/solidcraft-cam/carvera-dialect.md`, and Carvera Community firmware 2.2.0c:

| Parameter | Value | Basis |
|---|---|---|
| Bed / working envelope | `360.0 × 240.0 × 135.0 mm` | `carvera_c1.json` (`envelope`, `travel.z`) |
| Spindle speed range | `1,000 – 15,000 RPM` | Carvera C1 spindle |
| Planner acceleration | `150.0 mm/s²` | Community FW `config2.default` (`estimate.rs`) |
| Junction deviation | `0.01 mm` | Community FW `config2.default` (`estimate.rs`) |
| Rapid feedrate | `3,000 mm/min` | `DEFAULT_RAPID_MM_MIN` |
| ATC tool change overhead | `5.0 s` | `DEFAULT_TOOL_CHANGE_SECONDS` |
| Firmware Z park height | `G53 G0 Z-3.000` | `ATCHandler.cpp` `coordinate.z_clearance` |
| 4th-axis safe Y park | `G53 G0 Y-100.000` | `Carvera.cps` `yAxisSafePosition` |
| ATC tool numbering | `0` = wireless probe (Z-only), `-1` = empty, `1..6` = ATC rack, `8888` = laser, `999990` = wired 3D probe | `carvera-dialect.md` §1 |
| Common Carvera cutters | **T1**: Ø3.175 mm (1/8") long 1-flute O-flute (`flute_length` 17–25 mm); **T4**: stiffer multi-flute / 6 mm end mill; **T6**: Ø6.0 mm 90° chamfer mill (`tip_diameter = 0.20 mm`) | Austin's rack & `makera_tools.json` |

---

## 2. Verification & Simulation Checkers

Every cutting test in `cam-core` is evaluated by an independent test-harness simulator (`vendor/solidcraft-cam/cam-core/tests/suite/sim.rs`) rather than trusting planner self-reports.

### 2.1 Stock-Removal Simulator (`StockSim`)
- **Resolution:** Fine regular heightfield with cell size **`<= 0.05 mm`** (`0.05 mm` standard; **`0.025 mm`** for deburr, chamfer, thin-wall, and micro-feature tests).
  - *Physical justification:* Carvera mechanical repeatability is ~0.01–0.02 mm; a 0.05 mm cell resolves wall positions to ±0.025 mm and 0.025 mm resolves 0.25 mm deburr bevel legs to 10 samples across the chamfer face.
  - *Limitation (honest gap):* A single-value heightfield `z(x, y)` cannot represent overhangs/undercuts (two Z bands over one XY). Category M (undercut & side-cutting tools) specifies a multi-band Z-interval dexel simulator required in Phase 2 alongside those tool types.
- **Tool Envelope Swept:**
  1. **Cutting profile** (`0 <= dz <= flute_length`): exact analytical cross-section `rise(r)` for `Flat`, `Ball` (hemisphere), `Bull` (flat + torus), `Drill` (118° conical point + cylinder), and `Cone` (flat `tip_diameter/2` + conical flank at `tip_angle/2` up to waist `diameter/2` + cylinder).
  2. **Unfluted shank** (`flute_length < dz <= stickout`): cylinder of `shank_diameter` (defaults to `diameter` when omitted). Any remaining stock protruding inside `r <= shank_radius - 0.01` above `z_tip + flute_length + 0.05` records a **shank collision**.
  3. **Collet / holder** (`dz > stickout`, default `stickout = flute_length + 15.0 mm`, `holder_diameter = 16.0 mm` for Carvera ER11 nut): any stock or clamp obstacle inside `r <= holder_radius` above `z_tip + stickout` records a **holder collision**.
- **Segment Sub-stepping:** Every `Feed` and `Arc` segment is sampled at step `<= min(0.05 mm, 0.5 * cell_mm)`. `Arc` segments are analytically swept along their circular/helical locus.

### 2.2 Standard Machine-Checkable Invariants
1. **Gouge Check:** Against an analytical target solid `z_target(x, y) -> Option<f64>` (where `None` means cut-through/air). Any cell where the target exists and `z_sim(x, y) < z_target(x, y) - gouge_tol` is a gouge.
   - Standard 2.5D vertical walls: cells within `0.6 * cell_mm` of a vertical wall transition are evaluated against the exact 2D boundary distance (`signed_dist > 0.6 * cell_mm`) so grid aliasing never masks real gouges or creates false positives.
   - Default threshold: **`max_gouge <= 0.010 mm`** for 2.5D ops; **`<= 0.025 mm`** for 3D heightfield ops (bounded by `HeightMap` sampling cell + bilinear chord error).
2. **Remaining-Stock Check:** In every region an operation claims to finish (excluding mathematically unreachable inside corners where exact boundary distance `< r_tool`, unless rest machining is tested): `z_sim(x, y) - z_target(x, y) <= stock_tol`.
   - Default threshold: **`<= 0.020 mm`** for 2.5D floors/walls; **`<= theoretical_scallop + 0.040 mm`** for 3D finishing.
3. **No Rapid (`G0`) Through Material:** Every `Segment::Rapid` is sampled along its 3D path. Unless it is a pure vertical retract (`hypot(dx, dy) <= 1e-4 && dz > 0`), the entire tool+shank+holder envelope must clear remaining stock and fixtures by **`>= 0.05 mm`**.
4. **Limits & Keepout Check:** Every move stays within Carvera machine travel (`360 × 240 × 135 mm`), declared stock/work limits (where applicable), and outside 3D clamp/bolt keepout volumes (checked against tool + shank + holder).
5. **Engagement & Chip-Load Check:** On cutting moves, instantaneous radial engagement `ae/D` is estimated from leading-edge material contact; verifies adaptive clearing limits (`ae/D <= 0.55` outside entry) and full-slot vs partial-width feed ratio (`feed_slot <= 0.75 * feed_partial`).
6. **Motion-Efficiency Metrics:**
   - `origin_detour_count`: rapid visits to `(0, 0)` when neither adjacent feature is within 3 mm of `(0, 0)` — must be **`0`**.
   - `retract_count`: lifts from `z < 0` to `z >= safe_z`.
   - `air_cut_ratio = cut_air_mm / (cut_engaged_mm + cut_air_mm)`: fraction of feed/arc length below `safe_z` removing `< 1e-4 mm³` of material.
   - `estimated_seconds`: computed via `cam_core::estimate::estimate` with Carvera C1 `PlannerLimits::firmware_default()`.
7. **G-code Dialect & Carvera Output Check (`post`):** Strict line-by-line lexer checking header summary ordering, zero `M0`/`M1`/`PAUSE`, zero unrequested probing, Z-only wireless probe, zero `A`/`B` words outside comments/`M118` on 3-axis jobs, valid `M6 Tn`, `G4 S<int>`, `M2` ending, and safe 4th-axis `G53 Z` then `G53 Y` then `G0 A` sequencing.

---

## 3. Needed Tool Model Extensions (Categories F & M)

Today `cam_core::tool::ToolType` only has `Flat`, `Ball`, `Bull`, `Drill`, `Cone`. To support thread milling (Category F) and undercut/side-cutting tools (Category M), the engine requires:

```rust
pub enum ToolType {
    // Existing:
    Flat, Ball, Bull, Drill, Cone,
    // Required for Category F:
    ThreadMill,
    // Required for Category M:
    SlotCutter,   // Woodruff / O-ring radial slotting cutter (e.g. Harvey 970393)
    Dovetail,     // Angled undercut cutter
    Lollipop,     // Spherical undercut ball mill (>180° wrap, reduced neck)
    SlittingSaw,  // Arbor-mounted cutoff / slitting saw
    TSlot,        // T-slot / keyseat cutter
}
```

Required physical geometry fields on `Tool`:
- `neck_diameter: Option<f64>` — reduced neck behind the cutting head (mandatory for `SlotCutter`, `Dovetail`, `Lollipop`, `TSlot`, `ThreadMill`).
- `neck_length: Option<f64>` — axial reach from tip/head to shank shoulder (governs collision clearance against overhanging walls).
- `cut_thickness: Option<f64>` — axial head thickness / kerf width (`SlotCutter`, `SlittingSaw`, `TSlot`).
- `arbor_diameter: Option<f64>` — arbor/hub diameter for `SlittingSaw` (bounds max radial cut depth to `(diameter - arbor_diameter) / 2 - clearance`).
- `pitch_range: Option<(f64, f64)>` or `thread_angle_deg: Option<f64>` — thread profile (60° metric/UN, single-form vs multi-form) for `ThreadMill`.
- `undercut_angle_deg: Option<f64>` — dovetail flank angle (e.g. 60°, 45°, 66° for AS568 dovetail O-ring glands) for `Dovetail`.

Required kinematic rules enforced by planner + simulator:
1. **No vertical plunge in solid** for any side-cutting tool (`SlotCutter`, `Dovetail`, `SlittingSaw`, `TSlot`): must enter vertically only in open air or pre-cleared bore/slot, then feed radially/axially from an open side, and retract radially back to clearance before lifting Z.
2. **Radial reach check:** radial groove depth MUST NOT exceed `(diameter - neck_diameter) / 2 - neck_clearance` (default `neck_clearance >= 0.25 mm`, or `(diameter - arbor_diameter)/2 - 0.5 mm` for slitting saws).
3. **Multi-band dexel simulator:** per-column sorted list of solid Z intervals `Vec<(f64, f64)>` so grooves, dovetails, and T-slots can be swept and verified for gouge, residual stock, and neck/arbor collision.

---

## 4. Test Matrix (Categories A – O, 93 Tests)

### Category A — 2D Profiles (`cam-core/tests/suite/cat_a.rs`, 7 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `a01_outside_closed_profile_tabs` | 50×34×6 mm plate with R4 corner fillets on 66×50×6 mm stock | `contour` (`Side::Outside`, depth -6.0, 4 tabs: 5 mm wide × 1.5 mm tall), Ø3.175 flat | `max_gouge <= 0.01 mm`; wall error `<= 0.02 mm`; all 4 tabs present with height `1.50 ± 0.06 mm` and width `>= 4.4 mm`; 0 rapid crashes; climb cut (`conventional_mm == 0`) |
| `a02_inside_closed_profile_window` | 60×40×6 mm frame with 28×18 mm window (R3 corners) | `contour` (`Side::Inside`, depth -6.0, arc lead-in/out R1.5), Ø3.175 flat | `max_gouge <= 0.01 mm` on frame; window wall within `0.02 mm` of nominal; lead-in/out never cross finished wall; 0 rapid crashes |
| `a03_onion_skin_through_profile` | 40×30×6 mm cover profiled outside in two ops: skin pass (-5.80) + break pass (-6.05) | 2× `contour` (`Side::Outside`), Ø3.175 flat | After op 1: continuous perimeter skin `0.20 ± 0.025 mm` thick; after op 2: fully parted (`z <= -6.00 mm`) around 100% of perimeter; `max_gouge <= 0.01 mm` |
| `a04_open_profile_trace_slot_and_edge` | 50×30×8 mm block with open U-edge trim (3 connected edges) + open 20 mm slot | `trace` (`TraceSide::Left`, depth -4.0) + `trace` (`TraceSide::On`, depth -3.0), Ø3.175 flat | Open path does NOT close across part interior (`max_gouge <= 0.01 mm` along open chord); trimmed edge lands at exact offset `± 0.02 mm`; slot width `3.175 ± 0.03 mm` |
| `a05_profile_tiny_feature_vs_tool` | 40×30×6 mm plate with Ø2.5 mm hole (inside) and 2.0 mm exterior notch | `contour` (`Side::Inside` on Ø2.5 -> must fail) + `contour` (`Side::Outside` on notched plate), Ø3.175 flat | Inside contour of Ø2.5 mm with Ø3.175 tool MUST return `Err`; outside contour MUST NOT gouge notch walls (`max_gouge <= 0.01 mm`) |
| `a06_sharp_inside_corners_unreachable_radius` | 50×50×6 mm L-bracket with sharp 90° inside corner | `contour` (`Side::Outside`, depth -6.0), Ø6.0 flat (`R = 3.0 mm`) | `max_gouge <= 0.01 mm` at sharp vertex; uncut corner fillet radius matches `3.00 ± 0.06 mm` (exact geometric radius); 0 overcut loops |
| `a07_multi_pass_finish_wall_accuracy` | Irregular 5-sided polygon (approx 44×36×6 mm) | Rough `contour` (`radial_stock = 0.25`, stepdown 2.0) + Finish `contour` (`radial_stock = 0.0`, stepdown 6.0), Ø3.175 flat | After rough: uniform allowance `0.25 ± 0.035 mm`; after finish: wall accuracy `<= 0.02 mm`, `max_gouge <= 0.01 mm`; finish executes 1 depth level only |

### Category B — Pockets (`cam-core/tests/suite/cat_b.rs`, 7 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `b01_rect_pocket_with_single_island` | 60×44×10 mm housing, 46×30×5 mm pocket + central 14×10 mm island | `pocket` (depth -5.0, stepdown 1.5, stepover 1.4), Ø3.175 flat | `max_gouge <= 0.01 mm` on outer walls & island; reachable floor cleared to `-5.00 ± 0.02 mm` (`>= 99%` area); 0 rapid crashes over island |
| `b02_nested_island_in_moat` | 54×54×8 mm block: Ø44 outer pocket (-5.0) containing Ø26 island with Ø12 inner pocket (-4.0) | 2× `pocket` (outer annular moat + inner pocket), Ø3.175 flat | Both pockets cleared to target depths (`± 0.02 mm`); annular island ring preserved (`max_gouge <= 0.01 mm`); 0 rapid crashes across island |
| `b03_narrow_neck_dumbbell_pocket` | Two 16×16 mm lobes joined by a 3.6 mm wide × 10 mm long neck, depth -4.0 mm | `pocket` (aluminum, `EntryMode::Auto`), Ø3.175 flat (0.425 mm neck clearance) | Both lobes AND neck interior cleared to `-4.00 ± 0.02 mm` (0 uncut bridge in neck); `max_gouge <= 0.01 mm`; no straight plunge in aluminum |
| `b04_open_sided_pocket_entry_from_air` | 50×40×10 mm block with 20×24×4 mm shelf pocket open on +X stock boundary | `pocket` on open-sided step region, Ø3.175 flat | Entire shelf including +X stock edge cleared to `-4.00 ± 0.02 mm` (NO uncut thin wall left along open edge!); `max_gouge <= 0.01 mm` on closed walls |
| `b05_adaptive_pocket_constant_engagement` | 44×32×8 mm aluminum pocket, depth -6.0 mm | `adaptive` (`engagement = 0.95 mm`, `axial_depth = 6.0 mm`, `aluminum_6061`), Ø3.175 flat | `max_gouge <= 0.01 mm`; floor `-6.00 ± 0.02 mm`; helical/ramp entry (0 vertical plunges); non-entry peak radial engagement `<= 0.55 * D` |
| `b06_rest_machining_corner_cleanup` | 40×30×5 mm pocket with R1.0 mm corners | Rough `pocket` Ø6.0 flat + Rest `pocket` Ø2.0 flat on leftover corner regions | Final corners cleaned to `R1.0 ± 0.06 mm` (`remaining_stock <= 0.03 mm`); `max_gouge <= 0.01 mm`; rest pass feed length `< 50%` of full Ø2.0 pocket (does not recut cleared interior) |
| `b07_pocket_unreachable_sub_tool_slot` | 16×16 mm pocket with an attached 2.0×8.0 mm narrow slot branch, depth -4.0 mm | `pocket`, Ø3.175 flat | Main 16×16 chamber cleared cleanly (`<= 0.02 mm`); narrow 2.0 mm slot NOT gouged (`max_gouge <= 0.01 mm`) |

### Category C — 3D Relief / Surfacing (`cam-core/tests/suite/cat_c.rs`, 6 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `c01_rough3d_hemisphere_dome` | 40×40×12 mm stock, R14 mm spherical dome (crown -1.0, base -9.0) | `rough3d` (`stock_to_leave = 0.40`, `axial_depth = 2.0`), Ø3.175 flat | Zero violation of part + allowance (`z_sim >= z_part + 0.30 mm`, `max_gouge_into_part == 0.0`); >= 70% of roughable waste removed; 0 rapid crashes |
| `c02_waterline_steep_boss_ball_tool` | 40×40×10 mm stock, 75° truncated cone (base R14 at -8.0, top R8 at -1.0) | `finish::plan_waterline` (`stepdown = 0.40`), Ø3.175 ball | `max_gouge <= 0.025 mm`; steep flank remaining stock `<= 0.08 mm` (95th percentile); climb cutting; 0 rapid crashes |
| `c03_parallel_shallow_wave_ball_tool` | 36×36×8 mm stock, smooth 2D cosine wave (`max slope < 25°`, Z in `[-4.5, -1.0]`) | `finish::plan_parallel` (`stepover = 0.30`, `angle = 0°`), Ø3.175 ball | `max_gouge <= 0.025 mm`; remaining stock across interior `<= 0.06 mm`; surface linking ratio `links > retracts` |
| `c04_steep_vs_shallow_combined_finish` | 40×40×10 mm fairing: shallow 15° dome crown transitioning into 75° vertical-ish skirt | `rough3d` (Ø3.175 flat, 0.30 stock) + `waterline` (Ø3.175 ball) + `parallel` (Ø3.175 ball) | Combined finish: `max_gouge <= 0.025 mm`; BOTH shallow crown AND steep skirt within `0.10 mm` residual stock (95th percentile) |
| `c05_bull_nose_3d_surfacing` | 36×36×8 mm concave spherical dish (R20 dish floor at -5.0, rim at -1.0) | `finish::plan_parallel` (`stepover = 0.40`), Ø4.0 bull (`corner_radius = 1.0`) | `max_gouge <= 0.025 mm` (proves torus profile compensation); interior residual stock `<= 0.08 mm` |
| `c06_pencil_finish_internal_fillet` | 36×36×8 mm step with R1.6 mm concave floor-to-wall fillet after Ø6.0 ball rough finish | `finish::plan_pencil` (`pencil_min_mm = Some(0.03)`), Ø3.175 ball (`R = 1.5875`) | Pencil emits passes along the concave fillet; reduces corner residual stock by `>= 40%`; `max_gouge <= 0.025 mm` |

### Category D — Chamfers & Countersinks (`cam-core/tests/suite/cat_d.rs`, 5 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `d01_chamfer_90deg_cone_outer_perimeter` | 36×26×8 mm boss with 0.50×45° top edge bevel | `contour` (create boss) + chamfer/deburr pass (`width = 1.0` / 0.50 leg), Ø6.0 90° cone (`tip_dia = 0.20`) | Simulated bevel top leg `0.50 ± 0.06 mm`, wall leg `0.50 ± 0.06 mm`, `max_gouge <= 0.015 mm` below bevel line |
| `d02_countersink_spot_plunge_90deg` | 4× Ø3.2 mm through-holes with Ø6.4 mm 90° countersinks | `drill` (Ø3.2) + `orbit`/`drill` spot countersink with Ø8.0 90° cone (`tip_dia = 0.0`) | Mouth diameter at `Z = 0`: `6.40 ± 0.08 mm`; wall slope `45° ± 2°`; concentricity `<= 0.02 mm`; 0 gouge into bore |
| `d03_countersink_orbit_narrow_cone` | Ø8.0 mm 90° countersink over Ø4.0 mm bore | `bore` (Ø4.0) + `orbit::plan` with Ø4.0 90° cone (`tip_dia = 0.20`, `stepover = 0.40`) | Full Ø8.00 ± 0.08 mm mouth opened; continuous 45° cone to Ø4.0 neck; laps ordered outer-to-inner; `max_gouge <= 0.015 mm` |
| `d04_chamfer_60deg_cone_geometry` | 30×30×6 mm pocket rim chamfered with 60° cone (`tip_dia = 0.10`) | `pocket` + `deburr` (`width = 0.80`), Ø6.0 60° cone | Wall leg / top leg ratio matches `1 / tan(30°) = 1.732 ± 0.15`; real bevel produced without gouging wall |
| `d05_chamfer_refuses_flat_tool` | Any rim or countersink mouth | `deburr::plan` and `orbit::plan` with `ToolType::Flat` | Both MUST return `Err` naming tool shape incompatibility |

### Category E — Engraving & V-Carve (`cam-core/tests/suite/cat_e.rs`, 5 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `e01_engrave_text_strokes_width_driven` | Three text-like closed glyphs ("H", "A", "O") in 40×20×5 mm plate | `engrave::plan` (`width = Some(0.60)`), Ø3.175 60° V-bit (`tip_dia = 0.10`) | Surface groove width `0.60 ± 0.06 mm`; groove depth `0.433 ± 0.02 mm`; all 3 glyphs cut; 0 rapid drags between letters |
| `e02_vcarve_variable_width_wedge` | Tapered wedge (width 4.0 mm -> 0.4 mm over 25 mm length) | `vcarve::plan`, Ø6.0 90° V-bit (`tip_dia = 0.10`) | Depth tracks local half-width `z(x) = -(R(x) - 0.05) ± 0.06 mm`; outside bleed `<= 0.04 mm`; 0 gouge outside wedge |
| `e03_vcarve_sharp_corners_letter_m` | Block "M" with acute 35° interior vertices (24×20 mm) | `vcarve::plan`, Ø6.0 60° V-bit (`tip_dia = 0.0`) | Acute corners climb cleanly to vertex; outside bleed `<= 0.04 mm`; interior medial ridge cut cleanly |
| `e04_vcarve_flat_depth_cap` | Wide 8.0×20 mm channel | `vcarve::plan` (`flat_depth = Some(1.5)`), Ø6.0 90° V-bit | `min_z >= -1.505 mm`; flat floor at `-1.50 ± 0.02 mm`; 45° walls meet boundary; `report.findings` notes flat-depth cap |
| `e05_vcarve_narrower_than_tip_refusal` | 0.30×15 mm narrow hairline stroke | `vcarve::plan`, blunt 90° V-bit (`tip_dia = 0.50`) | MUST return `Err` (tip flat wider than region) |

### Category F — Thread Milling (`cam-core/tests/suite/cat_f.rs`, 4 tests — UNSUPPORTED)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `f01_internal_right_hand_thread_m10x1_5` | Ø8.376 mm pre-bored hole, internal M10×1.5 RH thread 10 mm deep | Thread mill (Ø6.0, 60° form), helical interpolation `pitch = 1.5 mm`, climb bottom-up | **UNSUPPORTED** today; when implemented: exact helical `dz/dθ = 1.5/(2π)`, tangential arc entry/exit, root/crest dia within `±0.02 mm`, 0 gouge |
| `f02_external_right_hand_thread_boss` | Ø24.0 mm boss, external M24×1.5 RH thread 10 mm long | Thread mill, top-down climb external helix `pitch = 1.5 mm` | **UNSUPPORTED** today; when implemented: external helix pitch exact, arc lead-in from air, pitch dia within `±0.02 mm` |
| `f03_left_hand_thread_handedness` | Internal M12×1.75 LH thread 10 mm deep | Thread mill, opposite helix hand (`G2` vs `G3` + climb direction flip) | **UNSUPPORTED** today; when implemented: left-hand helix sense verified, climb cut preserved |
| `f04_multi_pass_radial_thread_infeed` | Internal M16×2.0 RH deep-pitch thread | Thread mill, 3 radial spring/step-in passes (65% / 25% / 10%) | **UNSUPPORTED** today; when implemented: monotonically increasing radial depth, tangential arc lead-in/out every pass, 0 plunges into wall |

### Category G — Drilling, Peck, Bore, Helical Bore, Orbit (`cam-core/tests/suite/cat_g.rs`, 6 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `g01_drill_full_retract_peck_pattern` | 8-hole plate (including 1 duplicate coordinate), 10 mm thick | `drill` (`depth = -10.5`, `peck = 2.5`, `FullRetract`), Ø3.175 drill | Duplicate deduped (8 holes, not 9); every hole reaches `-10.5 mm`; full retract to `safe_z` each peck; 0 lateral motion below Z=0; NN order |
| `g02_drill_chip_break_peck` | 3× blind holes 12 mm deep in 15 mm block | `drill` (`depth = -12.0`, `peck = 2.0`, `ChipBreak`), Ø3.175 drill | Partial retracts between pecks (strictly shorter Z travel than `FullRetract`); 0 rapid inside hole; exact depth `-12.0 mm` |
| `g03_helical_bore_aluminum_with_finish` | 4× Ø8.0 mm holes, 6 mm deep in `aluminum_6061` | `bore` (`radial_stock = 0.15`, `finish = true`, `EntryMode::Auto`), Ø3.175 flat | Helical entry (0 vertical plunges in aluminum); final diameter `8.00 ± 0.03 mm`; circularity `<= 0.02 mm`; `max_gouge <= 0.01 mm`; climb cut |
| `g04_bore_just_above_tool_diameter` | Ø3.6 mm hole in `aluminum_6061` | `bore` (`EntryMode::Auto`), Ø3.175 flat (`clearance = 0.2125 mm`) | Must either helical/ramp safely without vertical plunge in aluminum OR refuse cleanly; if planned: `max_gouge <= 0.01 mm`, dia `3.60 ± 0.03 mm` |
| `g05_bore_refuses_hole_smaller_than_tool` | Ø3.0 mm hole | `bore`, Ø3.175 flat | MUST return `Err` |
| `g06_orbit_countersink_array_nearest_neighbour` | 6× Ø6.6 mm 90° countersinks on 60×40 mm bolt grid | `orbit::plan`, Ø3.175 90° cone (`tip_dia = 0.20`) | All 6 mouths Ø6.60 ± 0.08 mm; NN travel order; outer-to-inner laps; 0 rapid crashes |

### Category H — Deburr / Edge-Break Passes (`cam-core/tests/suite/cat_h.rs` + `crates/engine/tests/cam_suite_engine.rs`, 7 tests)

Directly encodes Austin's four board-bracket deburr findings (`austin-session-deburr-notes.txt`):

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `h01_deburr_flank_engagement_real_depth_and_tip_offset` *(Finding c)* | 40×30×6 mm plate profiled outside (Ø3.175 flat), then deburred for a 0.25 mm chamfer leg | `contour` + `deburr` (`width = 0.25` or 0.50), T6 Ø6.0 90° cone (`tip_dia = 0.20`) | Path MUST offset radially into air side (`tip_offset >= 0.15 mm`) and plunge flank (`min_z <= -0.35 mm`, NOT `-0.025/-0.050 mm`); simulated bevel at 0.025 mm cell measures `wall_leg >= 0.20 mm` and `top_leg >= 0.20 mm`; `max_gouge <= 0.02 mm` |
| `h02_deburr_follows_smooth_exact_rim` *(Finding a, cam-core)* | Ø20 mm bored hole rim deburred with T6 | `bore` + `deburr`, T6 Ø6.0 90° cone | Zero staircase zig-zags (no adjacent segment direction reversals `> 30°`); path length within `1.0%` of `2πR`; radial deviation from true rim `<= 0.02 mm` |
| `h03_deburr_follows_concave_cut_wall_not_sharp_cad` *(Finding b)* | Bracket contour with 4 sharp concave inside corners cut by Ø3.175 (`R1.5875`) flat mill | `contour` (Ø3.175) + `deburr` (T6 90° cone) on as-cut stock | Deburr MUST follow T1's `R1.5875 mm` actual cut wall at concave corners, NOT drive into the sharp CAD corner fillet; gouge/groove into uncut corner fillet `<= 0.02 mm` |
| `h04_deburr_small_bore_clamps_tip_offset` *(Finding c, small bore)* | Ø1.6 mm center bore (Austin's bracket center bore) deburred with T6 (`Ø6.0, 90°, tip 0.20`) | `drill`/`bore` Ø1.6 + `deburr` (T6) | Tip offset auto-clamps inside Ø1.6 bore (never crosses bore center to gouge opposite wall: `max_gouge <= 0.015 mm`), yet still produces a real bevel (`wall_leg >= 0.12 mm`) |
| `h05_deburr_single_lap_no_double_walk` | 40×25 mm rectangular rim, `EntryMode::Ramp` in aluminum | `deburr`, T6 90° cone | Total cutting length `<= 1.25 × perimeter` (verifies ramp + rest + ramp overlap only, never walking perimeter twice) |
| `h06_engine_deburr_edges_smooth_not_jagged_grid` *(Finding a, engine)* | Solid cylinder/boss in SolidCraft engine, cut pocket/contour, query `cam.edges` | `cam.job.create` + `cam.toolpath.add` + `cam.edges` | Extracted rim on circular bore/boss has zero staircase steps (`90°` alternating grid turns == 0), length within `1.5%` of exact circumference, `exact == true` |
| `h07_engine_deburr_ordered_after_contour_same_setup` *(Finding d, engine)* | Plate with T6 wing countersinks, T1 outer contour (release cut), and T6 outer deburr; run `cam.order` + `cam.verify` | `cam.order` (`apply: true`) + `cam.verify` | `cam.order` MUST NOT move outer deburr (T6) ahead of outer contour (T1); placing deburr before contour triggers `deburr_no_edge` failure in `cam.verify` |

### Category I — Rocket-Component-Style Parts (`cam-core/tests/suite/cat_i.rs`, 5 multi-op parts)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `i01_rocket_nose_cone_3d_revolve` | Tangent-ogive half-nose-cone plug (70 mm long, R16 base, Z in `[-16, 0]`) | `rough3d` (Ø3.175 flat, 0.35 stock) + `waterline` (Ø3.175 ball) + `parallel` (Ø3.175 ball) | `max_gouge <= 0.03 mm`; 95th-pct remaining stock `<= 0.12 mm`; 0 rapid crashes; 0 shank/holder collisions; cycle time reported |
| `i02_rocket_swept_fin_thin_beveled` | Swept trapezoidal fin (root 55, tip 25, span 36, thickness 3.0 mm) with beveled LE/TE and 3 root/edge tabs | 3D `parallel` bevels (Ø3.175 ball) + outside `contour` with 3 tabs (Ø3.175 flat) | Fin body preserved (`max_gouge <= 0.02 mm`); bevels cut within `0.08 mm`; all 3 tabs intact (`>= 0.90 mm` tall); cycle time reported |
| `i03_rocket_avbay_bulkhead` | Ø54×6 mm bulkhead: 2 weight-relief pockets (3.0 mm ribs), Ø10 center bore, 6× Ø3.2 bolt circle (BCD 42), 2× Ø6.0 countersinks, OD contour + 4 tabs | `drill` + `bore` + 2× `pocket` + `orbit` + `contour` (tabs) | `max_gouge <= 0.015 mm`; 3.0 mm web ribs `>= 2.95 mm`; center bore Ø10.00 ± 0.03 mm; all 6 bolt holes & 2 countersinks on location `± 0.02 mm`; tabs intact; cycle time reported |
| `i04_rocket_motor_mount_centering_ring` | Annular centering ring (OD 54, ID 29, thick 6 mm) with 3× 3.2 mm fin-tab notches + ID/OD deburr | `bore` (Ø29) + `contour` (OD + notches + 3 tabs) + `deburr` (ID & OD rims) | ID/OD concentricity `<= 0.02 mm`; ID Ø29.00 ± 0.03; OD Ø54.00 ± 0.03; notches uncut-wall gouge `<= 0.01 mm`; deburr produces real `>= 0.20 mm` bevel; cycle time reported |
| `i05_rocket_motor_retainer_thread_and_oring` | 38 mm motor retainer (OD 46, ID 38) with internal M40×1.5 thread + internal radial O-ring groove | `bore` + internal thread mill (Cat F) + internal slotting cutter (Cat M) | **UNSUPPORTED** today (fails explicitly naming missing thread milling & radial O-ring groove ops) |

### Category J — 4th-Axis Rotary & A-Axis Isolation (`post/tests/cam_suite_post.rs`, 5 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `j01_rotary_4_index_bar_safe_park_order` | 4-sided indexed bar (`A0, A90, A180, A270`) | 4× pocket ops in rotary `Toolpath` posted via `CarveraPost` | Every index turn has exact sequence: work retract -> `G53 G0 Z-3.000` -> `G53 G0 Y-100.000` (separate lines, never diagonal!) -> `G0 A<deg>`; header lists all 4 indices |
| `j02_rotary_header_omits_xy_anchor_offsets` | Rotary job carrying anchor data | `CarveraPost::render` | Header does NOT emit 3-axis `X Offset / Y Offset` anchor lines (rotary uses chuck centerline datum) |
| `j03_non_rotary_zero_a_or_b_tokens` | Multi-op 3-axis job (face + pocket + drill + bore + contour + deburr) posted in Chord AND G2G3 modes | `CarveraPost::new()` & `CarveraPost::new().with_arcs()` | Zero non-comment tokens starting with `A` or `B` (case-sensitive, excluding `M118` payload) anywhere in output |
| `j04_non_rotary_in_file_probe_a_b_guard` | 3-axis job with `ProbeStyle::InFile` | `CarveraPost::with_probe(InFile)` | Must NOT silently emit `A`/`B` axis words in a 3-axis Carvera `.nc` file (prevents Carvera Controller 4-AXIS misclassification per `carvera-dialect.md` §9.2) |
| `j05_rotary_continuous_simultaneous_4axis` | Helical wrapped slot around Ø25 mm bar (simultaneous X+A moves) | Continuous 4-axis wrap | **UNSUPPORTED** today (fails explicitly: only indexed 3+1 positioning exists) |

### Category K — Thin Walls & Tiny Features vs Tool Size (`cam-core/tests/suite/cat_k.rs`, 5 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `k01_thin_wall_0_8mm_between_two_pockets` | Two 20×16×5 mm pockets separated by a 0.80 mm thin rib | 2× `pocket`, Ø3.175 flat | Rib thickness after both cuts `>= 0.78 mm` along entire length; `max_gouge <= 0.01 mm` |
| `k02_thin_box_wall_0_5mm_with_allowance` | 12×12×4 mm thin-walled square cup (0.50 mm wall, 11×11 inside pocket) | Inside `pocket` + outside `contour` (`radial_stock` 0.15 -> 0.0), Ø3.175 flat | Final wall thickness `0.50 ± 0.025 mm` on all 4 sides; `max_gouge <= 0.01 mm` |
| `k03_tiny_pocket_narrower_than_tool_refuses` | 2.5×12 mm slot pocket | `pocket`, Ø3.175 flat | MUST return `Err` (never gouges walls or returns empty silent `Ok`) |
| `k04_tiny_island_preserved_in_pocket` | 30×30×4 mm pocket containing a 1.5×1.5 mm standing pin | `pocket`, Ø3.175 flat | Pin stands at `1.50 ± 0.03 mm` × `1.50 ± 0.03 mm` at full Z=0 height; `max_gouge <= 0.01 mm` |
| `k05_shank_and_holder_clearance_deep_cut` | 22 mm deep narrow slot (clearance 0.0) vs wide cavity (clearance 8.0) with 12 mm flute cutter | `pocket` / `bore` with `Reach` | Narrow slot (`clearance < 0.5 mm`, `cut > flute_length`) MUST return `Err`; wide cavity passes with `shank_collisions == 0`, `holder_collisions == 0` |

### Category L — Multi-Op / Multi-Tool Sequencing & Flip Setups (`cam-core/tests/suite/cat_l.rs` + `crates/engine/tests/cam_suite_engine.rs`, 6 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `l01_engine_multi_tool_grouping_saves_changes` | Plate with 4 interleaved ops across T1 (flat) and T2 (drill) | `cam.order` (`apply: true`) | Tool changes strictly reduced (`changes_after < changes_before`); `moved == true`; `cam.verify` `OK` |
| `l02_engine_order_refuses_unsafe_opener_swap` | Stepped pocket: T3 opens upper -3 mm pocket, T1 cuts lower -6 mm sub-pocket, plus earlier T1 hole | `cam.order` | Refuses to group lower T1 sub-pocket ahead of T3 opener (`refused != null` or order preserves T3 before lower T1) |
| `l03_engine_parting_contour_stays_last` | Plate with T1 pocket, T1 parting contour (tabs), T2 drill | `cam.order` (`apply: true`) | Parting contour stays strictly AFTER T2 drill (last in setup) |
| `l04_engine_two_sided_flip_frame_consistency` | 50×40×8 mm part with top pocket (Side A) + bottom pocket/bore (Side B), `cam.flip.plan` | Setup 0 + Setup 1 (`cam.flip.plan`, `cam.verify` on both) | Flip transform maps features within `<= 0.02 mm`; both Setup 0 and Setup 1 verify with 0 gouges and 0 frame-consistency errors |
| `l05_multi_op_stock_carryover_5_ops` | 60×44×10 mm manifold: face (-0.5) -> rough pocket (-5.0, 0.25 stock) -> finish pocket wall -> drill 4 floor holes (-5.0 to -10.5 via `Reach`) -> outside contour | 5 ops across 2 tools (`cam-core`) | Full 5-op simulated stock: `max_gouge <= 0.015 mm`, floor holes start cleanly at `-5.0`, 0 rapid crashes, 0 shank collisions, `tool_changes == 2` |
| `l06_engine_pinned_order_respected` | Multi-op job with operator `cam.toolpath.move` pin | `cam.order` (`apply: true`, `force: false`) | Pinned order left untouched (`moved == false`, `pinned == true`) |

### Category M — Undercut & Side-Cutting Tools (`cam-core/tests/suite/cat_m.rs`, 8 tests — UNSUPPORTED)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `m01_external_radial_oring_groove_harvey_970393` | HH-HTS lid-style Ø50 mm cylindrical boss with external square O-ring groove (radial depth 1.40 mm, axial width 2.20 mm at Z=-5.0) | Harvey 970393 1/4" (Ø6.35) 4-flute slotting cutter (`cut_thickness = 1.19`, `neck_dia = 3.175`, `reach = 12.7`) | **UNSUPPORTED** today; when implemented: radial entry from outside air (0 plunges), multi-Z passes for 2.20 mm width, helical/circular interpolation, exact groove depth/width `± 0.02 mm`, neck clearance `>= 0.5 mm` |
| `m02_internal_radial_oring_groove_bore` | Internal O-ring groove in Ø30 mm bore (groove OD 33.0, width 2.0, Z=-6.0) | Ø6.35 slotting cutter (`neck_dia = 3.175`) | **UNSUPPORTED** today; when implemented: vertical drop in open bore center, radial feed into wall, full 360° circular cut, radial retract to center BEFORE Z lift, neck clearance verified |
| `m03_face_oring_groove_dovetail_retention` | AS568 dovetail face O-ring groove (mean Ø40, top width 1.9, depth 1.6, 66° undercut walls) | Flat roughing slot + 66° dovetail cutter | **UNSUPPORTED** today; when implemented: roughing slot clears center, dovetail forms symmetric 66° retention walls with zero overhang lip gouge |
| `m04_dovetail_slide_groove_undercut` | Linear 60° dovetail slide (mouth 10, depth 6, open ends) | Flat roughing slot + 60° dovetail cutter (`neck_dia = 5.0`) | **UNSUPPORTED** today; when implemented: enters axially from open end (never plunges), exact 60° walls, neck clears overhang lip |
| `m05_lollipop_undercut_back_chamfer` | Back-side chamfer / undercut concave fillet beneath a 4 mm overhanging lip | Ø6.0 lollipop cutter (`neck_dia = 3.0`, `reach = 15.0`) | **UNSUPPORTED** today; when implemented: ball flank machines underside cleanly, neck clearance `>= 0.3 mm` against upper lip everywhere |
| `m06_slitting_saw_cutoff_and_side_slot` | Split clamp collar requiring 4.0 mm deep × 1.0 mm wide horizontal side slit | Ø25 mm slitting saw (`kerf = 1.0`, `arbor_dia = 10.0`) | **UNSUPPORTED** today; when implemented: radial approach from open air (0 plunges), arbor clearance verified (`depth <= (25-10)/2 - 0.5`), exact slit geometry |
| `m07_tslot_and_keyseat_cutter` | M5 T-slot (neck 6×4, head 10×4 mm, open end) | Flat mill neck slot + Ø10×4 mm T-slot cutter (`neck_dia = 5.0`) | **UNSUPPORTED** today; when implemented: open-end axial entry, neck clearance against 6 mm slot walls, exact T-slot cross-section |
| `m08_side_cutter_refuses_plunge_and_neck_crash` | Blind pocket without entry clearance OR groove deeper than `(D - neck_D)/2` | Slotting / T-slot / slitting saw | **UNSUPPORTED** today; when implemented: planner MUST refuse vertical plunge and refuse neck/arbor reach violation |

### Category N — Motion Efficiency / Speed (`cam-core/tests/suite/cat_n.rs`, 6 tests)

| ID | Design | Ops & Tools | Objective Pass Criteria |
|---|---|---|---|
| `n01_no_origin_detour_between_ops` | Pocket centered at `(22, 16)` + Bore at `(28, 18)` (both far from `(0, 0)`) | `pocket` + `bore` | `origin_detour_count == 0` (zero rapids visiting `(0, 0)`); first rapid of each op goes directly to target XY |
| `n02_direct_low_retract_links_between_nearby_features` | 6-hole array spaced 8 mm apart (`safe_z = 2.0`, `retract_z = 10.0`) | `drill` and `bore` | Inter-hole hops stay at `safe_z` (`2.0 mm`), NEVER retracting to `retract_z` (`10.0 mm`) between holes; total inter-hole Z travel `<= 1.25 × minimum` |
| `n03_pocket_concentric_rings_stay_down_no_lifts` | 40×30×4 mm pocket with 12×8 mm central island (annular moat, 2 Z-levels) | `pocket`, Ø3.175 flat | Concentric rings step across at depth without retracting per ring: `retract_count <= 4` (2 per Z-level max) |
| `n04_minimal_air_travel_ratio` | 40×30×4 mm pocket + 50×40×6 mm contour | `pocket` + `contour` | Air-cut ratio `cut_air_mm / (cut_engaged_mm + cut_air_mm) <= 0.15`; rapid travel `<= 0.50 × cut_length` |
| `n05_finishing_cuts_wall_once_no_repeated_air_laps` | 40×30 mm outside contour finish (`overlap = 0.5`, ramp entry) + deburr ramp | `contour` + `deburr` | Contour cutting length `<= 1.15 × perimeter + overlap + ramp_len`; deburr cutting length `<= 1.20 × perimeter` (zero repeated air laps) |
| `n06_baseline_cycle_time_report` | 6 representative suite parts (plate, pocket+island, adaptive, 3D dome, rocket bulkhead, rocket nose cone) | `estimate::estimate` (Carvera C1 limits) | Every part produces finite, positive `total_seconds`, `cut_seconds`, `corner_seconds`; logs `CYCLE_TIME_BASELINE:` table for regression tracking |

### Category O — Carvera Output Rules (Austin's) (`post/tests/cam_suite_post.rs`, `cam-core/tests/suite/cat_o.rs`, `crates/engine/tests/cam_suite_engine.rs`, 11 tests)

| ID | Design / Harness | Scope | Objective Pass Criteria |
|---|---|---|---|
| `o01_header_in_order_operation_summary` | Multi-op job (face, drill, pocket, contour, deburr) | `post` | Header comments contain an in-order list of every operation ID & kind matching the exact execution order of `( resume ... )` lines in the program |
| `o02_no_m0_m1_pause_only_m112_guards` | Multi-op job including hostile op `before`/`after` attempting `M0`/`M1`/`PAUSE` | `post` | Posted Carvera `.nc` MUST contain ZERO `M0`, `M00`, `M1`, `M01`, `M25`, `PAUSE` operator-stop commands outside comments (refuse or reject them; only automatic `M112` guards allowed) |
| `o03_no_sentinel_or_air_check_probing_unless_asked` | Standard 3-axis job posted with default `CarveraPost::new()` | `post` | Zero `G38.*`, `M495`, `M493.2`, or sentinel/air-check probe moves unless explicitly requested |
| `o04_wireless_probe_is_z_only` | `Zeroing` with wireless probe (`declare: "hand"` / `M493.2 T0`) for `face` (Z) vs `corner`/`bore`/`boss` (XY) | `post` | `face` (Z-only `G38.2 Z...`) succeeds; ANY XY probing (`corner`, `bore`, `boss`, `rotary`) with wireless probe MUST be refused (`Err`) — never emit `G38.2 X` or `G38.2 Y` with `M493.2 T0` |
| `o05_climb_milling_default_where_cheap` | Pocket, adaptive, bore, outside contour (default `M3` policy) | `cam-core` | Every op reports `conventional_mm == 0.0` (100% climb) AND geometric segment-winding check confirms climb sense against material |
| `o06_feed_set_per_pass_from_engagement_slotting_slower` | Same Ø3.175 cutter in `aluminum_6061`: full-width outside contour (`ae = 1.0 D`) vs 30%-engagement adaptive/pocket (`ae = 0.3 D`) | `cam-core` + `engine` (`o06a`, `o06b`) | Full-width slotting feed MUST be strictly slower than partial-width clearing feed (`feed_slot <= 0.75 * feed_partial`) computed from engagement / chip-thinning |
| `o07_engine_t1_long_single_flute_feeds_moderate_below_t4` | Aluminum 6061 plate planned with Carvera rack: T1 = long 1/8" 1-flute O-flute (`spiral-o-3-175-25mm`), T4 = stiffer 6 mm / multi-flute end mill | `engine` | T1 contour/ring feed lands in moderate safe band (`650..900 mm/min`, Austin's `~F750-850` rule), strictly below T4's feed (`feed_T1 < feed_T4`) |
| `o08_no_a_token_outside_comments_or_m118_on_3axis` | 3-axis job posted via `CarveraPost` (including `M118` message comment line) | `post` | Strict lexer (strips `(...)` comments, allows `A` only inside `M118` payload) asserts ZERO non-comment tokens starting with `A` anywhere in 3-axis file |
| `o09_nothing_outside_machine_stock_and_bolt_clamp_limits` | 80×60×10 mm stock with 2× real M5 clamp bolts (Ø9 mm head, height 10 mm above stock) on corners inside 360×240×135 Carvera envelope | `cam-core` (`o09a`) + `engine` (`o09b`) | Zero moves outside Carvera travel envelope; zero cutting or rapid collisions with real bolt/clamp keepout volumes; rapids over clamps clear `clamp_top_z + 2.0 mm` |

---

## 7. Spec & Harness Changelog

- **Phase 2 / Block 2 (`sim.rs` `is_non_entry` classification):** In Phase 1, `StockSim::run_op` passed `prev_was_cut` as `is_non_entry`, which misclassified the flat bottom floor-cleanup turn of a helical entry (`entry::helix`, emitted at `op.settings.plunge` feed rate) as a non-entry cutting pass. Updated `sim.rs` to treat horizontal moves emitted at `plunge` feed rate (when `plunge < feed`) as entry moves, while keeping the `<= 55%` non-entry radial engagement threshold completely unchanged for all cutting-feed passes.
- **Phase 2 / Block 3 (`deburr` air-side winding, `width = 2 * top_leg` consistency, and `h08`):**
  1. SolidCraft's `DeburrRequest::width` convention across `tool.rs`, `deburr.rs`, `plan.rs`, `checks.rs`, `d01`, and `d04` is the total break width across the corner (`top_leg = width / 2`). In Phase 1, `h01` and `h04` inconsistently passed `0.25` while asserting `0.25 mm` bevel legs (`top_leg >= 0.20`, `r_mouth <= 0.80 + 0.25 + 0.05`). Updated `h01` and `h04` to pass `width = 0.50` (`top_leg = 0.25 mm`) to match `d01` (`width = 1.0` -> `top_leg = 0.50 mm`), and additionally kept an explicit `width = 0.25` light-break depth assertion (`min_z <= -0.35 mm`) inside `h01`.
  2. Flank-offset chamfering offsets the cone centerline radially into the air side (`CCW` = outside perimeter / air outside; `CW` = hole or pocket / air inside, matching `Region` and `engine/plan.rs`). Updated hole/pocket test rims in `d04`, `h02`, `h04`, and `i04` ID to CW winding so the air side is unambiguously defined.
  3. Added regression test `h08_engine_two_sided_thin_skin_setup_b_deburr_after_contour` in `cam_suite_engine.rs` (total suite count now **94 tests**).
- **Phase 2 / Block 5 (`b04`, `b06`, `d03` harness updates):**
  1. `b04_open_sided_pocket_enters_from_open_side`: wired the new `PocketRequest::open_edges` API (`(25.0, -12.0) -> (25.0, 12.0)`) so the planner knows which boundary edge is open air and extends/enters from outside that edge instead of plunging inside the slot.
  2. `b06_rest_machining_corners_only`: corrected the corner-leftover expansion margin from `rest_tool.radius() + 0.3` (`1.3 mm`) to `rest_tool.diameter + 0.3` (`2.3 mm`). A Ø2.0 mm cutter physically cannot fit into a corner feather whose width tapers from `1.29 mm` down to `0 mm` unless the rest region overlaps the previously cleared pocket by at least the cutter's full diameter.
  3. `d03_countersink_flat_head_screw_m4`: clamped the analytical cone reference surface inside `r <= 4.05` from `-(4.0 - r)` to `-(4.0 - r).max(0.0)`. For `r in (4.00, 4.05]`, `-(4.0 - r)` evaluated to `+0.0496 mm` above the pristine stock top (`z = 0.0`), falsely flagging untouched stock outside the countersink mouth as a `0.0496 mm` gouge.
- **Phase 2 / Block 6 (`m01` Harvey 970393 neck diameter):** In Phase 1's table, `m01` listed both `neck_dia = 3.175` (which is the shank diameter, leaving only `(6.35 - 3.175)/2 - 1.40 = 0.1875 mm` radial clearance at `1.40 mm` groove depth) and `neck clearance >= 0.5 mm`. Updated `m01` to use Harvey 970393's actual reduced neck (`neck_dia = 2.41 mm` / 0.095 in on a `3.175 mm` shank -> `0.57 mm >= 0.50 mm` clearance), while keeping `m08` explicitly testing that a `neck_dia = 3.175 mm` cutter with excessive radial depth is refused by the planner.
- **Phase 3 / Block 7 (`n07` speed-lock regression test):** Added `n07_phase3_speed_optimizations_locked` in `cat_n.rs` locking in the Phase 3 cycle-time, rapid-travel, waterline direct Z-step, and arc-fitting gains (total suite count now **95 tests**).
- **Merge Integration (`h03`, `h09`, `cam_probe` T0 Z-only enforcement, and superseded engine unit tests):**
  1. **Concave-corner `prior_cutter_radius` end-to-end (`h03` strengthened + `h09` added):** Wired `DeburrRequest::prior_cutter_radius` through `solidcraft-engine` (`plan.rs`, `checks.rs`, `cam_edges.rs`) so deburr operations automatically infer the preceding lateral profiling/pocketing cutter's radius and follow the as-cut `R1.5875` concave fillet rim instead of grooving into the uncut inside corner. Strengthened `h03_deburr_follows_concave_cut_wall_not_sharp_cad` in `cam-core` to pass `prior_cutter_radius = Some(t1.radius())` and probe both the sharp CAD vertex, interior fillet points, and the real `R1.5875` fillet arc; added `h09_engine_deburr_follows_t1_concave_fillet_rim` in `cam_suite_engine.rs` (total suite count now **96 tests**).
  2. **Wireless probe T0 Z-only enforcement (`cam_probe` + `cam_probe_tests.rs`):** Moved Austin Rule O4 (wireless probe `slot == 0` refuses lateral X/Y probing — `corner`, `bore`, `boss`, `rotary` — and allows only `face` Z probing) into `post::Zeroing::check()` so `cam.probe` rejects invalid wireless lateral probing immediately before saving it on the job. Added optional `slot` parameter to `CamProbeParams` (default `0` wireless Z probe; `999990` wired 3D probe). Updated the 9 pre-existing lateral probing tests in `crates/engine/src/cmd/cam_probe_tests.rs` to specify `"slot": 999990` (wired 3D probe), kept all `face` Z-probing tests on `T0`, and added `wireless_probe_t0_refuses_lateral_probing_at_cam_probe_and_allows_face`.
  3. **Superseded engine unit tests (`cam_deburr_tests.rs`, `cam_tests.rs`):**
     - `cam_deburr_tests::a_break_narrower_than_the_points_flat_is_refused`: superseded by Phase 2 Block 3 flank-offset chamfering (`deburr::edge_break_geometry`, Austin dead-tip fix), which deliberately allows a flat-tipped chamfer mill (Ø1.0 mm tip flat) to cut a 0.5 mm break cleanly by offsetting laterally onto its angled flank. Updated to verify deep flank-engagement depth (`min_z <= -0.35 mm`) and that zero/non-positive widths remain refused.
     - `cam_tests::a_contour_under_one_flat_surface_still_plans_as_it_always_did`: updated pinned segment count (`54 -> 55`) and cutting distance (`3078.21 -> 3106.85 mm`) to reflect the deliberate Phase 2 Block 3 contour exit lead-out segment (removes dwell witness mark on wall exit).
     - `cam_tests::a_job_cuts_the_thermoplastic_preset_of_the_material_its_blank_is`: updated the unlabelled-blank fallback assertion (`"Hardwood" -> null` preset with geometry-derived aluminum `feed = 800.0 mm/min`) to reflect Phase 2 Block 4 (`o07` / Austin Rule O), where an unlabelled blank defaults to `aluminum_6061` and refuses to fall back to Hardwood presets when a tool has no Aluminum row, while adding an explicit `"Hardwood"` blank check proving Hardwood selection still works when requested.
  4. **Release suite runner (`tools/cam-suite/run.sh`):** Passed `--release` to `post` and `solidcraft-engine` test invocations in `tools/cam-suite/run.sh` so `mini.sh suite` consistently executes all three suite crates in release mode without triggering a separate debug build.
  5. **Holding-tab hopping for deep flank-offset deburr (`TabKeepout`):** On thin-stock tabbed parts (e.g., the 2 mm board bracket with 1.5 mm holding tabs at `top_z = -0.30 mm`), full flank-engagement deburr (`Z = -0.65 mm`) descends below the tab tops. Added `TabKeepout` in `cam-core/src/ops/deburr.rs` (covered by `deburr_hops_over_holding_tabs_instead_of_cutting_them`), wired prior contour tab bridges through `solidcraft-engine` (`plan.rs`, `cam_edges.rs`), and skipped tab-bridge spans in `checks.rs` (`edge_bevel` / `edge_uncut_length`) so deburr cleanly hops over holding tabs and verifies `OK` with zero tab collisions.
- **Round 2 Review Fixes (Agent B Findings 1–9):**
  1. **Hole/pocket deburr winding preservation & independent verifier (`Finding 1`, BLOCKER):** `deburr::filleted_rims_for` and `deburr::offset_rims_for` now take explicit `is_hole: bool` (never re-inferring hole vs. outer side after `Region::new`'s CCW normalisation), preserve **all** loops if erosion splits a narrow neck, and re-orient returned loops (`CW` for holes, `CCW` for outer perimeters). Added `DeburrRequest::rim_is_hole` wired from `Material::Outside` in `engine/plan.rs`. Added independent `cam_verify::Target::intend_bevel` (computed strictly from the CAD/as-cut rim, `material_inside`, `top_leg`, and `wall_leg` — never calling `offset_rim_for`) so an outward-offset bore deburr is immediately flagged as a `gouge`. Added `deburr::tests::{hole_deburr_with_prior_cutter_radius_offsets_inward_never_outward, dumbbell_hole_split_by_erosion_keeps_both_lobes}`, strengthened `h04` to test `prior_cutter_radius` with `r_deburr < r_bore - 0.1`, added `cam_deburr_tests::an_outward_hole_deburr_is_flagged_as_a_gouge_by_cam_verify`, and added `h10_engine_bore_deburr_posted_inside_bore_and_tabbed_rim_coverage`.
  2. **Physical climb vs. conventional milling (`Finding 2`, MAJOR):** Fixed `DirectionPolicy::material_side()` in `cam-core/src/direction.rs`: with an `M3` (CW from `+Z`) spindle, teeth sweep front -> right -> back, so **climb** milling keeps the workpiece on the **RIGHT** of travel (thick-to-thin chip; matches standard `G41 + M3 = climb`; outside bosses run **CW**, inside pockets/bores run **CCW**). Unified `thread_mill.rs` and `undercut.rs` (`plan_circular_undercut`, `plan_linear_dovetail`, `plan_lollipop_undercut`) onto `DirectionPolicy`. Replaced `o05_climb_milling_default_where_cheap` with an independent geometric signed-area winding check on emitted segments/arcs (plus Conventional & M4 flip checks). **Deliberately updated existing tests that encoded the old inverted sense:**
     - `cam-core/src/direction.rs`: `m3_climbing_a_part_keeps_its_material_on_the_right`, `m3_climbing_a_pocket_runs_counter_clockwise`, `m4_turns_both_of_them_round`, `asking_for_conventional_flips_the_same_rule`.
     - `crates/engine/src/cmd/cam_tests.rs`: `an_m3_job_...` (outside CW `< 0`, pocket CCW `> 0`), `an_m4_job_reverses_both_windings_and_still_calls_them_climb` (outside CCW `> 0`, pocket CW `< 0`), `asking_for_conventional_flips_the_same_passes_and_says_so` (outside CCW `> 0`, pocket CW `< 0`).
  3. **Exact contour tab bridges, rim coverage, and zero-air-lap open-arc deburr (`Findings 3, 6, 9.1`):** Replaced Z-level scanning in `prior_tab_keepouts` with exact geometric `contour::tab_keepouts_for` stored on `OpPlacement::tab_keepouts` (oriented `[c - W/2, c + W/2] × [0, kerf_width]` bridges; unaffected if an upper Z-level lands on `top_z`; tightened deburr margin to `0.15 mm` and verifier `edge_bevel` margin to `0.20 mm`). Replaced triple-walk open-arc ramped deburr in `deburr.rs` with single-pass reverse-ramp entry (`mid -> arc[0]` ramp, then `arc` once at depth -> zero air laps). Restricted `cam_verify::plant_tabs` to `OpMeta::tab_bridges` when present, eliminating Setup B's carried-stock concave-corner ramp false positives. Added `h05b_tabbed_deburr_preserves_rim_coverage_and_no_z_level_wipeout` (proving `>= 90%` non-tab rim coverage even when `stepdown` lands on `top_z`) and `h10`.
  4. **Per-pass engagement feed scaling & truthful `cam.job` view (`Findings 4, 8`):** Added optional `feed: Option<f64>` on `cam_core::model::Segment::Arc` and `PathBuilder::set_feed`. Extended engagement feed scaling to `trace` (`TraceSide::On` full-width slot derated), `pocket` (per-ring: inner opening / both-sides slotting ring slowed vs. outer stepover rings), `bore` (per-ring radial step + full-speed finish pass), and `contour` (`radial_engagement` keeps light finishing wall passes at 1.0× nominal feed instead of derating to 70%). Strengthened `o06a` accordingly. Added `CamOpView::effective_feed` alongside nominal `cut.feed` so `cam.job` truthfully reports the posted cutting feed without breaking `cut` round-trip.
  5. **Post-processor plunge & Carvera 3-axis validator (`Findings 5, 7`):** `post/src/program.rs` (and matching `crates/engine/src/cmd/cam_readback.rs::expected_rate`) now honours explicit per-segment `feed` on pure `-Z` air reentries (clamping to `plunge` only when `seg.feed.is_none()`), compares `frame.z(seg.to[2]) < cur[2]` in work coordinates inside `is_plunge`, matches exact `M118` / `M118 ` (not `M1180`), and rejects any `A`/`B` byte anywhere in non-comment 3-axis lines (including unspaced `G0A15`). Added `post/tests/gcode.rs::{explicit_air_reentry_feed_is_honoured_and_unfed_plunge_uses_work_z, carvera_validator_catches_unspaced_rotary_and_m1180}`. Re-pinned `cam_rotary_tests::the_four_index_program_is_pinned` (`29,857 -> 29,417` bytes, −440 bytes = −88 × 5 bytes of redundant modal ` F800` words eliminated after fast air reentries across 4 indexes × 22 reentries).
  6. **Order-move deburr replanning & bare `mini.sh suite` (`Findings 9.2, 9.3`):** `cam.toolpath.move` now automatically replans downstream `deburr` ops when a cutting op is moved ahead of a `deburr` (or a `deburr` moved later behind cutting ops), while keeping earlier `deburr` moves intact so `cam.verify` catches `deburr_no_edge` (covered by `cam_deburr_tests::moving_a_contour_ahead_of_deburr_replans_the_deburr_with_tab_keepouts`). Added `"" ) shift ;;` in `tools/cam-suite/run.sh` so bare `mini.sh suite` succeeds. Total suite count is now **98 tests** (`h05b` + `h10` added).
- **Round 3 Review Fixes (Agent B Round-2 Findings 1–5):**
  1. **Plunge-feed safety & explicit `air_reentry` flag (`Finding 1`, MAJOR):** Added explicit `air_reentry: bool` (`#[serde(default, skip_serializing_if = "is_false")]`) to `cam_core::model::Segment::Feed` and `post::model::Segment`, set ONLY by `PathBuilder::reenter` / `PathBuilder::air_reenter_to` when the planner has proven the vertical column is already cleared air. `post/src/program.rs` (and `crates/engine/src/cmd/cam_readback.rs::expected_rate`) now unconditionally clamps EVERY pure `-Z` descent with `!seg.air_reentry` to `settings.plunge.min(nominal)` even when `seg.feed` is populated. Fixed all three `cam-core` solid-plunge emitters: `engrave.rs` caps ramp length to each loop's own perimeter `this_len` (snapping ramp end to `to_z`) and starts with `plunge_to(from_z)`; `emit.rs::feed_polyline` uses `plunge_to(z)` on pure downward Z; `contour.rs` emits `b.plunge_to(*z)` for `EntryMode::Plunge` without leads; `face.rs` emits `b.reenter(pa, cut_to)?; b.plunge_to(*z)?;` across keepout gaps (`!link_cut`); `adaptive.rs` guards open-wavefront air drops with `step.cleared_prev.inflate(0.05).contains(start)`. Updated `post/tests/gcode.rs::explicit_air_reentry_feed_is_honoured_and_unfed_plunge_uses_work_z` and added `cam_suite_engine::o12_engine_plunge_feed_safety_and_pinned_feeds`.
  2. **Operator-pinned feed preservation (`Finding 2`, MAJOR):** Added `pin_feed: bool` (`#[serde(default, skip_serializing_if = "is_false")]`) to `cam_core::tool::Settings` and `cam_core::ops::engagement_feed_for`, set `pin_feed = true` in `crates/engine/src/cmd/cam/plan.rs::op_settings` whenever `spec.cut.feed.is_some()`, and wired all 5 engagement-scaling ops (`contour`, `pocket`, `bore`, `trace`, `adaptive`) through `engagement_feed_for` so operator-pinned feeds are never derated or boosted. Restores `cam_tests::an_operation_runs_at_its_own_numbers_in_its_own_order` (`PASS`, unchanged). Covered by `cam_core::ops::tests::pinned_feed_is_never_scaled_by_any_op`, `bore::tests::small_bore_does_not_boost_above_nominal_and_pinned_feed_is_exact`, and `cam_suite_engine::o12`.
  3. **Small-bore chip-thinning cap (`Finding 3`, MINOR):** `bore.rs` caps chip-thinning boost at `<= 1.0×` nominal feed when `r_orbit < tool_r` (preventing `+35%` peripheral over-speeding on tiny internal bores such as Ø2.20 with Ø2.00 mill).
  4. **Residual `undercut.rs` direction policy & `CutSense::Mixed` (`Finding 4`, MINOR):** Unified `plan_face_dovetail_groove`, `plan_slitting_saw`, and `plan_tslot` onto `req.policy.material_side()` (M3 climb = material on RIGHT) and reported `CutSense::Mixed` on full-width passes (`span <= 1e-4` radial slitting saw, `lat_off <= 1e-4` T-slot). Covered by `undercut::tests::face_dovetail_slitting_saw_and_tslot_honour_direction_policy_and_mixed_full_width`.
  5. **Helper edge-case polish (`Finding 5`, MINOR):** Added `place.depth >= floor - 0.05` in `plan.rs` finishing-contour detection (covered by `o12`); iterated all eroded loops from `filleted_rims_for` in `checks.rs::deburr_measured` (covered by `cam_deburr_tests::dumbbell_hole_deburr_measured_checks_all_eroded_lobes`); honored `Segment::Arc.feed` in `cam-core/tests/suite/sim.rs` (covered by `cat_o::o06a`). Total suite count is now **99 tests** (`o12` added).





