> **Fork & Attribution Notice:** This repository is a development fork cloned from [Tangency Labs' SolidCraft](https://github.com/tangency-labs/solidcraft) (`MIT OR Apache-2.0`) with integrated CAM software added by RotorSync (2.5D & 4th-axis indexed rotary toolpath planning, auto-deburring, stock simulation/verification, and G-code post-processing). We recognize and appreciate Tangency Labs and all upstream SolidCraft contributors whose work made this possible.
>
> This is **not** an official Tangency Labs release. All upstream copyright notices and licenses ([`LICENSE-MIT`](LICENSE-MIT), [`LICENSE-APACHE`](LICENSE-APACHE), and [`LICENSE-BRAND`](LICENSE-BRAND)) remain in effect; SolidCraft's name, logo, and icons remain subject to `LICENSE-BRAND` and are retained here solely for development, testing, and contributing back.

---

<p align="center">
  <img src="assets/icons/app/linux/exports/hicolor/256x256/apps/io.tangencylabs.solidcraft.png" width="96" height="96" alt="SolidCraft" />
</p>

<h1 align="center">SolidCraft</h1>

<p align="center">
  <strong>An open-source parametric 3D CAD application built in pure Rust.</strong><br />
  Sketch, constrain, and build solids with a parametric feature timeline. Change a dimension
  and watch your model rebuild. Run it on your desktop, in your browser, or let AI agents
  model through the built-in MCP server.
</p>

<div align="center">

[![Download for Windows][badge-windows]][windows-msi]
[![Download for macOS][badge-macos]][macos-dmg]
[![Download for Linux][badge-linux]][linux-appimage]
[![Download Snap package][badge-snap]][snap-install]
[![Try it in your browser][badge-web]][web-app]

</div>

<p align="center">
  <a href="https://solidcraft.io">Website</a> ·
  <a href="https://solidcraft.io/download">Download</a> ·
  <a href="https://solidcraft.io/app">Try it in the browser</a> ·
  <a href="https://docs.solidcraft.io/">Documentation</a> ·
  <a href="https://www.blacksmith.sh"><img src="https://img.shields.io/badge/CI-Blacksmith-000000?logo=githubactions&logoColor=white" alt="CI powered by Blacksmith" /></a>
  <a href="https://discord.gg/FtU4NQNVDH">Discord</a> ·
  <a href="https://github.com/tangency-labs/solidcore">SolidCore</a>
</p>

<p align="center">
  <a href="https://github.com/tangency-labs/solidcraft/actions/workflows/ci.yml?query=branch%3Amain"><img src="https://github.com/tangency-labs/solidcraft/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI" /></a>
  <a href="https://github.com/tangency-labs/solidcraft/releases/latest"><img src="https://img.shields.io/github/v/release/tangency-labs/solidcraft?label=release" alt="Latest release" /></a>
  <a href="https://github.com/tangency-labs/solidcraft/releases"><img src="https://img.shields.io/github/downloads/tangency-labs/solidcraft/total?label=downloads" alt="Downloads" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/tangency-labs/solidcraft" alt="Licence" /></a>
  <a href="https://discord.gg/FtU4NQNVDH"><img src="https://img.shields.io/badge/Discord-join-5865F2?logo=discord&logoColor=white" alt="Discord" /></a>
  <a href="https://remade.wiki/projects/solidcraft/"><img src="https://remade.wiki/badges/listed-on-remade-classic.svg" alt="Listed on Remade" /></a>
  <a href="https://github.com/tangency-labs/solidcraft/stargazers"><img src="https://img.shields.io/github/stars/tangency-labs/solidcraft?style=flat" alt="Stars" /></a>
</p>

<p align="center">
  <a href="https://trendshift.io/repositories/296178?utm_source=trendshift-badge&utm_medium=badge&utm_campaign=badge-trendshift-296178" target="_blank" rel="noopener noreferrer"><img src="https://trendshift.io/api/badge/trendshift/repositories/296178/daily" alt="tangency-labs%2Fsolidcraft | Trendshift" width="250" height="55"/></a>
  <a href="https://trendshift.io/repositories/296178?utm_source=trendshift-badge&utm_medium=badge&utm_campaign=badge-trendshift-296178" target="_blank" rel="noopener noreferrer"><img src="https://trendshift.io/api/badge/trendshift/repositories/296178/daily?language=Rust" alt="tangency-labs%2Fsolidcraft | Trendshift (Rust)" width="250" height="55"/></a>
</p>

![SolidCraft: model a Raspberry Pi 4 case from an empty design: a sketch dimensioned with parameters, extrude, fillets and shell, a rim rounded in one pick, standoffs patterned on the board's mounting holes, port cut-outs, vent slots, "Pi 4" engraved in a font, a PETG material with its mass in Properties, and a height change in Parameters](docs/screenshots/demo.gif)

*A Raspberry Pi 4 case from an empty design: a sketch dimensioned with the board's parameters, extrude, fillet, shell, the rim rounded in one pick, an M2.5 standoff patterned on the 58 × 49 mm hole rectangle, port cut-outs, vent slots, "Pi 4" engraved in DejaVu Sans Bold and a PETG material defined in the design, with its mass in Properties, then height 24 → 32 mm in Parameters and it all rebuilds. 6× playback with the idle pauses cut. [Full video](https://github.com/tangency-labs/solidcraft/raw/refs/heads/main/docs/screenshots/demo.mp4), recorded with the [demo script](examples/demo/record_ui.sh).*

## Download

- **Windows:** the [installer][windows-msi].
- **macOS:** the [disk image][macos-dmg] (Apple silicon and Intel).
- **Linux:** the [AppImage][linux-appimage], or a [Snap package][linux-snap]
  ([installation instructions][snap-install], including ARM64).
- **Web:** [try it in your browser][web-app], no install.

ARM64 and 32-bit builds, portable zip, .deb, .rpm, Flatpak and the other packages are on the
[downloads page](docs/downloads.md). The macOS app is signed with a Developer ID and notarized by
Apple. The Windows files are unsigned for now ([code signing and privacy](https://docs.solidcraft.io/code-signing-policy.html)),
so SmartScreen may warn: choose **More info**, then **Run anyway**. On SolidCraft 0.11 to 0.14, download once by hand; see
[updating](https://docs.solidcraft.io/guide/updates.html#updating-from-011-to-014).

## What works

Early but usable for simple parts: 75 of 76 public reference parts match their analytic or
FreeCAD-computed volume, area, centre of mass and bounding box ([oracle](docs/oracle.md)); the
other is a tracked bug.

- **Sketches and constraints:** lines, arcs, splines, text and more, solved by our own constraint solver, with parameter-driven dimensions.
- **Features:** extrude, revolve, sweep, loft, fillet, chamfer, shell, draft, holes, threads, patterns, mirror, split and combine on an editable parametric timeline.
- **Parameters and configurations** with unit-aware expressions.
- **Assemblies** with joints, motion studies, contact sets, interference and mass properties.
- **Sheet metal** with flanges, hems, fold/unfold and flat patterns. Choose how two edge flanges
  meet at a corner: **Butt**, **Partial overlap** or **Full overlap**.
- **Plastic enclosure features.**
- **Files:** STEP, IGES, 3MF, STL, OBJ and glTF in and out where supported, URDF export, `.sc` designs (`.solidcraft` files from earlier releases still open).
- **Desktop app, browser app, headless CLI and MCP server**, all running the same commands.

The full list is in [docs/capabilities.md](docs/capabilities.md) and [docs/features.md](docs/features.md);
status and plans are in [ROADMAP.md](ROADMAP.md). See also [what people built](docs/showcase.md),
[3D mouse support](docs/3d-mouse.md) and the [architecture](docs/architecture.md).

## Integrated CAM (RotorSync fork)

This fork adds an end-to-end 2.5D and 4th-axis indexed rotary CAM engine on top of SolidCraft's CAD kernel, targeting desktop CNC mills (first-class Makera Carvera C1 and GRBL profiles). All CAM changes are continuously verified against a 13-model real-world regression suite (`scripts/cam_real_model_regression.py` — 13/13 passing, 13/13 verifying `verdict: OK`, with 0 gouges, 0 fixture/clearance violations, and 0 obstacle collisions, including `facemill_dolfa_10`, `main-lid`, `cover-lid`, the 2-sided `HH-HTS-05` aluminum bracket, saved 5-index rotary `pw10-plug`, and fresh-STEP coordinated rotary `pw10-plug-fresh`).

### Added and verified

- **Automated 2.5D & 4th-axis indexed rotary planning:** multi-setup planning with automatic feature discovery, facing, pocketing, stepped-pocket unioning, contouring, drilling, boring, countersink orbits, rest roughing, and finish passes.
- **Multi-index rotary whole-part CAM, stiffness-first sequencing & live stock carry:** coordinated `cam.plan {"scope": "part"}` N-index rotary planning with carried stock, atomic acceptance, stale-proposal identity protection, CAD-projected final contours with chuck-side retaining tabs, 3-phase stiffness ordering (light features -> heavy roughing -> final neck/release cuts), conservative cross-index rotary stock projection, exact unquantized CAD residual detachment proofs (`Attached` / `Detached` / `Indeterminate`), rotary CAD feature ownership & `part_complete` reporting across all cardinal & configured orientations, `RotaryCutSet` whole-part executable-motion uncut verification with CAD-bounded chuck & physically certified 3D retaining-tab bridge exclusions, unresolved-coverage unforced export gating, and plan-time cantilever flex checks (verified end-to-end on both saved `pw10-plug` and fresh-STEP `pw10-plug-fresh`, 87/87 CAD faces, 0 missed cells, `verdict: OK`).
- **CAD-backed auto-deburring:** automatic top/side edge deburring with supported sub-span trimming, conservative air-side clearance, acute-cone flank reach, silhouette flank-gouge checks, and boss-chord gouge protection.
- **Safe SIMD stock simulation & verification:** `#![forbid(unsafe_code)]` vectorization via `fearless_simd` (ARM64 NEON `f64x2`, x86_64 AVX2 `f64x4`, scalar fallback) for stock sweeping (`Flat`, `Ball`, `Bull`, `Cone`), bitmap-gated non-disc intervals, pre-indexed assembly clearances, and fused uncut-material scans (up to 1.90× faster NEON depth sweeps, `-28.7%` verification time on `adapter-ring` with bit-identical report parity).
- **Planner & verification caching/speedups:** session-scoped exact `cam_access` geometry cache + batched `fire_rays` pre-filter, private settlement verification, canonical acceptance reuse of validated staged operations, exact early-stopping `Clipper2` pocket ring bisection & cutter-offset memoization, in-sweep deburr observation (eliminating duplicate stock replays), and shared auto-deburr rim contexts (`-21%` on `adapter-ring`, `-30%` on `facemill_dolfa_10`, `-28%` on `hh-hts-05` with exact report parity).
- **Adaptive engagement, thermal spindle/feed coordination & thermoplastic anti-melt chip evacuation:** shared thermoplastic material classification (CPVC, PVC, HDPE/LDPE/UHMWPE, Acrylic/PMMA, POM/Delrin, ABS/PC/Nylon/PTFE/PETG) with material-specific anti-melt chipload targets; operation-level proportional 500-RPM grid + feed-rate feasibility solver across pockets, adaptive ops, contours, rest, bores, finishes, and spring passes (preserving slow feeds while dropping RPM within machine `min_rpm`, tool max RPM, spindle power, max chipload, and operator pins, and allowing Wave 11 adaptive opening on `thermal_cut` ops); deliberate confined deep-slot chip-evacuation lifts above the cavity mouth at helix revolution, depth-band, and 4-second engaged-time boundaries (subdividing multi-slot linear strokes across open gaps, checked against overhead keep-outs, returning through proven clear columns); dialect-aware G-code spindle/dwell readback (`G4 S` seconds on Carvera, `G4 P` seconds on GRBL, `M6 T-1` in-file probe preamble), below-minimum RPM enforcement, and per-sample engaged `thermal_rubbing`, `chip_packing`, and `thermoplastic_melt_risk` advisories (including stepped `Trace` contours).
- **Contour & surface-quality guards:** concave-corner feed throttling (with oscillation damping), stock-aware **engagement-transition throttling** (`transition_feed`, split rotary stock & stepped-contour aware), tight concave **corner-relief peels** (stepdown-safe across ramped entries), smooth **tangent roll-around arcs** on sharp outside corners, automatic `0.15 mm` radial finish + tab-safe zero-offset **spring passes** on high-flex/cantilevered final outlines (attachment-certified & rubbing-floor clamped), **3D parallel finishing traversal modes** (`one_way_climb` with per-run slope climb direction & metal-safe 2° ramp returns, and `compensated_bidirectional` rubbing-floor-clamped conventional-row compensation), smart outer seam placement, per-level lead-out, arc-bulge fixture checks, ramped isolated pocket entries, and plastic-safe facing/roughing defaults.
- **Continuous dynamic & directional cantilever flex validation + persistent tool calibration:** move-by-move dynamic stepped tool deflection (`flute` + `shank`, persistent per-tool `stickout_mm`, `substrate`, `core_ratio`, and `holder_compliance_um_per_n` in `.sc` designs, setup sheets, MCP, and UI rack editor, plus measured collet placement in physical collision geometry and optional calibrated blocking via `flex_fail_um`) and live incremental 2D coupled rotary workpiece beam deflection (`C_yy, C_yz, C_zz` Fenwick prefix compliance over physical carried stock, split-band & uphill-cut aware) with scalar (`total_um`) and finished-wall directional (`radial_wall_error_um`, weak-axis orientation, principal stiffness ratio) telemetry and automatic planner finishing/spring mitigation.
- **Full 2.5D & stock-aware 3D adaptive clearing:** 2.5D adaptive clearing wired into automatic planning (`strategy: auto | adaptive | offset | raster`) and MCP (`cam_toolpath`), respecting inherited rack/job stepover & stepdown limits, recessed-surface Z scheduling, swept-stock engagement control, multi-island wavefronts, trochoidal narrow-channel clearing, metal ramp-angle protection, open-edge outside-in entry, disconnected-floor component decomposition & protected shelf-clipped pocketing (clearing `main-lid` to `verdict: OK`), localized curved-fillet ball finishing (clearing `cover-lid` to `verdict: OK`), and **automatic 3D roughing, step-up rest shelves & multi-mode finishing**: automatic bulk & rest `rough3d` with ascending `step_up_mm` shelves, steep `waterline` + local-cleared-height `parallel` finishing, roughing-gated auto-finishing & axial engagement caps, metal-safe descending link guards, cell-half-diagonal `WorkingStock::crest` clearance, memory-bounded coarsening exact ball-contact spatial indexing (including `one_way_climb`), conservative max-height live-stock resampling, exact sloping 3D ball-gouge & stepped-assembly/rectangular-boss/rapid collision sweeps (preserving level SIMD fast paths), and full two-sided wafer severity accounting before `limit` truncation (clearing `facemill_dolfa_10` to `verdict: OK` with `-90%` missed cells and `0` Z0 ramp legs — **12/12 real models `verdict: OK`**).
- **Carvera move-efficiency & air-cut elimination:** wall-only pocket finishing (tight `0.001 mm` floor clearance check eliminating interior air-cutting), authoritative carried rotary rest-stock reconstruction, chained rest-machining pencil strokes, nearest-neighbor region/hole ordering, faster cleared-column drill/bore re-approach, single-dwell direct-RPM tool-change startup (refusing unsafe probe-drop + hand-loaded first tool combinations), and verified reduced-clearance same-tool transitions (`-31%` full retracts and `112` fewer safe-Z lifts across 5 heavy production models).
- **Flip-aware 2-sided CAM & automatic setup discovery:** CAD-topology underside (`-Z`) feature detection (`flip_required`, `required_setups`, `unmachined_features`, `part_complete`) catching blind pockets, underside countersinks, shallow `0.10 mm` modelled lettering, and general-angle underside bevels without false triggers on flat single-sided plates; coordinated Side A + Side B planning (`scope: "part"`, `flip: { mode, axis }`) carrying actual staged Side A stock through 180° flips with mandatory pre-flip part retention, custom tab/skin workholding support, axis-consistent registration pins, nested countersink & modelled bevel recognition, standing-stock-aware engraving ramps, separate Side A / Side B G-code programs with explicit flip/zeroing headers, aligned resume line numbers, and carried-stock fine-cell Side B readback (verified end-to-end on `HH-HTS-05`: 7 Side A + 13 Side B ops, 9/9 underside lettering floors + `0` island, `0` missed material at `0.05 mm`).
- **3D touch-probe calibration suite & automated fixture/clamp/tab helpers:** Carvera Community 3D probe slot reservation (`T999990` / `9999`, `T-1` empty spindle, `T0` wireless Z-only), explicit `M5` + dwell spindle-off interlocks across `G38.2` / `M495` / expression lines, active-machine firmware gating, pure-math `cam.probe.solve` (flat corner/center/thickness, skew, bore/boss/pin 4-point, and `A0/A180/A90/A270` rotary centerline `(dY, dZ)` & residuals separated from `CamRotary` blank eccentricity), guarded `cam.probe.plan` (`preview` / `dry_run` / `program`) + independent strict `validate_calibration` readback (exact integer dwell, park Z+Y order, cutter reload, zero spindle-on words), non-mutating `cam.fixture.suggest` (stock-aware clamp ranking with continuous assembly & probe-approach clearance, depth-aware CAD-to-clamp connectivity rejecting separated scrap, and exact phase-space retaining-tab optimization), and MCP tools (`cam_probe_plan`, `cam_probe_solve`, `cam_fixture_suggest`).
- **Post-processing & readback verification:** Makera Carvera C1 (chords) & GRBL (native IJ arcs with full-circle/whole-turn-helix endpoint subdivision & plunge-feed-clamped collapsed-arc fallback) G-code post-processors with end-of-job part presentation, independent G-code motion/spindle/dwell/rounded-arc readback verification (monotonic `0.0032 mm` Z tolerance + Side B carried-stock readback), and unforced export gating.

### Still needs work / known limitations

- **Calibrated machine cutting-force & low-RPM torque curves:** cutting-force constants (`K_c`) and spindle power ceilings (`160 W` cutting / `128 W` warn on Carvera C1) are conservative screening estimates rather than dynamometer-calibrated curves.
- **Indexed 4th-axis only:** continuous simultaneous 4-axis milling is not yet supported (`post` explicitly rejects simultaneous rotary moves).
- **Planner wall time on dense multi-part nests:** `Clipper2` inflation and `zopfli` archive compression remain the dominant cost on very dense multi-part jobs like `adapter-ring` and `strip-nest`.
- **Desktop CAM UI polish:** core CAM planning, verification, and posting run through CLI, MCP, and engine commands; interactive desktop CAM tooling/visualization is still maturing.

### Planned

- **Additional machine & controller profiles:** expanded post-processor profiles, calibrated ATC/rapid cost models, and native certified IJ arc output where controllers handle it cleanly.

## Build from source

```sh
cargo run --release -p solidcraft -- --sample      # desktop app with a sample part
cargo run --release -p solidcraft-cli -- commands  # the command registry
cargo run --release -p solidcraft-cli -- run examples/bracket.json --out bracket.step
cargo xtask ci                                     # fmt, clippy, tests, icons, assets, layers, wasm
```

More commands, the Windows cross-build and the browser build are in [docs/building.md](docs/building.md).

## AI agents (MCP)

`solidcraft-cli mcp` is a [Model Context Protocol](https://modelcontextprotocol.io) server. Headless it
runs its own design session, or with `--connect` it drives the running app so you can watch.
Claude Code: `claude mcp add solidcraft -- solidcraft-cli mcp`. If a terminal doesn't find
`solidcraft-cli` (older Windows installers don't put it on `PATH`), give its full path (by default
`"C:\\Program Files\\SolidCraft\\solidcraft-cli.exe"`). Tools, access rules and an example session:
[docs/mcp.md](docs/mcp.md).

## Scripts

A script is a JSON list of the same commands the UI runs, executed with `solidcraft-cli run`.
Format and example: [docs/scripts.md](docs/scripts.md). Pages can also be driven through the
[browser command API](docs/browser-api.md).

## Plugins (experimental desktop runtime)

Plugins add separately distributed behaviour without compiling that behaviour into SolidCraft.
The initial runtime loads **WebAssembly components**, explicitly requested by the user. Merely
installing a folder, enabling it in Preferences, or opening a design never executes plugin code.
The interface is experimental: WIT package `craft:plugin@0.2.0`, capability `commands@0.2` (plugins built for 0.1 still run). While
it is 0.x a minor version may break the one before it; the host refuses a plugin that needs a
capability it does not have, in plain words. Review a plugin again after an update. The desktop app and headless CLI use the same commands. Browser
execution, automatic downloads and updates, custom panels, and plugin-defined parametric feature
types are future work.

### Install and inspect

A package is a folder named after its id, containing `plugin.json` and a `.wasm` component.
Preferences > Plugins lists packages under the per-user data folder: `%LOCALAPPDATA%/SolidCraft/plugins`
on Windows, `~/Library/Application Support/SolidCraft/plugins` on macOS, and
`${XDG_DATA_HOME:-~/.local/share}/solidcraft/plugins` on Linux. **Show in folder** opens this location.
You can also inspect and explicitly run a package in another folder. Nothing is downloaded by the host.

A minimal manifest looks like this. Plugin packages and examples are maintained outside this
repository, as specified in [the plugin RFC](docs/rfcs/0002-plugins.md).

```json
{
  "id": "example-box",
  "name": "Example box",
  "version": "0.1.0",
  "description": "Create an ordinary editable box from dimensions.",
  "capabilities": ["commands@0.1"],
  "runtime": {
    "module": "plugin.wasm",
    "entries": ["make"],
    "commands": ["solid.box"],
    "limits": {"fuel": 10000000, "memory_mib": 64, "deadline_ms": 5000}
  }
}
```

Run `plugin.inspect` with `{"path":"/path/to/example-box"}` through the CLI's JSON scripts, MCP
`execute`, or the desktop control channel's `engine.execute`. It reads the manifest and component
without executing them, returning the declared commands, limits and an `approval` SHA-256 hash.
Review the author, code and declared rights before using that hash. Inspection does not approve a
package. Existing metadata-only packages remain listable but cannot run until they declare a runtime.

### Run explicitly

After reviewing the inspected package, execute:

```json
{
  "command": "plugin.run",
  "params": {
    "path": "/path/to/example-box",
    "approval": "<exact approval hash returned by plugin.inspect>",
    "entry": "make",
    "params": {"length": 20, "width": 10, "height": 3}
  }
}
```

For example, save that command in a JSON array and use `solidcraft-cli run commands.json`.
For the running desktop app, send it as the `command` and `params` of a standalone
`engine.execute` request (see [control protocol](docs/control-protocol.md)). The native host runs
it on a worker and keeps the window responsive. Stop or a design change discards the pending
result; the host does not automatically rerun external code. Desktop batches and scripts must send
`plugin.run` separately. Headless CLI scripts may include it as a normal command.

The hash binds **both the exact manifest bytes and the component bytes**, so an updated package
requires a fresh inspection and permission review. It is a content identity, not a signature or an
author's reputation. Agent chat asks before executing external plugin code. MCP and the control
channel keep their existing file scopes: allow the package folder explicitly where needed. Naming
a package never grants access to another folder.

### User resource ceilings

The invocation defaults remain **10,000,000 fuel, 64 MiB of guest memory and 5000 ms**.
The default host ceilings remain **100,000,000,000 fuel and 128 MiB**. A package can declare
larger fuel, memory, command host-call or guest compute time budgets, but execution is refused until you explicitly raise the host
ceilings and approve that exact package content. `plugin.inspect` is inert and reports the
requested limits, current `host_limits`, `within_host_limits` and any `limits_error` even when
a request is too large.

In the native GUI, open **Preferences > Plugins**, enter **Max plugin fuel**,
**Max plugin memory (MiB)**, **Max plugin host calls** and **Max plugin guest time (ms)**,
then choose **Apply** or **OK**. Enter also accepts the values;
**Cancel** reverts changes since the last Apply and **Restore defaults** resets this page.
The settings persist in your user preferences and do not travel with saved designs.

For standalone CLI or headless MCP sessions, create a UTF-8 JSON file, for example
`plugin-limits.json` containing:

```json
{"max_fuel": 200000000000, "max_memory_mib": 512, "max_host_calls": 2000, "max_deadline_ms": 120000}
```

Pass it explicitly when starting the process:

```text
solidcraft-cli --plugin-limits plugin-limits.json run inspect-plugin.json --results
solidcraft-cli --plugin-limits plugin-limits.json mcp --headless --allow-path /path/to/plugins
```

Missing fields use the original host ceilings. Connected desktop sessions use the GUI's
preferences; CLI settings cannot override them. Positive integer fuel, host-call and guest
deadline millisecond values up to `u64::MAX`
are accepted without rounding. Guest memory is limited to 4096 MiB by the current Wasm32 ABI;
that technical boundary requires a different runtime ABI to change. These settings do not change
a package's declared budget, executes it, adds permissions, or retries a failed invocation.
Review its manifest and component, obtain the content approval hash, and explicitly invoke it.
A changed manifest budget requires a fresh approval hash. Keep the selected ceilings within your
machine's available resources; they are limits on guest execution, not total SolidCraft memory
or native CAD work. The guest compute deadline pauses during native host work. Its command
ceiling defaults to 30 seconds, and the command host-call ceiling defaults to 256;
larger approved requests need these ceilings raised. Existing requests still default to
256 calls and 5 seconds of guest compute.

Standalone CLI runs and headless MCP use the plugins installed for the desktop app; approvals
given there last for the run. Add `--keep-plugin-approvals` to keep them between runs, shared
with the desktop app, so a plugin is installed and approved once, and `--plugins-dir DIR` to use
a separate set of plugins and approvals, for example in CI. List kept approvals with
`solidcraft-cli --keep-plugin-approvals exec plugin.grants` and take one back with
`solidcraft-cli --keep-plugin-approvals exec plugin.revoke '{"id":"PLUGIN_ID"}'`
([Headless use](docs/plugins.md#headless-use)).

### Permissions, results and saved designs

A plugin can call any command in the MCP catalog whose exact id its manifest lists. Commands that
reach past the open design are grouped: `file` (saving, exporting, importing, inserting from files,
libraries), `doc` (opening or switching designs), `app` (settings, window, diagnostics) and `plugin`
(inspecting or running plugins). Each group is refused unless the manifest requests it in
`runtime.permissions.command_groups` and the user grants it; this version has no grant UI yet.
Filesystem calls require matching manifest permissions and approved folder grants. The clock
requires its manifest permission; otherwise it returns a fixed epoch. No WASI, socket or process
API is linked. A design container reserves `plugins/<plugin-id>/` for a plugin's own data, kept
and saved back untouched when the plugin is missing; plugins cannot read or write it until the
`storage` capability arrives.
Inspection commands can disclose model data, so review them as permissions too. In particular, the optional
`model.mesh` permission exposes the requested body's evaluated vertices and triangles in its owning
component's coordinates (millimetres), with explicit transfer limits. It performs no conversion.

Edits run against an isolated copy of the design. Only a successful call is adopted, as **one Undo
step**. A trap, exhausted fuel, memory limit, invalid result or refused host call discards the
transaction, preserving the previous design and undo/redo history. The host validates produced
native features before accepting them. A plugin that catches a refused host call cannot commit an
earlier partial edit. CPU-heavy guest loops are bounded by fuel and a deadline; the guide explains
the separate cost of compiling a component and executing a granted native command.

The result is ordinary native features: they save, undo, redo and rebuild without the plugin.
Removing the package disables future invocations; it does not remove the features already created.
Changing the plugin's own parameters means another invocation in this first version; there is no
plugin-owned timeline evaluation hook yet. Turn an installed plugin off in Preferences > Plugins
to refuse subsequent desktop calls. Disabling it or changing resource ceilings during a pending
call prevents adoption. CLI
processes have their own session policy and do not read the desktop app's preferences.

See the [runtime and author guide](docs/plugin-runtime.md) for the complete manifest, supported
command boundary, limits, build options, tests and current restrictions.
For step-by-step package checks and expected results, see the [English test guide](docs/plugin-test-guide.md). The existing
[parametric plugin design](docs/plugins.md) remains a separate future phase.

## Contributing

Help is welcome. [CONTRIBUTING.md](CONTRIBUTING.md) covers how to build and test, the code map,
the clean-room and licence rules, and where help is wanted most. Open work is in
[GitHub issues](https://github.com/tangency-labs/solidcraft/issues); chat is on
[Discord](https://discord.gg/FtU4NQNVDH).

## Sponsors

[![CI powered by Blacksmith](docs/sponsors/blacksmith-ci-powered.png)](https://www.blacksmith.sh)

SolidCraft's continuous integration runs on [Blacksmith](https://www.blacksmith.sh), which
sponsors its CI minutes.

## Disclaimer

The files in this repository are provided as is, without warranty, liability or indemnity, and
Tangency Labs and the contributors accept no responsibility for any harmful or unlawful use of
them: read [DISCLAIMER.md](DISCLAIMER.md).

## Licence

MIT OR Apache-2.0, at your option. Developed under the
[clean-room contribution rules](AGENTS.md); third-party code and assets retain their
documented licences and attribution.

That includes the user interface code: the UI kit, the theme's design tokens, the look's glyphs,
themes and icon code. SolidCraft's branding and artwork are licensed separately, under
[LICENSE-BRAND](LICENSE-BRAND): the SolidCraft name, logo, app icon and brand kit, and the
interface icon artwork (the SVG masters in `crates/look/icons/design/svg`). Use them freely as part
of SolidCraft. Using them in another program or product needs the maintainers' written permission
first. ATTRIBUTION.md lists the licence of every asset file.

SolidCraft is independent. Behaviour is designed from public documentation, general CAD
conventions and user feedback. Reference tests use analytic values and open-source tools.
SolidCraft is not affiliated with, sponsored by or endorsed by Autodesk, Dassault Systèmes, PTC,
Siemens or any other CAD vendor. Fusion, AutoCAD, Inventor, SolidWorks, Onshape, Creo, Blender and
Tinkercad are trademarks of their respective owners, named only to describe compatibility
(see [NOTICE](NOTICE)).

[badge-windows]: https://img.shields.io/badge/Windows-Download-0078D6?style=for-the-badge&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCIgZmlsbD0id2hpdGUiPjxwYXRoIGQ9Ik0yIDJoOS41djkuNUgyek0xMi41IDJIMjJ2OS41aC05LjV6TTIgMTIuNWg5LjVWMjJIMnpNMTIuNSAxMi41SDIyVjIyaC05LjV6Ii8%2BPC9zdmc%2B
[badge-macos]: https://img.shields.io/badge/macOS-Download-333333?style=for-the-badge&logo=apple&logoColor=white
[badge-linux]: https://img.shields.io/badge/Linux-AppImage-E95420?style=for-the-badge&logo=linux&logoColor=white
[badge-snap]: https://img.shields.io/badge/Snap-Download-82BEA0?style=for-the-badge&logo=snapcraft&logoColor=white
[badge-web]: https://img.shields.io/badge/Web-Try_in_browser-2EA44F?style=for-the-badge&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCIgZmlsbD0ibm9uZSIgc3Ryb2tlPSJ3aGl0ZSIgc3Ryb2tlLXdpZHRoPSIyIj48Y2lyY2xlIGN4PSIxMiIgY3k9IjEyIiByPSIxMCIvPjxwYXRoIGQ9Ik0yIDEyaDIwTTEyIDJhMTUgMTUgMCAwIDEgMCAyME0xMiAyYTE1IDE1IDAgMCAwIDAgMjAiLz48L3N2Zz4%3D
[windows-msi]: https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-windows-x64.msi
[macos-dmg]: https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-macos-universal.dmg
[linux-appimage]: https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-linux-x86_64.AppImage
[linux-snap]: https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-linux-x86_64.snap
[snap-install]: https://docs.solidcraft.io/guide/getting-started.html#linux-snap
[web-app]: https://solidcraft.io/app

