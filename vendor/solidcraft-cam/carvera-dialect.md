# The Carvera G-code dialect, as kstudio actually emits it

Researched 2026-10-29 from Austin's existing toolchain (read-only). Three sources, in
descending order of authority:

1. **Emitted `.nc` files that have run on the machine** —
   `/home/austin/fab-order-2026-09-03/lumen-feeder-1.0.2/carvera/out/*.nc`. These are the
   ground truth: if the notes and the files disagree, the files win.
2. **The post-processor that wrote them** —
   `/home/austin/fab-order-2026-09-03/lumen-feeder-1.0.2/carvera/tools/post.py`
   (pcb2gcode `.ngc` → Carvera `.nc`).
3. **kstudio's own emitter and its hardware log** —
   `/home/austin/eda/kstudio/cam.py`, `cam_toolpaths.py`, `machine_link.py`,
   `web/js/jobgroup.js`, and `HANDOFF.md` (which records what was verified on the mill,
   what was not, and what broke).

Nothing under `/home/austin/eda` or `/home/austin/krt_work` was modified.

---

## 1. The machine underneath the dialect

The Carvera runs **Smoothieware-based Makera firmware**, not GRBL. Almost every rule below
exists because of that, and `post.py`'s own docstring is the source for most of them
(`post.py:4-13`):

| firmware fact | consequence for the post | source |
|---|---|---|
| `M30` reaches the same end-of-program path as `M2` in grbl mode (`GcodeDispatch.cpp:254-266`); as `M30 <name>` on a non-grbl build it *deletes* `/sd/<name>` (`SimpleShell.cpp:221-223`) | programs end with **`M2`** — the code with no file-deletion meaning at all — and `M30` is never followed by a name | `post.py:12`, firmware |
| `G4` takes **seconds in `P` only in grbl mode** (milliseconds otherwise); `S` is always seconds but integer-only | dwell is **`G4 S<n>`**; kstudio hard-codes `G4 S3`; `G4 P<n.nn>` only for a sub-second dwell | `post.py:9`, `Robot.cpp:539-556`, `.nc` files |
| any G-code that reports an error puts the machine in **HALT** | only a small whitelist of codes is allowed; the post refuses unknown tokens rather than emitting them | `post.py:10-11, 25-27, 165-167` |
| `ATCHandler` only changes tools when **`M6` and `T` are on the SAME line**; a bare `Tn` is rejected | **`M6 T<n>`**, one line | `post.py:5-6`, `machine_link.py:851-853`, `HANDOFF.md:113` |
| `G91.1` (pcb2gcode's arc-mode line) hits `Robot.cpp case 91:` and selects **RELATIVE** mode | `G91.1` is stripped; the post never lets a relative-mode select through | `post.py:7-8, 122` |
| any **`A` or `B` axis word in a file** makes the controller classify the whole job as 4-AXIS and draw the preview rotated; `Gcode::has_letter` is case-sensitive so there is no lowercase dodge | a levelling `M495` carrying `A`/`B` **must not go in the toolpath file**; it goes in as an interactive pre-run line instead | `cam.py:2251-2254`, `cam.py:544-546`, `HANDOFF.md:116-117`, `machine_link.py:907-913` |
| the machine takes **one client**; kstudio holding the link locks Carvera Controller out | the post is a file generator only, it never talks to the machine | `HANDOFF.md:120` |

**Tool numbers are the firmware's, not intuition's** (`HANDOFF.md:91-102`, from Carvera
Controller's tool display code): `0` = wireless probe, `-1` = empty spindle, `1..6` = rack
slots, `8888` = laser, `999990` = 3-D probe. Getting `0` and `-1` backwards inverts every
ATC diagnosis.

---

## 2. File skeleton

Every machine-proven file has this shape. Verbatim head of
`.../carvera/out/70-mobo-outline.nc:1-13`:

```
( mobo outline + 7 mounting holes, 4 tabs [setup B, flipped] )
( pcb2gcode 3.0.4 -> carvera post.py, 2026-09-09 11:26 )
( Carvera ATC slot T3: 0.8mm corn bit )
( spindle 12000 rpm, work Z0 = top of copper, XY0 = board origin )
G21 G90 G94 G17
G1 F250.00000
G0 Z25.00000
M5
G4 S3
( tool change -> T3 0.8mm corn bit )
M6 T3
M3 S12000
G4 S3
G0 Z3.00000
```

and this tail (`70-mobo-outline.nc:1977-1985`):

```
G0 Z25.000000
M5
G4 S3
M5
G0 Z25
M2
```

### 2.1 Comments

`( to end of paren )`. Parenthesised only — not `;`. `post.py:44-46` sanitises comment text
before writing it because the Carvera parser is fussy about nested parens:

```python
def safe(text):
    """Comment text: no parentheses inside a ( ) comment, no semicolons."""
    return text.replace("(", "[").replace(")", "]").replace(";", ",")
```

kstudio's own emitters do use `; to end of line` (`cam_toolpaths.py:18-19` accepts both for
its *parser*), but the **writer of machine-proven files uses parens only**. A post targeting
the Carvera should emit parens and sanitise the text — `(...)` is what `post.py` wrote for
every file the mill has actually run.

### 2.2 The mode line

`G21 G90 G94 G17` — **one line, four codes, this order, no spaces between letter and
number.** Present byte-identically in all 11 files in `carvera/out/` and in
`post.py:111`. Meaning: millimetres, absolute, feed-per-minute feedrate mode, XY plane.

- `G94` matters: without a feed mode, an `F` word after a dwell is ambiguous.
- `G17` matters because `G2/G3` in the XY plane is the only arc geometry the dialect even
  discusses (and it does not emit arcs — see §6).

### 2.3 Header block

`post.py:105-110`:

```python
out.append(f"( {name} )")
out.append(f"( pcb2gcode 3.0.4 -> carvera post.py, {now} )")
for slot, desc in tools:
    out.append(f"( Carvera ATC slot T{slot}: {desc} )")
out.append(f"( spindle {rpm} rpm, work Z0 = top of copper, XY0 = board origin )")
out.append("G21 G90 G94 G17")
```

So: **job name, provenance line, one line per tool naming its ATC slot and describing the
cutter, then the datum statement.** `"work Z0 = top of copper, XY0 = board origin"` is a
safety statement — it tells the operator where zero is before he clamps anything.

`CarveraPost` writes one more thing in that block when the job carries anchor offsets: the
**`X Offset` / `Y Offset`** pair per L-bracket, because the controller's zero entry is *"X/Y
distance from anchor 1 or 2"* and Makera's own Fusion post prints the same numbers for that box
(`makera-ecosystem.md` G1). The coordinates below are already in that zero; the numbers are what
lets the same file be re-zeroed at the other anchor, or after a re-clamp, without re-posting:

```
( anchor 1 [front-left]: X Offset +46.087  Y Offset +21.587 mm — the number the controller adds to anchor 1 )
```

Brackets, not parentheses: a parenthesised comment cannot hold another `(`, and the emitters
sanitise `(`/`)` to `[`/`]` before the line reaches the file (see §2.1). A 4th-axis program writes
none: the rotary zero is the chuck end of the centreline and the controller's anchor entry is an
X-only distance there (`makera-ecosystem.md` §2), so there is no X/Y pair to type.

### 2.4 Tool change

`post.py:130-141` — the pcb2gcode `Tn` line is **swallowed** (`pending_t`), and the tool is
named only on the `M6` line, using the remapped ATC slot:

```python
if re.match(r"^T\d+$", code):
    pending_t = int(code[1:])
    continue
if code == "M6":
    tool_idx += 1
    ...
    out.append(f"( tool change -> T{slot} {desc} )")
    out.append(f"M6 T{slot}")
```

Preceded in the stream by `G0 Z25` / `M5` / `G4 S3`, followed by `M3 S<rpm>` / `G4 S3` /
`G0 Z3`. Hand-placed tools are declared, not fetched: `M493.2T0` (wireless probe) and
`M493.2T8888` (laser) tell the controller what is in the spindle **without moving it**
(`machine_link.py:855-890`, `HANDOFF.md:59`). Note the **no-space** form
`M493.2T<n>` — the controller emits exactly that (`machine_link.py:889-890`).

**Every operation opens with a resume banner**, on the line the position record starts from:

```
( resume <op id> <kind> :: tool <T>, <the cutter the rack describes: "name" · shape · Ø · flutes · flute · rpm> )
```

The only recovery this machine sanctions is pause → jog Z up → MDI `goto N` → resume, and N is
that banner's line number (`makera-ecosystem.md` G5). The banner is written immediately before
the operation's first move — after the tool change when the tool changes, and after the machine
has stopped for it — so a `goto` there re-enters the cut under the same tool, feed and spindle. The
setup sheet prints the index this makes possible: line number → operation → tool, read back off
the posted text itself.

### 2.5 Spindle

`M3 S<rpm>` starts it (`post.py:142-144`), `M5` stops it. Bare `S<n>` lines and pcb2gcode's
`G00 S12000` hint are dropped (`post.py:150-153`) — the only form emitted is `M3 S<rpm>`.
Every spindle start and stop is followed by **`G4 S3`**, a three-second dwell: on start it
lets the spindle reach speed before the first cut; on stop it lets it spin down before the
Z retract. In the laser path `M3 S<power>` is also the only thing that lights the beam at
all (`cam.py:724-756`, `HANDOFF.md:877-891`).

**`S` and `P` are both legal here, and they are not the same unit.** The firmware
(`src/modules/robot/Robot.cpp:539-556` in Makera's `CarveraFirmware`; `:615-631` in the
community fork) reads:

| word | in `grbl_mode` | otherwise | precision |
|---|---|---|---|
| `S` | seconds | seconds | `get_int('S') * 1000` — **integer only** |
| `P` | **seconds** (float) | **milliseconds** (`get_int`) | `P` only |

So `G4 S3` is the post's form for a whole-second dwell: `S` cannot be misread whatever
`grbl_mode` says. `G4 P0.5` is used **only** for a dwell shorter than a second — `S` cannot
express one at all — and that is the only case where the post relies on `grbl_mode`. A
build that might be reprap-mode must not be asked for a sub-second dwell.

### 2.6 Retract / clearance heights

Three distinct heights, all positive, all above the stock:

| height | value | used for | source |
|---|---|---|---|
| `zchange` | `25.0` mm (default, CLI `--zchange`) | clearance before a tool change and at program end | `post.py:183, 195` |
| approach | `3.0` mm | the rapid down after a tool change, before moving anywhere | `post.py` output; `70-mobo-outline.nc:12` |
| cut depth | e.g. `-0.060`, `-0.43750` | `G1 Z<depth> F<plunge>` immediately before the first cut move | `10-mobo-front-iso.nc:14-16` |

The order is always **lift to `zchange` → stop spindle → change tool → start spindle →
rapid to 3 mm → rapid XY → feed to depth**. There is no `G53` in any file `post.py` generated;
`G53 G0 Z-2` is the *controller's* safe-Z (`HANDOFF.md:115`) used by interactive commands, not by
programs. The one `G53` this build writes is Makera's own **4th-axis park**, copied from their
Fusion post (`Carvera.cps:1838-1840`): `G53 G0 Y-100.000 Z-3.000`, in machine coordinates, before
an index turns the part — and **this build writes it as two blocks**, `G53 G0 Z<park>` then
`G53 G0 Y-100.000`, the way the firmware's own clearance move does
(`ATCHandler.cpp:130-131`, then `:134-135`). One `G53 G0 Y… Z…` block is a coordinated rapid: the
cutter would descend while traversing, and how much it descends is a function of the work-zero Z
offset, which the program does not state. Lifting first at the XY the retract left, then
traversing at that height, removes the question. `Z-3` there is the firmware's own `coordinate.z_clearance`
(`ATCHandler.cpp:1532`, default −3 on a C1), i.e. 3 mm below the top of the 135 mm Z travel — not
a work-frame height and not the program's clearance.

### 2.7 Motion

`G0` rapid, `G1` linear, absolute mm, `X Y Z` in that order, `F` last on the block that
changes it. From `post.py:90-97`:

```python
def fmt_move(code, x, y, z, f, rot90):
    X, Y = rot(x, y, rot90)
    s = f"{code} X{X:.5f} Y{Y:.5f}"
    if z is not None:
        s += f" Z{z:.5f}"
    if f is not None:
        s += f" F{f:g}"
    return s
```

Positions are 5 decimal places (0.01 µm — more than the machine resolves; harmless and
makes files diff-stable). A feed change with no motion is written as **`G1 F<rate>`** — a
`G1` with only an `F` word, no axes (`post.py:176-177`) — and appears right after the
plunge in the machine-proven files (`10-mobo-front-iso.nc:14-16`: `G1 F100.00000` /
`G1 Z-0.06000` / `G1 F400.00000`).

Unchanged axes are omitted: `G0 X.. Y..` then `G1 Z..`, never a repeated X/Y.

### 2.8 Program end

`post.py:180-185`:

```python
if tool_idx < 0:
    sys.exit(f"post.py: {name}: no tool change found")
out.append("M5")
out.append(f"G0 Z{zchange:g}")
out.append("M2")
```

The files carry a **doubled** `M5 / G4 S3` before the retract
(`70-mobo-outline.nc:1979-1982`) — a stub's spindle-stop followed by pcb2gcode's own
stopped-spindle footer, plus the vacuum run-on `G4 S3`. That pair is an artifact of two
writers in series, not a convention worth copying: one `M5` + `G4 S3` is what the code
above actually specifies.

**Why `M2` and not `M30`, stated correctly.** All three claims below are checked against
`src/modules/communication/GcodeDispatch.cpp:254-266` and
`src/modules/utils/simpleshell/SimpleShell.cpp:221-223` in Makera's `CarveraFirmware`
(`:259-271` and `:240-242` in the community fork):

- **`M2` is what actually stops the machine.** The end-of-program case issues `M5` and `M9`
  through `ON_GCODE_RECEIVED` — spindle off, coolant (this machine's air blast) off — and
  resets the modal motion mode to `G1`.
- **`M30` is not a file-deletion command on this machine.** In `grbl_mode` the dispatcher
  routes `M30` into exactly the `M2` case above; the `M5`/`M9` lines fire either way.
- **`M30 <name>` is the dangerous spelling.** The SD-file deletion lives in
  `SimpleShell::on_gcode_received`, guarded by
  `if(!args.empty() && !THEKERNEL->is_grbl_mode()) rm_command("/sd/" + args, …)`: it needs an
  argument **and** a non-grbl build. So a bare `M30` deletes nothing on a grbl-mode machine,
  and `M30 part.nc` would delete `/sd/part.nc` on a reprap-mode build. The post emits `M2`,
  and a `M30` must never be followed by a filename-like token.

The older wording here — "never `M30`, which deletes the SD file" — was wrong on both
counts: it deleted nothing on this machine, and `M2`'s real advantage is that it has no
file-deletion meaning at all.

### 2.9 Auxiliary outputs — air, vacuum, the external port

Four outputs are in the firmware wiki's supported-code table
(`cdocs/firmware_supported-commands_mcodes_README.md`) and are used by Makera's own
`Carvera.cps`; the post writes them for an operation that asks for them:

| output | on | off | what it is |
|---|---|---|---|
| air assist | `M7` | `M9` | the 8 mm pushlock compressed-air inlet (3.5 bar recommended on a C1) |
| internal vacuum | `M801 S100` | `M802` | table vacuum at 100 % |
| auto vacuum | `M331` | `M332` | vacuum follows the spindle |
| external port | `M851 S100` | `M852` | the external port's PWM at 100 % |

There is **no flood coolant**: `M8` has no pump behind it on a Carvera, so a program that asks
for flood gets none. Air is what keeps aluminium and plastics alive — chip evacuation first,
cooling second — and every Makera-maintained profile emits `M7`/`M9` around the cut.

Makera's post also has `useExtForAirCoolant`, which makes the external port follow air coolant
and the spindle. This post does **not**: `external` is its own explicit choice, and an
operation that asks for air gets `M7`, never an `M851` nobody selected.

The post's rules for the choice, per operation:

- on **after** the spindle is running and before the operation's first move, off at the end of
  the same operation — never left running into the next one, which starts with whatever it
  asked for;
- `off` (or no choice at all) writes **no code**, so a program that never sets one is
  byte-identical to the output before this existed;
- the end of the program is unchanged: `M5` + dwell, retract, `M2`, whose firmware path also
  switches air off (see 2.8). An operation's own `M9` comes before that, so the operator finds
  the machine in the state the setup sheet describes even if the program is stopped early.

---

## 3. Work offsets — the post selects **none**, by policy

There is **no `G54`, `G55` or `G92` anywhere in the emitted files** (`grep -c` over all 11
`.nc` files: zero), and none in `post.py`. Files are written in **absolute work
coordinates** and the controller's *active* offset is whatever the operator set with
Carvera Controller; kstudio sets that offset out of band with **`G10 L2 P0 X.. Y..`**
(`machine_link.py:676-685`, `HANDOFF.md:62`).

**This is a policy, not a hardware limitation.** The firmware implements the whole modal
set — `src/modules/robot/Robot.cpp:649-651` in Makera's `CarveraFirmware` (`:752-754` in the
community fork) handles `case 54: case 55: case 56: case 57: case 58: case 59:` and sets
`current_wcs = gcode->g - 54` — and Makera's own Fusion post writes `G54`. So the choice is
about *who owns the offset*: kstudio sets it with `G10 L2`, and a program that then selects
a coordinate system would be overriding the operator's own zero. Omitting the offset keeps
the program running in whatever offset is active, which is the one the probing sequence just
measured.

The safe practice, if a program must name one:

- **`G54` once, once only, right after the mode line** — `CarveraPost::with_work_offset("G54")`
  does exactly that; the default is to emit nothing.
- **never `G55`+**: an unset WCS machines at machine coordinates, so a program that selects
  one cuts in the wrong place at rapid. The post refuses anything but `G54`
  (`PostError::UnsupportedWorkOffset`).
- the document's own `machine.work_offset` field is **deliberately ignored** by the Carvera
  post (see §9) — it is advisory, and a JSON field must not silently change the coordinate
  system a proven program cuts in.

`machine_link.py:676` on why it is `G10 L20` for zeroing at a point but `G10 L2` for
setting from an anchor:

```
``G10 L20 P1`` sets the offset so the CURRENT position reads the given ...
```

**This conflicts with the brief's toolpath.json example**, which carries
`"machine": { "post": "carvera", "work_offset": "G54" }` (`docs/BRIEF.md:47`). For the
Carvera post, `work_offset` is accepted and **deliberately not emitted** — that is the
documented difference, not a bug (§9). `GrblPost` does emit it, because in GRBL `G54` is a
real modal coordinate system and omitting it would silently use whatever was last selected.

The datum convention is uniform in every emitted file: **XY0 = the board/stock origin,
Z0 = the top of the stock** (`70-mobo-outline.nc:4`). Coordinates are therefore
non-negative in XY and negative downward in Z.

---

## 4. The probing sequence

Two places the probe sequence lives, and they are different mechanisms doing the same job.

### 4.1 Interactive pre-run (`machine_link.run_file(prerun=…)`) — the hardware-proven path

`web/js/jobgroup.js:231-291`, `probePreamble()`. Sent as MDI lines *before* the file is
played, in this order:

```
M495 X<x0> Y<y0> C<x1> D<y1>                                    ; outline trace
M495 X<x0> Y<y0> O<px> F<py>                                    ; warm-up touch, no grid
M495 X<x0> Y<y0> O<px> F<py> A<w> B<h> I5 J5 H2 P1             ; Z-probe + auto-level
```

with two modifiers that matter:

- **`buffer ` prefix** on each line (`jobgroup.js:235-249`). This is the firmware's "run
  this as part of the job" verb. Sending the identical `M495` *without* `buffer` made the
  machine print a full 5×5 map — a real 0.180 mm tilt — and the cut behaved as if no
  levelling had happened. Same commands, same machine, different place in the stream.
- **`T<n>` appended after `P1`** (`jobgroup.js:283-289`) when a tool is known: the
  controller performs the tool change and its length measurement inside the same command.
  `P1` without a tool leaves the machine parked at the origin still holding the probe.

Operands, from Carvera Controller's own `Controller.autoCommand()` (~line 228), quoted in
`HANDOFF.md:485-496`:

| word | meaning |
|---|---|
| `X` `Y` | **near** corner of the area, absolute **work** coordinates |
| `C` `D` | **far** corner (`xmax`/`ymax`) — the scan/margin rectangle, i.e. **the trace** |
| `A` `B` | probe area **width and height** (not corners) |
| `I` `J` | probe grid counts (5 × 5) |
| `H` | probe clearance height (2 mm) |
| `O` `F` | Z-probe X/Y **offset from the spindle** |
| `P1` | go to the work origin when the cycle finishes |

**The margin must be its own command, ahead of the probe** — the controller's own comment
says so: *"Has to be two separate commands to offset the start of the autolevel process"*
(`HANDOFF.md:489-490`). kstudio folded everything into one line for weeks and the trace
never ran (`HANDOFF.md:466-521`).

**The warm-up touch is not belt-and-braces.** The probe sits in its rack between jobs and
its *first* touch after that dwell is unreliable in both directions; later touches agree to
5 µm. Measured (`jobgroup.js:256-269`, `HANDOFF.md:833-847`): first touch 0.136 mm high →
cut missed entirely; first touch 0.086 mm low → cut 0.146 mm deep, traces destroyed. One
wasted touch buys a Z0 that was actually measured.

Numbers are formatted **two decimals** (`jobgroup.js:177-179`, `mm()`; `cam.py:459-462`
uses `:.2f` deliberately "so it stays comparable against notes"). Verified on hardware:
`M495 X.. Y.. A<w> B<h> I5 J5 H2 P1` printed `Auto leveling, grid: 5 * 5 height: 2.00`
(`HANDOFF.md:54-57`).

### 4.2 In-file preamble (`cam._leveling_block`) — for a file that must stand alone

`cam.py:466-495`, emitted verbatim as:

```
; kstudio :: wireless-probe auto bed-leveling
$H  ; home
$X  ; unlock (clears alarm if set)
; Place the WIRELESS probe (magnet/quick-release) at the spindle by hand now.
M493.2 T0  ; register current tool NUMBER as the probe (no ATC/movement)
M495 X56.75 Y20.08 C93.25 D80.28  ; outline trace - the laser walks the area this file cuts
M495 X62.25 Y19.61 A25.50 B60.78 I5 J5 H2 P1  ; Z-probe + auto-level 5x5
M6 T-1  ; drop the probe; the isolation tool change follows
```

Rules that go with it:

- **`M493.2 T0`, never `M6 T0`.** `M493.2` registers the hand-placed wireless probe's tool
  *number* with no ATC movement; `M6 T0` is the wired/ATC path and is deliberately not used
  (`cam.py:470-474`, asserted in `tests/test_cam_leveling.py:26-32`).
- It is spliced **after the last `G21`/`G90` and before the first `M6`**, and kstudio
  **refuses** to splice it into a file with no `M6` rather than emit a probe dance that
  would run after cutting started (`cam.py:506-539`, `tests/test_cam_leveling.py:126-140`).
- `$H` / `$X` / `M6 T-1` are individually switchable (`level.home`, `level.unlock`,
  `level.drop_tool`; `cam.py:479-494`).
- **This path is single-sided only.** `--level` is refused outright for two-sided work,
  because an in-file `M495` carrying `A`/`B` makes the controller classify the job as
  4-AXIS (`cam.py:544-546`, `HANDOFF.md:116-117`).
- Its box comes from `cut_bbox` — the bbox over moves **at or below Z0** — not the file's
  overall bbox, which includes the final rapid to a park position and would trace the whole
  blank instead of the job (`HANDOFF.md:527-532`).
- With no usable rectangle, it falls back to **probe-only**, never a zero-area trace
  (`cam.py:452-456`).

### 4.3 Which one a post should emit

The pre-run (§4.1) is the path verified on the machine and the one that does not poison the
file's axis classification. The in-file block (§4.2) exists for a file that must carry its
own setup. `CarveraPost` therefore models both and **defaults to neither** — the `.nc` is a
plain 3-axis program, and `render_prerun()` produces the §4.1 lines for
`machine_link.run_file(prerun=…)`. See §8 for the exact sequences.

---

## 5. Toolpaths: what a pass looks like

`10-mobo-front-iso.nc:1-18` — the canonical opening of a cutting pass:

```
( mobo FRONT isolation [setup A, auto-level ON] )
( pcb2gcode 3.0.4 -> carvera post.py, 2026-09-09 11:26 )
( Carvera ATC slot T2: 60deg 0.1mm engraving bit )
( spindle 12000 rpm, work Z0 = top of copper, XY0 = board origin )
G21 G90 G94 G17
G1 F400.00000
G0 Z25.00000
M5
G4 S3
( tool change -> T2 60deg 0.1mm engraving bit )
M6 T2
M3 S12000
G4 S3
G0 Z3.00000
G0 X93.04624 Y72.92111
G1 F100.00000
G1 Z-0.06000
G1 F400.00000
```

Note the two feed words around the plunge: **the plunge rate is set by a bare `G1 F100`
before the `Z` move, and the cutting rate is restored by a bare `G1 F400` after it.** That
is the files' idiom for "plunge slower than you cut" without carrying two rates in one
block.

A peck-drilled hole (`00-alignment-holes.nc:6-12`) is:

```
M6 T4
M3 S12000
G4 S3
G0 Z3
G0 X10.500 Y50.000
G1 Z-1.000 F100
G0 Z3
G1 Z-2.000 F120
G0 Z3
```

i.e. **full retract between pecks, never a chip-break `G73`**, and the same `G0 Z3` above
every hole. `cam.py:2289-2303` builds the same shape for its own pecked pin holes.

A drill file (`20-mobo-drill.nc:14-19`) is `G0 X Y` / `G1 Z-1.90000` / `G1 Z3.00000` per
hole, with the feed set once by a bare `G1 F150.00000`.

---

## 6. Arcs: the dialect linearises **by choice**, not for lack of `G2`/`G3`

`grep -cE '^(G2|G3|G02|G03) '` over all 11 machine-proven `.nc` files: **0 in every file.**
`post.py:156-163` is explicit:

```python
# ---- arcs -> chords (Carvera post never emits G2/G3) ---------------
if code in ("G2", "G3"):
    lines, pos = arc_to_lines(code, toks, pos)
    out.append(f"( arc {code} linearised, {len(lines)} chords )")
```

`arc_to_lines` (`post.py:49-79`):

- centre from **incremental `I`/`J`** (`cx = x0 + I`), radius `r = hypot(x0-cx, y0-cy)`;
- sweep from the angles, forced past 2π for a full circle (`|end-start| < 1e-6`) so a
  `G2`/`G3` back to its own start is a circle and not a zero-length move;
- **chord tolerance `chord_tol = 0.003` mm** — `step = 2*acos(1 - tol/r)`, minimum 4
  chords;
- **Z is interpolated linearly along the arc** (`z = z0 + (z1-z0)*i/n`), so a helical
  arc stays a helix after linearisation;
- every chord is a full `G1 X Y Z` block; the `F` word rides only on the first chord.

The reason `post.py` avoids arcs is the `G91.1`/relative-mode trap (`post.py:7-8`), not a
firmware inability to interpolate. **The firmware does interpolate them**:

- `I`/`J`/`K` are read as **millimetre offsets from the arc's start** in
  `Robot::process_move` (`src/modules/robot/Robot.cpp:1163-1168`, community `:1292-1297`);
- `Robot::append_arc` (`:1850`, community `:2087`) computes the sweep from those offsets,
  interpolates a helical `Z` linearly along the arc (`linear_per_segment`, `:1920`), and
  treats a start-equal-end `G2`/`G3` as a **full circle** rather than a zero-length move
  (`:1871-1877`, community `:2123-2129`);
- the one historical defect — "when the distance between the start and end points of an
  reference arc is less than 0.00025, the actual machining process results in a full circle"
  — is listed as **fixed in 1.0.3** (`version.txt:43`, under `[1.0.3]`). Which build is on
  the machine is **UNKNOWN** from here (`CARVERA_SPEC.md` §10.11), and that is the one real
  risk in turning arcs on.

So chords are the default because they are the **proven** path, and arcs are a switch
(`CarveraPost::with_arcs` / `ArcMode::G2G3`). What linearisation costs, measured on the
jobs in this repo: see the table in §6.1.

`cam_toolpaths.py:22` confirms the same thing from the parser side — `G2`/`G3` with `I`/`J`
offsets from the arc's start are *accepted* on input and linearised to chords, because
files from `pcb2gcode` (a different writer) can contain them.

### 6.1 What linearising costs, measured

The same `toolpath.json` posted through both modes (`cargo run -p post --example render --
<job.json> carvera [--chords|--arcs]`), bytes and blocks as written:

| job | arc segments | chord mode | `G2`/`G3` mode | chord ÷ arc |
|---|---|---|---|---|
| `viewer/sample.toolpath.json` (40×40×10, 3.175 mm) | 16 | 9 062 B / 516 blocks | 2 238 B / 140 blocks | **4.05×** |
| `fixtures/sample-issues.toolpath.json` (same stock) | 16 | 9 335 B / 533 | 2 511 B / 157 | **3.72×** |
| `fixtures/c-arcs-spline-80x60.dxf`, planned at 60×50×8 | 296 | 84 425 B / 4 092 | 61 153 B / 2 836 | **1.38×** |
| the pinned `end_cap_r7` job's own pocket face (63.5³ stock, 3.175 mm, 6.35 deep) | 539 | 200 696 B / 10 037 | 155 280 B / 7 594 | **1.29×** |
| the pinned `end_cap_r7` job as posted (`cam.gcode.export`) | 144 | 393 960 B / 20 298 | not emitted¹ | 17 053 B of chord blocks (4.3 % of the file) |

¹ The app's export constructs `CarveraPost::new()`, i.e. chord mode, so the pinned program
itself cannot be emitted with arcs until a caller passes `with_arcs` — in `crates/engine`,
which is outside this post's ownership. Its arcs are short corner arcs (4–6 chords each,
median 4, because `arc_chords` never emits fewer than four), so linearisation is only 4.3 %
of that file: **the 2–5× figure is a property of arc-dense jobs, not of every job.** Where
arcs dominate (the two samples), chords are 3.7–4.05× the arc form; where the job is a
straight-line pocket clearing, they are closer to 1.3×.

---

## 7. Conflicts with the brief, recorded rather than normalised

| topic | brief says | Carvera dialect | decision |
|---|---|---|---|
| work offset | `"work_offset": "G54"` (`BRIEF.md:47`) | no `G54` in any file; offset is the controller's active one, set with `G10 L2 P0` | **Policy, not capability:** the firmware implements `G54`-`G59` (`Robot.cpp:649-651`) and Makera emits `G54`; the Carvera post emits nothing by default and `G54` (once) only via `with_work_offset`. The document's `work_offset` is ignored. `GrblPost` emits it. |
| arcs | "viewers may approximate it as line segments, the post-processor must not" (`BRIEF.md:77-78`) | every Carvera file linearises arcs; `G2`/`G3` unproven *on this machine* | **chords by default because unproven, not because unsupported** — the firmware interpolates `G2`/`G3` with `I`/`J` (`Robot.cpp:1163-1168`, `:1850`) and the tiny-arc bug is fixed in 1.0.3 (`version.txt:43`). `CarveraPost::with_arcs` emits real arcs; `GrblPost` always does. |
| program end | unspecified | `M2`; `M30` reaches the same end-of-program path (`GcodeDispatch.cpp:254-266`) and only deletes a file as `M30 <name>` on a non-grbl build (`SimpleShell.cpp:221-223`) | `M2` for Carvera: it has no file-deletion meaning at all. `M30` for GRBL. |
| dwell syntax | unspecified | `G4 S<seconds>` (integer) is the default; `P` is decimal seconds *only* in `grbl_mode`, milliseconds otherwise (`Robot.cpp:539-556`) | `G4 S3` for Carvera; `G4 P3` for GRBL; **`G4 P<n.nn>` for a sub-second dwell on either**, because `S` cannot express it. |
| comments | unspecified | parens only, sanitised (`safe()`), because the parser rejects nested/semicolon text | `(...)` with `(`→`[`, `)`→`]`, `;`→`,` for Carvera. |
| Z0 datum | `stock.origin: top_center`, Z from the top, negative down (`BRIEF.md:48-52, 62-63`) | `work Z0 = top of stock`, XY0 = stock origin | compatible; the post translates stock-frame XY to work XY by `stock.origin` and passes Z through unchanged. |
| modal `G94`/`G17` | unspecified | always present, on the mode line | always emitted for Carvera. |

---

## 8. Exact sequences `CarveraPost` emits

### 8.1 20 mm square contour (the reference job)

Fixture: `crates/post/tests/fixtures/square20.json` — stock `40 × 40 × 10`,
origin `top_center`, one `T1` 3.175 mm flat at 12 000 rpm, one `contour` operation whose
square is 20 mm on a side, centred on the stock, cut 1 mm deep, `safe_z` 5, `retract_z` 10.

```
( solidcraft-cam :: post carvera )
( schema solidcraft-cam/toolpath/1, units mm )
( stock 40.000 x 40.000 x 10.000 mm, origin top_center, aluminium_6061 )
( op1 contour :: tool T1, flat · Ø3.175 · 2 fl · flute 12 · 12000 rpm )
G21 G90 G94 G17
G0 Z25.000
M5
G4 S3
( tool change -> T1 3.175 mm flat )
M6 T1
M3 S12000
G4 S3
( resume op1 contour :: tool T1, flat · Ø3.175 · 2 fl · flute 12 · 12000 rpm )
G0 X10.000 Y10.000 Z5.000
G1 Z-1.000 F200
G1 X30.000 F800
G1 Y30.000
G1 X10.000
G1 Y10.5
G0 Z10.000
M5
G4 S3
G0 Z25.000
M2
```

(The real file closes the square to `Y10.000`; the value above is illustrative of the
formatting only — the crate's golden test asserts the actual emitted text, which is
`G1 Y10.000`. Trust the test, and `cargo test` prints the file if it disagrees.)

- the 20 mm square lands at work X 10.000–30.000, Y 10.000–30.000 because stock-frame
  (±10 mm) plus the `top_center` half-extent (20, 20) = (10, 10);
- `G0 X Y Z` carries all three words on the first rapid only; later blocks carry only what
  changed, which is the files' own idiom (§2.7);
- the plunge runs at `F200` (the operation's `plunge`), the cut at `F800` (`feed`);
- `G0 Z10.000` is the operation's `retract_z`, then `M5`/`G4 S3`/`G0 Z25`/`M2` is the
  footer.

### 8.2 Probe pre-run (`render_prerun`, for `machine_link.run_file(prerun=…)`)

For a cut extent of X 10..30, Y 10..30, probe offset 0, 5×5 grid, 2 mm clearance:

```
M495 X10.00 Y10.00 C30.00 D30.00
M495 X10.00 Y10.00 O0.00 F0.00
M495 X10.00 Y10.00 O0.00 F0.00 A20.00 B20.00 I5 J5 H2 P1
```

The trace box is the **cut** box, the probe box is the same rectangle here because the job
has no overhanging features; they are separate rectangles whenever the cut extent and the
machined area differ (`HANDOFF.md:527-537`).

### 8.3 In-file preamble (`ProbeStyle::InFile)

Emitted after the mode line and before the first `M6`, matching `cam.py:466-495`:

```
( kstudio :: wireless-probe auto bed-leveling )
$H
$X
( Place the WIRELESS probe [magnet/quick-release] at the spindle by hand now. )
M493.2 T0
M495 X10.00 Y10.00 C30.00 D30.00
M495 X10.00 Y10.00 A20.00 B20.00 I5 J5 H2 P1
M6 T-1
```

Note `M493.2 T0` with a space — `cam.py:485` writes it that way, while `machine_link.py:890`
writes `M493.2T0` with none. **Both are accepted**; kstudio's own test asserts the spaced
form in the file (`tests/test_cam_leveling.py:30`) and the unspaced form on the wire. The
post emits the spaced form, matching the file side.

---

## 9. Things a second post-processor must not do

Each of these is a way an independent implementation silently diverges from the proven
toolchain:

1. **Do not emit `M6 T0` for the probe.** It is the wired/ATC path; `M493.2T0` is the
   registration. `cam.py:470-474`, `tests/test_cam_leveling.py:26-32`.
2. **Do not put `A`/`B` words in a toolpath file.** The whole job becomes 4-AXIS and the
   preview rotates. `cam.py:2251-2274`. The mechanism, measured on the bench: the firmware
   parses a block's words and `Gcode::has_letter` is **case-sensitive**, so there is no
   lowercase dodge — one `A`-or-`B` word anywhere reclassifies the entire file, not just the
   block it sits on. kstudio gates every plain 3-axis file with
   `_AB_WORD = re.compile(r"(?<![A-Za-z0-9.])[AB]-?\d")` over the code with `;` comments
   stripped (`kstudio/cam.py:2251-2274`), and refuses rather than hand over a file the
   controller will run in the wrong frame.
   **This is why in-file auto-levelling is refused on a 3-axis job:** the `M495` probe
   command carries `A`/`B` as grid parameters, and those are words like any other — see the
   `--level` refusal at `kstudio/cam.py:2602-2611`. Level from the controller's run dialog
   (Margin, Z-probe, Auto-level) instead. A rotary job is the one place an `A` word belongs,
   and then it is the point of the file.
3. **Do not emit `M30` with anything after it.** A bare `M30` is `M2` on a grbl-mode build,
   but `M30 <name>` deletes `/sd/<name>` on a reprap-mode one (`SimpleShell.cpp:221-223`);
   emit `M2`, which has no such path. `post.py:12`.
4. **Do not emit `G4 P<n>` for a dwell of a second or more.** `P` is seconds only in grbl
   mode and milliseconds otherwise; `S` is seconds in every mode but integer-only, so `P`
   is exactly and only for a sub-second dwell. `post.py:9`, `Robot.cpp:539-556`.
5. **Do not emit `G91.1`, or anything else that selects relative mode.** `post.py:7-8,122`.
6. **Do not emit a bare `T<n>` line.** `ATCHandler` rejects it; `T` must be on the `M6`
   line. `post.py:5-6,13`, `machine_link.py:851-853`.
7. **Do not fold the margin trace into the probe command.** Two commands, trace first.
   `HANDOFF.md:509-519`.
8. **Do not probe on a pass that does not cut** (mask removal, silkscreen, laser): the
   focus plane *is* Z0 and the board is covered in wet ink. `HANDOFF.md:861-866`.
9. **Do not pre-shift a laser pass.** `M321` makes the firmware apply the module offset
   itself (`-37.500, 5.600, -45.000`); coordinates are spindle coordinates.
   `HANDOFF.md:893-904`.
10. **Do not trust a comment containing `(` or `;`.** Sanitise it. `post.py:44-46`.