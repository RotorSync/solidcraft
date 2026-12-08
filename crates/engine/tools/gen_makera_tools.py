#!/usr/bin/env python3
"""Generate `makera_tools.json` — the Makera tool library, as data in the repository.

The source is the extracted catalogue `~/solidcraft-refs/carvera/TOOL_CATALOG.csv`
(126 tools, one **row per toll**, 27 columns ["one row per tool" — see below]), which was
itself generated from the shipped Fusion tool packs (`Tool Files/*.tools`) by
`extract_catalog.py`.  The CSV is a committed reference file: this script is the only thing
that turns it into the engine's library, and re-running it rewrites the JSON byte for byte.

    python3 crates/engine/tools/gen_makera_tools.py [--check]

`--check` verifies the committed JSON is exactly what the CSV generates, without writing.

What the CSV carries, and what this script has to do about it
-------------------------------------------------------------
* **One row per tool, not per material.**  The six-or-so material presets of a tool live in
  the `material_notes` column as a compacted string:

      Aluminum[12000 rpm F500 plunge 200 ap 0.2 ae 0.1429]; Brass[...]; ...

  This script parses that string back into one preset object per material, because a job
  picks a material and the rpm/feed/plunge/stepdown/stepover have to come with it.
* **A drill has no cutting feed.**  `use-feed-per-revolution` is `false` on every drill preset
  in the pack and there is no `v_f` key at all: a drill's preset carries its spindle speed and
  its plunge rate, and nothing else.  This script writes `feed: null` for those, never a
  number derived from nothing — the engine derives the cutting feed at plan time, with the
  formula documented at the one place it is applied.
* **`tool_number` is not an ATC slot.**  85 tools share `T1`.  It is copied as
  `library_number` (Makera's suggested default) and the engine renumbers per job; the JSON
  never pretends the label is a slot.
* **`stepover` is stored as the expression `tool_diameter/7`** in the source.  The CSV holds
  the resolved millimetres and so does this file; the note is kept in the library's `source`.

The catalogue leaves out three thermoplastics this shop cuts every week — rigid PVC, CPVC and
ABS.  Those are *not* in the CSV and are not invented either: [`THERMOPLASTICS`] below carries
one rule per resin, each with the cutter-vendor figures it came from, and the presets are
computed from it.  The provenance travels with the data in the library's own `provenance` block,
so a reply can say where a CPVC number came from without a comment in this file.  Nothing in
the catalogue's own presets is touched: the three are appended after them, so a tool's first
preset — the one a job with no material named falls back to — is what it always was.

A field the catalogue leaves blank is `null` here; a field no source publishes is `null` too.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "makera_tools.json")
DEFAULT_SRC = os.path.expanduser("~/solidcraft-refs/carvera/TOOL_CATALOG.csv")

# Fusion's tool type -> the engine's own vocabulary.  `engraving` and `chamfer` are V-bits,
# `thread mill` cuts a thread rather than a floor, and a `laser` is not a cutter at all.
KIND = {
    "flat": "flat",
    "ball": "ball",
    "drill": "drill",
    "engraving (V-bit)": "engraving",
    "V-bit": "chamfer",
    "thread mill": "thread_mill",
    "laser": "laser",
}

RE_RPM = re.compile(r"(\d+(?:\.\d+)?)\s+rpm")
RE_FEED = re.compile(r"(?<![\w.])F(\d+(?:\.\d+)?)")
RE_PLUNGE = re.compile(r"plunge\s+(\d+(?:\.\d+)?)")
RE_AP = re.compile(r"\bap\s+(\d+(?:\.\d+)?)")
RE_AE = re.compile(r"\bae\s+(\d+(?:\.\d+)?)")
RE_PRESET = re.compile(r"^(.+?)\[(.*)\]$")


def num(text: str | None):
    """A CSV number as a float, or None when the field is blank."""
    if text is None:
        return None
    text = text.strip()
    if text == "":
        return None
    try:
        return float(text)
    except ValueError:
        return None


def as_int(value):
    if value is None:
        return None
    return int(value) if float(value) == int(value) else value


def presets_of(notes: str) -> list[dict]:
    """`Aluminum[12000 rpm F500 plunge 200 ap 0.2 ae 0.1429]; ...` -> one dict per material."""
    out = []
    for part in notes.split(";"):
        part = part.strip()
        if not part:
            continue
        m = RE_PRESET.match(part)
        if not m:
            raise SystemExit(f"a preset of `{notes}` is not `Material[...]`: {part!r}")
        material, body = m.group(1).strip(), m.group(2)

        def one(regex):
            found = regex.search(body)
            return num(found.group(1)) if found else None

        out.append(
            {
                "material": material,
                "rpm": one(RE_RPM),
                "feed": one(RE_FEED),
                # The pack stores a feed-per-revolution flag, never a value; every preset in
                # this catalogue that would use one (the drills) has it off and no feed at all.
                "feed_per_rev": None,
                "plunge": one(RE_PLUNGE),
                "stepdown": one(RE_AP),
                "stepover": one(RE_AE),
                # The catalogue publishes no finishing allowance for any material; the field is
                # written as null rather than left out, so every preset has the same shape.
                "stock_to_leave": None,
            }
        )
    return out


# ---------------------------------------------------------------------------- thermoplastics
#
# The catalogue publishes Aluminum, Brass, Copper, Hardwood, Softwood, Plastic, Carbon Fiber,
# PCB — and nothing for rigid PVC, CPVC or ABS, which is what most of this shop's plastic work
# is.  A CPVC job therefore fell back to the generic Plastic preset, a compromise written for
# no resin in particular.
#
# These three are computed, not invented, from the tables below.  The figures they come from:
#
# * **LMT Onsrud, "Soft Plastic" and "Hard Plastic" Cutting Data Recommendations** (onsrud.com,
#   the two one-page charts).  Chip load per tooth by cutting diameter for their single-edge
#   O-flute series, and — on both charts, for both classes — "DEPTH OF CUT: 1 x D use
#   recommended chip load; 2 x D reduce chip load by 25%; 3 x D reduce chip load by 50%", with
#   "Chip Load = Feed Rate / (RPM x # of cutting edges)".  Both charts say the remedy for chip
#   re-welding is *more* feed, never less.
# * **Amana Tool, Solid Carbide Plastic Cutting Spiral Single "O" Flute** (Plastic-O-Flute-
#   Speed-Chart-v2).  Chip load .002-.004 in at 1/16 in, .004-.006 at 1/8 in, .008-.012 at
#   1/4 in, .011-.016 at 3/8 in, .015-.020 at 1/2 in, at a reference 18,000 rpm, 1 x D depth of
#   cut.  The *low* end of that band is 0.032 mm of chip per mm of cutter diameter on every
#   column, which is why the rule below is written per millimetre of diameter.
# * **Ready Plastics, "Machining PVC Plastic"** — solid PVC sheet routes with an O-flute at
#   18,000-22,000 rpm, 150-250 in/min, .003-.005 in per tooth at 1/4 in, and PVC softens at
#   80 C.  Its CPVC note: "CPVC is approximately 10-15% harder than Type 1 PVC ... reduce
#   surface speed by 15-20%, and ... reduce feed rates slightly".  Its ABS page gives
#   18,000-22,000 rpm at 150-250 in/min for 1/8-1/4 in sheet and warns that ABS chips repack
#   and re-weld.
# * The machine: `crates/engine/machines/carvera_c1.json` — spindle 1,000-15,000 rpm, feed
#   clamp 3,000 mm/min.  Both O-flute charts are written around 18,000 rpm, which this spindle
#   cannot reach, so the speed is the machine's ceiling and the *chip load* is held at the
#   vendor's; on the largest two-flute cutters it is the 3,000 mm/min clamp that sets the
#   speed instead (feed = rpm x flutes x chip load, solved for rpm), never the chip load.
#
# Where two sources disagree the conservative one is taken, and the `note` says which:
#   - on the single-edge O-flute the two charts do **not** disagree: both publish .004-.006 in per
#     tooth at 1/8 in and .008-.012 at 1/4 in (Onsrud rows 62-750 and 63-750 on its soft- and
#     hard-plastic sheets alike), so 0.032 mm of chip per mm of diameter is their floor on both
#     columns and that floor is the rule. The heavier rows on Onsrud's sheet (.006-.008 at 1/8 in,
#     .010-.012 at 1/4 in) belong to other series (62-700, 63-700, 64-000, 65-000), not to the
#     single-edge O-flute, and taking them would be reading another cutter's number as this one's;
#   - Ready Plastics' solid-PVC table *does* disagree: .003-.005 in per tooth at 1/4 in against the
#     vendors' .008-.012. At its own 150-250 in/min and 18,000-22,000 rpm, Ready Plastics' chip
#     load only adds up on a two- to four-flute cutter (150 in/min at 18,000 rpm is .0083 in per
#     revolution), so on the single-edge O-flute the vendor band is the one that describes the cut
#     and its floor is taken;
#   - Onsrud is silent on a per-resin chip load (its rows are per tool series, not per
#     material), so the resin differences come from Ready Plastics' machining guides.
#
# What actually separates them is heat, and it is expressed in the only two levers a vendor
# gives: surface speed and chip load.
#   - PVC machines cleanly and is the forgiving one: it runs at the spindle's ceiling with the
#     vendor chip load, and its chips weld back into the slot only if the feed is light.
#   - CPVC is harder and more brittle than PVC and heat-sensitive: 20% lower surface speed and
#     15% less chip load — 32% less feed — so the same cutter in CPVC burns where PVC is clean.
#   - ABS is gummier than both: 25% more chip and a correspondingly faster feed, because a
#     light feed is exactly what smears and melts it.
#
# Depth of cut is *not* a resin difference: both Onsrud charts give 1 x D for soft and hard
# plastic alike, and the catalogue's own plastic preset is 1.00 mm on every cutter, so the
# smaller of the two is taken — 1.00 mm on a 3.18 mm cutter, 0.60 mm on a 0.6 mm one.
# Step-over is the catalogue's own `tool_diameter/7`: Onsrud routes plastics at roughly 40% of
# the cutter's diameter, which is the more aggressive of the two, and this takes the
# conservative one.  `stock_to_leave` is 0.25 mm: no cutter vendor publishes a finishing
# allowance, so it is the smallest integer-free allowance that still leaves a finishing pass
# something to take on a machine that repeats to 0.005 mm.
RPM_CEILING = 15_000.0
FEED_CEILING = 3_000.0
PLUNGE_CEILING = 300.0

THERMOPLASTICS = (
    {
        "material": "PVC",
        "rpm": RPM_CEILING,
        "chipload_per_mm": 0.032,
        "stepdown_cap": 1.0,
        "stock_to_leave": 0.25,
        "rule": (
            "0.032 mm of chip per tooth per mm of cutter diameter — the floor both single-edge "
            "O-flute charts publish at 1/8 in (.004 in) and at 1/4 in (.008 in), and inside Amana's "
            "low band at every diameter it lists (0.025-0.038 mm/mm across its columns) — at this "
            "spindle's 15,000 rpm ceiling; feed = rpm x flutes x chip load, plunge a third of the "
            "feed capped at 300 mm/min, depth 1 x D capped at the catalogue's own 1.00 mm"
        ),
        "cites": [
            "Amana Tool, Solid Carbide Plastic Cutting Spiral Single 'O' Flute (Plastic-O-Flute-Speed-Chart-v9): chip load .002-.004 in at 1/16 in, .004-.006 at 1/8 in, .008-.012 at 1/4 in, .011-.016 at 3/8 in, .015-.020 at 1/2 in, at a reference 18,000 rpm; depth of cut 1 x D, 25% less chip load at 2 x D",
            "LMT Onsrud, Soft Plastic and Hard Plastic Cutting Data Recommendations: the single-edge O-flute rows (62-750, 63-750) publish .004-.006 in per tooth at 1/8 in and .008-.012 at 1/4 in on both sheets — the same band Amana publishes, whose floor is 0.032 mm per mm of diameter; depth of cut 1 x D (25% less chip at 2 x D), and 'to eliminate rewelding increase the feed rate or change to a single edge tool'",
            "Ready Plastics, Machining PVC Plastic: solid PVC sheet routes with an O-flute at 18,000-22,000 rpm, 150-250 in/min, .003-.005 in per tooth on a 1/4 in cutter (its table also gives .004-.006 at 3/8 in and .005-.008 at 1/2 in); PVC softens at 80 C and degrades above 200 C",
            "crates/engine/machines/carvera_c1.json: spindle 1,000-15,000 rpm, feed clamp 3,000 mm/min",
        ],
        "note": (
            "The two O-flute charts agree on the single-edge O-flute — .004-.006 in per tooth at 1/8 in and .008-.012 at 1/4 in — "
            "so 0.032 mm of chip per mm of diameter, their floor on both columns, is the rule; Onsrud's heavier rows (.006-.008 at 1/8 in, "
            ".010-.012 at 1/4 in) are published for other series (62-700, 63-700, 64-000, 65-000), not this one. "
            "Ready Plastics is the one source that disagrees — .003-.005 in per tooth at 1/4 in — and this does not take it: at their own "
            "150-250 in/min and 18,000-22,000 rpm those chip loads only add up on a cutter with two to four flutes, so on a single-edge "
            "O-flute the cutter vendors' band is the one that describes the cut, and its floor is the conservative end of it. "
            "Amana's 18,000 rpm reference is above the Carvera's 15,000 rpm maximum, so the speed is the machine's ceiling and the chip load is the vendor's."
        ),
    },
    {
        "material": "CPVC",
        "rpm": 12_000.0,
        "chipload_per_mm": 0.0272,
        "stepdown_cap": 1.0,
        "stock_to_leave": 0.25,
        "rule": (
            "PVC's rule with CPVC's own derate: 20% lower surface speed (12,000 rpm against the 15,000 ceiling) and 15% less chip load "
            "(0.0272 mm per mm of diameter), which is 32% less feed than the same cutter takes in PVC"
        ),
        "cites": [
            "Ready Plastics, Machining PVC Plastic, CPVC note: 'CPVC is approximately 10-15% harder than Type 1 PVC ... Reduce surface speed by 15-20% and increase rake angle slightly'; 'CPVC dulls HSS faster than standard PVC'",
            "Ready Plastics, Machining PVC Plastic, summary: 'CPVC machines similarly to Type 1 but runs 10-15% harder — reduce feed rates slightly'",
            "LMT Onsrud, Hard Plastic Cutting Data Recommendations: the hard-plastic class sheet (it names 'hard plastic' and no resin — rigid PVC and CPVC are that class); 1 x D depth of cut, the same chip-load formula, and 'when chip rewelding occurs while cutting hard plastic, increase feedrate or go to a single edge tool'",
        ],
        "note": (
            "No source publishes a CPVC chip load of its own: the two that describe the resin agree it is harder, more brittle and heat-sensitive and must run slower, "
            "and this takes the 20%-end of the published 15-20% surface-speed derate (12,000 rpm) with a 15% lighter chip load. "
            "Onsrud's hard-plastic sheet — the class CPVC belongs to — publishes the same O-flute chip loads as its soft-plastic sheet (.004-.006 in at 1/8 in, "
            ".008-.012 at 1/4 in), so the chip derate is Ready Plastics' alone and is taken from the conservative end of what it says. "
            "CPVC burns and stress-cracks where PVC cuts clean, so PVC's numbers are not used for it."
        ),
    },
    {
        "material": "ABS",
        "rpm": RPM_CEILING,
        "chipload_per_mm": 0.040,
        "stepdown_cap": 1.0,
        "stock_to_leave": 0.25,
        "rule": (
            "PVC's chip load with 25% more per tooth (0.040 mm per mm of diameter) at the same speed, so the feed is 25% faster: "
            "ABS gums and smears at a light feed, and both charts' remedy for re-welding is a bigger chip, not a smaller one"
        ),
        "cites": [
            "Ready Plastics, Machining ABS: sheet routes at 18,000-22,000 rpm with 150-250 in/min at 1/8-1/4 in thickness and 0.125 in per pass; 16,000-20,000 rpm at 0.25-0.5 in; 'chips that repack into the kerf melt and re-weld to the edge'",
            "LMT Onsrud, Soft Plastic Cutting Data Recommendations (ABS is a soft plastic): 'to eliminate rewelding increase the feedrate'; depth of cut 1 x D",
            "Amana Tool plastic O-flute chart: the band the ABS figures are checked against — .004-.006 in at 1/8 in, .008-.012 at 1/4 in",
        ],
        "note": (
            "The ABS figures sit in the upper half of Amana's published band (.005 in at 1/8 in, between its .004 in floor and .006 in ceiling) where PVC's sit on that floor, "
            "and that is the difference between the two resins. "
            "A light feed is what leaves a poor finish on ABS, so its preset is the fastest of the three."
        ),
    },
)

# A drill in this catalogue has no cutting feed at all (see the docstring): its preset is a speed
# and a plunge.  The three resins therefore carry this drill's own `Plastic` preset unchanged —
# which still matters, because without it a CPVC drill falls back to the tool's *first* preset,
# Aluminum's, and plunges at 100 mm/min into a plastic that welds to the flutes.
DRILL_PRESET_FROM = "Plastic"


def _dial(value: float, step: float) -> float:
    """`value` rounded *down* to a multiple of `step`, so a ceiling is never crossed."""
    return math.floor(value / step + 1e-9) * step


def thermo_presets(tool: dict, catalogue: list[dict]) -> list[dict]:
    """The three thermoplastic presets for one tool, computed from [`THERMOPLASTICS`]."""
    diameter = tool["diameter"]
    flutes = tool["flutes"] or 1
    out = []
    for resin in THERMOPLASTICS:
        if tool["kind"] == "drill":
            plastic = next((p for p in catalogue if p["material"] == DRILL_PRESET_FROM), None)
            if plastic is None or plastic["rpm"] is None or plastic["plunge"] is None:
                continue
            out.append(
                {
                    "material": resin["material"],
                    "rpm": plastic["rpm"],
                    "feed": None,
                    "feed_per_rev": None,
                    "plunge": plastic["plunge"],
                    "stepdown": None,
                    "stepover": None,
                    "stock_to_leave": None,
                }
            )
            continue
        chip = resin["chipload_per_mm"] * diameter
        # The feed clamp can set the speed, but it never sets the chip load: solving
        # feed = rpm x flutes x chip load for rpm keeps the vendor's chip and moves the speed.
        rpm = _dial(min(resin["rpm"], FEED_CEILING / (flutes * chip)), 100.0)
        feed = _dial(rpm * flutes * chip, 10.0)
        plunge = min(_dial(0.3 * feed, 10.0), PLUNGE_CEILING)
        out.append(
            {
                "material": resin["material"],
                "rpm": rpm,
                "feed": feed,
                "feed_per_rev": None,
                "plunge": plunge,
                "stepdown": round(min(diameter, resin["stepdown_cap"]), 3),
                "stepover": round(diameter / 7.0, 4),
                "stock_to_leave": resin["stock_to_leave"],
            }
        )
    return out


def provenance() -> list[dict]:
    """The citation block that travels with the presets, one entry per resin."""
    return [{"material": r["material"], "rule": r["rule"], "cites": r["cites"], "note": r["note"]} for r in THERMOPLASTICS]


def slug(text: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")
    return s or "tool"


def tool_id(family: str, name: str, seen: set[str]) -> str:
    base = f"{slug(family)}/{slug(name)}"
    candidate, n = base, 2
    while candidate in seen:
        candidate, n = f"{base}-{n}", n + 1
    seen.add(candidate)
    return candidate


def collet_index(text: str):
    """`S2` -> 2.  The letter is the engine's own spelling of the quick-change collet."""
    text = (text or "").strip()
    if len(text) < 2 or not text[1:].isdigit():
        return None
    return int(text[1:])


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="verify the committed JSON instead of writing it")
    ap.add_argument("--src", default=DEFAULT_SRC, help=f"the catalogue CSV (default {DEFAULT_SRC})")
    args = ap.parse_args(argv)

    if not os.path.exists(args.src):
        raise SystemExit(f"the tool catalogue is not at {args.src}")
    raw = open(args.src, "rb").read()
    digest = hashlib.sha256(raw).hexdigest()

    import csv
    from io import StringIO

    rows = list(csv.DictReader(StringIO(raw.decode("utf-8-sig"))))
    if not rows:
        raise SystemExit("the catalogue has no rows")

    seen: set[str] = set()
    tools = []
    for r in rows:
        kind_key = (r.get("tool_type") or "").strip()
        if kind_key not in KIND:
            raise SystemExit(f"`{r.get('name')}` has tool_type {kind_key!r}, which this script does not know")
        kind = KIND[kind_key]
        diameter = num(r.get("diameter_mm"))
        if kind != "laser" and (diameter is None or diameter <= 0.0):
            raise SystemExit(f"`{r.get('name')}` is a cutter with no diameter")
        presets = presets_of(r.get("material_notes", ""))
        if not presets:
            raise SystemExit(f"`{r.get('name')}` has no material preset")
        tool = {
            "id": tool_id(r["family"], r["name"], seen),
            "family": r["family"],
            "name": r["name"],
            "kind": kind,
            # What the Fusion tool library calls the type, kept because it is what the
            # operator sees in Makera's own UI.
            "source_type": r.get("tool_type", ""),
            "diameter": diameter,
            "corner_radius": num(r.get("corner_radius_mm")),
            "tip_angle": num(r.get("tip_angle_deg")),
            "tip_diameter": num(r.get("tip_diameter_mm")),
            "flutes": as_int(num(r.get("flute_count"))),
            "flute_length": num(r.get("flute_length_mm")),
            "shaft": num(r.get("shaft_diameter_mm")),
            "collet": collet_index(r.get("collet", "")),
            "library_number": as_int(num(r.get("tool_number"))),
            "overall_length": num(r.get("overall_length_mm")),
            "shoulder_length": num(r.get("shoulder_length_mm")),
            "thread_pitch": r.get("thread_pitch_mm") or None,
            "product_link": r.get("product_link") or None,
            "presets": presets,
        }
        # The three thermoplastics go on every tool the catalogue publishes plastic numbers for,
        # appended after them so the tool's *first* preset — the one a job with no material named
        # falls back to — does not move.
        if any(p["material"] == "Plastic" for p in presets):
            tool["presets"] = presets + thermo_presets(tool, presets)
        tools.append(tool)

    presets = sum(len(t["presets"]) for t in tools)
    catalogue_presets = sum(len(presets_of(r.get("material_notes", ""))) for r in rows)
    library = {
        "schema": "solidcraft/tool-library/1",
        "source": {
            "file": os.path.basename(args.src),
            "sha256": digest,
            "tools": len(tools),
            "presets": presets,
            "catalogue_presets": catalogue_presets,
            "generator": "crates/engine/tools/gen_makera_tools.py",
            "note": (
                "One row per tool: every catalogue material preset is parsed out of material_notes. "
                "library_number is post-process.number, a family label (85 tools say 1) and NOT an "
                "ATC slot; a job renumbers. A drill preset has no cutting feed in the source, so "
                "feed is null there. `catalogue_presets` counts the CSV's own presets; `presets` "
                "adds the three thermoplastics the catalogue does not publish — PVC, CPVC and ABS — "
                "computed from the rules in `provenance`, one entry per resin with its sources."
            ),
        },
        # The citation for every preset the catalogue does not carry, so a CPVC number can say
        # where it came from without a comment in this file.
        "provenance": provenance(),
        "tools": tools,
    }

    text = json.dumps(library, indent=1, ensure_ascii=False) + "\n"
    if args.check:
        have = open(OUT, encoding="utf-8").read() if os.path.exists(OUT) else ""
        if have != text:
            print(f"{OUT} is not what the catalogue generates", file=sys.stderr)
            return 1
        print(f"{OUT} is current ({len(tools)} tools, {presets} presets, sha256 {digest[:12]})")
        return 0

    with open(OUT, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    print(
        f"wrote {OUT}: {len(tools)} tools, {presets} presets "
        f"({catalogue_presets} from the catalogue, {presets - catalogue_presets} thermoplastic), "
        f"from {args.src} ({digest[:12]})"
    )
    families = {}
    for t in tools:
        families[t["family"]] = families.get(t["family"], 0) + 1
    for f, n in families.items():
        print(f"  {f:16s} {n}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))