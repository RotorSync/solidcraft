#!/usr/bin/env python3
"""Rotating real-world CAM regression harness for SolidCraft.

Rotates across 13 cases on 12 distinct production geometries stored in `--models-dir`:
  1. pw10-plug         — 4th-axis rotary CPVC plug (verify OK, 0 failures, clean export no-force)
  2. cover-lid         — flat plate with 6 orbited countersinks, pockets, tabs, auto-deburr
  3. main-lid          — 987-face multi-level lid with auto-deburr across multiple levels
  4. adapter-ring      — large Ø195 mm circular ring with pre-outline interior auto-deburr (verify OK)
  5. facemill_dolfa_10 — sculpted aluminum STL (45k triangles, roughing, steep and shallow finishing)
  6. board-bracket     — 2 mm aluminum bracket (exact CAD residual attachment proof, verify OK, deburr)
  7. bearing-cap       — aluminum bearing cap (partial CAD collapse proof, verify OK, deburr)
  8. strip-nest        — multi-pocket CPVC fixture (fast attachment, verify OK, deburr)
  9. head-nest         — 20-op stepped fixture (boss-chord deburr fix across 3 levels, verify OK)
 10. floating-housing  — CPVC housing (refuses unsafe 29.3 mm straight-shank cut on 12 mm flutes, verify OK)
 11. spindle           — aluminum spindle (aggregated plate-hole clamp advisories, verify OK, deburr)
 12. hh-hts-05          — two-sided bracket with setup and readback checks
 13. pw10-plug-fresh   — empty rotary job planned from STEP through tabbed return

Usage:
  python3 scripts/cam_real_model_regression.py                  # rotate: run next 1 model
  python3 scripts/cam_real_model_regression.py --count 2        # rotate: run next 2 models
  python3 scripts/cam_real_model_regression.py --all            # run all 13 cases
  python3 scripts/cam_real_model_regression.py --model cover-lid --model pw10-plug
"""
from __future__ import annotations

import argparse
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import time
import zipfile

MODELS_ORDER = [
    "pw10-plug",
    "pw10-plug-fresh",
    "cover-lid",
    "main-lid",
    "adapter-ring",
    "facemill_dolfa_10",
    "board-bracket",
    "bearing-cap",
    "strip-nest",
    "head-nest",
    "floating-housing",
    "spindle",
    "hh-hts-05",
]

TOOLS = [
    {
        "number": 1,
        "name": "Flat 3.175x12",
        "kind": "flat",
        "diameter": 3.175,
        "flutes": 2,
        "flute_length": 12.0,
        "overall_length": 38.0,
        "shank": 3.175,
        "rpm": 10000,
        "feed": 800,
        "plunge": 250,
        "stepdown": 1.0,
        "stepover": 0.5,
    },
    {
        "number": 2,
        "name": "Flat 2.0x10",
        "kind": "flat",
        "diameter": 2.0,
        "flutes": 2,
        "flute_length": 10.0,
        "overall_length": 38.0,
        "shank": 3.175,
        "rpm": 10000,
        "feed": 600,
        "plunge": 200,
        "stepdown": 0.8,
        "stepover": 0.4,
    },
    {
        "number": 3,
        "name": "Flat 1.0x4",
        "kind": "flat",
        "diameter": 1.0,
        "flutes": 2,
        "flute_length": 4.0,
        "overall_length": 38.0,
        "shank": 3.175,
        "rpm": 10000,
        "feed": 350,
        "plunge": 150,
        "stepdown": 0.4,
        "stepover": 0.35,
    },
    {
        "number": 5,
        "name": "Ball 2.0x12",
        "kind": "ball",
        "diameter": 2.0,
        "flutes": 2,
        "flute_length": 12.0,
        "overall_length": 38.0,
        "shank": 3.175,
        "rpm": 9000,
        "feed": 550,
        "plunge": 200,
        "stepdown": 0.4,
        "stepover": 0.25,
    },
    {
        "number": 6,
        "name": "Chamfer 90deg 3.175",
        "kind": "chamfer",
        "diameter": 3.175,
        "tip_angle": 90.0,
        "tip_diameter": 0.2,
        "flutes": 2,
        "flute_length": 12.0,
        "overall_length": 38.0,
        "shank": 3.175,
        "rpm": 8000,
        "feed": 450,
        "plunge": 180,
        "stepdown": 0.5,
        "stepover": 0.4,
    },
]

DEBURR = {"tool": 6, "width": 0.3, "levels": "all"}


def find_cli(explicit: str | None) -> str:
    if explicit:
        return explicit
    candidates = [
        os.environ.get("SOLIDCRAFT_CLI", ""),
        "/Users/user/target-sc053/profiling/solidcraft-cli",
        "/Users/user/target-sc053/release/solidcraft-cli",
        "/Users/user/target-sc053/debug/solidcraft-cli",
        "target/profiling/solidcraft-cli",
        "target/release/solidcraft-cli",
        "target/debug/solidcraft-cli",
    ]
    for c in candidates:
        if c and pathlib.Path(c).is_file():
            return c
    raise FileNotFoundError("Could not locate solidcraft-cli; pass --cli PATH")


def run_cli(cli: str, steps: list[dict], timeout: int) -> tuple[list[dict], float, str]:
    t0 = time.monotonic()
    p = subprocess.run(
        ["caffeinate", "-dimsu", cli, "run", "--results", "-"],
        input=json.dumps(steps),
        text=True,
        capture_output=True,
        timeout=timeout,
    )
    dt = time.monotonic() - t0
    if p.returncode != 0:
        raise RuntimeError(f"solidcraft-cli rc={p.returncode} ({dt:.2f}s): {p.stderr.strip()[-600:]}")
    results = json.loads(p.stdout)
    return results, dt, p.stderr


def assert_no_safety_failures(name: str, verify: dict) -> dict:
    # Current CLI reports the swept-volume counts under "checked". Missing
    # counters must never turn an incompatible response into a safety pass.
    checked = verify.get("checked")
    if not isinstance(checked, dict):
        raise AssertionError(f"{name}: cam.verify did not report checked counters")
    keys = ("gouge_moves", "gouge_cells", "clearance_moves", "clearance_cells",
            "fixture_moves", "obstacle_moves", "below_table_moves")
    bad = {k: checked.get(k) for k in keys if type(checked.get(k)) is not int or checked[k] != 0}
    # Also refuse any conflicting top-level counts from an older bridge.
    bad.update({f"verify.{k}": verify[k] for k in (*keys, "gouges") if verify.get(k)})
    if bad:
        raise AssertionError(f"{name}: nonzero or missing cam.verify safety counts: {bad}")
    return {
        "verdict": verify.get("verdict"),
        "missed_cells": checked["missed_material_cells"],
        "missed_places": checked["missed_material_places"],
        "verify_ms": checked["ms"],
        "failures": verify.get("failures"),
        "warnings": verify.get("warnings"),
        "gouges": checked["gouge_moves"],
        "clr": checked["clearance_cells"],
        "fixtures": checked["fixture_moves"],
        "obs": checked["obstacle_moves"],
        "below_table": checked["below_table_moves"],
    }


def run_pw10_plug(cli: str, models_dir: pathlib.Path, timeout: int, fresh: bool = False) -> dict:
    name = "pw10-plug-fresh" if fresh else "pw10-plug"
    sc_path = models_dir / "pw10-plug-v9.sc"
    angles = [0, 180, 90, 270, 0]
    steps = [{"command": "doc.open", "params": {"path": str(sc_path)}}]
    if fresh:
        # Use only the physical tool rack from the saved reference. Import
        # the STEP independently, with no saved operations or cut geometry.
        with zipfile.ZipFile(sc_path) as archive:
            rack = json.loads(archive.read("document.json"))["cam"]["tools"]
        tools = [{**{k: v for k, v in t.items() if k not in ("cut", "material")}, **t["cut"]} for t in rack]
        steps = [
            {"command": "file.new", "params": {}},
            {"command": "file.insert_step", "params": {"path": str(models_dir / "pw10-plug.step")}},
            {"command": "solid.remove", "params": {"bodies": ["Plug potting"]}},
            {"command": "solid.move", "params": {"bodies": ["Plug body"], "angle": "75 deg",
                                                  "axis": [0, 0, 1], "origin": [0, 0, 0]}},
            {"command": "cam.job.create", "params": {
                "machine": "carvera_c1", "material": "cpvc", "tools": tools,
                "face": {"body": "Plug body", "index": 11}, "part_offset": [23.9, 0, 0],
                "rotary": {"shape": "rect", "length": 74, "width": 29, "height": 13,
                           "chuck_clearance": 45.1},
                "placements": [{"a_deg": a} for a in angles],
            }},
            {"command": "cam.plan", "params": {"scope": "part", "outline": {
                "skin_mm": 0, "tabs": {"count": 1, "width": 6, "height": 5.5},
            }}},
            {"command": "cam.job", "params": {}},
            {"command": "cam.plan.accept", "params": {}},
        ]
    with tempfile.TemporaryDirectory() as td:
        nc = pathlib.Path(td) / "pw10_reg.nc"
        steps.extend([
            {"command": "cam.job", "params": {}},
            {"command": "cam.verify", "params": {}},
            {"command": "cam.gcode.export", "params": {"path": str(nc)}},
        ])
        res, dt, _ = run_cli(cli, steps, timeout=timeout)
        ops = res[-3]["job"]["operations"]
        if fresh and (res[6]["job"]["operations"] or
                      [o["id"] for o in res[5]["ops"]] != [o["id"] for o in ops]):
            raise AssertionError("rotary preview and atomic accept disagree")
        counts = [sum(o["setup"] == side for o in ops) for side in "abcde"]
        if not all(counts) or sum(counts) != len(ops) or any(
                o["a_deg"] != angles["abcde".index(o["setup"])] for o in ops):
            raise AssertionError(f"{name}: wrong rotary sequence {counts}")
        if (ops[-1]["op"] != "contour" or ops[-1]["setup"] != "e"
                or not ops[-1].get("tabs") or ops[-1]["tabs"]["count"] != 1
                or ops[-1]["tabs"]["width"] != 6 or ops[-1]["tabs"]["height"] != 5.5):
            raise AssertionError(f"{name}: missing tabbed return")
        ver = res[-2]
        info = assert_no_safety_failures(name, ver)
        if (ver.get("verdict") != "OK" or ver.get("failures", 1) != 0 or info["missed_cells"] != 0
                or info["missed_places"] != 0 or ver["part_complete"] is not True
                or ver["unmachined_features"] or not ver["required_features"]
                or ver["required_setups"] != 5 or ver["planned_setups"] != 5):
            raise AssertionError(f"{name} verify failed: {info}")
        features = ver["required_features"]
        if ({f["side"] for f in features} != {f"A{a}°" for a in angles}
                or len({f["face"] for f in features}) != len(features)):
            raise AssertionError(f"{name}: missing or duplicated rotary face ownership")
        if fresh and (res[5]["part_complete"] is not True or res[5]["required_features"] != features
                      or res[5]["unmachined_features"] or res[5]["required_setups"] != 5):
            raise AssertionError("rotary preview and final coverage disagree")
        rb = res[-1]["readback"]
        if (rb.get("round_trip") is not True or rb.get("same_findings") is not True
                or rb.get("faults") != [] or type(rb.get("moves")) is not int or rb["moves"] <= 0):
            raise AssertionError(f"{name} readback failed: {rb}")
        sz = nc.stat().st_size
        if not fresh and (counts != [10, 36, 1, 1, 4] or sz != 959_693):
            raise AssertionError(f"saved rotary baseline changed: {counts}, {sz} bytes")
        return {"wall_s": round(dt, 2), "ops": len(ops), "slots": counts, "faces": len(features), "export_bytes": sz, **info}


def run_flat_case(
    name: str,
    cli: str,
    setup_steps: list[dict],
    job_params: dict,
    timeout: int,
    expect_deburr_min: int = 0,
    check_countersink_depth_gt: float | None = None,
    require_ok: bool = False,
    max_ops: int | None = None,
    max_clamp_warnings: int | None = None,
) -> dict:
    steps = (
        setup_steps
        + [
            {"command": "cam.job.create", "params": job_params},
            {"command": "cam.plan", "params": {"setup": 0, "deburr": DEBURR}},
            {"command": "cam.plan.accept", "params": {}},
            {"command": "cam.verify", "params": {}},
        ]
    )
    res, dt, _ = run_cli(cli, steps, timeout=timeout)
    plan = res[-3]
    ver = res[-1]
    ops = plan.get("ops", [])
    db_ops = [o for o in ops if o.get("kind") == "deburr"]
    if len(ops) == 0:
        raise AssertionError(f"{name}: cam.plan proposed 0 operations")
    if max_ops is not None and len(ops) > max_ops:
        raise AssertionError(f"{name}: expected <= {max_ops} ops, got {len(ops)}")
    if len(db_ops) < expect_deburr_min:
        raise AssertionError(f"{name}: expected >= {expect_deburr_min} auto-deburr ops, got {len(db_ops)}")
    if check_countersink_depth_gt is not None:
        cs = [o for o in ops if str(o.get("id", "")).endswith("-chamfer")]
        if not cs:
            raise AssertionError(f"{name}: expected countersink (-chamfer) operations")
        for o in cs:
            d = float(o.get("depth") or 0.0)
            if d <= check_countersink_depth_gt:
                raise AssertionError(
                    f"{name}: countersink {o.get('id')} depth={d:.3f} <= {check_countersink_depth_gt:.3f} (face-Z regression!)"
                )
    info = assert_no_safety_failures(name, ver)
    if require_ok and (ver.get("verdict") != "OK" or ver.get("failures", 1) != 0):
        raise AssertionError(f"{name}: expected verdict=OK with 0 failures, got {info}")
    if name == "facemill_dolfa_10":
        kinds = [(op["kind"], op["tool"]) for op in ops]
        required = [("rough3d", 1), ("rough3d", 2), ("waterline", 5), ("parallel", 5)]
        if not all(pair in kinds for pair in required):
            raise AssertionError(f"{name}: missing required 3D passes in {kinds}")
        if [pair for pair in kinds if pair in required] != required:
            raise AssertionError(f"{name}: finishing before bulk removal in {kinds}")
        if any(op.get("estimated") or not op.get("passes") for op in ops if op["kind"] in {"rough3d", "waterline", "parallel"}):
            raise AssertionError(f"{name}: missing measured 3D paths")
        info.update(kinds=kinds, t5_seconds=sum(op["est_seconds"] for op in ops if op["tool"] == 5),
                    moves=ver["checked"]["moves"])
        if (info["missed_cells"] > 50_000 or dt > 90 or info["verify_ms"] > 20_000
                or info["t5_seconds"] > 12_000):
            raise AssertionError(f"{name}: excessive residual or runtime ({dt:.2f}s): {info}")
    if max_clamp_warnings is not None:
        clamps = sum(1 for f in ver.get("findings", []) if f.get("kind") == "clamp")
        if clamps > max_clamp_warnings:
            raise AssertionError(f"{name}: expected <= {max_clamp_warnings} clamp warnings, got {clamps}")
    return {"wall_s": round(dt, 2), "ops": len(ops), "deburr": len(db_ops), **info}


def step_body_name(cli: str, step_path: pathlib.Path, timeout: int) -> str:
    res, _, _ = run_cli(
        cli,
        [
            {"command": "file.new", "params": {}},
            {"command": "file.insert_step", "params": {"path": str(step_path)}},
        ],
        timeout=min(timeout, 60),
    )
    bodies = res[-1].get("bodies") or []
    if not bodies:
        raise RuntimeError(f"No bodies imported from {step_path}")
    return bodies[0]


def run_hh_hts_05(cli: str, models_dir: pathlib.Path, timeout: int) -> dict:
    path = models_dir / "hh-hts-05.step"
    body = step_body_name(cli, path, timeout)
    # A flat-bottom lettering recess requires a small flat cutter, including
    # the web around the centre of the zero. The chamfer mill cuts the bevels.
    micro = dict(TOOLS[2], number=4, name="Lettering flat 0.10", diameter=0.10,
                 flute_length=0.4, stepdown=0.0125, stepover=0.035, feed=40, plunge=10)

    def step(command, **params):
        return {"command": command, "params": params}

    steps = [step("file.new"), step("file.insert_step", path=str(path)),
             step("select.set", items=[{"type": "body", "name": body}]),
             step("cam.job.create", machine="carvera_c1", material="aluminum_6061",
                  stock=[40, 28, 2], face_allowance=0, tools=TOOLS + [micro]),
             step("cam.plan", setup=0),
             step("cam.plan", scope="part", flip={"mode": "auto", "axis": "x"}),
             step("cam.plan.accept"), step("cam.verify", setup="a"), step("cam.verify")]
    with tempfile.TemporaryDirectory() as tmp:
        files = [pathlib.Path(tmp) / f"hh-{side}.nc" for side in "ab"]
        for side, dest in zip("ab", files):
            steps.append(step("cam.gcode.export", setup=side, path=str(dest)))
        steps.append(step("cam.setup.sheet"))
        results, dt, _ = run_cli(cli, steps, timeout)
        one, part, accepted, side_a, verify, *posts = results[4:-1]
        zero = results[-1]["sheet"]["second"]["zero"].lower()
        if "flip 180 degrees about x" not in zero or "re-zero" not in zero:
            raise AssertionError("missing Side B setup sheet instructions")
        for partial in [one, side_a]:
            if (partial.get("flip_required") is not True or partial.get("required_setups") != 2
                    or partial.get("part_complete") is not False or not partial["unmachined_features"]):
                raise AssertionError("single side reported as complete or missing flip warning")
        info = assert_no_safety_failures("hh-hts-05", verify)
        assert_no_safety_failures("hh-hts-05 A", side_a)
        features = verify["required_features"]
        if not (part["flip_required"] and part["required_setups"] == part["planned_setups"] == 2
                and part["hold"]["status"] == "held" and not part["hold"].get("first_unheld")
                and "setup a's cut stock" in part["stock_from"]):
            raise AssertionError("preview did not retain and turn the Side A stock")
        mouths = sorted((f["side"], round(f["diameter_mm"], 3), round(f["depth_mm"], 3))
                        for f in features if f["kind"] == "countersink")
        if mouths != [("SideA", 2.1, 0.25), ("SideA", 9.8, 0.2),
                      ("SideB", 4.0, 0.9), ("SideB", 4.0, 0.9)]:
            raise AssertionError(f"missing or duplicated conical features: {mouths}")
        bevels = sorted((f["side"], round(f["depth_mm"], 3)) for f in features
                        if f["kind"] == "perimeter_bevel")
        if bevels != [("SideA", 0.2), ("SideB", 0.2)]:
            raise AssertionError(f"incorrect perimeter bevels: {bevels}")
        glyphs = [f for f in features if f["kind"] == "shallow_recess" and f["side"] == "SideB"]
        if (len(glyphs) != 9 or sum(f["islands"] for f in glyphs) != 1
                or any(abs(f["depth_mm"] - 0.1) > 1e-5 for f in glyphs)):
            raise AssertionError(f"bad lettering floors: {glyphs}")
        if (verify["planned_setups"] != 2 or not verify["part_complete"] or verify["unmachined_features"]
                or verify["verdict"] != "OK" or verify["failures"]):
            raise AssertionError(f"incomplete bracket: {info}, {verify['unmachined_features']}")
        a, b = [[o for o in part["ops"] if o["setup"] == i] for i in (0, 1)]
        if (not a or not b or any(o["kind"] == "contour" for o in a)
                or sum(o["kind"] == "bore" for o in a) != 3
                or {o["face"] for o in b if o["kind"] == "pocket"} != {f["face"] for f in glyphs}
                or any(o["kind"] == "bore" for o in b) or b[-1]["kind"] != "contour"
                or len(accepted["accepted"]) != len(a) + len(b)):
            raise AssertionError("unexpected release, rejected operations or repeated through cut")
        for side, post, dest in zip("ab", posts, files):
            rb = post["readback"]
            if not (dest.stat().st_size and post["written"] and rb["round_trip"]
                    and rb["same_findings"] and not rb["faults"] and rb["moves"]):
                raise AssertionError(f"bad readback on {side}: {rb}")
        if ("flip 180 degrees about x" not in files[1].read_text().lower()
                or "flip 180 degrees about x" in files[0].read_text().lower()):
            raise AssertionError("missing flip instructions")
    return dict(wall_s=round(dt, 2), side_a=len(a), side_b=len(b), glyphs=len(glyphs),
                readback_moves=[p["readback"]["moves"] for p in posts], **info)


def run_model(name: str, cli: str, models_dir: pathlib.Path, timeout: int) -> dict:
    if name == "hh-hts-05":
        return run_hh_hts_05(cli, models_dir, timeout)
    if name == "pw10-plug-fresh":
        return run_pw10_plug(cli, models_dir, timeout, fresh=True)
    if name == "pw10-plug":
        return run_pw10_plug(cli, models_dir, timeout)
    if name == "cover-lid":
        return run_flat_case(
            name,
            cli,
            [
                {"command": "file.new", "params": {}},
                {"command": "file.insert_step", "params": {"path": str(models_dir / "cover-lid.step")}},
            ],
            {
                "machine": "carvera_c1",
                "material": "cpvc",
                "stock": [150.0, 150.0, 12.7],
                "face": {"body": "Cover lid", "index": 81},
                "tools": TOOLS,
            },
            timeout=timeout,
            expect_deburr_min=1,
            require_ok=True,
            check_countersink_depth_gt=5.0,
        )
    if name == "main-lid":
        return run_flat_case(
            name,
            cli,
            [
                {"command": "file.new", "params": {}},
                {"command": "file.insert_step", "params": {"path": str(models_dir / "main-lid.step")}},
                {"command": "select.set", "params": {"items": [{"type": "body", "name": "Main lid"}]}},
            ],
            {"machine": "carvera_c1", "material": "cpvc", "stock": [165.0, 165.0, 26.0], "tools": TOOLS},
            timeout=timeout,
            expect_deburr_min=1,
            require_ok=True,
        )
    if name == "adapter-ring":
        return run_flat_case(
            name,
            cli,
            [
                {"command": "file.new", "params": {}},
                {"command": "file.insert_step", "params": {"path": str(models_dir / "adapter-ring.step")}},
                {"command": "select.set", "params": {"items": [{"type": "body", "name": "Tank adapter ring"}]}},
            ],
            {"machine": "carvera_c1", "material": "cpvc", "stock": [215.0, 215.0, 16.0], "tools": TOOLS},
            timeout=timeout,
            expect_deburr_min=1,
            require_ok=True,
        )
    if name == "facemill_dolfa_10":
        return run_flat_case(
            name,
            cli,
            [
                {"command": "file.new", "params": {}},
                {"command": "file.insert_mesh", "params": {"path": str(models_dir / "facemill_dolfa_10.stl")}},
                {"command": "mesh.reduce", "params": {"body": "facemill_dolfa_10", "triangle_count": 45000}},
                {"command": "mesh.convert", "params": {"body": "facemill_dolfa_10 Reduced"}},
                {"command": "select.set", "params": {"items": [{"type": "body", "name": "facemill_dolfa_10 Reduced"}]}},
            ],
            {"machine": "carvera_c1", "material": "aluminum_6061", "stock": [190.0, 110.0, 38.0], "tools": TOOLS},
            timeout=timeout,
            max_ops=7,
            require_ok=True,
        )
    extra_specs = {
        "board-bracket": ("board-bracket.step", "aluminum_6061", dict(expect_deburr_min=1, require_ok=True)),
        "bearing-cap": ("bearing-cap.step", "aluminum_6061", dict(expect_deburr_min=1, require_ok=True)),
        "strip-nest": ("strip-nest.step", "cpvc", dict(expect_deburr_min=1, require_ok=True)),
        "head-nest": ("head-nest.step", "cpvc", dict(expect_deburr_min=1, require_ok=True)),
        "floating-housing": ("floating-housing.step", "cpvc", dict(expect_deburr_min=1, require_ok=True, max_ops=3)),
        "spindle": ("spindle.step", "aluminum_6061", dict(expect_deburr_min=1, require_ok=True, max_clamp_warnings=2)),
    }
    if name in extra_specs:
        fname, mat, kwargs = extra_specs[name]
        step_path = models_dir / fname
        body = step_body_name(cli, step_path, timeout)
        return run_flat_case(
            name,
            cli,
            [
                {"command": "file.new", "params": {}},
                {"command": "file.insert_step", "params": {"path": str(step_path)}},
                {"command": "select.set", "params": {"items": [{"type": "body", "name": body}]}},
            ],
            {"machine": "carvera_c1", "material": mat, "tools": TOOLS},
            timeout=timeout,
            **kwargs,
        )
    raise ValueError(f"Unknown model {name!r}; expected one of {MODELS_ORDER}")


def select_rotated(state_file: pathlib.Path, count: int) -> list[str]:
    idx = 0
    if state_file.exists():
        try:
            idx = int(json.loads(state_file.read_text()).get("next_index", 0)) % len(MODELS_ORDER)
        except Exception:
            idx = 0
    chosen = [MODELS_ORDER[(idx + k) % len(MODELS_ORDER)] for k in range(count)]
    next_idx = (idx + count) % len(MODELS_ORDER)
    state_file.parent.mkdir(parents=True, exist_ok=True)
    state_file.write_text(json.dumps({"next_index": next_idx, "last_run": chosen}, indent=2) + "\n")
    return chosen


def main() -> int:
    ap = argparse.ArgumentParser(description="Rotating real-world CAM regression harness")
    ap.add_argument("--all", action="store_true", help=f"Run all {len(MODELS_ORDER)} models sequentially")
    ap.add_argument("--model", action="append", choices=MODELS_ORDER, help="Run specific model(s)")
    ap.add_argument("--count", type=int, default=1, help="Number of models to run in rotation mode (default: 1)")
    ap.add_argument("--models-dir", default="/Users/user/cam-real-models", help="Directory containing real models")
    ap.add_argument("--state-file", default="/tmp/sc053_cam_model_rotation.json", help="Rotation cursor JSON file")
    ap.add_argument("--cli", default=None, help="Path to solidcraft-cli binary")
    ap.add_argument("--timeout", type=int, default=300, help="Per-model timeout in seconds (default: 300)")
    args = ap.parse_args()

    cli = find_cli(args.cli)
    models_dir = pathlib.Path(args.models_dir)
    if args.all:
        targets = list(MODELS_ORDER)
    elif args.model:
        targets = args.model
    else:
        targets = select_rotated(pathlib.Path(args.state_file), max(1, min(args.count, len(MODELS_ORDER))))

    print(f"CLI: {cli}")
    print(f"Models ({len(targets)}/{len(MODELS_ORDER)}): {', '.join(targets)}", flush=True)

    failed = 0
    for name in targets:
        print(f"\n--- [{name}] ---", flush=True)
        try:
            res = run_model(name, cli, models_dir, args.timeout)
            print(f"  PASS {name}: {json.dumps(res)}", flush=True)
        except Exception as e:
            failed += 1
            print(f"  FAIL {name}: {e}", flush=True)

    print(f"\nSummary: {len(targets) - failed}/{len(targets)} passed", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
