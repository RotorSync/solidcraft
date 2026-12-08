#!/usr/bin/env python3
"""Provenance gate for shipping SolidCraft.

Nothing is packed into an AppImage unless the tree is the tracked merge-forward
branch, its commit carries a recorded pass of **every gated test suite**, and
the working tree is clean enough that the binaries correspond to that commit.

The gated suites are named in `SUITES` below (CAM commands, the kernel lib).
Each suite's own counts -- passed / failed / ignored, the failure names, and
the names it is expected to fail -- are recorded per suite at the stamped head,
so the stamp says which suites ran and what each one did, not "ok".

A suite may carry a `known_red` list: tests that this tree knowingly fails.  The
list is data, it is printed on every refusal and stamped by name, and it is
strict in both directions -- a failure *not* on the list is red, and a listed
test that stops failing turns the gate red too (so the list cannot rot into a
permanent blind spot; delete the name and re-stamp).

Usage:
  release_gate.py check [--repo DIR]
  release_gate.py stamp --run            # run every gated suite, stamp, record counts
  release_gate.py stamp --from-log [NAME=]LOG --exit-code [NAME=]N
  release_gate.py pack [--repo DIR] [--build]

Every refusal says which condition failed; `check` is what the packaging script
calls first.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mfcommon as mf

ALLOW_DIRTY_PREFIXES = (
    "tools/merge-forward/",
)
# Host-side bookkeeping that lives at the tree root but is nobody's source: the
# debuginfo-reclaim pass drops a cutoff epoch here (see
# ~/.hermes/scripts/reclaim_stale_debuginfo.sh), and a recency marker is not a
# reason to refuse to pack a build.
ALLOW_DIRTY_EXACT = (
    ".profile-switch-cutoff",
)
STARTED = time.time()

BINARIES = ["solidcraft", "solidcraft-cli", "solvecraft-cli"]

# The six kernel tests that fail in this tree as of 7b9f5ebe2 on port/v0.44.1
# (blend / corner-g2 geometry).  They are pre-existing, not caused by any one
# card, and are being fixed under their own card.  Until they are fixed the gate
# still runs them (which proves they still fail) and names them here, in the
# stamp and in every refusal -- a tenth failure is red, and the day one of these
# goes green the gate refuses until the name is deleted from this list.
KERNEL_KNOWN_RED = (
    "blend::corner_tests::a_round_ending_in_an_earlier_round_matches_both_together",
    "blend_corner::tests::issue2422_vertical_after_separate_bottom_rounds",
    # v0.47 fixed the corner-through-a-middle-point variable radius; the name left the list.
    "corner_g2::tests::a_long_setback_keeps_the_g2_patch_inside_the_box",
    "corner_g2::tests::curvature_rounds_meet_at_a_g2_corner",
    "corner_g2::tests::the_box_corner_g2_patch_is_a_closed_solid_curvature_"
    "continuous_to_its_neighbours",
)


@dataclass(frozen=True)
class Suite:
    """One `cargo test` invocation the stamp must cover."""

    name: str
    args: tuple[str, ...]
    what: str = ""
    known_red: tuple[str, ...] = ()

    @property
    def command(self) -> list[str]:
        return ["cargo", *self.args]


SUITES = (
    Suite("cam", ("test", "-p", "solidcraft-engine", "--lib", "cmd::cam"),
          "engine CAM command layer"),
    Suite("kernel", ("test", "-p", "solidcraft-kernel", "--lib"),
          "solidcraft-kernel (geometry, features, blends)", KERNEL_KNOWN_RED),
)
SUITES_BY_NAME = {s.name: s for s in SUITES}
GREEN_VERDICTS = ("passed", "known_red")


def state(repo: Path) -> Path:
    return mf.state_dir(repo)


def stamp_path(repo: Path, commit: str) -> Path:
    return state(repo) / "stamps" / f"{commit}.json"


def dirty_paths(repo: Path) -> list[str]:
    out = mf.git(repo, "status", "--porcelain", "--untracked-files=all",
                 check=False).stdout
    bad = []
    for line in out.splitlines():
        path = line[3:].strip()
        if " -> " in path:
            path = path.split(" -> ", 1)[1]
        if not path:
            continue
        if any(path.startswith(p) for p in ALLOW_DIRTY_PREFIXES):
            continue
        if path in ALLOW_DIRTY_EXACT:
            continue
        if "/target/" in path or path.startswith("target/"):
            continue
        bad.append(path)
    return bad


def collect(refusal: list, name: str, ok: bool, detail):
    if not ok:
        refusal.append({"condition": name, "detail": detail})
    return ok


# --------------------------------------------------------------------------
# reading a suite's own log
# --------------------------------------------------------------------------

_COUNT_RE = re.compile(r"(\d+) (passed|failed|ignored|measured|filtered out)")
_FAILED_RE = re.compile(r"^---- (.+?) stdout ----")


def parse_log(text: str) -> tuple[dict, str]:
    """(counts of the last `test result:` line, that line verbatim)."""
    result_line = ""
    for line in reversed(text.splitlines()):
        if "test result:" in line:
            result_line = line.strip()
            break
    counts = {}
    if result_line:
        for num, key in _COUNT_RE.findall(result_line):
            counts[key.replace(" ", "_")] = int(num)
        counts["ok"] = "test result: ok." in result_line
    return counts, result_line


def failed_test_names(text: str) -> list[str]:
    """Test names libtest printed in its failures section, in run order."""
    seen, names = set(), []
    for line in text.splitlines():
        m = _FAILED_RE.match(line.strip())
        if m:
            name = m.group(1).strip()
            if name not in seen:
                seen.add(name)
                names.append(name)
    return names


def evaluate(text: str, exit_code: int, suite: Suite) -> dict:
    """One suite's verdict, with the counts and names behind it.

    Verdicts: `passed` (everything ran green), `known_red` (the only failures
    are exactly the tests this suite declares red), `known_red_resolved` (a
    declared-red test no longer fails -- the declaration is stale), `failed`.
    """
    counts, result_line = parse_log(text)
    failed = failed_test_names(text)
    expected = list(suite.known_red)
    unexpected = [n for n in failed if n not in expected]
    known_failed = [n for n in failed if n in expected]
    resolved = [n for n in expected if n not in known_failed]

    if not result_line or "failed" not in counts:
        verdict, why = "failed", "no `test result:` summary in the log"
    elif unexpected:
        verdict, why = "failed", f"{len(unexpected)} unexpected failing test(s)"
    elif failed and resolved:
        verdict, why = ("known_red_resolved",
                        f"{len(resolved)} declared-red test(s) no longer fail")
    elif failed:
        verdict, why = "known_red", f"{len(failed)} declared-red test(s) failed"
    elif resolved:
        verdict, why = ("known_red_resolved",
                        f"{len(resolved)} declared-red test(s) no longer fail")
    elif counts.get("failed"):
        verdict, why = "failed", f"{counts['failed']} failure(s) with no name"
    elif not counts.get("ok") or exit_code != 0:
        verdict, why = "failed", f"exit {exit_code}, summary not ok"
    else:
        verdict, why = "passed", "every test passed"

    return {
        "suite": suite.name,
        "what": suite.what,
        "command": suite.command,
        "exit_code": exit_code,
        "passed": counts.get("passed"),
        "failed": counts.get("failed"),
        "ignored": counts.get("ignored"),
        "filtered_out": counts.get("filtered_out"),
        "result_line": result_line,
        "verdict": verdict,
        "why": why,
        "known_red_declared": expected,
        "known_red_failed": known_failed,
        "known_red_now_passing": resolved,
        "unexpected_failures": unexpected,
        "failure_names": failed,
    }


def suite_detail(rec: dict | None, suite: Suite) -> str:
    """One line a refused packer can act on."""
    if not rec:
        return (f"stamp records no '{suite.name}' suite "
                f"({suite.what}); re-run release_gate.py stamp --run")
    bits = [f"{rec.get('verdict')} -- {rec.get('passed')} passed / "
            f"{rec.get('failed')} failed / {rec.get('ignored')} ignored"]
    if rec.get("unexpected_failures"):
        bits.append(f"unexpected failures: {rec['unexpected_failures']}")
    if rec.get("known_red_now_passing"):
        bits.append("declared-red now passing (delete from known_red): "
                    f"{rec['known_red_now_passing']}")
    if rec.get("verdict") == "known_red":
        bits.append(f"knowingly failing, named: {rec.get('known_red_failed')}")
    if not rec.get("result_line"):
        bits.append(f"log has no test result line ({rec.get('log')})")
    return f"{suite.name}: " + "; ".join(bits)


def check(repo: Path, *, want_json: bool = True) -> tuple[int, dict]:
    cfg = mf.load_config(repo)
    branch = mf.git(repo, "symbolic-ref", "--short", "HEAD",
                    check=False).stdout.strip()
    head = mf.rev(repo, "HEAD")
    last = cfg.get("last_success") or {}
    sp = stamp_path(repo, head)
    stamp = {}
    if sp.exists():
        try:
            stamp = json.loads(sp.read_text())
        except json.JSONDecodeError:
            stamp = {}

    refusal: list[dict] = []
    collect(refusal, "tracked_branch_checked_out", branch == cfg["tracked_branch"],
            f"HEAD is on {branch or '(detached)'}, tracked branch is "
            f"{cfg['tracked_branch']}")
    collect(refusal, "contains_tracked_tag",
            mf.is_ancestor(repo, cfg["target_commit"], head),
            f"{cfg['target_tag']} ({cfg['target_commit'][:9]}) is not an "
            f"ancestor of HEAD ({head[:9]})")
    if last.get("merge_commit"):
        collect(refusal, "descends_from_last_merge_forward",
                mf.is_ancestor(repo, last["merge_commit"], head),
                f"last successful merge-forward {last['merge_commit'][:9]} is "
                f"not an ancestor of HEAD")
    else:
        collect(refusal, "has_merge_forward_record", False,
                "target.json has no last_success.merge_commit")

    if stamp:
        collect(refusal, "stamp_is_for_head", stamp.get("commit") == head,
                f"stamp is for {str(stamp.get('commit'))[:9]}, HEAD is "
                f"{head[:9]}")
        wanted = sorted(s.name for s in SUITES)
        stamped = sorted((stamp.get("suites") or {}).keys())
        collect(refusal, "stamp_covers_current_suites", stamped == wanted,
                f"stamp covers {stamped or 'no suites'}, the gate now demands "
                f"{wanted}; re-run release_gate.py stamp --run")
    for suite in SUITES:
        if not stamp:
            collect(refusal, f"suite_{suite.name}_green", False,
                    f"no stamp at {sp}; run release_gate.py stamp --run")
            continue
        rec = (stamp.get("suites") or {}).get(suite.name)
        ok = bool(rec) and rec.get("verdict") in GREEN_VERDICTS \
            and not rec.get("unexpected_failures")
        collect(refusal, f"suite_{suite.name}_green", ok, suite_detail(rec, suite))

    dirty = dirty_paths(repo)
    collect(refusal, "tree_clean_enough", not dirty,
            f"{len(dirty)} source path(s) modified since the commit: "
            f"{dirty[:12]}")

    suites = {name: {k: rec.get(k) for k in
                     ("verdict", "passed", "failed", "ignored",
                      "known_red_failed", "known_red_now_passing",
                      "unexpected_failures", "result_line")}
              for name, rec in (stamp.get("suites") or {}).items()}
    result = {
        "ok": not refusal,
        "head": head,
        "branch": branch,
        "tracked_tag": cfg["target_tag"],
        "target_commit": cfg["target_commit"],
        "last_success_merge": last.get("merge_commit"),
        "stamp": str(sp) if stamp else None,
        "suites": suites,
        "refusals": refusal,
        "drift": mf.drift(repo, cfg),
    }
    if want_json:
        print(json.dumps(result, indent=2))
    return (0 if result["ok"] else 1), result


def cmd_check(args) -> int:
    repo = mf.find_tree(args.repo)
    code, _ = check(repo)
    if code:
        print("release_gate: REFUSED -- see refusals above", file=sys.stderr)
    else:
        print("release_gate: provenance OK", file=sys.stderr)
    return code


# --------------------------------------------------------------------------
# stamping
# --------------------------------------------------------------------------

def heavy_prefix() -> list[str]:
    heavy = Path("/home/austin/.hermes/scripts/heavy.sh")
    if heavy.exists() and os.access(heavy, os.X_OK):
        return [str(heavy)]
    return []


def suite_env() -> dict:
    env = dict(os.environ)
    env.setdefault("HEAVY_MEM_HIGH", "13G")
    env.setdefault("CARGO_INCREMENTAL", "0")
    env.setdefault("CARGO_PROFILE_TEST_DEBUG", "0")
    return env


class StampAborted(RuntimeError):
    """A suite could not be run at all -- the build gate was busy or refused --
    so nothing is stamped.  A busy machine is not a red suite, and a stamp that
    said "kernel failed" because someone else held the build lock would be a lie
    that costs an afternoon of hunting a geometry bug."""


# heavy.sh's own refusals, straight from its stderr.
ABORT_MARKERS = ("build-gate: BUSY", "build-gate: REFUSED")


def abort_marker(text: str) -> str | None:
    """The build-gate line that says the suite never started, if any."""
    for line in text.splitlines():
        if any(marker in line for marker in ABORT_MARKERS):
            return line.strip()
    return None


def run_suite(repo: Path, suite: Suite, head: str) -> dict:
    log_path = state(repo) / "logs" / f"{suite.name}-{head[:12]}.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    cmd = [*heavy_prefix(), *suite.command]
    with log_path.open("w") as fh:
        fh.write(f"# {mf.iso()} $ cd {repo} && {' '.join(cmd)}\n")
        fh.write(f"# suite: {suite.name} -- {suite.what}\n")
        if suite.known_red:
            fh.write(f"# known-red ({len(suite.known_red)}):\n")
            for name in suite.known_red:
                fh.write(f"#   {name}\n")
        fh.flush()
        t0 = time.time()
        proc = subprocess.run(cmd, cwd=str(repo), env=suite_env(), text=True,
                              stdout=fh, stderr=subprocess.STDOUT)
        elapsed = round(time.time() - t0)
    text = log_path.read_text(errors="replace")
    marker = abort_marker(text)
    if marker:
        raise StampAborted(f"suite '{suite.name}' never ran: {marker} "
                           f"({log_path})")
    rec = evaluate(text, proc.returncode, suite)
    rec["elapsed_seconds"] = elapsed
    rec["log"] = str(log_path)
    return rec


def cmd_stamp(args) -> int:
    repo = mf.find_tree(args.repo)
    head = mf.rev(repo, "HEAD")
    records: dict[str, dict] = {}
    total = 0

    if args.run:
        try:
            for suite in SUITES:
                print(f"release_gate: running suite '{suite.name}' "
                      f"({suite.what}) -- {' '.join(suite.command)}",
                      file=sys.stderr)
                rec = run_suite(repo, suite, head)
                total += rec.get("elapsed_seconds") or 0
                print(f"release_gate: '{suite.name}' -> {rec['verdict']}"
                      f" ({rec.get('passed')} passed / {rec.get('failed')} "
                      f"failed / {rec.get('ignored')} ignored, "
                      f"{rec['elapsed_seconds']}s)", file=sys.stderr)
                records[suite.name] = rec
        except StampAborted as exc:
            mf.die(f"stamp aborted, nothing written: {exc}", 3)
    else:
        if not args.from_log:
            mf.die("stamp needs --run or --from-log LOG")
        logs = {}
        for token in args.from_log:
            name, _, path = token.partition("=")
            if not path:
                name, path = "cam", token          # legacy single-log form
            if name not in SUITES_BY_NAME:
                mf.die(f"--from-log names unknown suite '{name}'; "
                       f"known: {sorted(SUITES_BY_NAME)}")
            src = Path(path)
            if not src.is_file():
                mf.die(f"log not found: {src}")
            dest = state(repo) / "logs" / f"{name}-{head[:12]}.log"
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dest)
            logs[name] = dest
        codes = {}
        for token in (args.exit_code or []):
            name, _, val = token.partition("=")
            if not val:
                name, val = "*", token
            try:
                codes[name] = int(val)
            except ValueError:
                mf.die(f"--exit-code wants [NAME=]N, got '{token}'")
        command = args.command or ""
        for suite in SUITES:
            log = logs.get(suite.name)
            if not log:
                records[suite.name] = {
                    "suite": suite.name, "what": suite.what,
                    "command": suite.command, "exit_code": None,
                    "passed": None, "failed": None, "ignored": None,
                    "filtered_out": None, "result_line": "",
                    "verdict": "failed",
                    "why": "no --from-log supplied for this suite",
                    "known_red_declared": list(suite.known_red),
                    "known_red_failed": [], "known_red_now_passing": [],
                    "unexpected_failures": [], "failure_names": [],
                    "elapsed_seconds": -1, "log": None,
                }
                continue
            exit_code = codes.get(suite.name, codes.get("*", 1))
            rec = evaluate(log.read_text(errors="replace"), exit_code, suite)
            rec["elapsed_seconds"] = -1
            rec["log"] = str(log)
            if command:
                rec["command_note"] = command
            records[suite.name] = rec

    all_green = all(r["verdict"] in GREEN_VERDICTS
                    and not r["unexpected_failures"]
                    for r in records.values())
    record = {
        "commit": head,
        "branch": mf.git(repo, "symbolic-ref", "--short", "HEAD",
                         check=False).stdout.strip(),
        "tracked_tag": mf.load_config(repo)["target_tag"],
        "command": "; ".join(f"{r['suite']}: {' '.join(r['command'])}"
                             for r in records.values()),
        "passed": bool(all_green),
        "suites": records,
        "known_red": {name: r["known_red_declared"]
                      for name, r in records.items() if r["known_red_declared"]},
        "elapsed_seconds": total,
        "recorded_at": mf.iso(),
    }
    path = stamp_path(repo, head)
    mf.write_atomic(path, json.dumps(record, indent=2) + "\n")
    print(json.dumps(record, indent=2))
    return 0 if all_green else 1


# --------------------------------------------------------------------------
# packing (dated path, previous build always preserved)
# --------------------------------------------------------------------------

def cmd_pack(args) -> int:
    repo = mf.find_tree(args.repo)
    code, result = check(repo)
    if code:
        print("release_gate: refusing to pack -- provenance gate failed",
              file=sys.stderr)
        return code
    head = mf.rev(repo, "HEAD")
    apps = mf.applications_dir()

    if args.build:
        argv = [*heavy_prefix(), "cargo", "build", "-p", "solidcraft",
                "-p", "solidcraft-cli"]
        print(f"release_gate: building {head[:9]} -- {' '.join(argv)}",
              file=sys.stderr)
        proc = subprocess.run(argv, cwd=str(repo),
                              env={**os.environ, "HEAVY_MEM_HIGH": "13G"})
        if proc.returncode != 0:
            mf.die(f"build failed (exit {proc.returncode}); nothing packed", 4)

    target_dir = Path(os.environ.get("CARGO_TARGET_DIR",
                                     str(repo / "target"))) / "debug"
    ws = Path(os.environ.get("SOLIDCRAFT_PACK_WORKSPACE",
                             "/mnt/volume/sc-pack"))
    out = ws / "out"
    rel = ws / "release"
    for d in (rel, out):
        d.mkdir(parents=True, exist_ok=True)
    for b in BINARIES:
        src = target_dir / b
        if not src.is_file():
            mf.die(f"missing binary {src}; build the tree first", 4)
        shutil.copyfile(src, rel / b)
        os.chmod(rel / b, 0o755)
    subprocess.run(["strip", "--strip-unneeded", *[str(rel / b)
                                                   for b in BINARIES]],
                   check=False)

    before = mf.appimage_inventory(-1)
    pretty = (str(apps / f"SolidCraft-{time.strftime('%Y-%m-%d-%H%M')}"
                  f"-{head[:9]}.AppImage"))
    dest = Path(pretty)
    if dest.exists():
        mf.die(f"refusing to overwrite an existing AppImage: {dest}", 4)
    env = dict(os.environ, CARGO_TARGET_DIR=str(ws), DIST=str(out),
               SOLIDCRAFT_NO_DESKTOP_INTEGRATION="1")
    proc = subprocess.run(
        ["./packaging/linux/package.sh", "--skip-build", "--formats",
         "appimage"], cwd=str(repo), env=env, text=True,
        capture_output=True, timeout=3600)
    if proc.returncode != 0:
        mf.die(f"package.sh failed ({proc.returncode}): "
               f"{proc.stderr.strip()[-800:]}", 4)
    produced = sorted(out.glob("*.AppImage"))
    if not produced:
        mf.die("package.sh produced no AppImage", 4)
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(produced[0], dest)          # never replaces a path in use
    after = mf.appimage_inventory(-1)
    manifest = {
        "commit": head,
        "tracked_tag": result["tracked_tag"],
        "stamp": result["stamp"],
        "suites": result["suites"],
        "packed_at": mf.iso(),
        "appimage": str(dest),
        "sha256": mf.sha256_file(dest),
        "size": dest.stat().st_size,
        "previous_builds_untouched":
            mf.compare_fingerprints({"appimages": before},
                                    {"appimages": after})[
                "installed_builds_unchanged"],
        "packager_output_tail": proc.stdout.strip().splitlines()[-4:],
    }
    manifest_path = state(repo) / "builds" / f"{head[:12]}.json"
    mf.write_atomic(manifest_path, json.dumps(manifest, indent=2) + "\n")
    print(json.dumps({**manifest, "manifest": str(manifest_path)}, indent=2))
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("check")
    p.add_argument("--repo")
    p.set_defaults(func=cmd_check)
    p = sub.add_parser("stamp")
    p.add_argument("--repo")
    p.add_argument("--run", action="store_true")
    p.add_argument("--from-log", action="append", default=[],
                   metavar="[NAME=]LOG")
    p.add_argument("--exit-code", action="append", default=[],
                   metavar="[NAME=]N")
    p.add_argument("--command", default="")
    p.set_defaults(func=cmd_stamp)
    p = sub.add_parser("pack")
    p.add_argument("--repo")
    p.add_argument("--build", action="store_true")
    p.set_defaults(func=cmd_pack)
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
