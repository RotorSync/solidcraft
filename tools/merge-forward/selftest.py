#!/usr/bin/env python3
"""Self-test for the merge-forward mechanism.

Every case builds a throwaway git repository and drives the real tools against
it, so what is proved here is the behaviour, not a mock of it.  Cases:

  1 clean attempt         -- reports 0 conflicts, changes nothing
  2 conflicted attempt    -- reports the exact file set, changes nothing
  3 killed mid-merge      -- branch/worktrees intact; next run cleans debris
  4 missing candidate tag -- refuses (exit 2) without touching anything
  5 drift                 -- commit and minor-version distance are real counts
  6 card threshold        -- below => no card, at/above => card command issued
  7 release gate          -- refuses without a stamp, passes with one, refuses
                             a stamp for another commit or a dirty tree, and
                             refuses a legacy stamp that records only the CAM
                             suite (no per-suite blob)
  8 release gate suites   -- the kernel suite is gated like the CAM suite: a
                             declared-red test still failing is recorded by
                             name and tolerated, an extra failure is red, a
                             declared-red test that now passes is red, and a
                             stamped head whose kernel suite is red is refused
                             by `check` and by `pack`
  9 deliberate advance    -- refuses a tag that is not an ancestor; records one
                             that is

Run: python3 selftest.py [-v]
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import mfcommon as mf                                   # noqa: E402
import merge_forward as mfm                             # noqa: E402
import release_gate as rg                               # noqa: E402

PY = sys.executable
CASES: list[tuple[str, bool, str]] = []


def record(name: str, ok: bool, detail: str = "") -> None:
    CASES.append((name, ok, detail))
    mark = "PASS" if ok else "FAIL"
    print(f"[{mark}] {name}" + (f" -- {detail}" if detail and not ok else ""))


def sh(cwd: Path, *args, check=True) -> subprocess.CompletedProcess:
    return subprocess.run(list(args), cwd=str(cwd), text=True,
                          capture_output=True,
                          env={**os.environ, "GIT_AUTHOR_NAME": "selftest",
                               "GIT_AUTHOR_EMAIL": "selftest@example.invalid",
                               "GIT_COMMITTER_NAME": "selftest",
                               "GIT_COMMITTER_EMAIL": "selftest@example.invalid",
                               "GIT_CONFIG_GLOBAL": "/dev/null"},
                          check=check)


def write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def commit(repo: Path, msg: str) -> str:
    sh(repo, "git", "add", "-A")
    sh(repo, "git", "commit", "-q", "-m", msg)
    return sh(repo, "git", "rev-parse", "HEAD").stdout.strip()


def build_fixture(root: Path) -> dict:
    repo = root / "repo"
    repo.mkdir(parents=True)
    sh(repo, "git", "init", "-q", "-b", "master")
    sh(repo, "git", "config", "user.email", "selftest@example.invalid")
    sh(repo, "git", "config", "user.name", "selftest")
    write(repo / "f1.txt", "base one\nalpha\nbeta\ngamma\n")
    write(repo / "f2.txt", "base two\n")
    write(repo / "f3.txt", "base three\n")
    c0 = commit(repo, "base")
    sh(repo, "git", "tag", "v0.1.0")

    sh(repo, "git", "checkout", "-q", "-b", "feature")
    write(repo / "f1.txt", "base one\nalpha-OURS\nbeta\ngamma\n")
    write(repo / "only-ours.txt", "our layer\n")
    c_ours = commit(repo, "our modification to f1")

    sh(repo, "git", "checkout", "-q", "master")
    write(repo / "f1.txt", "base one\nalpha-UPSTREAM\nbeta\ngamma\n")
    c_conflict = commit(repo, "upstream changes f1")
    sh(repo, "git", "tag", "v0.2.0")

    sh(repo, "git", "checkout", "-q", "-b", "cleanlane", c0)
    write(repo / "f3.txt", "base three\nupstream clean addition\n")
    commit(repo, "upstream changes f3 only")
    sh(repo, "git", "tag", "v0.1.5")

    # a tag that does NOT descend from the tracked base, for the advance refusal
    sh(repo, "git", "checkout", "-q", "--orphan", "elsewhere")
    write(repo / "other.txt", "unrelated\n")
    commit(repo, "unrelated root")
    sh(repo, "git", "tag", "v9.0.0")

    sh(repo, "git", "checkout", "-q", "feature")
    landing = sh(repo, "git", "rev-parse", "HEAD").stdout.strip()
    return {"repo": repo, "c0": c0, "ours": c_ours, "conflict": c_conflict,
            "landing": landing, "feature": "feature"}


def tool_env(root: Path) -> dict:
    return {**os.environ,
            "SOLIDCRAFT_MERGE_FORWARD_TREE": "",
            "SOLIDCRAFT_MERGE_FORWARD_RUNROOT": str(root / "runs"),
            "SOLIDCRAFT_APPLICATIONS_DIR": str(root / "apps"),
            "MF_SELFTEST": "1"}


def tool_json(proc) -> dict:
    text = (proc.stdout or "").strip()
    try:
        return json.loads(text) if text else {}
    except json.JSONDecodeError:
        start = text.find("{")
        try:
            return json.loads(text[start:])
        except Exception:                                # noqa: BLE001
            return {}


def libtest_log(passed: int, failed=(), ignored: int = 460,
                filtered: int = 4500, seconds: float = 391.7) -> str:
    """A libtest-shaped log, so the gate parses it the way it parses cargo's."""
    failed = list(failed)
    ran = passed + len(failed) + ignored + filtered
    lines = [f"running {ran} tests"]
    if failed:
        lines += ["", "failures:", ""]
        for name in failed:
            lines += [f"---- {name} stdout ----", "",
                      "thread 'main' panicked at src/blend/mod.rs:1:1:",
                      "assertion failed: (left == right)", ""]
        lines += ["", "failures:", ""] + [f"    {n}" for n in failed] + [""]
    verdict = "FAILED" if failed else "ok"
    lines.append(f"test result: {verdict}. {passed} passed; {len(failed)} failed; "
                 f"{ignored} ignored; 0 measured; {filtered} filtered out; "
                 f"finished in {seconds}s")
    return "\n".join(lines) + "\n"


def run_case(root: Path, name: str, fn) -> None:
    try:
        fn()
    except AssertionError as exc:
        record(name, False, str(exc) or "assertion failed without a message")
    except Exception as exc:                             # noqa: BLE001
        record(name, False, f"{type(exc).__name__}: {exc}")
    else:
        record(name, True)


def main() -> int:
    # The fixture (and the detached worktrees merge_forward adds under it) wants
    # a few GiB free; /mnt/volume is the default because that is where the real
    # run root lives, but it can be full while / has room -- MF_SELFTEST_BASE
    # points the cases somewhere else, e.g. at a scratch dir on `/`.
    wanted = Path(os.environ.get("MF_SELFTEST_BASE") or "/mnt/volume")
    base_dir = wanted if wanted.is_dir() else Path(tempfile.gettempdir())
    base = Path(tempfile.mkdtemp(prefix="mf-selftest-", dir=str(base_dir)))
    verbose = "-v" in sys.argv
    fx = build_fixture(base)
    repo = fx["repo"]
    init = subprocess.run(
        [PY, str(HERE / "merge_forward.py"), "init", "--repo", str(repo),
         "--branch", "feature", "--tag", "v0.1.0"],
        cwd=str(HERE), text=True, capture_output=True, env=tool_env(base))
    if init.returncode != 0:
        record("init the fixture target", False, init.stderr[-800:])
        return 1
    record("init the fixture target", True)
    cfg = mf.load_config(repo)

    def attempt(args, env_extra=None):
        return subprocess.run(
            [PY, str(HERE / "merge_forward.py"), "attempt", "--repo",
             str(repo), *args],
            cwd=str(HERE), text=True, capture_output=True,
            env={**tool_env(base), **(env_extra or {})}, timeout=600)

    def state():
        return {
            "tip": mf.rev(repo, cfg["tracked_branch"]),
            "heads": mf.git(repo, "worktree", "list", "--porcelain").stdout,
        }

    # ---- 1 clean attempt ---------------------------------------------------
    def case_clean():
        before = state()
        proc = attempt(["--to", "v0.1.5", "--no-card"])
        assert proc.returncode == 0, proc.stderr[-1500:]
        body = tool_json(proc)
        assert body.get("conflicts") == 0, body
        assert body.get("clean") is True, body
        assert body["verification"]["safe"] is True, body["verification"]
        assert state()["tip"] == before["tip"], "branch tip moved!"
        assert state()["heads"] == before["heads"], "worktree set changed"
        rec = Path(body["record"])
        assert rec.is_file(), f"no attempt record at {rec}"
    run_case(base, "clean attempt reports 0 conflicts and changes nothing",
             case_clean)

    # ---- 2 conflicted attempt ---------------------------------------------
    def case_conflict():
        before = state()
        proc = attempt(["--to", "v0.2.0", "--no-card"])
        assert proc.returncode == 0, proc.stderr[-1500:]
        body = tool_json(proc)
        assert body.get("conflicts") == 1, body.get("conflict_files")
        assert body["conflict_files"] == ["f1.txt"], body["conflict_files"]
        assert body["verification"]["safe"] is True, body["verification"]
        assert state()["tip"] == before["tip"], "branch tip moved!"
        leftovers = list((base / "runs" / "runs").glob("*"))
        assert not leftovers, f"throwaway worktrees left behind: {leftovers}"
    run_case(base, "conflicted attempt lists the file and damages nothing",
             case_conflict)

    # ---- 3 killed mid-merge ------------------------------------------------
    def case_crash():
        before = state()
        proc = attempt(["--to", "v0.2.0", "--no-card"],
                       {"MF_FAULT_INJECT": "after-merge-start"})
        assert proc.returncode == 79, \
            f"unexpected exit {proc.returncode}: {proc.stderr[-500:]}"
        assert state()["tip"] == before["tip"], "branch moved after a kill"
        # next run must clear the dead worktree and still succeed
        proc2 = attempt(["--to", "v0.1.5", "--no-card"])
        assert proc2.returncode == 0, proc2.stderr[-1500:]
        body = tool_json(proc2)
        assert body.get("cleaned_stale_runs"), \
            "the interrupted run was not cleaned up on the next launch"
        leftovers = list((base / "runs" / "runs").glob("*"))
        assert not leftovers, f"debris survived: {leftovers}"
        assert state()["tip"] == before["tip"], "branch moved during recovery"
    run_case(base, "killed mid-merge leaves the branch intact and is reaped",
             case_crash)

    # ---- 4 missing tag ----------------------------------------------------
    def case_missing():
        proc = attempt(["--to", "v99.99.99", "--no-card"])
        assert proc.returncode == 2, f"exit {proc.returncode}"
        assert "not present" in proc.stderr, proc.stderr[-300:]
    run_case(base, "unknown candidate tag refuses with exit 2", case_missing)

    def case_precondition_unborn():
        proc = attempt(["--to", "v9.9.9-does-not-exist", "--no-card"])
        assert proc.returncode == 2
    run_case(base, "a tag that only looks like a version still refuses",
             case_precondition_unborn)

    # ---- 5 drift ----------------------------------------------------------
    def case_drift():
        d = mf.drift(repo, mf.load_config(repo))
        behind = mf.commit_count(repo, cfg["target_commit"],
                                 d["newest_commit"])
        assert d["commits_behind"] == behind, (d, behind)
        assert d["newest_tag"] == "v0.2.0", d["newest_tag"]
        assert d["minor_versions_behind"] == 1, d["minor_versions_behind"]
        status = (mf.state_dir(repo) / "STATUS.md").read_text()
        assert "DRIFT" in status and str(behind) in status
    run_case(base, "drift counts commits and minor versions from git",
             case_drift)

    # ---- 6 card threshold --------------------------------------------------
    def case_threshold():
        cfg2 = json.loads(json.dumps(mf.load_config(repo)))
        threshold = max(int(cfg2.get("card_threshold_conflicts") or 8), 8)
        issued = []
        real_run = mfm.subprocess.run

        class FakeProc:
            returncode = 0
            stdout = '{"id": "t_fake"}'
            stderr = ""

        def fake_run(argv, **kw):
            issued.append(list(argv))
            return FakeProc()

        old_bin = mfm.hermes_binary
        mfm.hermes_binary = lambda: "hermes"
        mfm.subprocess.run = fake_run
        try:
            small = {"conflicts": threshold - 1, "conflict_files": ["x"],
                     "candidate_tag": "v0.2.0", "date": mf.iso(),
                     "drift": {}, "branch_tip_before": "0" * 9}
            assert mfm.maybe_open_cards(repo, cfg2, small) == [], \
                "a card was opened below the threshold"
            big = dict(small, conflicts=threshold,
                       conflict_files=[f"f{i}.txt" for i in range(threshold)])
            cards = mfm.maybe_open_cards(repo, cfg2, big)
            assert cards and issued, "no card command issued at the threshold"
            assert any("--idempotency-key" in a for a in issued[0]), issued[0]
        finally:
            mfm.subprocess.run = real_run
            mfm.hermes_binary = old_bin
    run_case(base, "card opens only at the recorded conflict threshold",
             case_threshold)

    # ---- 7 release gate ----------------------------------------------------
    def gate(*args):
        return subprocess.run(
            [PY, str(HERE / "release_gate.py"), *args, "--repo", str(repo)],
            cwd=str(HERE), text=True, capture_output=True,
            env=tool_env(base), timeout=300)

    def case_gate():
        proc = gate("check")
        assert proc.returncode != 0, "gate passed with no CAM stamp at all"
        body = tool_json(proc)
        conds = [r["condition"] for r in body.get("refusals", [])]
        assert "suite_kernel_green" in conds, \
            f"a stamp-less gate never demanded the kernel suite: {conds}"

        cam_log = base / "fake-cam.log"
        cam_passed = 967
        cam_log.write_text(libtest_log(cam_passed, (), 4912))
        ker_log = base / "fake-kernel.log"
        ker_log.write_text(libtest_log(len(rg.KERNEL_KNOWN_RED) + 962,
                                       rg.KERNEL_KNOWN_RED, 4878))
        stamp = gate("stamp",
                     "--from-log", f"cam={cam_log}",
                     "--from-log", f"kernel={ker_log}",
                     "--exit-code", "cam=0", "--exit-code", "kernel=101",
                     "--command", "selftest")
        assert stamp.returncode == 0, stamp.stdout + stamp.stderr
        rec = tool_json(stamp)
        assert rec["suites"]["cam"]["verdict"] == "passed", rec["suites"]["cam"]
        assert rec["suites"]["cam"]["passed"] == cam_passed, rec["suites"]["cam"]
        kern = rec["suites"]["kernel"]
        assert kern["verdict"] == "known_red", kern
        assert kern["known_red_failed"] == list(rg.KERNEL_KNOWN_RED), kern
        assert kern["unexpected_failures"] == [], kern
        assert kern["failed"] == len(rg.KERNEL_KNOWN_RED), kern
        assert rec["known_red"]["kernel"] == list(rg.KERNEL_KNOWN_RED), rec

        ok = gate("check")
        assert ok.returncode == 0, ok.stdout + ok.stderr
        body = tool_json(ok)
        assert body["suites"]["kernel"]["verdict"] == "known_red", body["suites"]

        # a stamp naming a different commit must not count
        sp = rg.stamp_path(repo, mf.rev(repo, "HEAD"))
        good = json.loads(sp.read_text())
        bad = dict(good, commit=mf.rev(repo, "v0.2.0"))
        sp.write_text(json.dumps(bad))
        assert gate("check").returncode != 0, "a foreign stamp passed the gate"
        # a stamp that simply drops a suite is refused too: "was not run" is not
        # "passed"
        partial = json.loads(json.dumps(good))
        del partial["suites"]["kernel"]
        sp.write_text(json.dumps(partial))
        part = gate("check")
        assert part.returncode != 0, "a stamp that dropped the kernel suite passed"
        conds = [r["condition"] for r in tool_json(part)["refusals"]]
        assert "stamp_covers_current_suites" in conds, conds
        # a legacy stamp (single flat cam_passed, no per-suite blob) is refused:
        # it cannot say the kernel suite was ever run at this head
        legacy = {"commit": mf.rev(repo, "HEAD"), "exit_code": 0,
                  "cam_passed": True, "passed_line": "test result: ok. 739 passed"}
        sp.write_text(json.dumps(legacy))
        leg = gate("check")
        assert leg.returncode != 0, "a pre-kernel stamp still passed the gate"
        conds = [r["condition"] for r in tool_json(leg)["refusals"]]
        assert "suite_kernel_green" in conds, conds
        sp.write_text(json.dumps(good))
        # dirty source must refuse
        (repo / "crates").mkdir(exist_ok=True)
        (repo / "crates" / "dirty.rs").write_text("fn x() {}\n")
        assert gate("check").returncode != 0, "dirty tree passed the gate"
        (repo / "crates" / "dirty.rs").unlink()
        (repo / "crates").rmdir()
        assert gate("check").returncode == 0, "clean tree refused"
    run_case(base, "release gate: no stamp refuses, per-suite stamp passes, "
                   "foreign/legacy stamp and dirty tree refuse", case_gate)

    # ---- 8 release gate: the kernel suite decides ---------------------------
    def stamp_suites(cam_text: str, ker_text: str, cam_exit=0, ker_exit=101):
        cam_log = base / "case8-cam.log"
        cam_log.write_text(cam_text)
        ker_log = base / "case8-kernel.log"
        ker_log.write_text(ker_text)
        return gate("stamp",
                    "--from-log", f"cam={cam_log}",
                    "--from-log", f"kernel={ker_log}",
                    "--exit-code", f"cam={cam_exit}",
                    "--exit-code", f"kernel={ker_exit}",
                    "--command", "selftest")

    def case_gate_suites():
        head = mf.rev(repo, "HEAD")
        sp = rg.stamp_path(repo, head)
        cam_green = libtest_log(635, (), 4360)
        ker_green = libtest_log(964, (), 9384)
        # a build machine that is busy is not a red suite: heavy.sh's own refusal
        # must abort the stamp, never be scored as test failures
        assert rg.abort_marker(
            "build-gate: BUSY - another build holds the lock:\n"
            "  pid=1 since=now pwd=/x cmd=cargo test\n") is not None
        assert rg.abort_marker(
            "build-gate: REFUSED - 4 GB free under /x, floor is 20 GB.\n") \
            is not None
        assert rg.abort_marker(cam_green) is None
        # 6 declared-red + one brand-new failure => the extra one is red
        extra = "corner_g2::tests::a_brand_new_regression"
        seventh = list(rg.KERNEL_KNOWN_RED) + [extra]
        step = stamp_suites(cam_green, libtest_log(990, seventh, 4320))
        assert step.returncode != 0, "a seventh kernel failure stamped green"
        rec = tool_json(step)
        assert rec["passed"] is False, rec
        assert rec["suites"]["kernel"]["unexpected_failures"] == [extra], rec
        assert rec["suites"]["kernel"]["verdict"] == "failed", rec["suites"]
        refused = gate("check")
        assert refused.returncode != 0, "a red kernel suite passed the gate"
        conds = [r["condition"] for r in tool_json(refused)["refusals"]]
        assert "suite_kernel_green" in conds, conds
        assert extra in json.dumps(tool_json(refused)["refusals"]), \
            "the refusal did not name the unexpected test"
        # `pack` refuses on the same stamp, before it touches any binary
        pack = gate("pack")
        assert pack.returncode != 0, "pack proceeded with a red kernel suite"

        # declared-red tests all now pass: the declaration is stale, so the gate
        # refuses instead of quietly keeping six tests out of sight
        step = stamp_suites(cam_green, ker_green, 0, 0)
        assert step.returncode != 0, "a stale known-red list stamped green"
        rec = tool_json(step)
        kern = rec["suites"]["kernel"]
        assert kern["verdict"] == "known_red_resolved", kern
        assert kern["known_red_now_passing"] == list(rg.KERNEL_KNOWN_RED), kern
        assert gate("check").returncode != 0, "a stale known-red list passed"
        stale = json.dumps(tool_json(gate("check"))["refusals"])
        assert rg.KERNEL_KNOWN_RED[0] in stale and "now passing" in stale, \
            f"the refusal did not name the tests that stopped failing: {stale}"

        # the CAM suite is not waved through either
        step = stamp_suites(libtest_log(632, ["cmd::cam::tests::a_regression"], 4400),
                            ker_green, 101, 0)
        assert step.returncode != 0, "a red CAM suite stamped green"
        rec = tool_json(step)
        assert rec["suites"]["cam"]["unexpected_failures"] == [
            "cmd::cam::tests::a_regression"], rec["suites"]["cam"]
        assert rec["suites"]["kernel"]["verdict"] == "known_red_resolved", \
            rec["suites"]["kernel"]

        # a clean per-suite stamp -- both suites green, nothing declared red --
        # is what the gate is supposed to say yes to.  Score it directly, since
        # this tree's kernel suite really does declare six red.
        step = stamp_suites(cam_green, ker_green, 0, 0)
        assert step.returncode != 0, "a stale known-red list stamped green"
        clean = json.loads(rg.stamp_path(repo, head).read_text())
        clean["suites"]["kernel"].update(verdict="passed", failed=0,
                                         known_red_failed=[],
                                         known_red_now_passing=[],
                                         unexpected_failures=[])
        clean["passed"] = True
        rg.stamp_path(repo, head).write_text(json.dumps(clean))
        assert gate("check").returncode == 0, "a fully green stamp was refused"
    run_case(base, "release gate: the kernel suite is gated, its declared-red "
                   "names visible, extra/stale failures refuse", case_gate_suites)

    # ---- 8 advance ---------------------------------------------------------
    def case_advance():
        proc = subprocess.run(
            [PY, str(HERE / "advance_target.py"), "--repo", str(repo),
             "--to", "v9.0.0", "--card", "t_selftest"],
            cwd=str(HERE), text=True, capture_output=True, env=tool_env(base))
        assert proc.returncode == 3, (proc.returncode, proc.stderr[-400:])
        # make a real landing: merge v0.2.0 (conflicts resolved by taking theirs)
        sh(repo, "git", "merge", "-q", "--no-ff", "v0.2.0", check=False)
        sh(repo, "git", "checkout", "--theirs", "--", "f1.txt", check=False)
        sh(repo, "git", "add", "-A")
        sh(repo, "git", "commit", "-q", "-m", "land v0.2.0", check=False)
        proc = subprocess.run(
            [PY, str(HERE / "advance_target.py"), "--repo", str(repo),
             "--to", "v0.2.0", "--card", "t_selftest"],
            cwd=str(HERE), text=True, capture_output=True, env=tool_env(base))
        assert proc.returncode == 0, proc.stderr[-800:]
        cfg2 = mf.load_config(repo)
        assert cfg2["target_tag"] == "v0.2.0", cfg2["target_tag"]
        assert cfg2["last_success"]["tag"] == "v0.2.0"
        assert cfg2["advances"][-1]["card"] == "t_selftest"
    run_case(base, "advance refuses a non-ancestor and records a landed tag",
             case_advance)

    # ---- 9 generated paths ------------------------------------------------
    def case_generated():
        # The shipped list names the lockfile; the tools resolve it from the repo root.
        root = HERE.parents[1]
        pats = mf.generated_paths(root)
        assert "Cargo.lock" in pats, pats
        assert mf.is_generated("Cargo.lock", pats)
        assert not mf.is_generated("crates/doc/src/format.rs", pats)

        cfg = {"target_tag": "v0.44.1", "hotspots": []}
        attempts = [
            {"tracked_tag": "v0.44.1", "candidate_tag": "v9",
             "conflict_files": ["Cargo.lock", "crates/a.rs"],
             "generated_conflicts": ["Cargo.lock"]},
            {"tracked_tag": "v0.44.1", "candidate_tag": "v10",
             "conflict_files": ["Cargo.lock", "crates/a.rs"],
             "generated_conflicts": ["Cargo.lock"]},
        ]
        hot = mf.update_hotspots(cfg, attempts, pats)
        paths = [h["path"] for h in hot]
        assert paths == ["crates/a.rs"], hot
        # A record written before classification existed is read by the current list.
        legacy = [{"tracked_tag": "v0.44.1", "candidate_tag": "v9",
                   "conflict_files": ["Cargo.lock", "crates/a.rs"]}] * 2
        hot = mf.update_hotspots({"target_tag": "v0.44.1", "hotspots": []}, legacy, pats)
        assert [h["path"] for h in hot] == ["crates/a.rs"], hot
        # Without the list, the same records do make the lockfile a hotspot: the
        # classification is what suppresses it, not the shape of the record.
        hot = mf.update_hotspots({"target_tag": "v0.44.1", "hotspots": []}, legacy, [])
        assert sorted(h["path"] for h in hot) == ["Cargo.lock", "crates/a.rs"], hot
    run_case(base, "generated paths: a lockfile conflict is a regenerate, never a seam",
             case_generated)

    failures = [c for c in CASES if not c[1]]
    print()
    print(f"{len(CASES) - len(failures)}/{len(CASES)} cases passed")
    print(f"fixture left at {base}")
    if verbose:
        for name, ok, detail in CASES:
            print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
