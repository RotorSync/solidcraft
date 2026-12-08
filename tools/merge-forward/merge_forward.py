#!/usr/bin/env python3
"""Attempt the next upstream merge, non-destructively, and report the result.

Usage:
  merge_forward.py init   [--repo DIR] [--branch NAME] [--tag TAG]
  merge_forward.py attempt [--repo DIR] [--to TAG] [--no-card] [--dry-run]

An attempt NEVER touches the tracked branch, the checkout anyone is building
in, or the installed AppImage.  It creates a throwaway git worktree at a
detached commit, merges the candidate tag there, records the conflict set,
throws the worktree away, and then re-fingerprints the branch, every registered
worktree HEAD and the installed builds to prove nothing moved.

Exit codes:
  0  attempt completed and recorded (clean or conflicted, both are answers)
  2  precondition failed; nothing was attempted
  3  DAMAGE DETECTED -- something moved that must not have (page someone)
  4  the attempt itself errored; it was cleaned up and nothing moved
  5  another attempt holds the lock
"""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import mfcommon as mf

LOCK_NAME = ".merge-forward.lock"
LOG_DIR = "logs"
CARD_ASSIGNEE = "coding"
CARD_THRESHOLD_FLOOR = 8       # below this a session absorbs it; see config
CARD_PRIORITY = 7


# --------------------------------------------------------------------------
# bookkeeping helpers
# --------------------------------------------------------------------------

def acquire_lock(state: Path):
    state.mkdir(parents=True, exist_ok=True)
    fh = (state / LOCK_NAME).open("w")
    try:
        fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        fh.close()
        mf.die("another merge-forward attempt is running", 5)
    fh.write(f"{os.getpid()} {mf.iso()}\n")
    fh.flush()
    return fh


def gc_stale_runs(repo: Path) -> list[str]:
    """Remove throwaway worktrees and dirs left by an interrupted attempt.

    A crashed attempt must cost nothing but the run: the branch cannot have
    moved (the merge happens on a detached HEAD) and the next run clears the
    debris.
    """
    cleaned = []
    root = mf.run_root() / "runs"
    if root.is_dir():
        for entry in sorted(root.iterdir()):
            try:
                if (entry / ".git").exists():
                    mf.git(repo, "worktree", "remove", "--force", str(entry),
                           check=False)
                if entry.exists():
                    shutil.rmtree(entry, ignore_errors=True)
                cleaned.append(str(entry))
            except Exception:                       # pragma: no cover
                pass
    mf.git(repo, "worktree", "prune", check=False)
    proc = mf.git(repo, "worktree", "prune", check=False)
    del proc
    return cleaned


def prune_registered_worktrees(repo: Path) -> None:
    out = mf.git(repo, "worktree", "list", "--porcelain", check=False).stdout
    for line in out.splitlines():
        if not line.startswith("worktree "):
            continue
        path = Path(line[len("worktree "):].strip())
        if "sc-merge-forward" in str(path) and not path.exists():
            mf.git(repo, "worktree", "prune", check=False)


def require_disk_headroom(min_free_gb: int = 3) -> None:
    """A checkout of this tree is ~1 GB; refusing beats filling /mnt/volume."""
    root = mf.run_root()
    root.mkdir(parents=True, exist_ok=True)
    free_gb = shutil.disk_usage(root).free / float(1 << 30)
    if free_gb < min_free_gb:
        mf.die(f"only {free_gb:.1f} GiB free on {root} (need {min_free_gb}); "
               "reclaim space before attempting a merge", 2)


def fault(point: str) -> None:
    """Selftest-only crash injection, so 'a broken attempt' can be demonstrated."""
    if os.environ.get("MF_SELFTEST") == "1" and \
            os.environ.get("MF_FAULT_INJECT") == point:
        os._exit(79)


def run_dir_for(rid: str) -> Path:
    root = mf.run_root() / "runs"
    root.mkdir(parents=True, exist_ok=True)
    return root / f"attempt-{rid}"


def run_id() -> str:
    return (mf.utcnow().strftime("%Y%m%dT%H%M%S")
            + f"-{os.getpid()}")


def log_path_for(rid: str, tag: str) -> Path:
    root = mf.run_root() / LOG_DIR
    root.mkdir(parents=True, exist_ok=True)
    safe = "".join(c if c.isalnum() or c in ".-_" else "_" for c in tag)
    return root / f"attempt-{rid}-{safe}.log"


# --------------------------------------------------------------------------
# init: derive the tracked target from git, never from a typed literal
# --------------------------------------------------------------------------

def pick_seed_tag(repo: Path, branch: str) -> tuple[str, str]:
    """Newest release-quality tag that is already an ancestor of the branch."""
    tip = mf.rev(repo, branch)
    tags = [t for t in mf.all_tags(repo) if mf.is_ancestor(repo, t[1], tip)]
    if not tags:
        mf.die(f"no version tag is an ancestor of {branch}")
    stable = [t for t in tags if (mf.parse_tag(t[0]) or (0, 0, 0, 9))[3] == 3]
    return (stable or tags)[0]


def find_landing_merge(repo: Path, tag_sha: str, tip: str) -> str | None:
    out = mf.git(repo, "rev-list", "--merges", "--ancestry-path",
                 f"{tag_sha}..{tip}", check=False).stdout.split()
    for sha in reversed(out):
        parents = mf.git(repo, "rev-list", "--parents", "-n", "1",
                         sha, check=False).stdout.split()[1:]
        if any(p == tag_sha or mf.is_ancestor(repo, tag_sha, p)
               for p in parents):
            return sha
    return None


def commit_utc(repo: Path, ref: str) -> str:
    secs = mf.git(repo, "log", "-1", "--format=%ct", ref, check=False).stdout.strip()
    try:
        import datetime as dt
        return dt.datetime.fromtimestamp(int(secs),
                                         dt.timezone.utc).strftime(
                                             "%Y-%m-%dT%H:%M:%SZ")
    except (ValueError, OSError):
        return mf.iso()


def cmd_init(args) -> int:
    repo = mf.find_tree(args.repo)
    branch = args.branch or mf.git(
        repo, "symbolic-ref", "--short", "HEAD", check=False).stdout.strip()
    if not branch:
        mf.die("cannot tell which branch to track; pass --branch")
    if args.tag:
        try:
            tag_sha = mf.rev(repo, args.tag)
        except mf.GitError:
            mf.die(f"tag {args.tag} does not exist locally; fetch first")
        tag = args.tag
    else:
        tag, tag_sha = pick_seed_tag(repo, branch)
    merge_sha = find_landing_merge(repo, tag_sha, mf.rev(repo, branch))
    date = commit_utc(repo, merge_sha or tag_sha)
    sync_point = merge_sha or mf.rev(repo, branch)
    cfg = {
        "schema": mf.STATE_SCHEMA,
        "upstream_remote": args.remote,
        "tracked_branch": branch,
        "target_tag": tag,
        "target_commit": tag_sha,
        "card_threshold_conflicts": args.card_threshold,
        "advances": [_advance_row(repo, tag, tag_sha, merge_sha, date,
                                  by="initial port")],
        "last_success": {
            "tag": tag,
            "commit": tag_sha,
            "merge_commit": sync_point,
            "date": date,
            "branches": [branch],
            "evidence": ("landing merge found by ancestry at init" if merge_sha
                         else "no landing merge found; branch tip recorded as "
                              "the sync point at init"),
        },
        "last_attempt": {},
        "hotspots": [],
    }
    cfg["owned_paths"] = owned_paths_path(repo)
    mf.save_config(repo, cfg)
    print(json.dumps({"ok": True, "config": str(mf.config_path(repo)),
                      "target_tag": tag, "target_commit": tag_sha,
                      "last_merge": merge_sha}, indent=2))
    return 0


def _advance_row(repo, tag, tag_sha, merge_sha, date, *, by, card=None):
    return {
        "tag": tag,
        "tag_commit": tag_sha,
        "landed_as": merge_sha or "",
        "branch": mf.load_config(repo, required=False).get("tracked_branch")
        or mf.git(repo, "symbolic-ref", "--short", "HEAD",
                  check=False).stdout.strip(),
        "date": date,
        "by": by,
        "card": card or "",
    }


# --------------------------------------------------------------------------
# owned paths: the files our port layer actually touches
# --------------------------------------------------------------------------

def owned_paths_path(repo: Path) -> str:
    return str((mf.state_dir(repo) / "owned-paths.txt").relative_to(repo))


def is_noise(path: str) -> bool:
    parts = path.split("/")
    return ("target" in parts[:-1] and (parts[0] == "vendor" or
            path.startswith("target/"))) or path.startswith(".cargo-home/")


def write_owned_paths(repo: Path, cfg: dict, untracked_on: str | None = None) -> int:
    base = untracked_on or cfg["target_commit"]
    tip = mf.rev(repo, cfg["tracked_branch"])
    out = mf.git(repo, "diff", "--name-only", "--diff-filter=ACMRD",
                 f"{base}..{tip}", check=False)
    paths = sorted({p for p in out.stdout.splitlines() if p and not is_noise(p)})
    header = [
        "# Every path our layer touches relative to the tracked tag.",
        "# Generated by tools/merge-forward/merge_forward.py owned-paths.",
        f"# base tag {cfg['target_tag']} ({cfg['target_commit'][:9]}) -> "
        f"{cfg['tracked_branch']} ({tip[:9]})",
        f"# {len(paths)} path(s).  Excludes build output (target/).",
        "",
    ]
    mf.write_atomic(mf.state_dir(repo) / "owned-paths.txt",
                    "\n".join(header + paths) + "\n")
    return len(paths)


def cmd_owned(args) -> int:
    repo = mf.find_tree(args.repo)
    cfg = mf.load_config(repo)
    n = write_owned_paths(repo, cfg)
    print(f"owned-paths.txt: {n} path(s)")
    return 0


# --------------------------------------------------------------------------
# the attempt
# --------------------------------------------------------------------------

def candidate_for(repo: Path, cfg: dict, requested: str | None):
    if requested:
        try:
            sha = mf.rev(repo, requested)
        except mf.GitError:
            mf.die(f"tag {requested} is not present locally; "
                   "run `git fetch origin --tags` first", 2)
        return requested, sha
    newest = mf.newest_tag(repo, must_descend_from=cfg["target_commit"])
    if not newest:
        mf.die("no upstream tag newer than the tracked target", 2)
    if mf.version_key(newest[0]) <= mf.version_key(cfg["target_tag"]):
        mf.die(f"newest reachable tag {newest[0]} is not newer than "
               f"{cfg['target_tag']}; nothing to attempt", 2)
    return newest


def do_attempt(args, *, no_card: bool = False):
    repo = mf.find_tree(args.repo)
    cfg = mf.load_config(repo)
    ts = mf.iso()
    rid = run_id()
    state = mf.state_dir(repo)

    tag, tag_sha = candidate_for(repo, cfg, args.to)
    if args.dry_run:
        return 0, {"dry_run": True, "tracked_tag": cfg["target_tag"],
                   "candidate_tag": tag, "candidate_commit": tag_sha,
                   "drift": mf.drift(repo, cfg, (tag, tag_sha))}

    # --- preconditions -----------------------------------------------------
    if not mf.git(repo, "branch", "--list", cfg["tracked_branch"]).stdout.strip():
        mf.die(f"tracked branch {cfg['tracked_branch']} does not exist", 2)
    # clear debris *before* taking the fingerprint, so a previously killed run
    # cannot masquerade as damage done by this one
    cleaned = gc_stale_runs(repo)
    prune_registered_worktrees(repo)
    require_disk_headroom()
    branch_tip = mf.rev(repo, cfg["tracked_branch"])
    pre = mf.fingerprint(repo, cfg)
    log = log_path_for(rid, tag)
    rd = run_dir_for(rid)
    body: dict = {
        "date": ts,
        "run_id": rid,
        "tracked_tag": cfg["target_tag"],
        "tracked_commit": cfg["target_commit"],
        "branch": cfg["tracked_branch"],
        "branch_tip_before": branch_tip,
        "candidate_tag": tag,
        "candidate_commit": tag_sha,
        "conflicts": None,
        "conflict_files": [],
        "clean": None,
        "error": None,
        "log": str(log),
        "verification": {},
        "drift": mf.drift(repo, cfg, (tag, tag_sha)),
        "cleaned_stale_runs": cleaned,
    }

    worktree = None
    exit_code = 0
    started = time.time()

    try:
        rd.parent.mkdir(parents=True, exist_ok=True)
        shutil.rmtree(rd, ignore_errors=True)
        add = mf.git(repo, "worktree", "add", "--detach", "--quiet",
                     str(rd), branch_tip, check=False)
        if add.returncode != 0:
            body["error"] = f"worktree add failed: {add.stderr.strip()[:400]}"
            exit_code = 4
            return finish(repo, cfg, body, pre, rd, tag, ts, exit_code,
                          rid=rid, no_card=no_card)
        worktree = rd
        fault("after-worktree-add")

        merge = mf.git(worktree, "-c", "merge.conflictStyle=zdiff3", "merge",
                       "--no-commit", "--no-ff", "--no-edit", tag,
                       check=False, timeout=1800)
        log.write_text(
            f"# scheduled merge-forward attempt {ts}\n"
            f"# tracked {cfg['target_tag']} ({cfg['target_commit']}) on "
            f"{cfg['tracked_branch']}\n"
            f"# candidate {tag} ({tag_sha})\n\n"
            f"$ git merge --no-commit --no-ff --no-edit {tag}\n"
            f"[exit {merge.returncode}]\n{merge.stdout}\n{merge.stderr}\n")
        fault("after-merge-start")

        if merge.returncode not in (0, 1):
            body["error"] = (f"merge exited {merge.returncode}: "
                             f"{merge.stderr.strip()[:400]}")
            exit_code = 4
        else:
            unmerged = mf.git(worktree, "diff", "--name-only",
                              "--diff-filter=U", check=False)
            files = [f for f in unmerged.stdout.splitlines() if f]
            # a conflict-free merge can still be staged-with-auto-merges; the
            # answer we report is the conflict set either way
            body["conflict_files"] = files
            body["conflicts"] = len(files)
            # Generated files tear every cycle and are never anybody's choice: report them
            # apart from the conflicts a person has to think about (generated-paths.txt).
            generated = mf.generated_paths(repo)
            body["generated_conflicts"] = [f for f in files if mf.is_generated(f, generated)]
            body["source_conflicts"] = [f for f in files if f not in body["generated_conflicts"]]
            body["clean"] = (merge.returncode == 0 and not files)
            if files:
                with log.open("a") as fh:
                    fh.write("\n# unmerged paths\n" + "\n".join(files) + "\n")
                if body["generated_conflicts"]:
                    fh.write("# of those, regenerate (never resolve by hand): "
                             + "\n".join(body["generated_conflicts"]) + "\n")
    finally:
        if worktree is not None:
            mf.git(worktree, "merge", "--abort", check=False)
            mf.git(worktree, "reset", "--hard", "--quiet", branch_tip, check=False)
            mf.git(repo, "worktree", "remove", "--force", str(rd), check=False)
        shutil.rmtree(rd, ignore_errors=True)
        fault("after-cleanup")

    return finish(repo, cfg, body, pre, rd, tag, ts, exit_code,
                  elapsed=time.time() - started, rid=rid, no_card=no_card)


def finish(repo, cfg, body, pre, rd, tag, ts, exit_code, *, elapsed=None,
           rid=None, no_card=False):
    prune_registered_worktrees(repo)
    gc_stale_runs(repo)
    post = mf.fingerprint(repo, cfg)
    body["verification"] = mf.compare_fingerprints(pre, post)
    body["fingerprint_before"] = {"branch_tip": pre.get("branch_tip")}
    body["duration_seconds"] = round(elapsed or 0)
    if not body["verification"]["safe"]:
        exit_code = 3
    record = mf.attempts_dir(repo) / (
        f"{rid or ts.replace(':', '').replace('-', '')}-{tag}.json")
    body["record"] = str(record)
    mf.write_atomic(record, json.dumps(body, indent=2) + "\n")

    cfg["last_attempt"] = {
        "date": ts,
        "candidate_tag": tag,
        "candidate_commit": body["candidate_commit"],
        "conflicts": body["conflicts"],
        "conflict_count": body["conflicts"],
        "generated_conflicts": body.get("generated_conflicts") or [],
        "source_conflicts": body.get("source_conflicts") or [],
        "clean": body["clean"],
        "safe": body["verification"]["safe"],
        "record": str(record),
        "duration_seconds": body["duration_seconds"],
    }
    cfg["hotspots"] = mf.update_hotspots(cfg, mf.load_attempts(repo), mf.generated_paths(repo))
    mf.save_config(repo, cfg)

    if exit_code in (0, 3) and body.get("conflict_files") is not None \
            and not no_card:
        body["cards"] = maybe_open_cards(repo, cfg, body)

    print(json.dumps({k: body[k] for k in (
        "date", "tracked_tag", "candidate_tag", "conflicts", "clean",
        "conflict_files", "cleaned_stale_runs", "verification", "record",
        "log", "cards")
        if k in body}, indent=2, default=str))
    return exit_code, body


# --------------------------------------------------------------------------
# card creation (the board is the alarm, not a log file nobody reads)
# --------------------------------------------------------------------------

def hermes_binary() -> str:
    for cand in ("/home/austin/.local/bin/hermes", "hermes"):
        if shutil.which(cand) or Path(cand).exists():
            return cand
    return "hermes"


def maybe_open_cards(repo: Path, cfg: dict, body: dict) -> list[dict]:
    """Open a board card when the conflict set is bigger than one session."""
    created = []
    threshold = max(int(cfg.get("card_threshold_conflicts") or
                        CARD_THRESHOLD_FLOOR), CARD_THRESHOLD_FLOOR)
    count = body.get("conflicts") or 0
    if count == 0 and body.get("clean"):
        return created
    if count < threshold:
        return created

    tag = body["candidate_tag"]
    key = f"mf-{cfg['target_tag']}-{tag}".replace("/", "-")
    title = (f"Merge-forward: {cfg['tracked_branch']} vs upstream {tag} "
             f"-- {count} conflicting files")
    text = mf.card_body(repo, cfg, body)
    body_file = mf.run_root() / "cards" / (key + ".md")
    body_file.parent.mkdir(parents=True, exist_ok=True)
    mf.write_atomic(body_file, text)
    argv = [hermes_binary(), "kanban", "create", title,
            "--assignee", CARD_ASSIGNEE,
            "--priority", str(CARD_PRIORITY),
            "--idempotency-key", key,
            "--body-file", str(body_file),
            "--json"]
    proc = subprocess.run(argv, text=True, capture_output=True, timeout=120)
    created.append({"kind": "merge-forward-conflicts", "key": key,
                    "title": title, "returncode": proc.returncode,
                    "detail": (proc.stdout or proc.stderr).strip()[:600]})

    # repeat offenders get one consolidated seam card per target
    hotspots = cfg.get("hotspots") or []
    if hotspots:
        hkey = f"mf-hotspot-{cfg['target_tag']}".replace("/", "-")
        htitle = (f"Merge-forward seam: {len(hotspots)} file(s) keep "
                  f"conflicting against {cfg['tracked_branch']}")
        lines = [f"These paths have appeared in the conflict set of more than "
                 f"one merge-forward attempt while the target stayed "
                 f"`{cfg['target_tag']}`. That is a seam finding: either the "
                 f"port should stop modifying the file (move the behaviour "
                 f"behind a boundary upstream does not own) or the patch needs "
                 f"to be smaller.", "", "| file | attempts |", "|---|---|"]
        for row in hotspots:
            lines.append(f"| `{row['path']}` | {row['strikes']} |")
        lines += ["", "Evidence: `tools/merge-forward/attempts/` and "
                      "`STATUS.md` in the tracked branch."]
        hfile = body_file.with_name(hkey + ".md")
        mf.write_atomic(hfile, "\n".join(lines) + "\n")
        proc = subprocess.run(
            [hermes_binary(), "kanban", "create", htitle,
             "--assignee", CARD_ASSIGNEE,
             "--priority", str(CARD_PRIORITY - 1),
             "--idempotency-key", hkey, "--body-file", str(hfile),
             "--json"],
            text=True, capture_output=True, timeout=120)
        created.append({"kind": "hotspot", "key": hkey, "title": htitle,
                        "returncode": proc.returncode,
                        "detail": (proc.stdout or proc.stderr).strip()[:400]})
    return created


# --------------------------------------------------------------------------

def cmd_attempt(args) -> int:
    repo = mf.find_tree(args.repo)
    state = mf.state_dir(repo)
    lock = acquire_lock(state)
    try:
        try:
            code, body = do_attempt(args, no_card=args.no_card)
            if body.get("dry_run"):
                print(json.dumps(body, indent=2))
            return code
        except SystemExit:
            raise
        except Exception as exc:                # noqa: BLE001
            print(json.dumps({"error": f"{type(exc).__name__}: {exc}"}))
            return 4
    finally:
        lock.close()


def cmd_drift(args) -> int:
    repo = mf.find_tree(args.repo)
    cfg = mf.load_config(repo)
    d = mf.drift(repo, cfg)
    mf.render_status(repo, cfg)
    print(json.dumps(d, indent=2))
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("init")
    p.add_argument("--repo")
    p.add_argument("--branch")
    p.add_argument("--tag")
    p.add_argument("--remote", default="origin")
    p.add_argument("--card-threshold", type=int, default=CARD_THRESHOLD_FLOOR)
    p.set_defaults(func=cmd_init)

    p = sub.add_parser("attempt")
    p.add_argument("--repo")
    p.add_argument("--to")
    p.add_argument("--no-card", action="store_true")
    p.add_argument("--dry-run", action="store_true")
    p.set_defaults(func=cmd_attempt)

    p = sub.add_parser("owned-paths")
    p.add_argument("--repo")
    p.set_defaults(func=cmd_owned)

    p = sub.add_parser("drift")
    p.add_argument("--repo")
    p.set_defaults(func=cmd_drift)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
