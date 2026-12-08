"""Shared plumbing for the SolidCraft merge-forward mechanism.

Every number this module reports is derived from git or the clock at run time --
nothing is typed in.  The single source of truth is ``target.json`` next to this
file; every other surface (STATUS.md, attempt records, card bodies, the release
gate) is rendered from it.
"""

from __future__ import annotations

import datetime as _dt
import errno
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import NoReturn

STATE_SCHEMA = 1

# --------------------------------------------------------------------------
# locations
# --------------------------------------------------------------------------

DEFAULT_TREES = (
    Path("/home/austin/wt-port"),
    Path("/home/austin/solidcraft-src"),
)
APPIMAGE_GLOB = "SolidCraft*.AppImage*"
RUN_ROOT_DEFAULT = Path("/mnt/volume/sc-merge-forward")
RETENTION_DAYS = 30


def find_tree(explicit: str | None = None) -> Path:
    """Locate the SolidCraft repository this mechanism operates on."""
    cand = explicit or os.environ.get("SOLIDCRAFT_MERGE_FORWARD_TREE")
    if cand:
        p = Path(cand).expanduser().resolve()
        if not (p / ".git").exists():
            die(f"not a git repository: {p}")
        return p
    for p in DEFAULT_TREES:
        if (p / ".git").exists():
            return p
    die("no SolidCraft checkout found; pass --repo or set "
        "SOLIDCRAFT_MERGE_FORWARD_TREE")


def state_dir(repo: Path) -> Path:
    return repo / "tools" / "merge-forward"


def config_path(repo: Path) -> Path:
    return state_dir(repo) / "target.json"


def generated_paths_file(repo: Path) -> Path:
    return state_dir(repo) / "generated-paths.txt"


def generated_paths(repo: Path) -> list[str]:
    """The patterns from `generated-paths.txt`: paths a merge resolves by regenerating them."""
    path = generated_paths_file(repo)
    if not path.is_file():
        return []
    return [line.strip() for line in path.read_text().splitlines()
            if line.strip() and not line.lstrip().startswith("#")]


def is_generated(path: str, patterns: list[str]) -> bool:
    """Whether `path` is one of `patterns` (exact, or a `fnmatch` glob)."""
    from fnmatch import fnmatch
    return any(path == p or fnmatch(path, p) for p in patterns)


def run_root() -> Path:
    p = Path(os.environ.get("SOLIDCRAFT_MERGE_FORWARD_RUNROOT", RUN_ROOT_DEFAULT))
    return p


def applications_dir() -> Path:
    return Path(os.environ.get("SOLIDCRAFT_APPLICATIONS_DIR",
                               "/home/austin/Applications"))


# --------------------------------------------------------------------------
# small utilities
# --------------------------------------------------------------------------

class GitError(RuntimeError):
    def __init__(self, argv, code, out, err):
        self.argv, self.code, self.out, self.err = argv, code, out, err
        super().__init__(
            f"git {' '.join(argv)} exited {code}: {(err or out).strip()[:400]}")


def die(msg: str, code: int = 2) -> NoReturn:
    print(f"merge-forward: {msg}", file=sys.stderr)
    raise SystemExit(code)


def git(repo: Path, *args: str, check: bool = True, timeout: int = 900,
        stdin_text: str | None = None) -> subprocess.CompletedProcess:
    argv = [os.environ.get("GIT_BINARY", "git"), *args]
    proc = subprocess.run(
        argv, cwd=str(repo), text=True, capture_output=True, timeout=timeout,
        input=stdin_text, env=_git_env())
    if check and proc.returncode != 0:
        raise GitError(args, proc.returncode, proc.stdout, proc.stderr)
    return proc


def _git_env() -> dict:
    env = dict(os.environ)
    env.setdefault("GIT_TERMINAL_PROMPT", "0")
    env.setdefault("GIT_ASKPASS", "/bin/true")
    env.setdefault("LC_ALL", "C")
    return env


def rev(repo: Path, ref: str) -> str:
    return git(repo, "rev-parse", "--verify", f"{ref}^{{commit}}").stdout.strip()


def short(sha: str | None) -> str:
    return (sha or "?")[:9]


def is_ancestor(repo: Path, anc: str, desc: str) -> bool:
    return git(repo, "merge-base", "--is-ancestor", anc, desc,
               check=False).returncode == 0


def utcnow() -> _dt.datetime:
    return _dt.datetime.now(_dt.timezone.utc)


def iso(ts: _dt.datetime | None = None) -> str:
    return (ts or utcnow()).astimezone(_dt.timezone.utc).strftime(
        "%Y-%m-%dT%H:%M:%SZ")


def days_between(then_iso: str, now: _dt.datetime | None = None) -> int | None:
    try:
        then = _dt.datetime.strptime(then_iso, "%Y-%m-%dT%H:%M:%SZ").replace(
            tzinfo=_dt.timezone.utc)
    except (ValueError, TypeError):
        return None
    return max(0, ((now or utcnow()) - then).days)


def write_atomic(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix=".tmp-")
    try:
        with os.fdopen(fd, "w") as fh:
            fh.write(text)
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def sha256_file(path: Path, limit: int | None = None) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        remaining = limit
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            if remaining is not None:
                if remaining <= 0:
                    break
                chunk = chunk[:remaining]
                remaining -= len(chunk)
            h.update(chunk)
    return h.hexdigest()


# --------------------------------------------------------------------------
# tags and drift
# --------------------------------------------------------------------------

_TAG_RE = re.compile(r"^v?(\d+)\.(\d+)\.(\d+)(?:-([0-9A-Za-z.\-]+))?$")
_PRERELEASE_RANK = {"": 3, "release": 3}


def parse_tag(tag: str):
    m = _TAG_RE.match(tag.strip())
    if not m:
        return None
    major, minor, patch = int(m.group(1)), int(m.group(2)), int(m.group(3))
    pre = m.group(4) or ""
    kind = pre.split(".")[0] if pre else ""
    rank = _PRERELEASE_RANK.get(kind)
    if rank is None:
        rank = 2 if kind.startswith("rc") else 1
    return (major, minor, patch, rank, pre)


def version_key(tag: str):
    parsed = parse_tag(tag)
    if parsed is None:
        return None
    major, minor, patch, rank, pre = parsed
    return (major, minor, patch, rank, pre)


def minor_distance(a: str, b: str) -> int | None:
    pa, pb = parse_tag(a), parse_tag(b)
    if not pa or not pb:
        return None
    return abs((pb[1] - pa[1]) + (pb[0] - pa[0]) * 1000)


def all_tags(repo: Path) -> list[tuple[str, str]]:
    """Return [(tag, commit)] for every refs/tags entry, newest version first."""
    out = git(repo, "for-each-ref", "--format=%(refname:short)%09%(objectname)",
              "refs/tags").stdout
    rows = []
    for line in out.splitlines():
        if "\t" not in line:
            continue
        name, sha = line.split("\t", 1)
        if version_key(name) is None:
            continue
        try:
            sha = rev(repo, name)
        except GitError:
            continue
        rows.append((name, sha))
    rows.sort(key=lambda r: version_key(r[0]) or (0, 0, 0, 0, ""), reverse=True)
    return rows


def newest_tag(repo: Path, *, must_descend_from: str | None = None):
    for name, sha in all_tags(repo):
        if must_descend_from and not is_ancestor(repo, must_descend_from, sha):
            continue
        return name, sha
    return None


def commit_count(repo: Path, a: str, b: str) -> int:
    """Commits reachable from b but not from a -- upstream movement, all lanes."""
    res = git(repo, "rev-list", "--count", f"{a}..{b}", check=False)
    try:
        return int(res.stdout.strip() or 0)
    except ValueError:
        return -1


def drift(repo: Path, cfg: dict, candidate: tuple[str, str] | None = None):
    """Commits / minor versions / days between the tracked target and now."""
    base_tag = cfg["target_tag"]
    base_sha = cfg.get("target_commit") or rev(repo, base_tag)
    cand = candidate or newest_tag(repo, must_descend_from=base_sha)
    result = {
        "base_tag": base_tag,
        "base_commit": base_sha,
        "newest_tag": None,
        "newest_commit": None,
        "commits_behind": None,
        "minor_versions_behind": None,
        "days_since_last_success": days_between(
            (cfg.get("last_success") or {}).get("date", "")),
        "newest_tag_date": None,
    }
    if cand:
        result["newest_tag"], result["newest_commit"] = cand
        try:
            result["newest_tag_date"] = git(
                repo, "log", "-1", "--format=%cI", cand[1]).stdout.strip()
        except GitError:
            pass
        result["commits_behind"] = commit_count(repo, base_sha, cand[1])
        result["minor_versions_behind"] = minor_distance(base_tag, cand[0])
    return result


# --------------------------------------------------------------------------
# config
# --------------------------------------------------------------------------

REQUIRED_KEYS = ("schema", "tracked_branch", "target_tag", "target_commit")


def load_config(repo: Path, *, required: bool = True) -> dict:
    path = config_path(repo)
    cfg: dict = {}
    if not path.exists():
        if required:
            die(f"{path} is missing; run merge_forward.py init")
        return {}
    try:
        cfg = json.loads(path.read_text())
    except json.JSONDecodeError as exc:
        die(f"{path} is not valid JSON: {exc}")
    missing = [k for k in REQUIRED_KEYS if k not in cfg]
    if missing and required:
        die(f"{path} lacks {', '.join(missing)}")
    return cfg


def save_config(repo: Path, cfg: dict) -> None:
    write_atomic(config_path(repo), json.dumps(cfg, indent=2, sort_keys=False) + "\n")
    render_status(repo, cfg)


# --------------------------------------------------------------------------
# appimage inventory -- proof the attempt cannot touch the installed build
# --------------------------------------------------------------------------

def appimage_inventory(max_hash_bytes: int | None = None) -> list[dict]:
    out = []
    root = applications_dir()
    if not root.is_dir():
        return out
    for path in sorted(root.glob(APPIMAGE_GLOB)):
        try:
            st = path.stat()
        except OSError:
            continue
        row = {
            "path": str(path),
            "size": st.st_size,
            "mtime": int(st.st_mtime),
            "sha256": None,
        }
        if max_hash_bytes is not None and st.st_size > max_hash_bytes:
            row["sha256"] = "skipped(large)"
        elif path.is_file():
            try:
                row["sha256"] = sha256_file(path)
            except OSError:
                row["sha256"] = "unreadable"
        out.append(row)
    return out


# --------------------------------------------------------------------------
# pre/post fingerprint proving non-destructiveness
# --------------------------------------------------------------------------

def fingerprint(repo: Path, cfg: dict, *, hash_appimages: bool = True) -> dict:
    branch = cfg.get("tracked_branch")
    fp = {
        "repo": str(repo),
        "branch": branch,
        "branch_tip": None,
        "checked_out_at": {},
        "appimages": appimage_inventory(None if hash_appimages else -1),
    }
    try:
        fp["branch_tip"] = rev(repo, branch)
    except GitError:
        fp["branch_tip"] = None
    porcelain = git(repo, "worktree", "list", "--porcelain", check=False).stdout
    cur = None
    for line in porcelain.splitlines():
        if line.startswith("worktree "):
            cur = line[len("worktree "):]
        elif line.startswith("HEAD ") and cur:
            fp["checked_out_at"][cur] = line[len("HEAD "):]
            cur = None
    return fp


def compare_fingerprints(pre: dict, post: dict) -> dict:
    branch_ok = pre.get("branch_tip") == post.get("branch_tip")
    heads_ok = pre.get("checked_out_at") == post.get("checked_out_at")
    pre_map = {row["path"]: row for row in pre.get("appimages", [])}
    post_map = {row["path"]: row for row in post.get("appimages", [])}
    apps_ok = True
    changed = []
    for path, row in pre_map.items():
        other = post_map.get(path)
        if other is None:
            apps_ok = False
            changed.append({"path": path, "change": "disappeared"})
            continue
        if (row.get("sha256") != other.get("sha256")
                or row.get("mtime") != other.get("mtime")
                or row.get("size") != other.get("size")):
            apps_ok = False
            changed.append({"path": path, "change": "modified"})
    for path in post_map:
        if path not in pre_map:
            apps_ok = False
            changed.append({"path": path, "change": "appeared"})
    return {
        "branch_tip_unchanged": branch_ok,
        "worktree_heads_unchanged": heads_ok,
        "installed_builds_unchanged": apps_ok,
        "appimage_changes": changed,
        "safe": bool(branch_ok and heads_ok and apps_ok),
    }


# --------------------------------------------------------------------------
# hotspots -- files that keep coming back in conflict sets
# --------------------------------------------------------------------------

HOTSPOT_STRIKES = 2


def attempts_dir(repo: Path) -> Path:
    return state_dir(repo) / "attempts"


def load_attempts(repo: Path, limit: int = 50) -> list[dict]:
    rows = []
    adir = attempts_dir(repo)
    if not adir.is_dir():
        return rows
    for path in sorted(adir.glob("*.json"))[-limit:]:
        try:
            rows.append(json.loads(path.read_text()))
        except (json.JSONDecodeError, OSError):
            continue
    return rows


def update_hotspots(cfg: dict, attempts: list[dict], generated: list[str] | None = None) -> list[dict]:
    strikes: dict[str, list[str]] = {}
    generated = generated or []
    for att in attempts:
        if att.get("tracked_tag") != cfg.get("target_tag"):
            continue
        for f in att.get("conflict_files", []):
            # A generated file tearing is a regenerate, not a seam (see generated-paths.txt):
            # the attempt records its own classification, and the current list is the fallback
            # for records written before there was one.
            if f in (att.get("generated_conflicts") or []):
                continue
            if is_generated(f, generated):
                continue
            strikes.setdefault(f, []).append(att.get("candidate_tag") or "?")
    cfg["hotspots"] = [
        {"path": p, "strikes": len(v), "attempts": v[-5:]}
        for p, v in sorted(strikes.items(), key=lambda kv: -len(kv[1]))
        if len(v) >= HOTSPOT_STRIKES
    ]
    return cfg["hotspots"]


# --------------------------------------------------------------------------
# rendering
# --------------------------------------------------------------------------

def render_status(repo: Path, cfg: dict, *, candidate=None) -> None:
    d = drift(repo, cfg, candidate)
    last = cfg.get("last_success") or {}
    attempt = cfg.get("last_attempt") or {}
    hotspots = cfg.get("hotspots") or []
    commits = d.get("commits_behind")
    minors = d.get("minor_versions_behind")
    commits_s = "n/a" if commits is None else str(commits)
    minors_s = "n/a" if minors is None else str(minors)
    days = d.get("days_since_last_success")

    lines = []
    lines.append("# SolidCraft upstream status (generated -- do not hand-edit)")
    lines.append("")
    lines.append(f"- tracked upstream tag: **{cfg['target_tag']}** "
                 f"({short(cfg['target_commit']) if cfg.get('target_commit') else '?'})")
    lines.append(f"- our branch: `{cfg['tracked_branch']}`")
    lines.append(f"- last successful merge-forward: "
                 f"{last.get('date') or 'never'} at tag "
                 f"{last.get('tag') or '?'} "
                 f"({short(last.get('merge_commit', '')) or '?'})")
    if days is not None:
        lines.append(f"- days since that success: {days}")
    lines.append(f"- newest upstream tag seen: {d.get('newest_tag') or 'none'} "
                 f"({d.get('newest_tag_date') or 'date unknown'})")
    lines.append(f"- DRIFT: **{commits_s} commits** and **{minors_s} minor "
                 f"versions** ahead of the tracked tag")
    lines.append(f"- last merge-forward attempt: "
                 f"{attempt.get('date') or 'none'} against "
                 f"{attempt.get('candidate_tag') or '-'} -- "
                 f"{attempt.get('conflict_count', 'n/a')} conflicting file(s)"
                 + (f", {len(attempt.get('generated_conflicts') or [])} of them to regenerate"
                    if attempt.get("generated_conflicts") else ""))
    lines.append("- scheduling: systemd user timer "
                 "`solidcraft-merge-forward.timer` (linger is on, "
                 "Persistent=true, so a reboot catches up)")
    if hotspots:
        lines.append("- hotspots (same file in two or more attempts -- fix the "
                     "seam, do not re-resolve by hand):")
        for row in hotspots[:10]:
            lines.append(f"  - `{row['path']}` -- {row['strikes']} attempts")
    else:
        lines.append("- hotspots: none yet")
    lines.append("")
    lines.append("See tools/merge-forward/README.md for the cadence, how to "
                 "advance, and what each exit code means.")
    write_atomic(state_dir(repo) / "STATUS.md", "\n".join(lines))

    drift_line = (f"{cfg['target_tag']} tracked | drift {commits_s} commits / "
                  f"{minors_s} minor | last success {last.get('date') or 'never'} "
                  f"| last attempt {attempt.get('conflict_count', '-')} conflicts")
    write_atomic(state_dir(repo) / "DRIFT", drift_line + "\n")


def card_body(repo: Path, cfg: dict, attempt: dict) -> str:
    d = attempt.get("drift") or {}
    files = attempt.get("conflict_files") or []
    groups: dict[str, list[str]] = {}
    for f in files:
        top = "/".join(f.split("/")[:2])
        groups.setdefault(top, []).append(f)
    hotspots = cfg.get("hotspots") or []

    out = []
    out.append(f"A scheduled merge-forward attempt tried to stack "
               f"`{cfg['tracked_branch']}` onto upstream tag "
               f"`{attempt.get('candidate_tag')}` and hit "
               f"**{attempt.get('conflicts')} conflicting file(s)** -- more "
               f"than one session should absorb blind.")
    out.append("")
    out.append("Attempt facts (recorded by the runner, not typed):")
    out.append(f"- recorded at: {attempt.get('date')}")
    out.append(f"- tracked tag: {cfg['target_tag']} ({cfg['target_commit'][:9]})")
    out.append(f"- candidate tag: {attempt.get('candidate_tag')} "
               f"({attempt.get('candidate_commit', '')[:9]})")
    out.append(f"- drift at attempt time: {d.get('commits_behind')} commits, "
               f"{d.get('minor_versions_behind')} minor versions")
    out.append(f"- branch tip before the attempt: "
               f"{attempt.get('branch_tip_before', '')[:9]}")
    out.append(f"- working tree / installed build verified untouched: "
               f"{attempt.get('verification', {}).get('safe')}")
    out.append(f"- full record: "
               f"`tools/merge-forward/attempts/{Path(attempt.get('record','')).name}`")
    out.append("")
    if hotspots:
        out.append("Repeat offenders (conflicted in more than one attempt) -- "
                   "these are seam findings, not merge chores:")
        for row in hotspots[:12]:
            out.append(f"- `{row['path']}` ({row['strikes']} attempts)")
        out.append("")
    out.append("Conflicts by area:")
    for top in sorted(groups, key=lambda g: -len(groups[g])):
        members = groups[top]
        out.append(f"- `{top}` -- {len(members)} file(s)")
    out.append("")
    out.append("Conflicting files (complete list):")
    generated = attempt.get("generated_conflicts") or []
    for f in files:
        tag = " *(regenerate: see `generated-paths.txt`)*" if f in generated else ""
        out.append(f"- `{f}`{tag}")
    out.append("")
    if generated:
        out.append("Regenerate, do not resolve by hand:")
        for f in generated:
            out.append(f"- `{f}`")
        out.append("")
    out.append("Work plan:")
    out.append("1. Create a worktree off the tracked branch; never merge in the "
               "installed/build tree.")
    out.append("2. Merge the candidate tag there and resolve; update "
               "tools/merge-forward/owned-paths.txt with any file the port "
               "learns to own.")
    out.append("3. Run the gated suites in that worktree -- every suite "
               "`release_gate.py` names (`stamp --run` does exactly this: "
               "CAM `cargo test -p solidcraft-engine --lib cmd::cam` and "
               "kernel `cargo test -p solidcraft-kernel --lib`); green or a "
               "named, carded known-red only.")
    out.append("4. Only then `tools/merge-forward/advance_target.py --to "
               f"{attempt.get('candidate_tag')}` -- it refuses unless the tag "
               "is an ancestor of the branch tip, and it records the advance.")
    out.append("5. `tools/merge-forward/release_gate.py check` before any "
               "AppImage pack; it demands a stamp for the exact commit.")
    out.append("")
    out.append("The runner re-runs weekly, non-destructively. Do not resolve "
               "this by hand every cycle: if a file keeps appearing above, fix "
               "the seam.")
    return "\n".join(out) + "\n"
