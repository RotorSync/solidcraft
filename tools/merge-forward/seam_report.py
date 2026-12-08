"""Seam report: how much of our patch sits where upstream is actively editing.

For each path, our delta is `git diff <base>...<tip> -- path`, upstream's movement is
`git diff <prev_tag>..<base> -- path` (added lines). A hunk of ours is *contested* when one of
its context lines is a line upstream added or moved onto in the same window: that is the
placement that produces "both sides inserted at the same anchor", which is what a merge
reports as a conflict and a human then resolves by hand.

Numbers only, from git. No judgement is baked in; the report prints what it measured.
"""

import argparse
import re
import subprocess
import sys

SWEEP = 3  # context lines on each side of an added block that count as the insertion anchor


def git(*args, cwd=None):
    return subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, check=False).stdout


def changed_lines(diff_text):
    """Added lines of a unified diff, as stripped text -> count."""
    out = {}
    for line in diff_text.splitlines():
        if line.startswith("+") and not line.startswith("+++"):
            text = line[1:].strip()
            if len(text) >= 4:
                out[text] = out.get(text, 0) + 1
    return out


def hunks(diff_text):
    """Walk a unified diff, yielding (leading_context, trailing_context) per added block."""
    cur_lead, cur_trail, seen_add = [], [], []
    out = []
    for line in diff_text.splitlines():
        if line.startswith("@@"):
            if seen_add:
                out.append((list(cur_lead), list(cur_trail)))
            cur_lead, cur_trail, seen_add = [], [], []
            continue
        if line.startswith(("+++", "---", "diff ", "index ", "new file", "deleted file")):
            continue
        if line.startswith(" ") or line == "":
            text = line[1:].strip() if line else ""
            if seen_add:
                cur_trail.append(text)
                if len(cur_trail) > SWEEP:
                    if all(len(t) >= 4 for t in cur_lead[-SWEEP:]):
                        out.append((list(cur_lead[-SWEEP:]), list(cur_trail[:-1][-SWEEP:])))
                    cur_lead, cur_trail, seen_add = [], [], []
            else:
                cur_lead.append(text)
                cur_lead = cur_lead[-SWEEP:]
        elif line.startswith("+") and not line.startswith("+++"):
            seen_add.append(line[1:])
        elif line.startswith("-") and not line.startswith("---"):
            if seen_add:
                # A removal inside our own added block: not an insertion anchor.
                continue
    if seen_add:
        out.append((list(cur_lead[-SWEEP:]), list(cur_trail[-SWEEP:])))
    return out


def report(repo, base, upstream_range, tip, paths):
    rows = []
    for path in paths:
        ours = git("diff", "-U3", f"{base}...{tip}", "--", path, cwd=repo)
        theirs = git("diff", "-U0", upstream_range, "--", path, cwd=repo)
        added = sum(1 for l in ours.splitlines() if l.startswith("+") and not l.startswith("+++"))
        removed = sum(1 for l in ours.splitlines() if l.startswith("-") and not l.startswith("---"))
        up = changed_lines(theirs)
        hs = hunks(ours)
        contested = 0
        for lead, trail in hs:
            anchors = [t for t in lead + trail if len(t) >= 4]
            if any(a in up for a in anchors):
                contested += 1
        rows.append({
            "path": path,
            "added": added,
            "removed": removed,
            "hunks": len(hs),
            "contested": contested,
            "upstream_added_lines": len(up),
        })
    return rows


def fmt(rows):
    head = f"{'file':44} {'ours +':>7} {'ours -':>7} {'hunks':>6} {'contested':>10} {'upstream +':>11}"
    lines = [head, "-" * len(head)]
    for r in rows:
        lines.append(
            f"{r['path']:44} {r['added']:7} {r['removed']:7} {r['hunks']:6} "
            f"{r['contested']:10} {r['upstream_added_lines']:11}"
        )
    tot = {k: sum(r[k] for r in rows) for k in ("added", "removed", "hunks", "contested", "upstream_added_lines")}
    lines.append("-" * len(head))
    lines.append(
        f"{'TOTAL':44} {tot['added']:7} {tot['removed']:7} {tot['hunks']:6} "
        f"{tot['contested']:10} {tot['upstream_added_lines']:11}"
    )
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--repo", default=".")
    ap.add_argument("--upstream-range", required=True,
                    help="A..B: upstream's recent movement in these files, used as the heat map")
    ap.add_argument("--base", required=True, help="tracked target tag: our delta is measured against it")
    ap.add_argument("--tip", default="HEAD")
    ap.add_argument("--paths-from", help="file holding one path per line; default: the ten seam paths")
    args = ap.parse_args(argv)

    default_paths = [
        "Cargo.lock",
        "crates/doc/src/document.rs",
        "crates/doc/src/format.rs",
        "crates/engine/Cargo.toml",
        "crates/engine/src/lib.rs",
        "crates/kernel/src/step_in/tests.rs",
        "crates/ui-egui/src/context_menu.rs",
        "crates/ui-egui/src/lib.rs",
        "crates/ui-egui/src/test_support.rs",
        "crates/ui-egui/src/workspace.rs",
    ]
    if args.paths_from:
        with open(args.paths_from, encoding="utf-8") as fh:
            paths = [l.strip() for l in fh if l.strip()]
    else:
        paths = default_paths
    rows = report(args.repo, args.base, args.upstream_range, args.tip, paths)
    print(fmt(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
