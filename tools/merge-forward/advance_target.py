#!/usr/bin/env python3
"""Record a deliberate advance of the upstream target.

Advancing is never ambient: the tag must already be an ancestor of the tracked
branch tip, and the kanban card that authorised the work must be named.  The
record is what the drift line, the attempt runner and the release gate read.

Usage:
  advance_target.py --to v0.45.0-rc.4 --card t_abc123 [--note "..."]
"""

from __future__ import annotations

import argparse
import json
import sys

import mfcommon as mf


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--repo")
    ap.add_argument("--to", required=True, help="tag that has been landed")
    ap.add_argument("--card", required=True,
                    help="kanban card id that authorised/executed the merge")
    ap.add_argument("--note", default="")
    ap.add_argument("--agency", default="coding",
                    help="who performed the merge (profile or person)")
    args = ap.parse_args(argv)

    repo = mf.find_tree(args.repo)
    cfg = mf.load_config(repo)

    try:
        tag_sha = mf.rev(repo, args.to)
    except mf.GitError:
        mf.die(f"tag {args.to} is not present locally; fetch it first")

    branch = cfg["tracked_branch"]
    tip = mf.rev(repo, branch)
    if not mf.is_ancestor(repo, tag_sha, tip):
        mf.die(f"{args.to} ({tag_sha[:9]}) is NOT an ancestor of {branch} "
               f"({tip[:9]}); merge it before recording the advance", 3)
    old_key = mf.version_key(cfg["target_tag"])
    new_key = mf.version_key(args.to)
    if not new_key:
        mf.die(f"{args.to} is not a version tag")
    if old_key and new_key <= old_key:
        mf.die(f"{args.to} is not newer than the tracked target "
               f"{cfg['target_tag']}")

    now = mf.iso()
    cfg["target_tag"] = args.to
    cfg["target_commit"] = tag_sha
    cfg.setdefault("advances", []).append({
        "tag": args.to,
        "tag_commit": tag_sha,
        "landed_as": tip,
        "branch": branch,
        "date": now,
        "by": args.agency,
        "card": args.card,
        "note": args.note,
    })
    cfg["last_success"] = {
        "tag": args.to,
        "commit": tag_sha,
        "merge_commit": tip,
        "date": now,
        "branches": [branch],
        "card": args.card,
        "evidence": "advance_target.py verified the tag is an ancestor of the "
                    "branch tip",
    }
    # a new base means the hotspot ledger starts fresh; old attempts stay on
    # disk as history but no longer count against the current target
    cfg["hotspots"] = []

    import merge_forward as mfm
    n = mfm.write_owned_paths(repo, cfg)
    mf.save_config(repo, cfg)
    print(json.dumps({
        "advanced_to": args.to,
        "tag_commit": tag_sha,
        "branch": branch,
        "branch_tip": tip,
        "card": args.card,
        "owned_paths_rewritten": n,
        "status": str(mf.state_dir(repo) / "STATUS.md"),
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
