# Keeping this fork on the newest upstream

This tree is a port, not a fork of convenience.  It is stacked on an upstream
release tag, and staying current is a scheduled, verified operation.

**Start here: [`tools/merge-forward/README.md`](tools/merge-forward/README.md).**

Quick orientation:

- `tools/merge-forward/STATUS.md` -- tracked tag, last successful
  merge-forward, and how many commits / minor versions the newest upstream tag
  is ahead (also as one line in `tools/merge-forward/DRIFT`).
- `tools/merge-forward/target.json` -- the single record the tools read and
  write.
- `tools/merge-forward/owned-paths.txt` -- every file our layer touches; grow
  it deliberately, and treat a repeatedly conflicting file as a seam defect.
- `~/.hermes/scripts/solidcraft-merge-forward.sh` +
  `solidcraft-merge-forward.timer` (systemd user units) -- the weekly,
  non-destructive attempt.  It never merges into the working branch.
- `tools/merge-forward/release_gate.py` -- an AppImage may only be packed from
  a merge-forward commit whose exact per-suite test pass is stamped (the CAM
  suite **and** the kernel lib suite; see `tools/merge-forward/README.md`).
  The previous installed build stays in place until then.

Do not start an upstream bump by merging in the build tree.  Run
`merge_forward.py attempt`, read the conflict set, and do the resolution on a
card of its own.
