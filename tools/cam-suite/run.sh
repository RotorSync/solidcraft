#!/usr/bin/env bash
# SolidCraft CAM Test Suite Runner
# Runs cam-core, post, and solidcraft-engine CAM suite tests via the machine build lock (cargo.sh),
# parses cargo test output, and prints pass/fail/unsupported counts per category (A..O) plus
# baseline estimated cycle times.
#
# Usage:
#   tools/cam-suite/run.sh           # Run full suite (cam-core + post + solidcraft-engine)
#   tools/cam-suite/run.sh --fast    # Run cam-core + post only (skip heavy engine build)

set -u

CARGO_SH="${CAM_SUITE_CARGO:-/home/austin/agent-tools/antigravity/camjob/cargo.sh}"  # on the Mac mini: CAM_SUITE_CARGO=~/agent-tools/antigravity/camjob/cargo.sh (mini.sh suite sets it)
SKIP_ENGINE=0
LOG_DIR=""
while [ "$#" -gt 0 ]; do
    case "$1" in
        "") shift ;;
        --fast) SKIP_ENGINE=1; shift ;;
        --log-dir) LOG_DIR="$2"; shift 2 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [ -n "$LOG_DIR" ]; then
    mkdir -p "$LOG_DIR"
    TMPDIR_RUN="$LOG_DIR"
else
    TMPDIR_RUN="$(mktemp -d)"
    trap 'rm -rf "$TMPDIR_RUN"' EXIT
fi

LOG_CORE="$TMPDIR_RUN/cam-core.log"
LOG_POST="$TMPDIR_RUN/post.log"
LOG_ENG="$TMPDIR_RUN/engine.log"

echo "=== [1/3] Running cam-core CAM suite (release mode for fine 0.025-0.05 mm sim) ==="
"$CARGO_SH" test --manifest-path vendor/solidcraft-cam/cam-core/Cargo.toml --release --test suite -- --show-output >"$LOG_CORE" 2>&1
RC_CORE=$?

echo "=== [2/3] Running post-processor CAM suite (Categories J & O) ==="
"$CARGO_SH" test --manifest-path vendor/solidcraft-cam/post/Cargo.toml --release --test cam_suite_post >"$LOG_POST" 2>&1
RC_POST=$?

RC_ENG=0
if [ "$SKIP_ENGINE" -eq 0 ]; then
    echo "=== [3/3] Running solidcraft-engine CAM suite (Categories H, L, O) ==="
    "$CARGO_SH" test --release -p solidcraft-engine --test cam_suite_engine >"$LOG_ENG" 2>&1
    RC_ENG=$?
else
    echo "=== [3/3] Skipping solidcraft-engine (--fast) ==="
    : >"$LOG_ENG"
fi

python3 - "$LOG_CORE" "$LOG_POST" "$LOG_ENG" <<'PY'
import re, sys
from collections import defaultdict

CAT_NAMES = {
    "A": "2D Profiles",
    "B": "Pockets & Islands",
    "C": "3D Relief / Surfacing",
    "D": "Chamfers & Countersinks",
    "E": "Engraving & V-Carve",
    "F": "Thread Milling",
    "G": "Drilling / Peck / Bore / Orbit",
    "H": "Deburr / Edge-Break",
    "I": "Rocket Components",
    "J": "4th-Axis Rotary & A-Isolation",
    "K": "Thin Walls & Tiny Features",
    "L": "Multi-Op Sequencing & Flips",
    "M": "Undercut & Side-Cutting Tools",
    "N": "Motion Efficiency & Speed",
    "O": "Carvera Output Rules",
}

results = {}       # test_name -> "ok" | "FAILED"
failure_msgs = {}  # test_name -> first panic/assertion message
baselines = []

test_re = re.compile(r"^test\s+([A-Za-z0-9_:]+)\s+\.\.\.\s+(ok|FAILED|ignored)\s*$")
hdr_re = re.compile(r"^----\s+([A-Za-z0-9_:]+)\s+stdout\s+----\s*$")

for path in sys.argv[1:]:
    text = open(path, encoding="utf-8", errors="replace").read()
    lines = text.splitlines()
    cur_fail = None
    buf = []
    for line in lines:
        if "CYCLE_TIME_BASELINE:" in line:
            b = line.split("CYCLE_TIME_BASELINE:", 1)[1].strip()
            if b not in baselines:
                baselines.append(b)
        m = test_re.match(line.strip())
        if m:
            full, status = m.group(1), m.group(2)
            short = full.split("::")[-1]
            results[short] = status
            continue
        hm = hdr_re.match(line.strip())
        if hm:
            if cur_fail and buf:
                failure_msgs[cur_fail] = "\n".join(buf)
            cur_fail = hm.group(1).split("::")[-1]
            buf = []
            continue
        if cur_fail is not None:
            if line.startswith("failures:") or line.startswith("test result:"):
                failure_msgs[cur_fail] = "\n".join(buf)
                cur_fail = None
                buf = []
            else:
                buf.append(line)
    if cur_fail and buf:
        failure_msgs[cur_fail] = "\n".join(buf)

by_cat = defaultdict(lambda: {"ok": 0, "fail": 0, "unsupported": 0, "tests": []})
for name, status in sorted(results.items()):
    cat = name[0].upper() if name else "?"
    msg = failure_msgs.get(name, "")
    is_unsup = (status == "FAILED") and ("UNSUPPORTED:" in msg)
    if status == "ok":
        by_cat[cat]["ok"] += 1
    elif is_unsup:
        by_cat[cat]["unsupported"] += 1
    else:
        by_cat[cat]["fail"] += 1
    by_cat[cat]["tests"].append((name, status, is_unsup, msg))

print()
print("========================================================================================")
print("                         SolidCraft CAM Test Suite Results                              ")
print("========================================================================================")
print(f"{'Cat':<4} {'Area':<31} {'Total':>5} {'Pass':>5} {'Fail':>5} {'Unsup':>6} {'Pass%':>7}")
print("-" * 88)

tot_all = tot_ok = tot_fail = tot_unsup = 0
for cat in sorted(CAT_NAMES.keys()):
    d = by_cat[cat]
    t = d["ok"] + d["fail"] + d["unsupported"]
    tot_all += t
    tot_ok += d["ok"]
    tot_fail += d["fail"]
    tot_unsup += d["unsupported"]
    pct = f"{100.0 * d['ok'] / t:5.1f}%" if t else "  n/a"
    print(f" {cat:<3} {CAT_NAMES[cat]:<31} {t:>5} {d['ok']:>5} {d['fail']:>5} {d['unsupported']:>6} {pct:>7}")

print("-" * 88)
pct_all = f"{100.0 * tot_ok / tot_all:5.1f}%" if tot_all else "  n/a"
print(f" ALL {'TOTAL':<31} {tot_all:>5} {tot_ok:>5} {tot_fail:>5} {tot_unsup:>6} {pct_all:>7}")
print("========================================================================================")

if baselines:
    print("\nBaseline Estimated Cycle Times (estimate.rs, Carvera C1 150 mm/s^2, 0.01 mm JD):")
    for b in baselines:
        print(f"  - {b}")

real_failures = [
    (cat, name, msg)
    for cat in sorted(CAT_NAMES.keys())
    for (name, status, is_unsup, msg) in by_cat[cat]["tests"]
    if status == "FAILED" and not is_unsup
]
if real_failures:
    print(f"\nReal Failures ({len(real_failures)}):")
    for cat, name, msg in real_failures:
        # Extract first meaningful panic/assertion line
        reason = ""
        for l in msg.splitlines():
            ls = l.strip()
            if (
                ls
                and not ls.startswith("thread ")
                and not ls.startswith("note:")
                and not ls.startswith("stack backtrace")
                and not ls.startswith("CYCLE_TIME_BASELINE:")
            ):
                reason = ls
                break
        if not reason:
            reason = msg.strip().splitlines()[0] if msg.strip() else "(no stdout)"
        print(f"  [{cat}] {name}: {reason[:220]}")
PY

if [ "$RC_CORE" -ne 0 ] || [ "$RC_POST" -ne 0 ] || [ "$RC_ENG" -ne 0 ]; then
    exit 1
fi
exit 0
