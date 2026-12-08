# Hosting: where SolidCraft is developed and built

Policy set 2026-11-24 by the operator: **the Mac mini is the primary development box**
for SolidCraft. The Linux laptop keeps only what needs the app or the operator's local
files (the egui app, posted `.nc`, job `.sc`).

## Machines

| | Mac mini (primary build/dev) | Linux laptop |
|---|---|---|
| Reach | `ssh mac-mini` (`user@192.168.68.203`) | local |
| Hardware | M4 Pro, 14 cores, 48 GiB, 430 GiB free | 30 GiB class laptop, `/` is the scarce disk |
| Clone | `/Users/user/solidcraft-src` (origin = the bare mirror) | `/home/austin/solidcraft-src` |
| Env | macOS 26.4, cargo/rustc 1.100.0, CLT only | cargo 1.100.0 |
| Gate | `~/heavy-mac.sh` (one build, disk floor 15 GiB) | `~/.hermes/scripts/heavy.sh` |

## Git topology (two-way, not an rsync copy)

- Bare mirror **on the Mac**: `/Users/user/git/solidcraft.git` (all 15 branches, 106 tags).
- From the Linux box that mirror is the remote **`mac-mini`**:
  `git push mac-mini --all` / `git push mac-mini --tags` (push in batches of ~20 tags;
  a single 106-tag push sometimes reports "remote failed to report status").
- The Mac clone `~/solidcraft-src` has `origin = /Users/user/git/solidcraft.git`, so a
  branch created on either side is fetched by the other. `origin` (GitHub) stays only
  in the Linux clone for upstream PRs.

## The pipeline: `~/sc.sh` (use this, not raw cargo)

`~/sc.sh` exists on **both** machines. The laptop's copy is the only entry point an agent
needs: it commits nothing but pushes your committed HEAD, checks it out on the Mac, runs
the work under the Mac's lock and brings results back.

```
~/sc.sh status                 # Mac tree/commit/lock/disk + last panel RESULT
~/sc.sh sync [branch]          # push HEAD -> mac mirror/<branch>, check it out there
~/sc.sh build <pkg>            # cargo build -p <pkg>   (Mac, gated, offline)
~/sc.sh test <pkg> [args...]   # cargo test -p <pkg>    (Mac, gated, offline)
~/sc.sh panel                  # cargo test -p solidcraft-engine --test cam_plan
~/sc.sh post <in.sc> <out.nc> [--setup a|b|both] [--cmds FILE] [--rebuild]
~/sc.sh logs | get <mac path>  # recent Mac build logs, or copy one down
```

Every verb except status/logs/get/sync syncs first, and `sync` refuses while the laptop
tree is dirty outside `vendor/`: the Mac builds committed code only. Values worth knowing:

| | |
|---|---|
| Mac script | `/Users/user/sc.sh` |
| Private build clone the script owns | `/Users/user/sc-work` (NOT `~/solidcraft-src`) |
| Target dir / build cache | `/Users/user/target-lane` |
| Panel log + `RESULT` line | `/Users/user/builds/panel-<stamp>.log` |
| Reports back to the laptop | `~/solidcraft-tools/programs/`, `~/solidcraft-tools/build-logs/` |

`sc.sh` never touches `~/solidcraft-src` on the Mac: other lanes move that clone's branch
and worktrees underneath you, and a result must belong to one commit.

Data flow, end to end:

```
Linux edits -> commit -> git push mac-mini HEAD:refs/heads/<lane>
  -> Mac: git fetch mirror && git checkout -B <lane> mirror/<lane>   (sc.sh sync/fetch)
  -> build/test/post on the Mac in ~/sc-work under the lock
  -> results and any .nc back via scp to ~/solidcraft-tools/
```

Exit codes from the Mac side: 75 BUSY, 76 tree dirty, 77 tree != pushed branch, 78 low
disk, 69 CLI build failed, 74 cargo running outside the gate.

## The gate: one build per machine, no exceptions

`~/heavy-mac.sh` takes `~/.build.lock` and refuses the second caller with 75. Its lock was
meaningless while a bare `cargo test --no-run` could run beside it, so since 2026-11-24:

1. **`~/bin/cargo` is a PATH shim** in front of `~/.cargo/bin` (via `~/.zshenv`), so a
   plain `cargo ...` in any shell takes the lock. Nested cargo calls made by the gated
   command inherit `SC_GATE_HELD=1` and pass straight through.
2. **`heavy-mac.sh` refuses with 74** when it finds a `cargo`/`rustc` process outside its
   own process tree, so even an absolute-path invocation is caught (best effort: it
   checks at acquisition, it cannot see one that starts later).

Override only for diagnosis: `HEAVY_ALLOW_UNMANAGED=1`, `SC_GATE_HELD=1`.

## Starting a lane on the Mac (manual, when you must)

```sh
ssh mac-mini
cd ~/sc-work                       # the sc.sh clone; never the shared solidcraft-src
SC_GATE_LOG=$HOME/builds/<task-id>.log cargo test -p solidcraft-engine --test cam_plan
```


## Rules

1. One build per machine. Two concurrent gated builds on the Mac: the second exits 75.
   Proven 2026-11-24 (pid + `BUSY` message, lock released on exit).
2. Do not compile in `~/solidcraft-src/target` on the Linux box unless the card is about
   the app or the operator's local files; `df /` on the laptop hovers at 10–30 GiB free.
3. A lane that passes on the Mac and fails on Linux is not a lane: run the same commit on
   both when a result is going to be quoted.
4. Git history is authoritative; the mirror is not a backup of the laptop's `.git` alone —
   `git fsck` it before pruning anything.
5. Security: key auth only (`PasswordAuthentication no` in
   `/etc/ssh/sshd_config.d/200-lan-only.conf`, firewall on). The login password is in
   `~/.secrets/macmini.env` on the laptop (mode 600) and must not be typed into chat,
   a command line, or a committed file.
