# solidcraft-cam (vendored CAM engine)

Copy of the CAM engine from the sibling `solidcraft-cam` repository, so a clean clone of
this workspace builds without it. Wired in as ordinary path dependencies in the root
`Cargo.toml` (`cam-core`, and `post` renamed `cam-post`), not through `[patch.crates-io]`:
these crates are not published and nothing upstream of us depends on the same names.

| directory | upstream | what it is |
|---|---|---|
| `cam-core/` | `solidcraft-cam/crates/cam-core` | 2.5D toolpath generation: face, pocket, contour, drill, bore, adaptive; the `toolpath.json` contract |
| `post/` | `solidcraft-cam/crates/post` | `toolpath.json` -> G-code (Makera Carvera dialect, GRBL) |

`BRIEF.md` and `carvera-dialect.md` are the upstream documents the contract and the post
are written against; they are copied here so the rules travel with the code.

## What changed in the copy

Only each crate's `[package]` and `[dependencies]` package block: upstream inherits
version, edition, `license.workspace` and `publish` from its own workspace, and names came
from that workspace's comments. No source line changed. The vendored source is verbatim,
including upstream's own file-level tests, which run as part of this workspace's build
(`cargo test -p cam-core`, `cargo test -p post`).

The `post` crate's `tests/` and `examples/` are copied too. They were missing from the
first copy, so `cargo test -p post` ran zero tests while this file claimed it ran the
suite; a copy that omits the tests cannot tell you the post still writes what it wrote.
`examples/render.rs` is the measurement tool: `cargo run -p post --example render --
<job.json> carvera [--chords|--arcs] [--g54]`.

## Syncing

```sh
rsync -a --delete ~/solidcraft-cam/crates/cam-core/src/    vendor/solidcraft-cam/cam-core/src/
rsync -a --delete ~/solidcraft-cam/crates/post/src/        vendor/solidcraft-cam/post/src/
rsync -a --delete ~/solidcraft-cam/crates/post/tests/      vendor/solidcraft-cam/post/tests/
rsync -a --delete ~/solidcraft-cam/crates/post/examples/   vendor/solidcraft-cam/post/examples/
cp ~/solidcraft-cam/docs/BRIEF.md ~/solidcraft-cam/docs/carvera-dialect.md vendor/solidcraft-cam/
```

then re-apply the `[package]` block from the file's own header comment. Never edit the
vendored `src/` here: a fix belongs upstream, then a re-sync (the same rule `vendor/`
follows for the truck crates).

## Licence

MIT OR Apache-2.0, the same dual licence as this workspace (`LICENSE-MIT`,
`LICENSE-APACHE`), by the same author. Nothing here is third-party code.