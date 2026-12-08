//! Two guards on the headless frame helpers: a frame's texture changes are applied or cleared
//! before it is dropped, and no test draws a frame and forgets it.
//!
//! Kept out of `test_support.rs`, which upstream edits beside its own fixtures: this file is the
//! port's own guard and carries no upstream lines at all.

use crate::test_support::frame;

#[test]
fn a_headless_frame_clears_the_texture_changes_it_cannot_upload() {
    // A fresh context's first frame builds the font atlas, so that frame really does carry a
    // `TexturesDelta`: dropping it unapplied is what epaint panics on, so `frame` must clear it.
    let raw_ctx = egui::Context::default();
    let mut raw = raw_ctx.run_ui(egui::RawInput::default(), |ui| {
        ui.label("atlas");
    });
    let deltas = raw.textures_delta.set.len() + raw.textures_delta.free.len();
    raw.textures_delta.clear();
    assert!(deltas > 0, "the first frame on a fresh context uploads its font atlas");

    let ctx = egui::Context::default();
    let out = frame(&ctx, egui::RawInput::default(), |ui| {
        ui.label("atlas");
    });
    assert_eq!(
        out.textures_delta.set.len() + out.textures_delta.free.len(),
        0,
        "the helper applies nothing, so it leaves nothing to drop"
    );
}

/// `run_ui` hands back a `FullOutput` whose `TexturesDelta` epaint panics on if it is dropped
/// unapplied ("Dropped TexturesDelta with N unapplied deltas"), and a headless frame has nowhere
/// to apply it. Only an explicit `clear()` avoids that. Draw through [`frame`] or [`frame_at`],
/// which clear on purpose; a test that calls `run_ui` itself must clear the delta of the frame it
/// binds, or it panics the day that frame carries the font atlas.
#[test]
fn no_test_drops_a_frames_texture_changes() {
    fn rust_files(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
        for entry in std::fs::read_dir(dir).unwrap().flatten() {
            let path = entry.path();
            if path.is_dir() {
                rust_files(&path, out);
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push(path);
            }
        }
    }

    /// The name on the left of the line's assignment (`let mut out = x` -> `out`), if it assigns.
    /// Comparison operators are not assignments; the last one wins, so a closure body on the same
    /// line as a `let` still names the `let`'s binding.
    fn assigned(line: &str) -> Option<&str> {
        let bytes = line.as_bytes();
        let mut at = None;
        for (i, _) in line.match_indices('=') {
            let before = if i > 0 { bytes[i - 1] } else { b' ' };
            let after = bytes.get(i + 1).copied().unwrap_or(b' ');
            if matches!(before, b'=' | b'!' | b'<' | b'>') || after == b'=' {
                continue;
            }
            at = Some(i);
        }
        let token = line.get(..at?)?.split_whitespace().last()?;
        let end = token.find(|c: char| !(c.is_alphanumeric() || c == '_')).unwrap_or(token.len());
        (end > 0).then(|| &token[..end])
    }

    /// The name the frame is bound to: on its own line, or on the line its expression starts on
    /// (`let mut out = ctx` + `.run_ui(…)`).
    fn bound(text: &str, call: usize) -> Option<&str> {
        let start = text[..call].rfind('\n').map_or(0, |i| i + 1);
        let end = text[call..].find('\n').map_or(text.len(), |i| call + i);
        let line = &text[start..end];
        if let Some(name) = assigned(&line[..line.find("run_ui(").unwrap_or(line.len())]) {
            return Some(name);
        }
        let mut at = start;
        for _ in 0..6 {
            if at == 0 {
                return None;
            }
            let prev_end = at - 1;
            let prev_start = text[..prev_end].rfind('\n').map_or(0, |i| i + 1);
            let prev = &text[prev_start..prev_end];
            let trimmed = prev.trim();
            if trimmed.ends_with(';') || trimmed.ends_with('{') || trimmed.ends_with('}') {
                return None;
            }
            if let Some(name) = assigned(prev) {
                return Some(name);
            }
            at = prev_start;
        }
        None
    }

    /// The expression the call belongs to: its `(` to its `;`, across `.method()` continuation lines.
    fn expression(text: &str, open: usize) -> &str {
        let bytes = text.as_bytes();
        let mut depth = 0usize;
        for i in open..bytes.len() {
            match bytes[i] {
                b'(' | b'[' | b'{' => depth += 1,
                b')' | b']' | b'}' => depth = depth.saturating_sub(1),
                b';' if depth == 0 => return &text[open..i + 1],
                b'\n' if depth == 0 && !text[i + 1..].trim_start().starts_with('.') => return &text[open..i + 1],
                _ => {}
            }
        }
        &text[open..]
    }

    // These two clear on their callers' behalf.
    const HELPERS: [&str; 2] = ["test_support.rs", "scenario.rs"];
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut files = Vec::new();
    rust_files(&root, &mut files);
    let (mut sites, mut offenders) = (0, Vec::new());
    for file in &files {
        if file.file_name().and_then(|n| n.to_str()).is_some_and(|n| HELPERS.contains(&n)) {
            continue;
        }
        let text = std::fs::read_to_string(file).unwrap().replace("\r\n", "\n");
        for (call, _) in text.match_indices("run_ui(") {
            let line = text[..call].rfind('\n').map_or(0, |i| i + 1);
            if text[line..call].contains("//") {
                continue;
            }
            sites += 1;
            let done = expression(&text, call + "run_ui".len());
            if done.contains("textures_delta") && done.contains("clear()") {
                continue;
            }
            let at = format!("{}:{}", file.display(), text[..call].matches('\n').count() + 1);
            match bound(&text, call) {
                // A frame returned to its caller (a `-> FullOutput` tail): that caller clears it.
                None => {}
                Some("_") => offenders.push(format!("{at}: the frame is discarded (`let _ = ctx.run_ui(…)`)")),
                Some(name) if text.contains(&format!("{name}.textures_delta.clear()")) => {}
                Some(name) => offenders.push(format!("{at}: `{name}` is never cleared")),
            }
        }
    }
    assert!(files.len() > 100, "the source tree was scanned ({} files)", files.len());
    assert!(sites > 100, "the scan found the frames tests draw ({sites})");
    assert!(
        offenders.is_empty(),
        "a frame dropped with its texture changes panics epaint; clear the delta, or draw through test_support::frame:\n{}",
        offenders.join("\n")
    );
}
