//! `exec`'s payload is a file or a stream, not a command line.
//!
//! The report: a large toolpath — a trace's `path`, a list of operations — overflowed the
//! platform's command line, and the workaround was shell-dependent quoting. `exec ... --in FILE`,
//! `--in -` (stdin) and `@FILE` hand the same bytes to the same parser, whatever their size.
//!
//! The premise is measured, not assumed: Linux caps one argument at 128 KiB (`MAX_ARG_STRLEN`), so
//! a payload over that size cannot be passed positionally at all. Below, the same oversized payload
//! is sent three ways: positionally (refused by the kernel), through a file and through stdin
//! (both reach the engine, which answers in its own words). A truncated read would be a JSON
//! syntax error instead — `cam.toolpath.add` validates the whole document before it looks at the
//! session, so its refusal proves the payload arrived entire.

use std::io::Write as _;
use std::process::{Command, Stdio};

use serde_json::{Value, json};

/// Linux's `MAX_ARG_STRLEN`: one argument may not exceed this many bytes.
const ARG_LIMIT: usize = 131_072;

/// A trace path of `segments` pieces — far more than a command line can carry.
fn long_trace(segments: usize) -> Value {
    let mut pieces = Vec::with_capacity(segments);
    for i in 0..segments {
        let x0 = (i % 40) as f64 * 0.5;
        let x1 = ((i + 739) % 40) as f64 * 0.5;
        pieces.push(json!({
            "kind": "line",
            "from": [x0, 0.037],
            "to": [x1, 0.071]
        }));
    }
    json!({ "op": "trace", "depth": 0.217, "side": "on", "path": pieces })
}

fn scratch(name: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("solidcraft-exec-payload-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&d).expect("a scratch dir");
    d
}

#[test]
fn an_oversized_payload_goes_in_through_a_file_or_a_stream() {
    let params = long_trace(6_003);
    let text = serde_json::to_string(&params).expect("the payload serialises");
    assert!(
        text.len() > ARG_LIMIT * 2,
        "the fixture is only {} bytes, so it does not prove the command line is the wrong pipe",
        text.len()
    );

    // 1. **The premise.** One argument this long cannot be delivered: the kernel refuses the exec.
    let refused = Command::new(env!("CARGO_BIN_EXE_solidcraft-cli")).args(["exec", "cam.toolpath.add", &text]).output();
    match refused {
        Ok(out) => assert!(
            !out.status.success(),
            "a {}-byte argument reached the process, so this platform's command line is not the limit under test",
            text.len()
        ),
        Err(e) => assert!(
            e.to_string().to_lowercase().contains("argument") || e.raw_os_error() == Some(7),
            "the oversized argument failed for some other reason: {e}"
        ),
    }

    // 2. **Through a file.** The same bytes, the same parser, then the engine's own answer.
    let dir = scratch("file");
    let path = dir.join("payload.json");
    std::fs::write(&path, &text).expect("the payload is written");
    let out = Command::new(env!("CARGO_BIN_EXE_solidcraft-cli"))
        .args(["exec", "cam.toolpath.add", "--in"])
        .arg(&path)
        .output()
        .expect("the CLI runs");
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(
        said.contains("there is no CAM job yet"),
        "a payload read from a file did not arrive whole: {}",
        said.trim()
    );

    // 3. **Through a stream.** No file at all: stdin, the way a pipe or a heredoc hands it over.
    let mut child = Command::new(env!("CARGO_BIN_EXE_solidcraft-cli"))
        .args(["exec", "cam.toolpath.add", "--in", "-"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("the CLI starts");
    child.stdin.as_mut().expect("stdin").write_all(text.as_bytes()).expect("the payload is piped");
    drop(child.stdin.take());
    let out = child.wait_with_output().expect("the CLI finishes");
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(
        said.contains("there is no CAM job yet"),
        "a payload read from stdin did not arrive whole: {}",
        said.trim()
    );

    // 4. **The short spelling**, `@FILE`, is the same read.
    let out = Command::new(env!("CARGO_BIN_EXE_solidcraft-cli"))
        .args(["exec", "cam.toolpath.add"])
        .arg(format!("@{}", path.display()))
        .output()
        .expect("the CLI runs");
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(said.contains("there is no CAM job yet"), "`@FILE` did not read the payload: {}", said.trim());

    // 5. **Both pipes at once is one payload too many**: refused in words, not silently preferring one.
    let out = Command::new(env!("CARGO_BIN_EXE_solidcraft-cli"))
        .args(["exec", "cam.toolpath.add", "{}", "--in"])
        .arg(&path)
        .output()
        .expect("the CLI runs");
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(said.contains("not both"), "two payloads named at once were not refused: {}", said.trim());
}
