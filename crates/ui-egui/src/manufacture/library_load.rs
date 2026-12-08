//! The tool library, read beside the window (#t_47b067ab).
//!
//! `tool.library` answers with 209 kB of JSON for the 126 tools this build ships, and the panel
//! used to ask for it on the frame that first drew the Setup page: 45-65 ms of a frame that was
//! otherwise laying out a panel, which is exactly when the page looks like it has hung.
//!
//! The catalogue is committed data — it cannot change under a running session — so it is read
//! once, on a worker, on the frame the Manufacture page first draws. The picker shows its
//! "Reading the tool library…" line for the frame or two before the answer lands instead of
//! holding the window for it, and a family click only ever filters what is already here.

use super::*;

/// A read of the library under way on a worker.
pub struct Reading {
    done: std::sync::mpsc::Receiver<Option<Library>>,
}

/// Start the library read if nothing has started it, and take up the answer when it lands.
///
/// Called every frame from [`SolveApp::logic`](crate::SolveApp::logic), so it costs a `try_recv`
/// once the library is here. Nothing is read until the Manufacture workspace is on screen: the
/// catalogue is wanted by that page's picker and by nothing else, and a session that never opens
/// CAM never pays for it.
pub fn library_tick(app: &mut SolveApp, ctx: &egui::Context) {
    if app.manufacture.library.is_some() {
        app.manufacture.reading = None;
        return;
    }
    if let Some(reading) = app.manufacture.reading.take() {
        match reading.done.try_recv() {
            Ok(library) => {
                app.manufacture.library_missing = library.is_none();
                app.manufacture.library = library;
            }
            // Still being read: draw what is there (the picker says so) and look again next frame.
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                app.manufacture.reading = Some(reading);
                ctx.request_repaint_after(std::time::Duration::from_millis(16));
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => app.manufacture.library_missing = true,
        }
        return;
    }
    // Read and could not be: the picker keeps saying it is reading rather than asking again on
    // every frame (a failed read used to re-run the 45-65 ms command on each frame that drew the
    // panel).
    if app.manufacture.library_missing {
        return;
    }
    // Nothing wants it until the page that draws the picker is on screen: a session that never
    // opens CAM never reads the catalogue.
    if !active(app) && app.manufacture.picker.is_none() {
        return;
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        // A worker of its own, so the frame that draws the page never pays for the reply. The
        // design is not touched: `tool.library` is about the build.
        let mut session = app.session.scratch();
        let (tx, done) = std::sync::mpsc::channel();
        let job = std::thread::Builder::new().name("tool-library".into()).spawn(move || {
            let _ = tx.send(library_of(&mut session));
        });
        if job.is_ok() {
            app.manufacture.reading = Some(Reading { done });
            ctx.request_repaint_after(std::time::Duration::from_millis(16));
            return;
        }
    }
    // The browser has no worker to read on, and neither has a host where no thread would start:
    // read it here, once, on the frame that first shows the workspace.
    let library = library_of(&mut app.session);
    app.manufacture.library_missing = library.is_none();
    app.manufacture.library = library;
}

/// Wait for the read to land, and nothing else.
///
/// For a script that drives the app frame by frame (`scenario::Harness`): it cannot sit through a
/// worker's own time, and a frame it drives must find the library where a person's window would
/// have found it by the second frame.
pub fn library_wait(app: &mut SolveApp) {
    let Some(reading) = app.manufacture.reading.take() else { return };
    let library = match reading.done.recv() {
        Ok(library) => library,
        Err(_) => None,
    };
    app.manufacture.library_missing = library.is_none();
    app.manufacture.library = library;
}