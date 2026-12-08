//! **Reading a design the CAM fork saved.**
//!
//! The fork split from upstream at published format 48 and stamped the CAM change bundle as its
//! own format 49, naming every change of the bundle in `format_pending`. Upstream kept numbering
//! from 49 with changes of its own, so the number in a fork design means something different
//! here. Reading it as 49 would skip upstream's own 49 and then run the bundle a second time over
//! a design that already has it.
//!
//! So a design that declares that one number and names changes this build also knows is read as
//! upstream's 48: every name still travels beside it, so each bundle change counts as applied and
//! none runs twice, and the numbered steps above 48 run the way they run on any design of that
//! age. Anything else — another number, an unknown name, no list — is left exactly as declared.
//!
//! This lives here rather than inside `format.rs` because it is the port's own reading rule, not
//! upstream's format: `format.rs` decides what a file says, and this module decides what a number
//! *means* when it came from the fork.

/// The format the CAM fork published: one past upstream's last published format at the fork point.
///
/// The fork split from upstream at published format 48 and stamped its CAM change bundle as 49.
pub(crate) const CAM_FORK_PUBLISHED: u32 = 49;

/// Upstream's last published format at the fork point: what a fork design is really based on.
///
/// The bundle took exactly one format step, so this is one below [`CAM_FORK_PUBLISHED`].
pub(crate) const CAM_FORK_BASED_ON: u32 = CAM_FORK_PUBLISHED - 1;

/// The version a design's declared `(version, applied)` really is, and whether it was rebased.
pub(crate) fn rebase_cam_fork(version: u32, applied: Option<&[String]>) -> (u32, bool) {
    if version != CAM_FORK_PUBLISHED {
        return (version, false);
    }
    let Some(names) = applied else { return (version, false) };
    if names.is_empty() {
        return (version, false);
    }
    let known = crate::format::pending_names();
    if !names.iter().all(|name| known.contains(name)) {
        return (version, false);
    }
    (CAM_FORK_BASED_ON, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A design the CAM fork saved names upstream's last published format plus the CAM bundle.
    /// Read it as the upstream format so upstream's own numbered steps above that point run, and
    /// so the bundle — named beside it — never runs a second time. Anything not in that shape is
    /// left exactly as the file declares it.
    #[test]
    fn a_design_the_cam_fork_saved_is_read_as_the_upstream_format_it_is_based_on() {
        let bundle: Vec<String> = crate::format::pending_names();
        assert!(!bundle.is_empty(), "this build must still carry the CAM bundle as pending changes");
        let names = Some(bundle.as_slice());
        let (version, rebased) = rebase_cam_fork(CAM_FORK_PUBLISHED, names);
        assert_eq!(version, CAM_FORK_BASED_ON, "the fork's 49 is upstream's 48");
        assert!(rebased);

        // An unknown name is a design from some other fork: leave it alone rather than pretend.
        let stranger = Some(vec!["not-a-change-this-build-knows".to_string()]);
        assert_eq!(rebase_cam_fork(CAM_FORK_PUBLISHED, stranger.as_deref()), (CAM_FORK_PUBLISHED, false));
        // A design with no list, or another number, is untouched.
        assert_eq!(rebase_cam_fork(CAM_FORK_PUBLISHED, None), (CAM_FORK_PUBLISHED, false));
        assert_eq!(rebase_cam_fork(CAM_FORK_PUBLISHED + 1, names), (CAM_FORK_PUBLISHED + 1, false));
    }
}
