//! The post-processor interface.
//!
//! Everything above this line is machine-independent: coordinates in the stock frame,
//! cutter-centre moves, arcs described by their centre. Deciding how a `G2` is spelled, what
//! the header says, whether the machine wants a work offset, and how the spindle is
//! started belongs to the post. That ownership is deliberate — the Carvera dialect already
//! exists in production tooling elsewhere in this workshop, and a second, subtly different
//! dialect invented here would be a liability.
//!
//! [`StubPost`] is not a dialect. It exists so the CLI can prove the plumbing end to end
//! while the real post is owned by another crate; the numbers in the output are real, the
//! G-code is not.

use std::fmt::Write as _;

use crate::error::Result;
use crate::model::{Operation, Toolpath};

/// A machine dialect.
pub trait PostProcessor {
    /// Short name, for logs and for `machine.post` in the document.
    fn name(&self) -> &str;

    /// Everything before the first operation: unit mode, work offset, spindle, safe Z.
    fn header(&self, job: &Toolpath) -> Result<String>;

    /// One operation, in this post's dialect.
    fn body(&self, job: &Toolpath, op: &Operation) -> Result<String>;

    /// Everything after the last operation: spindle off, retract, program end.
    fn footer(&self, job: &Toolpath) -> Result<String>;

    /// A whole program.
    fn render(&self, job: &Toolpath) -> Result<String> {
        let mut out = self.header(job)?;
        for op in &job.operations {
            out.push_str(&self.body(job, op)?);
        }
        out.push_str(&self.footer(job)?);
        Ok(out)
    }
}

/// Render a job with a post.
pub fn render(post: &dyn PostProcessor, job: &Toolpath) -> Result<String> {
    post.render(job)
}

/// A stand-in post that prints the move as a comment-bearing line list.
pub struct StubPost;

impl PostProcessor for StubPost {
    fn name(&self) -> &'static str {
        "stub"
    }

    fn header(&self, job: &Toolpath) -> Result<String> {
        Ok(format!(
            "(solidcraft-cam stub post: {} operations, stock {}x{}x{} mm)\n",
            job.operations.len(),
            job.stock.size[0],
            job.stock.size[1],
            job.stock.size[2]
        ))
    }

    fn body(&self, _job: &Toolpath, op: &Operation) -> Result<String> {
        let mut out = format!(
            "(op {} {} with {}: {} segments)\n",
            op.id,
            op.kind.as_str(),
            op.tool,
            op.segments.len()
        );
        for seg in &op.segments {
            let [x, y, z] = seg.to();
            match seg {
                crate::model::Segment::Rapid { .. } => {
                    let _ = writeln!(out, "G0 X{x:.3} Y{y:.3} Z{z:.3}");
                }
                crate::model::Segment::Feed { feed, .. } => {
                    let _ = writeln!(out, "G1 X{x:.3} Y{y:.3} Z{z:.3} F{feed:.0}");
                }
                crate::model::Segment::Arc { arc, .. } => {
                    let [i, j] = arc.center;
                    let g = if arc.clockwise { "G2" } else { "G3" };
                    let _ = writeln!(out, "{g} X{x:.3} Y{y:.3} I{i:.3} J{j:.3}");
                }
            }
        }
        Ok(out)
    }

    fn footer(&self, _job: &Toolpath) -> Result<String> {
        Ok("(end of stub program)\n".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Stock;
    use crate::tool::Tool;

    fn tiny_job() -> Toolpath {
        let mut job = Toolpath::new(Stock::new([10.0, 10.0, 2.0], "pvc_foam"), vec![Tool::default_flat()]);
        job.operations.push(Operation {
            id: "op1".into(),
            kind: crate::model::OpType::Pocket,
            tool: "T1".into(),
            settings: crate::tool::Settings::default(),
            segments: vec![
                crate::model::Segment::Rapid {
                    to: [0.0, 0.0, 10.0],
                },
                crate::model::Segment::Feed {
                    to: [1.0, 2.0, -1.0],
                    feed: 500.0,
                    air_reentry: false,
                },
            ],
            direction: None,
            entries: Vec::new(),
        });
        job
    }

    #[test]
    fn a_post_renders_header_body_and_footer() {
        let job = tiny_job();
        let text = render(&StubPost, &job).expect("render");
        assert!(text.contains("stub post"));
        assert!(text.contains("op op1 pocket"));
        assert!(text.contains("G0 X0.000 Y0.000 Z10.000"));
        assert!(text.contains("F500"));
        assert!(text.contains("end of stub program"));
    }
}