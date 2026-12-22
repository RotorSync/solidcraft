//! Stateless calibration commands. No access to document setters.
use super::*;
use cam_post::calibration::{CalibrationManifest, Dialect, Limits};
use serde_json::json;

pub(super) fn solve(_: &mut Session, v: &Value) -> Result<Value> {
    let q: cam_core::calibration::Measurements =
        serde_json::from_value(v.clone()).map_err(|e| bad("cam.probe.solve", e.to_string()))?;
    let signs = solidcraft_doc::cam::CamCorner::parse(q.corner.as_deref().unwrap_or("front_left"))
        .map(|c| c.signs());
    Ok(q.solve(signs))
}

pub(super) fn plan(s: &mut Session, v: &Value) -> Result<Value> {
    const CMD: &str = "cam.probe.plan";
    let m: CalibrationManifest =
        serde_json::from_value(v.clone()).map_err(|e| bad(CMD, e.to_string()))?;
    let id = if m.dialect == Dialect::CarveraStock {
        "carvera_c1_stock"
    } else {
        "carvera_c1"
    };
    // machine.set changes the live job/profile without rewriting the saved setup.
    let p = if m.dialect != Dialect::Grbl && (s.cam.is_some() || s.cam_machine.is_some()) {
        crate::cmd::machine::active(s)?
    } else {
        let saved = s.doc.cam.as_ref().map(|c| c.machine.as_str()).filter(|x| !x.is_empty());
        let profile = if m.dialect == Dialect::Grbl { id } else { saved.unwrap_or(id) };
        crate::machine::profile(profile).map_err(EngineError::Other)?
    };
    if p.id != id {
        return Err(bad(CMD, "dialect conflicts with active machine"));
    }
    let limits = Limits {
        travel: [p.travel.x, p.travel.y, p.travel.z],
        accel: p.feeds.acceleration_xyz.unwrap_or(0.),
        park: p.rotary.as_ref().map(|r| [r.park_z, r.safe_y]),
        jaw: p
            .rotary
            .as_ref()
            .and_then(|r| r.chuck.as_ref())
            .map(|c| c.jaws.proud),
    };
    let text = m.render(limits).map_err(|e| bad(CMD, e.to_string()))?;
    crate::cmd::cam_readback::validate_calibration(&text, &m, &p).map_err(EngineError::Other)?;
    Ok(json!({"mode":m.mode,"manifest":m,"gcode":text,"readback":"passed"}))
}
