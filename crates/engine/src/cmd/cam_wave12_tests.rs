//! Flat setup access and staging. The external STEP is optional on developer
//! machines. The real-model runner separately requires it and checks both files.
use super::*;
use crate::cmd::cam_access::report;
use crate::cmd::cam_plan::plan_start_stock;

#[test]
fn wave12_flat_plate_and_through_holes_require_no_flip() {
    let mut s = through_plate();
    through_job(&mut s);
    let access = report(&s, s.cam.as_ref().unwrap(), &[], false);
    assert_eq!(access.required_setups, 1);
    assert!(!access.flip_required);
    assert!(access.required_features.iter().any(|f| f.kind == "through_hole" && f.side == "Either"));
}

#[test]
fn wave12_underside_blind_pocket_and_shallow_lettering_require_flip() {
    let mut s = pocketed_plate();
    run(&mut s, "solid.box", json!({"length":1.6,"width":0.25,"height":1.1,"corner":[60,20,-1],"body_name":"Stroke"}));
    run(&mut s, "solid.combine", json!({"target":"Step","tools":["Stroke"],"operation":"cut"}));
    let face = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face":{"body":"Step","index":face}}));
    let access = report(&s, s.cam.as_ref().unwrap(), &[], false);
    assert!(access.flip_required && !access.part_complete);
    assert_eq!(access.required_setups, 2);
    for d in [4., 0.1] {
        assert!(access.unmachined_features.iter().any(|f| f.side == "SideB" && near(f.depth_mm, d, 1e-6)));
    }
}

fn bracket() -> Option<Session> {
    let path = std::env::var("SOLIDCRAFT_HH_STEP").unwrap_or_else(|_| "/Users/user/cam-real-models/hh-hts-05.step".into());
    if !std::path::Path::new(&path).is_file() {
        return None;
    }
    let mut s = Session::default();
    let name = run(&mut s, "file.insert_step", json!({"path":path}))["bodies"][0].as_str().unwrap().to_string();
    s.selection = vec![crate::Sel::Body { name }];
    let mut tools = Vec::new();
    for (number, diameter, flute, down, over) in
        [(1, 3.175, 12., 1., 0.5), (2, 2., 10., 0.5, 0.4), (3, 1., 5., 0.3, 0.25), (4, 0.1, 0.4, 0.0125, 0.035)]
    {
        tools.push(json!({"number":number,"kind":"flat","diameter":diameter,"shank":3.175,"flutes":2,"flute_length":flute,"overall_length":38.,
            "rpm":10000,"feed":if number==4{40}else{400},"plunge":if number==4{10}else{120},"stepdown":down,"stepover":over}));
    }
    tools.push(json!({"number":6,"kind":"chamfer","diameter":3.175,"tip_angle":90,"tip_diameter":0.2,"flutes":2,"shank":3.175,
        "flute_length":12,"overall_length":38,"rpm":8000,"feed":450,"plunge":180,"stepdown":0.5,"stepover":0.4}));
    run(
        &mut s,
        "cam.job.create",
        json!({"stock":[40,28,2],"face_allowance":0,"material":"aluminum_6061","machine":"carvera_c1","tools":tools,"placements":[{},{"flip":true}]}),
    );
    Some(s)
}

#[test]
fn wave12_nested_centre_lead_in_and_modelled_chamfers_discovered() {
    let Some(s) = bracket() else { return };
    let access = report(&s, s.cam.as_ref().unwrap(), &[], false);
    let fs = &access.required_features;
    assert_eq!(fs.iter().filter(|f| f.kind == "countersink").count(), 4);
    assert!(fs.iter().any(|f| f.kind == "countersink" && near(f.depth_mm, 0.25, 1e-6) && near(f.diameter_mm.unwrap(), 2.1, 1e-6)));
    assert_eq!(fs.iter().filter(|f| f.kind == "perimeter_bevel" && near(f.depth_mm, 0.2, 1e-6)).count(), 2);
    assert_eq!(fs.iter().filter(|f| f.kind == "shallow_recess").count(), 9);
    assert!(fs.iter().any(|f| f.kind == "shallow_recess" && f.islands == 1));
}

#[test]
fn wave12_nonfinal_setup_retains_thin_bracket() {
    let Some(mut s) = bracket() else { return };
    let a = run(&mut s, "cam.plan", json!({"setup":0}));
    assert!(a["hold"]["first_unheld"].is_null());
    assert_eq!(a["hold"]["status"], "held");
    assert!(!a["ops"].as_array().unwrap().iter().any(|o| o["kind"] == "contour"));
    assert_eq!(a["part_complete"], false);
    assert_eq!(a["flip_required"], true);
}

#[test]
fn wave12_two_setup_preview_carries_staged_side_a_stock() {
    let Some(mut s) = bracket() else { return };
    let mut sequential = s.scratch();
    sequential.cam = s.cam.clone();
    run(&mut sequential, "cam.plan", json!({"setup":0}));
    run(&mut sequential, "cam.plan.accept", json!({}));
    let expected = plan_start_stock(&sequential, sequential.cam.as_ref().unwrap(), 1, "cam.plan").unwrap();
    let plan = run(&mut s, "cam.plan", json!({"scope":"part"}));
    assert!(s.cam.as_ref().unwrap().operations.is_empty());
    assert_eq!(plan["planned_setups"], 2);
    run(&mut s, "cam.plan.accept", json!({}));
    let actual = plan_start_stock(&s, s.cam.as_ref().unwrap(), 1, "cam.plan").unwrap();
    assert!(actual.carried());
    assert_eq!(expected.field().checksum(), actual.field().checksum());
    let (nx, ny) = actual.grid();
    assert_eq!(actual.grid(), expected.grid());
    let mut empty = 0;
    for i in 0..nx * ny {
        let band = actual.band(i);
        assert_eq!(band, expected.band(i));
        // Imported 2 mm walls can measure 1.9999999999999958 mm.
        if band.1 - band.0 <= 1e-8 {
            empty += 1;
        }
    }
    assert!(empty > 0);
}

#[test]
fn wave12_hh_hts_05_flip_detection_and_two_setup_flow() {
    let Some(mut s) = bracket() else { return };
    let plan = run(&mut s, "cam.plan", json!({"scope":"part","flip":{"axis":"x","mode":"auto"}}));
    assert_eq!(plan["required_setups"], 2);
    assert!(plan["ops"].as_array().unwrap().iter().all(|o| o["setup"] != 1 || o["kind"] != "bore"));
    run(&mut s, "cam.plan.accept", json!({}));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["part_complete"], true, "{} {} {}", v["verdict"], v["unmachined_features"], v["findings"]);
}

#[test]
fn wave12_opposing_pockets_flip_y_and_reject_stale_preview() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40,"width":25,"height":5,"body_name":"Plate"}));
    for (name, x, z) in [("Top", 4., 3.), ("Bottom", 25., -1.)] {
        run(&mut s, "solid.box", json!({"length":9,"width":10,"height":2.5,"corner":[x,5,z],"body_name":name}));
        run(&mut s, "solid.combine", json!({"target":"Plate","tools":[name],"operation":"cut"}));
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"stock":[55,40,5],"material":"aluminum_6061","machine":"carvera_c1","face_allowance":0,
        "tools":[{"number":1,"diameter":3.175,"flutes":2,"shank":3.175,"flute_length":12,"overall_length":38,"rpm":10000,"feed":800,"plunge":250,"stepdown":1,"stepover":0.5}]}),
    );
    let params = json!({"scope":"part","flip":{"mode":"auto","axis":"y"}});
    let preview = run(&mut s, "cam.plan", params.clone());
    assert_eq!(preview["planned_setups"], 2);
    assert!(preview["flip_instructions"].as_str().unwrap().contains("about Y"));
    assert_eq!(s.cam.as_ref().unwrap().setup.setup_count(), 1);
    let stale = s.cam_plan.clone();
    run(&mut s, "cam.plan.accept", json!({}));
    let verified = run(&mut s, "cam.verify", json!({}));
    assert_eq!(verified["part_complete"], true, "{} {}", verified["verdict"], verified["unmachined_features"]);
    s.cam_plan = stale;
    assert!(s.execute("cam.plan.accept", &json!({})).is_err());
}

#[test]
fn wave12_plate_respects_requested_skin_and_tabs() {
    let Some(mut s) = bracket() else { return };
    run(&mut s, "cam.plan", json!({"scope":"part","outline":{"skin_mm":0.15,"tabs":{"count":5,"width":2.5,"height":1.4,"start_deg":27.}}}));
    let release = &s.cam_plan.as_ref().unwrap().ops.iter().find(|p| p.spec.op == "contour").unwrap().spec;
    assert_eq!(release.setup, 1);
    assert!(near(release.depth.unwrap(), 1.85, 1e-8));
    let t = release.tabs.as_ref().unwrap();
    assert_eq!((t.count, t.width, t.height, t.start_deg), (5, 2.5, 1.4, 27.));
}

#[test]
fn wave12_thirty_degree_underside_bevel_requires_flip() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40,"width":30,"height":5,"body_name":"Plate"}));
    run(&mut s, "solid.chamfer", json!({"edges":[[20,0,0]],"distance":1,"distance2":3f64.sqrt(),"body":"Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(&mut s, "cam.job.create", json!({}));
    let r = report(&s, s.cam.as_ref().unwrap(), &[], false);
    assert!(r.flip_required && r.required_setups == 2, "{:?}", r.required_features);
    assert!(r.required_features.iter().any(|f| f.side == "SideB" && f.slope_deg.is_some_and(|a| near(a, 30., 1e-5))), "{:?}", r.required_features);
}

#[test]
fn wave12_large_shallow_floor_is_covered_but_blank_still_needs_profiling() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40,"width":40,"height":4,"body_name":"Plate"}));
    run(&mut s, "solid.box", json!({"length":30,"width":30,"height":2,"corner":[5,5,3.9],"body_name":"Pocket"}));
    run(&mut s, "solid.combine", json!({"target":"Plate","tools":["Pocket"],"operation":"cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(&mut s, "cam.job.create", json!({"stock":[50,50,4],"face_allowance":0,"tool_diameter":3.175,"material":"pvc"}));
    let before = report(&s, s.cam.as_ref().unwrap(), &[], false);
    let floor = before.required_features.iter().find(|f| f.kind == "shallow_recess").unwrap().face;
    run(&mut s, "cam.toolpath.add", json!({"op":"pocket","depth":0.1,"face":{"body":"Plate","index":floor}}));
    let job = s.cam.as_ref().unwrap();
    let after = report(&s, job, &job.setup.operations, true);
    assert!(after.unmachined_features.is_empty(), "{:?}", after.unmachined_features);
    assert!(!after.part_complete);
}

#[test]
fn wave12_pinned_side_b_uses_clamped_centre_and_mirrored_placement_note() {
    let mut s = pocketed_plate();
    let face = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({"face":{"body":"Step","index":face},"blank_xy":[180.,120.],"placements":[{},{"flip":true,"pins":["E5","E6"]}]}),
    );
    let job = s.cam.as_mut().unwrap();
    let expected = job.zero_on_plate(1);
    job.setup.placements[1].blank_xy = Some([60., 60.]);
    assert_eq!(job.zero_on_plate(1), expected);
    job.setup.stock.align = "front_left".into();
    job.setup.stock.part_offset[1] = 2.;
    let note = crate::cmd::cam::placement_note(job, 1).unwrap();
    let gap = (job.stock.size[1] - job.part_size[1]) / 2.;
    assert!(note.contains(&format!("front(-Y) {:.3}", gap - 2.)) && note.contains(&format!("back(+Y) {:.3}", gap + 2.)), "{note}");
    assert!(note.contains("zeroed at the blank's back-left corner"), "{note}");
}

#[test]
fn wave12_side_b_resume_lines_match_posted_file() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4., 1e-6) && near(*area, 800., 1.)).unwrap().0;
    let face = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face":{"body":"Step","index":face},"placements":[{},{"flip":true}]}));
    run(&mut s, "cam.toolpath.add", json!({"op":"face"}));
    run(&mut s, "cam.toolpath.add", json!({"op":"pocket","depth":4.,"setup":1,"face":{"body":"Step","index":ceiling}}));
    let path = std::env::temp_dir().join(format!("wave12-side-b-{}.nc", std::process::id()));
    run(&mut s, "cam.gcode.export", json!({"setup":"b","path":path}));
    let nc = std::fs::read_to_string(&path).unwrap();
    let path_a = path.with_extension("a.nc");
    run(&mut s, "cam.gcode.export", json!({"setup":"a","path":path_a}));
    std::fs::remove_file(path_a).unwrap();
    std::fs::remove_file(path).unwrap();
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let rows = sheet["sheet"]["second"]["resume"].as_array().unwrap();
    assert!(!rows.is_empty() && nc.contains("flip 180 degrees"));
    for row in rows {
        let line = row["line"].as_u64().unwrap() as usize;
        assert!(nc.lines().nth(line - 1).unwrap().contains(&format!("resume {} ", row["op"].as_str().unwrap())), "{row}");
    }
}

#[test]
fn wave12_side_b_readback_uses_carried_stock_and_fine_cell() {
    let Some(mut s) = bracket() else { return };
    run(&mut s, "cam.plan", json!({"scope":"part"}));
    run(&mut s, "cam.plan.accept", json!({}));
    let out = run(&mut s, "cam.gcode.export", json!({"setup":"b","preview":true,"path":"wave12-b.nc"}));
    assert_eq!(out["readback"]["same_findings"], true);
    assert!(out["readback"]["notes"].to_string().contains("carried Side A stock at 0.0500"));
    let job = s.cam.as_ref().unwrap();
    let mut ops = job.setup.operations.clone();
    let rim = ops.iter_mut().find(|o| o.setup == 1 && o.id.ends_with("-perimeter")).unwrap();
    rim.path.pop();
    assert!(report(&s, job, &ops, true).unmachined_features.iter().any(|f| f.side == "SideB" && f.kind == "perimeter_bevel"));
}
