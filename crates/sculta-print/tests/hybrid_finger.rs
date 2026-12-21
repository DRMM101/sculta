// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

//! B10: a synthetic tendon-driven finger built end to end with the biomimetic tools, each step feeding the next
//! through files, the way an agent would run them. Every shape is made here from primitives (no real design data).
//! It checks each step's result, and that the whole chain stays inside a time budget.

use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct Dir(PathBuf);

impl Dir {
    fn new() -> Self {
        let p = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("hybrid_finger_{}_{}", std::process::id(), COUNTER.fetch_add(1, Ordering::Relaxed)));
        std::fs::create_dir_all(&p).expect("create temp dir");
        Dir(p)
    }
    fn p(&self, name: &str) -> String {
        self.0.join(name).to_string_lossy().into_owned()
    }
    fn write(&self, name: &str, body: &str) -> String {
        std::fs::write(self.0.join(name), body).expect("write fixture file");
        self.p(name)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Runs one `sculta-print` command; returns (exit code, stdout parsed as JSON when it is, stderr).
fn run(args: &[&str]) -> (i32, Value, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_sculta-print")).args(args).output().expect("spawn sculta-print");
    let json = serde_json::from_slice(&out.stdout).unwrap_or(Value::Null);
    (out.status.code().unwrap_or(-1), json, String::from_utf8_lossy(&out.stderr).into_owned())
}

fn ok(args: &[&str]) -> Value {
    let (code, v, err) = run(args);
    assert_eq!(code, 0, "{args:?}: {err}");
    v
}

const JOINTS: &str = r#"{"joints":[{"name":"pip","type":"revolute","parent":"bone_p","child":"bone_d","origin":[33.5,0,0],"axis":[0,1,0],"lower":0,"upper":45}]}"#;

#[test]
fn test_synthetic_finger_builds_end_to_end_inside_the_time_budget() {
    let started = Instant::now();
    let d = Dir::new();
    let base = d.write("finger.sculta", "bone_p = box(30, 12, 10, at=(15, 0, 0))\nbone_d = box(22, 10, 8, at=(44, 0, 0))\nfat = box(16, 10, 8, at=(12, 0, 9))\nskin = box(28, 10, 1.2, at=(36, 0, 5.6))\n");
    let joints = d.write("joints.json", JOINTS);

    // 1. The joint swings clear, and the bare parts' mass report does not call touching parts overlapping.
    let (code, _, _) = run(&["sweep", &base, "--joints", &joints, "--unit", "mm", "--json"]);
    assert_eq!(code, 0);
    let m = ok(&["mass", &base, "--unit", "mm", "--density", "1.2", "--json"]);
    let warns = m["warnings"].to_string();
    assert!(!warns.contains("'bone_p' and 'skin'") && !warns.contains("'bone_p' and 'fat'"), "touching parts flagged as overlapping: {warns}");

    // 2. Wire harness: a trunk across the joint and a branch off it, cut through both bones.
    let harness = json!({
        "wires": [{"name": "power", "diameter": 1.0, "min_bend_radius": 6}, {"name": "signal", "diameter": 0.5, "min_bend_radius": 3}],
        "segments": [
            {"name": "trunk", "points": [[-3, -2.5, 0], [10, -2.5, 0], [25, -2.5, 0], [36, -2.5, 0], [50, -2.5, 0]],
             "wires": [{"wire": "power", "count": 2}, {"wire": "signal", "count": 4}], "joint": "pip", "moves_part": "bone_d", "moving_from": 3},
            {"name": "spur", "join": {"parent": "trunk", "at": 0.3}, "points": [[0, 0, 0], [21, -2, 0], [27, 3, 0], [29, 10, 0]], "wires": [{"wire": "signal", "count": 2}]}],
        "keep_outs": [], "joints": serde_json::from_str::<Value>(JOINTS).unwrap(), "max_fill": 0.4
    });
    let hspec = d.write("harness.json", &harness.to_string());
    let hout = d.p("harness");
    let h = ok(&["harness", &base, "--spec", &hspec, "--out-dir", &hout, "--unit", "mm"]);
    assert!(h["report"]["warnings"].as_array().unwrap().is_empty(), "{h}");
    let trunk = &h["report"]["segments"][0];
    assert!(trunk["fill_pct"].as_f64().unwrap() < 40.0 && trunk["slack"]["tightest_bend_mm"].as_f64().unwrap() >= 6.0, "{trunk}");
    // The wire's length changes as the joint turns: that is the tendon's lever, and the stroke is what it pulls through.
    let sl = &trunk["slack"];
    let (arm, peak, stroke) = (sl["moment_arm_mm"].as_f64().unwrap(), sl["peak_moment_arm_mm"].as_f64().unwrap(), sl["stroke_mm"].as_f64().unwrap());
    assert!(arm > 0.0 && peak >= arm - 1e-9, "{sl}");
    assert!((stroke - (sl["length_max_mm"].as_f64().unwrap() - sl["length_min_mm"].as_f64().unwrap())).abs() < 1e-9, "{sl}");

    // 3. Servo pocket (a drop-in component) and a wire exit hole in the proximal bone.
    let feat = json!({"ops": [
        {"op": "pocket", "at": {"point": [10, 6, 0], "normal": [0, 1, 0]}, "component": {"name": "servo", "envelope": {"kind": "box", "size": [6, 8, 4]}, "mass_g": 9},
         "spin_deg": 0, "recess": 0, "clearance": 0.2, "min_wall": 1},
        {"op": "hole", "at": {"point": [29.99, 0, 0], "normal": [1, 0, 0]}, "radius": 1, "depth": 6, "clearance": 0.2, "compensation": 0.1}]});
    let fspec = d.write("feat.json", &feat.to_string());
    let s2 = d.write("scene2.sculta", &format!("bone_p = load(\"{0}/2_bone_p.stl\")\nbone_d = load(\"{0}/1_bone_d.stl\")\nfat = box(16, 10, 8, at=(12, 0, 9))\nskin = box(28, 10, 1.2, at=(36, 0, 5.6))\n", hout));
    let f = ok(&["features", &s2, "--spec", &fspec, "--out", &d.p("bone_p_feat.stl"), "--unit", "mm", "--part", "bone_p"]);
    assert_eq!(f[0]["insertion"]["mode"], "after_print", "{f}");
    assert_eq!(f[0]["placed"]["insert_dir"], json!([0.0, 1.0, 0.0]));

    // 4. Tendon channels along the underside of each bone.
    let s3 = d.write("scene3.sculta", &format!("bone_p = load(\"{}\")\nbone_d = load(\"{}/1_bone_d.stl\")\nfat = box(16, 10, 8, at=(12, 0, 9))\nskin = box(28, 10, 1.2, at=(36, 0, 5.6))\n", d.p("bone_p_feat.stl"), hout));
    let rp = d.write("routes_p.json", r#"[{"name":"flexor","points":[[-3,0,-3],[12,0,-3],[25,0,-3],[34,0,-3]],"radius":0.8,"min_bend_radius":6}]"#);
    let rd = d.write("routes_d.json", r#"[{"name":"flexor","points":[[33,0,-3],[44,0,-3],[58,0,-3]],"radius":0.8,"min_bend_radius":6}]"#);
    ok(&["route", &s3, "--routes", &rp, "--out", &d.p("bone_p_route.stl"), "--part", "bone_p", "--unit", "mm"]);
    ok(&["route", &s3, "--routes", &rd, "--out", &d.p("bone_d_route.stl"), "--part", "bone_d", "--unit", "mm"]);

    // 5. The fat is woven into the bone's top face, both ways in one pass.
    let s4 = d.write("scene4.sculta", &format!("bone_p = load(\"{}\")\nbone_d = load(\"{}\")\nfat = box(16, 10, 8, at=(12, 0, 9))\nskin = box(28, 10, 1.2, at=(36, 0, 5.6))\n", d.p("bone_p_route.stl"), d.p("bone_d_route.stl")));
    let ispec = d.write(
        "iface.json",
        r#"{"rigid":"bone_p","soft":"fat","bonds":false,"blends":[{"at":{"point":[17.5,0,5],"normal":[0,0,1]},"shape":"rect","size":[5,5],"cell":2.5,"depth":2.5,"voxel":0.25,"two_sided":true,"back_depth":2.5}]}"#,
    );
    let iout = d.p("iface");
    let i = ok(&["interface", &s4, "--spec", &ispec, "--out-dir", &iout, "--unit", "mm"]);
    assert_eq!(i["report"]["status"], "blended", "{i}");
    let s5 = d.write("scene5.sculta", &format!("bone_p = load(\"{0}/rigid.stl\")\nbone_d = load(\"{1}\")\nfat = load(\"{0}/soft.stl\")\nskin = box(28, 10, 1.2, at=(36, 0, 5.6))\n", iout, d.p("bone_d_route.stl")));

    // 6. Mass with the servo seated, still clear through the joint's range.
    let ins = d.write("inserts.json", r#"[{"part":"bone_p","component":{"name":"servo","envelope":{"kind":"box","size":[6,8,4]},"mass_g":9},"centre":[10,4,0],"axis":[0,1,0],"spin_deg":0}]"#);
    let m = ok(&["mass", &s5, "--unit", "mm", "--density", "1.2", "--inserts", &ins, "--json"]);
    assert!(m["parts"].as_array().unwrap().iter().any(|p| p["name"] == "bone_p" && p["insert_mass_g"].as_f64().is_some_and(|g| (g - 9.0).abs() < 1e-9)), "{m}");
    let (code, _, err) = run(&["sweep", &s5, "--joints", &joints, "--unit", "mm", "--min-gap", "0.2"]);
    assert_eq!(code, 0, "{err}");

    // 7. Skin over the knuckle: too much stretch at 45 degrees with the defaults (exit 3), fine when the limits fit.
    let skin_spec = |extra: &str| format!(r#"{{"skin":"skin","under":["bone_p","bone_d"],"joints":{JOINTS},"steps":12,"sample_mm":2{extra}}}"#);
    let tight = d.write("skin_tight.json", &skin_spec(""));
    let (code, v, _) = run(&["skin", &s5, "--spec", &tight, "--unit", "mm"]);
    assert_eq!(code, 3);
    assert!(v["joints"][0]["worst_stretch"]["ratio"].as_f64().unwrap() > 1.5, "{v}");
    let loose = d.write("skin_loose.json", &skin_spec(r#","max_stretch":3.5,"min_ratio":0.5"#));
    let (code, v, _) = run(&["skin", &s5, "--spec", &loose, "--unit", "mm"]);
    assert_eq!(code, 0, "{v}");

    // 8. Assembly: the woven pair cannot be slid apart, and says so until it is declared fused.
    let (code, v, _) = run(&["assembly", &s5, "--unit", "mm"]);
    assert_eq!(code, 3, "{v}");
    assert!(v["stuck"].to_string().contains("fat") && v["stuck"].to_string().contains("bone_p"), "{v}");
    let asm = d.write("asm.json", r#"{"fused":[["bone_p","fat"]]}"#);
    let v = ok(&["assembly", &s5, "--spec", &asm, "--unit", "mm"]);
    assert_eq!(v["ok"], true, "{v}");
    assert_eq!(v["order"].as_array().unwrap().len(), 4);
    // The fused pair is assembled one straight after the other.
    let step_of = |n: &str| v["order"].as_array().unwrap().iter().find(|s| s["part"] == n).and_then(|s| s["step"].as_i64()).expect("part in order");
    assert_eq!((step_of("bone_p") - step_of("fat")).abs(), 1, "fused pair should be adjacent: {v}");
    let bad = d.write("asm_bad.json", r#"{"fused":[["bone_p","nope"]]}"#);
    assert_ne!(run(&["assembly", &s5, "--spec", &bad, "--unit", "mm"]).0, 0);

    // 9. Print plan, wall check, URDF export and stiffness estimate.
    let plan_body = r#"{"materials":[{"name":"PLA","parts":["bone_p","bone_d"]},{"name":"TPU","parts":["fat","skin"],"soft":true,"tear_min_wall_mm":0.8}],"layer_height":0.2,"pauses":[{"after_layer":25,"note":"drop in the servo"},{"at_z_mm":3.0,"note":"by height"}]}"#;
    let plan = d.write("plan.json", plan_body);
    let p = ok(&["plan", &s5, "--spec", &plan, "--unit", "mm"]);
    assert!(p["swap_count"].as_u64().unwrap() > 0, "a woven interface has to swap materials layer by layer: {p}");
    // A pause given as a height lands on the first layer boundary at or above it, whatever the layer height.
    let by_height = p["pauses"].as_array().unwrap().iter().find(|q| q["note"] == "by height").expect("the height pause");
    let z = by_height["z_mm"].as_f64().unwrap();
    assert!((3.0 - 1e-6..3.0 + 0.2 + 1e-6).contains(&z), "pause at z {z}");
    let both = d.write("plan_both.json", &plan_body.replace("{\"at_z_mm\":3.0,", "{\"at_z_mm\":3.0,\"after_layer\":5,"));
    assert_ne!(run(&["plan", &s5, "--spec", &both, "--unit", "mm"]).0, 0, "after_layer and at_z_mm together are refused");
    // Thicker layers through the weave zone (z 2.5 to 7.5) cut the swaps there; overlapping zones are refused.
    let zoned = d.write("plan_zoned.json", &plan_body.replace("\"pauses\"", "\"layer_zones\":[{\"z_from\":2.5,\"z_to\":7.5,\"layer_height\":0.4}],\"pauses\""));
    let pz = ok(&["plan", &s5, "--spec", &zoned, "--unit", "mm"]);
    assert!(pz["swap_count"].as_u64().unwrap() < p["swap_count"].as_u64().unwrap() * 3 / 4, "{pz}");
    assert!(pz["layers"].as_u64().unwrap() < p["layers"].as_u64().unwrap());
    assert_eq!(pz["layer_zones"][0]["layer_height"], 0.4);
    let overlap = d.write("plan_overlap.json", &plan_body.replace("\"pauses\"", "\"layer_zones\":[{\"z_from\":0,\"z_to\":5,\"layer_height\":0.3},{\"z_from\":4,\"z_to\":8,\"layer_height\":0.4}],\"pauses\""));
    assert_ne!(run(&["plan", &s5, "--spec", &overlap, "--unit", "mm"]).0, 0);
    let t = ok(&["thickness", &format!("{iout}/rigid.stl"), "--cap", "6", "--below", "1.0", "--unit", "mm"]);
    assert!(t["below_count"].as_u64().unwrap() > 0, "the channels and the weave leave thin walls to report: {t}");
    let rout = d.p("robot");
    ok(&["robot", &s5, "--joints", &joints, "--out-dir", &rout, "--name", "finger", "--inserts", &ins, "--unit", "mm"]);
    assert!(Path::new(&format!("{rout}/finger.urdf")).exists());
    let stiff = d.write("stiff.json", r#"{"layers":[{"name":"bone","thickness":2,"e_mpa":1000},{"name":"fat","thickness":4,"e_mpa":10}],"lattices":[{"name":"muscle","kind":"gyroid","cell":6,"strut":0.8,"strut_end":2.0,"e_solid_mpa":2000}]}"#);
    ok(&["stiffness", "--spec", &stiff]);

    // The whole chain is small; it took about a second in release. A generous bound still catches a blow-up.
    let took = started.elapsed().as_secs_f64();
    assert!(took < 60.0, "the finger fixture took {took:.1} s");
}

#[test]
fn test_harness_widens_channels_for_the_joint_sweep_and_keeps_solids_closed() {
    let d = Dir::new();
    let base = d.write("finger.sculta", "bone_p = box(30, 12, 10, at=(15, 0, 0))\nbone_d = box(22, 10, 8, at=(44, 0, 0))\n");
    let spec = |widen: bool| {
        json!({
            "wires": [{"name": "power", "diameter": 1.0, "min_bend_radius": 6}],
            "segments": [{"name": "trunk", "points": [[-3, 3.0, 0], [10, 3.0, 0], [25, 3.0, 0], [36, 3.0, 0], [50, 3.0, 0]],
                          "wires": [{"wire": "power", "count": 2}], "joint": "pip", "moves_part": "bone_d", "moving_from": 3}],
            "joints": serde_json::from_str::<Value>(&JOINTS.replace("\"upper\":45", "\"upper\":12")).unwrap(), "widen_for_motion": widen
        })
    };
    let run_with = |widen: bool, name: &str| {
        let sp = d.write(&format!("{name}.json"), &spec(widen).to_string());
        ok(&["harness", &base, "--spec", &sp, "--out-dir", &d.p(name), "--unit", "mm"])
    };
    let plain = run_with(false, "plain");
    let wide = run_with(true, "wide");
    let removed = |v: &Value, part: &str| v["report"]["parts"].as_array().unwrap().iter().find(|p| p["part"] == part).map(|p| p["removed_mm3"].as_f64().unwrap()).unwrap();
    assert!(plain["report"]["segments"][0].get("widened_poses").is_none());
    assert_eq!(wide["report"]["segments"][0]["widened_poses"], 6);
    // The swept channel takes more material from both bones than the rest-pose one.
    assert!(removed(&wide, "bone_p") > removed(&plain, "bone_p") + 1.0, "{plain} {wide}");
    assert!(removed(&wide, "bone_d") > removed(&plain, "bone_d") + 1.0, "{plain} {wide}");
}

#[test]
fn test_strain_relief_clamp_pinches_a_straight_run_and_refuses_bad_places() {
    let d = Dir::new();
    let base = d.write("finger.sculta", "bone_p = box(30, 12, 10, at=(15, 0, 0))\nbone_d = box(22, 10, 8, at=(44, 0, 0))\n");
    let spec = |clamps: Value, widen: bool| {
        json!({
            "wires": [{"name": "power", "diameter": 1.0, "min_bend_radius": 6}],
            "segments": [{"name": "trunk", "points": [[-3, 3.0, 0], [10, 3.0, 0], [25, 3.0, 0], [36, 3.0, 0], [50, 3.0, 0]],
                          "wires": [{"wire": "power", "count": 2}], "joint": "pip", "moves_part": "bone_d", "moving_from": 3}],
            "clamps": clamps, "joints": serde_json::from_str::<Value>(JOINTS).unwrap(), "widen_for_motion": widen
        })
    };
    let go = |name: &str, s: Value| {
        let sp = d.write(&format!("{name}.json"), &s.to_string());
        run(&["harness", &base, "--spec", &sp, "--out-dir", &d.p(name), "--unit", "mm"])
    };
    let removed = |v: &Value| v["report"]["parts"].as_array().unwrap().iter().find(|p| p["part"] == "bone_p").map(|p| p["removed_mm3"].as_f64().unwrap()).unwrap();
    let (code, plain, _) = go("plain", spec(json!([]), false));
    assert_eq!(code, 0, "{plain}");
    assert!(plain["report"].get("clamps").is_none());
    let (code, clamped, _) = go("clamped", spec(json!([{"segment": "trunk", "at": 0.2, "length": 4, "grip": 0.15}]), false));
    assert_eq!(code, 0, "{clamped}");
    let c = &clamped["report"]["clamps"][0];
    assert!(c["bore_radius_mm"].as_f64().unwrap() < c["channel_radius_mm"].as_f64().unwrap(), "{c}");
    // The pinch leaves material in the channel: the part loses less than the plain channel takes.
    assert!(removed(&clamped) < removed(&plain) - 0.5, "{plain} {clamped}");
    // Off the segment, nonsense numbers, unknown segment, and a joint segment widened for motion are refused.
    for bad in [json!([{"segment": "trunk", "at": 0.0, "length": 4}]), json!([{"segment": "trunk", "at": 0.2, "grip": 0.9}]), json!([{"segment": "nope", "at": 0.2}])] {
        assert_ne!(go("bad", spec(bad, false)).0, 0);
    }
    // A taper ramps the bore in over each end, so it leaves less material than a square step of the same length; one
    // too long for the pinch is refused.
    let (code, tapered, _) = go("tapered", spec(json!([{"segment": "trunk", "at": 0.2, "length": 6, "grip": 0.15, "taper": 2}]), false));
    assert_eq!(code, 0, "{tapered}");
    assert_eq!(tapered["report"]["clamps"][0]["taper_mm"], 2.0);
    let (_, square6, _) = go("square6", spec(json!([{"segment": "trunk", "at": 0.2, "length": 6, "grip": 0.15}]), false));
    assert!(removed(&tapered) > removed(&square6) + 0.05 && removed(&tapered) < removed(&plain) - 0.2, "{plain} {square6} {tapered}");
    assert_ne!(go("bad_t", spec(json!([{"segment": "trunk", "at": 0.2, "length": 4, "taper": 2}]), false)).0, 0);
    // On a segment widened for the joint's motion, a clamp is fine on the fixed run every pose shares, and refused where
    // the wire moves.
    let (code, wide_plain, _) = go("wide_plain", spec(json!([]), true));
    assert_eq!(code, 0, "{wide_plain}");
    let (code, wide, _) = go("wide", spec(json!([{"segment": "trunk", "at": 0.15, "length": 4, "grip": 0.15}]), true));
    assert_eq!(code, 0, "{wide}");
    assert_eq!(wide["report"]["clamps"][0]["on_fixed_run"], true, "{wide}");
    assert!(removed(&wide) < removed(&wide_plain) - 0.3, "{wide_plain} {wide}");
    assert_ne!(go("bad_w", spec(json!([{"segment": "trunk", "at": 0.9, "length": 4}]), true)).0, 0);
}

#[test]
fn test_plan_slices_layer_middles_for_volumes_and_flags_parts_thinner_than_a_layer() {
    let d = Dir::new();
    let scene = d.write("p.sculta", "a = box(10, 10, 10, at=(0, 0, 5))\nb = box(10, 10, 4, at=(0, 0, 12))\nfilm = box(6, 6, 0.05, at=(20, 0, 3.0))\n");
    let body = |slice: bool| json!({"materials": [{"name": "PLA", "parts": ["a"]}, {"name": "TPU", "parts": ["b"], "soft": true}, {"name": "FILM", "parts": ["film"]}], "layer_height": 0.2, "slice": slice}).to_string();
    let sp = d.write("plan.json", &body(true));
    let p = ok(&["plan", &scene, "--spec", &sp, "--unit", "mm"]);
    assert_eq!(p["sliced"], true, "{p}");
    let mat = |n: &str| p["materials"].as_array().unwrap().iter().find(|m| m["name"] == n).cloned().expect("material");
    let (a, b) = (mat("PLA")["sliced_volume_mm3"].as_f64().unwrap(), mat("TPU")["sliced_volume_mm3"].as_f64().unwrap());
    assert!((a - 1000.0).abs() < 10.0 && (b - 400.0).abs() < 4.0, "volumes {a} {b}: {p}");
    assert!((mat("PLA")["peak_area_mm2"].as_f64().unwrap() - 100.0).abs() < 0.5, "{p}");
    // The film is thinner than a layer: the slice misses it and says so.
    assert!(p["warnings"].to_string().contains("thinner than a layer"), "{p}");
    // Without slicing the report carries no slice figures.
    let sp2 = d.write("plan2.json", &body(false));
    let q = ok(&["plan", &scene, "--spec", &sp2, "--unit", "mm"]);
    assert_eq!(q["sliced"], false, "{q}");
    assert!(q["materials"][0].get("sliced_volume_mm3").is_none(), "{q}");
}

#[test]
fn test_plan_reports_mixed_layer_hotspots_and_what_if_layer_heights() {
    let d = Dir::new();
    // Two parts overlap in height over z 5..10, so every layer there holds both materials.
    let scene = d.write("m.sculta", "a = box(10, 10, 10, at=(0, 0, 5))\nb = box(10, 10, 10, at=(20, 0, 10))\n");
    let body = json!({"materials": [{"name": "PLA", "parts": ["a"]}, {"name": "TPU", "parts": ["b"], "soft": true}], "layer_height": 0.2, "what_if_layer_heights": [0.5, 1.0]}).to_string();
    let sp = d.write("plan.json", &body);
    let p = ok(&["plan", &scene, "--spec", &sp, "--unit", "mm"]);
    let mixed = p["mixed_layers"].as_u64().expect("mixed_layers");
    assert!((24..=26).contains(&mixed), "mixed {mixed}: {p}");
    let hs = p["hotspots"].as_array().expect("hotspots");
    assert_eq!(hs.len(), 1, "{p}");
    assert!((hs[0]["z_from_mm"].as_f64().unwrap() - 5.0).abs() < 0.21 && (hs[0]["z_to_mm"].as_f64().unwrap() - 10.0).abs() < 0.21, "{p}");
    assert!(hs[0]["swaps"].as_u64().unwrap() >= 20, "{p}");
    // Thicker layers mean fewer mixed layers and fewer swaps.
    let w = p["what_if"].as_array().expect("what_if");
    assert_eq!(w.len(), 2, "{p}");
    let (s0, s1, s2) = (p["swap_count"].as_u64().unwrap(), w[0]["swap_count"].as_u64().unwrap(), w[1]["swap_count"].as_u64().unwrap());
    assert!(s0 > s1 && s1 > s2, "swaps {s0} {s1} {s2}: {p}");
    assert!(w[0]["mixed_layers"].as_u64().unwrap() < mixed, "{p}");
    // Too many or bad heights are refused.
    let bad = d.write("bad.json", &json!({"materials": [{"name": "PLA", "parts": ["a", "b"]}], "what_if_layer_heights": [0.0]}).to_string());
    let (code, _, _) = run(&["plan", &scene, "--spec", &bad, "--unit", "mm"]);
    assert_ne!(code, 0, "zero what-if height must be refused");
}

#[test]
fn test_plan_estimates_print_time_from_slices_and_a_slow_soft_material_costs_more() {
    let d = Dir::new();
    let scene = d.write("t.sculta", "a = box(20, 20, 10, at=(0, 0, 5))\nb = box(20, 20, 10, at=(40, 0, 5))\n");
    let plan = |extra: serde_json::Value| {
        let mut body = json!({"materials": [{"name": "PLA", "parts": ["a"]}, {"name": "TPU", "parts": ["b"], "soft": true}], "layer_height": 0.2, "infill_fraction": 1.0});
        for (k, v) in extra.as_object().expect("object") {
            body[k] = v.clone();
        }
        let sp = d.write("plan.json", &body.to_string());
        ok(&["plan", &scene, "--spec", &sp, "--unit", "mm"])
    };
    let p = plan(json!({}));
    let mat = |p: &serde_json::Value, n: &str| p["materials"].as_array().unwrap().iter().find(|m| m["name"] == n).cloned().expect("material");
    // Solid infill: the deposit is the sliced volume (4000 mm^3 each).
    let dep = mat(&p, "PLA")["deposit_mm3"].as_f64().expect("deposit");
    assert!((dep - 4000.0).abs() < 40.0, "deposit {dep}: {p}");
    let t = p["print_time_min"].as_f64().expect("time");
    assert!(t > 1.0, "{p}");
    // A soft filament limited to 3 mm^3/s takes far longer than the PLA, and the total follows.
    let q = plan(json!({"materials": [{"name": "PLA", "parts": ["a"]}, {"name": "TPU", "parts": ["b"], "soft": true, "max_flow_mm3_s": 3.0}]}));
    assert!(mat(&q, "TPU")["extrude_time_min"].as_f64().unwrap() > 1.5 * mat(&q, "PLA")["extrude_time_min"].as_f64().unwrap(), "{q}");
    assert!(q["print_time_min"].as_f64().unwrap() > t, "{q}");
    // Less infill deposits less.
    let r = plan(json!({"infill_fraction": 0.2}));
    assert!(mat(&r, "PLA")["deposit_mm3"].as_f64().unwrap() < 0.5 * dep, "{r}");
    // Without slicing there is no estimate.
    let n = plan(json!({"slice": false}));
    assert!(n.get("print_time_min").is_none(), "{n}");
}

#[test]
fn test_assembly_finds_a_two_leg_path_for_a_pin_in_an_l_shaped_tunnel() {
    let d = Dir::new();
    // A pin in a cavity with a shaft up from it and a side tunnel off the top of the shaft: no straight way out.
    let scene = d.write(
        "dog.sculta",
        "cage = box(30, 12, 20, at=(0, 0, 5)) | cut(box(5, 5, 5), at=[(0, 0, 0)]) | cut(box(5, 5, 10), at=[(0, 0, 7.5)]) | cut(box(40, 5, 5), at=[(15, 0, 10)])\npin = box(4, 4, 4, at=(0, 0, 0))\n",
    );
    let off = d.write("off.json", &json!({"dogleg": false}).to_string());
    let (_, stuck, _) = run(&["assembly", &scene, "--spec", &off, "--unit", "mm"]);
    assert_eq!(stuck["ok"], false, "straight slides only must leave the pin stuck: {stuck}");
    let on = d.write("on.json", &json!({}).to_string());
    let v = ok(&["assembly", &scene, "--spec", &on, "--unit", "mm"]);
    assert_eq!(v["ok"], true, "{v}");
    // The pin goes in first; the cage then comes in along +x so its open tunnel end passes over the pin, and is seated
    // by lifting it the height of the shaft (the pin sits in the cavity, tunnel and cavity are 9.5 to 10.5 mm apart).
    let cage = v["order"].as_array().unwrap().iter().find(|s| s["part"] == "cage").cloned().expect("cage step");
    assert_eq!(v["order"][0]["part"], "pin", "{v}");
    assert_eq!(cage["direction"], "+x", "{cage}");
    assert_eq!(cage["then"]["direction"], "+z", "{cage}");
    let dist = cage["then"]["distance_mm"].as_f64().unwrap();
    assert!((9.0..=10.6).contains(&dist), "{cage}");
    // The start offset is minus the whole path in: the long first leg, then the seating leg.
    let (m, t, s2, o) = (&cage["move_in"], cage["travel_mm"].as_f64().unwrap(), &cage["then"]["move_in"], &cage["start_offset_mm"]);
    for k in 0..3 {
        let want = -m[k].as_f64().unwrap() * t - s2[k].as_f64().unwrap() * dist;
        assert!((o[k].as_f64().unwrap() - want).abs() < 1e-6, "axis {k}: {cage}");
    }
    assert!(v["order"][0].get("then").is_none(), "the pin is a straight slide: {v}");
    assert!(v["warnings"].to_string().contains("two-leg"), "{v}");
}

#[test]
fn test_joints_check_flags_a_stray_origin_and_reports_the_gravity_torque_of_a_horizontal_link() {
    let d = Dir::new();
    // An upright post (base) and a 100 mm arm (arm) lying along +x, hinged about y at the post's top.
    let scene = d.write("arm.sculta", "base = box(20, 20, 40, at=(0, 0, 0))\narm = box(100, 10, 10, at=(60, 0, 25))\n");
    let good = d.write(
        "good.json",
        &json!({"joints": {"joints": [{"name": "elbow", "type": "revolute", "parent": "base", "child": "arm", "origin": [10, 0, 20], "axis": [0, 1, 0], "lower": -90, "upper": 90}]}, "density_g_cm3": 1.0}).to_string(),
    );
    let v = ok(&["joints", &scene, "--spec", &good, "--unit", "mm"]);
    assert_eq!(v["ok"], true, "{v}");
    let j = &v["joints"][0];
    // 100 x 10 x 10 mm at 1 g/cm3 is 10 g; its centre is 50 mm from the hinge: m g r = 0.01 kg * 9.80665 * 50 mm.
    let want = 0.01 * 9.80665 * 50.0;
    let rest = j["samples"].as_array().unwrap().iter().min_by(|a, b| a["q"].as_f64().unwrap().abs().total_cmp(&b["q"].as_f64().unwrap().abs())).unwrap();
    assert!((rest["load"].as_f64().unwrap().abs() - want).abs() < 0.02 * want, "{rest} vs {want}");
    assert!((j["carried_mass_g"].as_f64().unwrap() - 10.0).abs() < 0.1, "{j}");
    // Swinging the arm 90 degrees up or down puts its weight on the axis: the peak is at the horizontal pose.
    assert!(j["peak_at"].as_f64().unwrap().abs() < 10.0, "{j}");
    // An actuator is compared with the peak load (about 4.9 N*mm here): a tendon pulling 1 N on a 3 mm lever (3 N*mm)
    // is too weak, 1 N on 10 mm is enough with room to spare.
    let drive = |force: f64, arm: f64, factor: f64| {
        json!({"joints": {"joints": [{"name": "elbow", "type": "revolute", "parent": "base", "child": "arm", "origin": [10, 0, 20], "axis": [0, 1, 0], "lower": -90, "upper": 90}]}, "density_g_cm3": 1.0,
            "actuators": [{"joint": "elbow", "tendon_force_n": force, "moment_arm_mm": arm}], "safety_factor": factor}).to_string()
    };
    let weak = d.write("weak.json", &drive(1.0, 3.0, 1.0));
    let (code, out, _) = run(&["joints", &scene, "--spec", &weak, "--unit", "mm"]);
    assert_ne!(code, 0, "{out}");
    assert!(out["ok"] == false && out["joints"][0]["margin"].as_f64().unwrap() < 1.0, "{out}");
    let strong = d.write("strong.json", &drive(1.0, 10.0, 1.5));
    let v2 = ok(&["joints", &scene, "--spec", &strong, "--unit", "mm"]);
    assert!((v2["joints"][0]["actuator_limit"].as_f64().unwrap() - 10.0).abs() < 1e-9 && v2["joints"][0]["margin"].as_f64().unwrap() > 1.5, "{v2}");
    let strict = d.write("strict.json", &drive(1.0, 10.0, 3.0));
    assert_ne!(run(&["joints", &scene, "--spec", &strict, "--unit", "mm"]).0, 0, "a 3x factor is wanted and only about 2x is there");
    // An origin 30 mm away from where the parts meet is flagged and fails the check.
    let bad = d.write(
        "bad.json",
        &json!({"joints": {"joints": [{"name": "elbow", "type": "revolute", "parent": "base", "child": "arm", "origin": [10, 30, 20], "axis": [0, 1, 0], "lower": -90, "upper": 90}]}}).to_string(),
    );
    let (code, out, _) = run(&["joints", &scene, "--spec", &bad, "--unit", "mm"]);
    assert_ne!(code, 0);
    assert!(out.to_string().contains("a joint should sit where"), "{out}");
}

#[test]
fn test_scene_lists_parts_and_an_unknown_part_error_names_them() {
    let d = Dir::new();
    let scene = d.write("two.sculta", "base = box(20, 20, 10, at=(0, 0, 5))\narm = box(40, 10, 10, at=(30, 0, 5))\n");
    let v = ok(&["scene", &scene, "--unit", "mm"]);
    let parts = v["parts"].as_array().unwrap();
    assert_eq!(parts.len(), 2, "{v}");
    let arm = parts.iter().find(|p| p["name"] == "arm").expect("arm listed");
    assert!((arm["size"][0].as_f64().unwrap() - 40.0).abs() < 1e-6 && (arm["centre"][0].as_f64().unwrap() - 30.0).abs() < 1e-6, "{arm}");
    assert_eq!(arm["watertight"], true);
    assert!((arm["volume_mm3"].as_f64().unwrap() - 4000.0).abs() < 1.0, "{arm}");
    assert!((v["max"][0].as_f64().unwrap() - 50.0).abs() < 1e-6, "{v}");
    let (code, out, err) = run(&["thickness", &scene, "--part", "ghost", "--unit", "mm"]);
    assert_ne!(code, 0);
    assert!(format!("{out}{err}").contains("base, arm") || format!("{out}{err}").contains("arm, base"), "{out}{err}");
}

#[test]
fn test_plan_leaves_unprinted_parts_out_and_still_requires_a_material_for_the_rest() {
    let d = Dir::new();
    let scene = d.write("servo.sculta", "bone = box(30, 12, 10, at=(0, 0, 5))\nservo = box(10, 8, 6, at=(0, 0, 8))\n");
    let plain = d.write("plain.json", r#"{"materials":[{"name":"PLA","parts":["bone"]}]}"#);
    let (code, out, err) = run(&["plan", &scene, "--spec", &plain, "--unit", "mm"]);
    assert_ne!(code, 0, "the servo has no material: {out}{err}");
    assert!(format!("{out}{err}").contains("servo"), "{out}{err}");
    let skip = d.write("skip.json", r#"{"materials":[{"name":"PLA","parts":["bone"]}],"unprinted":["servo"]}"#);
    let v = ok(&["plan", &scene, "--spec", &skip, "--unit", "mm"]);
    assert_eq!(v["materials"].as_array().unwrap().len(), 1, "{v}");
    assert!((v["materials"][0]["sliced_volume_mm3"].as_f64().unwrap() - 3600.0).abs() < 36.0, "only the bone is sliced: {v}");
    let both = d.write("both.json", r#"{"materials":[{"name":"PLA","parts":["bone","servo"]}],"unprinted":["servo"]}"#);
    assert_ne!(run(&["plan", &scene, "--spec", &both, "--unit", "mm"]).0, 0);
    let ghost = d.write("ghost.json", r#"{"materials":[{"name":"PLA","parts":["bone"]}],"unprinted":["ghost"]}"#);
    assert_ne!(run(&["plan", &scene, "--spec", &ghost, "--unit", "mm"]).0, 0);
}

#[test]
fn test_assembly_plans_sub_assemblies_for_many_parts() {
    let d = Dir::new();
    // Two layers of 3 x 3 posts on a base plate; each layer is a sub-assembly.
    let mut script = String::from("plate = box(40, 40, 2, at=(0, 0, -1))\n");
    for layer in 0..2 {
        for i in 0..3 {
            for j in 0..3 {
                script += &format!("l{layer}_{i}{j} = box(8, 8, 4, at=({}, {}, {}))\n", (i as f64 - 1.0) * 10.0, (j as f64 - 1.0) * 10.0, 2.0 + layer as f64 * 4.5);
            }
        }
    }
    let scene = d.write("posts.sculta", &script);
    let spec = d.write("groups.json", &json!({"groups": {"low": ["l0_*"], "high": ["l1_*"]}}).to_string());
    let v = ok(&["assembly", &scene, "--spec", &spec, "--unit", "mm"]);
    assert_eq!(v["ok"], true, "{v}");
    // The top order has three units: the plate and the two groups, with the plate first (it is below the others).
    let order = v["order"].as_array().unwrap();
    assert_eq!(order.len(), 3, "{v}");
    assert_eq!(order[0]["part"], "plate", "{v}");
    let members: Vec<(String, u64)> = order.iter().filter_map(|s| Some((s["part"].as_str()?.to_string(), s["members"].as_u64()?))).collect();
    assert_eq!(members.len(), 2, "{v}");
    assert!(members.iter().all(|(_, n)| *n == 9), "{members:?}");
    // Each group has its own nine-step order.
    let groups = v["groups"].as_array().unwrap();
    assert_eq!(groups.len(), 2);
    assert!(groups.iter().all(|g| g["order"].as_array().unwrap().len() == 9 && g["ok"] == true), "{v}");
    // Bad groups: unknown part, a part in two groups, a group named like a part.
    for bad in [json!({"groups": {"g": ["nope"]}}), json!({"groups": {"a": ["l0_*"], "b": ["l0_00"]}}), json!({"groups": {"plate": ["l0_00"]}})] {
        let b = d.write("bad.json", &bad.to_string());
        assert_ne!(run(&["assembly", &scene, "--spec", &b, "--unit", "mm"]).0, 0, "{bad}");
    }
}

#[test]
fn test_assembly_of_a_thousand_parts_and_of_a_sealed_case_stays_fast() {
    let d = Dir::new();
    // 10 x 10 x 10 boxes with 0.2 mm gaps: every part gets a place in the order.
    let mut cube = String::new();
    for i in 0..1000 {
        cube += &format!("p{i} = box(4.8, 4.8, 4.8, at=({}, {}, {}))\n", (i % 10) as f64 * 5.0, ((i / 10) % 10) as f64 * 5.0, (i / 100) as f64 * 5.0 + 2.4);
    }
    let scene = d.write("cube.sculta", &cube);
    let start = std::time::Instant::now();
    let v = ok(&["assembly", &scene, "--unit", "mm"]);
    assert_eq!(v["ok"], true);
    assert_eq!(v["order"].as_array().unwrap().len(), 1000);
    let took = start.elapsed().as_secs_f64();
    assert!(took < 20.0, "1000 parts took {took:.1} s");
    // A sealed case holding 150 parts cannot be taken apart: it is reported stuck, in good time, with the case's
    // many-triangle mesh slid past each part.
    let mut sealed = String::from("case = box(50, 50, 50, at=(0, 0, 0), z0=-25) | hollow(3)\n");
    for i in 0..150 {
        sealed += &format!("c{i} = box(4.8, 4.8, 4.8, at=({}, {}, {}))\n", ((i % 5) as f64 - 2.0) * 7.0, (((i / 5) % 5) as f64 - 2.0) * 7.0, ((i / 25) as f64 - 2.5) * 7.0);
    }
    let scene = d.write("sealed.sculta", &sealed);
    let start = std::time::Instant::now();
    let (code, out, _) = run(&["assembly", &scene, "--unit", "mm"]);
    assert_eq!(code, 3);
    assert_eq!(out["ok"], false);
    assert_eq!(out["stuck"].as_array().unwrap().len(), 151, "{}", out["stuck"].as_array().unwrap().len());
    let took = start.elapsed().as_secs_f64();
    assert!(took < 30.0, "the sealed case took {took:.1} s");
}

#[test]
fn test_check_judges_a_named_part_by_its_own_material() {
    let d = Dir::new();
    // A 0.9 mm wall: fine in PLA, thin for TPU (1.2 mm recommended).
    let scene = d.write("walls.sculta", "thin = box(30, 0.9, 10, at=(0, 0, 5))\nsolid = box(30, 10, 10, at=(0, 20, 5))\n");
    let status = |extra: &[&str]| {
        let mut args = vec!["check", scene.as_str(), "--unit", "mm", "--material", "PLA", "--json"];
        args.extend_from_slice(extra);
        let (_, v, _) = run(&args);
        v["checks"]["wall_thickness"].as_str().unwrap_or("").to_string()
    };
    assert_eq!(status(&["--per-part"]), "pass");
    assert_eq!(status(&["--part-material", "thin=TPU"]), "warn", "the thin part is held to TPU's wall");
    assert_eq!(status(&["--part-material", "solid=TPU"]), "pass", "the other part is not the thin one");
    assert_ne!(run(&["check", &scene, "--unit", "mm", "--part-material", "thin=NOPE"]).0, 0, "an unknown material is refused");
}

#[test]
fn test_prefix_patterns_scene_summary_and_loose_mass_in_joints() {
    let d = Dir::new();
    // A base, an arm and a loose cover nearest the arm; plus numbered screws.
    let mut script = String::from("base = box(20, 20, 40, at=(0, 0, 0))\narm = box(100, 10, 10, at=(60, 0, 25))\ncover = box(20, 10, 10, at=(110, 0, 25))\n");
    for i in 0..12 {
        script += &format!("screw_{i} = box(1, 1, 1, at=({}, 40, 0))\n", i as f64 * 3.0);
    }
    let scene = d.write("many.sculta", &script);
    // Scene summary: families, names only, filter and limit.
    let v = ok(&["scene", &scene, "--unit", "mm", "--names-only", "--filter", "screw_*", "--limit", "5"]);
    assert_eq!(v["total_parts"], 15, "{v}");
    assert_eq!(v["parts"].as_array().unwrap().len(), 5, "{v}");
    assert!(v["parts"][0].get("size").is_none() && v["parts"][0]["name"].as_str().unwrap().starts_with("screw_"), "{v}");
    assert_eq!(v["families"]["screw"], 12, "{v}");
    let (code, _, err) = run(&["scene", &scene, "--unit", "mm", "--filter", "nothing_*"]);
    assert_ne!(code, 0);
    assert!(err.contains("matches no part"), "{err}");
    // Plan: prefix patterns in material parts and unprinted.
    let plan = d.write("plan.json", r#"{"materials":[{"name":"PLA","parts":["base","arm","cover"]}],"unprinted":["screw_*"]}"#);
    let p = ok(&["plan", &scene, "--spec", &plan, "--unit", "mm"]);
    assert_eq!(p["materials"][0]["parts"].as_array().unwrap().len(), 3, "{p}");
    // Joints: the cover (10 g at 1 g/cm3 would be 2 g) rides the arm, which is nearest, and adds to what the elbow carries.
    let joints = |loose: bool| d.write(&format!("j{loose}.json"), &json!({"joints": {"joints": [{"name": "elbow", "type": "revolute", "parent": "base", "child": "arm", "origin": [10, 0, 20], "axis": [0, 1, 0], "lower": -90, "upper": 90}]}, "density_g_cm3": 1.0, "attach_loose": loose}).to_string());
    let with = ok(&["joints", &scene, "--spec", &joints(true), "--unit", "mm"]);
    let without = ok(&["joints", &scene, "--spec", &joints(false), "--unit", "mm"]);
    assert!((without["joints"][0]["carried_mass_g"].as_f64().unwrap() - 10.0).abs() < 0.1, "{without}");
    assert!(with["joints"][0]["carried_mass_g"].as_f64().unwrap() > 11.9, "the cover joins the arm: {with}");
    assert!(with["joints"][0]["carries"].as_array().unwrap().iter().any(|n| n == "cover"), "{with}");
}
