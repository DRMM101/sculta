use sculta_core::boolean::has_self_intersections;
use sculta_core::spatial::clearance;
use sculta_core::{MeshInvariants, Scene};
use sculta_lang::{eval_script, Dialect};

fn eval_strict(script: &str) -> (Scene, sculta_core::Observation) {
    let mut s = Scene::new();
    s.strict_manifold = true;
    let obs = eval_script(&mut s, Dialect::Pipe, script)
        .unwrap_or_else(|e| panic!("script failed:\n{script}\nerr: {e}"));
    assert!(obs.ok, "expected ok observation, got: {}", obs.text);
    (s, obs)
}

#[test]
fn test_trig_tan_atan_atan2() {
    // Use box dimensions computed from tan, atan, atan2 to verify exact numeric values.
    let (s, _) = eval_strict(
        r#"
a = tan(pi / 4)
b = atan(1) / (pi / 4)
c = atan2(1, -1) / (3 * pi / 4)
d = atan2(y=1, x=0) / (pi / 2)
p = box(a, b, c + d)
"#,
    );
    let m = s.get_part("p").unwrap();
    let sz = m.aabb().size();
    assert!((sz.x - 1.0).abs() < 1e-6, "tan(pi/4)={}", sz.x);
    assert!((sz.y - 1.0).abs() < 1e-6, "atan(1)/(pi/4)={}", sz.y);
    assert!((sz.z - 2.0).abs() < 1e-6, "atan2 sum={}", sz.z);

    // Reject extra positional args and unknown kwargs
    let mut s2 = Scene::new();
    assert!(eval_script(&mut s2, Dialect::Pipe, "p = box(tan(1, 2), 1, 1)").is_err());
    assert!(eval_script(&mut s2, Dialect::Pipe, "p = box(atan2(1, 2, 3), 1, 1)").is_err());
    assert!(eval_script(&mut s2, Dialect::Pipe, "p = box(atan2(z=1, x=1), 1, 1)").is_err());
}

#[test]
fn test_underscore_local_mesh_vars_not_in_scene() {
    let (s, _) = eval_strict(
        r#"
_blank = box(10, 10, 2)
_bore = cyl(2, 8)
_boss = cyl(3.5, 4, z0=-1)
part = _blank | add(_boss) | cut(_bore)
other = cyl(1, 2, at=(20, 0, 0))
"#,
    );
    let names = s.part_names();
    assert_eq!(names, vec!["other".to_string(), "part".to_string()]);
    assert!(s.get_part("_blank").is_err());
    assert!(s.get_part("_bore").is_err());
    assert!(s.get_part("_boss").is_err());

    let inv = MeshInvariants::compute(s.get_part("part").unwrap());
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);
    assert_eq!(inv.genus, 1);
}

#[test]
fn test_list_comprehensions_in_at_and_extrude2d() {
    // Circular bolt-hole pattern via list comprehension in `at=[...]`
    let (s, _) = eval_strict(
        r#"
n = 6
r = 12
flange = cyl(18, 3)
  | cut(cyl(5, 5))
  | cut(cyl(1.8, 5), at=[(r * cos(2 * pi * i / n), r * sin(2 * pi * i / n), 0) for i in range(n)])
"#,
    );
    let m = s.get_part("flange").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);
    assert_eq!(inv.genus, 7, "1 center bore + 6 bolt holes => genus 7");

    // 2D polygon extrusion from list comprehension + 2-arg & 3-arg range + shadowing preservation
    let (s2, _) = eval_strict(
        r#"
i = 7
pts = [(10 * cos(2 * pi * i / 12), 10 * sin(2 * pi * i / 12)) for i in range(12)]
poly = extrude2d(pts, 0, 4)
# Verify outer `i` was NOT overwritten by loop variable `i`
marker = box(i, 1, 1, at=(25, 0, 0))
# 2-arg and 3-arg range (including negative step)
pins = cyl(0.5, 2, at=[(k * 3, 0, 0) for k in range(2, 10, 2)])
rev_pins = cyl(0.5, 2, at=[(k * 3, 5, 0) for k in range(8, 0, -2)])
# Regular list literals still work
reg = extrude2d([(0, 0), (2, 0), (2, 2), (0, 2)], 0, 1)
"#,
    );
    let poly_inv = MeshInvariants::compute(s2.get_part("poly").unwrap());
    assert!(poly_inv.watertight && poly_inv.non_manifold_edges == 0);
    assert!((s2.get_part("marker").unwrap().aabb().size().x - 7.0).abs() < 1e-6);
    assert!(MeshInvariants::compute(s2.get_part("pins").unwrap()).watertight);
    assert!(MeshInvariants::compute(s2.get_part("rev_pins").unwrap()).watertight);
    assert!(MeshInvariants::compute(s2.get_part("reg").unwrap()).watertight);

    // Safety limits: >4096 iterations, step == 0, non-integer bounds
    let mut s_err = Scene::new();
    let err_cap = eval_script(&mut s_err, Dialect::Pipe, "xs = [i for i in range(4097)]").unwrap_err();
    assert!(err_cap.contains("exceeds limit"), "err={err_cap}");

    let err_zero = eval_script(&mut s_err, Dialect::Pipe, "xs = [i for i in range(0, 10, 0)]").unwrap_err();
    assert!(err_zero.contains("step must not be 0"), "err={err_zero}");

    let err_frac = eval_script(&mut s_err, Dialect::Pipe, "xs = [i for i in range(3.5)]").unwrap_err();
    assert!(err_frac.contains("whole integers"), "err={err_frac}");
}

#[test]
fn test_parametric_def_macros() {
    let (s, _) = eval_strict(
        r#"
outer_x = 42

def ring_pts(n, r, z=0) = [(r * cos(2 * pi * i / n), r * sin(2 * pi * i / n), z) for i in range(n)]

def bolt_flange(outer_r, inner_r=outer_r * 0.3, h=3, n_bolts=6) = cyl(outer_r, h, z0=0)
  | cut(cyl(inner_r, h + 2, z0=-1))
  | cut(cyl(outer_r * 0.08, h + 2, z0=-1), at=ring_pts(n_bolts, outer_r * 0.7))

# Positional, keyword, and default arguments
f1 = bolt_flange(15)
f2 = bolt_flange(outer_r=12, n_bolts=4, h=5) | move(40, 0, 0)
check_outer = box(outer_x, 1, 1, at=(0, 30, 0))
"#,
    );
    // Macro parameters must not pollute scene parts
    let names = s.part_names();
    assert_eq!(names, vec!["check_outer", "f1", "f2"]);

    let inv1 = MeshInvariants::compute(s.get_part("f1").unwrap());
    assert!(inv1.watertight && inv1.non_manifold_edges == 0 && inv1.boundary_edges == 0);
    assert_eq!(inv1.genus, 7, "center bore + 6 bolts");

    let inv2 = MeshInvariants::compute(s.get_part("f2").unwrap());
    assert!(inv2.watertight && inv2.non_manifold_edges == 0 && inv2.boundary_edges == 0);
    assert_eq!(inv2.genus, 5, "center bore + 4 bolts");
    assert!((s.get_part("f2").unwrap().aabb().size().z - 5.0).abs() < 1e-6);
    assert!((s.get_part("check_outer").unwrap().aabb().size().x - 42.0).abs() < 1e-6);

    // Shadowing restoration: outer param `x` preserved after macro call
    let (s_sh, _) = eval_strict(
        r#"
x = 10
def double_box(x) = box(x * 2, 1, 1)
a = double_box(3)
b = box(x, 1, 1, at=(0, 10, 0))
"#,
    );
    assert!((s_sh.get_part("a").unwrap().aabb().size().x - 6.0).abs() < 1e-6);
    assert!((s_sh.get_part("b").unwrap().aabb().size().x - 10.0).abs() < 1e-6);

    // Recursion limit rejection (self-recursion and mutual recursion)
    let mut s_err = Scene::new();
    let err_rec = eval_script(&mut s_err, Dialect::Pipe, "def inf(n) = inf(n + 1)\nx = inf(0)").unwrap_err();
    assert!(err_rec.contains("call depth exceeds limit"), "err={err_rec}");

    let err_mut = eval_script(
        &mut s_err,
        Dialect::Pipe,
        "def a(n) = b(n)\ndef b(n) = a(n)\nx = a(1)",
    )
    .unwrap_err();
    assert!(err_mut.contains("call depth exceeds limit"), "err={err_mut}");

    // Disallow redefining built-in names
    for builtin in ["box", "cut", "gear", "sin", "atan2", "bevel"] {
        let err = eval_script(&mut s_err, Dialect::Pipe, &format!("def {builtin}(x) = x")).unwrap_err();
        assert!(err.contains("cannot redefine built-in"), "builtin={builtin}, err={err}");
    }

    // Reject unknown kwargs, non-default after default, duplicate param
    let err_kw = eval_script(&mut s_err, Dialect::Pipe, "def f(a=1) = box(a,1,1)\np = f(b=2)").unwrap_err();
    assert!(err_kw.contains("unknown keyword argument 'b'"), "err={err_kw}");

    let err_ord = eval_script(&mut s_err, Dialect::Pipe, "def f(a=1, b) = box(a,b,1)").unwrap_err();
    assert!(err_ord.contains("non-default parameter"), "err={err_ord}");
}

#[test]
fn test_gear_standalone_bore_and_features() {
    // 1. Standalone gear without bore
    let (s1, _) = eval_strict("g = gear(20, module=2.0, h=8.0, z0=0)");
    let g1 = s1.get_part("g").unwrap();
    let inv1 = MeshInvariants::compute(g1);
    assert!(inv1.watertight && inv1.non_manifold_edges == 0 && inv1.boundary_edges == 0);
    assert_eq!(inv1.genus, 0);
    assert!(!has_self_intersections(g1));
    let bb1 = g1.aabb();
    assert!((bb1.min.z - 0.0).abs() < 1e-6);
    assert!((bb1.max.z - 8.0).abs() < 1e-6);
    // Exact outer diameter = m * (z + 2) = 2 * 22 = 44.0
    assert!((bb1.size().x - 44.0).abs() < 1e-3, "outer diam X={}", bb1.size().x);
    assert!(g1.faces.iter().any(|f| f.tags.iter().any(|t| t == "top")));
    assert!(g1.faces.iter().any(|f| f.tags.iter().any(|t| t == "bottom")));
    assert!(g1.faces.iter().any(|f| f.tags.iter().any(|t| t == "side")));

    // 2. Gear with bore directly
    let (s2, _) = eval_strict("g = gear(teeth=24, m=2.0, height=10.0, pa=20, bore=6.0)");
    let g2 = s2.get_part("g").unwrap();
    let inv2 = MeshInvariants::compute(g2);
    assert!(inv2.watertight && inv2.non_manifold_edges == 0 && inv2.boundary_edges == 0);
    assert_eq!(inv2.genus, 1);
    assert!(!has_self_intersections(g2));

    // 3. Gear with hub + keyway + 6 lightening holes via list comprehension
    let (s3, _) = eval_strict(
        r#"
_hub = cyl(10, 16)
_keyway = box(4, 3, 20, at=(6.0, 0, 0))
_bore = cyl(5.5, 20)
wheel = gear(32, m=2.0, h=10.0)
  | add(_hub)
  | cut(_bore)
  | cut(_keyway)
  | cut(cyl(3.2, 14), at=[(19 * cos(2 * pi * i / 6), 19 * sin(2 * pi * i / 6), 0) for i in range(6)])
"#,
    );
    assert_eq!(s3.part_names(), vec!["wheel"]);
    let w = s3.get_part("wheel").unwrap();
    let inv3 = MeshInvariants::compute(w);
    assert!(inv3.watertight && inv3.non_manifold_edges == 0 && inv3.boundary_edges == 0);
    assert_eq!(inv3.genus, 7, "1 keyed central bore + 6 lightening holes => genus 7");
}

#[test]
fn test_two_meshing_gears_positive_clearance_and_exact_diameters() {
    let (s, obs) = eval_strict(
        r#"
units("mm")
m = 2.0
z1 = 16
z2 = 32
center_dist = m * (z1 + z2) / 2

g1 = gear(z1, m=m, h=10, bore=5, z0=0)
g2 = gear(z2, m=m, h=10, bore=8, rot=(0, 0, 180 / z2), at=(center_dist, 0, 0), z0=0)
gap = clearance(g1, g2)
"#,
    );
    let m1 = s.get_part("g1").unwrap();
    let m2 = s.get_part("g2").unwrap();
    let inv1 = MeshInvariants::compute(m1);
    let inv2 = MeshInvariants::compute(m2);
    assert!(inv1.watertight && inv1.non_manifold_edges == 0 && inv1.boundary_edges == 0);
    assert!(inv2.watertight && inv2.non_manifold_edges == 0 && inv2.boundary_edges == 0);
    assert_eq!(inv1.genus, 1);
    assert_eq!(inv2.genus, 1);
    assert!(!has_self_intersections(m1));
    assert!(!has_self_intersections(m2));

    // Exact outer diameters: da1 = m*(z1+2) = 36.0, da2 = m*(z2+2) = 68.0
    // Pitch diameters: dp1 = m*z1 = 32.0, dp2 = m*z2 = 64.0, center distance = 48.0
    let bb1 = m1.aabb();
    let bb2 = m2.aabb();
    assert!((bb1.size().x - 36.0).abs() < 1e-3, "g1 outer diam={}", bb1.size().x);
    assert!((bb1.min.x + 18.0).abs() < 1e-3 && (bb1.max.x - 18.0).abs() < 1e-3);
    // g2 is rotated by 180/32 = 5.625 deg; its outer diameter in XY is still ~68.0 (within cos(5.625deg))
    let expected_d2 = 68.0;
    assert!(
        (bb2.size().x - expected_d2 * (5.625_f64.to_radians()).cos()).abs() < 0.25,
        "g2 bbox X size={}",
        bb2.size().x
    );
    let c1 = (bb1.min.x + bb1.max.x) * 0.5;
    let c2 = (bb2.min.x + bb2.max.x) * 0.5;
    assert!(((c2 - c1) - 48.0).abs() < 1e-3, "center distance={}", c2 - c1);

    // Meshing teeth overlap in X bounding box (bb1.max.x = 18 > bb2.min.x ~= 14.16)
    // YET exact 3D mesh clearance is strictly positive (no collision!).
    assert!(bb1.max.x > bb2.min.x + 2.0, "gears should actually interleave/mesh in X");
    let rep = clearance(m1, m2);
    assert!(
        rep.min_distance > 0.01 && !rep.intersecting,
        "expected positive meshing clearance without collision, got dist={} intersecting={} obs={}",
        rep.min_distance,
        rep.intersecting,
        obs.text
    );
}

#[test]
fn test_gear_edge_cases_and_validation() {
    // Extreme small tooth count + high pressure angle (pointed tooth truncation) stays watertight
    let (s_ext, _) = eval_strict("g = gear(4, m=2.0, h=5.0, pa=45)");
    let g_ext = s_ext.get_part("g").unwrap();
    let inv_ext = MeshInvariants::compute(g_ext);
    assert!(inv_ext.watertight && inv_ext.non_manifold_edges == 0 && inv_ext.boundary_edges == 0);
    assert!(!has_self_intersections(g_ext));

    // Max tooth count (200) with bore stays watertight and clean
    let (s_big, _) = eval_strict("g = gear(200, m=1.0, h=4.0, bore=40.0)");
    let g_big = s_big.get_part("g").unwrap();
    let inv_big = MeshInvariants::compute(g_big);
    assert!(inv_big.watertight && inv_big.non_manifold_edges == 0 && inv_big.boundary_edges == 0);
    assert_eq!(inv_big.genus, 1);

    // Invalid parameters rejected cleanly
    let mut s = Scene::new();
    for bad in [
        "g = gear(3, m=1, h=1)",
        "g = gear(201, m=1, h=1)",
        "g = gear(16, m=0, h=1)",
        "g = gear(16, m=1, h=0)",
        "g = gear(16, m=1, h=1, pa=4)",
        "g = gear(16, m=1, h=1, pa=50)",
        "g = gear(16, m=2, h=5, bore=13.5)", // root radius is 13.5 -> must fail
        "g = gear(16, m=2, h=5, bore=-1)",
    ] {
        assert!(eval_script(&mut s, Dialect::Pipe, bad).is_err(), "expected error for: {bad}");
    }
}

#[test]
fn test_scalar_persistence_across_eval_and_rollback() {
    let mut s = Scene::new();
    s.strict_manifold = true;

    // Eval 1: define shared gear parameters (non-`_` scalars persist; `_tmp` stays local)
    let obs1 = eval_script(
        &mut s,
        Dialect::Pipe,
        r#"
units("mm")
m = 2.0
z1 = 16
z2 = 32
h = 10.0
_local_only = 999.0
"#,
    )
    .unwrap();
    assert!(obs1.ok);
    assert_eq!(s.get_scalar("m"), Some(2.0));
    assert_eq!(s.get_scalar("_local_only"), None);

    // Eval 2: reference scalars from Eval 1 without re-declaring them
    let obs2 = eval_script(
        &mut s,
        Dialect::Pipe,
        r#"
center_dist = m * (z1 + z2) / 2
pinion = gear(z1, m=m, h=h, bore=5, z0=0) | mat("blue", color=(0.3, 0.55, 0.85))
wheel = gear(z2, m=m, h=h, bore=8, rot=(0, 0, 180 / z2), at=(center_dist, 0, 0), z0=0) | mat("gold", color=(0.82, 0.68, 0.30))
"#,
    )
    .unwrap();
    assert!(obs2.ok);
    assert_eq!(s.part_names(), vec!["pinion", "wheel"]);
    assert_eq!(s.get_scalar("center_dist"), Some(48.0));

    // `_local_only` did NOT leak across evals
    assert!(eval_script(&mut s, Dialect::Pipe, "x = _local_only").is_err());

    // Failed eval rolls back scalar mutations cleanly
    assert!(eval_script(&mut s, Dialect::Pipe, "m = 99.0\nbad = box(0, 1, 1)").is_err());
    assert_eq!(s.get_scalar("m"), Some(2.0));

    // Multi-part scene preview PNG renders both parts cleanly
    let png = s.render_preview_scene_bytes(256).unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert!(png.len() > 2000);
}

#[test]
fn test_spec_smooth_hollow_loft_and_draped_poncho_sheet() {
    // 1. Core SPEC_PIPE exposes smooth/flat and sheet/loft thickness directly
    assert!(sculta_lang::SPEC_PIPE.contains("smooth(angle=35)"));
    assert!(sculta_lang::SPEC_PIPE.contains("flat()"));
    assert!(sculta_lang::SPEC_PIPE.contains("sheet("));

    // 2. End-to-end Sculta-Pipe script combining draped 3D poncho sheet, hollow pleated loft,
    //    default auto-smooth dome, and explicit flat() opt-out under strict manifold checking.
    let (s, obs) = eval_strict(
        r#"
dome = revolve([(0.0, 1.0), (0.35, 0.94), (0.65, 0.78), (0.85, 0.5), (0.95, 0.15), (0.95, 0.0)], segs=32)
  | mat("terracotta", color=(0.78, 0.42, 0.28))

faceted = sphere(0.4, at=(2.0, 0, 0.4)) | flat()

skirt = loft([
  (0.0, [((0.6 + 0.05 * sin(6 * 2 * pi * i / 36)) * cos(2 * pi * i / 36), (0.6 + 0.05 * sin(6 * 2 * pi * i / 36)) * sin(2 * pi * i / 36)) for i in range(36)]),
  (0.8, [(0.35 * cos(2 * pi * i / 36), 0.35 * sin(2 * pi * i / 36)) for i in range(36)])
], segs=36, t=0.03) | move(-2.0, 0, 0)

poncho = sheet([
  [
    (
      ((0.62 * (1 - v / 7) + 0.22 * (v / 7)) + (1 - v / 7) * 0.04 * sin(5 * 2 * pi * u / 24)) * cos(2 * pi * u / 24),
      ((0.62 * (1 - v / 7) + 0.22 * (v / 7)) + (1 - v / 7) * 0.04 * sin(5 * 2 * pi * u / 24)) * sin(2 * pi * u / 24),
      0.7 * (v / 7) - (1 - v / 7) * 0.15 * abs(cos(2 * pi * u / 24))
    )
    for u in range(24)
  ]
  for v in range(8)
], t=0.025, closed=true) | mat("ochre_cloth", color=(0.76, 0.56, 0.24), roughness=0.85)
"#,
    );
    assert!(obs.ok);

    let dome = s.get_part("dome").unwrap();
    assert_eq!(dome.smooth_angle_deg, Some(sculta_core::mesh::DEFAULT_SMOOTH_ANGLE_DEG));
    assert!(dome.weighted_normals);

    let faceted = s.get_part("faceted").unwrap();
    assert!(faceted.smooth_angle_deg.is_none());

    let skirt = s.get_part("skirt").unwrap();
    let inv_s = MeshInvariants::compute(skirt);
    assert!(inv_s.watertight && inv_s.non_manifold_edges == 0 && inv_s.boundary_edges == 0);
    assert_eq!(inv_s.genus, 1);
    assert!(!has_self_intersections(skirt));

    let poncho = s.get_part("poncho").unwrap();
    let inv_p = MeshInvariants::compute(poncho);
    assert!(inv_p.watertight && inv_p.non_manifold_edges == 0 && inv_p.boundary_edges == 0);
    assert_eq!(inv_p.genus, 1);
    assert!(!has_self_intersections(poncho));

    // Scene renders cleanly with smooth Gouraud shading
    let png = s.render_preview_scene_bytes(512).unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
}

#[test]
fn test_scene_hierarchy_instancing_automatic_dedup_and_gpu_instancing() {
    use sculta_core::import::read_glb_bytes;
    use sculta_core::instancing::GlbSceneOptions;

    fn extract_glb_json_str(glb: &[u8]) -> String {
        assert!(glb.len() > 20 && &glb[0..4] == b"glTF");
        let jlen = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        String::from_utf8(glb[20..20 + jlen].to_vec()).expect("valid UTF-8 glTF JSON")
    }

    // 1. Layer 1: Automatic O(V) deduplication on 48 separate deep-transformed parts
    //    (simulates naive agent scripts that bake move/rot/scale into distinct named parts)
    let mut naive_src = String::new();
    for i in 0..48 {
        let ang = (i as f64) * 360.0 / 48.0;
        let rad = ang.to_radians();
        let x = 2.0 * rad.cos();
        let y = 2.0 * rad.sin();
        naive_src.push_str(&format!(
            "bar_{i} = cyl(0.05, 1.2, segs=16) | rot(0, 0, {ang:.4}) | move({x:.5}, {y:.5}, 0.6)\n"
        ));
    }
    let (s_naive, _) = eval_strict(&naive_src);
    let glb_dedup = s_naive.export_scene_glb_bytes(true).expect("dedup glb");
    let glb_raw = s_naive
        .export_scene_glb_bytes_with_options(GlbSceneOptions {
            deduplicate: false,
            ..Default::default()
        })
        .expect("undeduplicated glb");
    let j_dedup = extract_glb_json_str(&glb_dedup);
    let j_raw = extract_glb_json_str(&glb_raw);
    assert_eq!(j_raw.matches("\"primitives\":").count(), 48);
    assert_eq!(
        j_dedup.matches("\"primitives\":").count(),
        1,
        "48 deep-transformed cylinders must auto-deduplicate to 1 shared glTF mesh"
    );
    assert!(
        glb_dedup.len() * 5 < glb_raw.len(),
        "auto-dedup GLB ({} B) should be >5x smaller than raw ({} B)",
        glb_dedup.len(),
        glb_raw.len()
    );
    // Round-trip import reconstructs all 48 instances' exact triangle count
    let rt = read_glb_bytes(&glb_dedup).expect("round-trip dedup glb");
    let one_tris = s_naive.get_part("bar_0").unwrap().triangulated().faces.len();
    assert_eq!(rt.faces.len(), one_tris * 48);

    // 2. Layer 2 + Layer 3: 504-instance Pavilion with nested group hierarchy + inst()
    let (mut s, obs) = eval_strict(
        r#"
dome = revolve([(0.0, 2.2), (0.5, 2.1), (1.0, 1.8), (1.4, 1.3), (1.6, 0.8), (1.6, 0.7)], segs=24)
  | mat("gold", color=(0.85, 0.70, 0.28), metallic=0.8, roughness=0.3)
  | group("pavilion/roof")

drum = pipe(1.65, 1.50, 0.75, segs=24, z0=0)
  | mat("stone", color=(0.82, 0.77, 0.68), roughness=0.75)
  | group("pavilion/drum")

_bar = cyl(0.03, 0.65, segs=12) | mat("wood", color=(0.45, 0.30, 0.18))
inst(_bar,
  at=[(1.58 * cos(2 * pi * i / 480), 1.58 * sin(2 * pi * i / 480), 0.37) for i in range(480)],
  rot=[(0, 0, i * 360 / 480) for i in range(480)],
  group="pavilion/drum/grille",
  name="grille_bar"
)

_stud = sphere(0.05, segs=12) | mat("brass", color=(0.9, 0.75, 0.3), metallic=0.9)
inst(_stud,
  at=[(1.64 * cos(2 * pi * i / 24), 1.64 * sin(2 * pi * i / 24), 0.75) for i in range(24)],
  group="pavilion/roof/rim",
  name="stud"
)
"#,
    );
    assert!(obs.ok);
    assert_eq!(s.total_instance_count(), 504);

    // Token-efficient observation collapses 504 instances into 1 compact summary line!
    assert!(obs.text.contains("insts=504"), "obs header should report insts=504: {}", obs.text);
    assert!(
        obs.text.contains("grille_bar x480 [pavilion/drum/grille]"),
        "obs should summarize instance proto + group: {}",
        obs.text
    );
    assert!(
        obs.text.lines().count() <= 14,
        "obs must stay compact (got {} lines):\n{}",
        obs.text.lines().count(),
        obs.text
    );

    // Default core glTF 2.0 export: nested hierarchy + only 4 unique meshes + tiny file size!
    let glb_core = s.export_scene_glb_bytes(true).expect("pavilion core glb");
    let j_core = extract_glb_json_str(&glb_core);
    assert_eq!(j_core.matches("\"primitives\":").count(), 4);
    assert!(!j_core.contains("extensionsRequired"), "default export stays core glTF 2.0");
    assert!(
        glb_core.len() < 120_000,
        "504-instance pavilion GLB should be <120 KB (got {} bytes)",
        glb_core.len()
    );
    assert!(j_core.contains("\"name\":\"pavilion\""));
    assert!(j_core.contains("\"name\":\"roof\""));
    assert!(j_core.contains("\"name\":\"drum\""));
    assert!(j_core.contains("\"name\":\"grille\""));
    assert!(j_core.contains("\"scenes\":[{\"nodes\":[0]}]"), "single root 'pavilion' node: {}", &j_core[..j_core.len().min(300)]);

    // Realtime profile triggers the int4 packaging policy -> EXT_mesh_gpu_instancing!
    let glb_gpu = s
        .export_scene_glb_bytes_with_options(GlbSceneOptions::realtime())
        .expect("pavilion gpu glb");
    let j_gpu = extract_glb_json_str(&glb_gpu);
    assert_eq!(j_gpu.matches("\"primitives\":").count(), 4);
    assert!(j_gpu.contains("\"extensionsUsed\":[\"EXT_mesh_gpu_instancing\"]"));
    assert!(j_gpu.contains("\"extensionsRequired\":[\"EXT_mesh_gpu_instancing\"]"));
    assert!(
        glb_gpu.len() < glb_core.len(),
        "GPU-instanced GLB ({} B) should be even smaller than data-instanced GLB ({} B)",
        glb_gpu.len(),
        glb_core.len()
    );
    eprintln!(
        "Pavilion benchmark (504 insts + 2 hero parts): 48-part naive raw={} B -> dedup={} B | 504-inst core={} B | 504-inst GPU={} B",
        glb_raw.len(),
        glb_dedup.len(),
        glb_core.len(),
        glb_gpu.len()
    );

    // Software studio PNG preview renders all 504 instances cleanly
    let png = s.render_preview_scene_bytes(256).expect("pavilion preview");
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));

    // Transactional rollback & del() work cleanly on instance sets and groups
    s.checkpoint("full_pavilion");
    let obs_del = eval_script(&mut s, Dialect::Pipe, r#"del("grille_bar")"#).unwrap();
    assert!(obs_del.ok);
    assert_eq!(s.total_instance_count(), 24);
    s.rollback("full_pavilion").unwrap();
    assert_eq!(s.total_instance_count(), 504);

    // Spec visibility check
    assert!(sculta_lang::SPEC_PIPE.contains("group(path)"));
    assert!(sculta_lang::SPEC_PIPE.contains("inst(p,at=,rot=,group=)"));
}

#[test]
fn gpu_batch_round_trip_preserves_each_world_space_box() {
    use sculta_core::{import::read_glb_parts, instancing::GlbSceneOptions};
    let (scene, _) = eval_strict(
        r#"
        _box = box(1, 2, 3)
        inst(_box, at=[(4*i, i, -i) for i in range(64)], rot=(20,30,40), scale=(1,2,3), name="box")
    "#,
    );
    let bounds = |options| {
        let bytes = scene.export_scene_glb_bytes_with_options(options).unwrap();
        if options.gpu_instancing {
            assert!(bytes.windows(23).any(|w| w == b"EXT_mesh_gpu_instancing"));
        }
        let merged = sculta_core::import::read_glb_bytes(&bytes).unwrap();
        assert_eq!(sculta_core::MeshInvariants::compute(&merged).components, 64);
        let mut boxes: Vec<_> = read_glb_parts(&bytes, None)
            .unwrap()
            .into_iter()
            .map(|(_, m)| m.aabb())
            .collect();
        boxes.sort_by(|a, b| a.min.x.total_cmp(&b.min.x));
        assert_eq!(boxes.len(), 64);
        boxes
    };
    for (actual, expected) in bounds(GlbSceneOptions::realtime())
        .iter()
        .zip(bounds(GlbSceneOptions::default()))
    {
        assert!((actual.min - expected.min).len() < 1e-5 && (actual.max - expected.max).len() < 1e-5);
    }
}

#[test]
fn test_mesh_list_acts_as_union() {
    // A comprehension of meshes can be piped: the list is unioned first.
    let (s, _) = eval_strict(
        r#"
posts = [cyl(0.1, 1, segs=8, at=(i * 0.5, 0, 0.5)) for i in range(5)] | flat()
"#,
    );
    let m = s.get_part("posts").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);
    assert_eq!(inv.components, 5, "five disjoint posts stay five shells");
    let sz = m.aabb().size();
    assert!((sz.x - 2.2).abs() < 1e-6, "size={sz:?}");

    // Overlapping members fuse into one shell; union([...]) is the function form.
    let (s, _) = eval_strict("bar = union([box(1, 1, 1, at=(i * 0.5, 0, 0)) for i in range(3)])");
    let m = s.get_part("bar").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.components == 1);
    assert!((m.signed_volume() - 2.0).abs() < 1e-6, "vol={}", m.signed_volume());

    // A list operand to add/cut uses every mesh as a tool, combined with at=.
    let (s, _) = eval_strict(
        r#"
_holes = [cyl(0.1, 2, at=(x, 0, 0)) for x in range(-1, 2)]
plate = box(4, 2, 0.2) | cut(_holes)
grid = box(4, 4, 0.2) | cut(_holes, at=[(0, -1, 0), (0, 1, 0)])
"#,
    );
    assert_eq!(MeshInvariants::compute(s.get_part("plate").unwrap()).genus, 3);
    assert_eq!(MeshInvariants::compute(s.get_part("grid").unwrap()).genus, 6);

    // intersect with a list keeps what lies inside any member.
    let (s, _) = eval_strict(
        "lens = box(4, 1, 1) | intersect([box(1, 1, 1, at=(-1, 0, 0)), box(1, 1, 1, at=(1, 0, 0))])",
    );
    let m = s.get_part("lens").unwrap();
    assert!((m.signed_volume() - 2.0).abs() < 1e-6, "vol={}", m.signed_volume());

    // A one-item list is just that mesh; a plain mesh list variable stays a list (no part).
    let (s, _) = eval_strict("_parts = [box(1, 1, 1)]\none = _parts | move(0, 0, 1)");
    assert_eq!(s.part_names(), vec!["one".to_string()]);

    // Empty or mixed lists are rejected with a clear message.
    let mut s2 = Scene::new();
    let e = eval_script(&mut s2, Dialect::Pipe, "a = [] | flat()").unwrap_err();
    assert!(e.contains("empty list"), "{e}");
    let e = eval_script(&mut s2, Dialect::Pipe, "a = [box(1, 1, 1), 2] | flat()").unwrap_err();
    assert!(e.contains("item 1 is not a mesh"), "{e}");
}

#[test]
fn test_sphere_rings_low_poly() {
    // rings= sets the latitude bands, so a faceted low-poly ball is one call.
    let (s, obs) = eval_strict("ball = sphere(1, segs=6, rings=4)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    let m = s.get_part("ball").unwrap();
    // 2 poles + (rings - 1) * segs ring vertices; 2 caps of segs triangles + (rings - 2) * segs quads.
    assert_eq!(m.verts.len(), 2 + 3 * 6);
    assert_eq!(m.faces.len(), 6 * 4);
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);
    let sz = m.aabb().size();
    assert!((sz.z - 2.0).abs() < 1e-9, "poles stay at +/-r: {sz:?}");

    // Without rings= the default is unchanged: max(segs/2, 12) bands.
    let (s, _) = eval_strict("ball = sphere(1, segs=8)");
    assert_eq!(s.get_part("ball").unwrap().verts.len(), 2 + 11 * 8);
    let (s, _) = eval_strict("ball = sphere(1, segs=64)");
    assert_eq!(s.get_part("ball").unwrap().verts.len(), 2 + 31 * 64);

    // Out-of-range rings are clamped with a warning, like segs.
    let (s, obs) = eval_strict("ball = sphere(1, segs=6, rings=2)");
    assert!(obs.warnings.iter().any(|w| w.contains("sphere: rings=2 clamped to 3")), "{:?}", obs.warnings);
    assert_eq!(s.get_part("ball").unwrap().faces.len(), 6 * 3);

    // Non-integer rings are rejected like other counts.
    let mut s2 = Scene::new();
    assert!(eval_script(&mut s2, Dialect::Pipe, "ball = sphere(1, rings=3.5)").is_err());

    // The core spec advertises the facet controls on cone and sphere.
    assert!(sculta_lang::SPEC_PIPE.contains("cone(r0,r1,h,segs=32)"));
    assert!(sculta_lang::SPEC_PIPE.contains("sphere(r,segs=32,rings=)"));
}

#[test]
fn test_low_poly_torus_revolve_pipe() {
    // torus rings= sets the tube's cross-section, so a faceted ring is one call.
    let (s, obs) = eval_strict("ring = torus(2, 0.5, segs=6, rings=4)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    let m = s.get_part("ring").unwrap();
    assert_eq!(m.verts.len(), 6 * 4);
    assert_eq!(m.faces.len(), 6 * 4);
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);

    // Without rings= the default is unchanged: max(segs/2, 12) tube segments.
    let (s, _) = eval_strict("ring = torus(2, 0.5, segs=8)");
    assert_eq!(s.get_part("ring").unwrap().verts.len(), 8 * 12);

    // The floor for torus, revolve and pipe is now 3 (as for cyl and cone), not 6.
    let (s, obs) = eval_strict("ring = torus(2, 0.5, segs=3, rings=3)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    assert_eq!(s.get_part("ring").unwrap().faces.len(), 9);
    let (s, obs) = eval_strict("cup = revolve([(0, 0), (1, 0), (1, 1), (0, 1)], segs=5)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    let m = s.get_part("cup").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0);
    // Five-sided: the rim ring has exactly 5 vertices at z = 1.
    assert_eq!(m.verts.iter().filter(|v| (v.z - 1.0).abs() < 1e-9 && v.x.hypot(v.y) > 0.5).count(), 5);
    let (s, obs) = eval_strict("ring2 = revolve([(2, 0), (2.5, 0), (2.5, 0.3), (2, 0.3)], segs=3)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    let inv = MeshInvariants::compute(s.get_part("ring2").unwrap());
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0 && inv.volume > 0.0);
    let (s, obs) = eval_strict("p = pipe(1, 0.6, 2, segs=3)");
    assert!(obs.warnings.is_empty(), "unexpected warnings: {:?}", obs.warnings);
    let m = s.get_part("p").unwrap();
    assert_eq!(m.verts.len(), 4 * 3);
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0 && inv.volume > 0.0);

    // Below the floor, counts are clamped with a warning.
    let (s, obs) = eval_strict("ring = torus(2, 0.5, segs=6, rings=2)");
    assert!(obs.warnings.iter().any(|w| w.contains("torus: rings=2 clamped to 3")), "{:?}", obs.warnings);
    assert_eq!(s.get_part("ring").unwrap().faces.len(), 6 * 3);
    let (_, obs) = eval_strict("cup = revolve([(0, 0), (1, 0), (1, 1), (0, 1)], segs=2)");
    assert!(obs.warnings.iter().any(|w| w.contains("revolve: segs=2 clamped to 3")), "{:?}", obs.warnings);

    // Non-integer rings are rejected like other counts.
    let mut s2 = Scene::new();
    assert!(eval_script(&mut s2, Dialect::Pipe, "ring = torus(2, 0.5, rings=3.5)").is_err());

    // The core spec advertises the facet controls on torus.
    assert!(sculta_lang::SPEC_PIPE.contains("torus(R,r,segs=32,rings=)"));
}

#[test]
fn test_ring_sections_loft_to_valid_solid_past_128_points() {
    // Uneven, slightly lumpy control points at three heights, like a muscle cross-section.
    let (s, _) = eval_strict(
        r#"
a = [((10 + 1.5 * sin(3 * 2 * pi * i / 11)) * cos(2 * pi * i / 11), 7 * sin(2 * pi * i / 11)) for i in range(11)]
b = [(9 * cos(2 * pi * i / 13), (8 + cos(2 * 2 * pi * i / 13)) * sin(2 * pi * i / 13)) for i in range(13)]
c = [(6 * cos(2 * pi * i / 9), 5 * sin(2 * pi * i / 9)) for i in range(9)]
m = loft([ring(a, 0), ring(b, 20, per_span=16), ring(c, 45)], segs=400)
"#,
    );
    let mesh = s.get_part("m").unwrap();
    let inv = MeshInvariants::compute(mesh);
    assert!(inv.is_valid_solid(), "{inv:?}");
    assert!(!has_self_intersections(mesh));
    // 400 points per ring survive (the old cap would have resampled to 128).
    let at_z0 = mesh.verts.iter().filter(|v| v.z.abs() < 1e-9).count();
    assert!(at_z0 >= 400, "only {at_z0} vertices on the first ring");
}

#[test]
fn test_branching_lobes_and_through_hole_by_lofting_each_chain_then_add_and_cut() {
    // A body that sprouts a side lobe part-way up and carries a hole running its whole height:
    // each lobe and each hole is its own loft chain, joined with add() / cut().
    let disc = |cx: f64, r: f64, z: f64| {
        let pts: Vec<String> = (0..40)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 40.0;
                format!("({:.6}, {:.6})", cx + r * a.cos(), r * a.sin())
            })
            .collect();
        format!("ring([{}], {z})", pts.join(", "))
    };
    let chain = |cx: &dyn Fn(f64) -> f64, r: f64, z0: i32, z1: i32| -> String {
        let rs: Vec<String> = (z0..=z1).step_by(5).map(|z| disc(cx(z as f64), r, z as f64)).collect();
        format!("loft([{}], segs=40, between=2)", rs.join(", "))
    };
    let script = format!(
        "body = {}\nlobe = {}\nbore = {}\nm = body | add(lobe) | cut(bore)\n",
        chain(&|_| 0.0, 10.0, 0, 40),
        chain(&|z| 8.0 + 0.1 * z, 4.0, 10, 30),
        chain(&|_| 0.0, 2.0, -5, 45),
    );
    let (s, _) = eval_strict(&script);
    let m = s.get_part("m").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.is_valid_solid(), "{inv:?}");
    assert!(!has_self_intersections(m));
    assert_eq!(inv.genus, 1, "the bore is a through-hole");
    assert_eq!(inv.components, 1);
    // The lobe widens the body on one side; the volume sits between body-only minus the bore
    // (about 12,000) and body plus the whole lobe (about 13,300).
    assert!(m.aabb().max.x > 14.0, "lobe missing: max x = {}", m.aabb().max.x);
    assert!((11_500.0..14_500.0).contains(&inv.signed_volume), "volume {}", inv.signed_volume);
}

#[test]
fn test_nested_list_comprehension_runs_first_for_outermost() {
    // Two `for` clauses, as in Python: x is the outer loop, y the inner one.
    let (s, _) = eval_strict("m = box(1, 1, 1, at=[(x * 10, y * 3, 0) for x in range(3) for y in range(4)])\n");
    let m = s.get_part("m").unwrap();
    let inv = MeshInvariants::compute(m);
    assert_eq!(inv.components, 12, "3 x 4 boxes");
    let bb = m.aabb();
    assert!((bb.min.x + 0.5).abs() < 1e-9 && (bb.max.x - 20.5).abs() < 1e-9, "{bb:?}");
    assert!((bb.min.y + 0.5).abs() < 1e-9 && (bb.max.y - 9.5).abs() < 1e-9, "{bb:?}");

    // Three clauses, a clause whose range is empty, and a negative step.
    let (s, _) = eval_strict("m = box(1, 1, 1, at=[(a * 3, b * 3, c * 3) for a in range(2) for b in range(3, 0, -1) for c in range(2)])\n");
    assert_eq!(MeshInvariants::compute(s.get_part("m").unwrap()).components, 12);
    let (s, _) = eval_strict("a = box(1, 1, 1)\nm = box(1, 1, 1, at=[(i, j, 0) for i in range(2) for j in range(0)]) | add(a)\n");
    assert!(s.get_part("m").is_ok());

    // The whole comprehension is capped, not each clause, and a repeated variable is refused.
    let mut sc = Scene::new();
    let e = eval_script(&mut sc, Dialect::Pipe, "xs = [i for i in range(100) for j in range(100)]").unwrap_err();
    assert!(e.contains("exceed limit"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "xs = [i for i in range(3) for i in range(3)]").unwrap_err();
    assert!(e.contains("used by two"), "{e}");
    // The loop variables are restored afterwards.
    let (s, _) = eval_strict("i = 7\nm = box(i, 1, 1, at=[(a, b, 0) for a in range(2) for b in range(2)])\nk = box(i, 2, 3)\n");
    assert!((s.get_part("k").unwrap().aabb().size().x - 7.0).abs() < 1e-9);
}

#[test]
fn test_compound_cutter_with_many_separate_holes_matches_cut_at_list() {
    // A perforation grid built as ONE compound cutter. Past 64 separate shells the localized
    // boolean used to fall back to a single window over the whole cutter and left a non-manifold
    // seam on a plate with spread-out holes (64 holes passed, 81+ failed).
    let a32 = 0.5 * 32.0 * 4.0 * (std::f64::consts::TAU / 32.0).sin(); // area of a 32-gon of radius 2
    for n in [81usize, 200] {
        let pos = |i: usize| format!("({}, {}, 0)", (i % 25) as f64 * 8.0 - 96.0, (i / 25) as f64 * 8.0 - 96.0);
        let list = (0..n).map(pos).collect::<Vec<_>>().join(", ");
        let compound = format!("plate = box(200, 200, 3)\nholes = cyl(2, 10, at=[{list}])\nm = plate | cut(holes)\n");
        let per_hole = format!("plate = box(200, 200, 3)\nh = cyl(2, 10)\nm = plate | cut(h, at=[{list}])\n");
        let (s1, _) = eval_strict(&compound);
        let (s2, _) = eval_strict(&per_hole);
        let (m1, m2) = (s1.get_part("m").unwrap(), s2.get_part("m").unwrap());
        let inv = MeshInvariants::compute(m1);
        assert!(inv.is_valid_solid(), "n={n}: {inv:?}");
        assert!(!has_self_intersections(m1), "n={n}");
        assert_eq!(inv.genus as usize, n, "n={n}: every hole goes through");
        let expect = 200.0 * 200.0 * 3.0 - n as f64 * a32 * 3.0;
        assert!((inv.signed_volume - expect).abs() < 1e-6 * expect, "n={n}: {} vs {expect}", inv.signed_volume);
        let v2 = MeshInvariants::compute(m2).signed_volume;
        assert!((inv.signed_volume - v2).abs() < 1e-9 * v2.abs(), "n={n}: compound {} vs list {v2}", inv.signed_volume);
    }
}

#[test]
fn test_compound_tool_with_many_separate_posts_unions_cleanly() {
    let list = (0..150)
        .map(|i| format!("({}, {}, 6.5)", (i % 25) as f64 * 8.0 - 96.0, (i / 25) as f64 * 8.0 - 96.0))
        .collect::<Vec<_>>()
        .join(", ");
    let (s, _) = eval_strict(&format!("plate = box(200, 200, 3)\nposts = cyl(2, 10, at=[{list}])\nm = plate | add(posts)\n"));
    let m = s.get_part("m").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.is_valid_solid(), "{inv:?}");
    assert!(!has_self_intersections(m));
    assert_eq!((inv.genus as usize, inv.components), (0, 1));
    // Each post (z 1.5 to 11.5) stands on the plate's top face, touching it flush.
    let a32 = 0.5 * 32.0 * 4.0 * (std::f64::consts::TAU / 32.0).sin();
    let expect = 200.0 * 200.0 * 3.0 + 150.0 * a32 * 10.0;
    assert!((inv.signed_volume - expect).abs() < 1e-6 * expect, "{} vs {expect}", inv.signed_volume);
}

#[test]
fn test_hull_offset_fillet_smooth_blend_and_lattice_ops() {
    // hull: a capsule from two spheres, as a list and as a pipe argument.
    let (s, _) = eval_strict("m = hull([sphere(5), sphere(5) | move(30, 0, 0)])\nn = sphere(5) | hull(sphere(5) | move(30, 0, 0))\n");
    for name in ["m", "n"] {
        let part = s.get_part(name).unwrap();
        let inv = MeshInvariants::compute(part);
        assert!(inv.is_valid_solid(), "{name}: {inv:?}");
        assert!((part.aabb().size().x - 40.0).abs() < 1e-6, "{name}");
        assert!(inv.signed_volume > 2.0 * 4.0 / 3.0 * std::f64::consts::PI * 125.0 * 0.9 + 1500.0, "{name}: {}", inv.signed_volume);
    }

    // offset: grows and shrinks a box; rounded outside corners.
    let (s, _) = eval_strict("g = box(20, 20, 20) | offset(2, 0.25)\nk = box(20, 20, 20) | offset(-2, 0.25)\n");
    assert!((s.get_part("g").unwrap().aabb().size().x - 24.0).abs() < 0.1);
    assert!((s.get_part("k").unwrap().aabb().size().x - 16.0).abs() < 0.1);
    assert!(MeshInvariants::compute(s.get_part("g").unwrap()).is_valid_solid());

    // fillet concave: a post on a plate gains a quarter-round where it meets the plate.
    let (s, _) = eval_strict("base = box(40, 40, 4)\npost = cyl(5, 20, z0=2)\njoined = base | add(post)\nm = joined | fillet(3, mode=\"concave\", voxel=0.3)\n");
    let (j, m) = (s.get_part("joined").unwrap(), s.get_part("m").unwrap());
    let (jv, mv) = (MeshInvariants::compute(j).signed_volume, MeshInvariants::compute(m));
    assert!(mv.is_valid_solid(), "{mv:?}");
    // Added ring: 2 pi (r + ~0.2 r) * (1 - pi/4) r^2 is about 2 pi * 6 * 1.93 = 72, allow a wide band.
    assert!(mv.signed_volume > jv + 30.0 && mv.signed_volume < jv + 130.0, "{} vs {jv}", mv.signed_volume);
    assert!((m.aabb().size().z - j.aabb().size().z).abs() < 0.4, "outline height unchanged");

    // smooth_add: more material than the sharp union; smooth_cut leaves a rounded pocket.
    let (s, _) = eval_strict("a = sphere(10)\nb = sphere(8) | move(12, 0, 0)\nsharp = a | add(b)\nm = a | smooth_add(b, 4)\np = box(30, 30, 10) | smooth_cut(sphere(8) | move(0, 0, 5), 3)\n");
    let v = |n: &str| MeshInvariants::compute(s.get_part(n).unwrap());
    assert!(v("m").is_valid_solid() && v("p").is_valid_solid());
    assert!(v("m").signed_volume > v("sharp").signed_volume);
    assert!(v("p").signed_volume < 9000.0 && v("p").signed_volume > 5000.0, "{}", v("p").signed_volume);

    // lattice: struts with a skin keep the outline and lose most of the volume.
    let (s, _) = eval_strict("m = box(40, 40, 40) | lattice(10, 2, shell=1.5)\n");
    let m = s.get_part("m").unwrap();
    let inv = MeshInvariants::compute(m);
    assert!(inv.is_valid_solid(), "{inv:?}");
    assert!((m.aabb().size().x - 40.0).abs() < 1.0);
    assert!(inv.signed_volume < 0.5 * 64_000.0 && inv.signed_volume > 4_000.0, "{}", inv.signed_volume);

    // engrave / emboss: text cut into, or raised from, a curved surface (no boolean involved).
    let (s, _) = eval_strict(
        "body = sphere(20, segs=48)\n\
         word = text3d(\"EVE\", height=12, depth=60) | move(-14, -6, 0)\n\
         cut_in = body | engrave(word, 1.2, 0.3)\n\
         raised = body | emboss(word, 1.2, 0.3)\n",
    );
    let bv = MeshInvariants::compute(s.get_part("body").unwrap()).signed_volume;
    for (name, sign) in [("cut_in", -1.0), ("raised", 1.0)] {
        let part = s.get_part(name).unwrap();
        let inv = MeshInvariants::compute(part);
        assert!(inv.is_valid_solid(), "{name}: {inv:?}");
        let delta = (inv.signed_volume - bv) * sign;
        assert!(delta > 20.0 && delta < 400.0, "{name}: text changed the volume by {delta}");
    }

    // Clear errors for bad requests.
    let mut sc = Scene::new();
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | fillet(2, mode=\"sideways\")").unwrap_err();
    assert!(e.contains("unknown fillet mode"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | hull(5)").unwrap_err();
    assert!(e.contains("mesh"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | lattice(2, 3)").unwrap_err();
    assert!(e.contains("strut must be smaller"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | offset(-6)").unwrap_err();
    assert!(e.contains("empty") || e.contains("vanish"), "{e}");
}

#[test]
fn test_glue_plate_and_setback_ops() {
    // glue_plate: a 10 x 10 plate, 2 mm thick, on top of a sphere "bone", sunk 0.3 mm into it.
    let (s, _) = eval_strict(
        "bone = sphere(20, segs=64)\n\
         outline = extrude2d([(-5, -5), (5, -5), (5, 5), (-5, 5)], 0, 60)\n\
         plate = bone | glue_plate(outline, 2.0, embed=0.3, voxel=0.3)\n\
         both = bone | add(plate)\n",
    );
    let plate = s.get_part("plate").unwrap();
    let inv = MeshInvariants::compute(plate);
    assert!(inv.is_valid_solid(), "{inv:?}");
    assert!(inv.signed_volume > 150.0 && inv.signed_volume < 330.0, "plate volume {}", inv.signed_volume);
    for v in &plate.verts {
        let r = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        assert!(r > 19.3 && r < 22.3, "plate vertex at radius {r}");
    }
    // The plate overlaps the bone by the embed, so the two fuse into one solid.
    let both = MeshInvariants::compute(s.get_part("both").unwrap());
    assert!(both.is_valid_solid() && both.components == 1, "{both:?}");

    // setback: 0.75 mm off a neighbour 0.3 mm away, with a kept glue band, and a neighbour list.
    let (s, _) = eval_strict(
        "a = box(40, 40, 10)\n\
         n1 = box(40, 40, 10) | move(0, 0, 10.3)\n\
         n2 = box(5, 5, 5) | move(100, 0, 0)\n\
         band = box(10, 10, 40)\n\
         plain = a | setback([n1, n2], 0.75, voxel=0.2)\n\
         glued = a | setback(n1, 0.75, keep=band, voxel=0.2)\n",
    );
    let plain = s.get_part("plain").unwrap();
    assert!(MeshInvariants::compute(plain).is_valid_solid());
    assert!((plain.aabb().max.z - 4.55).abs() < 0.25, "set back to {}", plain.aabb().max.z);
    let glued = s.get_part("glued").unwrap();
    assert!(MeshInvariants::compute(glued).is_valid_solid());
    assert!((glued.aabb().max.z - 5.0).abs() < 0.2, "the kept band keeps the surface: {}", glued.aabb().max.z);

    // Clear errors.
    let mut sc = Scene::new();
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | setback(box(2, 2, 2))").unwrap_err();
    assert!(e.contains("distance"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(10, 10, 10) | glue_plate(box(2, 2, 2), 0)").unwrap_err();
    assert!(e.contains("thickness"), "{e}");
}

#[test]
fn test_loft_between_is_smooth_through_rings_without_overshoot() {
    // Circles of radius r at heights z; `between` rings are inserted along the height.
    let circle = |r: f64, z: f64| {
        let pts: Vec<String> = (0..48)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 48.0;
                format!("({:.6}, {:.6})", r * a.cos(), r * a.sin())
            })
            .collect();
        format!("({z}, [{}])", pts.join(", "))
    };
    let radius_at = |mesh: &sculta_core::PolyMesh, z: f64| {
        let rs: Vec<f64> = mesh.verts.iter().filter(|v| (v.z - z).abs() < 1e-9).map(|v| v.x.hypot(v.y)).collect();
        assert!(!rs.is_empty(), "no ring at z={z}");
        (rs.iter().cloned().fold(f64::MAX, f64::min), rs.iter().cloned().fold(0.0, f64::max))
    };

    // A step (10, 10, 20, 20): flat stretches stay flat and the jump never overshoots.
    let step = format!("m = loft([{}, {}, {}, {}], segs=48, between=4)", circle(10.0, 0.0), circle(10.0, 10.0), circle(20.0, 20.0), circle(20.0, 30.0));
    let (s, _) = eval_strict(&step);
    let m = s.get_part("m").unwrap();
    assert!(MeshInvariants::compute(m).is_valid_solid());
    assert!(!has_self_intersections(m));
    for z in [0.0, 10.0, 20.0, 30.0] {
        let (lo, hi) = radius_at(m, z);
        let want = if z < 15.0 { 10.0 } else { 20.0 };
        assert!((lo - want).abs() < 1e-6 && (hi - want).abs() < 1e-6, "ring at z={z} moved: {lo}..{hi}");
    }
    let (lo, hi) = radius_at(m, 6.0); // inside the flat stretch
    assert!((lo - 10.0).abs() < 1e-6 && (hi - 10.0).abs() < 1e-6, "flat stretch bulged: {lo}..{hi}");
    for v in &m.verts {
        let r = v.x.hypot(v.y);
        assert!((10.0 - 1e-6..=20.0 + 1e-6).contains(&r) || r < 1e-9, "overshoot: r={r} at z={}", v.z);
    }
    let faces_straight = {
        let (s0, _) = eval_strict(&step.replace(", between=4", ""));
        s0.get_part("m").unwrap().faces.len()
    };
    assert!(m.faces.len() > 4 * faces_straight, "between rings were not inserted");

    // A curving profile (10, 14, 16, 17): the surface follows the curve, not the straight chord.
    let (s, _) = eval_strict(&format!("m = loft([{}, {}, {}, {}], segs=48, between=4)", circle(10.0, 0.0), circle(14.0, 10.0), circle(16.0, 20.0), circle(17.0, 30.0)));
    let (lo, _) = radius_at(s.get_part("m").unwrap(), 6.0);
    assert!(lo > 10.0 + 0.6 * 4.0 + 0.05, "z=6 radius {lo} is not above the straight chord (12.4)");
}

#[test]
fn robot_ops_hollow_wrap_channel_and_graded_lattice_work_in_the_pipe_language() {
    let (s, _) = eval_strict(
        "solid = box(20, 20, 20)
         hollowed = solid | hollow(2)
         graded = solid | hollow(1, 3)
         sleeve = sphere(10, segs=48) | wrap(2, gap=1)
         held = box(24, 24, 24) | lattice(6, 1, strut_end=2.4)
         cut = box(40, 20, 20) | channel([(-30, 0, 0), (0, 3, 0), (30, 0, 0)], 1.5, 6)
",
    );
    let v = |n: &str| MeshInvariants::compute(s.get_part(n).unwrap());
    for n in ["hollowed", "graded", "sleeve", "held", "cut"] {
        assert!(v(n).is_valid_solid(), "{n}: {:?}", v(n));
    }
    let (solid, h, g) = (v("solid").signed_volume, v("hollowed").signed_volume, v("graded").signed_volume);
    assert!(h < solid * 0.6 && h > solid * 0.3, "{h} of {solid}");
    assert!(g > 0.0 && g != h);
    assert!(v("cut").signed_volume < 16_000.0);

    // Clear errors.
    let mut sc = Scene::new();
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(20, 20, 20) | hollow(2, axis=7)").unwrap_err();
    assert!(e.contains("axis must be 0, 1 or 2"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(40, 20, 20) | channel([(-30, 0, 0), (10, 0, 0), (10, 2, 0), (-30, 2, 0)], 1.5, 6)").unwrap_err();
    assert!(e.contains("tighter than the minimum"), "{e}");
    let e = eval_script(&mut sc, Dialect::Pipe, "m = box(20, 20, 20) | wrap(0)").unwrap_err();
    assert!(e.contains("thickness"), "{e}");
}
