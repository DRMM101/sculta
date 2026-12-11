//! Opt-in speed test for `ring()` + `loft` at anatomical scale (150 rings x 64 control points,
//! 512 points per ring, about 150k faces, like a rebuilt Eve muscle segment).
//! Run with: `cargo test --release -p sculta-lang --test perf_loft -- --ignored --nocapture`
//! Budget override: `SCULTA_PERF_LOFT_S` (wall seconds, default 0.5).

use sculta_core::{MeshInvariants, Scene};
use sculta_lang::{eval_script, Dialect};
use std::time::Instant;

#[test]
#[ignore = "perf: run with --release -- --ignored"]
fn perf_ring_loft_anatomical_scale() {
    // Lumpy, drifting cross-sections written as literal points, as a rebuilt Eve part is
    // (a comprehension this size would hit the language's 8192-iteration guard).
    let tau = std::f64::consts::TAU;
    let rings: Vec<String> = (0..150)
        .map(|z| {
            let z = z as f64;
            let pts: Vec<String> = (0..64)
                .map(|i| {
                    let a = tau * i as f64 / 64.0;
                    let x = (20.0 + 3.0 * (5.0 * a + z / 9.0).sin()) * a.cos() + z / 20.0;
                    let y = (14.0 + 2.0 * (3.0 * a + z / 13.0).cos()) * a.sin();
                    format!("({x:.4}, {y:.4})")
                })
                .collect();
            format!("ring([{}], {z})", pts.join(", "))
        })
        .collect();
    let script = format!("m = loft([{}], segs=512)", rings.join(", "));
    let script = script.as_str();
    let mut scene = Scene::new();
    scene.strict_manifold = true;
    let t0 = Instant::now();
    let obs = eval_script(&mut scene, Dialect::Pipe, script).unwrap_or_else(|e| panic!("{e}"));
    let secs = t0.elapsed().as_secs_f64();
    assert!(obs.ok, "{}", obs.text);
    let mesh = scene.get_part("m").unwrap();
    assert!(MeshInvariants::compute(mesh).is_valid_solid());
    let budget: f64 = std::env::var("SCULTA_PERF_LOFT_S").ok().and_then(|v| v.parse().ok()).unwrap_or(0.5);
    println!("perf_ring_loft_anatomical_scale: {} faces in {secs:.3} s (budget {budget} s)", mesh.faces.len());
    assert!(secs <= budget, "too slow: {secs:.3} s > {budget} s");
}
