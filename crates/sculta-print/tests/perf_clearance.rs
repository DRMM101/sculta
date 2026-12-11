//! Opt-in speed and memory test for the multi-part clearance check on high-poly meshes.
//!
//! Run with: `cargo test --release -p sculta-print --test perf_clearance -- --ignored --nocapture`
//! Budgets (override for slower machines): `SCULTA_PERF_TIME_S` (wall seconds) and
//! `SCULTA_PERF_RSS_MB` (peak resident memory). Peak memory is read from `/usr/bin/time`
//! (`-l` on macOS, `-v` on Linux); if it is missing, only time is checked.

use std::f64::consts::PI;
use std::path::PathBuf;
use std::process::Command;
use std::time::Instant;

/// Binary STL of a UV sphere with `u * v * 2` triangles (poles included as thin quads).
fn sphere_stl(center: [f64; 3], r: f64, u: usize, v: usize) -> Vec<u8> {
    let p = |i: usize, j: usize| {
        let th = 2.0 * PI * (i % u) as f64 / u as f64;
        let ph = PI * j as f64 / v as f64;
        [
            (center[0] + r * ph.sin() * th.cos()) as f32,
            (center[1] + r * ph.sin() * th.sin()) as f32,
            (center[2] + r * ph.cos()) as f32,
        ]
    };
    let mut tris = Vec::with_capacity(u * v * 2);
    for j in 0..v {
        for i in 0..u {
            let (a, b, c, d) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1));
            if j != 0 {
                tris.push([a, c, b]);
            }
            if j != v - 1 {
                tris.push([a, d, c]);
            }
        }
    }
    let mut out = vec![0u8; 80];
    out.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for t in tris {
        out.extend_from_slice(&[0u8; 12]);
        for vtx in t {
            for c in vtx {
                out.extend_from_slice(&c.to_le_bytes());
            }
        }
        out.extend_from_slice(&[0u8; 2]);
    }
    out
}

fn env_budget(key: &str, default: f64) -> f64 {
    std::env::var(key).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

#[test]
#[ignore = "perf: run with --release -- --ignored"]
fn perf_clearance_highpoly_pad_region() {
    let dir = std::env::temp_dir().join(format!("sculta_perf_clearance_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // Two ~240k-triangle spheres 0.36 mm apart (a glue gap), like an Eve muscle on a bone.
    let (a, b) = (dir.join("muscle.stl"), dir.join("bone.stl"));
    std::fs::write(&a, sphere_stl([-20.18, 0.0, 30.0], 20.0, 600, 200)).unwrap();
    std::fs::write(&b, sphere_stl([20.18, 0.0, 30.0], 20.0, 600, 200)).unwrap();
    let script = dir.join("scene.sculta");
    std::fs::write(
        &script,
        format!("muscle = load(\"{}\")\nbone = load(\"{}\")\n", a.display(), b.display()),
    )
    .unwrap();
    let ex = dir.join("ex.json");
    std::fs::write(
        &ex,
        r#"[{"part_a":"muscle","part_b":"bone","min_mm":0.30,"max_mm":0.60,
             "region":{"points":[[-0.18,0,30]],"radius_mm":4.0}}]"#,
    )
    .unwrap();

    let bin = PathBuf::from(env!("CARGO_BIN_EXE_sculta-print"));
    let args = [
        "check", script.to_str().unwrap(), "--unit", "mm", "--max-faces", "0", "--skip-wall-thickness",
        "--min-clearance", "0.75", "--clearance-exemptions", ex.to_str().unwrap(), "--json",
    ];
    let time_flag = if cfg!(target_os = "macos") { "-l" } else { "-v" };
    let have_time = std::path::Path::new("/usr/bin/time").exists();
    let t0 = Instant::now();
    let out = if have_time {
        Command::new("/usr/bin/time").arg(time_flag).arg(&bin).args(args).output().unwrap()
    } else {
        Command::new(&bin).args(args).output().unwrap()
    };
    let secs = t0.elapsed().as_secs_f64();
    let stderr = String::from_utf8_lossy(&out.stderr);
    let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap_or_else(|e| panic!("{e}: {stderr}"));

    // Correctness first: the pad is exempt and nothing else is near.
    assert_eq!(v["checks"]["clearance"], "pass", "{v}");
    assert_eq!(v["stats"]["exempt_clearance_pairs"].as_array().unwrap().len(), 1);

    // Peak RSS: macOS prints bytes ("maximum resident set size"), GNU time prints KiB.
    let rss_mb = stderr.lines().find_map(|l| {
        let l = l.trim();
        if let Some(n) = l.strip_suffix("maximum resident set size") {
            n.trim().parse::<f64>().ok().map(|b| b / 1_048_576.0)
        } else {
            l.strip_prefix("Maximum resident set size (kbytes):")
                .and_then(|n| n.trim().parse::<f64>().ok())
                .map(|k| k / 1024.0)
        }
    });
    let (time_budget, rss_budget) = (env_budget("SCULTA_PERF_TIME_S", 6.0), env_budget("SCULTA_PERF_RSS_MB", 1000.0));
    println!("perf_clearance_highpoly_pad_region: {secs:.2} s (budget {time_budget}), peak RSS {rss_mb:?} MB (budget {rss_budget})");
    let _ = std::fs::remove_dir_all(&dir);
    assert!(secs <= time_budget, "too slow: {secs:.2} s > {time_budget} s");
    if let Some(mb) = rss_mb {
        assert!(mb <= rss_budget, "too much memory: {mb:.0} MB > {rss_budget} MB");
    }
}
