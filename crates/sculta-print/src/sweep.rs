// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Swept-motion clearance: move one joint through its range and report, for every part pair that
// changes relative position, the closest approach and the first angle on each side of rest where the
// parts collide (or come closer than a requested gap). Static parts are prepared once (flattened
// triangles and search tree), so a sweep costs one flatten of the moving parts per sample.

use std::collections::{BTreeMap, BTreeSet};

use serde::Serialize;

use sculta_core::kinematics::{JointKind, KinematicTree};
use sculta_core::mesh::PolyMesh;
use sculta_core::spatial::{clearance_prepared, PreparedMesh};

use crate::{LoadedGeometry, LoadedInput};

#[derive(Debug, Clone)]
pub struct SweepOptions {
    /// Samples across the joint range (the grid always includes rest). Default 36.
    pub steps: usize,
    /// A pair counts as violating when closer than this (mm); `0` means only overlap counts.
    pub min_gap_mm: f64,
    /// Pairs to skip, in either order, such as the two links of the joint when they overlap by design.
    pub ignore_pairs: Vec<(String, String)>,
    /// Out-of-range pose values are never used; this bounds a `continuous` joint's sweep (degrees).
    pub continuous_half_range_deg: f64,
}

impl Default for SweepOptions {
    fn default() -> Self {
        Self { steps: 36, min_gap_mm: 0.0, ignore_pairs: Vec::new(), continuous_half_range_deg: 180.0 }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct PairSweep {
    pub moving: String,
    pub other: String,
    /// Closest approach over the sampled range (0 when they overlap).
    pub min_distance_mm: f64,
    /// Joint value at that closest approach.
    pub at_value: f64,
    /// Already violating at rest, so no onset angle is meaningful (often parts that touch by design).
    pub violates_at_rest: bool,
    /// Smallest value above rest where the pair violates, refined to ~0.01 of a step.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_violation_above: Option<f64>,
    /// Largest value below rest where the pair violates.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_violation_below: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct SweepReport {
    pub joint: String,
    pub unit: &'static str,
    pub lower: f64,
    pub upper: f64,
    pub steps: usize,
    pub moved_parts: Vec<String>,
    /// Pairs that violate somewhere in range (rest included), worst first.
    pub violations: Vec<PairSweep>,
    /// Every checked pair that stayed clear, closest first.
    pub clear_pairs: Vec<PairSweep>,
    pub collision_free: bool,
}

/// Copy of `mesh` moved by `t`.
fn moved(mesh: &PolyMesh, t: &sculta_core::kinematics::Rigid) -> PolyMesh {
    let mut m = mesh.clone();
    t.apply_mesh(&mut m);
    m
}

fn violates(min_gap: f64, intersecting: bool, d: f64) -> bool {
    intersecting || (min_gap > 0.0 && d < min_gap)
}

pub fn sweep_joint(
    parts: &BTreeMap<String, PolyMesh>,
    tree: &KinematicTree,
    joint: &str,
    opts: &SweepOptions,
) -> Result<SweepReport, String> {
    if opts.steps == 0 || opts.steps > 100_000 {
        return Err("sweep: steps must be between 1 and 100000".into());
    }
    if !(opts.min_gap_mm.is_finite() && opts.min_gap_mm >= 0.0) {
        return Err("sweep: min gap must be finite and >= 0".into());
    }
    let names: BTreeSet<String> = parts.keys().cloned().collect();
    tree.validate(&names)?;
    let j = tree.joints.iter().find(|j| j.name == joint).ok_or_else(|| format!("sweep: unknown joint '{joint}'"))?;
    if j.kind == JointKind::Fixed {
        return Err(format!("sweep: joint '{joint}' is fixed"));
    }
    let (lo, hi) = match j.kind {
        JointKind::Continuous => (-opts.continuous_half_range_deg, opts.continuous_half_range_deg),
        _ => (j.lower.unwrap_or(0.0), j.upper.unwrap_or(0.0)),
    };
    let unit = if j.kind == JointKind::Prismatic { "mm" } else { "deg" };
    let moving_set = tree.subtree(joint)?;
    let ignore = |a: &str, b: &str| opts.ignore_pairs.iter().any(|(x, y)| (x == a && y == b) || (x == b && y == a));

    // Statics are prepared once.
    let statics: Vec<(&String, &PolyMesh, PreparedMesh)> = parts
        .iter()
        .filter(|(n, _)| !moving_set.contains(*n))
        .map(|(n, m)| (n, m, PreparedMesh::new(m)))
        .collect();
    let movers: Vec<(&String, &PolyMesh)> = parts.iter().filter(|(n, _)| moving_set.contains(*n)).collect();
    let pairs: Vec<(usize, usize)> = (0..movers.len())
        .flat_map(|m| (0..statics.len()).map(move |s| (m, s)))
        .filter(|&(m, s)| !ignore(movers[m].0, statics[s].0))
        .collect();

    // Value -> (moving part index -> posed mesh). Only this joint moves; others stay at rest.
    let posed_at = |q: f64| -> Result<Vec<PolyMesh>, String> {
        let t = tree.link_transforms(&names, &BTreeMap::from([(joint.to_string(), q)]), false)?;
        Ok(movers.iter().map(|(n, m)| moved(m, &t[*n])).collect())
    };
    // (closest distance, violating) for one pair at one value, from already posed meshes.
    let measure = |posed: &[PolyMesh], m: usize, s: usize| -> (f64, bool) {
        let r = clearance_prepared(&posed[m], None, statics[s].1, Some(&statics[s].2));
        let d = if r.intersecting { 0.0 } else { r.min_distance };
        (d, violates(opts.min_gap_mm, r.intersecting, d))
    };

    // Grid over the range, forced to contain rest (0) so onset angles are measured from it.
    let mut grid: Vec<f64> = (0..=opts.steps).map(|k| lo + (hi - lo) * k as f64 / opts.steps as f64).collect();
    if lo <= 0.0 && hi >= 0.0 && !grid.iter().any(|v| v.abs() < 1e-12) {
        grid.push(0.0);
        grid.sort_by(f64::total_cmp);
    }
    let rest_idx = grid.iter().position(|v| v.abs() < 1e-12);

    let mut min_d = vec![(f64::INFINITY, 0.0f64); pairs.len()];
    let mut viol: Vec<Vec<bool>> = vec![vec![false; grid.len()]; pairs.len()];
    for (k, &q) in grid.iter().enumerate() {
        let posed = posed_at(q)?;
        for (pi, &(m, s)) in pairs.iter().enumerate() {
            let (d, v) = measure(&posed, m, s);
            viol[pi][k] = v;
            if d < min_d[pi].0 {
                min_d[pi] = (d, q);
            }
        }
    }

    // Bisect between a clear grid value and the next violating one to sharpen the onset.
    let bisect = |pi: usize, clear: f64, bad: f64| -> Result<f64, String> {
        let (m, s) = pairs[pi];
        let (mut a, mut b) = (clear, bad);
        for _ in 0..24 {
            if (b - a).abs() < 0.01 * ((hi - lo) / opts.steps as f64).abs().max(1e-9) {
                break;
            }
            let mid = 0.5 * (a + b);
            let posed = posed_at(mid)?;
            // Only the moving part of this pair is needed, but posing all is cheap next to the query.
            if measure(&posed, m, s).1 {
                b = mid;
            } else {
                a = mid;
            }
        }
        Ok(b)
    };

    let mut violations = Vec::new();
    let mut clear_pairs = Vec::new();
    for (pi, &(m, s)) in pairs.iter().enumerate() {
        let at_rest = rest_idx.map(|r| viol[pi][r]).unwrap_or(false);
        let mut ps = PairSweep {
            moving: movers[m].0.clone(),
            other: statics[s].0.clone(),
            min_distance_mm: min_d[pi].0,
            at_value: min_d[pi].1,
            violates_at_rest: at_rest,
            first_violation_above: None,
            first_violation_below: None,
        };
        let any = viol[pi].iter().any(|v| *v);
        if any && !at_rest {
            if let Some(r) = rest_idx {
                // Walk outward from rest on each side.
                if let Some(k) = (r + 1..grid.len()).find(|&k| viol[pi][k]) {
                    ps.first_violation_above = Some(bisect(pi, grid[k - 1], grid[k])?);
                }
                if let Some(k) = (0..r).rev().find(|&k| viol[pi][k]) {
                    ps.first_violation_below = Some(bisect(pi, grid[k + 1], grid[k])?);
                }
            } else if let Some(k) = (1..grid.len()).find(|&k| viol[pi][k]) {
                // Range excludes rest: report the first violating value from the nearest end.
                ps.first_violation_above = Some(bisect(pi, grid[k - 1], grid[k])?);
            }
        }
        if any {
            violations.push(ps);
        } else {
            clear_pairs.push(ps);
        }
    }
    violations.sort_by(|a, b| a.min_distance_mm.total_cmp(&b.min_distance_mm));
    clear_pairs.sort_by(|a, b| a.min_distance_mm.total_cmp(&b.min_distance_mm));
    Ok(SweepReport {
        joint: joint.to_string(),
        unit,
        lower: lo,
        upper: hi,
        steps: opts.steps,
        moved_parts: moving_set.into_iter().collect(),
        collision_free: violations.is_empty(),
        violations,
        clear_pairs,
    })
}

impl LoadedInput {
    /// Sweep `joint` of `tree` over this (mm-scaled) scene, or every non-fixed joint when `joint`
    /// is `None`. A single mesh has no parts to move.
    pub fn sweep_joints(&self, tree: &KinematicTree, joint: Option<&str>, opts: &SweepOptions) -> Result<Vec<SweepReport>, String> {
        let LoadedGeometry::Scene(s) = &self.geometry else {
            return Err("sweep needs a scene of several named parts, not a single mesh".into());
        };
        let parts: BTreeMap<String, PolyMesh> = s.placed_nodes().map(|n| (n.name.to_string(), n.world_mesh().into_owned())).collect();
        match joint {
            Some(j) => Ok(vec![sweep_joint(&parts, tree, j, opts)?]),
            None => tree
                .joints
                .iter()
                .filter(|j| j.kind != JointKind::Fixed)
                .map(|j| sweep_joint(&parts, tree, &j.name, opts))
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sculta_core::kinematics::Joint;
    use sculta_core::math::Vec3;
    use sculta_core::primitives::make_box;

    fn bx(sx: f64, sy: f64, sz: f64, at: [f64; 3]) -> PolyMesh {
        let mut b = make_box(sx, sy, sz, 1);
        b.translate(Vec3::new(at[0], at[1], at[2]));
        b
    }

    /// A 100 mm arm hinged at x = 0 about z, and a wall 30 mm above it (y = 30).
    fn arm_and_wall(wall_y: f64) -> (BTreeMap<String, PolyMesh>, KinematicTree) {
        let parts = BTreeMap::from([
            ("base".to_string(), bx(10.0, 10.0, 10.0, [-10.0, 0.0, 0.0])),
            ("arm".to_string(), bx(100.0, 6.0, 6.0, [50.0, 0.0, 0.0])),
            ("wall".to_string(), bx(200.0, 4.0, 20.0, [50.0, wall_y, 0.0])),
        ]);
        let tree = KinematicTree {
            joints: vec![Joint {
                name: "shoulder".into(),
                kind: JointKind::Revolute,
                parent: "base".into(),
                child: "arm".into(),
                origin: [0.0, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                lower: Some(-90.0),
                upper: Some(90.0),
            }],
        };
        (parts, tree)
    }

    #[test]
    fn finds_the_angle_where_the_arm_hits_the_wall() {
        // Wall face at y = 30 - 2 = 28. The arm tip's top corner (100, 3) reaches y = 28 when
        // 100 sin(a) + 3 cos(a) = 28 -> a ~ 14.5 degrees.
        let (parts, tree) = arm_and_wall(30.0);
        let opts = SweepOptions { steps: 36, ignore_pairs: vec![("base".into(), "arm".into())], ..Default::default() };
        let r = sweep_joint(&parts, &tree, "shoulder", &opts).unwrap();
        assert!(!r.collision_free);
        let v = r.violations.iter().find(|p| p.other == "wall").expect("arm/wall violation");
        let want = (28.0f64 / (100.0f64.powi(2) + 3.0f64.powi(2)).sqrt()).asin().to_degrees() - (3.0f64 / 100.0).atan().to_degrees();
        let got = v.first_violation_above.expect("onset above rest");
        assert!((got - want).abs() < 0.2, "onset {got} vs analytic {want}");
        assert!(v.first_violation_below.is_none(), "wall is on the +y side only");
        assert_eq!(r.moved_parts, vec!["arm".to_string()]);
    }

    #[test]
    fn a_clear_range_reports_no_collision_and_the_closest_approach() {
        let (parts, tree) = arm_and_wall(400.0);
        let r = sweep_joint(&parts, &tree, "shoulder", &SweepOptions { ignore_pairs: vec![("base".into(), "arm".into())], ..Default::default() }).unwrap();
        assert!(r.collision_free && r.violations.is_empty());
        assert!(r.clear_pairs.iter().all(|p| p.min_distance_mm > 0.0));
    }

    #[test]
    fn a_min_gap_moves_the_onset_earlier_and_rest_contact_is_marked() {
        // Wall face at y = 78: the arm tip reaches it near 50 degrees.
        let (parts, tree) = arm_and_wall(80.0);
        let ignore = vec![("base".to_string(), "arm".to_string())];
        let onset = |gap: f64| {
            let r = sweep_joint(&parts, &tree, "shoulder", &SweepOptions { steps: 90, min_gap_mm: gap, ignore_pairs: ignore.clone(), ..Default::default() }).unwrap();
            r.violations.iter().find(|p| p.other == "wall").and_then(|p| p.first_violation_above)
        };
        let plain = onset(0.0).expect("collides without a gap");
        let padded = onset(20.0).expect("collides sooner with a 20 mm gap");
        assert!((45.0..55.0).contains(&plain), "{plain}");
        assert!(padded < plain - 3.0, "padded {padded} vs plain {plain}");
        // A part that overlaps its neighbour at rest is marked, with no onset angle.
        let mut overlap = parts.clone();
        overlap.insert("base".into(), bx(20.0, 10.0, 10.0, [0.0, 0.0, 0.0]));
        let r = sweep_joint(&overlap, &tree, "shoulder", &SweepOptions::default()).unwrap();
        let p = r.violations.iter().find(|p| p.other == "base").expect("base/arm overlap");
        assert!(p.violates_at_rest && p.first_violation_above.is_none() && p.first_violation_below.is_none(), "{p:?}");
    }

    #[test]
    fn bad_requests_are_errors() {
        let (parts, tree) = arm_and_wall(30.0);
        assert!(sweep_joint(&parts, &tree, "nope", &SweepOptions::default()).is_err());
        assert!(sweep_joint(&parts, &tree, "shoulder", &SweepOptions { steps: 0, ..Default::default() }).is_err());
        assert!(sweep_joint(&parts, &tree, "shoulder", &SweepOptions { min_gap_mm: -1.0, ..Default::default() }).is_err());
    }
}
