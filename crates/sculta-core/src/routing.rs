// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Tendon and cable routing: a smooth centreline through waypoints, a minimum-bend-radius check, and
// a round channel solid swept along it that can be subtracted from a part.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::math::Vec3;
use crate::mesh::PolyMesh;

/// Samples of the swept path (the sweep primitive allows 256).
const MAX_PATH_POINTS: usize = 200;
const PROFILE_SIDES: usize = 16;

/// One tendon/cable path.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Route {
    pub name: String,
    /// Waypoints in world mm; the smooth path passes through every one.
    pub points: Vec<[f64; 3]>,
    /// Channel radius in mm (the cable plus running clearance, as the caller decides).
    pub radius: f64,
    /// Tightest allowed bend of the centreline, mm. Must be at least the channel radius.
    pub min_bend_radius: f64,
}

/// The routed centreline and what was measured on it.
#[derive(Debug, Clone)]
pub struct RoutedPath {
    pub centerline: Vec<Vec3>,
    pub length: f64,
    /// Smallest radius of curvature along the path (infinite for a straight run).
    pub tightest_bend: f64,
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn catmull_rom(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: f64) -> Vec3 {
    let (t2, t3) = (t * t, t * t * t);
    let term = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| -> Vec3 {
        (b * 2.0 + (c - a) * t + (a * 2.0 - b * 5.0 + c * 4.0 - d) * t2 + (b * 3.0 - a - c * 3.0 + d) * t3) * 0.5
    };
    term(p0, p1, p2, p3)
}

fn path_length(pts: &[Vec3]) -> f64 {
    pts.windows(2).map(|w| (w[1] - w[0]).len()).sum()
}

/// Resamples a polyline to `n` points evenly spaced by arc length.
fn resample(pts: &[Vec3], n: usize) -> Vec<Vec3> {
    let total = path_length(pts);
    if total <= 0.0 || n < 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n);
    let (mut seg, mut acc) = (0usize, 0.0);
    for i in 0..n {
        let target = total * i as f64 / (n - 1) as f64;
        while seg + 2 < pts.len() && acc + (pts[seg + 1] - pts[seg]).len() < target {
            acc += (pts[seg + 1] - pts[seg]).len();
            seg += 1;
        }
        let l = (pts[seg + 1] - pts[seg]).len();
        let u = if l > 0.0 { ((target - acc) / l).clamp(0.0, 1.0) } else { 0.0 };
        out.push(pts[seg] + (pts[seg + 1] - pts[seg]) * u);
    }
    out
}

/// Radius of the circle through three points; infinite when they are collinear.
fn circumradius(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let (ab, bc, ca) = ((b - a).len(), (c - b).len(), (a - c).len());
    let area2 = (b - a).cross(c - a).len();
    if area2 <= 1e-12 {
        f64::INFINITY
    } else {
        ab * bc * ca / (2.0 * area2)
    }
}

/// Builds the smooth centreline for `route` and measures its tightest bend. Refuses a path that is
/// tighter than `min_bend_radius`, or whose radius cannot fit the bend.
pub fn route_path(route: &Route) -> Result<RoutedPath, String> {
    let name = &route.name;
    if route.points.len() < 2 {
        return Err(format!("route '{name}': needs at least 2 points"));
    }
    if route.points.iter().flatten().any(|c| !c.is_finite()) {
        return Err(format!("route '{name}': points must be finite"));
    }
    if !(route.radius.is_finite() && route.radius > 0.0) {
        return Err(format!("route '{name}': radius must be a positive number"));
    }
    if !(route.min_bend_radius.is_finite() && route.min_bend_radius >= route.radius) {
        return Err(format!("route '{name}': min_bend_radius must be at least the channel radius ({} mm)", route.radius));
    }
    let ctrl: Vec<Vec3> = route.points.iter().map(|&p| v(p)).collect();
    if ctrl.windows(2).any(|w| (w[1] - w[0]).len() < 1e-6) {
        return Err(format!("route '{name}': two consecutive points coincide"));
    }
    // Dense Catmull-Rom through the waypoints (end points are mirrored so the ends stay straight-ish).
    let n = ctrl.len();
    let mut dense = Vec::new();
    for i in 0..n - 1 {
        let p0 = if i == 0 { ctrl[0] * 2.0 - ctrl[1] } else { ctrl[i - 1] };
        let p3 = if i + 2 >= n { ctrl[n - 1] * 2.0 - ctrl[n - 2] } else { ctrl[i + 2] };
        for s in 0..40 {
            dense.push(catmull_rom(p0, ctrl[i], ctrl[i + 1], p3, s as f64 / 40.0));
        }
    }
    dense.push(ctrl[n - 1]);
    let len = path_length(&dense);
    let count = ((len / (route.radius * 0.5)).ceil() as usize).clamp(8, MAX_PATH_POINTS);
    let centerline = resample(&dense, count);
    // Curvature over a window of about the channel radius so sampling noise does not read as a kink.
    let step = ((route.radius * 1.5) / (len / (count - 1) as f64)).ceil().max(1.0) as usize;
    let mut tightest = f64::INFINITY;
    for i in step..centerline.len().saturating_sub(step) {
        tightest = tightest.min(circumradius(centerline[i - step], centerline[i], centerline[i + step]));
    }
    // Tolerance for the finite sampling of a smooth curve.
    if tightest < route.min_bend_radius * 0.98 {
        return Err(format!(
            "route '{name}': bend radius {tightest:.2} mm is tighter than the minimum {:.2} mm; move the waypoints apart or soften the turn",
            route.min_bend_radius
        ));
    }
    Ok(RoutedPath { length: path_length(&centerline), centerline, tightest_bend: tightest })
}

/// The solid round channel along a validated path.
pub fn channel_solid(route: &Route, op_id: u32) -> Result<(PolyMesh, RoutedPath), String> {
    let path = route_path(route)?;
    let prof: Vec<(f64, f64)> = (0..PROFILE_SIDES)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / PROFILE_SIDES as f64;
            (route.radius * a.cos(), route.radius * a.sin())
        })
        .collect();
    let solid = crate::curves::make_sweep_advanced(&prof, &path.centerline, 1.0, 0.0, false, op_id)
        .map_err(|e| format!("route '{}': {e}", route.name))?;
    Ok((solid, path))
}

/// Subtracts every route's channel from `part`. Fails if a channel misses the part entirely or the
/// result is not a closed solid.
pub fn cut_channels(part: &PolyMesh, routes: &[Route], op_id: u32) -> Result<(PolyMesh, Vec<RoutedPath>), String> {
    let mut cur = part.clone();
    let mut paths = Vec::new();
    for (i, r) in routes.iter().enumerate() {
        let (solid, path) = channel_solid(r, op_id + i as u32)?;
        let before = cur.signed_volume().abs();
        cur = boolean_op(&cur, &solid, BoolOp::Difference, Some(&r.name), op_id + i as u32)
            .map_err(|e| format!("route '{}': cutting the channel failed: {e}", r.name))?;
        if (before - cur.signed_volume().abs()).abs() < 1e-9 {
            return Err(format!("route '{}': the channel does not touch the part", r.name));
        }
        if !crate::invariants::MeshInvariants::compute(&cur).is_valid_solid() {
            return Err(format!("route '{}': the cut left a part that is not a closed solid", r.name));
        }
        paths.push(path);
    }
    Ok((cur, paths))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(points: Vec<[f64; 3]>, radius: f64, bend: f64) -> Route {
        Route { name: "t".into(), points, radius, min_bend_radius: bend }
    }

    #[test]
    fn straight_route_has_no_bend_and_matches_its_length() {
        let p = route_path(&route(vec![[0.0, 0.0, 0.0], [40.0, 0.0, 0.0]], 1.0, 3.0)).unwrap();
        assert!(p.tightest_bend.is_infinite() || p.tightest_bend > 1e4);
        assert!((p.length - 40.0).abs() < 0.01);
    }

    #[test]
    fn a_gentle_arc_passes_and_a_hairpin_is_refused() {
        let arc = route(vec![[0.0, 0.0, 0.0], [20.0, 8.0, 0.0], [40.0, 0.0, 0.0]], 1.0, 5.0);
        let ok = route_path(&arc).unwrap();
        assert!(ok.tightest_bend >= 5.0 * 0.98, "bend {}", ok.tightest_bend);
        let hairpin = route(vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 2.0, 0.0], [0.0, 2.0, 0.0]], 1.0, 5.0);
        let e = route_path(&hairpin).unwrap_err();
        assert!(e.contains("tighter than the minimum"), "{e}");
    }

    #[test]
    fn rejects_bad_inputs() {
        assert!(route_path(&route(vec![[0.0; 3]], 1.0, 3.0)).is_err());
        assert!(route_path(&route(vec![[0.0; 3], [5.0, 0.0, 0.0]], 0.0, 3.0)).is_err());
        assert!(route_path(&route(vec![[0.0; 3], [5.0, 0.0, 0.0]], 2.0, 1.0)).unwrap_err().contains("at least the channel radius"));
        assert!(route_path(&route(vec![[0.0; 3], [0.0; 3]], 1.0, 3.0)).unwrap_err().contains("coincide"));
    }

    #[test]
    fn cutting_a_channel_removes_the_expected_volume_and_stays_solid() {
        let block = crate::primitives::make_box(40.0, 20.0, 20.0, 1);
        let bb = block.aabb();
        let cz = (bb.min.z + bb.max.z) * 0.5;
        let (x0, x1) = (bb.min.x - 5.0, bb.max.x + 5.0);
        let r = route(vec![[x0, 0.0, cz], [x1, 0.0, cz]], 2.0, 6.0);
        let before = block.signed_volume().abs();
        let (out, paths) = cut_channels(&block, &[r], 10).unwrap();
        let removed = before - out.signed_volume().abs();
        let ideal = 40.0 * 0.5 * PROFILE_SIDES as f64 * 4.0 * (std::f64::consts::TAU / PROFILE_SIDES as f64).sin();
        assert!((removed - ideal).abs() / ideal < 0.02, "removed {removed}, expected {ideal}");
        assert_eq!(paths.len(), 1);
        assert!(crate::invariants::MeshInvariants::compute(&out).is_valid_solid());
    }

    #[test]
    fn a_channel_that_misses_the_part_is_reported() {
        let block = crate::primitives::make_box(10.0, 10.0, 10.0, 1);
        let r = route(vec![[100.0, 100.0, 100.0], [140.0, 100.0, 100.0]], 1.0, 3.0);
        assert!(cut_channels(&block, &[r], 10).is_err());
    }
}
