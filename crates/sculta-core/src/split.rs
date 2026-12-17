// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Splitting a part along a plane for printing in pieces, with alignment pins (and matching
// sockets with a stated clearance) and through bolt holes.

use serde::{Deserialize, Serialize};
use smallvec::{smallvec, SmallVec};

use crate::boolean::{boolean_op, BoolOp};
use crate::math::Vec3;
use crate::mesh::PolyMesh;

pub(crate) const ROUND_SEGS: usize = 24;
/// How far a tool pokes past the cut plane so the boolean never meets coplanar faces.
pub(crate) const OVERLAP: f64 = 0.5;

/// The cutting plane. Half `a` is on the side the normal points to.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SplitPlane {
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

/// A feature placed on the cut face.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Key {
    /// `pin`: a round pin on half a, with a socket (radius + clearance) in half b.
    /// `bolt`: a round hole of `radius` through `depth` of both halves.
    pub kind: String,
    /// Position; it is projected onto the plane.
    pub at: [f64; 3],
    pub radius: f64,
    /// How far the feature reaches into each half, mm.
    pub depth: f64,
}

#[derive(Debug, Clone)]
pub struct SplitResult {
    pub a: PolyMesh,
    pub b: PolyMesh,
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// Right-handed frame `(u, v, n)` for the plane normal.
pub(crate) fn frame(n: Vec3) -> (Vec3, Vec3, Vec3) {
    let n = n.normalized();
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = n.cross(helper).normalized();
    let v = n.cross(u);
    (u, v, n)
}

/// A solid prism over `outline` (in the plane's `(u, v)`), from `z0` to `z1` along the normal.
pub(crate) fn prism(origin: Vec3, f: (Vec3, Vec3, Vec3), outline: &[(f64, f64)], z0: f64, z1: f64, op_id: u32) -> PolyMesh {
    let (u, v, n) = f;
    let mut m = PolyMesh::new();
    let k = outline.len();
    let mut ring = |z: f64| -> Vec<usize> { outline.iter().map(|&(x, y)| m.add_vert(origin + u * x + v * y + n * z)).collect() };
    let (lo, hi) = (ring(z0), ring(z1));
    for i in 0..k {
        let j = (i + 1) % k;
        m.add_face(smallvec![lo[i], lo[j], hi[j], hi[i]], op_id, Some("side"));
    }
    m.add_face(lo.iter().rev().copied().collect::<SmallVec<[usize; 4]>>(), op_id, Some("cap_lo"));
    m.add_face(hi.iter().copied().collect::<SmallVec<[usize; 4]>>(), op_id, Some("cap_hi"));
    m.ensure_outward_winding();
    m
}

pub(crate) fn disc(cx: f64, cy: f64, r: f64) -> Vec<(f64, f64)> {
    (0..ROUND_SEGS)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / ROUND_SEGS as f64;
            (cx + r * a.cos(), cy + r * a.sin())
        })
        .collect()
}

fn volume(m: &PolyMesh) -> f64 {
    m.signed_volume().abs()
}

/// Splits `part` at `plane`, adding `keys`. `clearance` is the radial gap between a pin and its
/// socket. Errors if the plane misses the part, a key lies outside the part, or any result is not a
/// closed solid.
pub fn split_with_keys(part: &PolyMesh, plane: &SplitPlane, keys: &[Key], clearance: f64, op_id: u32) -> Result<SplitResult, String> {
    if !(clearance.is_finite() && clearance >= 0.0) {
        return Err("split: clearance must be zero or more".into());
    }
    let n = v3(plane.normal);
    if !(n.len().is_finite() && n.len() > 1e-9) || plane.point.iter().any(|c| !c.is_finite()) {
        return Err("split: the plane needs a finite point and a non-zero normal".into());
    }
    let f = frame(n);
    let origin = v3(plane.point);
    let bb = part.aabb();
    let diag = (bb.max - bb.min).len();
    let big = diag * 2.0 + 10.0;
    let slab = [(-big, -big), (big, -big), (big, big), (-big, big)];
    let upper = prism(origin, f, &slab, 0.0, big, op_id);
    let lower = prism(origin, f, &slab, -big, 0.0, op_id);
    let isect = |tool: &PolyMesh| boolean_op(part, tool, BoolOp::Intersect, Some("split"), op_id).map_err(|e| format!("split: cutting failed: {e}"));
    let (mut a, mut b) = (isect(&upper)?, isect(&lower)?);
    if a.faces.is_empty() || b.faces.is_empty() {
        return Err("split: the plane does not pass through the part".into());
    }
    for (i, k) in keys.iter().enumerate() {
        if !(k.radius.is_finite() && k.radius > 0.0 && k.depth.is_finite() && k.depth > 0.0) {
            return Err(format!("split: key {i}: radius and depth must be positive"));
        }
        let rel = v3(k.at) - origin;
        let (x, y) = (rel.dot(f.0), rel.dot(f.1));
        let id = op_id + 1 + i as u32;
        let name = format!("key{i}");
        let tool = |r: f64, z0: f64, z1: f64| prism(origin, f, &disc(x, y, r), z0, z1, id);
        let cut = |m: &PolyMesh, t: &PolyMesh, what: &str| -> Result<PolyMesh, String> {
            let before = volume(m);
            let out = boolean_op(m, t, BoolOp::Difference, Some(&name), id).map_err(|e| format!("split: key {i} ({what}) failed: {e}"))?;
            let removed = before - volume(&out);
            let ideal = volume(t) * k.depth / (k.depth + OVERLAP);
            if removed < ideal * 0.5 {
                return Err(format!("split: key {i} ({what}) is not inside the part at that spot"));
            }
            Ok(out)
        };
        match k.kind.as_str() {
            "pin" => {
                let pin = tool(k.radius, -k.depth, OVERLAP);
                let before = volume(&a);
                // The pin is added to half a, and only counts if it lands in half b's material.
                let socket = tool(k.radius + clearance, -k.depth - clearance, OVERLAP);
                b = cut(&b, &socket, "socket")?;
                a = boolean_op(&a, &pin, BoolOp::Union, Some(&name), id).map_err(|e| format!("split: key {i} (pin) failed: {e}"))?;
                if volume(&a) - before < volume(&pin) * 0.5 * k.depth / (k.depth + OVERLAP) {
                    return Err(format!("split: key {i} (pin) is not on the cut face"));
                }
            }
            "bolt" => {
                a = cut(&a, &tool(k.radius, -OVERLAP, k.depth), "hole in half a")?;
                b = cut(&b, &tool(k.radius, -k.depth, OVERLAP), "hole in half b")?;
            }
            other => return Err(format!("split: key {i}: unknown kind '{other}' (use pin or bolt)")),
        }
    }
    for (label, m) in [("a", &a), ("b", &b)] {
        if !crate::invariants::MeshInvariants::compute(m).is_valid_solid() {
            return Err(format!("split: half {label} is not a closed solid; move the keys away from edges"));
        }
    }
    Ok(SplitResult { a, b })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane_x() -> SplitPlane {
        SplitPlane { point: [0.0, 0.0, 0.0], normal: [1.0, 0.0, 0.0] }
    }

    #[test]
    fn halves_re_sum_to_the_original_volume() {
        let block = crate::primitives::make_box(40.0, 20.0, 20.0, 1);
        let r = split_with_keys(&block, &plane_x(), &[], 0.2, 5).unwrap();
        let (va, vb) = (volume(&r.a), volume(&r.b));
        assert!((va + vb - 16000.0).abs() < 1.0, "{va} + {vb}");
        assert!((va - vb).abs() < 1.0);
    }

    #[test]
    fn a_pin_and_socket_differ_by_exactly_the_clearance() {
        let block = crate::primitives::make_box(40.0, 20.0, 20.0, 1);
        let key = Key { kind: "pin".into(), at: [0.0, 0.0, 0.0], radius: 3.0, depth: 6.0 };
        let r = split_with_keys(&block, &plane_x(), &[key], 0.25, 5).unwrap();
        let area = |rad: f64| 0.5 * ROUND_SEGS as f64 * rad * rad * (std::f64::consts::TAU / ROUND_SEGS as f64).sin();
        let pin = area(3.0) * 6.0;
        let socket = area(3.25) * 6.25;
        let expected_a = 8000.0 + pin;
        let expected_b = 8000.0 - socket;
        assert!((volume(&r.a) - expected_a).abs() < 2.0, "a {} vs {expected_a}", volume(&r.a));
        assert!((volume(&r.b) - expected_b).abs() < 2.0, "b {} vs {expected_b}", volume(&r.b));
    }

    #[test]
    fn a_bolt_hole_goes_through_both_halves() {
        let block = crate::primitives::make_box(40.0, 20.0, 20.0, 1);
        let key = Key { kind: "bolt".into(), at: [0.0, 5.0, 0.0], radius: 1.6, depth: 8.0 };
        let r = split_with_keys(&block, &plane_x(), &[key], 0.0, 5).unwrap();
        let hole = 0.5 * ROUND_SEGS as f64 * 1.6 * 1.6 * (std::f64::consts::TAU / ROUND_SEGS as f64).sin() * 8.0;
        assert!((volume(&r.a) - (8000.0 - hole)).abs() < 1.0);
        assert!((volume(&r.b) - (8000.0 - hole)).abs() < 1.0);
    }

    #[test]
    fn bad_inputs_are_refused() {
        let block = crate::primitives::make_box(40.0, 20.0, 20.0, 1);
        let miss = SplitPlane { point: [100.0, 0.0, 0.0], normal: [1.0, 0.0, 0.0] };
        assert!(split_with_keys(&block, &miss, &[], 0.2, 5).unwrap_err().contains("does not pass"));
        let off = Key { kind: "pin".into(), at: [0.0, 50.0, 0.0], radius: 2.0, depth: 4.0 };
        assert!(split_with_keys(&block, &plane_x(), &[off], 0.2, 5).is_err());
        let odd = Key { kind: "dowel".into(), at: [0.0, 0.0, 0.0], radius: 2.0, depth: 4.0 };
        assert!(split_with_keys(&block, &plane_x(), &[odd], 0.2, 5).unwrap_err().contains("unknown kind"));
        let zero = SplitPlane { point: [0.0; 3], normal: [0.0; 3] };
        assert!(split_with_keys(&block, &zero, &[], 0.2, 5).is_err());
    }
}
