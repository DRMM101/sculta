// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Fit helpers: pins and holes with print compensation, and living-hinge grooves. Features sit on a
// surface point with an outward normal and reach into (hole, groove) or out of (pin) the part.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::math::Vec3;
use crate::mesh::PolyMesh;
use crate::split::{disc, frame, prism, OVERLAP};

/// Where a feature sits: a point on the surface and the direction pointing out of the part.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Site {
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

fn site(s: &Site) -> Result<(Vec3, (Vec3, Vec3, Vec3)), String> {
    let n = Vec3::new(s.normal[0], s.normal[1], s.normal[2]);
    if s.point.iter().chain(s.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err("the site needs a finite point and a non-zero normal".into());
    }
    Ok((Vec3::new(s.point[0], s.point[1], s.point[2]), frame(n)))
}

fn positive(v: f64, what: &str) -> Result<(), String> {
    if v.is_finite() && v > 0.0 {
        Ok(())
    } else {
        Err(format!("{what} must be a positive number"))
    }
}

/// Radii to model so that, after the printer's over- and under-extrusion (`compensation` mm per
/// side), a pin of `nominal_radius` fits a hole with `clearance` mm of radial gap. Returns
/// `(pin_radius, hole_radius)`.
pub fn fit_radii(nominal_radius: f64, clearance: f64, compensation: f64) -> Result<(f64, f64), String> {
    positive(nominal_radius, "radius")?;
    if !(clearance.is_finite() && clearance >= 0.0 && compensation.is_finite() && compensation >= 0.0) {
        return Err("clearance and compensation must be zero or more".into());
    }
    let pin = nominal_radius - compensation;
    if pin <= 0.0 {
        return Err("compensation is larger than the pin radius".into());
    }
    Ok((pin, nominal_radius + clearance + compensation))
}

fn removed(before: &PolyMesh, after: &PolyMesh) -> f64 {
    before.signed_volume().abs() - after.signed_volume().abs()
}

/// Drills a round blind hole of `radius` and `depth` into the part at `at`.
pub fn cut_hole(part: &PolyMesh, at: &Site, radius: f64, depth: f64, op_id: u32) -> Result<PolyMesh, String> {
    positive(radius, "radius")?;
    positive(depth, "depth")?;
    let (o, f) = site(at)?;
    let tool = prism(o, f, &disc(0.0, 0.0, radius), -depth, OVERLAP, op_id);
    let out = boolean_op(part, &tool, BoolOp::Difference, Some("hole"), op_id).map_err(|e| format!("hole failed: {e}"))?;
    if removed(part, &out) < tool.signed_volume().abs() * (depth / (depth + OVERLAP)) * 0.5 {
        return Err("hole: the site is not on the part's surface".into());
    }
    Ok(out)
}

/// Adds a round pin of `radius` standing `length` out of the surface at `at`.
pub fn add_pin(part: &PolyMesh, at: &Site, radius: f64, length: f64, op_id: u32) -> Result<PolyMesh, String> {
    positive(radius, "radius")?;
    positive(length, "length")?;
    let (o, f) = site(at)?;
    // The pin must be rooted: its embedded base has to overlap the part, or it would float free.
    let root = prism(o, f, &disc(0.0, 0.0, radius), -OVERLAP, 0.0, op_id);
    let rooted = boolean_op(part, &root, BoolOp::Intersect, Some("pin"), op_id).map(|m| m.signed_volume().abs()).unwrap_or(0.0);
    if rooted < root.signed_volume().abs() * 0.5 {
        return Err("pin: the site is not on the part's surface".into());
    }
    let tool = prism(o, f, &disc(0.0, 0.0, radius), -OVERLAP, length, op_id);
    let out = boolean_op(part, &tool, BoolOp::Union, Some("pin"), op_id).map_err(|e| format!("pin failed: {e}"))?;
    Ok(out)
}

/// Cuts a straight groove (a living hinge) into the surface: `length` along `along`, `width` across
/// it, `depth` into the part at `at`.
pub fn cut_groove(part: &PolyMesh, at: &Site, along: [f64; 3], length: f64, width: f64, depth: f64, op_id: u32) -> Result<PolyMesh, String> {
    positive(length, "length")?;
    positive(width, "width")?;
    positive(depth, "depth")?;
    let (o, (_, _, n)) = site(at)?;
    let a = Vec3::new(along[0], along[1], along[2]);
    let a = a - n * a.dot(n);
    if a.len() < 1e-9 {
        return Err("groove: the direction must lie along the surface, not along the normal".into());
    }
    let u = a.normalized();
    let v = n.cross(u);
    let hl = length * 0.5;
    let hw = width * 0.5;
    let tool = prism(o, (u, v, n), &[(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)], -depth, OVERLAP, op_id);
    let out = boolean_op(part, &tool, BoolOp::Difference, Some("groove"), op_id).map_err(|e| format!("groove failed: {e}"))?;
    if removed(part, &out) < tool.signed_volume().abs() * (depth / (depth + OVERLAP)) * 0.5 {
        return Err("groove: it does not lie in the part's surface".into());
    }
    if !crate::invariants::MeshInvariants::compute(&out).is_valid_solid() {
        return Err("groove: the cut left a part that is not a closed solid (a groove through the whole part?)".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn top() -> Site {
        Site { point: [0.0, 0.0, 10.0], normal: [0.0, 0.0, 1.0] }
    }

    fn disc_area(r: f64) -> f64 {
        let n = crate::split::ROUND_SEGS as f64;
        0.5 * n * r * r * (std::f64::consts::TAU / n).sin()
    }

    #[test]
    fn a_compensated_pin_and_hole_end_up_exactly_the_clearance_apart_once_printed() {
        let (pin, hole) = fit_radii(4.0, 0.2, 0.1).unwrap();
        // The printer grows a pin and shrinks a hole by the compensation.
        assert!(((pin + 0.1) - 4.0).abs() < 1e-12);
        assert!(((hole - 0.1) - (4.0 + 0.2)).abs() < 1e-12);
        assert!(fit_radii(0.05, 0.2, 0.1).is_err());
        assert!(fit_radii(4.0, -1.0, 0.1).is_err());
    }

    #[test]
    fn a_hole_and_a_pin_change_the_volume_by_their_size() {
        let b = crate::primitives::make_box(30.0, 30.0, 20.0, 1);
        let v0 = b.signed_volume().abs();
        let h = cut_hole(&b, &top(), 2.0, 8.0, 3).unwrap();
        assert!((v0 - h.signed_volume().abs() - disc_area(2.0) * 8.0).abs() < 0.5);
        let p = add_pin(&b, &top(), 2.0, 6.0, 3).unwrap();
        assert!((p.signed_volume().abs() - v0 - disc_area(2.0) * 6.0).abs() < 0.5);
        let off = Site { point: [0.0, 0.0, 40.0], normal: [0.0, 0.0, 1.0] };
        assert!(cut_hole(&b, &off, 2.0, 8.0, 3).is_err());
        assert!(add_pin(&b, &off, 2.0, 6.0, 3).is_err());
    }

    #[test]
    fn a_groove_leaves_a_thin_web_and_stays_closed() {
        let b = crate::primitives::make_box(30.0, 30.0, 4.0, 1);
        let site = Site { point: [0.0, 0.0, 2.0], normal: [0.0, 0.0, 1.0] };
        let g = cut_groove(&b, &site, [0.0, 1.0, 0.0], 30.0 + 2.0, 3.0, 3.2, 3).unwrap();
        // 30 mm of the groove lies inside the part.
        assert!((b.signed_volume().abs() - g.signed_volume().abs() - 30.0 * 3.0 * 3.2).abs() < 1.0);
        assert!(crate::invariants::MeshInvariants::compute(&g).is_valid_solid());
        assert!(cut_groove(&b, &site, [0.0, 0.0, 1.0], 10.0, 3.0, 3.0, 3).is_err());
    }
}
