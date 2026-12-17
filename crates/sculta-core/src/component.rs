// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Drop-in components (a servo, a board, a battery, a magnet) and the pockets that hold them. A component is
// described by an envelope and a mass; the pocket is the envelope grown by a clearance, cut straight down from
// the surface so the part can be pushed in along the surface normal.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::fit::Site;
use crate::math::Vec3;
use crate::mesh::PolyMesh;
use crate::split::{disc, frame, prism, OVERLAP, ROUND_SEGS};

/// The outline a component presents to the surface, and how tall it stands along the surface normal.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Envelope {
    /// `size` is `[across, along, height]`; height runs along the surface normal.
    Box { size: [f64; 3] },
    /// A round body; `length` runs along the surface normal.
    Cylinder { radius: f64, length: f64 },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub name: String,
    pub envelope: Envelope,
    /// Mass in grams; carried through to the report for mass-property work.
    #[serde(default)]
    pub mass_g: f64,
}

/// How a component sits in its pocket.
#[derive(Debug, Clone, Copy)]
pub struct PocketSpec {
    /// Turn about the surface normal, in degrees.
    pub spin_deg: f64,
    /// How far below the surface the component's top sits (0 = flush).
    pub recess: f64,
    /// Extra room on every side of the envelope.
    pub clearance: f64,
    /// Least material to leave around and under the pocket.
    pub min_wall: f64,
}

impl Default for PocketSpec {
    fn default() -> Self {
        PocketSpec { spin_deg: 0.0, recess: 0.0, clearance: 0.2, min_wall: 1.0 }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct PocketReport {
    pub name: String,
    /// Volume actually removed from the part.
    pub pocket_volume_mm3: f64,
    pub component_volume_mm3: f64,
    pub mass_g: f64,
    /// Where the component's centre sits once inserted, in the part's frame.
    pub centre: [f64; 3],
    /// Straight insertion direction (out of the part).
    pub insert_dir: [f64; 3],
    /// Tightest material left around the pocket that was checked (mm).
    pub min_wall_mm: f64,
}

fn polygon_area(o: &[(f64, f64)]) -> f64 {
    let n = o.len();
    (0..n).map(|i| o[i].0 * o[(i + 1) % n].1 - o[(i + 1) % n].0 * o[i].1).sum::<f64>().abs() * 0.5
}

/// Footprint outline grown by `grow` on every side, turned by `spin` radians about the normal.
/// Round outlines are circumscribed so the true circle always fits inside the polygon.
fn footprint(env: &Envelope, grow: f64, spin: f64) -> Vec<(f64, f64)> {
    let pts = match *env {
        Envelope::Box { size } => {
            let (hx, hy) = (size[0] * 0.5 + grow, size[1] * 0.5 + grow);
            vec![(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        }
        Envelope::Cylinder { radius, .. } => disc(0.0, 0.0, (radius + grow) / (std::f64::consts::PI / ROUND_SEGS as f64).cos()),
    };
    let (s, c) = spin.sin_cos();
    pts.into_iter().map(|(x, y)| (x * c - y * s, x * s + y * c)).collect()
}

fn height(env: &Envelope) -> f64 {
    match *env {
        Envelope::Box { size } => size[2],
        Envelope::Cylinder { length, .. } => length,
    }
}

fn check(c: &Component) -> Result<(), String> {
    let dims: Vec<f64> = match c.envelope {
        Envelope::Box { size } => size.to_vec(),
        Envelope::Cylinder { radius, length } => vec![radius, length],
    };
    if dims.iter().any(|d| !(d.is_finite() && *d > 0.0)) {
        return Err(format!("component '{}': every dimension must be a positive number", c.name));
    }
    if !(c.mass_g.is_finite() && c.mass_g >= 0.0) {
        return Err(format!("component '{}': mass must be zero or more", c.name));
    }
    Ok(())
}

/// Cuts a pocket for `comp` into `part` at `at`, placed as `spec` says (spin, recess, clearance, wall).
/// Refuses a pocket that would leave less than `min_wall` mm of material around it, or that is not on the part.
pub fn cut_pocket(part: &PolyMesh, comp: &Component, at: &Site, spec: PocketSpec, op_id: u32) -> Result<(PolyMesh, PocketReport), String> {
    let PocketSpec { spin_deg, recess, clearance, min_wall } = spec;
    check(comp)?;
    if !(recess.is_finite() && recess >= 0.0 && clearance.is_finite() && clearance >= 0.0 && min_wall.is_finite() && min_wall >= 0.0 && spin_deg.is_finite()) {
        return Err("pocket: recess, clearance and min_wall must be zero or more".into());
    }
    let n = Vec3::new(at.normal[0], at.normal[1], at.normal[2]);
    if at.point.iter().chain(at.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err("pocket: the site needs a finite point and a non-zero normal".into());
    }
    let o = Vec3::new(at.point[0], at.point[1], at.point[2]);
    let f = frame(n);
    let h = height(&comp.envelope);
    let spin = spin_deg.to_radians();
    let floor = -(recess + h + clearance);

    // The pocket runs from its floor up through the surface, so the component goes in straight along the normal.
    let pocket_outline = footprint(&comp.envelope, clearance, spin);
    let tool = prism(o, f, &pocket_outline, floor, OVERLAP, op_id);

    // SECURITY-style guard: the wall prism is the pocket plus `min_wall` on every side and below. If the part
    // does not fill it, the pocket is too near an edge, too deep, or off the surface. It stops just under the
    // surface plane so the surface itself is not a coplanar face of the test.
    let wall = prism(o, f, &footprint(&comp.envelope, clearance + min_wall, spin), floor - min_wall, -0.01, op_id);
    let filled = boolean_op(part, &wall, BoolOp::Intersect, Some("pocket"), op_id).map(|m| m.signed_volume().abs()).unwrap_or(0.0);
    if filled < wall.signed_volume().abs() * 0.98 {
        return Err(format!("pocket '{}': the part does not leave {min_wall} mm of wall around it (too close to an edge, too deep, or the site is not on the part)", comp.name));
    }

    let out = boolean_op(part, &tool, BoolOp::Difference, Some("pocket"), op_id).map_err(|e| format!("pocket '{}' failed: {e}", comp.name))?;
    if !crate::invariants::MeshInvariants::compute(&out).is_valid_solid() {
        return Err(format!("pocket '{}': the cut left a part that is not a closed solid", comp.name));
    }
    let removed = part.signed_volume().abs() - out.signed_volume().abs();
    let ideal = polygon_area(&pocket_outline) * (recess + h + clearance);
    if removed < ideal * 0.9 {
        return Err(format!("pocket '{}': it removed less than expected; the site is not on the part's surface", comp.name));
    }
    let centre = o + n.normalized() * (-recess - h * 0.5);
    let component_volume = polygon_area(&footprint(&comp.envelope, 0.0, spin)) * h;
    Ok((
        out,
        PocketReport {
            name: comp.name.clone(),
            pocket_volume_mm3: removed,
            component_volume_mm3: component_volume,
            mass_g: comp.mass_g,
            centre: [centre.x, centre.y, centre.z],
            insert_dir: [n.normalized().x, n.normalized().y, n.normalized().z],
            min_wall_mm: min_wall,
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn servo() -> Component {
        Component { name: "servo".into(), envelope: Envelope::Box { size: [10.0, 6.0, 4.0] }, mass_g: 9.0 }
    }

    fn top() -> Site {
        Site { point: [0.0, 0.0, 10.0], normal: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn a_box_pocket_is_the_envelope_plus_clearance_all_round() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let v0 = host.signed_volume().abs();
        let (out, r) = cut_pocket(&host, &servo(), &top(), PocketSpec::default(), 2).unwrap();
        let ideal = 10.4 * 6.4 * 4.2;
        assert!((v0 - out.signed_volume().abs() - ideal).abs() < 0.5, "removed {}", r.pocket_volume_mm3);
        assert_eq!(r.mass_g, 9.0);
        assert!((r.centre[2] - 8.0).abs() < 1e-9);
        assert!((r.component_volume_mm3 - 240.0).abs() < 1e-6);
    }

    #[test]
    fn a_recessed_round_pocket_keeps_the_true_circle_inside_the_polygon() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let magnet = Component { name: "magnet".into(), envelope: Envelope::Cylinder { radius: 4.0, length: 3.0 }, mass_g: 1.0 };
        let (out, _) = cut_pocket(&host, &magnet, &top(), PocketSpec { recess: 1.0, ..PocketSpec::default() }, 2).unwrap();
        let removed = host.signed_volume().abs() - out.signed_volume().abs();
        let circle = std::f64::consts::PI * 4.2 * 4.2 * 4.2;
        assert!(removed >= circle, "polygon pocket must hold the full circle");
        assert!(removed < circle * 1.02);
    }

    #[test]
    fn a_pocket_too_near_an_edge_too_deep_or_off_the_part_is_refused() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let edge = Site { point: [18.0, 0.0, 10.0], normal: [0.0, 0.0, 1.0] };
        assert!(cut_pocket(&host, &servo(), &edge, PocketSpec::default(), 2).is_err());
        let tall = Component { name: "tall".into(), envelope: Envelope::Box { size: [10.0, 6.0, 19.5] }, mass_g: 1.0 };
        assert!(cut_pocket(&host, &tall, &top(), PocketSpec::default(), 2).is_err());
        let off = Site { point: [0.0, 0.0, 30.0], normal: [0.0, 0.0, 1.0] };
        assert!(cut_pocket(&host, &servo(), &off, PocketSpec::default(), 2).is_err());
        let bad = Component { name: "bad".into(), envelope: Envelope::Box { size: [0.0, 6.0, 4.0] }, mass_g: 1.0 };
        assert!(cut_pocket(&host, &bad, &top(), PocketSpec::default(), 2).is_err());
    }

    #[test]
    fn spin_turns_the_pocket_and_ten_pockets_stay_fast() {
        let mut host = crate::primitives::make_box(120.0, 40.0, 20.0, 1);
        let start = std::time::Instant::now();
        for i in 0..10 {
            let at = Site { point: [-50.0 + 10.0 * i as f64, 0.0, 10.0], normal: [0.0, 0.0, 1.0] };
            let small = Component { name: format!("c{i}"), envelope: Envelope::Box { size: [6.0, 3.0, 3.0] }, mass_g: 1.0 };
            host = cut_pocket(&host, &small, &at, PocketSpec { spin_deg: 30.0 * i as f64, ..PocketSpec::default() }, 2 + i).unwrap().0;
        }
        assert!(start.elapsed().as_secs_f64() < 20.0, "ten pockets took {:?}", start.elapsed());
        assert!(crate::invariants::MeshInvariants::compute(&host).is_valid_solid());
    }
}
