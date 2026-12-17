// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Locks between two solids of different materials (rigid and soft) that are printed touching: a mushroom post or a
// dovetail rail grows out of the rigid solid into the soft one, and the same shape is taken out of the soft one, so the
// two still meet exactly and the soft material cannot pull straight off.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::fit::Site;
use crate::invariants::MeshInvariants;
use crate::math::Vec3;
use crate::mesh::PolyMesh;
use crate::split::{disc, frame, prism, OVERLAP};

/// A lock between two solids. The site is on the rigid solid's surface and its normal points into the soft solid.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Anchor {
    /// A post with a wider head, like a mushroom. `length` is the whole post out of the rigid surface.
    Post { at: Site, shaft_radius: f64, head_radius: f64, length: f64, head_length: f64 },
    /// A dovetail rail: `neck` wide at the surface, widening to `head` at `depth`, running `length` along `along`.
    Rail { at: Site, along: [f64; 3], neck: f64, head: f64, depth: f64, length: f64 },
}

#[derive(Debug, Clone, Serialize)]
pub struct AnchorReport {
    pub kind: String,
    /// Volume moved from the soft solid to the rigid one.
    pub volume_mm3: f64,
    /// Smallest dimension of the lock (neck width, shaft diameter, or head overhang), mm.
    pub smallest_feature_mm: f64,
}

fn poly_area(o: &[(f64, f64)]) -> f64 {
    let n = o.len();
    (0..n).map(|i| o[i].0 * o[(i + 1) % n].1 - o[(i + 1) % n].0 * o[i].1).sum::<f64>().abs() * 0.5
}

fn pos(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

fn vol(m: &PolyMesh) -> f64 {
    m.signed_volume().abs()
}

/// Grows `anchor` out of `rigid` into `soft`. The soft solid must be there to receive it (at least the lock's own
/// size deep and wide) and the site must be on the rigid surface; otherwise it is refused.
pub fn add_anchor(rigid: &PolyMesh, soft: &PolyMesh, anchor: &Anchor, op_id: u32) -> Result<(PolyMesh, PolyMesh, AnchorReport), String> {
    let (at, kind) = match anchor {
        Anchor::Post { at, .. } | Anchor::Rail { at, .. } => (at, if matches!(anchor, Anchor::Post { .. }) { "post" } else { "rail" }),
    };
    let n = Vec3::new(at.normal[0], at.normal[1], at.normal[2]);
    if at.point.iter().chain(at.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err(format!("{kind}: the site needs a finite point and a non-zero normal"));
    }
    let o = Vec3::new(at.point[0], at.point[1], at.point[2]);
    let n = n.normalized();

    // `tool` is the lock, rooted a little way into the rigid solid; `outside` is its volume beyond the surface;
    // `root` is a thin slab through the rigid surface under the lock, to prove the site is on it.
    let (tool, outside, root, smallest) = match anchor {
        Anchor::Post { shaft_radius: sr, head_radius: hr, length: l, head_length: hl, .. } => {
            if !(pos(*sr) && pos(*hr) && pos(*l) && pos(*hl)) {
                return Err("post: every dimension must be a positive number".into());
            }
            if hr <= sr {
                return Err("post: the head must be wider than the shaft or it does not lock".into());
            }
            if hl >= l {
                return Err("post: the head must be shorter than the whole post".into());
            }
            let f = frame(n);
            // The shaft stops inside the head so the two prisms overlap with no shared face.
            let shaft = prism(o, f, &disc(0.0, 0.0, *sr), -OVERLAP, l - hl * 0.5, op_id);
            let head = prism(o, f, &disc(0.0, 0.0, *hr), l - hl, *l, op_id);
            let tool = boolean_op(&shaft, &head, BoolOp::Union, Some("anchor"), op_id).map_err(|e| format!("post failed: {e}"))?;
            let outside = poly_area(&disc(0.0, 0.0, *sr)) * (l - hl) + poly_area(&disc(0.0, 0.0, *hr)) * hl;
            let root = prism(o, f, &disc(0.0, 0.0, *sr), -OVERLAP, 0.0, op_id);
            (tool, outside, root, (2.0 * sr).min(hr - sr))
        }
        Anchor::Rail { along, neck, head, depth, length, .. } => {
            if !(pos(*neck) && pos(*head) && pos(*depth) && pos(*length)) || along.iter().any(|c| !c.is_finite()) {
                return Err("rail: every dimension must be a positive number".into());
            }
            if head <= neck {
                return Err("rail: the head must be wider than the neck or it does not lock".into());
            }
            let a = Vec3::new(along[0], along[1], along[2]);
            // Run along the part of `along` that lies in the surface.
            let w = a - n * a.dot(n);
            if w.len() < 1e-6 {
                return Err("rail: it must run along the surface, not along the normal".into());
            }
            let w = w.normalized();
            let u = n.cross(w);
            // Profile in (across, depth into the soft solid): rooted in the rigid solid, narrow at the surface, wide at depth.
            let outline = [(-neck / 2.0, -OVERLAP), (neck / 2.0, -OVERLAP), (neck / 2.0, 0.0), (head / 2.0, *depth), (-head / 2.0, *depth), (-neck / 2.0, 0.0)];
            let f = (u, n, w);
            let tool = prism(o, f, &outline, -length / 2.0, length / 2.0, op_id);
            let outside = (neck + head) / 2.0 * depth * length;
            let root = prism(o, f, &[(-neck / 2.0, -OVERLAP), (neck / 2.0, -OVERLAP), (neck / 2.0, 0.0), (-neck / 2.0, 0.0)], -length / 2.0, length / 2.0, op_id);
            (tool, outside, root, neck.min((head - neck) / 2.0))
        }
    };

    // The site must be on the rigid surface: its root slab has to lie mostly inside the rigid solid.
    let rooted = boolean_op(rigid, &root, BoolOp::Intersect, Some("anchor"), op_id).map(|m| vol(&m)).unwrap_or(0.0);
    if rooted < vol(&root) * 0.5 {
        return Err(format!("{kind}: the site is not on the rigid solid's surface"));
    }
    let new_soft = boolean_op(soft, &tool, BoolOp::Difference, Some("anchor"), op_id).map_err(|e| format!("{kind} failed: {e}"))?;
    let taken = vol(soft) - vol(&new_soft);
    if taken < outside * 0.9 {
        return Err(format!("{kind}: the soft solid is not there to receive it (it needs to fill the lock's whole shape, with material to spare)"));
    }
    let new_rigid = boolean_op(rigid, &tool, BoolOp::Union, Some("anchor"), op_id).map_err(|e| format!("{kind} failed: {e}"))?;
    for (name, m) in [("rigid", &new_rigid), ("soft", &new_soft)] {
        if !MeshInvariants::compute(m).is_valid_solid() {
            return Err(format!("{kind}: the {name} solid is no longer a closed solid after adding it"));
        }
    }
    Ok((new_rigid, new_soft, AnchorReport { kind: kind.into(), volume_mm3: taken, smallest_feature_mm: smallest }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::make_box;

    /// A rigid slab with a soft slab sitting on top of it: rigid z in [-10,0], soft z in [0,10].
    fn pair() -> (PolyMesh, PolyMesh) {
        let mut rigid = make_box(40.0, 40.0, 10.0, 1);
        rigid.translate(Vec3::new(0.0, 0.0, -5.0));
        let mut soft = make_box(40.0, 40.0, 10.0, 2);
        soft.translate(Vec3::new(0.0, 0.0, 5.0));
        (rigid, soft)
    }

    fn top() -> Site {
        Site { point: [0.0, 0.0, 0.0], normal: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn a_mushroom_post_moves_material_from_the_soft_solid_to_the_rigid_one_and_nothing_is_lost() {
        let (r, s) = pair();
        let post = Anchor::Post { at: top(), shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        let (r2, s2, rep) = add_anchor(&r, &s, &post, 3).unwrap();
        let ideal = std::f64::consts::PI * (1.0 * 3.0 + 4.0 * 1.0);
        assert!((rep.volume_mm3 - ideal).abs() / ideal < 0.06, "moved {} vs {ideal}", rep.volume_mm3);
        // What the rigid solid gains is what the soft one loses (the rigid also gains a rooted stub inside itself: none).
        let gain = vol(&r2) - vol(&r);
        assert!((gain - rep.volume_mm3).abs() < 0.5, "gain {gain}");
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 0.5);
        assert!(rep.smallest_feature_mm > 0.9);
    }

    #[test]
    fn a_dovetail_rail_locks_across_the_interface() {
        let (r, s) = pair();
        let rail = Anchor::Rail { at: top(), along: [1.0, 0.0, 0.0], neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        let (r2, s2, rep) = add_anchor(&r, &s, &rail, 3).unwrap();
        let ideal = (2.0 + 4.0) / 2.0 * 3.0 * 20.0;
        assert!((rep.volume_mm3 - ideal).abs() / ideal < 0.05, "moved {}", rep.volume_mm3);
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 0.5);
    }

    #[test]
    fn a_lock_that_does_not_lock_or_has_nowhere_to_go_is_refused() {
        let (r, s) = pair();
        let straight = Anchor::Post { at: top(), shaft_radius: 2.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &straight, 3).unwrap_err().contains("wider"));
        let off = Anchor::Post { at: Site { point: [0.0, 0.0, 5.0], normal: [0.0, 0.0, 1.0] }, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &off, 3).is_err());
        let too_long = Anchor::Post { at: top(), shaft_radius: 1.0, head_radius: 2.0, length: 14.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &too_long, 3).is_err());
        let near_edge = Anchor::Post { at: Site { point: [19.5, 0.0, 0.0], normal: [0.0, 0.0, 1.0] }, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &near_edge, 3).is_err());
        let up = Anchor::Rail { at: top(), along: [0.0, 0.0, 1.0], neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        assert!(add_anchor(&r, &s, &up, 3).unwrap_err().contains("along the surface"));
    }
}
