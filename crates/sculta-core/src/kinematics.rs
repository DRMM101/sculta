// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Kinematic trees of rigid links: named joints (revolute, continuous, prismatic, fixed) between named
// parts, with the joint frames given in world coordinates at the rest pose. Evaluating a pose gives
// each link's rigid motion from its rest placement; the geometry itself is moved by the caller.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use crate::math::Vec3;
use crate::mesh::PolyMesh;

/// A rigid motion `p -> R p + t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid {
    pub r: [[f64; 3]; 3],
    pub t: Vec3,
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: Vec3::ZERO };

    pub fn apply(&self, p: Vec3) -> Vec3 {
        Vec3::new(
            self.r[0][0] * p.x + self.r[0][1] * p.y + self.r[0][2] * p.z + self.t.x,
            self.r[1][0] * p.x + self.r[1][1] * p.y + self.r[1][2] * p.z + self.t.y,
            self.r[2][0] * p.x + self.r[2][1] * p.y + self.r[2][2] * p.z + self.t.z,
        )
    }

    /// `self` applied after `first`: `(self * first)(p) = self(first(p))`.
    pub fn after(&self, first: &Rigid) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| self.r[i][k] * first.r[k][j]).sum();
            }
        }
        Rigid { r, t: self.apply(first.t) }
    }

    /// The motion that undoes `self`: `self.inverse().apply(self.apply(p)) == p`.
    pub fn inverse(&self) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = self.r[j][i];
            }
        }
        let back = Rigid { r, t: Vec3::ZERO };
        Rigid { r, t: back.apply(self.t) * -1.0 }
    }

    /// Rotation by `angle_deg` about the line through `origin` along unit `axis` (Rodrigues).
    pub fn rotation_about(origin: Vec3, axis: Vec3, angle_deg: f64) -> Rigid {
        let (s, c) = angle_deg.to_radians().sin_cos();
        let (x, y, z) = (axis.x, axis.y, axis.z);
        let k = 1.0 - c;
        let r = [
            [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
        ];
        let rot = Rigid { r, t: Vec3::ZERO };
        // R (p - o) + o
        Rigid { r, t: origin - rot.apply(origin) }
    }

    pub fn translation(d: Vec3) -> Rigid {
        Rigid { r: Self::IDENTITY.r, t: d }
    }

    /// Moves every vertex of `mesh`. Winding is unchanged (a rigid motion has determinant +1).
    pub fn apply_mesh(&self, mesh: &mut PolyMesh) {
        for v in &mut mesh.verts {
            *v = self.apply(*v);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum JointKind {
    /// Rotation about `axis`, limited to `lower..upper` degrees.
    Revolute,
    /// Rotation without limits.
    Continuous,
    /// Slide along `axis`, limited to `lower..upper` in model units (mm).
    Prismatic,
    /// No motion; the child is rigidly attached.
    Fixed,
}

/// A joint between two named parts. `origin` and `axis` are in world coordinates at the rest pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Joint {
    pub name: String,
    #[serde(rename = "type")]
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub origin: [f64; 3],
    #[serde(default = "default_axis")]
    pub axis: [f64; 3],
    /// Revolute: degrees. Prismatic: model units. Both bounds are required for these two kinds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper: Option<f64>,
}

fn default_axis() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KinematicTree {
    pub joints: Vec<Joint>,
}

impl Joint {
    fn unit_axis(&self) -> Vec3 {
        let a = Vec3::new(self.axis[0], self.axis[1], self.axis[2]);
        a * (1.0 / a.len())
    }

    fn origin_vec(&self) -> Vec3 {
        Vec3::new(self.origin[0], self.origin[1], self.origin[2])
    }

    /// Motion of the child relative to the parent for joint value `q`, in rest-world coordinates.
    fn motion(&self, q: f64) -> Rigid {
        match self.kind {
            JointKind::Fixed => Rigid::IDENTITY,
            JointKind::Revolute | JointKind::Continuous => Rigid::rotation_about(self.origin_vec(), self.unit_axis(), q),
            JointKind::Prismatic => Rigid::translation(self.unit_axis() * q),
        }
    }
}

impl KinematicTree {
    /// Checks the tree against the part names it will drive: unique joint names, known parts,
    /// finite non-zero axes, complete limits, one parent per link, no cycles. Returns the links in
    /// parent-before-child order (joint indices), so callers can walk the tree without recursion.
    pub fn validate(&self, parts: &BTreeSet<String>) -> Result<Vec<usize>, String> {
        let mut seen = BTreeSet::new();
        let mut parent_of: BTreeMap<&str, usize> = BTreeMap::new();
        for (i, j) in self.joints.iter().enumerate() {
            if j.name.is_empty() || !seen.insert(j.name.as_str()) {
                return Err(format!("joint name '{}' is empty or used twice", j.name));
            }
            for (role, n) in [("parent", &j.parent), ("child", &j.child)] {
                if !parts.contains(n) {
                    return Err(format!("joint '{}' {role} '{n}' is not a part of the scene", j.name));
                }
            }
            if j.parent == j.child {
                return Err(format!("joint '{}' joins '{}' to itself", j.name, j.parent));
            }
            let a = Vec3::new(j.axis[0], j.axis[1], j.axis[2]);
            if !j.origin.iter().chain(j.axis.iter()).all(|v| v.is_finite()) || a.len() <= 1e-9 {
                return Err(format!("joint '{}' needs a finite origin and a non-zero axis", j.name));
            }
            match j.kind {
                JointKind::Revolute | JointKind::Prismatic => match (j.lower, j.upper) {
                    (Some(lo), Some(hi)) if lo.is_finite() && hi.is_finite() && lo <= hi => {}
                    _ => return Err(format!("joint '{}' needs finite limits with lower <= upper", j.name)),
                },
                JointKind::Continuous | JointKind::Fixed => {}
            }
            if parent_of.insert(j.child.as_str(), i).is_some() {
                return Err(format!("link '{}' has more than one parent joint", j.child));
            }
        }
        // Topological order by repeatedly emitting joints whose parent link is a root or already placed.
        let mut order = Vec::with_capacity(self.joints.len());
        let mut placed: BTreeSet<&str> = BTreeSet::new();
        while order.len() < self.joints.len() {
            let before = order.len();
            for (i, j) in self.joints.iter().enumerate() {
                if placed.contains(j.child.as_str()) {
                    continue;
                }
                let parent_ready = placed.contains(j.parent.as_str()) || !parent_of.contains_key(j.parent.as_str());
                if parent_ready {
                    placed.insert(j.child.as_str());
                    order.push(i);
                }
            }
            if order.len() == before {
                return Err("the joints form a cycle".into());
            }
        }
        Ok(order)
    }

    /// Rigid motion of every link from its rest placement, for joint values `q` (degrees for
    /// revolute and continuous joints, model units for prismatic; missing joints are 0). A value
    /// outside a joint's limits is an error unless `clamp`. Links that no joint moves, and the root,
    /// are the identity. `parts` are the scene's part names.
    pub fn link_transforms(
        &self,
        parts: &BTreeSet<String>,
        q: &BTreeMap<String, f64>,
        clamp: bool,
    ) -> Result<BTreeMap<String, Rigid>, String> {
        let order = self.validate(parts)?;
        for name in q.keys() {
            if !self.joints.iter().any(|j| &j.name == name) {
                return Err(format!("pose names unknown joint '{name}'"));
            }
        }
        let mut out: BTreeMap<String, Rigid> = parts.iter().map(|p| (p.clone(), Rigid::IDENTITY)).collect();
        for i in order {
            let j = &self.joints[i];
            let mut v = q.get(&j.name).copied().unwrap_or(0.0);
            if !v.is_finite() {
                return Err(format!("joint '{}' value must be finite", j.name));
            }
            if matches!(j.kind, JointKind::Revolute | JointKind::Prismatic) {
                let (lo, hi) = (j.lower.unwrap_or(f64::NEG_INFINITY), j.upper.unwrap_or(f64::INFINITY));
                if v < lo || v > hi {
                    if !clamp {
                        return Err(format!("joint '{}' value {v} is outside its limits {lo}..{hi}", j.name));
                    }
                    v = v.clamp(lo, hi);
                }
            }
            if j.kind == JointKind::Fixed && v != 0.0 {
                return Err(format!("joint '{}' is fixed and cannot take a value", j.name));
            }
            let parent_t = out[&j.parent];
            // Child moves by the joint first (about the rest-world joint frame), then with its parent.
            out.insert(j.child.clone(), parent_t.after(&j.motion(v)));
        }
        Ok(out)
    }

    /// Names of the links that `joint` moves: its child and everything below it.
    pub fn subtree(&self, joint: &str) -> Result<BTreeSet<String>, String> {
        let j = self.joints.iter().find(|j| j.name == joint).ok_or_else(|| format!("unknown joint '{joint}'"))?;
        let mut out = BTreeSet::new();
        let mut stack = vec![j.child.clone()];
        while let Some(n) = stack.pop() {
            if out.insert(n.clone()) {
                stack.extend(self.joints.iter().filter(|k| k.parent == n).map(|k| k.child.clone()));
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parts(names: &[&str]) -> BTreeSet<String> {
        names.iter().map(|s| s.to_string()).collect()
    }

    fn hinge(name: &str, parent: &str, child: &str, origin: [f64; 3], axis: [f64; 3]) -> Joint {
        Joint {
            name: name.into(),
            kind: JointKind::Revolute,
            parent: parent.into(),
            child: child.into(),
            origin,
            axis,
            lower: Some(-90.0),
            upper: Some(120.0),
        }
    }

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).len() < 1e-9
    }

    #[test]
    fn revolute_rotates_the_child_about_the_joint_origin() {
        let tree = KinematicTree { joints: vec![hinge("elbow", "arm", "fore", [10.0, 0.0, 0.0], [0.0, 0.0, 1.0])] };
        let t = tree.link_transforms(&parts(&["arm", "fore"]), &BTreeMap::from([("elbow".into(), 90.0)]), false).unwrap();
        // A point 5 mm beyond the joint swings from +x to +y about the joint, not about the origin.
        assert!(close(t["fore"].apply(Vec3::new(15.0, 0.0, 0.0)), Vec3::new(10.0, 5.0, 0.0)));
        assert!(close(t["fore"].apply(Vec3::new(10.0, 0.0, 0.0)), Vec3::new(10.0, 0.0, 0.0)), "the joint origin stays put");
        assert_eq!(t["arm"], Rigid::IDENTITY);
    }

    #[test]
    fn a_chain_composes_parent_motion_onto_the_child() {
        // Shoulder at the origin, elbow 10 mm out along x, both about z.
        let tree = KinematicTree {
            joints: vec![
                hinge("elbow", "upper", "fore", [10.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
                hinge("shoulder", "base", "upper", [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ],
        };
        let q = BTreeMap::from([("shoulder".to_string(), 90.0), ("elbow".to_string(), 90.0)]);
        let t = tree.link_transforms(&parts(&["base", "upper", "fore"]), &q, false).unwrap();
        // Fingertip at (20, 0, 0) at rest: elbow bends it to (10, 10, 0), then the shoulder turns that to (-10, 10, 0).
        assert!(close(t["fore"].apply(Vec3::new(20.0, 0.0, 0.0)), Vec3::new(-10.0, 10.0, 0.0)), "{:?}", t["fore"].apply(Vec3::new(20.0, 0.0, 0.0)));
        // The elbow itself rides the shoulder: (10,0,0) -> (0,10,0).
        assert!(close(t["upper"].apply(Vec3::new(10.0, 0.0, 0.0)), Vec3::new(0.0, 10.0, 0.0)));
    }

    #[test]
    fn prismatic_slides_and_limits_are_enforced_or_clamped() {
        let mut j = hinge("slide", "rail", "car", [0.0; 3], [1.0, 0.0, 0.0]);
        j.kind = JointKind::Prismatic;
        j.lower = Some(0.0);
        j.upper = Some(20.0);
        let tree = KinematicTree { joints: vec![j] };
        let p = parts(&["rail", "car"]);
        let t = tree.link_transforms(&p, &BTreeMap::from([("slide".into(), 12.0)]), false).unwrap();
        assert!(close(t["car"].apply(Vec3::ZERO), Vec3::new(12.0, 0.0, 0.0)));
        assert!(tree.link_transforms(&p, &BTreeMap::from([("slide".into(), 25.0)]), false).is_err());
        let c = tree.link_transforms(&p, &BTreeMap::from([("slide".into(), 25.0)]), true).unwrap();
        assert!(close(c["car"].apply(Vec3::ZERO), Vec3::new(20.0, 0.0, 0.0)));
    }

    #[test]
    fn bad_trees_are_rejected_with_a_reason() {
        let p = parts(&["a", "b", "c"]);
        let e = |joints: Vec<Joint>| KinematicTree { joints }.validate(&p).unwrap_err();
        assert!(e(vec![hinge("j", "a", "z", [0.0; 3], [0.0, 0.0, 1.0])]).contains("not a part"));
        assert!(e(vec![hinge("j", "a", "a", [0.0; 3], [0.0, 0.0, 1.0])]).contains("itself"));
        assert!(e(vec![hinge("j", "a", "b", [0.0; 3], [0.0; 3])]).contains("non-zero axis"));
        assert!(e(vec![hinge("j", "a", "b", [0.0; 3], [0.0, 0.0, 1.0]), hinge("j", "b", "c", [0.0; 3], [0.0, 0.0, 1.0])]).contains("twice"));
        assert!(e(vec![hinge("x", "a", "c", [0.0; 3], [0.0, 0.0, 1.0]), hinge("y", "b", "c", [0.0; 3], [0.0, 0.0, 1.0])]).contains("more than one parent"));
        assert!(e(vec![hinge("x", "a", "b", [0.0; 3], [0.0, 0.0, 1.0]), hinge("y", "b", "c", [0.0; 3], [0.0, 0.0, 1.0]), hinge("z", "c", "a", [0.0; 3], [0.0, 0.0, 1.0])]).contains("cycle"));
        let mut no_limits = hinge("j", "a", "b", [0.0; 3], [0.0, 0.0, 1.0]);
        no_limits.upper = None;
        assert!(e(vec![no_limits]).contains("limits"));
        let tree = KinematicTree { joints: vec![hinge("j", "a", "b", [0.0; 3], [0.0, 0.0, 1.0])] };
        assert!(tree.link_transforms(&p, &BTreeMap::from([("nope".into(), 1.0)]), false).is_err());
    }

    #[test]
    fn subtree_lists_everything_a_joint_moves_and_json_is_strict() {
        let tree = KinematicTree {
            joints: vec![
                hinge("shoulder", "base", "upper", [0.0; 3], [0.0, 0.0, 1.0]),
                hinge("elbow", "upper", "fore", [10.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
                hinge("neck", "base", "head", [0.0, 0.0, 5.0], [0.0, 1.0, 0.0]),
            ],
        };
        assert_eq!(tree.subtree("shoulder").unwrap(), parts(&["upper", "fore"]));
        assert_eq!(tree.subtree("neck").unwrap(), parts(&["head"]));
        assert!(tree.subtree("ghost").is_err());
        let ok = r#"{"joints":[{"name":"j","type":"revolute","parent":"a","child":"b","origin":[0,0,0],"axis":[0,0,1],"lower":-10,"upper":10}]}"#;
        assert!(serde_json::from_str::<KinematicTree>(ok).is_ok());
        let typo = ok.replace("\"lower\"", "\"lowr\"");
        assert!(serde_json::from_str::<KinematicTree>(&typo).is_err());
    }
}
