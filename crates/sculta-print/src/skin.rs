// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Skin over motion: a skin part sits over parts that move on a joint tree. Its surface is resampled
// to a target edge length, every sample is tied to the parts under it (weighted by closeness, so a
// sample over a joint follows both links), and each joint is swept through its range. At every
// step the length of every surface edge is compared with its rest length: above 1 the skin is
// stretched, below 1 it is squashed and will bunch. Also reported: where the skin follows one part
// closely (anchor zones, safe to bond) and where it has to slide or stretch (the blend zone).
//
// This is a kinematic estimate (linear blend of the rigid link motions), not a soft-body solve: it
// shows where a skin is asked to stretch and by how much, not how the material settles.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use serde::{Deserialize, Serialize};

use sculta_core::kinematics::{JointKind, KinematicTree, Rigid};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;

use crate::bvh::TriBvh;

/// How many parts a sample follows at most; the strongest few carry nearly all of the weight.
const MAX_INFLUENCES: usize = 4;
/// Anchor zone: one part carries at least this share of a sample's weight.
const ANCHOR_SHARE: f64 = 0.95;

fn default_steps() -> usize {
    12
}
fn default_sample() -> f64 {
    2.0
}
fn default_power() -> f64 {
    4.0
}
fn default_floor() -> f64 {
    0.5
}
fn default_max_stretch() -> f64 {
    1.5
}
fn default_min_ratio() -> f64 {
    0.7
}
fn default_max_samples() -> usize {
    200_000
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SkinSpec {
    /// The skin part. It deforms with the parts under it, so it must not be a link of the joint tree.
    pub skin: String,
    /// A scene manifest file: `under` may then select by `#tag`.
    #[serde(default)]
    pub manifest: Option<String>,
    pub joints: KinematicTree,
    /// Parts the skin rides on. Default: every part except the skin.
    #[serde(default)]
    pub under: Vec<String>,
    /// Sweep only this joint. Default: every moving joint, one at a time.
    #[serde(default)]
    pub joint: Option<String>,
    /// Steps across each joint's range.
    #[serde(default = "default_steps")]
    pub steps: usize,
    /// Surface is resampled until no edge is longer than this, mm.
    #[serde(default = "default_sample")]
    pub sample_mm: f64,
    /// How sharply a sample prefers its nearest part: weight is 1 / (distance + floor)^power.
    #[serde(default = "default_power")]
    pub blend_power: f64,
    #[serde(default = "default_floor")]
    pub blend_floor_mm: f64,
    /// Longest an edge may get, as a ratio of its rest length (1.5 = 50% elongation).
    #[serde(default = "default_max_stretch")]
    pub max_stretch: f64,
    /// Shortest an edge may get before the skin bunches up.
    #[serde(default = "default_min_ratio")]
    pub min_ratio: f64,
    /// Refuses a skin that needs more surface samples than this (raise `sample_mm` instead).
    #[serde(default = "default_max_samples")]
    pub max_samples: usize,
    /// Gyroid cell size, mm: when given, each anchor zone big enough for a weave of this cell gets a suggested
    /// interface blend (a patch on the part under the skin, facing the skin) in `suggested_blends`.
    #[serde(default)]
    pub suggest_cell: Option<f64>,
}

/// A ready `print_interface` blend for one anchor zone: the rigid part is `rigid`, the soft one the skin.
#[derive(Debug, Clone, Serialize)]
pub struct SuggestedBlend {
    pub rigid: String,
    pub soft: String,
    pub at: serde_json::Value,
    pub shape: &'static str,
    pub size: [f64; 2],
    pub cell: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct EdgeSpot {
    /// Edge length now over rest length.
    pub ratio: f64,
    /// Joint value where it happens.
    pub at_value: f64,
    /// Middle of the edge at rest, world mm.
    pub at: [f64; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct SkinSample {
    pub value: f64,
    pub max_ratio: f64,
    pub min_ratio: f64,
    pub stretched_edges: usize,
    pub bunched_edges: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct JointSkin {
    pub joint: String,
    pub unit: &'static str,
    pub lower: f64,
    pub upper: f64,
    pub samples: Vec<SkinSample>,
    pub worst_stretch: EdgeSpot,
    pub worst_bunch: EdgeSpot,
    pub ok: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Zone {
    pub vertices: usize,
    pub centroid: [f64; 3],
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct AnchorZone {
    /// The part the skin follows here.
    pub part: String,
    #[serde(flatten)]
    pub zone: Zone,
}

#[derive(Debug, Serialize)]
pub struct SkinReport {
    pub skin: String,
    pub under: Vec<String>,
    pub vertices: usize,
    pub edges: usize,
    pub max_stretch_allowed: f64,
    pub min_ratio_allowed: f64,
    pub joints: Vec<JointSkin>,
    /// Where the skin follows one part and can be bonded to it.
    pub anchors: Vec<AnchorZone>,
    /// Where it follows two or more parts and has to stretch or slide; keep it unbonded here.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blend_zone: Option<Zone>,
    /// With `suggest_cell`: one weave patch per anchor zone, as `print_interface` blends (a starting point to check).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub suggested_blends: Vec<SuggestedBlend>,
    pub ok: bool,
    pub warnings: Vec<String>,
}

/// Skin triangles refined until no edge is longer than `target`. Returns the sample vertices and
/// the final triangles. A neighbour of a split triangle shares the edge midpoint, so edges stay
/// consistent.
fn resample(mesh: &PolyMesh, target: f64, cap: usize) -> Result<(Vec<Vec3>, Vec<[u32; 3]>), String> {
    let mut verts: Vec<Vec3> = mesh.verts.clone();
    let mut stack: Vec<[u32; 3]> = Vec::new();
    for fi in 0..mesh.faces.len() {
        let fv = &mesh.faces[fi].verts;
        for c in mesh.triangulate_face_corners(fi) {
            stack.push([fv[c[0]] as u32, fv[c[1]] as u32, fv[c[2]] as u32]);
        }
    }
    let mut mids: HashMap<(u32, u32), u32> = HashMap::new();
    let mut out = Vec::new();
    let mut mid = |verts: &mut Vec<Vec3>, a: u32, b: u32| -> u32 {
        let key = (a.min(b), a.max(b));
        *mids.entry(key).or_insert_with(|| {
            verts.push((verts[a as usize] + verts[b as usize]) * 0.5);
            (verts.len() - 1) as u32
        })
    };
    while let Some([a, b, c]) = stack.pop() {
        let (pa, pb, pc) = (verts[a as usize], verts[b as usize], verts[c as usize]);
        let longest = (pb - pa).len().max((pc - pb).len()).max((pa - pc).len());
        if longest <= target {
            out.push([a, b, c]);
            continue;
        }
        if verts.len() > cap {
            return Err(format!("skin: needs more than {cap} surface samples at {target} mm; raise sample_mm"));
        }
        let (ab, bc, ca) = (mid(&mut verts, a, b), mid(&mut verts, b, c), mid(&mut verts, c, a));
        stack.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
    }
    Ok((verts, out))
}

/// The strongest `MAX_INFLUENCES` parts for a point, as (part index, weight) with weights summing to 1.
fn influences(dists: &[f64], power: f64, floor: f64) -> [(usize, f64); MAX_INFLUENCES] {
    let mut w: Vec<(usize, f64)> = dists.iter().enumerate().map(|(i, d)| (i, 1.0 / (d + floor).powf(power))).collect();
    w.sort_by(|a, b| b.1.total_cmp(&a.1));
    w.truncate(MAX_INFLUENCES);
    let total: f64 = w.iter().map(|x| x.1).sum();
    let mut out = [(0usize, 0.0f64); MAX_INFLUENCES];
    for (slot, (i, v)) in out.iter_mut().zip(w) {
        *slot = (i, v / total);
    }
    out
}

fn zone_of(points: &[Vec3]) -> Zone {
    let n = points.len().max(1) as f64;
    let (mut lo, mut hi, mut sum) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY), Vec3::splat(0.0));
    for p in points {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        sum += *p;
    }
    let c = sum * (1.0 / n);
    Zone { vertices: points.len(), centroid: [c.x, c.y, c.z], min: [lo.x, lo.y, lo.z], max: [hi.x, hi.y, hi.z] }
}

impl crate::LoadedInput {
    /// Checks a skin over the motion of a joint tree. The scene (mm) holds the skin and the parts under it.
    pub fn skin_check(&self, spec: &SkinSpec) -> Result<SkinReport, String> {
        if spec.steps == 0 || spec.steps > 1000 {
            return Err("skin: steps must be between 1 and 1000".into());
        }
        for (what, v) in [("sample_mm", spec.sample_mm), ("blend_power", spec.blend_power), ("blend_floor_mm", spec.blend_floor_mm)] {
            if v.is_nan() || v <= 0.0 || !v.is_finite() {
                return Err(format!("skin: {what} must be a positive number"));
            }
        }
        if spec.max_stretch.is_nan() || spec.max_stretch < 1.0 || spec.min_ratio.is_nan() || spec.min_ratio <= 0.0 || spec.min_ratio > 1.0 {
            return Err("skin: max_stretch must be >= 1 and min_ratio in (0, 1]".into());
        }
        let names = crate::harness::part_names(self);
        let name_set: BTreeSet<String> = names.iter().cloned().collect();
        if !name_set.contains(&spec.skin) {
            return Err(format!("skin: '{}' is not a part of the scene", spec.skin));
        }
        if spec.joints.joints.iter().any(|j| j.child == spec.skin || j.parent == spec.skin) {
            return Err("skin: the skin part must not be in the joint tree; it follows the parts under it".into());
        }
        let under: Vec<String> = if spec.under.is_empty() { names.iter().filter(|n| **n != spec.skin).cloned().collect() } else { crate::harness::expand_selectors(&spec.under, &names, &crate::harness::manifest_tags(spec.manifest.as_deref())?, "skin")?.into_iter().filter(|n| *n != spec.skin).collect() };
        if under.is_empty() {
            return Err("skin: nothing under the skin".into());
        }
        if under.len() > 64 {
            return Err("skin: at most 64 parts under the skin".into());
        }
        for u in &under {
            if !name_set.contains(u) || *u == spec.skin {
                return Err(format!("skin: under part '{u}' is not another part of the scene"));
            }
        }
        spec.joints.validate(&name_set)?;
        let movers: Vec<&sculta_core::kinematics::Joint> = match &spec.joint {
            Some(n) => {
                let j = spec.joints.joints.iter().find(|j| &j.name == n).ok_or_else(|| format!("skin: unknown joint '{n}'"))?;
                if j.kind == JointKind::Fixed {
                    return Err(format!("skin: joint '{n}' is fixed"));
                }
                vec![j]
            }
            None => spec.joints.joints.iter().filter(|j| j.kind != JointKind::Fixed).collect(),
        };
        if movers.is_empty() {
            return Err("skin: the joint tree has no moving joint".into());
        }

        let skin_mesh = self.pick_part(Some(&spec.skin))?;
        let (verts, tris) = resample(&skin_mesh, spec.sample_mm, spec.max_samples)?;
        if tris.is_empty() {
            return Err("skin: the skin part has no faces".into());
        }

        // Which parts each used sample follows, and how closely.
        let bvhs: Vec<TriBvh> = under
            .iter()
            .map(|u| {
                let m = self.pick_part(Some(u))?;
                let b = TriBvh::build(&m);
                if b.is_empty() {
                    return Err(format!("skin: under part '{u}' has no faces"));
                }
                Ok(b)
            })
            .collect::<Result<_, String>>()?;
        let mut used = vec![false; verts.len()];
        for t in &tris {
            for &v in t {
                used[v as usize] = true;
            }
        }
        let mut infl: Vec<[(usize, f64); MAX_INFLUENCES]> = vec![[(0, 0.0); MAX_INFLUENCES]; verts.len()];
        let mut dists = vec![0.0; bvhs.len()];
        for (vi, p) in verts.iter().enumerate() {
            if !used[vi] {
                continue;
            }
            for (d, b) in dists.iter_mut().zip(&bvhs) {
                *d = b.surface_distance(*p).unwrap_or(f64::INFINITY);
            }
            infl[vi] = influences(&dists, spec.blend_power, spec.blend_floor_mm);
        }

        // Unique edges with their rest length.
        let mut edge_set: BTreeSet<(u32, u32)> = BTreeSet::new();
        for t in &tris {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                edge_set.insert((a.min(b), a.max(b)));
            }
        }
        let edges: Vec<(u32, u32, f64)> = edge_set
            .into_iter()
            .filter_map(|(a, b)| {
                let l = (verts[a as usize] - verts[b as usize]).len();
                (l > 1e-9).then_some((a, b, l))
            })
            .collect();

        let mut joints_out = Vec::new();
        for j in movers {
            let (lo, hi) = match j.kind {
                JointKind::Continuous => (-180.0, 180.0),
                _ => (j.lower.unwrap_or(0.0), j.upper.unwrap_or(0.0)),
            };
            let unit = if j.kind == JointKind::Prismatic { "mm" } else { "deg" };
            let mut samples = Vec::new();
            let mut worst_stretch = EdgeSpot { ratio: 1.0, at_value: 0.0, at: [0.0; 3] };
            let mut worst_bunch = EdgeSpot { ratio: 1.0, at_value: 0.0, at: [0.0; 3] };
            let mut posed = vec![Vec3::splat(0.0); verts.len()];
            for k in 0..=spec.steps {
                let value = lo + (hi - lo) * k as f64 / spec.steps as f64;
                let q: BTreeMap<String, f64> = BTreeMap::from([(j.name.clone(), value)]);
                let t = spec.joints.link_transforms(&name_set, &q, true)?;
                let moves: Vec<Rigid> = under.iter().map(|u| t[u]).collect();
                for (vi, p) in verts.iter().enumerate() {
                    if used[vi] {
                        let mut acc = Vec3::splat(0.0);
                        for &(pi, w) in &infl[vi] {
                            if w > 0.0 {
                                acc += moves[pi].apply(*p) * w;
                            }
                        }
                        posed[vi] = acc;
                    }
                }
                let (mut mx, mut mn, mut ns, mut nb) = (1.0f64, 1.0f64, 0usize, 0usize);
                for &(a, b, rest) in &edges {
                    let r = (posed[a as usize] - posed[b as usize]).len() / rest;
                    let at = || {
                        let m = (verts[a as usize] + verts[b as usize]) * 0.5;
                        [m.x, m.y, m.z]
                    };
                    if r > mx {
                        mx = r;
                        if r > worst_stretch.ratio {
                            worst_stretch = EdgeSpot { ratio: r, at_value: value, at: at() };
                        }
                    }
                    if r < mn {
                        mn = r;
                        if r < worst_bunch.ratio {
                            worst_bunch = EdgeSpot { ratio: r, at_value: value, at: at() };
                        }
                    }
                    ns += usize::from(r > spec.max_stretch);
                    nb += usize::from(r < spec.min_ratio);
                }
                samples.push(SkinSample { value, max_ratio: mx, min_ratio: mn, stretched_edges: ns, bunched_edges: nb });
            }
            let ok = worst_stretch.ratio <= spec.max_stretch && worst_bunch.ratio >= spec.min_ratio;
            joints_out.push(JointSkin { joint: j.name.clone(), unit, lower: lo, upper: hi, samples, worst_stretch, worst_bunch, ok });
        }

        // Anchor zones: samples that follow one part almost entirely. The rest is the blend zone.
        let mut anchor_pts: Vec<Vec<Vec3>> = vec![Vec::new(); under.len()];
        let mut blend_pts = Vec::new();
        for (vi, p) in verts.iter().enumerate() {
            if !used[vi] {
                continue;
            }
            let (pi, w) = infl[vi][0];
            if w >= ANCHOR_SHARE {
                anchor_pts[pi].push(*p);
            } else {
                blend_pts.push(*p);
            }
        }
        let anchors: Vec<AnchorZone> = under
            .iter()
            .zip(&anchor_pts)
            .filter(|(_, pts)| !pts.is_empty())
            .map(|(n, pts)| AnchorZone { part: n.clone(), zone: zone_of(pts) })
            .collect();
        let blend_zone = (!blend_pts.is_empty()).then(|| zone_of(&blend_pts));

        let mut warnings = Vec::new();
        let mut suggested_blends = Vec::new();
        if let Some(cell) = spec.suggest_cell {
            if !(cell.is_finite() && cell > 0.0) {
                return Err("skin: suggest_cell must be above zero".into());
            }
            for a in &anchors {
                let part = self.pick_part(Some(&a.part))?;
                let c = Vec3::new(a.zone.centroid[0], a.zone.centroid[1], a.zone.centroid[2]);
                let mut probe = sculta_core::primitives::make_sphere(0.05, 8, 6, 1);
                probe.translate(c);
                let r = sculta_core::spatial::clearance(&part, &probe);
                let (on, away) = (Vec3::new(r.closest_a[0], r.closest_a[1], r.closest_a[2]), c - Vec3::new(r.closest_a[0], r.closest_a[1], r.closest_a[2]));
                if away.len() < 1e-6 {
                    warnings.push(format!("no blend suggested for '{}': the anchor zone's centre is on or inside the part", a.part));
                    continue;
                }
                let n = away * (1.0 / away.len());
                let ext = [a.zone.max[0] - a.zone.min[0], a.zone.max[1] - a.zone.min[1], a.zone.max[2] - a.zone.min[2]];
                let drop = [n.x.abs(), n.y.abs(), n.z.abs()].iter().enumerate().fold((0, -1.0), |b, (i, v)| if *v > b.1 { (i, *v) } else { b }).0;
                let mut across: Vec<f64> = (0..3).filter(|&i| i != drop).map(|i| 0.6 * ext[i]).collect();
                across.sort_by(|x, y| y.total_cmp(x));
                if across[1] < cell {
                    warnings.push(format!("no blend suggested for '{}': its anchor zone is only {:.1} mm across, under one {cell} mm cell (use posts)", a.part, across[1] / 0.6));
                    continue;
                }
                suggested_blends.push(SuggestedBlend {
                    rigid: a.part.clone(),
                    soft: spec.skin.clone(),
                    at: serde_json::json!({"point": [on.x, on.y, on.z], "normal": [n.x, n.y, n.z]}),
                    shape: "rect",
                    size: [across[0], across[1]],
                    cell,
                });
            }
        }
        if joints_out.iter().all(|j| (j.worst_stretch.ratio - 1.0).abs() < 1e-9 && (j.worst_bunch.ratio - 1.0).abs() < 1e-9) {
            warnings.push("the skin does not change length over any joint's range: either it sits over a single part or the joints do not move what is under it".into());
        }
        let ok = joints_out.iter().all(|j| j.ok);
        Ok(SkinReport {
            skin: spec.skin.clone(),
            under,
            vertices: used.iter().filter(|u| **u).count(),
            edges: edges.len(),
            max_stretch_allowed: spec.max_stretch,
            min_ratio_allowed: spec.min_ratio,
            joints: joints_out,
            anchors,
            blend_zone,
            suggested_blends,
            ok,
            warnings,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sculta_core::primitives::make_box;

    #[test]
    fn resample_leaves_no_edge_longer_than_the_target_and_keeps_shared_edges_whole() {
        let m = make_box(20.0, 10.0, 6.0, 1);
        let (verts, tris) = resample(&m, 3.0, 100_000).unwrap();
        for t in &tris {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                assert!((verts[a as usize] - verts[b as usize]).len() <= 3.0 + 1e-9);
            }
        }
        // Surface area is unchanged by splitting: 2 * (20*10 + 20*6 + 10*6).
        let area: f64 = tris
            .iter()
            .map(|t| {
                let (a, b, c) = (verts[t[0] as usize], verts[t[1] as usize], verts[t[2] as usize]);
                0.5 * (b - a).cross(c - a).len()
            })
            .sum();
        assert!((area - 760.0).abs() < 1e-6, "{area}");
        assert!(resample(&m, 0.05, 1000).is_err());
    }

    #[test]
    fn influences_sum_to_one_and_favour_the_nearest_part() {
        let w = influences(&[1.0, 5.0, 30.0, 2.0, 9.0], 4.0, 0.5);
        let total: f64 = w.iter().map(|x| x.1).sum();
        assert!((total - 1.0).abs() < 1e-12);
        assert_eq!(w[0].0, 0);
        assert!(w[0].1 > w[1].1 && w[1].1 >= w[2].1);
        // Only the strongest few are kept: the farthest part (index 2) drops out.
        assert!(!w.iter().any(|x| x.0 == 2));
    }
}
