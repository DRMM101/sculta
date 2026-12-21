// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// Joint release layer: between two parts that articulate (are not bonded), one print layer of viscous gel keeps the next
// layer from bonding to the one below, and is lost after printing. The gel is an added layer: no part is trimmed or resized.
// For every articulating pair this finds the film (the space between the two surfaces within one layer), the gel it takes,
// where the parts are too close for a full layer (a shortfall, with the move of the child that would fix it) and whether the
// film is open to the outside, because gel that cannot get out cannot be lost: a sealed film is given a drain site.

use crate::bvh::TriBvh;
use serde::{Deserialize, Serialize};
use sculta_core::kinematics::KinematicTree;
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use std::collections::{BTreeMap, HashMap};
use sculta_core::spatial::{within_distance_prepared, PreparedMesh};

fn default_layer() -> f64 {
    0.2
}

/// Names a pair of parts and the layer for it, in place of the default.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ReleaseOverride {
    pub a: String,
    pub b: String,
    pub layer_mm: f64,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReleaseSpec {
    /// Every parent/child of this joint tree is a pair that gets a release layer.
    #[serde(default)]
    pub joints: Option<KinematicTree>,
    /// More pairs, by name.
    #[serde(default)]
    pub pairs: Vec<[String; 2]>,
    /// With `articulate_mm`: any two of these parts (names, `prefix*` or `#tag`) within that distance of each other are a pair.
    #[serde(default)]
    pub rigid_parts: Vec<String>,
    #[serde(default)]
    pub articulate_mm: f64,
    /// Thickness of the gel layer, mm: one print layer (default 0.2).
    #[serde(default = "default_layer")]
    pub layer_mm: f64,
    /// How close two surfaces must be for the gel to be needed, mm; 0 means twice the layer.
    #[serde(default)]
    pub reach_mm: f64,
    /// A different layer for a named pair.
    #[serde(default)]
    pub overrides: Vec<ReleaseOverride>,
    /// The farthest gel may have to travel through the film to get out, mm; film farther than that from an opening is reported. 0 = no limit.
    #[serde(default)]
    pub max_drain_mm: f64,
    /// How the gel is lost afterwards (`flush`, `melt`, `dissolve`, `air`): recorded in the report; every method needs the film open to the outside.
    #[serde(default)]
    pub removal: Option<String>,
    /// A scene manifest file, so `rigid_parts` can select by `#tag`.
    #[serde(default)]
    pub manifest: Option<String>,
    /// With `out_dir`: also write each child that is too close (a shortfall) moved by its suggested shift, as `<b>_spaced.stl`. Only that part moves; a part
    /// further down a chain is not carried along, so re-run after applying.
    #[serde(default)]
    pub space_child: bool,
    /// Most surface samples taken per pair (0 = 20000): a bigger surface is sampled more thinly.
    #[serde(default)]
    pub max_samples: usize,
}

/// Where to cut a drain through a part so a sealed film can be emptied.
#[derive(Debug, Serialize)]
pub struct DrainSite {
    /// A point in the film, mm.
    pub from: [f64; 3],
    /// The way out, a unit vector.
    pub direction: [f64; 3],
    /// The part to drill through.
    pub through: String,
    /// Wall to cut through, mm.
    pub wall_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct ReleasePair {
    pub a: String,
    pub b: String,
    pub layer_mm: f64,
    /// Area of the film, mm^2: where the surfaces are within reach of each other.
    pub film_area_mm2: f64,
    /// Gel in the film, mm^3 (a thinner gap holds a thinner layer).
    pub gel_volume_mm3: f64,
    /// Closest the surfaces come, mm (0 where they touch or overlap); absent when no surfaces are within reach.
    pub min_gap_mm: Option<f64>,
    /// Area where the gap is under one layer, so the full layer does not fit, mm^2.
    pub short_area_mm2: f64,
    /// Area where the parts touch or overlap and nothing separates them, mm^2.
    pub contact_area_mm2: f64,
    /// Layer minus the closest gap, mm (0 when the layer fits everywhere).
    pub worst_shortfall_mm: f64,
    /// Move `b` by this to open the gap to a full layer everywhere (away from `a`), mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggest_shift_mm: Option<[f64; 3]>,
    /// Places along the film's edge tested, and how many of them open to the outside.
    pub edge_samples: usize,
    pub open_edge_samples: usize,
    /// The film has no opening: gel in it cannot get out.
    pub sealed: bool,
    /// The longest way gel has to go through the film to an opening, mm (absent when sealed).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_path_to_exit_mm: Option<f64>,
    /// Film area farther from an opening than `max_drain_mm`, mm^2.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub far_area_mm2: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggest_drain: Option<DrainSite>,
    /// The gel as a printable part, when it was written (see [`ReleaseOutput::write_into`]).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gel_part: Option<GelPart>,
    /// The layer fits everywhere and the gel can be lost.
    pub ok: bool,
}

/// The gel of one pair written as a solid.
#[derive(Debug, Serialize)]
pub struct GelPart {
    pub file: String,
    pub faces: usize,
    /// Separate pieces of gel (a pair that meets in several places gives several).
    pub pieces: usize,
    pub watertight: bool,
    pub volume_mm3: f64,
    /// Triangles of `a`'s surface left bare: at the film's edge where only some corners are film, where the gap is under a quarter layer, and at pinch points.
    pub skipped_triangles: usize,
}

/// The release report and the gel solids, one per pair.
pub struct ReleaseOutput {
    pub report: ReleaseReport,
    /// Pair index in `report.pairs`, and the gel solid (absent when the pair has no film).
    pub gels: Vec<(usize, PolyMesh, usize)>,
    /// Children moved by their suggested shift (`space_child`): part name and the moved mesh.
    pub spaced: Vec<(String, PolyMesh)>,
}

#[derive(Debug, Serialize)]
pub struct ReleaseReport {
    pub ok: bool,
    pub layer_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub removal: Option<String>,
    pub pairs: Vec<ReleasePair>,
    pub total_gel_volume_mm3: f64,
    pub warnings: Vec<String>,
}

/// One surface sample of the film.
struct Sample {
    mid: Vec3,
    area: f64,
    gap: f64,
    /// Unit vector from `a`'s surface toward `b`.
    toward_b: Vec3,
    normal: Vec3,
}

const EDGE_PROBES: usize = 300;
/// Most steps one walk along the surface to the film's rim takes (a film longer than that many steps is not walked to its end).
const MAX_WALK: usize = 600;
const DRAIN_PROBES: usize = 400;

fn tri_area(t: &crate::bvh::BvhTri) -> f64 {
    0.5 * (t.v1 - t.v0).cross(t.v2 - t.v0).len()
}

/// The film samples of `a` facing `b` within `reach`.
fn film_samples(bva: &TriBvh, bvb: &TriBvh, reach: f64, cap: usize) -> Vec<Sample> {
    let mut zone = bvb.root_aabb();
    zone.min += Vec3::splat(-reach);
    zone.max += Vec3::splat(reach);
    let cand: Vec<&crate::bvh::BvhTri> = bva.tris().iter().filter(|t| t.aabb.overlaps(&zone, 0.0)).collect();
    // A sparser pass over a big surface; each sample then stands for `stride` triangles' area.
    let stride = cand.len().div_ceil(cap.max(1)).max(1);
    let mut out = Vec::new();
    for t in cand.iter().step_by(stride) {
        let Some(hit) = bvb.closest_point(t.centroid) else { continue };
        let to_b = hit.point - t.centroid;
        // Inside `b` (an overlap): the gap is nothing and b lies on the outward side of a's surface.
        let inside = hit.dist > 1e-9 && (t.centroid - hit.point).dot(hit.normal) < 0.0;
        let gap = if inside { 0.0 } else { hit.dist };
        if gap > reach {
            continue;
        }
        let toward_b = if gap > 1e-9 { to_b.normalized() } else { t.normal };
        // Only the side of `a` that faces `b` is film.
        if gap > 1e-9 && t.normal.dot(toward_b) < -1e-6 {
            continue;
        }
        let mid = if gap > 1e-9 { t.centroid + to_b * 0.5 } else { t.centroid };
        out.push(Sample { mid, area: tri_area(t) * stride as f64, gap, toward_b, normal: t.normal });
    }
    out
}

/// Tangent directions of a surface with unit normal `n`.
fn tangents(n: Vec3) -> [Vec3; 2] {
    let helper = if n.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let t1 = n.cross(helper).normalized();
    [t1, n.cross(t1).normalized()]
}

fn analyse(a: &str, b: &str, ma: &sculta_core::PolyMesh, mb: &sculta_core::PolyMesh, layer: f64, spec: &ReleaseSpec) -> ReleasePair {
    let reach = if spec.reach_mm > 0.0 { spec.reach_mm.max(layer) } else { 2.0 * layer };
    let (bva, bvb) = (TriBvh::build(ma), TriBvh::build(mb));
    let samples = film_samples(&bva, &bvb, reach, if spec.max_samples == 0 { 20_000 } else { spec.max_samples });
    let mut p = ReleasePair {
        a: a.into(),
        b: b.into(),
        layer_mm: layer,
        film_area_mm2: samples.iter().map(|s| s.area).sum::<f64>().max(0.0),
        gel_volume_mm3: samples.iter().map(|s| s.area * s.gap.min(layer)).sum::<f64>().max(0.0),
        min_gap_mm: Some(samples.iter().map(|s| s.gap).fold(f64::INFINITY, f64::min)),
        short_area_mm2: samples.iter().filter(|s| s.gap < layer * 0.999).map(|s| s.area).sum::<f64>().max(0.0),
        contact_area_mm2: samples.iter().filter(|s| s.gap < layer * 0.25).map(|s| s.area).sum::<f64>().max(0.0),
        worst_shortfall_mm: 0.0,
        suggest_shift_mm: None,
        edge_samples: 0,
        open_edge_samples: 0,
        sealed: false,
        max_path_to_exit_mm: None,
        far_area_mm2: None,
        suggest_drain: None,
        gel_part: None,
        ok: false,
    };
    if samples.is_empty() {
        // Nothing within reach: the parts do not meet, so there is nothing to separate and nothing to lose.
        p.min_gap_mm = None;
        p.ok = true;
        return p;
    }
    p.worst_shortfall_mm = (layer - p.min_gap_mm.unwrap_or(layer)).max(0.0);
    if p.worst_shortfall_mm > 0.0 {
        let mut dir = Vec3::ZERO;
        for s in samples.iter().filter(|s| s.gap < layer * 0.999) {
            dir += s.toward_b * s.area;
        }
        if dir.len() > 1e-12 {
            let d = dir.normalized() * p.worst_shortfall_mm;
            p.suggest_shift_mm = Some([d.x, d.y, d.z]);
        }
    }

    // Film edge: from a sample, walk along the surface of `a` (staying on it) until the surface is no longer within reach of `b`.
    // That is the film's rim. It is open when the way on, out of the film, is clear of both parts.
    let h = reach.max(layer);
    let in_film = |q: Vec3| {
        let ha = bva.closest_point(q)?;
        // Past the surface's edge the nearest point stops moving and `q` is off the surface: that is the end of the film.
        if ha.dist > 0.25 * h {
            return None;
        }
        let near = bvb.closest_point(ha.point).is_some_and(|hb| hb.dist <= reach || (ha.point - hb.point).dot(hb.normal) < 0.0);
        near.then_some((ha.point, ha.normal))
    };
    let probe_stride = samples.len().div_ceil(EDGE_PROBES).max(1);
    let mut open_pts: Vec<Vec3> = Vec::new();
    for s in samples.iter().step_by(probe_stride) {
        for t in tangents(s.normal) {
            for sign in [1.0, -1.0] {
                let (mut pos, mut dir) = (bva.closest_point(s.mid).map_or(s.mid, |c| c.point), t * sign);
                for _ in 0..MAX_WALK {
                    match in_film(pos + dir * h) {
                        Some((onto, n)) => {
                            // Keep walking along the surface: drop the part of the heading that points off it.
                            let flat = dir - n * dir.dot(n);
                            if flat.len() > 1e-9 {
                                dir = flat.normalized();
                            }
                            pos = onto;
                        }
                        None => {
                            // Left the film: `pos` is the rim and `dir` the way out.
                            p.edge_samples += 1;
                            // Open when the heading, or one tilted a little toward or away from `a`'s surface, runs out to infinity clear of both parts.
                            let n = bva.closest_point(pos).map_or(Vec3::ZERO, |c| c.normal);
                            let free = |d: Vec3| {
                                let o = pos + d * (0.5 * h);
                                [&bva, &bvb].iter().all(|bv| bv.raycast(o, d, None).is_none())
                            };
                            let blocked = !([dir, (dir + n * 0.5).normalized(), (dir - n * 0.5).normalized()].into_iter().any(free));
                            if !blocked {
                                p.open_edge_samples += 1;
                                open_pts.push(pos);
                            }
                            break;
                        }
                    }
                }
            }
        }
    }
    p.sealed = p.open_edge_samples == 0;
    if p.sealed {
        p.suggest_drain = drain_site(a, b, &samples, &bva, &bvb);
    } else {
        // How far gel in each part of the film has to go to reach an opening.
        let mut worst = 0.0f64;
        let mut far = 0.0;
        let lim = spec.max_drain_mm;
        let stride = samples.len().div_ceil(4000).max(1);
        for s in samples.iter().step_by(stride) {
            let d = open_pts.iter().map(|o| (*o - s.mid).len()).fold(f64::INFINITY, f64::min);
            worst = worst.max(d);
            if lim > 0.0 && d > lim {
                far += s.area * stride as f64;
            }
        }
        p.max_path_to_exit_mm = Some(worst);
        if lim > 0.0 {
            p.far_area_mm2 = Some(far);
        }
    }
    p.ok = !p.sealed && p.far_area_mm2.is_none_or(|f| f <= 0.0) && p.worst_shortfall_mm <= 0.0;
    p
}

fn in_box(b: &sculta_core::math::Aabb, p: Vec3) -> bool {
    p.x >= b.min.x && p.x <= b.max.x && p.y >= b.min.y && p.y <= b.max.y && p.z >= b.min.z && p.z <= b.max.z
}

/// Smallest gel thickness worth printing, as a fraction of the layer.
const MIN_GEL_FRACTION: f64 = 0.25;

/// The gel between `ma` and `mb` as closed solids: the part of `a`'s surface that faces `b` within `reach`, thickened toward `b`
/// by one layer (less where the gap is smaller, so it never reaches `b`). Each vertex is moved along the line to the nearest point
/// of `b`, the sheet is closed by a back face and walls round its edge. Returns the solid and the film triangles left out for want of room.
fn gel_mesh(ma: &PolyMesh, bvb: &TriBvh, layer: f64, reach: f64) -> (PolyMesh, usize) {
    let mut zone = bvb.root_aabb();
    zone.min += Vec3::splat(-reach);
    zone.max += Vec3::splat(reach);
    // Per vertex of `a`: how far to the gel's back face and in which direction, or None when it is not film.
    let mut info: HashMap<usize, Option<(f64, Vec3)>> = HashMap::new();
    let mut vertex = |vi: usize| -> Option<(f64, Vec3)> {
        *info.entry(vi).or_insert_with(|| {
            let v = ma.verts[vi];
            if !in_box(&zone, v) {
                return None;
            }
            let hit = bvb.closest_point(v)?;
            let inside = hit.dist > 1e-9 && (v - hit.point).dot(hit.normal) < 0.0;
            if inside || hit.dist > reach || hit.dist < MIN_GEL_FRACTION * layer {
                return None;
            }
            Some((hit.dist.min(layer), (hit.point - v).normalized()))
        })
    };
    let mut kept: Vec<[usize; 3]> = Vec::new();
    let mut skipped = 0usize;
    for fi in 0..ma.faces.len() {
        for tri in ma.triangulate_face(fi) {
            let [a, b, c] = tri;
            if ![a, b, c].iter().any(|&i| in_box(&zone, ma.verts[i])) {
                continue;
            }
            let (ia, ib, ic) = (vertex(a), vertex(b), vertex(c));
            match (ia, ib, ic) {
                (Some((_, da)), Some((_, db)), Some((_, dc))) => {
                    let n = (ma.verts[b] - ma.verts[a]).cross(ma.verts[c] - ma.verts[a]);
                    // Only the side of `a` that faces `b`.
                    if n.dot(da + db + dc) > 0.0 {
                        kept.push(tri);
                    }
                }
                // Some corner is film and another is too close to hold gel: that triangle is left bare.
                (None, None, None) => {}
                _ => skipped += 1,
            }
        }
    }
    // Where two pieces of the patch meet at one vertex only, the walls would share an edge four ways and the solid would not be a clean
    // manifold: keep the larger fan of triangles at such a vertex and leave the others bare.
    loop {
        let mut at: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (ti, t) in kept.iter().enumerate() {
            for &v in t {
                at.entry(v).or_default().push(ti);
            }
        }
        let mut drop: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
        for (v, tris) in &at {
            // Group the triangles at `v` that share an edge through `v`.
            let mut group: Vec<usize> = (0..tris.len()).collect();
            let others = |t: &[usize; 3]| -> [usize; 2] {
                let mut o = [0usize; 2];
                let mut k = 0;
                for &x in t {
                    if x != *v {
                        o[k] = x;
                        k += 1;
                    }
                }
                o
            };
            for i in 0..tris.len() {
                for j in i + 1..tris.len() {
                    let (oi, oj) = (others(&kept[tris[i]]), others(&kept[tris[j]]));
                    if oi.iter().any(|x| oj.contains(x)) {
                        let (gi, gj) = (group[i], group[j]);
                        for gk in group.iter_mut() {
                            if *gk == gj {
                                *gk = gi;
                            }
                        }
                    }
                }
            }
            let mut sizes: BTreeMap<usize, usize> = BTreeMap::new();
            for gk in &group {
                *sizes.entry(*gk).or_default() += 1;
            }
            if sizes.len() > 1 {
                let keep = sizes.iter().max_by_key(|(_, n)| **n).map(|(k, _)| *k);
                for (i, gk) in group.iter().enumerate() {
                    if Some(*gk) != keep {
                        drop.insert(tris[i]);
                    }
                }
            }
        }
        if drop.is_empty() {
            break;
        }
        skipped += drop.len();
        kept = kept.iter().enumerate().filter(|(i, _)| !drop.contains(i)).map(|(_, t)| *t).collect();
    }
    let mut g = PolyMesh::new();
    let mut ids: HashMap<usize, (usize, usize)> = HashMap::new();
    let mut id_of = |g: &mut PolyMesh, vi: usize| -> (usize, usize) {
        *ids.entry(vi).or_insert_with(|| {
            let (t, d) = info.get(&vi).copied().flatten().unwrap_or((0.0, Vec3::ZERO));
            let top = g.add_vert(ma.verts[vi]);
            (top, g.add_vert(ma.verts[vi] + d * t))
        })
    };
    let mut edge_use: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for t in &kept {
        for k in 0..3 {
            let (p, q) = (t[k], t[(k + 1) % 3]);
            *edge_use.entry((p.min(q), p.max(q))).or_default() += 1;
        }
    }
    for t in &kept {
        let [(ta, ba), (tb, bb), (tc, bc)] = [id_of(&mut g, t[0]), id_of(&mut g, t[1]), id_of(&mut g, t[2])];
        // Against a's surface (facing into a) and away from it (facing b).
        g.add_face(vec![tc, tb, ta], 9700, None);
        g.add_face(vec![ba, bb, bc], 9700, None);
        for k in 0..3 {
            let (p, q) = (t[k], t[(k + 1) % 3]);
            if edge_use[&(p.min(q), p.max(q))] == 1 {
                let ((tp, bp), (tq, bq)) = (id_of(&mut g, p), id_of(&mut g, q));
                g.add_face(vec![tp, tq, bq, bp], 9700, None);
            }
        }
    }
    (g, skipped)
}

/// The thinnest wall that lets a sealed film be reached from outside: from the film out through `a` or through `b`.
fn drain_site(a: &str, b: &str, samples: &[Sample], bva: &TriBvh, bvb: &TriBvh) -> Option<DrainSite> {
    let stride = samples.len().div_ceil(DRAIN_PROBES).max(1);
    let mut best: Option<DrainSite> = None;
    for s in samples.iter().step_by(stride) {
        for (name, bv, dir) in [(a, bva, s.normal * -1.0), (b, bvb, s.toward_b)] {
            // Into the part, then on through it to the far side.
            let Some(enter) = bv.raycast(s.mid, dir, None) else { continue };
            let Some(leave) = bv.raycast(enter.point + dir * 1e-4, dir, None) else { continue };
            let wall = leave.t + 1e-4;
            if best.as_ref().is_none_or(|d| wall < d.wall_mm) {
                best = Some(DrainSite { from: [s.mid.x, s.mid.y, s.mid.z], direction: [dir.x, dir.y, dir.z], through: name.to_string(), wall_mm: wall });
            }
        }
    }
    best
}

impl crate::LoadedInput {
    /// Checks the release layer of every articulating pair of the scene (mm input).
    pub fn release_check(&self, spec: &ReleaseSpec) -> Result<ReleaseReport, String> {
        Ok(self.release_run(spec, false)?.report)
    }

    /// Like [`release_check`](Self::release_check), and builds the gel of every pair as a solid.
    pub fn release_gel(&self, spec: &ReleaseSpec) -> Result<ReleaseOutput, String> {
        self.release_run(spec, true)
    }

    fn release_run(&self, spec: &ReleaseSpec, want_gel: bool) -> Result<ReleaseOutput, String> {
        if !(spec.layer_mm.is_finite() && spec.layer_mm > 0.0) {
            return Err("release: layer_mm must be above zero".into());
        }
        if spec.overrides.iter().any(|o| !(o.layer_mm.is_finite() && o.layer_mm > 0.0)) {
            return Err("release: an override's layer_mm must be above zero".into());
        }
        let names = crate::harness::part_names(self);
        let tags = crate::harness::manifest_tags(spec.manifest.as_deref())?;
        let known = |n: &str| names.iter().any(|x| x == n);
        let mut pairs: Vec<(String, String)> = Vec::new();
        let mut add = |a: &str, b: &str| {
            let key = if a <= b { (a.to_string(), b.to_string()) } else { (b.to_string(), a.to_string()) };
            if a != b && !pairs.contains(&key) {
                pairs.push(key);
            }
        };
        if let Some(t) = &spec.joints {
            for j in &t.joints {
                for n in [&j.parent, &j.child] {
                    if !known(n) {
                        return Err(format!("release: joint '{}' names '{n}', which is not a part", j.name));
                    }
                }
                add(&j.parent, &j.child);
            }
        }
        for [a, b] in &spec.pairs {
            for n in [a, b] {
                if !known(n) {
                    return Err(format!("release: pair names '{n}', which is not a part"));
                }
            }
            add(a, b);
        }
        let mut warnings = Vec::new();
        if !spec.rigid_parts.is_empty() {
            if spec.articulate_mm <= 0.0 {
                return Err("release: rigid_parts needs articulate_mm (how close two parts must be to articulate)".into());
            }
            let rigid = crate::harness::expand_selectors(&spec.rigid_parts, &names, &tags, "release rigid_parts")?;
            let meshes: Vec<_> = rigid.iter().map(|n| self.pick_part_cow(n)).collect::<Result<_, _>>()?;
            let preps: Vec<PreparedMesh> = meshes.iter().map(|m| PreparedMesh::new(m)).collect();
            let boxes: Vec<_> = meshes.iter().map(|m| m.aabb()).collect();
            let tol = spec.articulate_mm;
            for i in 0..rigid.len() {
                for j in i + 1..rigid.len() {
                    let (x, y) = (boxes[i], boxes[j]);
                    let gap = (x.min.x - y.max.x).max(y.min.x - x.max.x).max(x.min.y - y.max.y).max(y.min.y - x.max.y).max(x.min.z - y.max.z).max(y.min.z - x.max.z);
                    if gap <= tol && within_distance_prepared(&meshes[i], Some(&preps[i]), &meshes[j], Some(&preps[j]), tol) {
                        add(&rigid[i], &rigid[j]);
                    }
                }
            }
        }
        if pairs.is_empty() {
            return Err("release: no pairs (give joints, pairs, or rigid_parts with articulate_mm)".into());
        }
        let layer_of = |a: &str, b: &str| spec.overrides.iter().find(|o| (o.a == a && o.b == b) || (o.a == b && o.b == a)).map_or(spec.layer_mm, |o| o.layer_mm);
        let mut out = Vec::new();
        let mut gels = Vec::new();
        let mut spaced: Vec<(String, PolyMesh)> = Vec::new();
        for (a, b) in &pairs {
            let (ma, mb) = (self.pick_part_cow(a)?, self.pick_part_cow(b)?);
            let layer = layer_of(a, b);
            let pair = analyse(a, b, &ma, &mb, layer, spec);
            if want_gel && pair.film_area_mm2 > 0.0 {
                let reach = if spec.reach_mm > 0.0 { spec.reach_mm.max(layer) } else { 2.0 * layer };
                let (gel, skipped) = gel_mesh(&ma, &TriBvh::build(&mb), layer, reach);
                if !gel.faces.is_empty() {
                    gels.push((out.len(), gel, skipped));
                }
            }
            if want_gel && spec.space_child {
                if let Some(d) = pair.suggest_shift_mm {
                    if !spaced.iter().any(|(n, _)| n == b) {
                        let mut moved = mb.as_ref().clone();
                        moved.translate(Vec3::new(d[0], d[1], d[2]));
                        spaced.push((b.clone(), moved));
                    }
                }
            }
            out.push(pair);
        }
        for p in &out {
            if p.sealed {
                warnings.push(format!("'{}' / '{}': the film is sealed, so the gel could not be lost{}", p.a, p.b, p.suggest_drain.as_ref().map_or(String::new(), |d| format!(" (drain through '{}', {:.1} mm of wall)", d.through, d.wall_mm))));
            }
            if p.worst_shortfall_mm > 0.0 {
                warnings.push(format!("'{}' / '{}': the parts are {:.3} mm from a full {} mm layer{}", p.a, p.b, p.worst_shortfall_mm, p.layer_mm, p.suggest_shift_mm.map_or(String::new(), |s| format!(" (move '{}' by [{:.3}, {:.3}, {:.3}] mm)", p.b, s[0], s[1], s[2]))));
            }
            if p.far_area_mm2.is_some_and(|f| f > 0.0) {
                warnings.push(format!("'{}' / '{}': {:.0} mm^2 of the film is farther than {} mm from an opening", p.a, p.b, p.far_area_mm2.unwrap_or(0.0), spec.max_drain_mm));
            }
        }
        if spec.removal.is_none() {
            warnings.push("no removal method given: set removal (flush, melt, dissolve or air) so it is on record; the film must be open to the outside for any of them".into());
        }
        let total = out.iter().map(|p| p.gel_volume_mm3).sum();
        Ok(ReleaseOutput { report: ReleaseReport { ok: out.iter().all(|p| p.ok), layer_mm: spec.layer_mm, removal: spec.removal.clone(), pairs: out, total_gel_volume_mm3: total, warnings }, gels, spaced })
    }
}

fn file_safe(s: &str) -> String {
    s.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' { c } else { '_' }).collect()
}

impl ReleaseOutput {
    /// Writes each pair's gel as `gel_<a>__<b>.stl` and all of them together as `release_gel.stl` (one part to print in the gel material)
    /// under `dir`, fills in each pair's `gel_part`, and returns the file names.
    pub fn write_into(&mut self, dir: &std::path::Path) -> Result<Vec<String>, String> {
        std::fs::create_dir_all(dir).map_err(|e| format!("cannot create '{}': {e}", dir.display()))?;
        let mut files = Vec::new();
        let mut all = PolyMesh::new();
        for (pi, gel, skipped) in &self.gels {
            let pair = &mut self.report.pairs[*pi];
            let inv = sculta_core::invariants::MeshInvariants::compute(gel);
            let file = format!("gel_{}__{}.stl", file_safe(&pair.a), file_safe(&pair.b));
            std::fs::write(dir.join(&file), sculta_core::export::write_stl_binary_bytes(gel)?).map_err(|e| format!("cannot write '{file}': {e}"))?;
            pair.gel_part = Some(GelPart { file: file.clone(), faces: gel.faces.len(), pieces: inv.components, watertight: inv.watertight, volume_mm3: inv.signed_volume.abs(), skipped_triangles: *skipped });
            all.append_mesh(gel);
            files.push(file);
        }
        for (name, mesh) in &self.spaced {
            let file = format!("{}_spaced.stl", file_safe(name));
            std::fs::write(dir.join(&file), sculta_core::export::write_stl_binary_bytes(mesh)?).map_err(|e| format!("cannot write '{file}': {e}"))?;
            files.push(file);
        }
        if !self.gels.is_empty() {
            std::fs::write(dir.join("release_gel.stl"), sculta_core::export::write_stl_binary_bytes(&all)?).map_err(|e| format!("cannot write 'release_gel.stl': {e}"))?;
            files.push("release_gel.stl".into());
        }
        Ok(files)
    }
}
