//! Spatial constraint & geometric inspection queries for LLM agents:
//! - `clearance(a, b)`: exact 3D minimum surface distance + collision/overlap detection
//! - `section_z(mesh, z)`: exact 2D horizontal cross-section area, perimeter, loop count, and bounds
//! - `align_mesh` & `place_on_mesh`: relational placement eliminating manual offset arithmetic.

use crate::bvh4::Bvh4;
use crate::math::{Aabb, Vec3};
use crate::mesh::PolyMesh;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClearanceReport {
    pub min_distance: f64,
    pub intersecting: bool,
    #[serde(default)]
    pub flush_contact: bool,
    pub closest_a: [f64; 3],
    pub closest_b: [f64; 3],
    pub aabb_gap: [f64; 3],
}

impl ClearanceReport {
    pub fn summary(&self, a_name: &str, b_name: &str) -> String {
        if self.intersecting {
            format!(
                "clearance({a_name}, {b_name}): INTERSECTING (min_dist=0.0000, aabb_gap=[{:.3},{:.3},{:.3}])",
                self.aabb_gap[0], self.aabb_gap[1], self.aabb_gap[2]
            )
        } else if self.flush_contact {
            format!(
                "clearance({a_name}, {b_name}): CONTACT (min_dist=0.0000, aabb_gap=[{:.3},{:.3},{:.3}])",
                self.aabb_gap[0], self.aabb_gap[1], self.aabb_gap[2]
            )
        } else {
            format!(
                "clearance({a_name}, {b_name}): CLEAR min_dist={:.4} closest_a=[{:.3},{:.3},{:.3}] closest_b=[{:.3},{:.3},{:.3}]",
                self.min_distance,
                self.closest_a[0], self.closest_a[1], self.closest_a[2],
                self.closest_b[0], self.closest_b[1], self.closest_b[2],
            )
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SectionReport {
    pub z: f64,
    pub area: f64,
    pub perimeter: f64,
    pub loops: usize,
    pub bbox_min: [f64; 2],
    pub bbox_max: [f64; 2],
    pub size: [f64; 2],
}

impl SectionReport {
    pub fn summary(&self, name: &str) -> String {
        format!(
            "section({name}, z={:.3}): loops={} area={:.4} perim={:.4} xy=[{:.3},{:.3}]..[{:.3},{:.3}] size=[{:.3},{:.3}]",
            self.z,
            self.loops,
            self.area,
            self.perimeter,
            self.bbox_min[0], self.bbox_min[1],
            self.bbox_max[0], self.bbox_max[1],
            self.size[0], self.size[1],
        )
    }
}

#[derive(Clone)]
struct FastTri {
    v: [Vec3; 3],
    aabb: Aabb,
}

fn mesh_tris(m: &PolyMesh) -> Vec<FastTri> {
    let mut out = Vec::with_capacity(m.faces.len() * 2);
    for fi in 0..m.faces.len() {
        for [a, b, c] in m.triangulate_face(fi) {
            let va = m.verts[a];
            let vb = m.verts[b];
            let vc = m.verts[c];
            out.push(FastTri {
                v: [va, vb, vc],
                aabb: Aabb {
                    min: va.min(vb).min(vc),
                    max: va.max(vb).max(vc),
                },
            });
        }
    }
    out
}

#[inline]
fn aabb_dist_sq(a: &Aabb, b: &Aabb) -> f64 {
    let dx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
    let dy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
    let dz = (a.min.z - b.max.z).max(b.min.z - a.max.z).max(0.0);
    dx * dx + dy * dy + dz * dz
}

/// Closest point on triangle `(a, b, c)` to point `p` (Ericson, Real-Time Collision Detection).
#[inline]
pub(crate) fn closest_pt_on_tri(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

/// Closest pair of points between segments `(p1, q1)` and `(p2, q2)`.
#[inline]
fn closest_pts_seg_seg(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.len_sq();
    let e = d2.len_sq();
    let f = d2.dot(r);
    let (s, t) = if a <= 1e-14 && e <= 1e-14 {
        (0.0, 0.0)
    } else if a <= 1e-14 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-14 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-14 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p1 + d1 * s, p2 + d2 * t)
}

/// A transverse segment can pierce the interior of a face with every vertex
/// and edge pair still a positive distance apart. Coplanar contact is already
/// covered by the vertex/face and edge/edge distance tests below.
fn piercing_point(edges: &[Vec3; 3], face: &[Vec3; 3]) -> Option<Vec3> {
    let normal = (face[1] - face[0]).cross(face[2] - face[0]);
    let heights = edges.map(|p| (p - face[0]).dot(normal));
    for i in 0..3 {
        let j = (i + 1) % 3;
        let (a, b) = (heights[i], heights[j]);
        if a == b || a.min(b) > 0.0 || a.max(b) < 0.0 {
            continue;
        }
        let p = edges[i].lerp(edges[j], a / (a - b));
        let inside = (0..3).all(|k| {
            let edge = face[(k + 1) % 3] - face[k];
            edge.cross(p - face[k]).dot(normal) >= 0.0
        });
        if inside {
            return Some(p);
        }
    }
    None
}

#[inline]
fn tri_tri_closest(t1: &[Vec3; 3], t2: &[Vec3; 3]) -> (f64, Vec3, Vec3) {
    let mut best_d2 = f64::INFINITY;
    let mut best_a = t1[0];
    let mut best_b = t2[0];

    // Vertex-to-triangle checks (6)
    for &p in t1 {
        let q = closest_pt_on_tri(p, t2[0], t2[1], t2[2]);
        let d2 = (p - q).len_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = p;
            best_b = q;
        }
    }
    for &q in t2 {
        let p = closest_pt_on_tri(q, t1[0], t1[1], t1[2]);
        let d2 = (p - q).len_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = p;
            best_b = q;
        }
    }
    // Edge-to-edge checks (9)
    for i in 0..3 {
        let a0 = t1[i];
        let a1 = t1[(i + 1) % 3];
        for j in 0..3 {
            let b0 = t2[j];
            let b1 = t2[(j + 1) % 3];
            let (p, q) = closest_pts_seg_seg(a0, a1, b0, b1);
            let d2 = (p - q).len_sq();
            if d2 < best_d2 {
                best_d2 = d2;
                best_a = p;
                best_b = q;
            }
        }
    }
    (best_d2, best_a, best_b)
}

fn point_inside_tris(tris: &[FastTri], p: Vec3) -> bool {
    point_inside_triangles(tris.iter().map(|t| t.v), p)
}

pub(crate) fn point_inside_triangles(tris: impl Iterator<Item = [Vec3; 3]>, p: Vec3) -> bool {
    let mut sum = 0.0;
    for [a, b, c] in tris {
        let (a, b, c) = (a - p, b - p, c - p);
        let la = a.len();
        let lb = b.len();
        let lc = c.len();
        let det = a.dot(b.cross(c));
        let denom = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        sum += 2.0 * det.atan2(denom);
    }
    (sum / (4.0 * PI)).abs() > 0.5
}

/// Whether `p` is inside the closed mesh `tris`, by counting how often a ray along +x crosses it. Only the triangles
/// whose boxes the ray's box overlaps are looked at (through `bvh`), so it costs a handful of triangles instead of the
/// winding number's atan2 per triangle of the whole mesh. The ray is shifted by a tiny irrational amount in y and z so
/// it does not run along an edge or vertex. For a closed mesh; an open one can answer differently from the winding number.
fn point_inside_by_ray(tris: &[FastTri], bvh: &SpatialBvh, p: Vec3, bounds: &Aabb) -> bool {
    let (ey, ez) = (1.137e-7 * bounds.size().len().max(1e-9), 2.713e-7 * bounds.size().len().max(1e-9));
    let (py, pz) = (p.y + ey, p.z + ez);
    let ray = Aabb { min: Vec3::new(p.x, py, pz), max: Vec3::new(bounds.max.x.max(p.x), py, pz) };
    let mut cands: Vec<u32> = Vec::new();
    bvh.query_overlap(&ray, &mut cands);
    let mut crossings = 0usize;
    for &ti in &cands {
        let [a, b, c] = tris[ti as usize].v;
        // The (y, z) projection of the triangle must contain the ray's point.
        let (d1y, d1z, d2y, d2z) = (b.y - a.y, b.z - a.z, c.y - a.y, c.z - a.z);
        let det = d1y * d2z - d1z * d2y;
        if det.abs() < 1e-18 {
            continue;
        }
        let (qy, qz) = (py - a.y, pz - a.z);
        let u = (qy * d2z - qz * d2y) / det;
        let v = (qz * d1y - qy * d1z) / det;
        if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && a.x + u * (b.x - a.x) + v * (c.x - a.x) > p.x {
            crossings += 1;
        }
    }
    crossings % 2 == 1
}

/// Compact 4-wide SIMD AABB-BVH for O(log N) closest-surface, point-distance, and overlap queries.
struct SpatialBvh(Bvh4);

impl SpatialBvh {
    fn build(tris: &[FastTri]) -> Self {
        Self(Bvh4::build(
            tris.len(),
            |i| tris[i].aabb,
            |i| tris[i].aabb.min + tris[i].aabb.max,
        ))
    }

    /// Branch-and-bound closest triangle search against `ta`, updating `best` in place.
    /// Returns `true` if exact contact (`d2 == 0.0`) is found.
    fn closest_to_tri(&self, tris_b: &[FastTri], ta: &FastTri, best: &mut (f64, Vec3, Vec3)) -> bool {
        let mut best_d2 = best.0;
        self.0.traverse_closest(&ta.aabb, &mut best_d2, false, |leaf, cur_best_d2| {
            for &bi in leaf {
                let tb = &tris_b[bi as usize];
                let lb = aabb_dist_sq(&ta.aabb, &tb.aabb);
                if lb >= *cur_best_d2 {
                    continue;
                }
                if lb == 0.0 {
                    if let Some(p) =
                        piercing_point(&ta.v, &tb.v).or_else(|| piercing_point(&tb.v, &ta.v))
                    {
                        *best = (0.0, p, p);
                        *cur_best_d2 = 0.0;
                        return true;
                    }
                }
                let cand = tri_tri_closest(&ta.v, &tb.v);
                if cand.0 < *cur_best_d2 {
                    *best = cand;
                    *cur_best_d2 = cand.0;
                    if *cur_best_d2 == 0.0 {
                        return true;
                    }
                }
            }
            false
        })
    }

    fn query_overlap(&self, q: &Aabb, out: &mut Vec<u32>) {
        self.0.query_aabb(q, 0.0, out);
    }

    /// Returns `true` if point `p` is within `<= max_d2` squared distance of any triangle in `tris`.
    fn point_within_dist_sq(&self, tris: &[FastTri], p: Vec3, max_d2: f64) -> bool {
        let pbb = Aabb { min: p, max: p };
        let mut limit = max_d2;
        self.0.traverse_closest(&pbb, &mut limit, true, |leaf, _| {
            for &ti in leaf {
                let t = &tris[ti as usize];
                if aabb_dist_sq(&pbb, &t.aabb) > max_d2 {
                    continue;
                }
                let q = closest_pt_on_tri(p, t.v[0], t.v[1], t.v[2]);
                if (p - q).len_sq() <= max_d2 {
                    return true;
                }
            }
            false
        })
    }
}

fn closest_surfaces_with_bvh(
    a: &[FastTri],
    b: &[FastTri],
    bvh_b: Option<&SpatialBvh>,
    bounds_b: &Aabb,
) -> (f64, Vec3, Vec3) {
    if a.is_empty() || b.is_empty() {
        return (f64::INFINITY, Vec3::ZERO, Vec3::ZERO);
    }
    if let Some(bvh) = bvh_b {
        // Order triangles of `a` by lower-bound distance to `bounds_b` so the tightest bound is found immediately.
        let mut order: Vec<(f64, u32)> = Vec::with_capacity(a.len());
        for (i, ta) in a.iter().enumerate() {
            order.push((aabb_dist_sq(&ta.aabb, bounds_b), i as u32));
        }
        order.sort_unstable_by(|x, y| x.0.total_cmp(&y.0));
        let mut best = (f64::INFINITY, Vec3::ZERO, Vec3::ZERO);
        for &(lb, ai) in &order {
            if lb >= best.0 {
                break;
            }
            if bvh.closest_to_tri(b, &a[ai as usize], &mut best) {
                return best;
            }
        }
        return best;
    }
    let mut best = (f64::INFINITY, Vec3::ZERO, Vec3::ZERO);
    for ta in a {
        if aabb_dist_sq(&ta.aabb, bounds_b) >= best.0 {
            continue;
        }
        for tb in b {
            let lower_bound = aabb_dist_sq(&ta.aabb, &tb.aabb);
            if lower_bound >= best.0 {
                continue;
            }
            if lower_bound == 0.0 {
                if let Some(p) = piercing_point(&ta.v, &tb.v).or_else(|| piercing_point(&tb.v, &ta.v)) {
                    return (0.0, p, p);
                }
            }
            let candidate = tri_tri_closest(&ta.v, &tb.v);
            if candidate.0 < best.0 {
                best = candidate;
                if best.0 == 0.0 {
                    return best;
                }
            }
        }
    }
    best
}

/// With disjoint surfaces, containment is constant on each connected component.
/// Sample each used component once, including smaller islands after the first.
fn has_contained_component(mesh: &PolyMesh, other: &[FastTri], bounds: &Aabb) -> bool {
    use crate::invariants::{dsu_find, dsu_union};
    let mut parents: Vec<u32> = (0..mesh.verts.len() as u32).collect();
    for face in &mesh.faces {
        for pair in face.verts.windows(2) {
            dsu_union(&mut parents, pair[0] as u32, pair[1] as u32);
        }
    }
    let mut checked = vec![false; parents.len()];
    for face in &mesh.faces {
        let Some(&vertex) = face.verts.first() else { continue };
        let id = dsu_find(&mut parents, vertex as u32) as usize;
        if !std::mem::replace(&mut checked[id], true) {
            let p = mesh.verts[vertex];
            if bounds.overlaps(&Aabb { min: p, max: p }, 0.0) && point_inside_tris(other, p) {
                return true;
            }
        }
    }
    false
}

/// Minimum surface distance with flush-contact vs. volumetric-intersection detection,
/// consistent with `classify_pair_contact` (`lint`).
pub fn clearance(a: &PolyMesh, b: &PolyMesh) -> ClearanceReport {
    clearance_prepared(a, None, b, None)
}

/// A mesh's flattened triangles and (built on first use) search tree, kept so a part measured
/// against many others is prepared once instead of once per pair. Safe to share across threads.
pub struct PreparedMesh {
    tris: Vec<FastTri>,
    bvh: std::sync::OnceLock<SpatialBvh>,
}

impl PreparedMesh {
    pub fn new(mesh: &PolyMesh) -> Self {
        Self { tris: mesh_tris(mesh), bvh: std::sync::OnceLock::new() }
    }

    fn bvh(&self) -> &SpatialBvh {
        self.bvh.get_or_init(|| SpatialBvh::build(&self.tris))
    }
}

/// [`clearance`] with optional pre-built data for either mesh (`prep_x` must come from `x`). The
/// report is identical with or without it; it only skips repeated flattening and tree building.
pub fn clearance_prepared(
    a: &PolyMesh,
    prep_a: Option<&PreparedMesh>,
    b: &PolyMesh,
    prep_b: Option<&PreparedMesh>,
) -> ClearanceReport {
    clearance_impl(a, prep_a, b, prep_b, true)
}

/// Whether the two meshes touch, overlap or lie within `tol` of each other: the same answer as
/// `r.intersecting || r.flush_contact || r.min_distance <= tol` on [`clearance_prepared`], without measuring the exact
/// distance. Only the triangles of `a` within `tol` of `b`'s box are looked at, and the search of `b`'s tree is cut off
/// at `tol`, so the many pairs that are close by box but not by surface are rejected quickly.
pub fn within_distance_prepared(a: &PolyMesh, prep_a: Option<&PreparedMesh>, b: &PolyMesh, prep_b: Option<&PreparedMesh>, tol: f64) -> bool {
    let (bba, bbb) = (a.aabb(), b.aabb());
    let tol2 = tol * tol;
    if aabb_dist_sq(&bba, &bbb) > tol2 {
        return false;
    }
    let own_a;
    let tris_a: &[FastTri] = match prep_a {
        Some(p) => &p.tris,
        None => {
            own_a = mesh_tris(a);
            &own_a
        }
    };
    let own_b;
    let tris_b: &[FastTri] = match prep_b {
        Some(p) => &p.tris,
        None => {
            own_b = mesh_tris(b);
            &own_b
        }
    };
    if tris_a.is_empty() || tris_b.is_empty() {
        return false;
    }
    let near = if tris_b.len() > 24 && tris_a.len() > 8 {
        let own_bvh;
        let bvh: &SpatialBvh = match prep_b {
            Some(p) => p.bvh(),
            None => {
                own_bvh = SpatialBvh::build(tris_b);
                &own_bvh
            }
        };
        // A hair over `tol` so a surface exactly `tol` away counts; any update to `best` is a hit.
        let bound = tol2 * (1.0 + 1e-9) + f64::MIN_POSITIVE;
        tris_a.iter().filter(|ta| aabb_dist_sq(&ta.aabb, &bbb) <= bound).any(|ta| {
            let mut best = (bound, Vec3::ZERO, Vec3::ZERO);
            bvh.closest_to_tri(tris_b, ta, &mut best);
            best.0 < bound
        })
    } else {
        closest_surfaces_with_bvh(tris_a, tris_b, None, &bbb).0 <= tol2
    };
    if near {
        return true;
    }
    // Surfaces apart, but one solid can still sit wholly inside the other (the same test `clearance` makes).
    let scale = bba.size().len().max(bbb.size().len()).max(1e-12);
    let flush_eps = 1e-4 * scale;
    let ov = |lo_a: f64, hi_a: f64, lo_b: f64, hi_b: f64| hi_a.min(hi_b) - lo_a.max(lo_b);
    let strictly = ov(bba.min.x, bba.max.x, bbb.min.x, bbb.max.x) > flush_eps && ov(bba.min.y, bba.max.y, bbb.min.y, bbb.max.y) > flush_eps && ov(bba.min.z, bba.max.z, bbb.min.z, bbb.max.z) > flush_eps;
    strictly && (has_contained_component(a, tris_b, &bbb) || has_contained_component(b, tris_a, &bba))
}

/// [`clearance_prepared`] without the check for one solid sitting wholly inside the other without their surfaces
/// meeting. That check measures winding numbers over every triangle of the other mesh, which dominates when a part
/// is slid in small steps past a big one; surfaces that touch or cross are still found. For callers (slide tests)
/// that treat interference as the design's own anyway.
pub fn clearance_prepared_surfaces(
    a: &PolyMesh,
    prep_a: Option<&PreparedMesh>,
    b: &PolyMesh,
    prep_b: Option<&PreparedMesh>,
) -> ClearanceReport {
    clearance_impl(a, prep_a, b, prep_b, false)
}

fn clearance_impl(
    a: &PolyMesh,
    prep_a: Option<&PreparedMesh>,
    b: &PolyMesh,
    prep_b: Option<&PreparedMesh>,
    check_contained: bool,
) -> ClearanceReport {
    let bba = a.aabb();
    let bbb = b.aabb();
    let own_tris_a;
    let tris_a: &[FastTri] = match prep_a {
        Some(p) => &p.tris,
        None => {
            own_tris_a = mesh_tris(a);
            &own_tris_a
        }
    };
    let own_tris_b;
    let tris_b: &[FastTri] = match prep_b {
        Some(p) => &p.tris,
        None => {
            own_tris_b = mesh_tris(b);
            &own_tris_b
        }
    };
    clearance_core(tris_a, prep_a, tris_b, prep_b, &bba, &bbb, check_contained.then_some((a, b)))
}

/// The measurement itself, on flattened triangles. `bba`/`bbb` are the parts' full boxes (they set the scale and the
/// flush-contact tolerance, so a moving part passes its whole box even when only some of its triangles are tested);
/// `contain` is the two meshes when containment (one inside the other) should be checked.
fn clearance_core(
    tris_a: &[FastTri],
    prep_a: Option<&PreparedMesh>,
    tris_b: &[FastTri],
    prep_b: Option<&PreparedMesh>,
    bba: &Aabb,
    bbb: &Aabb,
    contain: Option<(&PolyMesh, &PolyMesh)>,
) -> ClearanceReport {
    let gap = [
        (bba.min.x - bbb.max.x).max(bbb.min.x - bba.max.x),
        (bba.min.y - bbb.max.y).max(bbb.min.y - bba.max.y),
        (bba.min.z - bbb.max.z).max(bbb.min.z - bba.max.z),
    ];
    let own_bvh_b;
    let bvh_b: Option<&SpatialBvh> = if tris_b.len() > 24 && tris_a.len() > 8 {
        Some(match prep_b {
            Some(p) => p.bvh(),
            None => {
                own_bvh_b = SpatialBvh::build(tris_b);
                &own_bvh_b
            }
        })
    } else {
        None
    };
    let (d2, pa, pb) = closest_surfaces_with_bvh(tris_a, tris_b, bvh_b, bbb);
    let scale = bba.size().len().max(bbb.size().len()).max(1e-12);
    let contact_eps = 1e-12 * scale;
    let contact_eps2 = contact_eps * contact_eps;
    let ov_x = bba.max.x.min(bbb.max.x) - bba.min.x.max(bbb.min.x);
    let ov_y = bba.max.y.min(bbb.max.y) - bba.min.y.max(bbb.min.y);
    let ov_z = bba.max.z.min(bbb.max.z) - bba.min.z.max(bbb.min.z);
    let flush_eps = 1e-4 * scale;
    let aabb_strictly_overlaps = ov_x > flush_eps && ov_y > flush_eps && ov_z > flush_eps;
    let contained = contain.is_some_and(|(a, b)| d2.is_finite() && aabb_strictly_overlaps && (has_contained_component(a, tris_b, bbb) || has_contained_component(b, tris_a, bba)));
    let touching = d2 < contact_eps2;

    let (intersecting, flush_contact) = if contained {
        (true, false)
    } else if !touching {
        (false, false)
    } else if !aabb_strictly_overlaps {
        // AABBs overlap by <= 1e-4*scale along at least one axis: flush mating contact.
        (false, true)
    } else {
        let fresh_b;
        let bvh_b_ref: &SpatialBvh = match (bvh_b, prep_b) {
            (Some(t), _) => t,
            (None, Some(p)) => p.bvh(),
            (None, None) => {
                fresh_b = SpatialBvh::build(tris_b);
                &fresh_b
            }
        };
        let fresh_a;
        let bvh_a: &SpatialBvh = match prep_a {
            Some(p) => p.bvh(),
            None => {
                fresh_a = SpatialBvh::build(tris_a);
                &fresh_a
            }
        };
        if has_deep_penetration(tris_a, tris_b, bvh_a, bvh_b_ref, bba, bbb, scale, contain.is_none()) {
            (true, false)
        } else {
            (false, true)
        }
    };

    ClearanceReport {
        min_distance: if intersecting || flush_contact { 0.0 } else { d2.sqrt() },
        intersecting,
        flush_contact,
        closest_a: pa.to_array(),
        closest_b: pb.to_array(),
        aabb_gap: gap,
    }
}

/// The part of a prepared mesh that a slide can bring near another part, kept as a small reusable triangle buffer.
///
/// A slide test moves a part in many steps and measures the distance to another part at each. Copying and measuring the
/// whole part per step is what made dense scanned parts (hundreds of thousands of faces) take minutes and gigabytes;
/// only the triangles whose swept box reaches the other part's box can ever matter, and that is usually a small
/// patch. The buffer is made once and moved in place, so a step allocates nothing.
pub struct Slider {
    origin: Vec<FastTri>,
    cur: Vec<FastTri>,
    /// The whole part's box at the start pose (it sets the contact tolerances, as for a whole-mesh measurement).
    bb: Aabb,
}

impl PreparedMesh {
    /// A [`Slider`] for this mesh (box `bb`) first moved by `start` and then slid up to `sweep`, keeping the triangles
    /// whose swept box comes within a hair of `region` (the other part's box).
    pub fn slider(&self, bb: &Aabb, start: Vec3, sweep: Vec3, region: &Aabb) -> Slider {
        // Wider than the contact tolerances of the exact test, so no triangle that could touch is dropped.
        let pad = 1e-3 * (bb.size().len().max(region.size().len())).max(1e-9);
        let zone = Aabb { min: region.min - Vec3::splat(pad), max: region.max + Vec3::splat(pad) };
        let mut origin = Vec::new();
        for t in &self.tris {
            let lo = t.aabb.min + start;
            let hi = t.aabb.max + start;
            let (end_lo, end_hi) = (lo + sweep, hi + sweep);
            let swept = Aabb { min: lo.min(end_lo), max: hi.max(end_hi) };
            if swept.overlaps(&zone, 0.0) {
                origin.push(FastTri { v: [t.v[0] + start, t.v[1] + start, t.v[2] + start], aabb: Aabb { min: lo, max: hi } });
            }
        }
        let cur = origin.clone();
        Slider { origin, cur, bb: Aabb { min: bb.min + start, max: bb.max + start } }
    }
}

impl Slider {
    /// Triangles kept.
    pub fn len(&self) -> usize {
        self.origin.len()
    }

    pub fn is_empty(&self) -> bool {
        self.origin.is_empty()
    }

    /// The measurement between the slider moved by `offset` (from its start pose) and `still` (whose box is `still_bb`).
    pub fn clearance_at(&mut self, offset: Vec3, still: &PreparedMesh, still_bb: &Aabb) -> ClearanceReport {
        for (c, o) in self.cur.iter_mut().zip(&self.origin) {
            c.v = [o.v[0] + offset, o.v[1] + offset, o.v[2] + offset];
            c.aabb = Aabb { min: o.aabb.min + offset, max: o.aabb.max + offset };
        }
        let bb = Aabb { min: self.bb.min + offset, max: self.bb.max + offset };
        clearance_core(&self.cur, None, &still.tris, Some(still), &bb, still_bb, None)
    }
}

/// One place where two parts come closer than a limit: the closest pair of points in the patch.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NearMissPatch {
    pub distance: f64,
    pub closest_a: [f64; 3],
    pub closest_b: [f64; 3],
    /// How many triangle queries (from either part) landed in this patch; a rough size.
    pub tris: usize,
    /// Diagonal of the box around the patch's points on `a`: how far the patch stretches.
    pub extent_mm: f64,
}

/// Every separate place two meshes come closer than `limit`, not just the single closest point.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct NearMissReport {
    /// All patches found; `patches` holds only the closest `max_patches` of them.
    pub total: usize,
    /// Closest first.
    pub patches: Vec<NearMissPatch>,
}

/// Settings for [`near_miss_patches`].
#[derive(Debug, Clone, Copy)]
pub struct NearMissOptions {
    /// Distances below this count as a near miss.
    pub limit: f64,
    /// Grid cell size for grouping points on `a`: points in the same or touching cells share a
    /// patch, so separate patches are roughly more than this far apart.
    pub merge_radius: f64,
    /// Patches kept in the report (the closest ones); the total is still counted.
    pub max_patches: usize,
}

/// Finds the separate near-miss patches between `a` and `b`: for each triangle of either mesh
/// the closest point on the other mesh is taken when it is closer than `limit`, and those points
/// are grouped into patches: points on `a` in the same or touching cells of a `merge_radius`
/// grid share a patch. `skip` drops points on `a` (the first mesh) the caller does not
/// want counted (for example inside an exempt region). One closest point per triangle means a
/// coarse triangle running along a long gap yields one point, so patch sizes are approximate;
/// the patch count and the closest point of each patch are what to rely on.
pub fn near_miss_patches(
    a: (&PolyMesh, Option<&PreparedMesh>),
    b: (&PolyMesh, Option<&PreparedMesh>),
    opts: &NearMissOptions,
    skip: Option<&dyn Fn(Vec3) -> bool>,
) -> NearMissReport {
    let NearMissOptions { limit, merge_radius, max_patches } = *opts;
    if !(limit > 0.0 && limit.is_finite()) {
        return NearMissReport::default();
    }
    // Prepared parts bring their triangles and tree; otherwise build them here.
    let own_a = a.1.is_none().then(|| PreparedMesh::new(a.0));
    let own_b = b.1.is_none().then(|| PreparedMesh::new(b.0));
    let (pa_, pb_) = (a.1.or(own_a.as_ref()).expect("prepared"), b.1.or(own_b.as_ref()).expect("prepared"));
    let (tris_a, tris_b) = (&pa_.tris[..], &pb_.tris[..]);
    let bvh_a = (tris_a.len() > 24).then(|| pa_.bvh());
    let bvh_b = (tris_b.len() > 24).then(|| pb_.bvh());
    let (bba, bbb) = (a.0.aabb(), b.0.aabb());
    let l2 = limit * limit;

    // (distance, point on a, point on b)
    let mut cands: Vec<(f64, Vec3, Vec3)> = Vec::new();
    let mut collect = |src: &[FastTri], dst: &[FastTri], dst_bvh: Option<&SpatialBvh>, dst_bb: &Aabb, swap: bool| {
        for t in src {
            if aabb_dist_sq(&t.aabb, dst_bb) >= l2 {
                continue;
            }
            let mut best = (l2, Vec3::ZERO, Vec3::ZERO);
            match dst_bvh {
                Some(bvh) => {
                    bvh.closest_to_tri(dst, t, &mut best);
                }
                None => {
                    for u in dst {
                        let lb = aabb_dist_sq(&t.aabb, &u.aabb);
                        if lb >= best.0 {
                            continue;
                        }
                        // Crossing triangles are at distance 0 although no vertex or edge
                        // is: the closest-point routine alone would miss them.
                        if lb == 0.0 {
                            if let Some(p) = piercing_point(&t.v, &u.v).or_else(|| piercing_point(&u.v, &t.v)) {
                                best = (0.0, p, p);
                                break;
                            }
                        }
                        let c = tri_tri_closest(&t.v, &u.v);
                        if c.0 < best.0 {
                            best = c;
                        }
                    }
                }
            }
            if best.0 < l2 {
                let (pa, pb) = if swap { (best.2, best.1) } else { (best.1, best.2) };
                if skip.is_none_or(|f| !f(pa)) {
                    cands.push((best.0.sqrt(), pa, pb));
                }
            }
        }
    };
    collect(tris_a, tris_b, bvh_b, &bbb, false);
    collect(tris_b, tris_a, bvh_a, &bba, true);

    // Group by occupied grid cells of side `merge_radius` on the points on `a`: candidates in
    // the same or touching cells are one patch. Linear in the candidate count (a flush contact
    // can give tens of thousands), and a continuous gap, or a flat face whose candidates sit at
    // its corners, is one patch however large.
    let cell = merge_radius.max(1e-9);
    let key = |p: Vec3| ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64, (p.z / cell).floor() as i64);
    let mut cell_id: std::collections::HashMap<(i64, i64, i64), u32> = std::collections::HashMap::new();
    let mut cell_keys: Vec<(i64, i64, i64)> = Vec::new();
    let cand_cell: Vec<u32> = cands
        .iter()
        .map(|c| {
            let k = key(c.1);
            *cell_id.entry(k).or_insert_with(|| {
                cell_keys.push(k);
                cell_keys.len() as u32 - 1
            })
        })
        .collect();
    let mut parent: Vec<u32> = (0..cell_keys.len() as u32).collect();
    for (ci, &(kx, ky, kz)) in cell_keys.iter().enumerate() {
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(&cj) = cell_id.get(&(kx + dx, ky + dy, kz + dz)) {
                        crate::invariants::dsu_union(&mut parent, ci as u32, cj);
                    }
                }
            }
        }
    }
    // root -> (closest candidate index, count, bbox of the points on `a`)
    let mut groups: std::collections::HashMap<u32, (usize, usize, Aabb)> = std::collections::HashMap::new();
    for (i, &ci) in cand_cell.iter().enumerate() {
        let root = crate::invariants::dsu_find(&mut parent, ci);
        let g = groups.entry(root).or_insert_with(|| (i, 0, Aabb::empty()));
        if cands[i].0 < cands[g.0].0 {
            g.0 = i;
        }
        g.1 += 1;
        g.2.include(cands[i].1);
    }
    let mut patches: Vec<NearMissPatch> = groups
        .into_values()
        .map(|(best, count, bb)| NearMissPatch {
            distance: cands[best].0,
            closest_a: cands[best].1.to_array(),
            closest_b: cands[best].2.to_array(),
            tris: count,
            extent_mm: (bb.max - bb.min).len(),
        })
        .collect();
    // Closest first; ties by position so the order never depends on hashing.
    patches.sort_by(|x, y| {
        x.distance
            .total_cmp(&y.distance)
            .then_with(|| x.closest_a.partial_cmp(&y.closest_a).unwrap_or(std::cmp::Ordering::Equal))
    });
    NearMissReport { total: patches.len(), patches: patches.into_iter().take(max_patches).collect() }
}

/// Closest surface pair found by `region_split_distance` on one side of the region.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SplitDistance {
    pub distance: f64,
    pub closest_a: [f64; 3],
    pub closest_b: [f64; 3],
}

/// Distances from `a` to `b`, split by whether each triangle of `a` lies in a region.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionSplitReport {
    pub inside_tris: usize,
    pub outside_tris: usize,
    /// `None` when no triangle of `a` is inside the region (or `b` is empty).
    pub inside: Option<SplitDistance>,
    /// `None` when every triangle of `a` is inside the region (or `b` is empty).
    pub outside: Option<SplitDistance>,
}

/// How a triangle of `a` is judged inside a region (points with a radius).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RegionRule {
    /// Its centroid is in the region. Cheap, but a coarse triangle that reaches into the region
    /// from outside is judged outside, and one that mostly lies in it can be judged outside too.
    #[default]
    Centroid,
    /// Any corner is in the region: a triangle touching the region at all is inside. Lenient, so
    /// an exemption can cover a little more than the region.
    AnyVertex,
    /// All three corners are in the region: only triangles wholly in it are inside. Strict, so
    /// the normal limit applies to anything that sticks out.
    AllVertices,
    /// At least half of the triangle's area is in the region (estimated from 16 sample points).
    /// Independent of how coarsely the surface is triangulated.
    Coverage,
}

/// Samples of a triangle for the coverage rule: centroids of its 4x4 sub-triangles.
fn coverage_samples(t: &[Vec3; 3]) -> [Vec3; 16] {
    let n = 4.0;
    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
    let mut out = [t[0]; 16];
    let mut k = 0;
    for i in 0..4 {
        for j in 0..(4 - i) {
            let (u, w) = ((i as f64 + 1.0 / 3.0) / n, (j as f64 + 1.0 / 3.0) / n);
            out[k] = t[0] + e1 * u + e2 * w;
            k += 1;
            if j < 3 - i {
                let (u, w) = ((i as f64 + 2.0 / 3.0) / n, (j as f64 + 2.0 / 3.0) / n);
                out[k] = t[0] + e1 * u + e2 * w;
                k += 1;
            }
        }
    }
    debug_assert_eq!(k, 16);
    out
}

/// Minimum surface distance from `a` to `b`, split by region. A triangle of `a` is inside the
/// region (a `radius` ball around any of `points`) as `rule` says; `b` is never split, so a
/// coarse triangle of `b` running under the region still counts against the inside set.
///
/// Distance only: the halves of `a` are open surfaces, so this does no containment or penetration
/// test. Take the intersecting verdict from `clearance` on the whole pair.
pub fn region_split_distance(
    a: &PolyMesh,
    b: &PolyMesh,
    points: &[Vec3],
    radius: f64,
    rule: RegionRule,
) -> RegionSplitReport {
    let tris_a = mesh_tris(a);
    let tris_b = mesh_tris(b);
    // Hash grid with cell = radius: a point within `radius` sits in one of the 27 neighbouring cells.
    let cell = radius.max(1e-12);
    let key = |p: Vec3| {
        (
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        )
    };
    let mut grid: std::collections::HashMap<(i64, i64, i64), Vec<Vec3>> = std::collections::HashMap::new();
    for &p in points {
        grid.entry(key(p)).or_default().push(p);
    }
    let r2 = radius * radius;
    let in_region = |c: Vec3| {
        let (kx, ky, kz) = key(c);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ps) = grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        if ps.iter().any(|&p| (p - c).len_sq() <= r2) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    };
    let (inside, outside): (Vec<FastTri>, Vec<FastTri>) = tris_a.into_iter().partition(|t| match rule {
        RegionRule::Centroid => in_region((t.v[0] + t.v[1] + t.v[2]) * (1.0 / 3.0)),
        RegionRule::AnyVertex => t.v.iter().any(|&p| in_region(p)),
        RegionRule::AllVertices => t.v.iter().all(|&p| in_region(p)),
        RegionRule::Coverage => coverage_samples(&t.v).iter().filter(|&&p| in_region(p)).count() >= 8,
    });
    let bbb = b.aabb();
    let bvh_b = if tris_b.len() > 24 {
        Some(SpatialBvh::build(&tris_b))
    } else {
        None
    };
    let measure = |set: &[FastTri]| {
        let (d2, pa, pb) = closest_surfaces_with_bvh(set, &tris_b, bvh_b.as_ref(), &bbb);
        d2.is_finite().then(|| SplitDistance {
            distance: d2.sqrt(),
            closest_a: pa.to_array(),
            closest_b: pb.to_array(),
        })
    };
    RegionSplitReport {
        inside_tris: inside.len(),
        outside_tris: outside.len(),
        inside: measure(&inside),
        outside: measure(&outside),
    }
}

/// Pairwise assembly contact classification for Layer A deterministic critique.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ContactKind {
    Intersecting,
    FlushContact,
    NearGap,
    Disjoint,
}

impl ContactKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Intersecting => "INTERSECTING",
            Self::FlushContact => "CONTACT",
            Self::NearGap => "NEAR_GAP",
            Self::Disjoint => "DISJOINT",
        }
    }
}

/// Pairwise contact entry between two named parts in a scene.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartContact {
    pub a: String,
    pub b: String,
    pub kind: ContactKind,
    pub min_distance: f64,
}

/// Returns an inward-side witness point along an edge of `edges` if that edge strictly pierces
/// the interior of `face` (rejecting coplanar or boundary-edge grazes such as a flush pin in a bore).
fn strict_piercing_witness(edges: &[Vec3; 3], face: &[Vec3; 3], eps: f64, nudge: f64) -> Option<Vec3> {
    let normal = (face[1] - face[0]).cross(face[2] - face[0]);
    let nlen = normal.len();
    if nlen < 1e-14 {
        return None;
    }
    let n_hat = normal * (1.0 / nlen);
    let heights = edges.map(|p| (p - face[0]).dot(n_hat));
    for i in 0..3 {
        let j = (i + 1) % 3;
        let (a, b) = (heights[i], heights[j]);
        if a.min(b) > -eps || a.max(b) < eps {
            continue;
        }
        let p = edges[i].lerp(edges[j], a / (a - b));
        let strictly_inside = (0..3).all(|k| {
            let e = face[(k + 1) % 3] - face[k];
            let elen = e.len();
            elen > 1e-14 && e.cross(p - face[k]).dot(n_hat) > eps * elen
        });
        if strictly_inside {
            // Step from `p` along the piercing segment into the inward (-n_hat) half-space of `face`.
            let inward_end = if a < 0.0 { edges[i] } else { edges[j] };
            let dir = inward_end - p;
            let dlen = dir.len();
            if dlen > 1e-12 {
                let step = nudge.min(0.5 * dlen);
                return Some(p + dir * (step / dlen));
            }
        }
    }
    None
}

#[expect(clippy::too_many_arguments, reason = "the two meshes' triangles, trees and boxes plus the scale and mode: a struct would only rename them")]
fn has_deep_penetration(
    tris_a: &[FastTri],
    tris_b: &[FastTri],
    bvh_a: &SpatialBvh,
    bvh_b: &SpatialBvh,
    bba: &Aabb,
    bbb: &Aabb,
    scale: f64,
    fast_inside: bool,
) -> bool {
    let eps = (1e-4 * scale).max(1e-9);
    let nudge = (2e-4 * scale).max(1e-7);
    let min_clear_sq = (eps * 0.25) * (eps * 0.25);
    let is_strictly_inside = |p: Vec3, dst: &[FastTri], dst_bvh: &SpatialBvh, dst_bb: &Aabb| -> bool {
        if !dst_bb.overlaps(&Aabb { min: p, max: p }, 0.0) {
            return false;
        }
        // On or next to the surface it is not strictly inside, whatever the winding number says: the tree answers that
        // quickly, and the winding number (an atan2 per triangle of the whole mesh) is only worth computing for a point
        // away from the surface.
        if dst_bvh.point_within_dist_sq(dst, p, min_clear_sq) {
            return false;
        }
        if fast_inside {
            point_inside_by_ray(dst, dst_bvh, p, dst_bb)
        } else {
            point_inside_tris(dst, p)
        }
    };

    // 1. BVH-accelerated overlap: only test triangle pairs whose AABBs actually touch.
    let mut cands: Vec<u32> = Vec::with_capacity(32);
    for ta in tris_a {
        if aabb_dist_sq(&ta.aabb, bbb) > 0.0 {
            continue;
        }
        bvh_b.query_overlap(&ta.aabb, &mut cands);
        for &bi in &cands {
            let tb = &tris_b[bi as usize];
            if aabb_dist_sq(&ta.aabb, &tb.aabb) > 0.0 {
                continue;
            }
            if let Some(q) = strict_piercing_witness(&ta.v, &tb.v, eps, nudge) {
                if is_strictly_inside(q, tris_b, bvh_b, bbb) {
                    return true;
                }
            }
            if let Some(q) = strict_piercing_witness(&tb.v, &ta.v, eps, nudge) {
                if is_strictly_inside(q, tris_a, bvh_a, bba) {
                    return true;
                }
            }
        }
    }
    // 2. Check whether any inward-nudged face centroid of A is strictly inside B (catches full containment).
    let check_centroids = |src: &[FastTri], dst: &[FastTri], dst_bvh: &SpatialBvh, dst_bb: &Aabb| -> bool {
        for t in src {
            if aabb_dist_sq(&t.aabb, dst_bb) > 0.0 {
                continue;
            }
            let c = (t.v[0] + t.v[1] + t.v[2]) * (1.0 / 3.0);
            let n = (t.v[1] - t.v[0]).cross(t.v[2] - t.v[0]);
            let nl = n.len();
            if nl < 1e-14 {
                continue;
            }
            let p_in = c - n * (nudge / nl);
            if is_strictly_inside(p_in, dst, dst_bvh, dst_bb) {
                return true;
            }
        }
        false
    };
    check_centroids(tris_a, tris_b, bvh_b, bbb) || check_centroids(tris_b, tris_a, bvh_a, bba)
}

/// Classify pairwise contact between `a` and `b` using scale-invariant grazing ratio
/// (`0 < min_dist < grazing_ratio * pair_diag`, or an absolute `abs_tolerance` in model units)
/// and deep-penetration vs flush-contact disambiguation.
pub fn classify_contact(
    a: &PolyMesh,
    b: &PolyMesh,
    grazing_ratio: f64,
    abs_tolerance: Option<f64>,
) -> (ContactKind, f64) {
    let bba = a.aabb();
    let bbb = b.aabb();
    if !bba.is_valid() || !bbb.is_valid() {
        return (ContactKind::Disjoint, f64::INFINITY);
    }
    let mut union_bb = bba;
    union_bb.include(bbb.min);
    union_bb.include(bbb.max);
    let scale = union_bb.size().len().max(1e-9);
    let grazing_max = abs_tolerance.map_or(grazing_ratio * scale, |t| t.max(1e-12));

    // Fast AABB lower bound reject
    let bb_d2 = aabb_dist_sq(&bba, &bbb);
    if bb_d2 > grazing_max * grazing_max {
        return (ContactKind::Disjoint, bb_d2.sqrt());
    }

    // Build triangles and BVH once and reuse across clearance + deep-penetration checks
    let tris_a = mesh_tris(a);
    let tris_b = mesh_tris(b);
    let bvh_b = if tris_b.len() > 24 && tris_a.len() > 8 {
        Some(SpatialBvh::build(&tris_b))
    } else {
        None
    };
    let (d2, _, _) = closest_surfaces_with_bvh(&tris_a, &tris_b, bvh_b.as_ref(), &bbb);
    let cscale = bba.size().len().max(bbb.size().len()).max(1e-12);
    let contact_eps = (1e-5 * cscale).min(1e-5);
    let intersecting = d2 < contact_eps * contact_eps
        || (d2.is_finite()
            && bba.overlaps(&bbb, 0.0)
            && (has_contained_component(a, &tris_b, &bbb) || has_contained_component(b, &tris_a, &bba)));

    if !intersecting {
        let min_dist = d2.sqrt();
        if min_dist > 0.0 && min_dist < grazing_max {
            return (ContactKind::NearGap, min_dist);
        }
        return (ContactKind::Disjoint, min_dist);
    }

    // Disambiguate flush mating contact vs volumetric interpenetration:
    // if AABBs overlap by <= 1e-4*scale along any axis, the parts only touch along a plane.
    let ov_x = bba.max.x.min(bbb.max.x) - bba.min.x.max(bbb.min.x);
    let ov_y = bba.max.y.min(bbb.max.y) - bba.min.y.max(bbb.min.y);
    let ov_z = bba.max.z.min(bbb.max.z) - bba.min.z.max(bbb.min.z);
    let flush_eps = 1e-4 * scale;
    if ov_x <= flush_eps || ov_y <= flush_eps || ov_z <= flush_eps {
        return (ContactKind::FlushContact, 0.0);
    }

    let bvh_b_ref = bvh_b.unwrap_or_else(|| SpatialBvh::build(&tris_b));
    let bvh_a = SpatialBvh::build(&tris_a);
    if has_deep_penetration(&tris_a, &tris_b, &bvh_a, &bvh_b_ref, &bba, &bbb, scale, false) {
        (ContactKind::Intersecting, 0.0)
    } else {
        (ContactKind::FlushContact, 0.0)
    }
}

/// Exact 2D horizontal cross-section query at elevation `Z = z`.
pub fn section_z(mesh: &PolyMesh, z: f64) -> SectionReport {
    // Use exact half-open [z, +inf) vertex classification so horizontal faces at exact z
    // do not double-count cross-section edges.
    let mesh_bb = mesh.aabb();
    let mesh_scale = if mesh_bb.is_valid() {
        (mesh_bb.max.x - mesh_bb.min.x)
            .hypot(mesh_bb.max.y - mesh_bb.min.y)
            .max(1e-12)
    } else {
        1.0
    };
    let min_seg_len = (mesh_scale * 1e-9).max(f64::EPSILON * 1e3);
    let mut segs: Vec<((f64, f64), (f64, f64))> = Vec::new();
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for fi in 0..mesh.faces.len() {
        for [ia, ib, ic] in mesh.triangulate_face(fi) {
            let v = [mesh.verts[ia], mesh.verts[ib], mesh.verts[ic]];
            let d = [v[0].z - z, v[1].z - z, v[2].z - z];
            // Strictly above (>= 0) vs strictly below (< 0)
            let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0];
            let cnt = above.iter().filter(|&&b| b).count();
            if cnt == 0 || cnt == 3 {
                continue;
            }
            let mut pts: [(f64, f64); 2] = [(0.0, 0.0); 2];
            let mut k = 0;
            for i in 0..3 {
                let j = (i + 1) % 3;
                if above[i] != above[j] {
                    let t = d[i] / (d[i] - d[j]);
                    let p = v[i].lerp(v[j], t);
                    if k < 2 {
                        pts[k] = (p.x, p.y);
                        k += 1;
                    }
                }
            }
            if k == 2 {
                let len = (pts[1].0 - pts[0].0).hypot(pts[1].1 - pts[0].1);
                if len > min_seg_len {
                    // Orient segment so interior of solid is to the LEFT (CCW outer, CW hole)
                    let n = (v[1] - v[0]).cross(v[2] - v[0]);
                    let seg_dx = pts[1].0 - pts[0].0;
                    let seg_dy = pts[1].1 - pts[0].1;
                    // Outward 2D normal of CCW segment (dx, dy) is (dy, -dx)
                    let oriented = if seg_dy * n.x - seg_dx * n.y >= 0.0 {
                        (pts[0], pts[1])
                    } else {
                        (pts[1], pts[0])
                    };
                    for &(x, y) in &[oriented.0, oriented.1] {
                        min_x = min_x.min(x);
                        min_y = min_y.min(y);
                        max_x = max_x.max(x);
                        max_y = max_y.max(y);
                    }
                    segs.push(oriented);
                }
            }
        }
    }

    if segs.is_empty() {
        return SectionReport {
            z,
            area: 0.0,
            perimeter: 0.0,
            loops: 0,
            bbox_min: [0.0, 0.0],
            bbox_max: [0.0, 0.0],
            size: [0.0, 0.0],
        };
    }

    let mut area2 = 0.0f64;
    let mut perimeter = 0.0f64;
    for &(a, b) in &segs {
        area2 += a.0 * b.1 - b.0 * a.1;
        perimeter += (b.0 - a.0).hypot(b.1 - a.1);
    }

    // Count connected closed loops via endpoint adjacency
    let diag = (max_x - min_x).hypot(max_y - min_y).max(mesh_scale);
    let min_len = segs
        .iter()
        .map(|&(a, b)| (b.0 - a.0).hypot(b.1 - a.1))
        .fold(f64::INFINITY, f64::min);
    let close_tol = (diag * 1e-5).min(min_len * 0.25).max(diag * 1e-9);
    let tol2 = close_tol * close_tol;
    let match_tol = (diag * 1e-4).max(close_tol * 4.0);
    let match_tol2 = match_tol * match_tol;

    let mut used = vec![false; segs.len()];
    let mut loops = 0usize;
    for start in 0..segs.len() {
        if used[start] {
            continue;
        }
        loops += 1;
        used[start] = true;
        let mut cur = segs[start].1;
        let origin = segs[start].0;
        let mut steps = 1usize;
        for _ in 0..segs.len() {
            if steps >= 2 && (cur.0 - origin.0).powi(2) + (cur.1 - origin.1).powi(2) < tol2 {
                break;
            }
            let mut next_idx = None;
            let mut best_d2 = match_tol2;
            for j in 0..segs.len() {
                if used[j] {
                    continue;
                }
                let d2 = (segs[j].0 .0 - cur.0).powi(2) + (segs[j].0 .1 - cur.1).powi(2);
                if d2 < best_d2 {
                    best_d2 = d2;
                    next_idx = Some(j);
                }
            }
            if let Some(ni) = next_idx {
                used[ni] = true;
                cur = segs[ni].1;
                steps += 1;
            } else {
                break;
            }
        }
    }

    SectionReport {
        z,
        area: 0.5 * area2.abs(),
        perimeter,
        loops,
        bbox_min: [min_x, min_y],
        bbox_max: [max_x, max_y],
        size: [max_x - min_x, max_y - min_y],
    }
}

/// Align `mesh`'s `min`, `center`, or `max` coordinate along `axis` ('x'|'y'|'z') to `target`.
pub fn align_mesh(mesh: &mut PolyMesh, axis: char, mode: &str, target: f64) -> Result<(), String> {
    let bb = mesh.aabb();
    if !bb.is_valid() {
        return Ok(());
    }
    let (mn, mx) = match axis.to_ascii_lowercase() {
        'x' => (bb.min.x, bb.max.x),
        'y' => (bb.min.y, bb.max.y),
        'z' => (bb.min.z, bb.max.z),
        _ => return Err(format!("invalid align axis '{axis}' (use x, y, z)")),
    };
    let cur = match mode.to_lowercase().as_str() {
        "min" | "bottom" | "left" | "front" | "lo" => mn,
        "max" | "top" | "right" | "back" | "hi" => mx,
        "center" | "mid" | "middle" => 0.5 * (mn + mx),
        _ => return Err(format!("invalid align mode '{mode}' (use min, center, max)")),
    };
    let delta = target - cur;
    match axis.to_ascii_lowercase() {
        'x' => mesh.translate(Vec3::new(delta, 0.0, 0.0)),
        'y' => mesh.translate(Vec3::new(0.0, delta, 0.0)),
        _ => mesh.translate(Vec3::new(0.0, 0.0, delta)),
    }
    Ok(())
}

/// Place `mesh` directly on top of `base` (`mesh.min.z = base.max.z + gap`).
pub fn place_on_mesh(mesh: &mut PolyMesh, base: &PolyMesh, gap: f64) {
    let bb_base = base.aabb();
    let bb_m = mesh.aabb();
    if bb_base.is_valid() && bb_m.is_valid() {
        mesh.translate(Vec3::new(0.0, 0.0, (bb_base.max.z + gap) - bb_m.min.z));
    }
}

#[cfg(test)]
mod prepared_tests {
    use super::*;
    use crate::primitives::make_sphere;

    fn report_json(r: &ClearanceReport) -> String {
        serde_json::to_string(r).unwrap()
    }

    #[test]
    fn prepared_clearance_matches_plain_clearance() {
        let big = make_sphere(10.0, 24, 16, 1);
        let small = make_sphere(3.0, 12, 8, 2);
        // Apart, touching, overlapping and nested, each with either side prepared or both.
        for dx in [30.0, 13.0, 9.0, 0.0] {
            let mut other = small.clone();
            other.translate(Vec3::new(dx, 0.0, 0.0));
            let plain = report_json(&clearance(&big, &other));
            let (pb, po) = (PreparedMesh::new(&big), PreparedMesh::new(&other));
            for (pa, pbm) in [(Some(&pb), Some(&po)), (Some(&pb), None), (None, Some(&po))] {
                assert_eq!(plain, report_json(&clearance_prepared(&big, pa, &other, pbm)), "dx={dx}");
            }
            let flipped = report_json(&clearance(&other, &big));
            assert_eq!(flipped, report_json(&clearance_prepared(&other, Some(&po), &big, Some(&pb))), "flipped dx={dx}");
        }
    }

    #[test]
    fn near_miss_patches_counts_separate_places_not_just_the_closest() {
        use crate::primitives::make_box;
        // A long plate with three blocks above it: two 0.3 mm and 0.5 mm from it, far apart,
        // and one 5 mm away. A single closest-point report would show only the 0.3 mm one.
        let mut plate = make_box(100.0, 20.0, 2.0, 1);
        plate.translate(Vec3::new(50.0, 0.0, 0.0));
        let mut blocks = PolyMesh::new();
        for (x, gap) in [(10.0, 0.3), (50.0, 0.5), (90.0, 5.0)] {
            let mut b = make_box(6.0, 6.0, 4.0, 2);
            b.translate(Vec3::new(x, 0.0, 1.0 + gap + 2.0));
            blocks.append_mesh(&b);
        }
        let opts = NearMissOptions { limit: 0.75, merge_radius: 8.0, max_patches: 10 };
        let rep = near_miss_patches((&plate, None), (&blocks, None), &opts, None);
        assert_eq!(rep.total, 2, "{rep:?}");
        assert!((rep.patches[0].distance - 0.3).abs() < 1e-6);
        assert!((rep.patches[1].distance - 0.5).abs() < 1e-6);
        assert!(rep.patches[0].closest_a[0] < 20.0 && rep.patches[1].closest_a[0] > 40.0);
        // Same answer with prepared parts and with the roles swapped (points stay on the first mesh).
        let (pp, pbk) = (PreparedMesh::new(&plate), PreparedMesh::new(&blocks));
        let prepared = near_miss_patches((&plate, Some(&pp)), (&blocks, Some(&pbk)), &opts, None);
        assert_eq!(prepared.total, 2);
        let swapped = near_miss_patches((&blocks, None), (&plate, None), &opts, None);
        assert_eq!(swapped.total, 2);
        // A skip filter drops points on the first mesh (e.g. an exempt region around x=10).
        let skip = |p: Vec3| (p.x - 10.0).abs() < 5.0;
        let skipped = near_miss_patches((&plate, None), (&blocks, None), &opts, Some(&skip));
        assert_eq!(skipped.total, 1);
        assert!((skipped.patches[0].distance - 0.5).abs() < 1e-6);
        // The cap limits the list, not the count.
        let capped = near_miss_patches((&plate, None), (&blocks, None), &NearMissOptions { max_patches: 1, ..opts }, None);
        assert_eq!((capped.total, capped.patches.len()), (2, 1));
        // Nothing under a tight limit.
        let none = near_miss_patches((&plate, None), (&blocks, None), &NearMissOptions { limit: 0.1, ..opts }, None);
        assert_eq!(none.total, 0);
    }

    #[test]
    fn region_rules_judge_coarse_triangles_differently() {
        use crate::primitives::make_box;
        // One 40x40 plate: its top is two big triangles (a coarse triangulation).
        let plate = make_box(40.0, 40.0, 2.0, 1);
        let far = make_box(1.0, 1.0, 1.0, 2); // only here so `b` is not empty
        let split = |pts: &[Vec3], r: f64, rule| {
            let rep = region_split_distance(&plate, &far, pts, r, rule);
            (rep.inside_tris, rep.outside_tris)
        };
        let total = split(&[Vec3::new(1e6, 0.0, 0.0)], 1.0, RegionRule::Centroid).1;
        // A small region on the plate's corner touches big triangles without covering them.
        let corner = [Vec3::new(20.0, 20.0, 1.0)];
        assert_eq!(split(&corner, 3.0, RegionRule::Centroid).0, 0);
        assert!(split(&corner, 3.0, RegionRule::AnyVertex).0 >= 1);
        assert_eq!(split(&corner, 3.0, RegionRule::AllVertices).0, 0);
        assert_eq!(split(&corner, 3.0, RegionRule::Coverage).0, 0);
        // A region around the centre covers triangles whose centroids and corners disagree.
        let centre = [Vec3::new(0.0, 0.0, 1.0)];
        let big = 40.0;
        assert_eq!(split(&centre, big, RegionRule::Coverage).0, total);
        assert_eq!(split(&centre, big, RegionRule::AllVertices).0, total);
        assert_eq!(split(&centre, 1.0, RegionRule::AnyVertex).0, 0);
        // Counts always add up to every triangle.
        for rule in [RegionRule::Centroid, RegionRule::AnyVertex, RegionRule::AllVertices, RegionRule::Coverage] {
            let (i, o) = split(&corner, 10.0, rule);
            assert_eq!(i + o, mesh_tris(&plate).len(), "{rule:?}");
        }
        // 16 samples all lie inside their triangle.
        let t = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
        let samples = coverage_samples(&t);
        assert!(samples.iter().all(|p| p.x >= 0.0 && p.y >= 0.0 && p.x + p.y <= 4.0));
    }

    #[test]
    fn near_miss_patches_finds_crossing_surfaces_as_overlap_places() {
        use crate::primitives::make_box;
        // Two posts pushed through a plate, far apart: the surfaces cross in two places. Small
        // meshes take the linear path, and a larger plate takes the tree path; both must agree.
        let mut plate = make_box(100.0, 20.0, 2.0, 1);
        plate.translate(Vec3::new(50.0, 0.0, 0.0));
        let mut posts = make_box(6.0, 6.0, 10.0, 2);
        posts.translate(Vec3::new(10.0, 0.0, 0.0));
        let mut p2 = make_box(6.0, 6.0, 10.0, 3);
        p2.translate(Vec3::new(90.0, 0.0, 0.0));
        posts.append_mesh(&p2);
        let opts = NearMissOptions { limit: 1e-6, merge_radius: 5.0, max_patches: 10 };
        let rep = near_miss_patches((&plate, None), (&posts, None), &opts, None);
        assert_eq!(rep.total, 2, "{rep:?}");
        assert!(rep.patches.iter().all(|p| p.distance < 1e-3));
        // Same with a plate of ten slabs (over 24 triangles, so the tree path runs).
        let mut big = PolyMesh::new();
        for k in 0..10 {
            let mut slab = make_box(10.0, 20.0, 2.0, 4);
            slab.translate(Vec3::new(5.0 + 10.0 * k as f64, 0.0, 0.0));
            big.append_mesh(&slab);
        }
        let rep2 = near_miss_patches((&big, None), (&posts, None), &opts, None);
        assert_eq!(rep2.total, 2, "{rep2:?}");
        // Clear of each other: nothing found.
        let mut away = posts.clone();
        away.translate(Vec3::new(0.0, 50.0, 0.0));
        assert_eq!(near_miss_patches((&plate, None), (&away, None), &opts, None).total, 0);
    }
}
