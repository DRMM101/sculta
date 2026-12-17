//! Convex hull of a point set (quickhull), returned as a closed, outward-wound triangle mesh.
//!
//! `hull(a, b, ...)` in the language joins parts into the smallest convex solid that holds them,
//! e.g. a capsule from two spheres or a tapered block from two plates.

use crate::math::Vec3;
use crate::mesh::PolyMesh;
use smallvec::smallvec;
use std::collections::{HashMap, HashSet};

struct HullFace {
    v: [usize; 3],
    normal: Vec3,
    offset: f64,
    /// Points outside this face that are not yet inside the hull.
    outside: Vec<usize>,
    alive: bool,
}

fn make_face(pts: &[Vec3], a: usize, b: usize, c: usize) -> HullFace {
    let n = (pts[b] - pts[a]).cross(pts[c] - pts[a]);
    let len = n.len();
    let normal = if len > 0.0 { n * (1.0 / len) } else { Vec3::ZERO };
    HullFace { v: [a, b, c], normal, offset: normal.dot(pts[a]), outside: Vec::new(), alive: true }
}

/// Smallest convex solid containing every point. `Err` when the points do not span a volume
/// (fewer than four, or all on one plane or line).
pub fn convex_hull(points: &[Vec3], op_id: u32) -> Result<PolyMesh, String> {
    if points.iter().any(|p| !p.is_finite()) {
        return Err("hull: non-finite coordinates".into());
    }
    // Work on distinct points; equal points would make zero-area faces.
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&i, &j| {
        let (a, b) = (points[i], points[j]);
        a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z))
    });
    order.dedup_by(|a, b| points[*a] == points[*b]);
    let pts: Vec<Vec3> = order.iter().map(|&i| points[i]).collect();
    if pts.len() < 4 {
        return Err("hull: needs at least 4 distinct points".into());
    }
    let (mut lo, mut hi) = (pts[0], pts[0]);
    for p in &pts {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let scale = (hi - lo).len().max(1e-12);
    let eps = 1e-10 * scale;

    // Initial tetrahedron: the most separated extreme pair, the point farthest from that line,
    // then the point farthest from that plane.
    let extremes = |sel: &dyn Fn(Vec3) -> f64| {
        let mut mn = 0;
        let mut mx = 0;
        for (i, p) in pts.iter().enumerate() {
            if sel(*p) < sel(pts[mn]) {
                mn = i;
            }
            if sel(*p) > sel(pts[mx]) {
                mx = i;
            }
        }
        (mn, mx)
    };
    let ex = [extremes(&|p| p.x), extremes(&|p| p.y), extremes(&|p| p.z)];
    let (i0, i1) = ex
        .iter()
        .map(|&(a, b)| (a, b))
        .max_by(|x, y| (pts[x.1] - pts[x.0]).len().total_cmp(&(pts[y.1] - pts[y.0]).len()))
        .expect("three axes");
    let dir = pts[i1] - pts[i0];
    if dir.len() <= eps {
        return Err("hull: all points coincide".into());
    }
    let dir = dir.normalized();
    let line_dist = |p: Vec3| (p - pts[i0]).cross(dir).len();
    let i2 = (0..pts.len()).max_by(|&a, &b| line_dist(pts[a]).total_cmp(&line_dist(pts[b]))).expect("points");
    if line_dist(pts[i2]) <= eps {
        return Err("hull: the points lie on a line, not a volume".into());
    }
    let pn = (pts[i1] - pts[i0]).cross(pts[i2] - pts[i0]).normalized();
    let plane_dist = |p: Vec3| (p - pts[i0]).dot(pn);
    let i3 = (0..pts.len()).max_by(|&a, &b| plane_dist(pts[a]).abs().total_cmp(&plane_dist(pts[b]).abs())).expect("points");
    if plane_dist(pts[i3]).abs() <= eps {
        return Err("hull: the points lie on one plane, not a volume (use extrude2d for flat shapes)".into());
    }
    // Orient so the tetrahedron's faces point away from its centroid.
    let (a, b, c, d) = if plane_dist(pts[i3]) > 0.0 { (i0, i2, i1, i3) } else { (i0, i1, i2, i3) };
    let mut faces = vec![make_face(&pts, a, b, c), make_face(&pts, a, c, d), make_face(&pts, a, d, b), make_face(&pts, b, d, c)];
    let centroid = (pts[a] + pts[b] + pts[c] + pts[d]) * 0.25;
    for f in &mut faces {
        if f.normal.dot(centroid) - f.offset > 0.0 {
            f.v.swap(1, 2);
            *f = make_face(&pts, f.v[0], f.v[1], f.v[2]);
        }
    }
    // Hand every other point to a face it lies outside of.
    for (i, &p) in pts.iter().enumerate() {
        if [a, b, c, d].contains(&i) {
            continue;
        }
        if let Some(f) = faces.iter_mut().find(|f| f.normal.dot(p) - f.offset > eps) {
            f.outside.push(i);
        }
    }

    // Directed edge -> the live face that owns it. A face's neighbour across edge (u, w) is the
    // face owning (w, u), so the visible region can be grown from one face instead of scanning all.
    let mut edge_owner: HashMap<(usize, usize), usize> = HashMap::with_capacity(faces.len() * 6);
    for (k, f) in faces.iter().enumerate() {
        for e in 0..3 {
            edge_owner.insert((f.v[e], f.v[(e + 1) % 3]), k);
        }
    }
    let mut work: Vec<usize> = (0..faces.len()).filter(|&k| !faces[k].outside.is_empty()).collect();

    let mut guard = 0usize;
    while let Some(fi) = work.pop() {
        if !faces[fi].alive || faces[fi].outside.is_empty() {
            continue;
        }
        guard += 1;
        if guard > 4 * pts.len() + 64 {
            return Err("hull: did not converge (degenerate input)".into());
        }
        // Farthest outside point of this face.
        let apex = *faces[fi]
            .outside
            .iter()
            .max_by(|&&p, &&q| {
                let dp = faces[fi].normal.dot(pts[p]) - faces[fi].offset;
                let dq = faces[fi].normal.dot(pts[q]) - faces[fi].offset;
                dp.total_cmp(&dq)
            })
            .expect("non-empty");
        // The faces that can see the apex form one connected patch around `fi`.
        let sees = |faces: &[HullFace], k: usize| faces[k].normal.dot(pts[apex]) - faces[k].offset > eps;
        let mut visible: Vec<usize> = vec![fi];
        let mut seen: HashSet<usize> = HashSet::from([fi]);
        let mut next = 0;
        while next < visible.len() {
            let v = faces[visible[next]].v;
            next += 1;
            for e in 0..3 {
                if let Some(&nb) = edge_owner.get(&(v[(e + 1) % 3], v[e])) {
                    if !seen.contains(&nb) && sees(&faces, nb) {
                        seen.insert(nb);
                        visible.push(nb);
                    }
                }
            }
        }
        // Horizon: directed edges of visible faces whose neighbour cannot see the apex.
        let mut horizon: Vec<(usize, usize)> = Vec::new();
        for &k in &visible {
            let v = faces[k].v;
            for e in 0..3 {
                let (u, w) = (v[e], v[(e + 1) % 3]);
                if edge_owner.get(&(w, u)).is_none_or(|nb| !seen.contains(nb)) {
                    horizon.push((u, w));
                }
            }
        }
        let mut orphans: Vec<usize> = Vec::new();
        for &k in &visible {
            orphans.append(&mut faces[k].outside);
            faces[k].alive = false;
            let v = faces[k].v;
            for e in 0..3 {
                edge_owner.remove(&(v[e], v[(e + 1) % 3]));
            }
        }
        let first_new = faces.len();
        for (u, w) in horizon {
            faces.push(make_face(&pts, u, w, apex));
        }
        for (k, f) in faces.iter().enumerate().skip(first_new) {
            for e in 0..3 {
                edge_owner.insert((f.v[e], f.v[(e + 1) % 3]), k);
            }
        }
        for p in orphans {
            if p == apex {
                continue;
            }
            if let Some(f) = faces[first_new..].iter_mut().find(|f| f.normal.dot(pts[p]) - f.offset > eps) {
                f.outside.push(p);
            }
        }
        if faces[first_new..].iter().any(|f| f.normal == Vec3::ZERO) {
            return Err("hull: degenerate face (points too close to collinear)".into());
        }
        work.extend((first_new..faces.len()).filter(|&k| !faces[k].outside.is_empty()));
    }

    let mut out = PolyMesh::new();
    let mut remap = vec![usize::MAX; pts.len()];
    for f in faces.iter().filter(|f| f.alive) {
        let mut q = [0usize; 3];
        for (k, &v) in f.v.iter().enumerate() {
            if remap[v] == usize::MAX {
                remap[v] = out.add_vert(pts[v]);
            }
            q[k] = remap[v];
        }
        out.add_face(smallvec![q[0], q[1], q[2]], op_id, Some("hull"));
    }
    if out.faces.len() < 4 {
        return Err("hull: produced fewer than 4 faces".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::invariants::MeshInvariants;
    use crate::primitives::{make_box, make_sphere};

    #[test]
    fn hull_of_box_corners_is_the_box() {
        let b = make_box(2.0, 3.0, 4.0, 1);
        let h = convex_hull(&b.verts, 7).unwrap();
        let inv = MeshInvariants::compute(&h);
        assert!(inv.is_valid_solid(), "{inv:?}");
        assert!((inv.signed_volume - 24.0).abs() < 1e-9, "{}", inv.signed_volume);
        assert_eq!(h.verts.len(), 8);
    }

    #[test]
    fn hull_of_two_spheres_is_a_capsule_shape() {
        let mut a = make_sphere(5.0, 24, 12, 1);
        let mut b = a.clone();
        b.translate(Vec3::new(30.0, 0.0, 0.0));
        a.append_mesh(&b);
        let h = convex_hull(&a.verts, 2).unwrap();
        let inv = MeshInvariants::compute(&h);
        assert!(inv.is_valid_solid(), "{inv:?}");
        // Between the spheres the hull is a cylinder of radius ~5 (the tessellated radius).
        let two_spheres = 2.0 * MeshInvariants::compute(&make_sphere(5.0, 24, 12, 1)).signed_volume;
        assert!(inv.signed_volume > two_spheres + 30.0 * 60.0, "{}", inv.signed_volume);
        assert!((h.aabb().size().x - 40.0).abs() < 1e-6);
    }

    #[test]
    fn hull_ignores_interior_and_duplicate_points() {
        let mut pts = make_box(2.0, 2.0, 2.0, 1).verts;
        pts.extend([Vec3::ZERO, Vec3::new(0.2, 0.1, -0.3), pts[0], pts[3]]);
        let h = convex_hull(&pts, 1).unwrap();
        assert_eq!(h.verts.len(), 8);
        assert!((MeshInvariants::compute(&h).signed_volume - 8.0).abs() < 1e-9);
    }

    #[test]
    fn hull_rejects_flat_and_tiny_inputs() {
        let flat = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)];
        assert!(convex_hull(&flat, 1).unwrap_err().contains("one plane"));
        assert!(convex_hull(&flat[..3], 1).is_err());
        let line = [Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 3.0];
        assert!(convex_hull(&line, 1).unwrap_err().contains("line"));
    }

    #[test]
    fn hull_of_many_points_on_a_sphere_is_fast_and_a_valid_solid() {
        // Every point is on the hull: the worst case for the old quadratic search.
        let n = 40_000usize;
        let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
        let pts: Vec<Vec3> = (0..n)
            .map(|i| {
                let z = 1.0 - 2.0 * (i as f64 + 0.5) / n as f64;
                let r = (1.0 - z * z).sqrt();
                let a = golden * i as f64;
                Vec3::new(10.0 * r * a.cos(), 10.0 * r * a.sin(), 10.0 * z)
            })
            .collect();
        let t = std::time::Instant::now();
        let h = convex_hull(&pts, 1).unwrap();
        let secs = t.elapsed().as_secs_f64();
        assert!(secs < 10.0, "hull of {n} points took {secs:.1} s");
        let inv = MeshInvariants::compute(&h);
        assert!(inv.is_valid_solid());
        let ideal = 4.0 / 3.0 * std::f64::consts::PI * 1000.0;
        assert!(inv.signed_volume < ideal && inv.signed_volume > ideal * 0.999, "{}", inv.signed_volume);
        assert_eq!(h.faces.len(), 2 * n - 4);
    }
}
