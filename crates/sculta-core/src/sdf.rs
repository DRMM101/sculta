//! Narrow-band signed distance fields on a regular grid, and the shape operations built on them:
//! `offset`, smooth blends (`smooth_add` / `smooth_cut`), `fillet` (closing and opening) and
//! `lattice`. The result is extracted with Surface Nets, so it is always a closed manifold mesh.
//!
//! Everything here is resolution-limited: features smaller than about two voxels are lost, and
//! sharp edges that the operation does not touch are rounded by up to half a voxel. The voxel
//! size is chosen from the feature being made (radius, offset, strut) unless the caller gives
//! one, and is coarsened automatically to keep the grid within [`MAX_VOXELS`].

use crate::math::{Aabb, Vec3};
use crate::mesh::PolyMesh;
use smallvec::smallvec;

/// Grid nodes allowed in one field (a field is 4 bytes per node, and a few are alive at once).
pub const MAX_VOXELS: usize = 48_000_000;

/// Regular grid of sample points: node `(x, y, z)` sits at `origin + h * (x, y, z)`.
#[derive(Clone, Copy, Debug)]
pub struct Grid {
    pub origin: Vec3,
    pub h: f64,
    pub n: [usize; 3],
}

impl Grid {
    fn len(&self) -> usize {
        self.n[0] * self.n[1] * self.n[2]
    }

    #[inline]
    fn point(&self, x: usize, y: usize, z: usize) -> Vec3 {
        self.origin + Vec3::new(x as f64, y as f64, z as f64) * self.h
    }

    /// Grid covering `bb` plus `margin` on every side. `voxel` is the node spacing wanted; when
    /// `auto` is set the spacing grows until the grid fits [`MAX_VOXELS`], otherwise a grid that
    /// is too big is an error that names the spacing needed.
    fn covering(bb: &Aabb, margin: f64, voxel: f64, auto: bool) -> Result<Self, String> {
        if !bb.is_valid() {
            return Err("empty or invalid geometry".into());
        }
        let size = bb.size() + Vec3::splat(2.0 * margin);
        let mut h = voxel;
        loop {
            let n = [
                (size.x / h).ceil() as usize + 1,
                (size.y / h).ceil() as usize + 1,
                (size.z / h).ceil() as usize + 1,
            ];
            let total = n[0].saturating_mul(n[1]).saturating_mul(n[2]);
            if total <= MAX_VOXELS {
                return Ok(Self { origin: bb.min - Vec3::splat(margin), h, n });
            }
            let need = h * (total as f64 / MAX_VOXELS as f64).cbrt() * 1.001;
            if !auto {
                return Err(format!(
                    "the field needs {total} voxels at voxel={h:.4}; use voxel={need:.4} or larger (limit {MAX_VOXELS})"
                ));
            }
            h = need;
        }
    }
}

/// Spacing for a field around `bb`: the caller's `voxel` if given, otherwise `frac` of the
/// smallest feature being made but never finer than 1/220 of the longest side. Radii and offsets
/// use 0.15 (about 1/7); a lattice strut uses a third, since thin struts at a finer spacing would
/// only multiply the face count.
fn pick_voxel(bb: &Aabb, voxel: f64, feature: f64, frac: f64) -> (f64, bool) {
    if voxel.is_finite() && voxel > 0.0 {
        return (voxel, false);
    }
    let longest = bb.size().x.max(bb.size().y).max(bb.size().z).max(1e-9);
    ((frac * feature.abs()).max(longest / 220.0).max(1e-9), true)
}

fn thread_count() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::thread::available_parallelism().map_or(1, |n| n.get()).min(8)
    }
    #[cfg(target_arch = "wasm32")]
    {
        1
    }
}

/// Squared distance from `p` to triangle `abc` (Ericson, Real-Time Collision Detection).
fn point_tri_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.len_sq();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.len_sq();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).len_sq();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.len_sq();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).len_sq();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).len_sq();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (p - (a + ab * v + ac * w)).len_sq()
}

/// Signed distance to `mesh` at every grid node, clamped to `[-band, band]` (negative inside).
/// Distances are exact within the band; the sign comes from ray parity along x, so the mesh
/// should be a closed solid.
fn mesh_field(grid: &Grid, mesh: &PolyMesh, band: f64) -> Result<Vec<f32>, String> {
    if mesh.faces.is_empty() {
        return Err("empty mesh".into());
    }
    let [nx, ny, nz] = grid.n;
    let h = grid.h;
    let tris: Vec<[Vec3; 3]> = (0..mesh.faces.len())
        .flat_map(|fi| mesh.triangulate_face(fi).into_iter().map(move |t| (fi, t)))
        .filter(|&(_, [a, b, c])| a < mesh.verts.len() && b < mesh.verts.len() && c < mesh.verts.len())
        .map(|(_, [a, b, c])| [mesh.verts[a], mesh.verts[b], mesh.verts[c]])
        .collect();

    // Inside/outside: parity of triangle crossings along each x-line. The sample lines are nudged
    // by a tiny irrational offset so none runs exactly along a vertex or edge.
    let (ey, ez) = (1.137e-7 * h, 2.713e-7 * h);
    let mut cols: Vec<Vec<f64>> = vec![Vec::new(); ny * nz];
    for t in &tris {
        let (y0, z0) = (t[0].y, t[0].z);
        let (d1y, d1z, d2y, d2z) = (t[1].y - y0, t[1].z - z0, t[2].y - y0, t[2].z - z0);
        let det = d1y * d2z - d1z * d2y;
        if det.abs() < 1e-18 {
            continue;
        }
        let ymin = t[0].y.min(t[1].y).min(t[2].y);
        let ymax = t[0].y.max(t[1].y).max(t[2].y);
        let zmin = t[0].z.min(t[1].z).min(t[2].z);
        let zmax = t[0].z.max(t[1].z).max(t[2].z);
        let iy0 = (((ymin - grid.origin.y) / h).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let iy1 = (((ymax - grid.origin.y) / h).ceil() as isize).clamp(0, ny as isize - 1) as usize;
        let iz0 = (((zmin - grid.origin.z) / h).floor() as isize).clamp(0, nz as isize - 1) as usize;
        let iz1 = (((zmax - grid.origin.z) / h).ceil() as isize).clamp(0, nz as isize - 1) as usize;
        for iz in iz0..=iz1 {
            let pz = grid.origin.z + iz as f64 * h + ez - z0;
            for iy in iy0..=iy1 {
                let py = grid.origin.y + iy as f64 * h + ey - y0;
                let u = (py * d2z - pz * d2y) / det;
                let v = (pz * d1y - py * d1z) / det;
                if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                    cols[iz * ny + iy].push(t[0].x + u * (t[1].x - t[0].x) + v * (t[2].x - t[0].x));
                }
            }
        }
    }
    let mut inside = vec![false; grid.len()];
    for iz in 0..nz {
        for iy in 0..ny {
            let xs = &mut cols[iz * ny + iy];
            xs.sort_unstable_by(f64::total_cmp);
            let base = (iz * ny + iy) * nx;
            for pair in xs.chunks_exact(2) {
                let ix0 = (((pair[0] - grid.origin.x) / h).ceil() as isize).clamp(0, nx as isize) as usize;
                let ix1 = (((pair[1] - grid.origin.x) / h).floor() as isize).clamp(-1, nx as isize - 1);
                if ix1 >= ix0 as isize {
                    for ix in ix0..=ix1 as usize {
                        inside[base + ix] = true;
                    }
                }
            }
        }
    }
    drop(cols);

    // Unsigned distance near the surface, exact per node. Each thread owns a slab of z layers,
    // so no node is written twice and the result does not depend on the thread count.
    let band2 = band * band;
    let mut dist2 = vec![f32::MAX; grid.len()];
    let threads = thread_count().min(nz).max(1);
    let per = nz.div_ceil(threads);
    let layer = nx * ny;
    std::thread::scope(|sc| {
        for (k, slab) in dist2.chunks_mut(per * layer).enumerate() {
            let tris = &tris;
            sc.spawn(move || {
                let z_lo = k * per;
                let z_hi = z_lo + slab.len() / layer;
                for t in tris {
                    let lo = t[0].min(t[1]).min(t[2]) - Vec3::splat(band);
                    let hi = t[0].max(t[1]).max(t[2]) + Vec3::splat(band);
                    let rng = |l: f64, u: f64, o: f64, n: usize| {
                        let a = (((l - o) / h).ceil() as isize).max(0) as usize;
                        let b = (((u - o) / h).floor() as isize).min(n as isize - 1);
                        (a, b)
                    };
                    let (zl, zh) = rng(lo.z, hi.z, grid.origin.z, nz);
                    let (zl, zh) = (zl.max(z_lo), zh.min(z_hi as isize - 1));
                    let (yl, yh) = rng(lo.y, hi.y, grid.origin.y, ny);
                    let (xl, xh) = rng(lo.x, hi.x, grid.origin.x, nx);
                    if zh < zl as isize || yh < yl as isize || xh < xl as isize {
                        continue;
                    }
                    for z in zl..=zh as usize {
                        for y in yl..=yh as usize {
                            let row = (z - z_lo) * layer + y * nx;
                            for x in xl..=xh as usize {
                                let d2 = point_tri_dist_sq(grid.point(x, y, z), t[0], t[1], t[2]);
                                if d2 < band2 {
                                    let cell = &mut slab[row + x];
                                    if (d2 as f32) < *cell {
                                        *cell = d2 as f32;
                                    }
                                }
                            }
                        }
                    }
                }
            });
        }
    });

    let bandf = band as f32;
    Ok(dist2
        .into_iter()
        .zip(inside)
        .map(|(d2, ins)| {
            let d = if d2 == f32::MAX { bandf } else { d2.sqrt().min(bandf) };
            if ins {
                -d
            } else {
                d
            }
        })
        .collect())
}

/// Re-computes true signed distances (to `band`) from the zero level set of `f`, which may have
/// stopped being a distance after an offset or blend. First-order fast sweeping (Zhao 2005)
/// seeded from the interpolated crossings.
fn redistance(f: &mut [f32], grid: &Grid, band: f64) {
    let [nx, ny, nz] = grid.n;
    let h = grid.h as f32;
    let at = |x: usize, y: usize, z: usize| (z * ny + y) * nx + x;
    let neg: Vec<bool> = f.iter().map(|&v| v < 0.0).collect();
    let inf = f32::MAX / 4.0;
    let mut d = vec![inf; f.len()];
    // Seeds: nodes next to a sign change get their distance to the interpolated crossing.
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let i = at(x, y, z);
                for (dx, dy, dz) in [(1usize, 0usize, 0usize), (0, 1, 0), (0, 0, 1)] {
                    let (x2, y2, z2) = (x + dx, y + dy, z + dz);
                    if x2 >= nx || y2 >= ny || z2 >= nz {
                        continue;
                    }
                    let j = at(x2, y2, z2);
                    if neg[i] != neg[j] {
                        let (a, b) = (f[i].abs(), f[j].abs());
                        let t = if a + b > 0.0 { a / (a + b) } else { 0.5 };
                        d[i] = d[i].min(t * h);
                        d[j] = d[j].min((1.0 - t) * h);
                    }
                }
            }
        }
    }
    let solve = |a: f32, b: f32, c: f32| -> f32 {
        let mut v = [a, b, c];
        v.sort_by(f32::total_cmp);
        let [a, b, c] = v;
        let mut x = a + h;
        if x > b {
            let disc = 2.0 * h * h - (a - b) * (a - b);
            x = 0.5 * (a + b + disc.max(0.0).sqrt());
            if x > c {
                let s = a + b + c;
                let q = a * a + b * b + c * c;
                let disc = (s * s - 3.0 * (q - h * h)).max(0.0);
                x = (s + disc.sqrt()) / 3.0;
            }
        }
        x
    };
    let lim = |v: isize, n: usize| (v >= 0 && (v as usize) < n).then_some(v as usize);
    for _round in 0..2 {
        for dir in 0..8u8 {
            let xs: Vec<usize> = if dir & 1 == 0 { (0..nx).collect() } else { (0..nx).rev().collect() };
            let ys: Vec<usize> = if dir & 2 == 0 { (0..ny).collect() } else { (0..ny).rev().collect() };
            let zs: Vec<usize> = if dir & 4 == 0 { (0..nz).collect() } else { (0..nz).rev().collect() };
            for &z in &zs {
                for &y in &ys {
                    for &x in &xs {
                        let i = at(x, y, z);
                        let nb = |ax: usize, v: [isize; 3]| -> f32 {
                            let (lo, hi) = match ax {
                                0 => (lim(v[0] - 1, nx).map(|xx| at(xx, y, z)), lim(v[0] + 1, nx).map(|xx| at(xx, y, z))),
                                1 => (lim(v[1] - 1, ny).map(|yy| at(x, yy, z)), lim(v[1] + 1, ny).map(|yy| at(x, yy, z))),
                                _ => (lim(v[2] - 1, nz).map(|zz| at(x, y, zz)), lim(v[2] + 1, nz).map(|zz| at(x, y, zz))),
                            };
                            lo.map_or(inf, |k| d[k]).min(hi.map_or(inf, |k| d[k]))
                        };
                        let v = [x as isize, y as isize, z as isize];
                        let (a, b, c) = (nb(0, v), nb(1, v), nb(2, v));
                        if a.min(b).min(c) >= inf {
                            continue;
                        }
                        let cand = solve(a, b, c);
                        if cand < d[i] {
                            d[i] = cand;
                        }
                    }
                }
            }
        }
    }
    let bandf = band as f32;
    for (i, v) in f.iter_mut().enumerate() {
        let m = d[i].min(bandf);
        *v = if neg[i] { -m } else { m };
    }
}

/// Closed, manifold triangle-free quad mesh of the zero level set of `f` (negative = inside).
fn extract(f: &[f32], grid: &Grid, op_id: u32, tag: &str) -> Result<PolyMesh, String> {
    let [nx, ny, nz] = grid.n;
    let at = |x: usize, y: usize, z: usize| (z * ny + y) * nx + x;
    let mut inside: Vec<bool> = f.iter().map(|&v| v < 0.0).collect();
    // The outermost layer is outside so the surface is closed.
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if x == 0 || y == 0 || z == 0 || x == nx - 1 || y == ny - 1 || z == nz - 1 {
                    inside[at(x, y, z)] = false;
                }
            }
        }
    }
    crate::remesh::repair_voxel_mask(&mut inside, nx, ny, nz);

    const CUBE_EDGES: [(usize, usize); 12] = [
        (0, 1), (2, 3), (4, 5), (6, 7),
        (0, 2), (1, 3), (4, 6), (5, 7),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ];
    let mut out = PolyMesh::new();
    let mut cell_vert = vec![u32::MAX; grid.len()];
    for z in 0..nz - 1 {
        for y in 0..ny - 1 {
            for x in 0..nx - 1 {
                let cn = [
                    (x, y, z), (x + 1, y, z), (x, y + 1, z), (x + 1, y + 1, z),
                    (x, y, z + 1), (x + 1, y, z + 1), (x, y + 1, z + 1), (x + 1, y + 1, z + 1),
                ];
                let mut mask = 0u8;
                for (k, &(cx, cy, cz)) in cn.iter().enumerate() {
                    if inside[at(cx, cy, cz)] {
                        mask |= 1 << k;
                    }
                }
                if mask == 0 || mask == 255 {
                    continue;
                }
                let mut sum = Vec3::ZERO;
                let mut cnt = 0usize;
                for &(a, b) in &CUBE_EDGES {
                    if ((mask >> a) & 1) == ((mask >> b) & 1) {
                        continue;
                    }
                    let (pa, pb) = (grid.point(cn[a].0, cn[a].1, cn[a].2), grid.point(cn[b].0, cn[b].1, cn[b].2));
                    let (fa, fb) = (f[at(cn[a].0, cn[a].1, cn[a].2)] as f64, f[at(cn[b].0, cn[b].1, cn[b].2)] as f64);
                    // Where the field crosses zero between the two nodes (a node exactly on zero counts
                    // as outside); midpoint when the mask repair flipped a node so the field
                    // no longer brackets zero.
                    let t = if (fa < 0.0) != (fb < 0.0) { (fa / (fa - fb)).clamp(0.02, 0.98) } else { 0.5 };
                    sum += pa.lerp(pb, t);
                    cnt += 1;
                }
                if cnt > 0 {
                    cell_vert[at(x, y, z)] = out.add_vert(sum / cnt as f64) as u32;
                }
            }
        }
    }
    for z in 1..nz - 1 {
        for y in 1..ny - 1 {
            for x in 1..nx - 1 {
                let s0 = inside[at(x, y, z)];
                let quad = |out: &mut PolyMesh, v: [u32; 4], flip: bool| {
                    if v.iter().all(|&k| k != u32::MAX) {
                        let q = if flip {
                            smallvec![v[0] as usize, v[1] as usize, v[2] as usize, v[3] as usize]
                        } else {
                            smallvec![v[0] as usize, v[3] as usize, v[2] as usize, v[1] as usize]
                        };
                        out.add_face(q, op_id, Some(tag));
                    }
                };
                if s0 != inside[at(x + 1, y, z)] {
                    quad(&mut out, [cell_vert[at(x, y - 1, z - 1)], cell_vert[at(x, y, z - 1)], cell_vert[at(x, y, z)], cell_vert[at(x, y - 1, z)]], s0);
                }
                if s0 != inside[at(x, y + 1, z)] {
                    quad(&mut out, [cell_vert[at(x - 1, y, z - 1)], cell_vert[at(x - 1, y, z)], cell_vert[at(x, y, z)], cell_vert[at(x, y, z - 1)]], s0);
                }
                if s0 != inside[at(x, y, z + 1)] {
                    quad(&mut out, [cell_vert[at(x - 1, y - 1, z)], cell_vert[at(x, y - 1, z)], cell_vert[at(x, y, z)], cell_vert[at(x - 1, y, z)]], s0);
                }
            }
        }
    }
    if out.faces.is_empty() {
        return Err("the result is empty (the shape vanished, or the voxel size is too coarse)".into());
    }
    Ok(out)
}

/// Copies per-part settings the field result should keep.
fn finish(mut out: PolyMesh, from: &PolyMesh) -> PolyMesh {
    out.materials = from.materials.clone();
    out.smooth_angle_deg = from.smooth_angle_deg;
    out.weighted_normals = from.weighted_normals;
    out.pivot = from.pivot;
    out
}

/// The solid grown by `distance` (shrunk when negative), with rounded outside corners.
pub fn offset_mesh(mesh: &PolyMesh, distance: f64, voxel: f64, op_id: u32) -> Result<PolyMesh, String> {
    if !distance.is_finite() {
        return Err("offset: distance must be finite".into());
    }
    if distance == 0.0 {
        return Ok(mesh.clone());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, distance, 0.15);
    let band = distance.abs() + 3.0 * h;
    let grid = Grid::covering(&bb, distance.max(0.0) + 3.0 * h, h, auto).map_err(|e| format!("offset: {e}"))?;
    let mut f = mesh_field(&grid, mesh, band).map_err(|e| format!("offset: {e}"))?;
    let d = distance as f32;
    for v in &mut f {
        *v -= d;
    }
    extract(&f, &grid, op_id, "offset").map(|m| finish(m, mesh)).map_err(|e| format!("offset: {e}"))
}

/// Which side of a fillet to round.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FilletMode {
    /// Inside corners (where two surfaces meet in a groove) are filled: closing.
    Concave,
    /// Outside corners and edges are rounded: opening.
    Convex,
    /// Both.
    All,
}

impl FilletMode {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "concave" | "inside" | "inner" => Ok(Self::Concave),
            "convex" | "outside" | "outer" => Ok(Self::Convex),
            "all" | "both" => Ok(Self::All),
            other => Err(format!("unknown fillet mode '{other}' (use concave, convex or all)")),
        }
    }
}

/// Rounds the shape with radius `r`: concave corners are filled by a quarter-round of that
/// radius (a morphological closing), convex ones are rounded off (an opening). Details smaller
/// than `r` are removed from the side being rounded, and `r` should be at least two voxels.
pub fn fillet_mesh(mesh: &PolyMesh, r: f64, mode: FilletMode, voxel: f64, op_id: u32) -> Result<PolyMesh, String> {
    if !(r.is_finite() && r > 0.0) {
        return Err("fillet: radius must be finite and > 0".into());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, r, 0.15);
    let band = r + 4.0 * h;
    let grid = Grid::covering(&bb, r + 4.0 * h, h, auto).map_err(|e| format!("fillet: {e}"))?;
    let mut f = mesh_field(&grid, mesh, band).map_err(|e| format!("fillet: {e}"))?;
    let rf = r as f32;
    if matches!(mode, FilletMode::Concave | FilletMode::All) {
        // Grow by r, restore true distances, shrink by r.
        f.iter_mut().for_each(|v| *v -= rf);
        redistance(&mut f, &grid, band);
        f.iter_mut().for_each(|v| *v += rf);
        if mode == FilletMode::All {
            // The shift left the deep interior clamped r short of the band; restore true
            // distances before the second stage shifts by r again.
            redistance(&mut f, &grid, band);
        }
    }
    if matches!(mode, FilletMode::Convex | FilletMode::All) {
        // Shrink by r, restore true distances, grow by r.
        f.iter_mut().for_each(|v| *v += rf);
        redistance(&mut f, &grid, band);
        f.iter_mut().for_each(|v| *v -= rf);
    }
    extract(&f, &grid, op_id, "fillet").map(|m| finish(m, mesh)).map_err(|e| format!("fillet: {e}"))
}

/// Smooth union (`cut = false`) or smooth subtraction (`cut = true`) of `b` with `a`: the two
/// surfaces meet through a blend of radius about `k`, like fused clay.
pub fn smooth_blend(a: &PolyMesh, b: &PolyMesh, k: f64, cut: bool, voxel: f64, op_id: u32) -> Result<PolyMesh, String> {
    let name = if cut { "smooth_cut" } else { "smooth_add" };
    if !(k.is_finite() && k > 0.0) {
        return Err(format!("{name}: blend radius must be finite and > 0"));
    }
    let mut bb = a.aabb();
    let bb2 = b.aabb();
    bb.include(bb2.min);
    bb.include(bb2.max);
    let (h, auto) = pick_voxel(&bb, voxel, k, 0.15);
    let band = k + 3.0 * h;
    let grid = Grid::covering(&bb, k + 3.0 * h, h, auto).map_err(|e| format!("{name}: {e}"))?;
    let mut fa = mesh_field(&grid, a, band).map_err(|e| format!("{name}: {e}"))?;
    let fb = mesh_field(&grid, b, band).map_err(|e| format!("{name}: {e}"))?;
    let kf = k as f32;
    for (x, &y) in fa.iter_mut().zip(&fb) {
        // Polynomial smooth minimum; subtraction is the smooth maximum of a and -b.
        let (p, q) = if cut { (-*x, y) } else { (*x, y) };
        let t = (kf - (p - q).abs()).max(0.0) / kf;
        let m = p.min(q) - t * t * kf * 0.25;
        *x = if cut { -m } else { m };
    }
    extract(&fa, &grid, op_id, name).map(|m| finish(m, a)).map_err(|e| format!("{name}: {e}"))
}

/// Cuts (`raise = false`) or builds up (`raise = true`) only the part of `tool` that lies within
/// `depth` of `a`'s surface: engraving or embossing text, a logo or a pattern onto a curved
/// part. `tool` is usually a long prism (for example `text3d` with a large depth) that runs
/// through the surface; the surface decides how far it goes. No boolean is involved, so
/// coincident faces and grazing seams cannot break it.
pub fn surface_feature(a: &PolyMesh, tool: &PolyMesh, depth: f64, raise: bool, voxel: f64, op_id: u32) -> Result<PolyMesh, String> {
    let name = if raise { "emboss" } else { "engrave" };
    if !(depth.is_finite() && depth > 0.0) {
        return Err(format!("{name}: depth must be finite and > 0"));
    }
    let bb = a.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, depth, 0.2);
    let band = depth + 3.0 * h;
    let grid = Grid::covering(&bb, if raise { depth } else { 0.0 } + 3.0 * h, h, auto).map_err(|e| format!("{name}: {e}"))?;
    let mut fa = mesh_field(&grid, a, band).map_err(|e| format!("{name}: {e}"))?;
    let ft = mesh_field(&grid, tool, 2.5 * h).map_err(|e| format!("{name}: tool: {e}"))?;
    let d = depth as f32;
    for (x, &t) in fa.iter_mut().zip(&ft) {
        let f = *x;
        *x = if raise {
            // a plus the part of the tool within `depth` outside the surface
            f.min(t.max(f - d))
        } else {
            // a minus the part of the tool within `depth` under the surface
            f.max((-t).min(f + d))
        };
    }
    extract(&fa, &grid, op_id, name).map(|m| finish(m, a)).map_err(|e| format!("{name}: {e}"))
}

/// Pattern of a lattice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LatticeKind {
    /// Square grid of struts along x, y and z.
    Cubic,
    /// Gyroid sheet (a smooth minimal surface, popular for infill).
    Gyroid,
}

impl LatticeKind {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "cubic" | "struts" | "grid" => Ok(Self::Cubic),
            "gyroid" => Ok(Self::Gyroid),
            other => Err(format!("unknown lattice kind '{other}' (use cubic or gyroid)")),
        }
    }
}

/// Fills the solid with a lattice of unit `cell`: struts (or a gyroid sheet) of thickness `strut`,
/// plus an unbroken outer skin `shell` thick (0 = none, so the lattice is cut open at the surface).
pub fn lattice_mesh(
    mesh: &PolyMesh,
    cell: f64,
    strut: f64,
    shell: f64,
    kind: LatticeKind,
    voxel: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(cell.is_finite() && cell > 0.0 && strut.is_finite() && strut > 0.0 && shell.is_finite() && shell >= 0.0) {
        return Err("lattice: cell and strut must be > 0 and shell >= 0".into());
    }
    if strut >= cell {
        return Err("lattice: strut must be smaller than cell".into());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, strut, 1.0 / 3.0);
    let band = shell.max(strut) + 3.0 * h;
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("lattice: {e}"))?;
    let mut f = mesh_field(&grid, mesh, band).map_err(|e| format!("lattice: {e}"))?;
    let [nx, ny, _] = grid.n;
    let two_pi = std::f64::consts::TAU;
    let wrap = |v: f64| v - cell * (v / cell).round();
    for (i, v) in f.iter_mut().enumerate() {
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let p = grid.point(x, y, z) - bb.min;
        let lat = match kind {
            LatticeKind::Cubic => {
                let (a, b, c) = (wrap(p.x), wrap(p.y), wrap(p.z));
                (b.hypot(c)).min(a.hypot(c)).min(a.hypot(b)) - 0.5 * strut
            }
            LatticeKind::Gyroid => {
                let (u, w, s) = (two_pi * p.x / cell, two_pi * p.y / cell, two_pi * p.z / cell);
                let g = u.sin() * w.cos() + w.sin() * s.cos() + s.sin() * u.cos();
                // |grad g| is about 1.2 * 2pi / cell on average: scale g to roughly a distance.
                g.abs() * cell / (two_pi * 1.2) - 0.5 * strut
            }
        };
        let body = *v as f64;
        // Inside the body, keep the lattice, plus a skin of `shell` under the surface.
        let skin = -body - shell;
        let keep = if shell > 0.0 { lat.min(skin) } else { lat };
        *v = body.max(keep) as f32;
    }
    extract(&f, &grid, op_id, "lattice").map(|m| finish(m, mesh)).map_err(|e| format!("lattice: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::invariants::MeshInvariants;
    use crate::primitives::{make_box, make_sphere};

    fn vol(m: &PolyMesh) -> f64 {
        MeshInvariants::compute(m).signed_volume
    }

    #[test]
    fn offset_grows_a_sphere_by_the_distance_and_stays_a_solid() {
        let s = make_sphere(10.0, 48, 24, 1);
        let grown = offset_mesh(&s, 3.0, 0.0, 1).unwrap();
        let inv = MeshInvariants::compute(&grown);
        assert!(inv.is_valid_solid(), "{inv:?}");
        let bb = grown.aabb();
        for half in [bb.size().x, bb.size().y, bb.size().z] {
            assert!((half * 0.5 - 13.0).abs() < 0.35, "half size {}", half * 0.5);
        }
        let shrunk = offset_mesh(&s, -3.0, 0.0, 1).unwrap();
        assert!((shrunk.aabb().size().x * 0.5 - 7.0).abs() < 0.35, "{}", shrunk.aabb().size().x);
        assert!(offset_mesh(&s, -11.0, 0.0, 1).is_err(), "a sphere shrunk past its radius vanishes");
    }

    #[test]
    fn offset_of_a_box_rounds_its_corners() {
        let b = make_box(20.0, 20.0, 20.0, 1);
        let g = offset_mesh(&b, 2.0, 0.0, 1).unwrap();
        // A box grown by r is the box plus slabs, edge cylinders and corner spheres.
        let exact = 8000.0 + 6.0 * 400.0 * 2.0 + 12.0 * 20.0 * std::f64::consts::PI * 4.0 / 4.0 + 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        assert!(MeshInvariants::compute(&g).is_valid_solid());
        assert!((vol(&g) - exact).abs() / exact < 0.03, "{} vs {exact}", vol(&g));
    }

    #[test]
    fn smooth_add_blends_two_spheres_into_one_solid() {
        let a = make_sphere(10.0, 48, 24, 1);
        let mut b = make_sphere(8.0, 48, 24, 2);
        b.translate(Vec3::new(15.0, 0.0, 0.0));
        let joined = smooth_blend(&a, &b, 5.0, false, 0.0, 3).unwrap();
        let inv = MeshInvariants::compute(&joined);
        assert!(inv.is_valid_solid(), "{inv:?}");
        assert_eq!((inv.genus, inv.components), (0, 1));
        // The blend adds material in the neck, so it exceeds the sharp union.
        let sharp = crate::boolean::boolean_op(&a, &b, crate::boolean::BoolOp::Union, None, 1).unwrap();
        assert!(inv.signed_volume > vol(&sharp), "blend {} vs sharp union {}", inv.signed_volume, vol(&sharp));
    }

    #[test]
    fn concave_fillet_fills_the_inside_corner_of_an_l_bracket() {
        // An L of two 24 x 8 x 8 arms. Radius 4 fills the inside corner with (1 - pi/4) r^2 per length.
        let mut arm_a = make_box(24.0, 8.0, 8.0, 1);
        arm_a.translate(Vec3::new(12.0, 4.0, 4.0));
        let mut arm_b = make_box(8.0, 24.0, 8.0, 2);
        arm_b.translate(Vec3::new(4.0, 12.0, 4.0));
        let l = crate::boolean::boolean_op(&arm_a, &arm_b, crate::boolean::BoolOp::Union, None, 3).unwrap();
        let r = 4.0;
        let f = fillet_mesh(&l, r, FilletMode::Concave, 0.125, 4).unwrap();
        let inv = MeshInvariants::compute(&f);
        assert!(inv.is_valid_solid(), "{inv:?}");
        let added = vol(&f) - vol(&l);
        let expect = (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 8.0;
        assert!(added > 0.6 * expect && added < 1.3 * expect, "added {added} vs {expect}");
        // Outside corners and the outline are untouched by a concave-only fillet.
        assert!((f.aabb().size().x - l.aabb().size().x).abs() < 0.3);
        assert!((f.aabb().size().y - l.aabb().size().y).abs() < 0.3);
    }

    #[test]
    fn convex_fillet_rounds_box_edges_and_removes_the_expected_volume() {
        let b = make_box(30.0, 30.0, 30.0, 1);
        let r = 4.0;
        let f = fillet_mesh(&b, r, FilletMode::Convex, 0.0, 2).unwrap();
        assert!(MeshInvariants::compute(&f).is_valid_solid());
        // 12 edges lose (1 - pi/4) r^2 per length; the corners add back a little: use the edge-only bound.
        let removed = 27000.0 - vol(&f);
        let edge_loss = 12.0 * (1.0 - std::f64::consts::FRAC_PI_4) * r * r * (30.0 - 2.0 * r);
        assert!(removed > 0.8 * edge_loss && removed < 2.0 * 12.0 * (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 30.0, "removed {removed}");
    }

    #[test]
    fn lattice_keeps_a_skin_and_removes_material_inside() {
        let b = make_box(40.0, 40.0, 40.0, 1);
        let l = lattice_mesh(&b, 10.0, 2.0, 1.5, LatticeKind::Cubic, 0.0, 2).unwrap();
        let inv = MeshInvariants::compute(&l);
        assert!(inv.is_valid_solid(), "{inv:?}");
        assert!(inv.signed_volume < 0.5 * 64000.0, "{}", inv.signed_volume);
        assert!(inv.signed_volume > 0.05 * 64000.0, "{}", inv.signed_volume);
        assert!(l.aabb().size().x > 39.0, "skin keeps the outline");
        let g = lattice_mesh(&b, 12.0, 1.6, 0.0, LatticeKind::Gyroid, 0.0, 3).unwrap();
        assert!(MeshInvariants::compute(&g).is_valid_solid());
        assert!(lattice_mesh(&b, 2.0, 2.0, 0.0, LatticeKind::Cubic, 0.0, 1).is_err());
    }

    #[test]
    fn oversized_fields_name_the_voxel_size_needed() {
        let b = make_box(1000.0, 1000.0, 1000.0, 1);
        let e = offset_mesh(&b, 1.0, 0.5, 1).unwrap_err();
        assert!(e.contains("voxel="), "{e}");
    }

    #[test]
    fn engrave_and_emboss_follow_a_curved_surface() {
        // A long square prism (z 0 to 60) through the top of a sphere, 4 x 4 mm; it never reaches the south pole.
        let s = make_sphere(20.0, 64, 32, 1);
        let mut prism = make_box(4.0, 4.0, 60.0, 2);
        prism.translate(Vec3::new(0.0, 0.0, 30.0));
        let dug = surface_feature(&s, &prism, 1.5, false, 0.25, 3).unwrap();
        let inv = MeshInvariants::compute(&dug);
        assert!(inv.is_valid_solid(), "{inv:?}");
        // Removed: a 4 x 4 pocket 1.5 deep (it follows the sphere, so a little less than 24).
        let removed = vol(&s) - inv.signed_volume;
        assert!(removed > 16.0 && removed < 40.0, "removed {removed}");
        // The pocket floor sits 1.5 under the surface (the rim around it stays at the surface).
        let floor = dug.verts.iter().filter(|v| v.x.abs() < 1.0 && v.y.abs() < 1.0).map(|v| v.z).fold(f64::MIN, f64::max);
        assert!((floor - 18.5).abs() < 0.3, "pocket floor at {floor}");
        let raised = surface_feature(&s, &prism, 1.5, true, 0.25, 4).unwrap();
        let ri = MeshInvariants::compute(&raised);
        assert!(ri.is_valid_solid(), "{ri:?}");
        assert!((raised.aabb().max.z - 21.5).abs() < 0.3, "{}", raised.aabb().max.z);
        assert!((raised.aabb().size().x - s.aabb().size().x).abs() < 0.1, "the sphere's outline is unchanged");
        assert!(ri.signed_volume - vol(&s) > 16.0 && ri.signed_volume - vol(&s) < 45.0, "{}", ri.signed_volume - vol(&s));
        assert!(surface_feature(&s, &prism, 0.0, false, 0.0, 1).is_err());
    }
}

