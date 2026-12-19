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
            // Saturating: a tiny voxel makes the cast saturate to usize::MAX, and `+ 1` on that
            // wrapped to 0 in release builds, which slipped past the MAX_VOXELS check.
            let n = [
                ((size.x / h).ceil() as usize).saturating_add(1),
                ((size.y / h).ceil() as usize).saturating_add(1),
                ((size.z / h).ceil() as usize).saturating_add(1),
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

/// A sampled field and, for nodes within the band, the face of the source mesh nearest to them
/// (`NO_FACE` elsewhere), used to carry tags and materials onto the extracted surface.
struct Field {
    f: Vec<f32>,
    face: Vec<u32>,
}

const NO_FACE: u32 = u32::MAX;

/// Signed distance to `mesh` at every grid node, clamped to `[-band, band]` (negative inside).
/// Distances are exact within the band; the sign comes from ray parity along x, so the mesh
/// should be a closed solid.
fn mesh_field(grid: &Grid, mesh: &PolyMesh, band: f64) -> Result<Field, String> {
    if mesh.faces.is_empty() {
        return Err("empty mesh".into());
    }
    let [nx, ny, nz] = grid.n;
    let h = grid.h;
    // Triangles with the face they came from.
    // A triangle only matters if it overlaps the grid's y-z range: that decides which x-lines it
    // crosses (and so inside/outside), and the distance pass reads only the nodes near it. Every
    // x position is kept for those, since dropping one crossing of a line would break its pairs.
    // A neighbour part many times larger than the grid then contributes only a slab of triangles.
    let gmax = grid.origin + Vec3::new((nx - 1) as f64, (ny - 1) as f64, (nz - 1) as f64) * h;
    let (glo, ghi) = (grid.origin - Vec3::splat(band), gmax + Vec3::splat(band));
    let tri_faces: Vec<([Vec3; 3], u32)> = (0..mesh.faces.len())
        .flat_map(|fi| mesh.triangulate_face(fi).into_iter().map(move |t| (fi, t)))
        .filter(|&(_, [a, b, c])| a < mesh.verts.len() && b < mesh.verts.len() && c < mesh.verts.len())
        .map(|(fi, [a, b, c])| ([mesh.verts[a], mesh.verts[b], mesh.verts[c]], fi as u32))
        .filter(|(t, _)| {
            let (lo, hi) = (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]));
            hi.y >= glo.y && lo.y <= ghi.y && hi.z >= glo.z && lo.z <= ghi.z
        })
        .collect();

    // Inside/outside: parity of triangle crossings along each x-line. The sample lines are nudged
    // by a tiny irrational offset so none runs exactly along a vertex or edge.
    let (ey, ez) = (1.137e-7 * h, 2.713e-7 * h);
    let mut cols: Vec<Vec<f64>> = vec![Vec::new(); ny * nz];
    for (t, _) in &tri_faces {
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
    let mut face_of = vec![NO_FACE; grid.len()];
    let threads = thread_count().min(nz).max(1);
    let per = nz.div_ceil(threads);
    let layer = nx * ny;
    std::thread::scope(|sc| {
        for (k, (slab, face_slab)) in dist2.chunks_mut(per * layer).zip(face_of.chunks_mut(per * layer)).enumerate() {
            let tris = &tri_faces;
            sc.spawn(move || {
                let z_lo = k * per;
                let z_hi = z_lo + slab.len() / layer;
                for &(ref t, face) in tris {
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
                                        face_slab[row + x] = face;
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
    let f = dist2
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
        .collect();
    Ok(Field { f, face: face_of })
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

/// Where a field's surface came from, so extracted faces can take over tags and materials:
/// per grid node the nearest source face (`NO_FACE` if none within the band), and the mesh
/// those indices point into.
#[derive(Clone, Copy)]
struct Provenance<'a> {
    face: &'a [u32],
    mesh: &'a PolyMesh,
}

/// Gradient of the trilinear interpolant of the 8 corner values `c` (bit order x, y, z) at the
/// local position `(u, v, w)` in the cell. Uses only this cell's nodes, so near a crease it does
/// not blend in the far side the way a wider stencil does.
fn cell_gradient(c: &[f64; 8], u: f64, v: f64, w: f64, h: f64) -> Vec3 {
    let l = |a: f64| 1.0 - a;
    let gx = (l(v) * l(w)) * (c[1] - c[0]) + (v * l(w)) * (c[3] - c[2]) + (l(v) * w) * (c[5] - c[4]) + (v * w) * (c[7] - c[6]);
    let gy = (l(u) * l(w)) * (c[2] - c[0]) + (u * l(w)) * (c[3] - c[1]) + (l(u) * w) * (c[6] - c[4]) + (u * w) * (c[7] - c[5]);
    let gz = (l(u) * l(v)) * (c[4] - c[0]) + (u * l(v)) * (c[5] - c[1]) + (l(u) * v) * (c[6] - c[2]) + (u * v) * (c[7] - c[3]);
    Vec3::new(gx, gy, gz) * (1.0 / h)
}

/// Point of a cell that best fits the tangent planes at its edge crossings (a regularized
/// least-squares fit, as in dual contouring), kept inside the cell. Falls back to the mass
/// point of the crossings when the planes do not pin it down.
fn qef_vertex(mass: Vec3, hits: &[(Vec3, Vec3)], cell_lo: Vec3, h: f64) -> Vec3 {
    let mut a = [[0.0f64; 3]; 3];
    let mut b = Vec3::ZERO;
    let mut used = 0;
    for &(p, n) in hits {
        let len = n.len();
        if len < 1e-9 {
            continue;
        }
        let n = n * (1.0 / len);
        let nd = [n.x, n.y, n.z];
        for (i, row) in a.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += nd[i] * nd[j];
            }
        }
        b += n * n.dot(p - mass);
        used += 1;
    }
    if used < 2 {
        return mass;
    }
    // Tikhonov term toward the mass point: directions the planes leave free stay put.
    let mu = 0.02;
    for (i, row) in a.iter_mut().enumerate() {
        row[i] += mu;
    }
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-12 {
        return mass;
    }
    let inv = 1.0 / det;
    let c = |r0: usize, r1: usize, c0: usize, c1: usize| a[r0][c0] * a[r1][c1] - a[r0][c1] * a[r1][c0];
    let ai = [
        [c(1, 2, 1, 2) * inv, -c(0, 2, 1, 2) * inv, c(0, 1, 1, 2) * inv],
        [-c(1, 2, 0, 2) * inv, c(0, 2, 0, 2) * inv, -c(0, 1, 0, 2) * inv],
        [c(1, 2, 0, 1) * inv, -c(0, 2, 0, 1) * inv, c(0, 1, 0, 1) * inv],
    ];
    let bd = [b.x, b.y, b.z];
    let y = Vec3::new(
        ai[0][0] * bd[0] + ai[0][1] * bd[1] + ai[0][2] * bd[2],
        ai[1][0] * bd[0] + ai[1][1] * bd[1] + ai[1][2] * bd[2],
        ai[2][0] * bd[0] + ai[2][1] * bd[1] + ai[2][2] * bd[2],
    );
    let p = mass + y;
    Vec3::new(
        p.x.clamp(cell_lo.x, cell_lo.x + h),
        p.y.clamp(cell_lo.y, cell_lo.y + h),
        p.z.clamp(cell_lo.z, cell_lo.z + h),
    )
}

/// Closed, manifold quad mesh of the zero level set of `f` (negative = inside). With `sharp`,
/// cell vertices are fitted to the surface's tangent planes so creases and corners of the field
/// stay crisp instead of being rounded by half a voxel; the connectivity (and so the
/// manifoldness) is the same either way. Faces take the tags and material of the nearest face
/// of `src` when it is given.
fn extract(f: &[f32], grid: &Grid, op_id: u32, tag: &str, src: Option<Provenance>, sharp: bool) -> Result<PolyMesh, String> {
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
    let mut hits: Vec<(Vec3, Vec3)> = Vec::with_capacity(12);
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
                hits.clear();
                let corner_f: [f64; 8] = std::array::from_fn(|k| f[at(cn[k].0, cn[k].1, cn[k].2)] as f64);
                let cell_lo = grid.point(x, y, z);
                for &(a, b) in &CUBE_EDGES {
                    if ((mask >> a) & 1) == ((mask >> b) & 1) {
                        continue;
                    }
                    let (pa, pb) = (grid.point(cn[a].0, cn[a].1, cn[a].2), grid.point(cn[b].0, cn[b].1, cn[b].2));
                    let (fa, fb) = (f[at(cn[a].0, cn[a].1, cn[a].2)] as f64, f[at(cn[b].0, cn[b].1, cn[b].2)] as f64);
                    // Where the field crosses zero between the two nodes (a node exactly on zero counts
                    // as outside); midpoint when the mask repair flipped a node so the field
                    // no longer brackets zero.
                    let real = (fa < 0.0) != (fb < 0.0);
                    let t = if real { (fa / (fa - fb)).clamp(0.02, 0.98) } else { 0.5 };
                    let p = pa.lerp(pb, t);
                    sum += p;
                    if sharp && real {
                        let local = (p - cell_lo) * (1.0 / grid.h);
                        hits.push((p, cell_gradient(&corner_f, local.x, local.y, local.z, grid.h)));
                    }
                }
                let cnt = CUBE_EDGES.iter().filter(|&&(a, b)| ((mask >> a) & 1) != ((mask >> b) & 1)).count();
                if cnt > 0 {
                    let mass = sum / cnt as f64;
                    let v = if sharp { qef_vertex(mass, &hits, grid.point(x, y, z), grid.h) } else { mass };
                    cell_vert[at(x, y, z)] = out.add_vert(v) as u32;
                }
            }
        }
    }
    for z in 1..nz - 1 {
        for y in 1..ny - 1 {
            for x in 1..nx - 1 {
                let i = at(x, y, z);
                let s0 = inside[i];
                // One quad across the edge from node `i` to node `j`.
                let quad = |out: &mut PolyMesh, v: [u32; 4], j: usize| {
                    if v.iter().all(|&k| k != u32::MAX) {
                        let q = if s0 {
                            smallvec![v[0] as usize, v[1] as usize, v[2] as usize, v[3] as usize]
                        } else {
                            smallvec![v[0] as usize, v[3] as usize, v[2] as usize, v[1] as usize]
                        };
                        let fi = out.add_face(q, op_id, Some(tag));
                        if let Some(pv) = src {
                            // The node nearer the surface says which source face this came from.
                            let (a, b) = (pv.face[i], pv.face[j]);
                            let pick = if a != NO_FACE && (b == NO_FACE || f[i].abs() <= f[j].abs()) { a } else { b };
                            if pick != NO_FACE {
                                let sf = &pv.mesh.faces[pick as usize];
                                let nf = &mut out.faces[fi];
                                for t in &sf.tags {
                                    nf.add_tag(t.clone());
                                }
                                nf.mat_id = sf.mat_id;
                            }
                        }
                    }
                };
                if s0 != inside[at(x + 1, y, z)] {
                    quad(&mut out, [cell_vert[at(x, y - 1, z - 1)], cell_vert[at(x, y, z - 1)], cell_vert[at(x, y, z)], cell_vert[at(x, y - 1, z)]], at(x + 1, y, z));
                }
                if s0 != inside[at(x, y + 1, z)] {
                    quad(&mut out, [cell_vert[at(x - 1, y, z - 1)], cell_vert[at(x - 1, y, z)], cell_vert[at(x, y, z)], cell_vert[at(x, y, z - 1)]], at(x, y + 1, z));
                }
                if s0 != inside[at(x, y, z + 1)] {
                    quad(&mut out, [cell_vert[at(x - 1, y - 1, z)], cell_vert[at(x, y - 1, z)], cell_vert[at(x, y, z)], cell_vert[at(x - 1, y, z)]], at(x, y, z + 1));
                }
            }
        }
    }
    if out.faces.is_empty() {
        return Err("the result is empty (the shape vanished, or the voxel size is too coarse)".into());
    }
    Ok(out)
}

/// Extracts the surface with sharp-feature fitting, falling back to the plain (rounder) placement
/// if the fitted mesh folds into itself or is not a valid solid. `from` supplies tags, materials
/// and part settings.
fn extract_checked(f: &[f32], grid: &Grid, op_id: u32, tag: &str, from: &PolyMesh, face: &[u32], sharp: bool) -> Result<PolyMesh, String> {
    let prov = Some(Provenance { face, mesh: from });
    if sharp {
        let m = extract(f, grid, op_id, tag, prov, true)?;
        let ok = crate::invariants::MeshInvariants::compute(&m).is_valid_solid() && !crate::boolean::has_self_intersections(&m);
        if ok {
            return Ok(finish(m, from));
        }
    }
    extract(f, grid, op_id, tag, prov, false).map(|m| finish(m, from))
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
pub fn offset_mesh(mesh: &PolyMesh, distance: f64, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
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
    let fld = mesh_field(&grid, mesh, band).map_err(|e| format!("offset: {e}"))?;
    let (mut f, face) = (fld.f, fld.face);
    let d = distance as f32;
    for v in &mut f {
        *v -= d;
    }
    extract_checked(&f, &grid, op_id, "offset", mesh, &face, sharp).map_err(|e| format!("offset: {e}"))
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
pub fn fillet_mesh(mesh: &PolyMesh, r: f64, mode: FilletMode, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    if !(r.is_finite() && r > 0.0) {
        return Err("fillet: radius must be finite and > 0".into());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, r, 0.15);
    let band = r + 4.0 * h;
    let grid = Grid::covering(&bb, r + 4.0 * h, h, auto).map_err(|e| format!("fillet: {e}"))?;
    let fld = mesh_field(&grid, mesh, band).map_err(|e| format!("fillet: {e}"))?;
    let (mut f, face) = (fld.f, fld.face);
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
    extract_checked(&f, &grid, op_id, "fillet", mesh, &face, sharp).map_err(|e| format!("fillet: {e}"))
}

/// A place where a join is sharper than a requested fillet radius.
#[derive(Debug, Clone, PartialEq)]
pub struct FilletGap {
    /// Centre of the cluster, in model units.
    pub location: [f64; 3],
    /// Material a fillet of the checked radius would add there (mm^3 in mm models).
    pub volume: f64,
}

/// Result of [`fillet_gaps`].
#[derive(Debug, Clone, Default)]
pub struct FilletReport {
    /// Everything a closing at the checked radius would add, including clusters too small to list.
    pub total_volume: f64,
    /// Number of listed-size clusters found; `gaps` holds the largest few.
    pub count: usize,
    /// Largest first.
    pub gaps: Vec<FilletGap>,
    pub voxel: f64,
}

/// Finds the joins of `mesh` that are sharper than radius `r`: the places a closing of that radius
/// (a fillet of every inside corner and narrow slot) would add material. A join that already has a
/// fillet of at least `r` adds nothing. Resolution-limited: `r` should be at least ~3 voxels, and
/// additions thinner than three quarters of a voxel are ignored as grid noise.
pub fn fillet_gaps(mesh: &PolyMesh, r: f64, voxel: f64, max_gaps: usize) -> Result<FilletReport, String> {
    fillet_gaps_limited(mesh, r, voxel, max_gaps, (MAX_VOXELS, MAX_VOXELS / 4, 400_000_000))
}

/// [`fillet_gaps`] with its size limits explicit: `(nodes in one grid, nodes in one tile, nodes in all tiles)`. A part
/// that needs more than one grid's worth of nodes is checked tile by tile on the same global grid, each tile with
/// enough margin round it that the closing is right inside its core, so the result does not depend on the tiling.
fn fillet_gaps_limited(mesh: &PolyMesh, r: f64, voxel: f64, max_gaps: usize, limits: (usize, usize, usize)) -> Result<FilletReport, String> {
    let (single_max, tile_max, work_max) = limits;
    if !(r.is_finite() && r > 0.0) {
        return Err("fillet check: radius must be finite and > 0".into());
    }
    let bb = mesh.aabb();
    if !bb.is_valid() {
        return Err("fillet check: empty or invalid geometry".into());
    }
    let (mut h, auto) = pick_voxel(&bb, voxel, r, 0.25);
    // The auto spacing is never finer than 1/220 of the longest side, which for a big part reads no gap at all (a pass).
    // The check can be tiled, so it asks for the spacing the radius needs instead.
    if auto && h > r / 3.0 * (1.0 + 1e-9) {
        h = 0.25 * r;
    }
    if h > r / 3.0 * (1.0 + 1e-9) {
        return Err(format!(
            "fillet check: radius {r:.3} is under 3 grid cells (voxel {h:.3}); use a radius of at least {:.3} or a smaller voxel",
            3.0 * h
        ));
    }
    let band = r + 4.0 * h;
    // The global grid: what one grid would be if it could be built.
    let margin = r + 4.0 * h;
    let size = bb.size() + Vec3::splat(2.0 * margin);
    let n_all = [((size.x / h).ceil() as usize).saturating_add(1), ((size.y / h).ceil() as usize).saturating_add(1), ((size.z / h).ceil() as usize).saturating_add(1)];
    let total = n_all[0].saturating_mul(n_all[1]).saturating_mul(n_all[2]);
    if total > work_max {
        return Err(format!(
            "fillet check: this part needs {total} grid nodes at voxel {h:.3} for radius {r:.3}, over the limit of {work_max}; check it in smaller pieces"
        ));
    }
    let origin = bb.min - Vec3::splat(margin);
    // Tiles: halve the longest axis of the core until a tile and its margin fit.
    let ring = ((2.0 * r + 6.0 * h) / h).ceil() as usize;
    let mut core = n_all.map(|n| n.max(1));
    if total > single_max {
        loop {
            let nodes = core.iter().fold(1usize, |acc, &c| acc.saturating_mul(c.saturating_add(2 * ring)));
            if nodes <= tile_max {
                break;
            }
            // The ring alone is bigger than a tile can be: tiling would make a tile per node.
            if core.iter().all(|&c| c <= 4) {
                return Err(format!("fillet check: radius {r:.3} needs a ring of {ring} cells round every tile, too many for the tile size; check the part in smaller pieces"));
            }
            let ax = (0..3).max_by_key(|&a| core[a]).unwrap_or(0);
            core[ax] = core[ax].div_ceil(2);
        }
    }
    let mut tiles: Vec<([usize; 3], [usize; 3])> = Vec::new();
    for lz in (0..n_all[2]).step_by(core[2]) {
        for ly in (0..n_all[1]).step_by(core[1]) {
            for lx in (0..n_all[0]).step_by(core[0]) {
                tiles.push(([lx, ly, lz], [(lx + core[0]).min(n_all[0]), (ly + core[1]).min(n_all[1]), (lz + core[2]).min(n_all[2])]));
            }
        }
    }
    let rf = r as f32;
    let tol = 0.75 * h as f32;
    let cell = (2.0 * r).max(2.0 * h);
    let key = |p: Vec3| ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64, (p.z / cell).floor() as i64);
    let mut clusters: std::collections::HashMap<(i64, i64, i64), (usize, Vec3)> = std::collections::HashMap::new();
    let mut added = 0usize;
    for (lo, hi) in tiles {
        // The tile's grid: its core plus the ring, cut at the global grid's edge.
        let g0 = [lo[0].saturating_sub(ring), lo[1].saturating_sub(ring), lo[2].saturating_sub(ring)];
        let g1 = [(hi[0] + ring).min(n_all[0]), (hi[1] + ring).min(n_all[1]), (hi[2] + ring).min(n_all[2])];
        let grid = Grid { origin: origin + Vec3::new(g0[0] as f64, g0[1] as f64, g0[2] as f64) * h, h, n: [g1[0] - g0[0], g1[1] - g0[1], g1[2] - g0[2]] };
        let f0 = mesh_field(&grid, mesh, band).map_err(|e| format!("fillet check: {e}"))?.f;
        let mut f = f0.clone();
        // Grow by r, restore true distances, shrink by r: the closed shape.
        f.iter_mut().for_each(|v| *v -= rf);
        redistance(&mut f, &grid, band);
        f.iter_mut().for_each(|v| *v += rf);
        let [nx, ny, _] = grid.n;
        for (i, (&a, &c)) in f0.iter().zip(&f).enumerate() {
            // Outside the original by at least a voxel's worth, but inside the closed shape.
            if a >= tol && c < 0.0 {
                let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
                // Only the core counts: the ring is there so the closing is right, and the next tile owns it.
                if x + g0[0] < lo[0] || x + g0[0] >= hi[0] || y + g0[1] < lo[1] || y + g0[1] >= hi[1] || z + g0[2] < lo[2] || z + g0[2] >= hi[2] {
                    continue;
                }
                added += 1;
                let p = grid.point(x, y, z);
                let e = clusters.entry(key(p)).or_insert((0, Vec3::ZERO));
                e.0 += 1;
                e.1 += p;
            }
        }
    }
    // One gap that straddles a cell boundary must not split into pieces that each fall below the
    // size filter: merge cells that touch (26-neighbourhood) before filtering.
    let keys: Vec<(i64, i64, i64)> = clusters.keys().copied().collect();
    let index: std::collections::HashMap<(i64, i64, i64), usize> = keys.iter().enumerate().map(|(i, k)| (*k, i)).collect();
    let mut parent: Vec<usize> = (0..keys.len()).collect();
    fn root(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    for (i, k) in keys.iter().enumerate() {
        for (dx, dy, dz) in (-1..=1).flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| (x, y, z)))) {
            if let Some(&j) = index.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                if a != b {
                    parent[a] = b;
                }
            }
        }
    }
    // Volume is the whole merged gap; the location is the densest cell's centroid, so it is a point
    // on the join (the centroid of a ring-shaped gap would sit on the post's axis, in empty space).
    let mut merged: std::collections::HashMap<usize, (usize, usize, Vec3)> = std::collections::HashMap::new();
    for (i, k) in keys.iter().enumerate() {
        let (n, sum) = clusters[k];
        let e = merged.entry(root(&mut parent, i)).or_insert((0, 0, Vec3::ZERO));
        e.0 += n;
        if n > e.1 {
            e.1 = n;
            e.2 = sum / n as f64;
        }
    }
    let vox_vol = h * h * h;
    let min_cluster = 0.05 * r * r * r;
    let mut gaps: Vec<FilletGap> = merged
        .into_values()
        .map(|(n, _, at)| FilletGap { location: at.to_array(), volume: n as f64 * vox_vol })
        .filter(|g| g.volume >= min_cluster)
        .collect();
    gaps.sort_by(|a, b| b.volume.total_cmp(&a.volume).then_with(|| a.location.partial_cmp(&b.location).unwrap_or(std::cmp::Ordering::Equal)));
    let count = gaps.len();
    gaps.truncate(max_gaps);
    Ok(FilletReport { total_volume: added as f64 * vox_vol, count, gaps, voxel: h })
}

/// Smooth union (`cut = false`) or smooth subtraction (`cut = true`) of `b` with `a`: the two
/// surfaces meet through a blend of radius about `k`, like fused clay.
pub fn smooth_blend(a: &PolyMesh, b: &PolyMesh, k: f64, cut: bool, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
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
    let fa = mesh_field(&grid, a, band).map_err(|e| format!("{name}: {e}"))?;
    let fb = mesh_field(&grid, b, band).map_err(|e| format!("{name}: {e}"))?;
    // One source mesh holding a's faces then b's, so face ids and material ids line up.
    let na = a.faces.len() as u32;
    let mut source = a.clone();
    source.append_mesh(b);
    let (mut f, fbv) = (fa.f, fb.f);
    let mut face = fa.face;
    let kf = k as f32;
    for (i, (x, &y)) in f.iter_mut().zip(&fbv).enumerate() {
        // Each node takes the tags of whichever shape it is nearer to.
        let fb_id = if fb.face[i] == NO_FACE { NO_FACE } else { fb.face[i] + na };
        if face[i] == NO_FACE || (fb_id != NO_FACE && y.abs() < x.abs()) {
            face[i] = fb_id;
        }
        // Polynomial smooth minimum; subtraction is the smooth maximum of a and -b.
        let (p, q) = if cut { (-*x, y) } else { (*x, y) };
        let t = (kf - (p - q).abs()).max(0.0) / kf;
        let m = p.min(q) - t * t * kf * 0.25;
        *x = if cut { -m } else { m };
    }
    extract_checked(&f, &grid, op_id, name, &source, &face, sharp).map_err(|e| format!("{name}: {e}"))
}

/// Cuts (`raise = false`) or builds up (`raise = true`) only the part of `tool` that lies within
/// `depth` of `a`'s surface: engraving or embossing text, a logo or a pattern onto a curved
/// part. `tool` is usually a long prism (for example `text3d` with a large depth) that runs
/// through the surface; the surface decides how far it goes. No boolean is involved, so
/// coincident faces and grazing seams cannot break it.
pub fn surface_feature(a: &PolyMesh, tool: &PolyMesh, depth: f64, raise: bool, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    let name = if raise { "emboss" } else { "engrave" };
    if !(depth.is_finite() && depth > 0.0) {
        return Err(format!("{name}: depth must be finite and > 0"));
    }
    let bb = a.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, depth, 0.2);
    let band = depth + 3.0 * h;
    let grid = Grid::covering(&bb, if raise { depth } else { 0.0 } + 3.0 * h, h, auto).map_err(|e| format!("{name}: {e}"))?;
    let fa = mesh_field(&grid, a, band).map_err(|e| format!("{name}: {e}"))?;
    let ft = mesh_field(&grid, tool, 2.5 * h).map_err(|e| format!("{name}: tool: {e}"))?.f;
    let (mut fa, face) = (fa.f, fa.face);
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
    extract_checked(&fa, &grid, op_id, name, a, &face, sharp).map_err(|e| format!("{name}: {e}"))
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

/// Trilinear value of the node field `f` at world point `p` (clamped to the grid).
fn sample_field(f: &[f32], grid: &Grid, p: Vec3) -> f64 {
    let [nx, ny, nz] = grid.n;
    let g = (p - grid.origin) * (1.0 / grid.h);
    let cl = |v: f64, n: usize| v.clamp(0.0, (n - 1) as f64 - 1e-9);
    let (gx, gy, gz) = (cl(g.x, nx), cl(g.y, ny), cl(g.z, nz));
    let (x0, y0, z0) = (gx.floor() as usize, gy.floor() as usize, gz.floor() as usize);
    let (u, v, w) = (gx - x0 as f64, gy - y0 as f64, gz - z0 as f64);
    let at = |x: usize, y: usize, z: usize| f[(z * ny + y) * nx + x] as f64;
    let c = |dz: usize, dy: usize| at(x0, y0 + dy, z0 + dz) * (1.0 - u) + at(x0 + 1, y0 + dy, z0 + dz) * u;
    let lo = c(0, 0) * (1.0 - v) + c(0, 1) * v;
    let hi = c(1, 0) * (1.0 - v) + c(1, 1) * v;
    lo * (1.0 - w) + hi * w
}

/// Unit direction of increasing `f` at node `(x, y, z)` by central differences.
fn node_direction(f: &[f32], grid: &Grid, x: usize, y: usize, z: usize) -> Option<Vec3> {
    let [nx, ny, nz] = grid.n;
    let at = |x: usize, y: usize, z: usize| f[(z * ny + y) * nx + x] as f64;
    let g = Vec3::new(
        at((x + 1).min(nx - 1), y, z) - at(x.saturating_sub(1), y, z),
        at(x, (y + 1).min(ny - 1), z) - at(x, y.saturating_sub(1), z),
        at(x, y, (z + 1).min(nz - 1)) - at(x, y, z.saturating_sub(1)),
    );
    let len = g.len();
    (len > 1e-9).then(|| g * (1.0 / len))
}

/// A plate that follows the surface of `bone`: the part of the bone's skin, between `embed` under
/// the surface and `thickness` above it, whose nearest surface point lies inside `outline` (a
/// prism that runs through the surface; its footprint on the surface is what counts). The result is the plate alone, a closed solid of constant
/// thickness conforming to the bone; add it to the bone's part or print it separately. `embed`
/// sinks the underside a little into the bone so the two overlap and fuse instead of just
/// touching. Faces take the nearest bone face's tags (plus `glue_plate`).
pub fn glue_plate(bone: &PolyMesh, outline: &PolyMesh, thickness: f64, embed: f64, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    if !(thickness.is_finite() && thickness > 0.0 && embed.is_finite() && embed >= 0.0) {
        return Err("glue_plate: thickness must be > 0 and embed >= 0".into());
    }
    let bb = bone.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, thickness, 0.2);
    let band = thickness + embed + 3.0 * h;
    let grid = Grid::covering(&bb, thickness + 3.0 * h, h, auto).map_err(|e| format!("glue_plate: {e}"))?;
    let fa = mesh_field(&grid, bone, band).map_err(|e| format!("glue_plate: {e}"))?;
    let ft = mesh_field(&grid, outline, 2.5 * h).map_err(|e| format!("glue_plate: outline: {e}"))?.f;
    let (t, e) = (thickness as f32, embed as f32);
    let [nx, ny, _] = grid.n;
    let fav = fa.f;
    let mut f = vec![0.0f32; fav.len()];
    for (i, out) in f.iter_mut().enumerate() {
        // Between `embed` under and `thickness` over the surface.
        let shell = (-fav[i] - e).max(fav[i] - t);
        if shell >= 2.0 * grid.h as f32 {
            *out = shell; // well outside the plate: only the sign matters
            continue;
        }
        // The outline is projected along the surface normal, not along the prism: a point is in
        // the plate when the nearest surface point is inside the outline. The plate's edges are
        // then perpendicular to the bone, at constant thickness, even where the surface is steep
        // (a straight cut slices a steep surface at a glancing angle and leaves slivers).
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let inside = match node_direction(&fav, &grid, x, y, z) {
            Some(dir) => {
                let q = grid.point(x, y, z) - dir * fav[i] as f64;
                sample_field(&ft, &grid, q) as f32
            }
            None => ft[i],
        };
        *out = inside.max(shell);
    }
    extract_checked(&f, &grid, op_id, "glue_plate", bone, &fa.face, sharp).map_err(|e| format!("glue_plate: {e}"))
}

/// Cuts `part` back so that nothing of it comes within `distance` of any of `neighbours`, except
/// inside `keep` (a region where contact is wanted, such as a glue band), which is left as it was.
/// Resolution-limited like the other field operations: the gap is met to about a voxel.
pub fn setback_mesh(
    part: &PolyMesh,
    neighbours: &[&PolyMesh],
    distance: f64,
    keep: Option<&PolyMesh>,
    voxel: f64,
    sharp: bool,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err("setback: distance must be finite and > 0".into());
    }
    let bb = part.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, distance, 1.0 / 3.0);
    let band = distance + 3.0 * h;
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("setback: {e}"))?;
    let fa = mesh_field(&grid, part, band).map_err(|e| format!("setback: {e}"))?;
    // Nearest signed distance over the neighbours, folded one at a time to hold one field at once.
    let reach = {
        let mut r = bb;
        r.min = r.min - Vec3::splat(band);
        r.max += Vec3::splat(band);
        r
    };
    let mut near = vec![band as f32; grid.len()];
    let mut used = 0usize;
    for nb in neighbours {
        let nbb = nb.aabb();
        if !nbb.is_valid() || !reach.overlaps(&nbb, 0.0) {
            continue;
        }
        let nf = mesh_field(&grid, nb, band).map_err(|e| format!("setback: neighbour: {e}"))?.f;
        for (m, &v) in near.iter_mut().zip(&nf) {
            *m = m.min(v);
        }
        used += 1;
    }
    if used == 0 {
        return Ok(part.clone());
    }
    let keepf = match keep {
        Some(k) => Some(mesh_field(&grid, k, 2.5 * h).map_err(|e| format!("setback: keep region: {e}"))?.f),
        None => None,
    };
    let d = distance as f32;
    // The region to take away: within `distance` of a neighbour and outside the kept region (negative inside).
    let mut cutter = near;
    for (i, x) in cutter.iter_mut().enumerate() {
        *x -= d;
        if let Some(kf) = &keepf {
            *x = x.max(-kf[i]);
        }
    }
    drop(keepf);
    // Hybrid: cut that region out of the original mesh with a boolean, so everywhere the cutter does not reach the part
    // is exactly as it was (no voxel wobble, no extra faces). The cutter is boxed in a little past the part so it is a
    // closed solid. If the boolean or the result is not clean, fall back to the all-field result below.
    let slab = {
        let mut b = bb;
        b.min = b.min - Vec3::splat(h);
        b.max += Vec3::splat(h);
        b
    };
    let [nx, ny, _] = grid.n;
    // (Boxing it in changes nothing the fallback sees: the part's own field is positive out there.)
    for (i, x) in cutter.iter_mut().enumerate() {
        let p = grid.point(i % nx, (i / nx) % ny, i / (nx * ny));
        let out = (slab.min.x - p.x).max(p.x - slab.max.x).max(slab.min.y - p.y).max(p.y - slab.max.y).max(slab.min.z - p.z).max(p.z - slab.max.z);
        *x = x.max(out as f32);
    }
    // The cutter's faces take the nearest part face's tags and material, so the new cut surface reads as the part.
    let exact = extract(&cutter, &grid, op_id, "setback", Some(Provenance { face: &fa.face, mesh: part }), false).ok().filter(|c| crate::invariants::MeshInvariants::compute(c).is_valid_solid()).and_then(|c| {
        let out = crate::boolean::boolean_op(part, &c, crate::boolean::BoolOp::Difference, Some("setback"), op_id).ok()?;
        (crate::invariants::MeshInvariants::compute(&out).is_valid_solid() && !out.faces.is_empty()).then_some(out)
    });
    // The cut surface is the part's own material: a part of one material id gives that id to the faces the cut made.
    let exact = exact.map(|mut out| {
        if let Some(first) = part.faces.first().map(|f| f.mat_id) {
            if part.faces.iter().all(|f| f.mat_id == first) {
                for f in &mut out.faces {
                    if f.tags.iter().any(|t| t.as_str() == "setback") {
                        f.mat_id = first;
                    }
                }
            }
        }
        out.materials = part.materials.clone();
        out
    });
    if let Some(out) = exact {
        return Ok(out);
    }
    let mut f = fa.f;
    for (x, c) in f.iter_mut().zip(&cutter) {
        *x = x.max(-*c);
    }
    extract_checked(&f, &grid, op_id, "setback", part, &fa.face, sharp).map_err(|e| format!("setback: {e}"))
}

/// Shape of a lattice: unit `cell`, `strut` thickness, outer skin `shell` (0 = none) and pattern.
#[derive(Clone, Copy, Debug)]
pub struct LatticeSpec {
    pub cell: f64,
    pub strut: f64,
    pub shell: f64,
    pub kind: LatticeKind,
}

/// Fills the solid with a lattice of unit `cell`: struts (or a gyroid sheet) of thickness `strut`,
/// plus an unbroken outer skin `shell` thick (0 = none, so the lattice is cut open at the surface).
pub fn lattice_mesh(mesh: &PolyMesh, spec: &LatticeSpec, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    lattice_impl(mesh, spec, None, voxel, sharp, op_id)
}

/// A lattice whose strut thickness changes linearly along `axis` (0 = x, 1 = y, 2 = z) from
/// `spec.strut` at the low end of the part to `strut_end` at the high end: stiffer where thicker.
pub fn graded_lattice_mesh(
    mesh: &PolyMesh,
    spec: &LatticeSpec,
    axis: usize,
    strut_end: f64,
    voxel: f64,
    sharp: bool,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if axis > 2 {
        return Err("lattice: grade axis must be 0, 1 or 2".into());
    }
    if !(strut_end.is_finite() && strut_end > 0.0 && strut_end < spec.cell) {
        return Err("lattice: the end strut must be > 0 and smaller than the cell".into());
    }
    lattice_impl(mesh, spec, Some((axis, strut_end)), voxel, sharp, op_id)
}

/// Value of the lattice implicit at `p` (negative inside the material): struts or a gyroid sheet of thickness `strut`
/// in cells of size `cell`. Shared by the geometry and by the stiffness estimate so the two always agree.
pub fn lattice_value(kind: LatticeKind, cell: f64, strut: f64, p: Vec3) -> f64 {
    let two_pi = std::f64::consts::TAU;
    match kind {
        LatticeKind::Cubic => {
            let wrap = |v: f64| v - cell * (v / cell).round();
            let (a, b, c) = (wrap(p.x), wrap(p.y), wrap(p.z));
            (b.hypot(c)).min(a.hypot(c)).min(a.hypot(b)) - 0.5 * strut
        }
        LatticeKind::Gyroid => {
            let (u, w, s) = (two_pi * p.x / cell, two_pi * p.y / cell, two_pi * p.z / cell);
            let g = u.sin() * w.cos() + w.sin() * s.cos() + s.sin() * u.cos();
            // |grad g| is about 1.2 * 2pi / cell on average: scale g to roughly a distance.
            g.abs() * cell / (two_pi * 1.2) - 0.5 * strut
        }
    }
}

fn lattice_impl(
    mesh: &PolyMesh,
    spec: &LatticeSpec,
    grade: Option<(usize, f64)>,
    voxel: f64,
    sharp: bool,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let LatticeSpec { cell, strut: strut0, shell, kind } = *spec;
    if !(cell.is_finite() && cell > 0.0 && strut0.is_finite() && strut0 > 0.0 && shell.is_finite() && shell >= 0.0) {
        return Err("lattice: cell and strut must be > 0 and shell >= 0".into());
    }
    if strut0 >= cell {
        return Err("lattice: strut must be smaller than cell".into());
    }
    let strut_max = strut0.max(grade.map_or(0.0, |g| g.1));
    let strut_min = strut0.min(grade.map_or(f64::INFINITY, |g| g.1));
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, strut_min, 1.0 / 3.0);
    let band = shell.max(strut_max) + 3.0 * h;
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("lattice: {e}"))?;
    let fld = mesh_field(&grid, mesh, band).map_err(|e| format!("lattice: {e}"))?;
    let (mut f, face) = (fld.f, fld.face);
    let [nx, ny, _] = grid.n;
    for (i, v) in f.iter_mut().enumerate() {
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let p = grid.point(x, y, z) - bb.min;
        let strut = match grade {
            None => strut0,
            Some((axis, end)) => {
                let c = [p.x, p.y, p.z][axis];
                let span = [bb.size().x, bb.size().y, bb.size().z][axis].max(1e-9);
                strut0 + (end - strut0) * (c / span).clamp(0.0, 1.0)
            }
        };
        let lat = lattice_value(kind, cell, strut, p);
        let body = *v as f64;
        // Inside the body, keep the lattice, plus a skin of `shell` under the surface.
        let skin = -body - shell;
        let keep = if shell > 0.0 { lat.min(skin) } else { lat };
        *v = body.max(keep) as f32;
    }
    extract_checked(&f, &grid, op_id, "lattice", mesh, &face, sharp).map_err(|e| format!("lattice: {e}"))
}

/// A hollow shell: the solid keeps only the material within `t` of its surface, where the wall
/// thickness `t` runs linearly from `t_start` at the low end of the part along `axis` (0 x, 1 y,
/// 2 z) to `t_end` at the high end. The inside is a closed void, so add a drain hole before
/// printing in resin or powder.
pub fn shell_mesh(mesh: &PolyMesh, t_start: f64, t_end: f64, axis: usize, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    if axis > 2 {
        return Err("shell: axis must be 0, 1 or 2".into());
    }
    if !(t_start.is_finite() && t_end.is_finite() && t_start > 0.0 && t_end > 0.0) {
        return Err("shell: wall thicknesses must be > 0".into());
    }
    let bb = mesh.aabb();
    let (t_min, t_max) = (t_start.min(t_end), t_start.max(t_end));
    let (h, auto) = pick_voxel(&bb, voxel, t_min, 1.0 / 3.0);
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("shell: {e}"))?;
    let fld = mesh_field(&grid, mesh, t_max + 3.0 * h).map_err(|e| format!("shell: {e}"))?;
    let (mut f, face) = (fld.f, fld.face);
    let [nx, ny, _] = grid.n;
    let span = [bb.size().x, bb.size().y, bb.size().z][axis].max(1e-9);
    for (i, v) in f.iter_mut().enumerate() {
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let p = grid.point(x, y, z) - bb.min;
        let c = [p.x, p.y, p.z][axis];
        let t = t_start + (t_end - t_start) * (c / span).clamp(0.0, 1.0);
        let body = *v as f64;
        // Keep what lies inside the body and no deeper than `t`.
        *v = body.max(-body - t) as f32;
    }
    extract_checked(&f, &grid, op_id, "shell", mesh, &face, sharp).map_err(|e| format!("shell: {e}"))
}

/// Wall thickness measured at every face of a closed solid.
#[derive(Debug, Clone)]
pub struct ThicknessMap {
    /// Per face: how far the material runs inward along the face normal before leaving it, mm.
    /// Capped at `cap`.
    pub per_face: Vec<f32>,
    pub cap: f64,
    /// Voxel size used, mm; readings are good to about half of it.
    pub voxel: f64,
    /// Faces whose inward ray did not leave the material within `cap`.
    pub capped: usize,
}

/// Measures wall thickness at each face by marching inward along its normal through the distance
/// field until the material ends. Accurate to about half a voxel; walls thicker than `cap` read
/// `cap` and are counted in `capped`.
pub fn thickness_map(mesh: &PolyMesh, cap: f64, voxel: f64) -> Result<ThicknessMap, String> {
    if !(cap.is_finite() && cap > 0.0) {
        return Err("thickness: the cap must be > 0".into());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, 0.0, 1.0);
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("thickness: {e}"))?;
    // Only the sign and the zero crossing matter, so a thin band is enough (and much faster).
    let fld = mesh_field(&grid, mesh, 3.0 * h).map_err(|e| format!("thickness: {e}"))?;
    let step = h * 0.5;
    let mut per_face = Vec::with_capacity(mesh.faces.len());
    let mut capped = 0usize;
    for fi in 0..mesh.faces.len() {
        let vs = &mesh.faces[fi].verts;
        let c = vs.iter().fold(Vec3::ZERO, |a, &v| a + mesh.verts[v]) * (1.0 / vs.len().max(1) as f64);
        let n = mesh.face_normal(fi);
        if n.len_sq() < 0.5 {
            per_face.push(f32::NAN);
            continue;
        }
        // Start a little inside so the start point is on the material side of the face.
        let inward = -n.normalized();
        let mut prev = (0.0, -step * 0.5);
        let mut t = step * 0.5;
        let mut found = None;
        while t <= cap {
            let d = sample_field(&fld.f, &grid, c + inward * t);
            if d >= 0.0 {
                // Linear interpolation of the zero crossing between the last two samples.
                let (pd, pt) = prev;
                let frac = if d - pd > 1e-12 { (-pd / (d - pd)).clamp(0.0, 1.0) } else { 1.0 };
                found = Some(pt + (t - pt) * frac);
                break;
            }
            prev = (d, t);
            t += step;
        }
        match found {
            Some(v) => per_face.push(v.max(0.0) as f32),
            None => {
                capped += 1;
                per_face.push(cap as f32);
            }
        }
    }
    Ok(ThicknessMap { per_face, cap, voxel: h, capped })
}

/// A sleeve that follows the part's outside: material from `gap` to `gap + thickness` away from the
/// surface. With a gap this is a cover or glove that fits over the part; with `gap` 0 it is a skin
/// around it. The result closes around the part (it is a hollow shell), so split it with
/// `split_with_keys` to get something that can be fitted.
pub fn wrap_mesh(mesh: &PolyMesh, gap: f64, thickness: f64, voxel: f64, sharp: bool, op_id: u32) -> Result<PolyMesh, String> {
    if !(gap.is_finite() && gap >= 0.0 && thickness.is_finite() && thickness > 0.0) {
        return Err("wrap: gap must be >= 0 and thickness > 0".into());
    }
    let bb = mesh.aabb();
    let (h, auto) = pick_voxel(&bb, voxel, thickness, 1.0 / 3.0);
    let outer = gap + thickness;
    let grid = Grid::covering(&bb, outer + 3.0 * h, h, auto).map_err(|e| format!("wrap: {e}"))?;
    let fld = mesh_field(&grid, mesh, outer + 3.0 * h).map_err(|e| format!("wrap: {e}"))?;
    let (mut f, face) = (fld.f, fld.face);
    for v in &mut f {
        let d = *v as f64;
        // Inside the outer offset and outside the inner one.
        *v = (d - outer).max(gap - d) as f32;
    }
    extract_checked(&f, &grid, op_id, "wrap", mesh, &face, sharp).map_err(|e| format!("wrap: {e}"))
}

/// Concentric layers under a surface, outermost first. `thickness[i]` is `(start, end)`: the layer's depth at the low
/// and high end of the part along `axis`. The result has one solid per layer plus a last one for the core that is
/// left inside. All are cut from one distance field, so neighbours share their boundary and the volumes add up to
/// the body; each layer is a closed solid (a hollow shell for the outer ones).
pub fn layer_stack_mesh(mesh: &PolyMesh, thickness: &[(f64, f64)], axis: usize, voxel: f64, sharp: bool, op_id: u32) -> Result<Vec<PolyMesh>, String> {
    if axis > 2 {
        return Err("layers: axis must be 0, 1 or 2".into());
    }
    if thickness.is_empty() {
        return Err("layers: give at least one layer".into());
    }
    if thickness.iter().any(|&(a, b)| !(a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0)) {
        return Err("layers: every thickness must be > 0".into());
    }
    let bb = mesh.aabb();
    let t_min = thickness.iter().map(|&(a, b)| a.min(b)).fold(f64::INFINITY, f64::min);
    let depth_max: f64 = thickness.iter().map(|&(a, b)| a.max(b)).sum();
    let (h, auto) = pick_voxel(&bb, voxel, t_min, 1.0 / 3.0);
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("layers: {e}"))?;
    let fld = mesh_field(&grid, mesh, depth_max + 3.0 * h).map_err(|e| format!("layers: {e}"))?;
    let (body, face) = (fld.f, fld.face);
    let [nx, ny, _] = grid.n;
    let span = [bb.size().x, bb.size().y, bb.size().z][axis].max(1e-9);
    // Cumulative depth at every voxel for the layer boundaries 0, D1, D2 ... Dn.
    let mut out = Vec::with_capacity(thickness.len() + 1);
    let mut f = vec![0f32; body.len()];
    for k in 0..=thickness.len() {
        for (i, v) in f.iter_mut().enumerate() {
            let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
            let p = grid.point(x, y, z) - bb.min;
            let c = [p.x, p.y, p.z][axis];
            let t = (c / span).clamp(0.0, 1.0);
            let depth = |upto: usize| -> f64 { thickness[..upto].iter().map(|&(a, b)| a + (b - a) * t).sum() };
            let b = body[i] as f64;
            let (lo, hi) = (depth(k), if k < thickness.len() { Some(depth(k + 1)) } else { None });
            // Inside the body, at least `lo` deep and (for a layer) no deeper than `hi`.
            let inner = lo + b;
            *v = match hi {
                Some(hi) => inner.max(-b - hi),
                None => inner,
            } as f32;
        }
        let name = if k < thickness.len() { "layer" } else { "core" };
        out.push(extract_checked(&f, &grid, op_id, name, mesh, &face, sharp).map_err(|e| format!("layers: layer {} failed: {e}", k + 1))?);
    }
    Ok(out)
}

/// Outline of a woven patch on the interface plane.
#[derive(Debug, Clone, Copy)]
pub enum PatchShape {
    /// Half the width and half the length.
    Rect { half: [f64; 2] },
    Round { radius: f64 },
}

/// Distance from `p` to the segment `a`-`b`.
fn point_segment_dist(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let l2 = ab.len_sq();
    let t = if l2 > 0.0 { ((p - a).dot(ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p - (a + ab * t)).len()
}

/// A solid tube of `radius` around the union of several polylines (a wire's path at several poses, say). It is made
/// from one distance field, so the near-coincident surfaces of tubes that differ by a hair do not meet in a boolean.
/// The surface is within about half a voxel of the exact tube; `voxel` 0 picks a sixth of the radius.
pub fn swept_tube_mesh(paths: &[Vec<Vec3>], radius: f64, voxel: f64, op_id: u32) -> Result<PolyMesh, String> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err("swept tube: radius must be above zero".into());
    }
    let mut bb = Aabb::empty();
    let mut segs: Vec<(Vec3, Vec3)> = Vec::new();
    for p in paths {
        for w in p.windows(2) {
            segs.push((w[0], w[1]));
        }
        for q in p {
            if !(q.x.is_finite() && q.y.is_finite() && q.z.is_finite()) {
                return Err("swept tube: a path point is not finite".into());
            }
            bb.include(*q);
        }
    }
    if segs.is_empty() {
        return Err("swept tube: needs a path of at least two points".into());
    }
    let (h, auto) = pick_voxel(&bb, voxel, radius, 1.0 / 6.0);
    let grid = Grid::covering(&bb, radius + 3.0 * h, h, auto).map_err(|e| format!("swept tube: {e}"))?;
    let [nx, ny, nz] = grid.n;
    let mut f = vec![0f32; nx * ny * nz];
    for (i, v) in f.iter_mut().enumerate() {
        let p = grid.point(i % nx, (i / nx) % ny, i / (nx * ny));
        let d = segs.iter().map(|(a, b)| point_segment_dist(p, *a, *b)).fold(f64::INFINITY, f64::min);
        *v = (d - radius) as f32;
    }
    let m = extract(&f, &grid, op_id, "swept_tube", None, false).map_err(|e| format!("swept tube: {e}"))?;
    if !crate::invariants::MeshInvariants::compute(&m).is_valid_solid() {
        return Err("swept tube: the tube did not come out as a closed solid; try another voxel size".into());
    }
    Ok(m)
}

/// A woven transition patch standing on a flat interface: `origin` is on the rigid surface, `frame.2` points into the soft side.
#[derive(Debug, Clone, Copy)]
pub struct PatchSpec {
    pub origin: Vec3,
    pub frame: (Vec3, Vec3, Vec3),
    pub shape: PatchShape,
    /// Size of one gyroid cell, mm.
    pub cell: f64,
    /// How far into the soft side the weave reaches, mm.
    pub depth: f64,
    /// How far it reaches back into the rigid solid so the two join cleanly, mm.
    pub reach: f64,
    /// World point the gyroid phase counts from, so the weave lines up with an infill gyroid cut from a part whose
    /// bounding box starts there. `None` counts from the patch's own origin.
    pub phase: Option<Vec3>,
    /// The cut level reached at `depth` (the rigid network is gone at 1.5 and above). Matching an infill sheet of
    /// half-width `s` ends the weave at `s`, so the rigid network meets the soft sheet there.
    pub end_cut: f64,
}

/// A gyroid network that is solid rigid material at the interface and thins out to nothing `depth` mm into the soft
/// side, so the soft material is locked into the rigid one by its shape and not glued. Both run through the patch as
/// connected networks. Union the result with the rigid solid and take it out of the soft one. Returns the patch and
/// the voxel size used.
pub fn blend_patch_mesh(spec: &PatchSpec, voxel: f64, op_id: u32, follow: Option<&PolyMesh>) -> Result<(PolyMesh, f64), String> {
    let PatchSpec { origin, frame: (fu, fv, fn_), shape, cell, depth, reach, phase, end_cut } = *spec;
    let (hx, hy) = match shape {
        PatchShape::Rect { half } => (half[0], half[1]),
        PatchShape::Round { radius } => (radius, radius),
    };
    if !([cell, depth, reach, hx, hy].iter().all(|v| v.is_finite() && *v > 0.0)) {
        return Err("blend: cell, depth, reach and the patch size must be > 0".into());
    }
    if depth < cell {
        return Err("blend: the weave must be at least one cell deep".into());
    }
    if hx.min(hy) < cell * 0.5 {
        return Err("blend: the patch must be at least one cell across".into());
    }
    // Bounds of the prism the patch fills; a curved surface can sit above or below the plane, so it gets slack.
    let slack = if follow.is_some() { (0.5 * depth.max(reach)).max(reach) } else { 0.0 };
    let mut bb = Aabb::empty();
    for &x in &[-hx, hx] {
        for &y in &[-hy, hy] {
            for &z in &[-reach - slack, depth + slack] {
                bb.include(origin + fu * x + fv * y + fn_ * z);
            }
        }
    }
    // About ten voxels to a cell keeps the gyroid smooth enough to print.
    let (h, auto) = pick_voxel(&bb, voxel, cell, 0.1);
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("blend: {e}"))?;
    // Auto spacing may have been coarsened to fit the grid: everything below goes by the spacing the grid has.
    let h = grid.h;
    let [nx, ny, nz] = grid.n;
    let sdf = match follow {
        Some(m) => Some(mesh_field(&grid, m, depth.max(reach) + 3.0 * h).map_err(|e| format!("blend: {e}"))?.f),
        None => None,
    };
    if let Some(f) = &sdf {
        probe_rigid_depth(f, &grid, (origin, fu, fv, fn_), shape, (hx, hy), (depth, reach, slack))?;
    }
    let mut f = vec![0f32; nx * ny * nz];
    let mut seed = vec![0u8; nx * ny * nz];
    let two_pi = std::f64::consts::TAU;
    for (i, v) in f.iter_mut().enumerate() {
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let q = grid.point(x, y, z) - origin;
        let (lx, ly, plane_z) = (q.dot(fu), q.dot(fv), q.dot(fn_));
        let foot = match shape {
            PatchShape::Rect { .. } => (lx.abs() - hx).max(ly.abs() - hy),
            PatchShape::Round { radius } => lx.hypot(ly) - radius,
        };
        let lz = sdf.as_ref().map_or(plane_z, |d| surface_depth(d[i], plane_z, slack, h));
        seed[i] = u8::from(lz <= 0.0);
        let band = foot.max(-reach - lz).max(lz - depth);
        let pw = phase.map_or(Vec3::new(lx, ly, plane_z), |o| grid.point(x, y, z) - o);
        let (a, b, c) = (two_pi * pw.x / cell, two_pi * pw.y / cell, two_pi * pw.z / cell);
        let g = a.sin() * b.cos() + b.sin() * c.cos() + c.sin() * a.cos();
        // Rigid where g is above the cut: the cut climbs from below every value (all rigid) at the surface to above
        // every value (none) at `depth`. g spans +-1.5.
        let cut = if lz <= 0.0 { -1.7 } else { -1.7 + (end_cut + 1.7) * (lz / depth).min(1.0) };
        let lattice = (cut - g) * cell / (two_pi * 1.2);
        *v = band.max(lattice) as f32;
    }
    // The network thins out going up and can pinch off into rigid lumps floating in the soft side: keep what is joined
    // to the rigid surface.
    drop_islands(&mut f, &seed, 1, grid.n, grid.h);
    drop((seed, sdf));
    let m = extract(&f, &grid, op_id, "blend", None, false).map_err(|e| format!("blend: {e}"))?;
    if !crate::invariants::MeshInvariants::compute(&m).is_valid_solid() {
        return Err("blend: the weave did not come out as a closed solid; try another voxel size or cell".into());
    }
    Ok((m, grid.h))
}

/// Depth into the soft side from a sampled signed distance to the rigid surface (`d`, negative inside it).
/// Nodes that sit on the surface (a flat face on the grid) are snapped to exactly zero, as the flat path has them: float
/// noise of either sign there would leave the nets with a ragged, non-manifold meeting plane. Far on the wrong side of
/// the plane (more than `slack`), the distance to some other face of the rigid solid must not read as depth: fall back
/// to the plane there, which puts those nodes outside the zone.
fn surface_depth(d: f32, plane_z: f64, slack: f64, h: f64) -> f64 {
    let d = f64::from(d);
    if d.abs() < 1e-3 * h {
        0.0
    } else if (d > 0.0 && plane_z < -slack) || (d < 0.0 && plane_z > slack) {
        plane_z
    } else {
        d
    }
}

/// The two-sided version of [`blend_patch_mesh`]: one gyroid field runs across the interface, from all rigid `back` mm
/// inside the rigid solid to all soft `depth` mm inside the soft one, so the rigid network thins out into the soft side
/// while the soft network thins out into the rigid side, and the two lock into each other through the middle with no
/// flat plane to peel along. Returns `(rigid_net, soft_net, voxel)`: `rigid_net` fills the soft side of the zone
/// (`0..depth`) and is unioned into the rigid solid; `soft_net` fills the rigid side (`-back..0`) and is unioned into the
/// soft solid. Both come from the same field and meet on the interface plane. Subtract `rigid_net` from the soft solid
/// and `soft_net` from the rigid one. `spec.reach` is not used.
///
/// With `spec.phase` set the soft solid is a gyroid infill sheet (`|g|` up to `spec.end_cut` in field units, counted
/// from that point) and not a solid: the ramp is then centred on the sheet. The cut rises from the sheet's lower face
/// at `-back` through the middle at the interface to its upper face at `depth`, so the rigid network wraps the sheet
/// less and less going out; the soft network is the other side of the same field, so its fingers meet the sheet at the
/// interface. `rigid_net` then reaches into air as well as soft, and a little below the plane into the rigid solid.
///
/// With `follow` (the rigid solid) the depth is measured from that solid's actual surface instead of the flat plane
/// through `origin`, so the weave hugs a curved bone; the patch outline is still the flat footprint along the normal.
pub fn blend_two_sided_meshes(spec: &PatchSpec, back: f64, voxel: f64, op_id: u32, follow: Option<&PolyMesh>) -> Result<(PolyMesh, PolyMesh, f64), String> {
    let PatchSpec { origin, frame: (fu, fv, fn_), shape, cell, depth, phase, .. } = *spec;
    let (hx, hy) = match shape {
        PatchShape::Rect { half } => (half[0], half[1]),
        PatchShape::Round { radius } => (radius, radius),
    };
    if !([cell, depth, back, hx, hy].iter().all(|v| v.is_finite() && *v > 0.0)) {
        return Err("blend: cell, depth, back_depth and the patch size must be > 0".into());
    }
    if !voxel.is_finite() || voxel < 0.0 {
        return Err("blend: voxel must be zero (automatic) or a positive size".into());
    }
    if depth < cell || back < cell {
        return Err("blend: the weave must be at least one cell deep on each side".into());
    }
    if hx.min(hy) < cell * 0.5 {
        return Err("blend: the patch must be at least one cell across".into());
    }
    // A curved surface can sit above or below the plane across the footprint, so the box gets that much slack.
    let slack = if follow.is_some() { 0.5 * depth.max(back) } else { 0.0 };
    let mut bb = Aabb::empty();
    for &x in &[-hx, hx] {
        for &y in &[-hy, hy] {
            for &z in &[-back - slack, depth + slack] {
                bb.include(origin + fu * x + fv * y + fn_ * z);
            }
        }
    }
    let (h, auto) = pick_voxel(&bb, voxel, cell, 0.1);
    let grid = Grid::covering(&bb, 3.0 * h, h, auto).map_err(|e| format!("blend: {e}"))?;
    // Auto spacing may have been coarsened to fit the grid: everything below goes by the spacing the grid has.
    let h = grid.h;
    let [nx, ny, nz] = grid.n;
    // Signed distance to the rigid surface (negative inside it), clamped past the reach on both sides.
    let sdf = match follow {
        Some(m) => Some(mesh_field(&grid, m, depth.max(back) + 3.0 * h).map_err(|e| format!("blend: {e}"))?.f),
        None => None,
    };
    // The gyroid needs about four samples across a cell to come out as a smooth surface.
    if grid.h > cell / 4.0 {
        return Err(format!("blend: the voxel ({:.2} mm) is too coarse for a {cell} mm cell; use a smaller voxel or a bigger cell", grid.h));
    }
    if let Some(f) = &sdf {
        probe_rigid_depth(f, &grid, (origin, fu, fv, fn_), shape, (hx, hy), (depth, back, slack))?;
    }
    // Infill: the sheet's half width in field units, and the distance it stands for.
    let sheet = phase.map(|_| spec.end_cut);
    if let Some(sg) = sheet {
        if !(sg.is_finite() && sg > 0.0) || sg * cell / (std::f64::consts::TAU * 1.2) < 2.0 * grid.h {
            return Err(format!("blend: the infill sheet is thinner than two voxels ({:.2} mm); use a smaller voxel or a thicker strut", sg * cell / (std::f64::consts::TAU * 1.2)));
        }
    }
    let lap = 2.0 * grid.h;
    let mut fr = vec![0f32; nx * ny * nz];
    let mut fs = vec![0f32; nx * ny * nz];
    // Which nodes sit at the interface, for each net (bit 0: rigid net, bit 1: soft net): the nets are kept only where
    // they connect back to it (see `drop_islands`).
    let mut band = vec![0u8; nx * ny * nz];
    let two_pi = std::f64::consts::TAU;
    for i in 0..fr.len() {
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        let q = grid.point(x, y, z) - origin;
        let (lx, ly, plane_z) = (q.dot(fu), q.dot(fv), q.dot(fn_));
        let foot = match shape {
            PatchShape::Rect { .. } => (lx.abs() - hx).max(ly.abs() - hy),
            PatchShape::Round { radius } => lx.hypot(ly) - radius,
        };
        // Outside the footprint both fields are just `foot` (positive): skip the gyroid and the distance lookup.
        if foot > 0.0 {
            fr[i] = foot as f32;
            fs[i] = foot as f32;
            continue;
        }
        // Depth into the soft side: from the plane, or from the rigid surface when following it.
        // Nodes that sit on the surface (a flat face on the grid) are snapped to exactly zero, as the flat path has them:
        // float noise of either sign there would leave the two nets with a ragged, non-manifold meeting plane.
        let lz = sdf.as_ref().map_or(plane_z, |f| surface_depth(f[i], plane_z, slack, h));
        // Soft net: its flat top at the plane, or with an infill the stitch sheet standing up in the infill (a finger that
        // stops a voxel under the plane without reaching the sheet is a sealed pocket under a skin of bone).
        let soft_from = if sheet.is_some() { 0.0 } else { -2.5 * grid.h };
        band[i] = u8::from(lz <= 2.5 * grid.h) | (u8::from(lz >= soft_from) << 1);
        let pw = phase.map_or(Vec3::new(lx, ly, plane_z), |o| grid.point(x, y, z) - o);
        let (a, b, c) = (two_pi * pw.x / cell, two_pi * pw.y / cell, two_pi * pw.z / cell);
        let g = a.sin() * b.cos() + b.sin() * c.cos() + c.sin() * a.cos();
        // One ramp across the whole zone: rigid wherever g is above the cut, and the cut climbs from below every value
        // (all rigid) at -back to above every value (none) at `depth`. g spans +-1.5.
        let k = cell / (two_pi * 1.2);
        if let Some(sg) = sheet {
            // Infill: the cut runs from below every value at -back, through 0 (the sheet's middle) at the interface, to the
            // sheet's upper face (sg) at depth.
            let cut = if lz >= 0.0 { sg * (lz / depth).min(1.0) } else { 1.7 * (lz / back).max(-1.0) };
            // The rigid network goes a couple of voxels down into the bone: the infill's flat end would otherwise sit on
            // the network's flat end, nearly coplanar, and the boolean between them breaks. The soft network stops at
            // the plane and is added to the infill as its own shells (see `add_two_sided`).
            fr[i] = foot.max(-lz - lap).max(lz - depth).max((cut.max(if lz < 0.0 { 0.0 } else { cut }) - g) * k) as f32;
            // The soft network stops a voxel under the plane. From there a thin sheet (g between -0.8 and -0.3 of the
            // sheet's half width, so wholly inside what is left of the infill) runs up two voxels into the infill: the
            // two meet across overlapping volume with nested surfaces instead of face to face, which a boolean union can
            // resolve, and the soft fingers become part of the infill.
            let wide = foot.max(lz + grid.h).max(-back - lz).max((g - cut) * k);
            let stitch = foot.max(-lz - 2.0 * grid.h).max(lz - lap).max((g + 0.3 * sg) * k).max((-0.8 * sg - g) * k);
            fs[i] = wide.min(stitch) as f32;
            continue;
        }
        let cut = -1.7 + 3.4 * ((lz + back) / (depth + back)).clamp(0.0, 1.0);
        let lattice = (cut - g) * k;
        fr[i] = foot.max(-lz).max(lz - depth).max(lattice) as f32;
        fs[i] = foot.max(lz).max(-back - lz).max(-lattice) as f32;
    }
    drop(sdf);
    // The ramp thins each net out going away from the interface, and a thinning gyroid network pinches off into blobs
    // around its field extrema. Those would be sealed lumps of one material inside the other (or, for the rigid net in
    // an infill, rigid lumps floating in air), so each net keeps only what is joined to the interface.
    drop_islands(&mut fr, &band, 1, grid.n, grid.h);
    drop_islands(&mut fs, &band, 2, grid.n, grid.h);
    drop(band);
    let net = |f: &[f32], name: &str| -> Result<PolyMesh, String> {
        let m = extract(f, &grid, op_id, name, None, false).map_err(|e| format!("blend: {e}"))?;
        if !crate::invariants::MeshInvariants::compute(&m).is_valid_solid() {
            return Err("blend: the weave did not come out as a closed solid; try another voxel size or cell".into());
        }
        Ok(m)
    };
    Ok((net(&fr, "blend")?, net(&fs, "blend")?, grid.h))
}

/// Clears every solid (`f < 0`) region of the field that is not connected, through 26-neighbouring nodes, to a node
/// flagged `bit` in `band`. Cleared nodes are set to `outside` so no surface is extracted around them: any two nodes of
/// one cell are 26-neighbours, so a cell never mixes a kept node with a cleared one.
fn drop_islands(f: &mut [f32], band: &[u8], bit: u8, n: [usize; 3], outside: f64) {
    let [nx, ny, nz] = n;
    let mut seen = vec![false; f.len()];
    let mut stack: Vec<u32> = Vec::new();
    for (i, &b) in band.iter().enumerate() {
        if b & bit != 0 && f[i] < 0.0 {
            seen[i] = true;
            stack.push(i as u32);
        }
    }
    while let Some(i) = stack.pop() {
        let i = i as usize;
        let (x, y, z) = (i % nx, (i / nx) % ny, i / (nx * ny));
        for dz in z.saturating_sub(1)..=(z + 1).min(nz - 1) {
            for dy in y.saturating_sub(1)..=(y + 1).min(ny - 1) {
                for dx in x.saturating_sub(1)..=(x + 1).min(nx - 1) {
                    let j = dx + nx * (dy + ny * dz);
                    if !seen[j] && f[j] < 0.0 {
                        seen[j] = true;
                        stack.push(j as u32);
                    }
                }
            }
        }
    }
    for (v, &s) in f.iter_mut().zip(&seen) {
        if !s && *v < 0.0 {
            *v = outside as f32;
        }
    }
}

/// Checks, along the normal at a lattice of points across the footprint, that the rigid solid really is there to take
/// the soft network: its surface is found within the sampled box and it stays solid for twice `back` mm below that. The
/// nearest-face distance used to depth the weave would read a thin plate's far face as "depth zero", so a rigid part
/// thinner than `back_depth` (or with no surface under the patch) is refused here instead.
fn probe_rigid_depth(
    sdf: &[f32],
    grid: &Grid,
    (origin, fu, fv, fn_): (Vec3, Vec3, Vec3, Vec3),
    shape: PatchShape,
    (hx, hy): (f64, f64),
    (depth, back, slack): (f64, f64, f64),
) -> Result<(), String> {
    const N: usize = 7;
    let step = grid.h * 0.5;
    for i in 0..N {
        for j in 0..N {
            let (lx, ly) = (hx * (2.0 * i as f64 / (N - 1) as f64 - 1.0) * 0.9, hy * (2.0 * j as f64 / (N - 1) as f64 - 1.0) * 0.9);
            if let PatchShape::Round { radius } = shape {
                if lx.hypot(ly) > radius * 0.9 {
                    continue;
                }
            }
            let at = |z: f64| origin + fu * lx + fv * ly + fn_ * z;
            // Walk down from the top of the box to the first point inside the rigid solid.
            let top = depth + slack;
            let mut z = top;
            while z > -(back + slack) && sample_field(sdf, grid, at(z)) > 0.0 {
                z -= step;
            }
            if z <= -(back + slack) {
                return Err("blend: the rigid solid has no surface under the patch within reach of the weave".into());
            }
            if z >= depth {
                return Err("blend: the rigid surface is more than `depth` away from the site over part of the patch".into());
            }
            // Then it has to stay inside for twice `back`: the distance to the nearest face stands in for depth, and it
            // only equals it while no other face of the rigid solid is nearer than the weave's deepest reach.
            let mut t = 0.0;
            while t < 2.0 * back {
                t += step;
                if sample_field(sdf, grid, at(z - t)) > 0.0 {
                    return Err("blend: with follow_surface the rigid solid must be at least twice `back_depth` thick under the whole patch".into());
                }
            }
        }
    }
    Ok(())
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
    fn graded_lattice_gets_stiffer_as_the_end_strut_grows_and_sits_between_the_uniform_cases() {
        let b = make_box(24.0, 24.0, 24.0, 1);
        let spec = LatticeSpec { cell: 6.0, strut: 1.0, shell: 0.0, kind: LatticeKind::Cubic };
        let uni = |s: f64| vol(&lattice_mesh(&b, &LatticeSpec { strut: s, ..spec }, 0.5, false, 1).unwrap());
        let (lo, hi) = (uni(1.0), uni(2.4));
        let mut last = 0.0;
        for end in [1.4, 1.8, 2.4] {
            let g = vol(&graded_lattice_mesh(&b, &spec, 2, end, 0.5, false, 1).unwrap());
            assert!(g > lo && g > last, "end {end}: {g} vs {lo}/{last}");
            assert!(g <= hi * 1.001, "end {end}: {g} vs hi {hi}");
            last = g;
        }
        assert!(graded_lattice_mesh(&b, &spec, 3, 1.5, 0.5, false, 1).is_err());
        assert!(graded_lattice_mesh(&b, &spec, 2, 6.0, 0.5, false, 1).is_err());
    }

    #[test]
    fn shell_leaves_the_requested_wall_and_a_graded_shell_sits_between_the_uniform_ones() {
        let b = make_box(20.0, 20.0, 20.0, 1);
        let uni = |t: f64| vol(&shell_mesh(&b, t, t, 2, 0.4, false, 1).unwrap());
        let v2 = uni(2.0);
        // 20^3 minus a 16^3 void.
        assert!((v2 - (8000.0 - 4096.0)).abs() / 3904.0 < 0.04, "{v2}");
        let (v1, v3) = (uni(1.0), uni(3.0));
        let g = vol(&shell_mesh(&b, 1.0, 3.0, 2, 0.4, false, 1).unwrap());
        assert!(v1 < g && g < v3, "{v1} < {g} < {v3}");
        assert!(shell_mesh(&b, 0.0, 2.0, 2, 0.4, false, 1).is_err());
        assert!(shell_mesh(&b, 1.0, 2.0, 5, 0.4, false, 1).is_err());
    }

    #[test]
    fn thickness_map_reads_the_wall_of_a_box_and_a_hollow_shell() {
        let b = make_box(10.0, 20.0, 30.0, 1);
        let m = thickness_map(&b, 50.0, 0.25).unwrap();
        assert_eq!(m.capped, 0);
        let min = m.per_face.iter().copied().fold(f32::INFINITY, f32::min);
        let max = m.per_face.iter().copied().fold(0.0, f32::max);
        assert!((min as f64 - 10.0).abs() < 0.4 && (max as f64 - 30.0).abs() < 0.4, "{min} {max}");
        // A 2 mm hollow shell reads 2 mm on its outer faces.
        let hollow = shell_mesh(&make_box(20.0, 20.0, 20.0, 1), 2.0, 2.0, 2, 0.25, false, 1).unwrap();
        let hm = thickness_map(&hollow, 30.0, 0.25).unwrap();
        let thin = hm.per_face.iter().filter(|&&t| (t as f64 - 2.0).abs() < 0.4).count();
        assert!(thin * 2 > hm.per_face.len(), "{thin} of {}", hm.per_face.len());
        assert!(thickness_map(&b, 0.0, 0.25).is_err());
    }

    #[test]
    fn wrap_makes_a_sleeve_of_the_requested_thickness_around_a_sphere() {
        let sph = make_sphere(10.0, 48, 24, 1);
        let w = wrap_mesh(&sph, 0.0, 2.0, 0.3, false, 1).unwrap();
        let ideal = 4.0 / 3.0 * std::f64::consts::PI * (12f64.powi(3) - 10f64.powi(3));
        assert!((vol(&w) - ideal).abs() / ideal < 0.08, "{} vs {ideal}", vol(&w));
        let gapped = wrap_mesh(&sph, 1.0, 2.0, 0.3, false, 1).unwrap();
        let ideal2 = 4.0 / 3.0 * std::f64::consts::PI * (13f64.powi(3) - 11f64.powi(3));
        assert!((vol(&gapped) - ideal2).abs() / ideal2 < 0.08);
        assert!(wrap_mesh(&sph, -1.0, 2.0, 0.3, false, 1).is_err());
        assert!(wrap_mesh(&sph, 0.0, 0.0, 0.3, false, 1).is_err());
    }

    #[test]
    fn offset_grows_a_sphere_by_the_distance_and_stays_a_solid() {
        let s = make_sphere(10.0, 48, 24, 1);
        let grown = offset_mesh(&s, 3.0, 0.0, true, 1).unwrap();
        let inv = MeshInvariants::compute(&grown);
        assert!(inv.is_valid_solid(), "{inv:?}");
        let bb = grown.aabb();
        for half in [bb.size().x, bb.size().y, bb.size().z] {
            assert!((half * 0.5 - 13.0).abs() < 0.35, "half size {}", half * 0.5);
        }
        let shrunk = offset_mesh(&s, -3.0, 0.0, true, 1).unwrap();
        assert!((shrunk.aabb().size().x * 0.5 - 7.0).abs() < 0.35, "{}", shrunk.aabb().size().x);
        assert!(offset_mesh(&s, -11.0, 0.0, true, 1).is_err(), "a sphere shrunk past its radius vanishes");
    }

    #[test]
    fn offset_of_a_box_rounds_its_corners() {
        let b = make_box(20.0, 20.0, 20.0, 1);
        let g = offset_mesh(&b, 2.0, 0.0, true, 1).unwrap();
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
        let joined = smooth_blend(&a, &b, 5.0, false, 0.0, true, 3).unwrap();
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
        let f = fillet_mesh(&l, r, FilletMode::Concave, 0.125, true, 4).unwrap();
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
        let f = fillet_mesh(&b, r, FilletMode::Convex, 0.0, true, 2).unwrap();
        assert!(MeshInvariants::compute(&f).is_valid_solid());
        // 12 edges lose (1 - pi/4) r^2 per length; the corners add back a little: use the edge-only bound.
        let removed = 27000.0 - vol(&f);
        let edge_loss = 12.0 * (1.0 - std::f64::consts::FRAC_PI_4) * r * r * (30.0 - 2.0 * r);
        assert!(removed > 0.8 * edge_loss && removed < 2.0 * 12.0 * (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 30.0, "removed {removed}");
    }

    #[test]
    fn lattice_keeps_a_skin_and_removes_material_inside() {
        let b = make_box(40.0, 40.0, 40.0, 1);
        let l = lattice_mesh(&b, &LatticeSpec { cell: 10.0, strut: 2.0, shell: 1.5, kind: LatticeKind::Cubic }, 0.0, true, 2).unwrap();
        let inv = MeshInvariants::compute(&l);
        assert!(inv.is_valid_solid(), "{inv:?}");
        assert!(inv.signed_volume < 0.5 * 64000.0, "{}", inv.signed_volume);
        assert!(inv.signed_volume > 0.05 * 64000.0, "{}", inv.signed_volume);
        assert!(l.aabb().size().x > 39.0, "skin keeps the outline");
        let g = lattice_mesh(&b, &LatticeSpec { cell: 12.0, strut: 1.6, shell: 0.0, kind: LatticeKind::Gyroid }, 0.0, true, 3).unwrap();
        assert!(MeshInvariants::compute(&g).is_valid_solid());
        assert!(lattice_mesh(&b, &LatticeSpec { cell: 2.0, strut: 2.0, shell: 0.0, kind: LatticeKind::Cubic }, 0.0, true, 1).is_err());
    }

    #[test]
    fn oversized_fields_name_the_voxel_size_needed() {
        let b = make_box(1000.0, 1000.0, 1000.0, 1);
        let e = offset_mesh(&b, 1.0, 0.5, true, 1).unwrap_err();
        assert!(e.contains("voxel="), "{e}");
    }

    #[test]
    fn engrave_and_emboss_follow_a_curved_surface() {
        // A long square prism (z 0 to 60) through the top of a sphere, 4 x 4 mm; it never reaches the south pole.
        let s = make_sphere(20.0, 64, 32, 1);
        let mut prism = make_box(4.0, 4.0, 60.0, 2);
        prism.translate(Vec3::new(0.0, 0.0, 30.0));
        let dug = surface_feature(&s, &prism, 1.5, false, 0.25, true, 3).unwrap();
        let inv = MeshInvariants::compute(&dug);
        assert!(inv.is_valid_solid(), "{inv:?}");
        // Removed: a 4 x 4 pocket 1.5 deep (it follows the sphere, so a little less than 24).
        let removed = vol(&s) - inv.signed_volume;
        assert!(removed > 16.0 && removed < 40.0, "removed {removed}");
        // The pocket floor sits 1.5 under the surface (the rim around it stays at the surface).
        let floor = dug.verts.iter().filter(|v| v.x.abs() < 1.0 && v.y.abs() < 1.0).map(|v| v.z).fold(f64::MIN, f64::max);
        assert!((floor - 18.5).abs() < 0.3, "pocket floor at {floor}");
        let raised = surface_feature(&s, &prism, 1.5, true, 0.25, true, 4).unwrap();
        let ri = MeshInvariants::compute(&raised);
        assert!(ri.is_valid_solid(), "{ri:?}");
        assert!((raised.aabb().max.z - 21.5).abs() < 0.3, "{}", raised.aabb().max.z);
        assert!((raised.aabb().size().x - s.aabb().size().x).abs() < 0.1, "the sphere's outline is unchanged");
        assert!(ri.signed_volume - vol(&s) > 16.0 && ri.signed_volume - vol(&s) < 45.0, "{}", ri.signed_volume - vol(&s));
        assert!(surface_feature(&s, &prism, 0.0, false, 0.0, true, 1).is_err());
    }

    #[test]
    fn field_ops_carry_tags_and_materials_onto_the_new_surface() {
        use crate::mesh::Material;
        // Two parts with their own tags and materials, joined with a smooth blend.
        let mut a = make_sphere(10.0, 48, 24, 1);
        a.tag_all_faces("body");
        a.materials.push(Material { name: "red".into(), ..Material::default() });
        for f in &mut a.faces {
            f.mat_id = 0;
        }
        let mut b = make_sphere(8.0, 48, 24, 2);
        b.translate(Vec3::new(15.0, 0.0, 0.0));
        b.tag_all_faces("knob");
        b.materials.push(Material { name: "blue".into(), ..Material::default() });
        let joined = smooth_blend(&a, &b, 4.0, false, 0.0, true, 3).unwrap();
        let hist = joined.tag_histogram();
        assert!(hist.get("body").copied().unwrap_or(0) > 100, "{hist:?}");
        assert!(hist.get("knob").copied().unwrap_or(0) > 100, "{hist:?}");
        assert!(hist.contains_key("smooth_add"), "the op tag stays: {hist:?}");
        // The materials of both parts are kept and each side's faces point at its own.
        let names: Vec<&str> = joined.materials.iter().map(|m| m.name.as_str()).collect();
        assert!(names.contains(&"red") && names.contains(&"blue"), "{names:?}");
        let side = |want: &str| {
            joined
                .faces
                .iter()
                .filter(|f| f.has_tag(want))
                .map(|f| joined.materials[f.mat_id as usize].name.clone())
                .collect::<std::collections::BTreeSet<_>>()
        };
        assert_eq!(side("body"), ["red".to_string()].into(), "body faces keep red");
        assert_eq!(side("knob"), ["blue".to_string()].into(), "knob faces keep blue");

        // A single-source op keeps the source's tags too, and an offset keeps which side is which.
        let mut tagged = make_box(30.0, 30.0, 10.0, 1);
        for fi in 0..tagged.faces.len() {
            let n = tagged.face_normal(fi);
            let tag = if n.z > 0.9 { "lid" } else if n.z < -0.9 { "base" } else { "wall" };
            tagged.faces[fi].add_tag(tag);
        }
        let grown = offset_mesh(&tagged, 1.0, 0.25, true, 5).unwrap();
        let mut lid_z = Vec::new();
        for (fi, f) in grown.faces.iter().enumerate() {
            let c = grown.face_centroid(fi);
            if f.has_tag("lid") {
                lid_z.push(c.z);
            }
            if f.has_tag("base") {
                assert!(c.z < 0.0, "a base face ended up at z = {}", c.z);
            }
        }
        assert!(lid_z.len() > 100 && lid_z.iter().all(|&z| z > 0.0), "lid faces stay on top ({} found)", lid_z.len());
        let grown_hist = grown.tag_histogram();
        assert!(grown_hist.contains_key("wall") && grown_hist.contains_key("offset"), "{grown_hist:?}");
    }

    #[test]
    fn sharp_extraction_keeps_pocket_corners_closer_at_a_coarse_voxel() {
        // A square 10 x 10 pocket, 2 deep, in the top (z = 5) of a 40 x 40 x 10 plate, at a coarse
        // 0.7 mm voxel: how close does the nearest vertex come to each exact rim corner?
        let plate = make_box(40.0, 40.0, 10.0, 1);
        let mut tool = make_box(10.0, 10.0, 20.0, 2);
        tool.translate(Vec3::new(0.0, 0.0, 10.0));
        let corner_gap = |m: &PolyMesh| {
            let mut worst = 0.0f64;
            for (sx, sy) in [(5.0, 5.0), (-5.0, 5.0), (5.0, -5.0), (-5.0, -5.0)] {
                let c = Vec3::new(sx, sy, 5.0);
                let d = m.verts.iter().map(|v| (*v - c).len()).fold(f64::MAX, f64::min);
                worst = worst.max(d);
            }
            worst
        };
        let sharp = surface_feature(&plate, &tool, 2.0, false, 0.7, true, 3).unwrap();
        let soft = surface_feature(&plate, &tool, 2.0, false, 0.7, false, 3).unwrap();
        for m in [&sharp, &soft] {
            assert!(MeshInvariants::compute(m).is_valid_solid());
        }
        let (gs, gf) = (corner_gap(&sharp), corner_gap(&soft));
        // Fitted corners land within ~15% of a voxel; plain Surface Nets cuts them by ~30%.
        assert!(gs < 0.13, "sharp corners are within {gs} of the exact corner");
        assert!(gf > 1.4 * gs, "plain extraction rounds them more: {gf} vs {gs}");
        assert!(!crate::boolean::has_self_intersections(&sharp));
        // The pocket volume stays within a few percent of exact (10 x 10 x 2). Fitting moves corners
        // and walls by fractions of a voxel in both directions, so it is not tighter than plain.
        let (removed, removed_soft) = (vol(&plate) - vol(&sharp), vol(&plate) - vol(&soft));
        assert!((removed - 200.0).abs() < 8.0, "removed {removed}");
        assert!((removed_soft - 200.0).abs() < 8.0, "plain removed {removed_soft}");
    }

    #[test]
    fn glue_plate_follows_the_bone_surface_at_constant_thickness() {
        // A "bone" sphere and a 10 x 10 outline prism over its top (z 0 to 60).
        let mut bone = make_sphere(20.0, 64, 32, 1);
        bone.tag_all_faces("bone");
        let mut outline = make_box(10.0, 10.0, 60.0, 2);
        outline.translate(Vec3::new(0.0, 0.0, 30.0));
        let (t, e) = (2.0, 0.3);
        let plate = glue_plate(&bone, &outline, t, e, 0.25, true, 3).unwrap();
        let inv = MeshInvariants::compute(&plate);
        assert!(inv.is_valid_solid(), "{inv:?}");
        // Every vertex lies between `embed` under and `thickness` over the bone surface, and inside
        // the outline's footprint (a voxel of tolerance).
        for v in &plate.verts {
            let r = v.len();
            assert!(r > 19.95 - e - 0.35 && r < 19.95 + t + 0.35, "radius {r} at {v:?}");
            // Edges are normal to the surface, so on a convex bone the outer face is wider than
            // the footprint on the bone by (R + thickness) / R.
            assert!(v.x.abs() < 5.0 * (20.0 + t) / 20.0 + 0.35 && v.y.abs() < 5.0 * (20.0 + t) / 20.0 + 0.35, "outside the outline: {v:?}");
        }
        // About (footprint area) x (thickness + embed); the surface curves away, so a little more.
        assert!(inv.signed_volume > 0.8 * 100.0 * (t + e) && inv.signed_volume < 1.3 * 100.0 * (t + e), "{}", inv.signed_volume);
        let hist = plate.tag_histogram();
        assert!(hist.contains_key("bone") && hist.contains_key("glue_plate"), "{hist:?}");
        assert!(glue_plate(&bone, &outline, 0.0, 0.0, 0.0, true, 1).is_err());
    }

    #[test]
    fn setback_keeps_the_gap_except_inside_the_kept_region() {
        use crate::spatial::clearance;
        // A 40 x 40 x 10 part and a neighbour 0.3 mm above its top (z = 5).
        let part = make_box(40.0, 40.0, 10.0, 1);
        let mut nb = make_box(40.0, 40.0, 10.0, 2);
        nb.translate(Vec3::new(0.0, 0.0, 10.3));
        let cut = setback_mesh(&part, &[&nb], 0.75, None, 0.15, true, 3).unwrap();
        assert!(MeshInvariants::compute(&cut).is_valid_solid());
        let gap = clearance(&cut, &nb).min_distance;
        assert!((0.65..0.95).contains(&gap), "gap {gap}");
        assert!((cut.aabb().max.z - 4.55).abs() < 0.2, "top at {}", cut.aabb().max.z);

        // A glue band left as it was: the part keeps contact (0.3 mm) there and is set back elsewhere.
        let mut band = make_box(10.0, 10.0, 40.0, 4);
        band.translate(Vec3::new(0.0, 0.0, 0.0));
        let kept = setback_mesh(&part, &[&nb], 0.75, Some(&band), 0.15, true, 5).unwrap();
        assert!(MeshInvariants::compute(&kept).is_valid_solid());
        let gap = clearance(&kept, &nb).min_distance;
        assert!((0.15..0.45).contains(&gap), "gap in the kept band {gap}");
        let top_at = |lo: f64, hi: f64| kept.verts.iter().filter(|v| v.x.abs() >= lo && v.x.abs() < hi && v.y.abs() < 25.0).map(|v| v.z).fold(f64::MIN, f64::max);
        // The untouched top is one flat face now, so its corners are at the edge of the band.
        assert!((top_at(4.0, 6.0) - 5.0).abs() < 0.2, "inside the band the top stays at 5: {}", top_at(4.0, 6.0));
        assert!((top_at(8.0, 25.0) - 4.55).abs() < 0.2, "outside it is set back: {}", top_at(8.0, 25.0));
        // A neighbour that is nowhere near changes nothing; a bad distance is refused.
        let mut far = nb.clone();
        far.translate(Vec3::new(0.0, 0.0, 100.0));
        let same = setback_mesh(&part, &[&far], 0.75, None, 0.5, true, 6).unwrap();
        assert_eq!(same.faces.len(), part.faces.len());
        // Away from the cut the part is exactly as it was: its far (bottom) face is still a single quad.
        let bottom = cut.faces.iter().filter(|f| f.verts.iter().all(|&v| (cut.verts[v].z + 5.0).abs() < 1e-9)).count();
        assert!(bottom <= 2, "bottom face split into {bottom} faces");
        // The cut surface is tagged like the part it was cut from, not as a new object.
        let before = part.tag_histogram();
        let after = cut.tag_histogram();
        assert!(after.keys().all(|k| before.contains_key(k) || k.ends_with("setback")), "{after:?} vs {before:?}");
        // A part of one material id keeps it on the cut faces.
        let mut tinted = part.clone();
        tinted.faces.iter_mut().for_each(|f| f.mat_id = 2);
        let cut2 = setback_mesh(&tinted, &[&nb], 0.75, None, 0.15, true, 7).unwrap();
        assert!(cut2.faces.iter().all(|f| f.mat_id == 2), "material ids differ after the cut");
        assert!(setback_mesh(&part, &[&nb], 0.0, None, 0.0, true, 1).is_err());
    }

    #[test]
    fn glue_plate_edges_stay_normal_to_a_steep_surface() {
        // A box "bone" with a vertical wall at y = 20. An outline prism whose near wall is at
        // y = 21 does not touch the wall's surface (y = 20), so there is no plate. A straight cut
        // would leave a 1 mm sliver of the 2.3 mm skin there.
        let bone = make_box(40.0, 40.0, 40.0, 1);
        let mut away = make_box(10.0, 4.0, 60.0, 2);
        away.translate(Vec3::new(0.0, 23.0, 0.0));
        let none = glue_plate(&bone, &away, 2.0, 0.3, 0.25, true, 3);
        assert!(none.is_err(), "no surface point is inside the outline, so no plate: {:?}", none.map(|m| m.faces.len()));
        // An outline that does cover part of the wall gives a plate of the full thickness
        // right up to its edges (every wall point is within 2.3 of the surface band).
        let mut on = make_box(10.0, 20.0, 10.0, 2);
        on.translate(Vec3::new(0.0, 20.0, 0.0));
        let plate = glue_plate(&bone, &on, 2.0, 0.3, 0.25, true, 4).unwrap();
        assert!(MeshInvariants::compute(&plate).is_valid_solid());
        let (lo, hi) = (plate.aabb().min, plate.aabb().max);
        assert!((hi.y - 22.0).abs() < 0.2 && (lo.y - 19.7).abs() < 0.2, "thickness band {}..{}", lo.y, hi.y);
        assert!((hi.x - lo.x - 10.0).abs() < 0.6 && (hi.z - lo.z - 10.0).abs() < 0.6, "footprint {:?} {:?}", lo, hi);
    }

    #[test]
    fn fillet_gaps_tiles_a_part_too_big_for_one_grid_and_refuses_only_past_its_work_limit() {
        // A post on a plate with a sharp join. Checked in one grid, and again in tiles small enough to cut it, the
        // volume found and the number of gaps agree.
        let mut plate = make_box(36.0, 36.0, 6.0, 1);
        plate.translate(Vec3::new(0.0, 0.0, 3.0));
        let mut post = crate::primitives::make_cylinder(6.0, 30.0, 64, 2);
        post.translate(Vec3::new(1.3, 0.7, 20.0));
        let m = crate::boolean::boolean_op(&plate, &post, crate::boolean::BoolOp::Union, None, 3).unwrap();
        let whole = fillet_gaps(&m, 3.0, 0.0, 5).unwrap();
        // Several tile sizes, so the tile edges fall at different places across the join (one of them cuts it).
        for (single, tile) in [(60_000, 70_000), (60_000, 45_000)] {
            let tiled = fillet_gaps_limited(&m, 3.0, 0.0, 5, (single, tile, usize::MAX)).unwrap();
            assert_eq!(whole.count, tiled.count, "tile {tile}: {whole:?} vs {tiled:?}");
            assert!((whole.total_volume - tiled.total_volume).abs() < 0.02 * whole.total_volume, "tile {tile}: {} vs {}", whole.total_volume, tiled.total_volume);
        }
        assert!(fillet_gaps(&PolyMesh::new(), 1.0, 0.0, 5).is_err());
        // A big plate used to be refused as too coarse for r = 1 (auto spacing is capped at longest/220); it is now
        // checked at the spacing the radius needs, as long as the work stays under the limit.
        let big = make_box(400.0, 400.0, 6.0, 1);
        let e = fillet_gaps_limited(&big, 1.0, 0.0, 5, (MAX_VOXELS, MAX_VOXELS / 4, 1_000_000)).unwrap_err();
        assert!(e.contains("over the limit"), "{e}");
        // An explicit voxel coarser than r/3 is refused, not silently reported as clean.
        let e = fillet_gaps(&make_box(20.0, 20.0, 6.0, 1), 1.0, 0.8, 5).unwrap_err();
        assert!(e.contains("under 3 grid cells"), "{e}");
        // A voxel so small that size/h overflows usize must be an error, not a wrapped grid.
        assert!(offset_mesh(&make_box(10.0, 10.0, 10.0, 1), 1.0, 1e-18, false, 1).is_err());
        assert!(fillet_gaps(&make_box(10.0, 10.0, 10.0, 1), 1.0, 1e-18, 5).is_err());
    }

    #[test]
    fn fillet_gaps_merges_a_gap_that_straddles_a_cluster_cell_boundary() {
        // The same post-on-plate join, slid along x so the world-aligned cluster cells (2r wide)
        // cut it at different places: the reported total must not change with the offset.
        let counts: Vec<(usize, f64)> = [0.0, 1.1, 2.3, 3.7]
            .iter()
            .map(|dx| {
                let mut plate = make_box(60.0, 60.0, 6.0, 1);
                plate.translate(Vec3::new(*dx, 0.0, 3.0));
                let mut post = crate::primitives::make_cylinder(6.0, 30.0, 64, 2);
                post.translate(Vec3::new(*dx, 0.0, 20.0));
                let m = crate::boolean::boolean_op(&plate, &post, crate::boolean::BoolOp::Union, None, 3).unwrap();
                let r = fillet_gaps(&m, 3.0, 0.0, 5).unwrap();
                (r.count, r.gaps.iter().map(|g| g.volume).sum::<f64>())
            })
            .collect();
        for (c, v) in &counts {
            assert_eq!(*c, 1, "one join, one gap: {counts:?}");
            assert!((v - counts[0].1).abs() < 0.25 * counts[0].1, "{counts:?}");
        }
    }

    #[test]
    fn fillet_gaps_finds_sharp_joins_and_clears_after_a_fillet() {
        // A post on a plate with a sharp join, then the same part with a 3 mm fillet at the join.
        let mut plate = make_box(60.0, 60.0, 6.0, 1);
        plate.translate(Vec3::new(0.0, 0.0, 3.0));
        let mut post = crate::primitives::make_cylinder(6.0, 30.0, 64, 2);
        post.translate(Vec3::new(0.0, 0.0, 6.0 + 15.0 - 1.0));
        let sharp = crate::boolean::boolean_op(&plate, &post, crate::boolean::BoolOp::Union, None, 3).unwrap();
        let r = 3.0;
        let rep = fillet_gaps(&sharp, r, 0.0, 10).unwrap();
        assert!(rep.count >= 1 && !rep.gaps.is_empty(), "{rep:?}");
        // A ring (1 - pi/4) r^2 around the post: about 0.215 * 9 * 2 pi * 6 = 73 mm^3.
        assert!(rep.total_volume > 30.0 && rep.total_volume < 160.0, "{rep:?}");
        let g = &rep.gaps[0];
        assert!(g.location[2] > 5.0 && g.location[2] < 9.5, "at the join height: {g:?}");
        assert!(((g.location[0].powi(2) + g.location[1].powi(2)).sqrt() - 7.5).abs() < 3.0, "next to the post: {g:?}");
        // After a fillet of that radius the join passes; a smooth sphere has no gaps at all.
        let filleted = fillet_mesh(&sharp, r, FilletMode::Concave, 0.0, true, 4).unwrap();
        let after = fillet_gaps(&filleted, r, 0.0, 10).unwrap();
        assert!(after.total_volume < 0.35 * rep.total_volume, "before {} after {}", rep.total_volume, after.total_volume);
        let ball = make_sphere(15.0, 64, 32, 5);
        assert_eq!(fillet_gaps(&ball, 2.0, 0.0, 10).unwrap().count, 0);
        assert!(fillet_gaps(&ball, 0.0, 0.0, 10).is_err());
    }
    #[test]
    fn layer_stack_nests_without_gaps_and_the_volumes_add_up() {
        let b = make_box(40.0, 40.0, 40.0, 1);
        let layers = layer_stack_mesh(&b, &[(1.0, 1.0), (3.0, 3.0)], 2, 0.5, false, 2).unwrap();
        assert_eq!(layers.len(), 3);
        for l in &layers {
            assert!(MeshInvariants::compute(l).is_valid_solid());
        }
        let v: Vec<f64> = layers.iter().map(vol).collect();
        let total: f64 = v.iter().sum();
        assert!((total - 64000.0).abs() / 64000.0 < 0.02, "layers sum to {total}");
        // Skin: 40^3 - 38^3 = 9128; fat: 38^3 - 32^3 = 22104; core: 32^3 = 32768.
        assert!((v[0] - 9128.0).abs() / 9128.0 < 0.08, "skin {}", v[0]);
        assert!((v[1] - 22104.0).abs() / 22104.0 < 0.05, "fat {}", v[1]);
        assert!((v[2] - 32768.0).abs() / 32768.0 < 0.03, "core {}", v[2]);
    }

    #[test]
    fn layer_stack_grades_along_the_axis_and_refuses_bad_input() {
        let b = make_box(40.0, 40.0, 40.0, 1);
        let flat = layer_stack_mesh(&b, &[(2.0, 2.0)], 2, 0.5, false, 2).unwrap();
        let graded = layer_stack_mesh(&b, &[(1.0, 3.0)], 2, 0.5, false, 2).unwrap();
        // A wall that thickens from 1 to 3 mm averages 2 mm, so the skin holds about as much as the flat 2 mm one.
        assert!((vol(&graded[0]) - vol(&flat[0])).abs() / vol(&flat[0]) < 0.1);
        assert!(layer_stack_mesh(&b, &[], 2, 0.5, false, 2).is_err());
        assert!(layer_stack_mesh(&b, &[(0.0, 1.0)], 2, 0.5, false, 2).is_err());
        assert!(layer_stack_mesh(&b, &[(1.0, 1.0)], 3, 0.5, false, 2).is_err());
    }
}
