// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Mass properties of closed triangle meshes: volume, centre of mass and the inertia tensor, exact for
// the mesh (tetrahedron decomposition, no sampling), O(faces) time and O(1) extra memory. Assemblies
// combine with the parallel-axis theorem. Everything is in model units: volume in unit^3, mass in
// density*unit^3, inertia in density*unit^5. The caller owns unit conversion.

use crate::math::Vec3;
use crate::mesh::PolyMesh;

/// Mass, centre of mass and inertia of one body or an assembly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProps {
    pub volume: f64,
    pub mass: f64,
    pub com: Vec3,
    /// Inertia tensor about `com`, in the model axes (row-major, symmetric).
    pub inertia: [[f64; 3]; 3],
}

/// Volume, centre of mass and inertia of `mesh` at uniform `density`. The mesh should be closed;
/// an open mesh gives a number but not a meaningful one (check watertightness first). A mesh wound
/// inside out is handled by sign. Errors on an empty mesh, a non-finite density, or zero volume.
pub fn mass_properties(mesh: &PolyMesh, density: f64) -> Result<MassProps, String> {
    if !(density.is_finite() && density > 0.0) {
        return Err("mass: density must be finite and > 0".into());
    }
    if mesh.faces.is_empty() || mesh.verts.is_empty() {
        return Err("mass: empty mesh".into());
    }
    // Work relative to the first vertex: keeps the products small for parts far from the origin
    // (a part at z = 1000 would otherwise lose most of its digits).
    let origin = mesh.verts[0];
    let mut vol = 0.0f64;
    let mut first = Vec3::ZERO; // sum of V * tetra centroid
    // Second moments ∫ x_i x_j dV, upper triangle: xx, yy, zz, xy, xz, yz.
    let mut m2 = [0.0f64; 6];
    for fi in 0..mesh.faces.len() {
        for [i, j, k] in mesh.triangulate_face(fi) {
            let (a, b, c) = (mesh.verts[i] - origin, mesh.verts[j] - origin, mesh.verts[k] - origin);
            let v = a.dot(b.cross(c)) / 6.0;
            vol += v;
            first += (a + b + c) * (v / 4.0);
            let s = a + b + c;
            let w = v / 20.0;
            // ∫ x x^T dV over the tetrahedron (0, a, b, c) = V/20 (aa^T + bb^T + cc^T + ss^T).
            m2[0] += w * (a.x * a.x + b.x * b.x + c.x * c.x + s.x * s.x);
            m2[1] += w * (a.y * a.y + b.y * b.y + c.y * c.y + s.y * s.y);
            m2[2] += w * (a.z * a.z + b.z * b.z + c.z * c.z + s.z * s.z);
            m2[3] += w * (a.x * a.y + b.x * b.y + c.x * c.y + s.x * s.y);
            m2[4] += w * (a.x * a.z + b.x * b.z + c.x * c.z + s.x * s.z);
            m2[5] += w * (a.y * a.z + b.y * b.z + c.y * c.z + s.y * s.z);
        }
    }
    if !vol.is_finite() || vol.abs() < 1e-12 {
        return Err("mass: the mesh encloses no volume".into());
    }
    if vol < 0.0 {
        // Inside-out winding: every integral flips sign together.
        vol = -vol;
        first = first * -1.0;
        m2.iter_mut().for_each(|x| *x = -*x);
    }
    let com_rel = first * (1.0 / vol);
    // Second moments about the centre of mass.
    let c = [
        m2[0] - vol * com_rel.x * com_rel.x,
        m2[1] - vol * com_rel.y * com_rel.y,
        m2[2] - vol * com_rel.z * com_rel.z,
        m2[3] - vol * com_rel.x * com_rel.y,
        m2[4] - vol * com_rel.x * com_rel.z,
        m2[5] - vol * com_rel.y * com_rel.z,
    ];
    let tr = c[0] + c[1] + c[2];
    let inertia = [
        [density * (tr - c[0]), -density * c[3], -density * c[4]],
        [-density * c[3], density * (tr - c[1]), -density * c[5]],
        [-density * c[4], -density * c[5], density * (tr - c[2])],
    ];
    Ok(MassProps { volume: vol, mass: vol * density, com: com_rel + origin, inertia })
}

/// Inertia tensor of `p` about the point `at` (parallel-axis theorem), in the same axes.
pub fn inertia_about(p: &MassProps, at: Vec3) -> [[f64; 3]; 3] {
    let d = p.com - at;
    let d2 = d.dot(d);
    let dd = [d.x, d.y, d.z];
    let mut out = p.inertia;
    for (r, row) in out.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v += p.mass * ((if r == c { d2 } else { 0.0 }) - dd[r] * dd[c]);
        }
    }
    out
}

/// Combines bodies into one: total mass, mass-weighted centre, and the inertia about that centre.
/// Overlapping bodies are summed, not unioned; combine parts that do not overlap.
pub fn combine_mass_properties(parts: &[MassProps]) -> Result<MassProps, String> {
    if parts.is_empty() {
        return Err("mass: nothing to combine".into());
    }
    let mass: f64 = parts.iter().map(|p| p.mass).sum();
    let volume: f64 = parts.iter().map(|p| p.volume).sum();
    if !(mass.is_finite() && mass > 0.0) {
        return Err("mass: total mass must be finite and > 0".into());
    }
    let com = parts.iter().fold(Vec3::ZERO, |acc, p| acc + p.com * (p.mass / mass));
    let mut inertia = [[0.0; 3]; 3];
    for p in parts {
        let i = inertia_about(p, com);
        for r in 0..3 {
            for c in 0..3 {
                inertia[r][c] += i[r][c];
            }
        }
    }
    Ok(MassProps { volume, mass, com, inertia })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{make_box, make_cylinder, make_sphere};

    fn near(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * b.abs().max(1e-12)
    }

    #[test]
    fn box_matches_closed_form() {
        // 2 x 3 x 5 at density 2: m = 60; Ixx = m (b^2 + c^2) / 12 with b = 3, c = 5.
        let m = mass_properties(&make_box(2.0, 3.0, 5.0, 1), 2.0).unwrap();
        assert!(near(m.volume, 30.0, 1e-9) && near(m.mass, 60.0, 1e-9));
        assert!(m.com.len() < 1e-9);
        assert!(near(m.inertia[0][0], 60.0 * (9.0 + 25.0) / 12.0, 1e-9));
        assert!(near(m.inertia[1][1], 60.0 * (4.0 + 25.0) / 12.0, 1e-9));
        assert!(near(m.inertia[2][2], 60.0 * (4.0 + 9.0) / 12.0, 1e-9));
        assert!(m.inertia[0][1].abs() < 1e-9 && m.inertia[0][2].abs() < 1e-9 && m.inertia[1][2].abs() < 1e-9);
    }

    #[test]
    fn far_from_origin_and_inside_out_give_the_same_answer() {
        let base = mass_properties(&make_box(2.0, 3.0, 5.0, 1), 1.0).unwrap();
        let mut far = make_box(2.0, 3.0, 5.0, 1);
        far.translate(Vec3::new(500.0, -300.0, 1000.0));
        let f = mass_properties(&far, 1.0).unwrap();
        assert!(near(f.volume, base.volume, 1e-9));
        assert!((f.com - Vec3::new(500.0, -300.0, 1000.0)).len() < 1e-6);
        assert!(near(f.inertia[0][0], base.inertia[0][0], 1e-6), "{} vs {}", f.inertia[0][0], base.inertia[0][0]);
        let mut flipped = make_box(2.0, 3.0, 5.0, 1);
        flipped.flip_winding();
        let g = mass_properties(&flipped, 1.0).unwrap();
        assert!(near(g.volume, base.volume, 1e-9) && near(g.inertia[2][2], base.inertia[2][2], 1e-9));
    }

    #[test]
    fn sphere_and_cylinder_are_close_to_analytic() {
        let s = mass_properties(&make_sphere(10.0, 96, 48, 1), 1.0).unwrap();
        let v = 4.0 / 3.0 * std::f64::consts::PI * 1000.0;
        assert!(near(s.volume, v, 0.01), "{}", s.volume);
        assert!(near(s.inertia[0][0], 0.4 * s.mass * 100.0, 0.02), "{}", s.inertia[0][0]);
        // Cylinder along z: Izz = m r^2 / 2.
        let c = mass_properties(&make_cylinder(4.0, 12.0, 128, 1), 1.0).unwrap();
        assert!(near(c.inertia[2][2], 0.5 * c.mass * 16.0, 0.01), "{}", c.inertia[2][2]);
    }

    #[test]
    fn two_boxes_combine_to_the_box_they_make() {
        // 2x3x5 split along x into two 1x3x5 halves.
        let whole = mass_properties(&make_box(2.0, 3.0, 5.0, 1), 1.0).unwrap();
        let mut l = make_box(1.0, 3.0, 5.0, 1);
        l.translate(Vec3::new(-0.5, 0.0, 0.0));
        let mut r = make_box(1.0, 3.0, 5.0, 1);
        r.translate(Vec3::new(0.5, 0.0, 0.0));
        let both = combine_mass_properties(&[mass_properties(&l, 1.0).unwrap(), mass_properties(&r, 1.0).unwrap()]).unwrap();
        assert!(near(both.mass, whole.mass, 1e-9) && both.com.len() < 1e-9);
        for i in 0..3 {
            for j in 0..3 {
                assert!((both.inertia[i][j] - whole.inertia[i][j]).abs() < 1e-8, "{i}{j}");
            }
        }
        // About a corner point the parallel-axis shift matches a direct shifted-origin calculation.
        let at = Vec3::new(1.0, 1.5, 2.5);
        let i = inertia_about(&whole, at);
        assert!(near(i[0][0], whole.inertia[0][0] + whole.mass * (1.5f64.powi(2) + 2.5f64.powi(2)), 1e-9));
    }

    #[test]
    fn bad_input_is_an_error_not_a_nan() {
        assert!(mass_properties(&PolyMesh::new(), 1.0).is_err());
        assert!(mass_properties(&make_box(1.0, 1.0, 1.0, 1), 0.0).is_err());
        assert!(mass_properties(&make_box(1.0, 1.0, 1.0, 1), f64::NAN).is_err());
        assert!(combine_mass_properties(&[]).is_err());
    }
}
