// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Concave end-cap triangulation survives STL export: caps keep outward winding, cover exactly the
// section polygon (no overlap, no gap), and the re-imported solid is watertight with the same volume.

use sculta_core::export::write_stl_binary_bytes;
use sculta_core::import::read_stl_bytes;
use sculta_core::invariants::MeshInvariants;
use sculta_core::primitives::make_loft_ext;

fn comb(teeth: usize, notch: f64) -> Vec<(f64, f64)> {
    // Deeply concave comb: `teeth` narrow notches cut into a square, one point list, CCW.
    let mut pts = vec![(-1.0, -1.0), (1.0, -1.0)];
    let w = 2.0 / (2 * teeth + 1) as f64;
    pts.push((1.0, 1.0));
    for k in (0..teeth).rev() {
        let x1 = -1.0 + (2 * k + 2) as f64 * w;
        let x0 = x1 - w;
        pts.extend([(x1, 1.0), (x1, 1.0 - notch), (x0, 1.0 - notch), (x0, 1.0)]);
    }
    pts.push((-1.0, 1.0));
    pts
}

#[test]
fn concave_caps_export_to_stl_with_outward_winding_and_full_coverage() {
    let profiles: Vec<(&str, Vec<(f64, f64)>)> = vec![
        ("comb", comb(4, 1.6)),
        (
            "L",
            vec![(0.0, 0.0), (2.0, 0.0), (2.0, 0.5), (0.5, 0.5), (0.5, 2.0), (0.0, 2.0)],
        ),
    ];
    for (name, prof) in profiles {
        let secs = vec![(0.0, prof.clone()), (3.0, prof.clone())];
        let loft = make_loft_ext(&secs, prof.len(), 0.0, true, 1).expect("loft");
        let stl = write_stl_binary_bytes(&loft).expect("stl");
        let back = read_stl_bytes(&stl).expect("reimport");

        let inv = MeshInvariants::compute(&back);
        assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{name}: not closed");
        // Compare against the in-memory loft: the loft resamples rings by arc length (so its own
        // volume differs from the ideal prism); the export must not change it.
        let want_vol = loft.signed_volume();
        assert!((inv.signed_volume - want_vol).abs() < 1e-3 * want_vol, "{name}: volume {} vs {want_vol}", inv.signed_volume);

        // Cap triangles lie flat at the extreme z; sum their signed (normal-z) area per cap.
        let (mut bot, mut top) = (0.0, 0.0);
        for fi in 0..back.faces.len() {
            let c = back.face_centroid(fi);
            let n = back.face_normal(fi);
            let a = back.face_area(fi);
            if n.z.abs() < 0.999 {
                continue;
            }
            if c.z < 1e-4 {
                assert!(n.z < 0.0, "{name}: bottom cap triangle faces inward");
                bot += a;
            } else if c.z > 3.0 - 1e-4 {
                assert!(n.z > 0.0, "{name}: top cap triangle faces inward");
                top += a;
            }
        }
        let want = {
            let (mut b, mut t) = (0.0, 0.0);
            for fi in 0..loft.faces.len() {
                let (c, n, a) = (loft.face_centroid(fi), loft.face_normal(fi), loft.face_area(fi));
                if n.z.abs() < 0.999 {
                    continue;
                }
                if c.z < 1e-4 {
                    b += a;
                } else if c.z > 3.0 - 1e-4 {
                    t += a;
                }
            }
            assert!((b - t).abs() < 1e-9, "{name}: loft caps differ");
            b
        };
        assert!((bot - want).abs() < 1e-3 * want, "{name}: bottom cap area {bot} vs {want}");
        assert!((top - want).abs() < 1e-3 * want, "{name}: top cap area {top} vs {want}");
    }
}
