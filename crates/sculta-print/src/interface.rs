// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Interface between a rigid and a soft solid printed touching: measure the contact, say whether the pair bonds,
// add mechanical locks (posts, dovetail rails) and warn about an interface that would peel apart.

use serde::{Deserialize, Serialize};
use sculta_core::interface::{add_anchor, add_blend, Anchor, AnchorReport, Blend, BlendReport, Pattern};
use sculta_core::mesh::PolyMesh;

fn min_feature() -> f64 {
    0.4
}

fn tol() -> f64 {
    0.15
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct InterfaceSpec {
    /// Part name of the rigid solid.
    pub rigid: String,
    /// Part name of the soft solid.
    pub soft: String,
    /// Locks to add, in order.
    #[serde(default)]
    pub anchors: Vec<Anchor>,
    /// Posts and rails laid out in a grid or row, for small or thin patches.
    #[serde(default)]
    pub patterns: Vec<Pattern>,
    /// Woven patches where the two materials run through each other, for larger or curved-looking areas.
    #[serde(default)]
    pub blends: Vec<Blend>,
    /// True when this material pair bonds on its own (a bond table entry). Unknown pairs are treated as not bonding.
    #[serde(default)]
    pub bonds: bool,
    /// Smallest feature the printer and materials can hold, mm; smaller locks are flagged.
    #[serde(default = "min_feature")]
    pub min_feature: f64,
    /// Surfaces closer than this count as touching, mm.
    #[serde(default = "tol")]
    pub touch_tol: f64,
}

#[derive(Debug, Serialize, PartialEq, Eq, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum InterfaceStatus {
    /// The two solids do not touch.
    NoContact,
    /// The pair bonds on its own.
    Bonded,
    /// The pair does not bond, but woven patches hold it.
    Blended,
    /// The pair does not bond, but the locks hold it.
    Locked,
    /// The pair does not bond and nothing locks it: it will peel apart.
    Unbonded,
}

#[derive(Debug, Serialize)]
pub struct InterfaceReport {
    pub status: InterfaceStatus,
    pub contact_area_mm2: f64,
    pub anchors: Vec<AnchorReport>,
    pub blends: Vec<BlendReport>,
    pub warnings: Vec<String>,
}

pub struct InterfaceOutput {
    pub rigid: PolyMesh,
    pub soft: PolyMesh,
    pub report: InterfaceReport,
}

/// Area of `a`'s surface that lies within `tol` of `b`'s surface, sampled three times per triangle.
fn contact_area(a: &PolyMesh, b: &PolyMesh, tol: f64) -> f64 {
    let bvh = crate::bvh::TriBvh::build(b);
    let mut area = 0.0;
    for fi in 0..a.faces.len() {
        for [i, j, k] in a.triangulate_face(fi) {
            let (p, q, r) = (a.verts[i], a.verts[j], a.verts[k]);
            let tri = (q - p).cross(r - p).len() * 0.5;
            let near = [(2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0), (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0), (1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0)]
                .iter()
                .filter(|(u, v, w)| bvh.surface_distance(p * *u + q * *v + r * *w).is_some_and(|d| d <= tol))
                .count();
            area += tri * near as f64 / 3.0;
        }
    }
    area
}

impl crate::LoadedInput {
    /// Adds the locks in `spec` between the two named parts (mm input) and reports the interface that results.
    pub fn interface(&self, spec: &InterfaceSpec) -> Result<InterfaceOutput, String> {
        if spec.rigid == spec.soft {
            return Err("interface: the rigid and soft parts must be different parts".into());
        }
        if !(spec.min_feature.is_finite() && spec.min_feature >= 0.0 && spec.touch_tol.is_finite() && spec.touch_tol > 0.0) {
            return Err("interface: min_feature must be zero or more and touch_tol above zero".into());
        }
        let mut rigid = self.pick_part(Some(&spec.rigid)).map_err(|e| format!("interface: {e}"))?;
        let mut soft = self.pick_part(Some(&spec.soft)).map_err(|e| format!("interface: {e}"))?;
        let mut anchors = Vec::new();
        for (i, a) in spec.anchors.iter().enumerate() {
            let (r, s, rep) = add_anchor(&rigid, &soft, a, 1 + i as u32).map_err(|e| format!("interface: anchor {}: {e}", i + 1))?;
            rigid = r;
            soft = s;
            anchors.push(rep);
        }
        for (i, p) in spec.patterns.iter().enumerate() {
            for (j, a) in p.expand().map_err(|e| format!("interface: pattern {}: {e}", i + 1))?.iter().enumerate() {
                let (r, s, rep) = add_anchor(&rigid, &soft, a, 100 + (i * 64 + j) as u32).map_err(|e| format!("interface: pattern {} item {}: {e}", i + 1, j + 1))?;
                rigid = r;
                soft = s;
                anchors.push(rep);
            }
        }
        let mut blends = Vec::new();
        for (i, b) in spec.blends.iter().enumerate() {
            let (r, s, rep) = add_blend(&rigid, &soft, b, 1000 + i as u32).map_err(|e| format!("interface: blend {}: {e}", i + 1))?;
            rigid = r;
            soft = s;
            blends.push(rep);
        }
        let contact = contact_area(&rigid, &soft, spec.touch_tol);
        let mut warnings = Vec::new();
        let status = if contact < 1.0 {
            warnings.push(format!("'{}' and '{}' do not touch (contact {contact:.2} mm2); check they sit against each other", spec.rigid, spec.soft));
            InterfaceStatus::NoContact
        } else if spec.bonds {
            InterfaceStatus::Bonded
        } else if !blends.is_empty() {
            InterfaceStatus::Blended
        } else if !anchors.is_empty() {
            InterfaceStatus::Locked
        } else {
            warnings.push(format!("'{}' and '{}' touch over {contact:.0} mm2 but do not bond and nothing locks them: add anchors, or list the pair as bonding if it does", spec.rigid, spec.soft));
            InterfaceStatus::Unbonded
        };
        for (i, a) in anchors.iter().enumerate() {
            if a.smallest_feature_mm < spec.min_feature {
                warnings.push(format!("anchor {} ({}) has a feature of {:.2} mm, below the {:.2} mm the printer can hold", i + 1, a.kind, a.smallest_feature_mm, spec.min_feature));
            }
        }
        for (i, b) in blends.iter().enumerate() {
            if b.cell_mm < 4.0 * spec.min_feature {
                warnings.push(format!("blend {} has a {:.1} mm cell, under four times the {:.2} mm the printer can hold; the weave may not print", i + 1, b.cell_mm, spec.min_feature));
            }
            if b.voxel_mm > b.cell_mm / 6.0 {
                warnings.push(format!("blend {} was sampled at {:.2} mm for a {:.1} mm cell, which is coarse; give a smaller voxel", i + 1, b.voxel_mm, b.cell_mm));
            }
        }
        Ok(InterfaceOutput { rigid, soft, report: InterfaceReport { status, contact_area_mm2: contact, anchors, blends, warnings } })
    }
}

impl InterfaceOutput {
    /// Writes the two solids as `rigid.stl` and `soft.stl` under `dir`; returns the file names.
    pub fn write_into(&self, dir: &std::path::Path) -> Result<Vec<String>, String> {
        std::fs::create_dir_all(dir).map_err(|e| format!("cannot create '{}': {e}", dir.display()))?;
        for (n, m) in [("rigid.stl", &self.rigid), ("soft.stl", &self.soft)] {
            let bytes = sculta_core::export::write_stl_binary_bytes(m)?;
            std::fs::write(dir.join(n), bytes).map_err(|e| format!("cannot write '{n}': {e}"))?;
        }
        Ok(vec!["rigid.stl".into(), "soft.stl".into()])
    }
}
