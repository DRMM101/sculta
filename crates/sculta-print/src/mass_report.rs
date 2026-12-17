// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Mass, centre of mass and inertia of every part in a loaded scene (already in mm), plus the
// assembly total, in print-friendly units: cm^3, grams, mm, g*mm^2.

use std::collections::BTreeMap;

use sculta_core::invariants::MeshInvariants;
use sculta_core::component::Insert;
use sculta_core::mass::{combine_mass_properties, mass_properties, MassProps};
use sculta_core::mesh::PolyMesh;
use serde::Serialize;

use crate::{LoadedGeometry, LoadedInput};

#[derive(Debug, Clone, Serialize)]
pub struct PartMass {
    pub name: String,
    pub density_g_cm3: f64,
    pub volume_cm3: f64,
    /// Mass of the part plus any inserts seated in it.
    pub mass_g: f64,
    /// Mass of the inserts alone, g.
    #[serde(skip_serializing_if = "is_zero")]
    pub insert_mass_g: f64,
    /// Names of the inserts counted in this part.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub inserts: Vec<String>,
    pub com_mm: [f64; 3],
    /// Inertia tensor about the part's own centre of mass, g*mm^2, model axes.
    pub inertia_g_mm2: [[f64; 3]; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct MassReport {
    pub parts: Vec<PartMass>,
    /// Whole assembly about its own centre of mass. Absent when no part could be measured.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub total: Option<PartMass>,
    /// Open or empty parts that were left out, and any overlap warning.
    pub warnings: Vec<String>,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

fn to_part(name: &str, density: f64, p: &MassProps) -> PartMass {
    PartMass {
        name: name.to_string(),
        density_g_cm3: density,
        volume_cm3: p.volume / 1000.0,
        mass_g: p.mass,
        insert_mass_g: 0.0,
        inserts: Vec::new(),
        com_mm: [p.com.x, p.com.y, p.com.z],
        inertia_g_mm2: p.inertia,
    }
}

/// Puts the combined properties (part plus inserts) into the part's report.
fn fold(pm: &mut PartMass, p: &MassProps, names: Vec<String>, added: f64) {
    pm.mass_g = p.mass;
    pm.volume_cm3 = p.volume / 1000.0;
    pm.com_mm = [p.com.x, p.com.y, p.com.z];
    pm.inertia_g_mm2 = p.inertia;
    pm.insert_mass_g = added;
    pm.inserts = names;
}

fn measure(
    name: &str,
    mesh: &PolyMesh,
    density: f64,
    warnings: &mut Vec<String>,
) -> Option<(PartMass, MassProps)> {
    if mesh.faces.is_empty() {
        warnings.push(format!("[{name}] skipped: empty part"));
        return None;
    }
    // An open mesh integrates to a number that means nothing; refuse rather than mislead.
    if !MeshInvariants::compute(mesh).watertight {
        warnings.push(format!("[{name}] skipped: not watertight, so its volume is undefined"));
        return None;
    }
    // Density g/cm^3 -> g/mm^3 so a mm mesh gives grams directly.
    match mass_properties(mesh, density / 1000.0) {
        Ok(p) => Some((to_part(name, density, &p), p)),
        Err(e) => {
            warnings.push(format!("[{name}] skipped: {e}"));
            None
        }
    }
}

/// `props` of part `part` with the inserts seated in it folded in (exact: masses add, the centre is mass-weighted, and
/// inertia moves with the parallel-axis theorem). Returns the new properties, the insert names and their mass.
pub(crate) fn with_inserts(props: MassProps, part: &str, inserts: &[Insert]) -> Result<(MassProps, Vec<String>, f64), String> {
    let mine: Vec<&Insert> = inserts.iter().filter(|i| i.part == part).collect();
    if mine.is_empty() {
        return Ok((props, Vec::new(), 0.0));
    }
    let mut all = vec![props];
    for i in &mine {
        all.push(i.mass_props()?);
    }
    let added: f64 = all[1..].iter().map(|p| p.mass).sum();
    let names = mine.iter().map(|i| i.component.name.clone()).collect();
    Ok((combine_mass_properties(&all)?, names, added))
}

impl LoadedInput {
    /// Mass report of a mm-scaled input with no inserts; see [`LoadedInput::mass_report_with`].
    pub fn mass_report(&self, default_density: f64, part_density: &BTreeMap<String, f64>) -> Result<MassReport, String> {
        self.mass_report_with(default_density, part_density, &[])
    }

    /// Mass report of a mm-scaled input. `default_density` (g/cm^3) applies to every part not named
    /// in `part_density`. Parts that overlap are summed, not unioned; the report warns when their
    /// bounding boxes intersect.
    pub fn mass_report_with(&self, default_density: f64, part_density: &BTreeMap<String, f64>, inserts: &[Insert]) -> Result<MassReport, String> {
        if !(default_density.is_finite() && default_density > 0.0) {
            return Err("density must be finite and > 0".into());
        }
        if let Some((n, d)) = part_density.iter().find(|(_, d)| !(d.is_finite() && **d > 0.0)) {
            return Err(format!("density for '{n}' must be finite and > 0 (got {d})"));
        }
        let mut warnings = Vec::new();
        let mut parts = Vec::new();
        let mut raw = Vec::new();
        let mut boxes = Vec::new();
        match &self.geometry {
            LoadedGeometry::Mesh(m) => {
                if let Some((mut pm, p)) = measure("mesh", m, default_density, &mut warnings) {
                    let (p, names, added) = with_inserts(p, "mesh", inserts)?;
                    fold(&mut pm, &p, names, added);
                    parts.push(pm);
                    raw.push(p);
                }
            }
            LoadedGeometry::Scene(s) => {
                for node in s.placed_nodes() {
                    let mesh = node.world_mesh();
                    let d = part_density.get(node.name).copied().unwrap_or(default_density);
                    if let Some((mut pm, p)) = measure(node.name, &mesh, d, &mut warnings) {
                        let (p, names, added) = with_inserts(p, node.name, inserts)?;
                        fold(&mut pm, &p, names, added);
                        boxes.push((node.name.to_string(), mesh.aabb()));
                        parts.push(pm);
                        raw.push(p);
                    }
                }
                for name in part_density.keys() {
                    if !s.placed_nodes().any(|n| n.name == name) {
                        warnings.push(format!("--part-density names '{name}', which is not a part of this scene"));
                    }
                }
            }
        }
        let known: std::collections::BTreeSet<&str> = parts.iter().map(|p| p.name.as_str()).collect();
        if let Some(i) = inserts.iter().find(|i| !known.contains(i.part.as_str())) {
            return Err(format!("insert '{}' names part '{}', which is not a measured part of this input", i.component.name, i.part));
        }
        for i in 0..boxes.len() {
            for j in (i + 1)..boxes.len() {
                let (a, b) = (&boxes[i].1, &boxes[j].1);
                // Boxes that only touch face to face (parts sitting on each other) are not overlapping: the shared plane
                // has to be crossed by more than float noise.
                let eps = 1e-6 * (a.max - a.min).len().max((b.max - b.min).len());
                let overlap = a.min.x < b.max.x - eps && b.min.x < a.max.x - eps && a.min.y < b.max.y - eps && b.min.y < a.max.y - eps && a.min.z < b.max.z - eps && b.min.z < a.max.z - eps;
                if overlap {
                    warnings.push(format!(
                        "bounding boxes of '{}' and '{}' overlap: if the solids overlap their mass is counted twice in the total",
                        boxes[i].0, boxes[j].0
                    ));
                }
            }
        }
        let total = if raw.len() > 1 {
            combine_mass_properties(&raw).ok().map(|p| {
                let mean_density = if p.volume > 0.0 { p.mass / p.volume * 1000.0 } else { default_density };
                to_part("assembly", mean_density, &p)
            })
        } else {
            None
        };
        Ok(MassReport { parts, total, warnings })
    }
}
