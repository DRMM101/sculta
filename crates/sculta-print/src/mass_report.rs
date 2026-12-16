// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Mass, centre of mass and inertia of every part in a loaded scene (already in mm), plus the
// assembly total, in print-friendly units: cm^3, grams, mm, g*mm^2.

use std::collections::BTreeMap;

use sculta_core::invariants::MeshInvariants;
use sculta_core::mass::{combine_mass_properties, mass_properties, MassProps};
use sculta_core::mesh::PolyMesh;
use serde::Serialize;

use crate::{LoadedGeometry, LoadedInput};

#[derive(Debug, Clone, Serialize)]
pub struct PartMass {
    pub name: String,
    pub density_g_cm3: f64,
    pub volume_cm3: f64,
    pub mass_g: f64,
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

fn to_part(name: &str, density: f64, p: &MassProps) -> PartMass {
    PartMass {
        name: name.to_string(),
        density_g_cm3: density,
        volume_cm3: p.volume / 1000.0,
        mass_g: p.mass,
        com_mm: [p.com.x, p.com.y, p.com.z],
        inertia_g_mm2: p.inertia,
    }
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

impl LoadedInput {
    /// Mass report of a mm-scaled input. `default_density` (g/cm^3) applies to every part not named
    /// in `part_density`. Parts that overlap are summed, not unioned; the report warns when their
    /// bounding boxes intersect.
    pub fn mass_report(&self, default_density: f64, part_density: &BTreeMap<String, f64>) -> Result<MassReport, String> {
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
                if let Some((pm, p)) = measure("mesh", m, default_density, &mut warnings) {
                    parts.push(pm);
                    raw.push(p);
                }
            }
            LoadedGeometry::Scene(s) => {
                for node in s.placed_nodes() {
                    let mesh = node.world_mesh();
                    let d = part_density.get(node.name).copied().unwrap_or(default_density);
                    if let Some((pm, p)) = measure(node.name, &mesh, d, &mut warnings) {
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
        for i in 0..boxes.len() {
            for j in (i + 1)..boxes.len() {
                let (a, b) = (&boxes[i].1, &boxes[j].1);
                let overlap = a.min.x <= b.max.x && b.min.x <= a.max.x && a.min.y <= b.max.y && b.min.y <= a.max.y && a.min.z <= b.max.z && b.min.z <= a.max.z;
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
