// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Layer stack: skin, fat and structure cut from one body as separate solids, each with its own thickness
// (graded along an axis) and its own material, ready to export as one object per layer.

use serde::{Deserialize, Serialize};
use sculta_core::mesh::{Material, PolyMesh};
use sculta_core::sdf::layer_stack_mesh;

fn two() -> usize {
    2
}

fn zero() -> f64 {
    0.0
}

/// One layer under the surface. Layers are listed outermost first; what is left inside becomes the core.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LayerSpec {
    pub name: String,
    /// Thickness at the low end of the part along the axis, mm.
    pub t_start: f64,
    /// Thickness at the high end; defaults to `t_start` (an even layer).
    #[serde(default)]
    pub t_end: Option<f64>,
    /// Display colour `[r, g, b]` (0-255) for the layer's material.
    #[serde(default)]
    pub color: Option<[u8; 3]>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LayersSpec {
    pub layers: Vec<LayerSpec>,
    /// Name and colour of what is left inside.
    #[serde(default = "core_name")]
    pub core: String,
    #[serde(default)]
    pub core_color: Option<[u8; 3]>,
    #[serde(default = "two")]
    pub axis: usize,
    #[serde(default = "zero")]
    pub voxel: f64,
}

fn core_name() -> String {
    "core".into()
}

#[derive(Debug, Serialize)]
pub struct LayerReport {
    pub name: String,
    pub volume_mm3: f64,
    /// Thickness at each end of the part, as asked (the core has none).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub thickness_mm: Option<[f64; 2]>,
}

pub struct LayersOutput {
    /// One closed solid per layer then the core, each with its own material.
    pub parts: Vec<(String, PolyMesh)>,
    pub layers: Vec<LayerReport>,
    pub body_volume_mm3: f64,
    /// Layer volumes summed, as a share of the body; close to 100 when they nest without gaps or overlap.
    pub filled_pct: f64,
}

/// Default colours: skin, fat, then bands of grey for any further layers; the core is dark.
const PALETTE: [[u8; 3]; 3] = [[224, 172, 140], [250, 226, 150], [150, 150, 160]];

fn material(name: &str, c: [u8; 3]) -> Material {
    Material { name: name.to_string(), color: [c[0] as f32 / 255.0, c[1] as f32 / 255.0, c[2] as f32 / 255.0, 1.0], ..Material::default() }
}

impl crate::LoadedInput {
    /// Cuts one part (mm input) into concentric layers.
    pub fn layer_stack(&self, part: Option<&str>, spec: &LayersSpec) -> Result<LayersOutput, String> {
        let body = self.pick_part(part).map_err(|e| format!("layers: {e}"))?;
        let mut names: Vec<&str> = spec.layers.iter().map(|l| l.name.as_str()).collect();
        names.push(&spec.core);
        if names.iter().any(|n| n.trim().is_empty()) {
            return Err("layers: every layer needs a name".into());
        }
        let mut seen = std::collections::HashSet::new();
        if let Some(dup) = names.iter().find(|n| !seen.insert(**n)) {
            return Err(format!("layers: the name '{dup}' is used twice"));
        }
        let thick: Vec<(f64, f64)> = spec.layers.iter().map(|l| (l.t_start, l.t_end.unwrap_or(l.t_start))).collect();
        let meshes = layer_stack_mesh(&body, &thick, spec.axis, spec.voxel, false, 1)?;
        let body_volume = body.signed_volume().abs();
        let mut parts = Vec::new();
        let mut layers = Vec::new();
        let mut sum = 0.0;
        for (i, mut m) in meshes.into_iter().enumerate() {
            let (name, colour, t) = match spec.layers.get(i) {
                Some(l) => (l.name.clone(), l.color.unwrap_or(PALETTE[i.min(PALETTE.len() - 1)]), Some([l.t_start, l.t_end.unwrap_or(l.t_start)])),
                None => (spec.core.clone(), spec.core_color.unwrap_or([90, 60, 60]), None),
            };
            m.assign_material(material(&name, colour), None);
            let v = m.signed_volume().abs();
            sum += v;
            layers.push(LayerReport { name: name.clone(), volume_mm3: v, thickness_mm: t });
            parts.push((name, m));
        }
        Ok(LayersOutput { parts, layers, body_volume_mm3: body_volume, filled_pct: if body_volume > 0.0 { 100.0 * sum / body_volume } else { 0.0 } })
    }
}

impl LayersOutput {
    /// Writes one STL per layer (`<index>_<name>.stl`, outermost first) and a `layers.3mf` holding them all as separate
    /// objects with their own materials. Layer names are reduced to safe file-name characters.
    pub fn write_into(&self, dir: &std::path::Path, printer: &crate::PrinterProfile, material: &crate::MaterialProfile) -> Result<Vec<String>, String> {
        std::fs::create_dir_all(dir).map_err(|e| format!("cannot create '{}': {e}", dir.display()))?;
        let mut files = Vec::new();
        for (i, (name, mesh)) in self.parts.iter().enumerate() {
            // SECURITY: the name comes from the caller; keep it to plain characters so it cannot leave `dir`.
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
            let file = format!("{}_{safe}.stl", i + 1);
            let bytes = sculta_core::export::write_stl_binary_bytes(mesh)?;
            std::fs::write(dir.join(&file), bytes).map_err(|e| format!("cannot write '{file}': {e}"))?;
            files.push(file);
        }
        let opts = crate::export_3mf::Export3mfOptions { part_name: "layers".into(), include_thumbnail: false, ..Default::default() };
        let bytes = crate::export_3mf::export_3mf_named_parts_bytes(&self.parts, printer, material, &opts).map_err(|e| e.to_string())?;
        std::fs::write(dir.join("layers.3mf"), bytes).map_err(|e| format!("cannot write 'layers.3mf': {e}"))?;
        files.push("layers.3mf".into());
        Ok(files)
    }
}
