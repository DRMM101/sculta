// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Compliance and fit features applied in order to one part: graded lattice, living-hinge groove,
// and compensated pins and holes.

use serde::{Deserialize, Serialize};
use sculta_core::component::{check_insertion, cut_pocket, BuildSpec, Component, Insertion, PocketReport, PocketSpec};
use sculta_core::fit::{add_pin, cut_groove, cut_hole, fit_radii, Site};
use sculta_core::sdf::{graded_lattice_mesh, shell_mesh, wrap_mesh, LatticeKind, LatticeSpec};

fn zero() -> f64 {
    0.0
}

fn two() -> usize {
    2
}

fn default_clearance() -> f64 {
    0.2
}

fn default_wall() -> f64 {
    1.0
}

/// One step. Unknown fields are rejected.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum FeatureOp {
    /// Lattice infill whose strut thickness runs from `strut` to `strut_end` along `axis` (0-2).
    GradedLattice {
        cell: f64,
        strut: f64,
        strut_end: f64,
        axis: usize,
        #[serde(default = "zero")]
        shell: f64,
        #[serde(default)]
        kind: Option<String>,
        /// Voxel size in mm; 0 picks one.
        #[serde(default = "zero")]
        voxel: f64,
    },
    /// Hollow the part to a wall that runs from `t_start` to `t_end` along `axis` (default z).
    Shell {
        t_start: f64,
        t_end: f64,
        #[serde(default = "two")]
        axis: usize,
        #[serde(default = "zero")]
        voxel: f64,
    },
    /// A sleeve around the part: material from `gap` to `gap + thickness` off its surface.
    Wrap {
        thickness: f64,
        #[serde(default = "zero")]
        gap: f64,
        #[serde(default = "zero")]
        voxel: f64,
    },
    /// A groove across the surface that leaves a thin web to bend.
    LivingHinge { at: Site, along: [f64; 3], length: f64, width: f64, depth: f64 },
    /// A blind hole sized so that, once printed, it is `radius + clearance`.
    Hole {
        at: Site,
        radius: f64,
        depth: f64,
        #[serde(default = "zero")]
        clearance: f64,
        #[serde(default = "zero")]
        compensation: f64,
    },
    /// A pocket for a drop-in component, cut straight down from the surface so it can be pushed in.
    Pocket {
        at: Site,
        component: Component,
        /// Turn about the surface normal, in degrees.
        #[serde(default = "zero")]
        spin_deg: f64,
        /// How far below the surface the component's top sits (0 = flush).
        #[serde(default = "zero")]
        recess: f64,
        #[serde(default = "default_clearance")]
        clearance: f64,
        /// Least material to leave around and under the pocket.
        #[serde(default = "default_wall")]
        min_wall: f64,
    },
    /// A pin sized so that, once printed, it is `radius`.
    Pin {
        at: Site,
        radius: f64,
        length: f64,
        #[serde(default = "zero")]
        compensation: f64,
    },
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FeatureSpec {
    pub ops: Vec<FeatureOp>,
    /// Build direction, layer height and pause support, used to check every pocket can be filled.
    #[serde(default)]
    pub build: BuildSpec,
}

#[derive(Debug, Serialize)]
pub struct FeatureStep {
    pub op: String,
    pub volume_mm3: f64,
    /// Modelled radius for pins and holes (after compensation).
    pub modelled_radius_mm: Option<f64>,
    /// For a pocket: the component placed in it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub placed: Option<PocketReport>,
    /// For a pocket: how the component gets in, checked against the finished part.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub insertion: Option<Insertion>,
}

pub struct FeatureOutput {
    pub stl: Vec<u8>,
    pub steps: Vec<FeatureStep>,
}

impl crate::LoadedInput {
    /// Applies `spec` to one part (mm input) and returns the result as STL.
    pub fn apply_features(&self, part: Option<&str>, spec: &FeatureSpec) -> Result<FeatureOutput, String> {
        if spec.ops.is_empty() {
            return Err("features: no ops given".into());
        }
        let mut mesh = self.pick_part(part).map_err(|e| format!("features: {e}"))?;
        let mut steps = Vec::new();
        // Pockets to re-check on the finished part: later ops can close the way in.
        let mut pockets: Vec<(usize, &Site, &Component, PocketSpec)> = Vec::new();
        for (i, op) in spec.ops.iter().enumerate() {
            let id = 1 + i as u32;
            let mut placed = None;
            let (name, radius) = match op {
                FeatureOp::GradedLattice { cell, strut, strut_end, axis, shell, kind, voxel } => {
                    let kind = LatticeKind::parse(kind.as_deref().unwrap_or("cubic"))?;
                    let spec = LatticeSpec { cell: *cell, strut: *strut, shell: *shell, kind };
                    mesh = graded_lattice_mesh(&mesh, &spec, *axis, *strut_end, *voxel, false, id)?;
                    ("graded_lattice", None)
                }
                FeatureOp::Shell { t_start, t_end, axis, voxel } => {
                    mesh = shell_mesh(&mesh, *t_start, *t_end, *axis, *voxel, false, id)?;
                    ("shell", None)
                }
                FeatureOp::Wrap { thickness, gap, voxel } => {
                    mesh = wrap_mesh(&mesh, *gap, *thickness, *voxel, false, id)?;
                    ("wrap", None)
                }
                FeatureOp::LivingHinge { at, along, length, width, depth } => {
                    mesh = cut_groove(&mesh, at, *along, *length, *width, *depth, id)?;
                    ("living_hinge", None)
                }
                FeatureOp::Hole { at, radius, depth, clearance, compensation } => {
                    let (_, hole) = fit_radii(*radius, *clearance, *compensation)?;
                    mesh = cut_hole(&mesh, at, hole, *depth, id)?;
                    ("hole", Some(hole))
                }
                FeatureOp::Pocket { at, component, spin_deg, recess, clearance, min_wall } => {
                    let (m, report) = cut_pocket(&mesh, component, at, PocketSpec { spin_deg: *spin_deg, recess: *recess, clearance: *clearance, min_wall: *min_wall }, id)?;
                    mesh = m;
                    placed = Some(report);
                    pockets.push((i, at, component, PocketSpec { spin_deg: *spin_deg, recess: *recess, clearance: *clearance, min_wall: *min_wall }));
                    ("pocket", None)
                }
                FeatureOp::Pin { at, radius, length, compensation } => {
                    let (pin, _) = fit_radii(*radius, 0.0, *compensation)?;
                    mesh = add_pin(&mesh, at, pin, *length, id)?;
                    ("pin", Some(pin))
                }
            };
            steps.push(FeatureStep { op: name.to_string(), volume_mm3: mesh.signed_volume().abs(), modelled_radius_mm: radius, placed, insertion: None });
        }
        for (i, at, comp, pocket) in pockets {
            steps[i].insertion = Some(check_insertion(&mesh, comp, at, pocket, &spec.build, 1 + spec.ops.len() as u32 + i as u32)?);
        }
        Ok(FeatureOutput { stl: sculta_core::export::write_stl_binary_bytes(&mesh)?, steps })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_unknown_ops_and_typos() {
        assert!(serde_json::from_str::<FeatureSpec>(r#"{"ops":[{"op":"weld"}]}"#).is_err());
        assert!(serde_json::from_str::<FeatureSpec>(r#"{"ops":[{"op":"pin","at":{"point":[0,0,0],"normal":[0,0,1]},"radius":2,"length":4,"compensaton":0.1}]}"#).is_err());
    }
}
