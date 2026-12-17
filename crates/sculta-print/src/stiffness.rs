// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Stiffness estimates for graded lattices and layer stacks (no geometry needed): see `sculta_core::stiffness`.

use serde::{Deserialize, Serialize};
use sculta_core::stiffness::{lattice_stiffness, stack_stiffness, LatticeResult, LatticeStiffness, LayerStiffness, StackResult};

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StiffnessSpec {
    #[serde(default)]
    pub lattices: Vec<LatticeStiffness>,
    /// Layers bottom to top.
    #[serde(default)]
    pub layers: Vec<LayerStiffness>,
}

#[derive(Debug, Serialize)]
pub struct StiffnessReport {
    pub lattices: Vec<LatticeResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stack: Option<StackResult>,
    pub note: &'static str,
}

/// Estimates every lattice and the layer stack in `spec`.
pub fn run(spec: &StiffnessSpec) -> Result<StiffnessReport, String> {
    if spec.lattices.is_empty() && spec.layers.is_empty() {
        return Err("stiffness: give at least one lattice or layer".into());
    }
    let lattices = spec.lattices.iter().map(lattice_stiffness).collect::<Result<Vec<_>, _>>()?;
    let stack = if spec.layers.is_empty() { None } else { Some(stack_stiffness(&spec.layers)?) };
    Ok(StiffnessReport { lattices, stack, note: "Design estimates for comparing options; calibrate against a printed test piece." })
}
