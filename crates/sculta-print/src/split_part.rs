// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Split a loaded part along a plane with alignment keys, for printing in pieces.

use serde::{Deserialize, Serialize};
use sculta_core::split::{split_with_keys, Key, SplitPlane};

fn default_clearance() -> f64 {
    0.2
}

/// What `split` is asked to do.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SplitSpec {
    pub plane: SplitPlane,
    #[serde(default)]
    pub keys: Vec<Key>,
    /// Radial gap between a pin and its socket, mm.
    #[serde(default = "default_clearance")]
    pub clearance: f64,
}

pub struct SplitOutput {
    pub a_stl: Vec<u8>,
    pub b_stl: Vec<u8>,
    pub volume_a_mm3: f64,
    pub volume_b_mm3: f64,
}

impl crate::LoadedInput {
    /// Splits one part (mm input). Half `a` is on the side the plane normal points to.
    pub fn split_part(&self, part: Option<&str>, spec: &SplitSpec) -> Result<SplitOutput, String> {
        let mesh = self.pick_part(part).map_err(|e| format!("split: {e}"))?;
        let r = split_with_keys(&mesh, &spec.plane, &spec.keys, spec.clearance, 1)?;
        Ok(SplitOutput {
            a_stl: sculta_core::export::write_stl_binary_bytes(&r.a)?,
            b_stl: sculta_core::export::write_stl_binary_bytes(&r.b)?,
            volume_a_mm3: r.a.signed_volume().abs(),
            volume_b_mm3: r.b.signed_volume().abs(),
        })
    }
}
