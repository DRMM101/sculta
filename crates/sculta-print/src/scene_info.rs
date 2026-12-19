// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// What is in a scene: its parts, with where they are and how big, so joints, sites and routes need no guessing.

use serde::Serialize;
use sculta_core::invariants::MeshInvariants;

#[derive(Debug, Serialize)]
pub struct PartInfo {
    pub name: String,
    /// Corners of the bounding box, mm, world.
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub size: [f64; 3],
    pub centre: [f64; 3],
    pub faces: usize,
    pub watertight: bool,
    /// Volume of the closed solid, mm^3 (0 when it is not watertight).
    pub volume_mm3: f64,
}

#[derive(Debug, Serialize)]
pub struct SceneInfo {
    pub parts: Vec<PartInfo>,
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl crate::LoadedInput {
    /// Lists the parts of a mm-scaled input.
    pub fn scene_info(&self) -> Result<SceneInfo, String> {
        let mut parts = Vec::new();
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for name in crate::harness::part_names(self) {
            let m = self.pick_part(Some(&name))?;
            let b = m.aabb();
            let inv = MeshInvariants::compute(&m);
            let (mn, mx) = ([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z]);
            for k in 0..3 {
                lo[k] = lo[k].min(mn[k]);
                hi[k] = hi[k].max(mx[k]);
            }
            parts.push(PartInfo {
                name,
                min: mn,
                max: mx,
                size: [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]],
                centre: [(mn[0] + mx[0]) / 2.0, (mn[1] + mx[1]) / 2.0, (mn[2] + mx[2]) / 2.0],
                faces: m.faces.len(),
                watertight: inv.watertight,
                volume_mm3: if inv.watertight { inv.signed_volume.abs() } else { 0.0 },
            });
        }
        Ok(SceneInfo { parts, min: lo, max: hi })
    }
}
