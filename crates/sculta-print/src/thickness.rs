// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Wall-thickness map of one part: min, max, mean, a histogram and the thinnest spots.

use serde::Serialize;
use sculta_core::sdf::thickness_map;

#[derive(Debug, Serialize)]
pub struct ThinSpot {
    pub face: usize,
    pub at_mm: [f64; 3],
    pub thickness_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct ThicknessReport {
    pub faces: usize,
    /// Voxel size used, mm. Readings are good to about half of it; pass a smaller voxel for thin walls.
    pub voxel_mm: f64,
    pub min_mm: f64,
    pub max_mm: f64,
    pub mean_mm: f64,
    /// Faces whose wall is thicker than the cap (read as the cap).
    pub capped: usize,
    /// Faces thinner than `below_mm`, when one was asked for.
    pub below_count: Option<usize>,
    /// Ten bins from 0 to the cap: face counts.
    pub histogram: Vec<usize>,
    pub thinnest: Vec<ThinSpot>,
}

impl crate::LoadedInput {
    /// Measures wall thickness at every face of one part (mm input). `voxel` 0 picks a size.
    pub fn thickness_report(&self, part: Option<&str>, cap: f64, voxel: f64, below: Option<f64>) -> Result<ThicknessReport, String> {
        let mesh = self.pick_part(part).map_err(|e| format!("thickness: {e}"))?;
        let map = thickness_map(&mesh, cap, voxel)?;
        let valid: Vec<(usize, f64)> = map.per_face.iter().enumerate().filter(|(_, t)| t.is_finite()).map(|(i, t)| (i, *t as f64)).collect();
        if valid.is_empty() {
            return Err("thickness: no measurable faces".into());
        }
        let n = valid.len() as f64;
        let mut hist = vec![0usize; 10];
        for (_, t) in &valid {
            hist[((t / cap) * 10.0).floor().clamp(0.0, 9.0) as usize] += 1;
        }
        let mut sorted = valid.clone();
        sorted.sort_by(|a, b| a.1.total_cmp(&b.1));
        let thinnest = sorted
            .iter()
            .take(10)
            .map(|&(fi, t)| {
                let vs = &mesh.faces[fi].verts;
                let c = vs.iter().fold(sculta_core::math::Vec3::ZERO, |a, &v| a + mesh.verts[v]) * (1.0 / vs.len().max(1) as f64);
                ThinSpot { face: fi, at_mm: [c.x, c.y, c.z], thickness_mm: t }
            })
            .collect();
        Ok(ThicknessReport {
            faces: valid.len(),
            voxel_mm: map.voxel,
            min_mm: sorted[0].1,
            max_mm: sorted[sorted.len() - 1].1,
            mean_mm: valid.iter().map(|v| v.1).sum::<f64>() / n,
            capped: map.capped,
            below_count: below.map(|b| valid.iter().filter(|v| v.1 < b).count()),
            histogram: hist,
            thinnest,
        })
    }
}
