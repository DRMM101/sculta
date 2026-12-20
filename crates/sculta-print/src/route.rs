// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Tendon/cable channel cutting for loaded input: picks one part, subtracts the routed channels and
// reports each path's length and tightest bend.

use serde::Serialize;
use sculta_core::mesh::PolyMesh;
use sculta_core::routing::{cut_channels, Route};

#[derive(Debug, Serialize)]
pub struct RouteReport {
    pub name: String,
    pub length_mm: f64,
    /// Tightest bend radius in mm; null for a straight run.
    pub tightest_bend_mm: Option<f64>,
}

pub struct RouteResult {
    pub mesh: PolyMesh,
    pub routes: Vec<RouteReport>,
}

impl crate::LoadedInput {
    /// Like [`Self::pick_part`], but borrows the part when it sits untransformed in the scene instead of cloning
    /// it. The planner holds every part at once, so on a large scene the clones would double its memory.
    pub(crate) fn pick_part_cow(&self, part: &str) -> Result<std::borrow::Cow<'_, PolyMesh>, String> {
        match &self.geometry {
            crate::LoadedGeometry::Mesh(m) => Ok(std::borrow::Cow::Borrowed(m)),
            crate::LoadedGeometry::Scene(s) => s
                .placed_nodes()
                .find(|n| n.name == part)
                .map(|n| n.world_mesh())
                .ok_or_else(|| format!("no part named '{part}' (the scene's parts: {})", s.placed_nodes().map(|n| n.name.to_string()).collect::<Vec<_>>().join(", "))),
        }
    }

    /// The one part to operate on: the single mesh, the named scene part, or a scene's only part.
    pub(crate) fn pick_part(&self, part: Option<&str>) -> Result<PolyMesh, String> {
        match (&self.geometry, part) {
            (crate::LoadedGeometry::Mesh(m), _) => Ok(m.clone()),
            (crate::LoadedGeometry::Scene(s), Some(p)) => s
                .placed_nodes()
                .find(|n| n.name == p)
                .map(|n| n.world_mesh().into_owned())
                .ok_or_else(|| format!("no part named '{p}' (the scene's parts: {})", s.placed_nodes().map(|n| n.name.to_string()).collect::<Vec<_>>().join(", "))),
            (crate::LoadedGeometry::Scene(s), None) => {
                let mut it = s.placed_nodes();
                match (it.next(), it.next()) {
                    (Some(n), None) => Ok(n.world_mesh().into_owned()),
                    _ => Err("a scene of several parts needs a part name".into()),
                }
            }
        }
    }
}

impl crate::LoadedInput {
    /// Cuts `routes` from `part` (a scene part name; optional for a single mesh). The input must
    /// already be in mm.
    pub fn cut_routes(&self, part: Option<&str>, routes: &[Route]) -> Result<RouteResult, String> {
        if routes.is_empty() {
            return Err("route: no routes given".into());
        }
        let mesh = self.pick_part(part)?;
        let (out, paths) = cut_channels(&mesh, routes, 1)?;
        let routes = routes
            .iter()
            .zip(paths)
            .map(|(r, p)| RouteReport {
                name: r.name.clone(),
                length_mm: p.length,
                tightest_bend_mm: p.tightest_bend.is_finite().then_some(p.tightest_bend),
            })
            .collect();
        Ok(RouteResult { mesh: out, routes })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cuts_a_named_part_and_reports_path_lengths() {
        let block = sculta_core::primitives::make_box(40.0, 20.0, 20.0, 1);
        let bb = block.aabb();
        let cz = (bb.min.z + bb.max.z) * 0.5;
        let input = crate::LoadedInput {
            source_label: "t".into(),
            is_sculta_source: false,
            mesh_unit: None,
            geometry: crate::LoadedGeometry::Mesh(block),
        };
        let r = Route { name: "tendon".into(), points: vec![[bb.min.x - 5.0, 0.0, cz], [bb.max.x + 5.0, 0.0, cz]], radius: 1.5, min_bend_radius: 5.0 };
        let res = input.cut_routes(None, &[r]).unwrap();
        assert_eq!(res.routes.len(), 1);
        assert!((res.routes[0].length_mm - 50.0).abs() < 0.1);
        assert!(res.routes[0].tightest_bend_mm.is_none_or(|b| b > 1e4));
        assert!(input.cut_routes(None, &[]).is_err());
    }
}
