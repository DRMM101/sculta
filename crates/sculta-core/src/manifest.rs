// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// Scene manifest: a JSON sidecar that says which files make up a scene, where each part sits in world space and how it is
// tagged. Specs select parts by tag (`#bone`) instead of by name patterns, and a scene built from a manifest is checked
// for the two placement mistakes that silently ruin an assembly plan: parts in print-layout positions and repeated parts.

use crate::mesh::PolyMesh;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// The manifest format version this build reads and writes.
pub const MANIFEST_VERSION: u32 = 1;

/// One part of a manifest scene.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct ManifestPart {
    /// Scene part name; unique within the manifest.
    pub name: String,
    /// Mesh file (`.stl`, `.obj`, `.glb`), absolute or relative to the manifest's folder. Empty for a manifest written from a scene.
    #[serde(default)]
    pub file: String,
    /// Free-form labels a spec can select by (`#bone`, `#collection:Spine`).
    #[serde(default)]
    pub tags: Vec<String>,
    /// Placement of the file's mesh in the scene: a row-major 4x4 matrix, rotation and translation only. Absent when the file is already in world space.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transform: Option<[f64; 16]>,
}

/// A scene described by files and tags.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct SceneManifest {
    #[serde(default = "default_version")]
    pub version: u32,
    /// Unit of the file coordinates (`mm`, `m`, ...); informational, the scene unit decides how the meshes are read.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub units: Option<String>,
    pub parts: Vec<ManifestPart>,
}

fn default_version() -> u32 {
    MANIFEST_VERSION
}

impl SceneManifest {
    /// Reads and checks a manifest from JSON text.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let m: SceneManifest = serde_json::from_str(text).map_err(|e| format!("manifest: {e}"))?;
        m.validate()?;
        Ok(m)
    }

    /// Reads and checks a manifest file.
    pub fn read_file(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("manifest '{}': {e}", path.display()))?;
        Self::from_json(&text)
    }

    fn validate(&self) -> Result<(), String> {
        if self.version != MANIFEST_VERSION {
            return Err(format!("manifest: version {} is not supported (this build reads version {MANIFEST_VERSION})", self.version));
        }
        let mut seen = BTreeSet::new();
        for p in &self.parts {
            if p.name.is_empty() {
                return Err("manifest: a part has an empty name".into());
            }
            if !seen.insert(p.name.as_str()) {
                return Err(format!("manifest: part '{}' is listed twice", p.name));
            }
            if let Some(t) = &p.transform {
                check_rigid(&p.name, t)?;
            }
        }
        Ok(())
    }

    /// Tags by part name, for selecting parts in a spec.
    pub fn tag_map(&self) -> BTreeMap<String, Vec<String>> {
        self.parts.iter().map(|p| (p.name.clone(), p.tags.clone())).collect()
    }

    /// The parts that carry `tag` (all parts when `tag` is `None`), in manifest order.
    pub fn select(&self, tag: Option<&str>) -> Vec<&ManifestPart> {
        self.parts.iter().filter(|p| tag.is_none_or(|t| p.tags.iter().any(|x| x == t))).collect()
    }

    /// Serialises to pretty JSON.
    pub fn to_json(&self) -> Result<String, String> {
        serde_json::to_string_pretty(self).map_err(|e| format!("manifest: {e}"))
    }
}

/// A manifest transform must be a rigid placement: an orthonormal rotation with determinant +1 and a bottom row of 0 0 0 1.
fn check_rigid(name: &str, t: &[f64; 16]) -> Result<(), String> {
    let bad = |why: &str| Err(format!("manifest: part '{name}' transform {why}"));
    if t.iter().any(|v| !v.is_finite()) {
        return bad("has a value that is not a number");
    }
    if (t[12], t[13], t[14], t[15]) != (0.0, 0.0, 0.0, 1.0) {
        return bad("must end in the row 0 0 0 1");
    }
    let r = [[t[0], t[1], t[2]], [t[4], t[5], t[6]], [t[8], t[9], t[10]]];
    for i in 0..3 {
        for j in 0..3 {
            let dot: f64 = (0..3).map(|k| r[i][k] * r[j][k]).sum();
            if (dot - if i == j { 1.0 } else { 0.0 }).abs() > 1e-6 {
                return bad("must be a rotation and a move only (no scale, shear or mirror)");
            }
        }
    }
    let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    if det < 0.0 {
        return bad("must not mirror the part");
    }
    Ok(())
}

/// Places `mesh` by a row-major rigid 4x4 `t` (see [`ManifestPart::transform`]).
pub fn apply_transform(mesh: &mut PolyMesh, t: &[f64; 16]) {
    for v in &mut mesh.verts {
        let (x, y, z) = (v.x, v.y, v.z);
        v.x = t[0] * x + t[1] * y + t[2] * z + t[3];
        v.y = t[4] * x + t[5] * y + t[6] * z + t[7];
        v.z = t[8] * x + t[9] * y + t[10] * z + t[11];
    }
    // Analytic surface fits are in the old frame; dropping them leaves the mesh exact and the faces plain.
    mesh.surfaces.clear();
    for f in &mut mesh.faces {
        f.surface = None;
    }
}

/// Shape facts of one loaded part, for [`placement_warnings`].
#[derive(Debug, Clone, Copy)]
pub struct PartShape<'a> {
    pub name: &'a str,
    pub faces: usize,
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// Most names a warning lists before it says "...".
const WARN_NAMES: usize = 8;

fn list(names: &[&str]) -> String {
    let shown: Vec<&str> = names.iter().copied().take(WARN_NAMES).collect();
    format!("{}{}", shown.join(", "), if names.len() > shown.len() { ", ..." } else { "" })
}

/// Checks for the two mistakes that make an assembly plan meaningless without any error: parts in print-layout positions
/// (each laid out with a corner at the origin instead of where it sits in the body) and parts loaded twice (the same
/// shape under two names, e.g. a part's world copy and its print copy). Returns warnings, none when the scene looks sound.
pub fn placement_warnings(parts: &[PartShape]) -> Vec<String> {
    let mut out = Vec::new();
    // A corner within `ORIGIN_TOL` of the origin on all three axes; real parts of a body seldom all sit like that.
    const ORIGIN_TOL: f64 = 1.0;
    let at_origin: Vec<&str> = parts.iter().filter(|p| p.min.iter().all(|v| v.abs() <= ORIGIN_TOL)).map(|p| p.name).collect();
    if parts.len() >= 4 && at_origin.len() * 2 >= parts.len() {
        out.push(format!(
            "{} of {} parts have a corner at the origin, which looks like print-layout positions rather than world positions: {} (give each part its world transform in the manifest, or export in world space)",
            at_origin.len(),
            parts.len(),
            list(&at_origin)
        ));
    }
    // Same face count and same box size (to 0.01) under different names.
    let mut by_shape: BTreeMap<(usize, [i64; 3]), Vec<&str>> = BTreeMap::new();
    for p in parts {
        let key = (p.faces, [0, 1, 2].map(|k| ((p.max[k] - p.min[k]) * 100.0).round() as i64));
        by_shape.entry(key).or_default().push(p.name);
    }
    let repeats: Vec<&Vec<&str>> = by_shape.iter().filter(|(k, v)| v.len() > 1 && k.0 > 0).map(|(_, v)| v).collect();
    if !repeats.is_empty() {
        let groups: Vec<String> = repeats.iter().take(WARN_NAMES).map(|v| v.join(" = ")).collect();
        out.push(format!(
            "{} group(s) of parts have the same face count and size, so they may be one part loaded twice: {}{}",
            repeats.len(),
            groups.join("; "),
            if repeats.len() > WARN_NAMES { "; ..." } else { "" }
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(name: &str, tags: &[&str]) -> ManifestPart {
        ManifestPart { name: name.into(), file: format!("{name}.stl"), tags: tags.iter().map(|t| (*t).into()).collect(), transform: None }
    }

    #[test]
    fn manifest_roundtrips_and_selects_by_tag() {
        let m = SceneManifest { version: 1, units: Some("mm".into()), parts: vec![part("a", &["bone"]), part("b", &["soft", "bone"]), part("c", &["soft"])] };
        let back = SceneManifest::from_json(&m.to_json().expect("serialise")).expect("parse");
        assert_eq!(back, m);
        assert_eq!(back.select(Some("bone")).iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["a", "b"]);
        assert_eq!(back.select(None).len(), 3);
        assert_eq!(back.tag_map()["b"], ["soft", "bone"]);
    }

    #[test]
    fn manifest_rejects_duplicate_names_and_bad_transforms() {
        let dup = r#"{"parts":[{"name":"a"},{"name":"a"}]}"#;
        assert!(SceneManifest::from_json(dup).expect_err("duplicate").contains("listed twice"));
        let scaled = r#"{"parts":[{"name":"a","transform":[2,0,0,0, 0,2,0,0, 0,0,2,0, 0,0,0,1]}]}"#;
        assert!(SceneManifest::from_json(scaled).expect_err("scaled").contains("rotation and a move only"));
        let mirrored = r#"{"parts":[{"name":"a","transform":[-1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]}]}"#;
        assert!(SceneManifest::from_json(mirrored).expect_err("mirrored").contains("mirror"));
        assert!(SceneManifest::from_json(r#"{"version":9,"parts":[]}"#).expect_err("version").contains("version 9"));
    }

    #[test]
    fn transform_moves_vertices() {
        let mut m = crate::primitives::make_box(2.0, 2.0, 2.0, 1);
        // Quarter turn about z, then move 10 along x.
        apply_transform(&mut m, &[0.0, -1.0, 0.0, 10.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        let bb = m.aabb();
        assert!((bb.min.x - 9.0).abs() < 1e-9 && (bb.max.x - 11.0).abs() < 1e-9);
    }

    #[test]
    fn placement_warnings_flag_print_layout_and_repeats() {
        let shape = |name: &'static str, faces: usize, min: [f64; 3], size: f64| PartShape { name, faces, min, max: [min[0] + size, min[1] + size, min[2] + size] };
        let layout = [shape("a", 10, [0.0; 3], 5.0), shape("b", 11, [0.2, 0.0, 0.1], 6.0), shape("c", 12, [0.0; 3], 7.0), shape("d", 13, [0.0; 3], 8.0)];
        assert!(placement_warnings(&layout).iter().any(|w| w.contains("print-layout")));
        let world = [shape("a", 10, [50.0, 3.0, 9.0], 5.0), shape("b", 11, [-20.0, 4.0, 30.0], 6.0), shape("c", 12, [7.0, 7.0, 7.0], 7.0), shape("d", 13, [70.0, 1.0, 5.0], 8.0)];
        assert!(placement_warnings(&world).is_empty());
        let twice = [shape("rib", 100, [50.0, 3.0, 9.0], 5.0), shape("rib_v2", 100, [0.0, 0.0, 0.0], 5.0), shape("x", 7, [10.0, 10.0, 10.0], 3.0)];
        let w = placement_warnings(&twice);
        assert!(w.iter().any(|w| w.contains("rib = rib_v2")), "{w:?}");
    }
}
