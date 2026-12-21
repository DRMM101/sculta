// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// What is in a scene: its parts, with where they are and how big, so joints, sites and routes need no guessing.

use serde::Serialize;
use sculta_core::invariants::MeshInvariants;

#[derive(Debug, Serialize)]
pub struct PartInfo {
    pub name: String,
    /// Left out with `names_only`.
    #[serde(flatten, skip_serializing_if = "Option::is_none")]
    pub detail: Option<PartDetail>,
    /// Manifest tags of the part (only when a manifest is given).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tags: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct PartDetail {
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
    /// Parts in the scene, and how many of them `parts` lists (`filter` and `limit` can shorten it).
    pub total_parts: usize,
    pub parts: Vec<PartInfo>,
    /// Counts by name prefix (the text before the first digit, `_` or `-` run), to see a big scene's families at a glance.
    pub families: std::collections::BTreeMap<String, usize>,
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// Parts per manifest tag (only when a manifest is given), to see which `#tag` selectors exist and how many parts each picks.
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub tag_counts: std::collections::BTreeMap<String, usize>,
    /// Placement problems found when no filter is given: parts in print-layout positions, parts that may be loaded twice.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
    /// The scene as a manifest (names and tags of every part, no files), when `manifest_out` is asked for: save it as the scene's sidecar.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub manifest: Option<sculta_core::manifest::SceneManifest>,
}

/// What to list: `filter` picks parts by name (exact, `prefix*` or `#tag` with a manifest), `names_only` leaves out the boxes and volumes,
/// `limit` cuts the list (0 = no cut).
#[derive(Debug, Clone, Default)]
pub struct SceneQuery {
    pub filter: Vec<String>,
    pub names_only: bool,
    pub limit: usize,
    /// A scene manifest file: its tags are shown per part and `filter` may select by `#tag`.
    pub manifest: Option<String>,
    /// Include the scene as a manifest in the result.
    pub manifest_out: bool,
}

/// The family of a part name: its text up to the first digit run, with trailing `_` or `-` dropped (`finger_3` and
/// `finger_12` are both `finger`), so a scene of thousands of parts shows as a few dozen lines.
fn family(name: &str) -> String {
    let head: &str = name.find(|c: char| c.is_ascii_digit()).map_or(name, |i| &name[..i]);
    let head = head.trim_end_matches(['_', '-', '.']);
    if head.is_empty() { name.to_string() } else { head.to_string() }
}

impl crate::LoadedInput {
    /// Lists the parts of a mm-scaled input.
    pub fn scene_info(&self, q: &SceneQuery) -> Result<SceneInfo, String> {
        let all = crate::harness::part_names(self);
        let tags = match &q.manifest {
            Some(path) => sculta_core::manifest::SceneManifest::read_file(std::path::Path::new(path))?.tag_map(),
            None => crate::harness::TagMap::new(),
        };
        let picked = if q.filter.is_empty() { all.clone() } else { crate::harness::expand_selectors(&q.filter, &all, &tags, "scene")? };
        let mut tag_counts: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
        for n in &all {
            for t in tags.get(n).into_iter().flatten() {
                *tag_counts.entry(t.clone()).or_default() += 1;
            }
        }
        let mut families: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
        let mut parts = Vec::new();
        let mut shapes: Vec<(String, usize, [f64; 3], [f64; 3])> = Vec::new();
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for name in &all {
            *families.entry(family(name)).or_default() += 1;
        }
        for name in picked {
            let m = self.pick_part(Some(&name))?;
            let b = m.aabb();
            let (mn, mx) = ([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z]);
            shapes.push((name.clone(), m.faces.len(), mn, mx));
            for k in 0..3 {
                lo[k] = lo[k].min(mn[k]);
                hi[k] = hi[k].max(mx[k]);
            }
            if q.limit > 0 && parts.len() >= q.limit {
                continue;
            }
            let detail = if q.names_only {
                None
            } else {
                let inv = MeshInvariants::compute(&m);
                Some(PartDetail {
                    min: mn,
                    max: mx,
                    size: [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]],
                    centre: [(mn[0] + mx[0]) / 2.0, (mn[1] + mx[1]) / 2.0, (mn[2] + mx[2]) / 2.0],
                    faces: m.faces.len(),
                    watertight: inv.watertight,
                    volume_mm3: if inv.watertight { inv.signed_volume.abs() } else { 0.0 },
                })
            };
            let tags_of = tags.get(&name).cloned().unwrap_or_default();
            parts.push(PartInfo { name, detail, tags: tags_of });
        }
        let warnings = if q.filter.is_empty() {
            let views: Vec<sculta_core::manifest::PartShape> = shapes.iter().map(|(n, f, mn, mx)| sculta_core::manifest::PartShape { name: n, faces: *f, min: *mn, max: *mx }).collect();
            sculta_core::manifest::placement_warnings(&views)
        } else {
            Vec::new()
        };
        let manifest = q.manifest_out.then(|| sculta_core::manifest::SceneManifest {
            version: sculta_core::manifest::MANIFEST_VERSION,
            units: Some("mm".into()),
            parts: all.iter().map(|n| sculta_core::manifest::ManifestPart { name: n.clone(), tags: tags.get(n).cloned().unwrap_or_default(), ..Default::default() }).collect(),
        });
        Ok(SceneInfo { total_parts: all.len(), parts, families, min: lo, max: hi, tag_counts, warnings, manifest })
    }
}
