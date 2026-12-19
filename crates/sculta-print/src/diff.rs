// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// Compares two saved reports (the JSON any of the print tools prints): what changed, and which changes are for the
// worse. Pure JSON in, JSON out, so it costs nothing and works for every report.

use std::collections::BTreeMap;

use serde::Serialize;
use serde_json::Value;

/// Keys where a bigger number is worse.
const WORSE_UP: &[&str] = &[
    "swap_count", "purge_volume_mm3", "purge_mass_g", "swap_time_min", "print_time_min", "mixed_layers", "layers", "extra_needed_mm",
    "excess_to_absorb_mm", "stroke_mm", "peak_load", "carried_mass_g", "mass_g", "blocked_mm3", "origin_to_parent_mm", "origin_to_child_mm",
    "fill_pct", "total_volume", "thin_wall_face_count", "stuck", "overstretch", "max_stretch",
];

/// Keys where a smaller number is worse.
const WORSE_DOWN: &[&str] = &["min_distance", "min_gap_mm", "tightest_bend_mm", "min_wall_measured_mm", "min_ratio", "clearance_mm"];

#[derive(Debug, Serialize)]
pub struct Change {
    pub path: String,
    pub before: Value,
    pub after: Value,
    /// For numbers: after minus before, and that as a share of before.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub change_pct: Option<f64>,
    pub worse: bool,
}

#[derive(Debug, Serialize)]
pub struct DiffReport {
    /// True when nothing got worse.
    pub ok: bool,
    pub changed: usize,
    pub regressions: usize,
    pub changes: Vec<Change>,
    pub added: Vec<String>,
    pub removed: Vec<String>,
}

/// Flattens a report to `path -> leaf`. Arrays of objects are keyed by their `name`, `part`, `joint`, `step`, `segment`
/// or `id` so a reordered list still lines up; other arrays go by index.
fn flatten(v: &Value, path: &str, out: &mut BTreeMap<String, Value>) {
    match v {
        Value::Object(m) => {
            for (k, x) in m {
                flatten(x, &if path.is_empty() { k.clone() } else { format!("{path}.{k}") }, out);
            }
        }
        Value::Array(a) => {
            for (i, x) in a.iter().enumerate() {
                let key = x.as_object().and_then(|o| ["name", "part", "joint", "segment", "id", "step"].iter().find_map(|k| o.get(*k).map(|v| v.to_string().trim_matches('"').to_string())));
                flatten(x, &format!("{path}[{}]", key.unwrap_or_else(|| i.to_string())), out);
            }
        }
        leaf => {
            out.insert(path.to_string(), leaf.clone());
        }
    }
}

fn last_key(path: &str) -> &str {
    let tail = path.rsplit('.').next().unwrap_or(path);
    tail.split('[').next().unwrap_or(tail)
}

/// Compares `before` and `after`. A number counts as changed past `rel_tol` (a share of the before value, with a floor
/// of `abs_tol` for values near zero); `ok` goes false when a key known to be worse-when-bigger rises, a
/// worse-when-smaller one falls, or a boolean `ok` flips to false.
pub fn diff_reports(before: &Value, after: &Value, rel_tol: f64, abs_tol: f64) -> Result<DiffReport, String> {
    if !(rel_tol.is_finite() && rel_tol >= 0.0 && abs_tol.is_finite() && abs_tol >= 0.0) {
        return Err("diff: tolerances must be zero or more".into());
    }
    let (mut a, mut b) = (BTreeMap::new(), BTreeMap::new());
    flatten(before, "", &mut a);
    flatten(after, "", &mut b);
    let mut changes = Vec::new();
    for (path, x) in &a {
        let Some(y) = b.get(path) else { continue };
        if x == y {
            continue;
        }
        let key = last_key(path);
        match (x.as_f64(), y.as_f64()) {
            (Some(p), Some(q)) => {
                let d = q - p;
                if d.abs() <= abs_tol.max(rel_tol * p.abs()) {
                    continue;
                }
                let worse = (WORSE_UP.contains(&key) && d > 0.0) || (WORSE_DOWN.contains(&key) && d < 0.0);
                changes.push(Change { path: path.clone(), before: x.clone(), after: y.clone(), delta: Some(d), change_pct: (p != 0.0).then(|| 100.0 * d / p.abs()), worse });
            }
            _ => {
                let worse = key == "ok" && x == &Value::Bool(true) && y == &Value::Bool(false);
                changes.push(Change { path: path.clone(), before: x.clone(), after: y.clone(), delta: None, change_pct: None, worse });
            }
        }
    }
    // Worst first, then by the size of the change.
    changes.sort_by(|p, q| q.worse.cmp(&p.worse).then_with(|| q.change_pct.unwrap_or(0.0).abs().total_cmp(&p.change_pct.unwrap_or(0.0).abs())).then_with(|| p.path.cmp(&q.path)));
    let regressions = changes.iter().filter(|c| c.worse).count();
    let added = b.keys().filter(|k| !a.contains_key(*k)).cloned().collect();
    let removed = a.keys().filter(|k| !b.contains_key(*k)).cloned().collect();
    Ok(DiffReport { ok: regressions == 0, changed: changes.len(), regressions, changes, added, removed })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn it_lines_up_lists_by_name_and_flags_only_the_changes_for_the_worse() {
        let before = json!({"ok": true, "swap_count": 20, "parts": [{"name": "a", "mass_g": 10.0, "min_wall_measured_mm": 1.0}, {"name": "b", "mass_g": 5.0}]});
        // Reordered, one part heavier, one wall thinner, swaps down (better).
        let after = json!({"ok": true, "swap_count": 12, "parts": [{"name": "b", "mass_g": 5.0}, {"name": "a", "mass_g": 12.0, "min_wall_measured_mm": 0.6}]});
        let d = diff_reports(&before, &after, 0.01, 1e-9).unwrap();
        assert!(!d.ok && d.regressions == 2, "{d:?}");
        let paths: Vec<&str> = d.changes.iter().map(|c| c.path.as_str()).collect();
        assert!(paths.contains(&"parts[a].mass_g") && paths.contains(&"parts[a].min_wall_measured_mm") && paths.contains(&"swap_count"), "{paths:?}");
        assert!(!paths.iter().any(|p| p.contains("[b]")), "part b did not change: {paths:?}");
        let swaps = d.changes.iter().find(|c| c.path == "swap_count").unwrap();
        assert!(!swaps.worse && (swaps.change_pct.unwrap() + 40.0).abs() < 1e-9);
        // Within tolerance is not a change; an ok flip is a regression; added and removed keys are listed.
        assert_eq!(diff_reports(&before, &before, 0.01, 0.0).unwrap().changed, 0);
        let flipped = diff_reports(&json!({"ok": true, "x": 1}), &json!({"ok": false, "y": 2}), 0.0, 0.0).unwrap();
        assert!(!flipped.ok && flipped.added == ["y"] && flipped.removed == ["x"], "{flipped:?}");
        assert!(diff_reports(&before, &after, -1.0, 0.0).is_err());
    }
}
