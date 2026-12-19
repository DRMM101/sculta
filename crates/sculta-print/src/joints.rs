// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.

// Joint check: does each joint sit where its two parts actually meet, and what static (gravity) load does it carry
// over its range. Input is the mm-scaled scene and a joint tree; the mass model is the same one `mass` reports.

use std::collections::{BTreeMap, BTreeSet};

use sculta_core::component::Insert;
use sculta_core::kinematics::{Joint, JointKind, KinematicTree};
use sculta_core::math::Vec3;
use sculta_core::spatial::clearance;
use serde::{Deserialize, Serialize};

const G: f64 = 9.80665;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointsSpec {
    pub joints: KinematicTree,
    /// Default density, g/cm^3 (the material's when left out).
    #[serde(default)]
    pub density_g_cm3: Option<f64>,
    #[serde(default)]
    pub part_density: BTreeMap<String, f64>,
    #[serde(default)]
    pub inserts: Vec<Insert>,
    /// Which way gravity pulls (any non-zero vector); default straight down, -z.
    #[serde(default = "down")]
    pub gravity: [f64; 3],
    /// How far the origin may be from either part's surface before it is flagged, mm.
    #[serde(default = "default_tolerance")]
    pub tolerance_mm: f64,
    /// What drives each joint, to compare with the load it holds.
    #[serde(default)]
    pub actuators: Vec<Actuator>,
    /// Count the parts no joint mentions (skin, fat, covers) in the load of the link nearest to them (default true).
    #[serde(default = "yes")]
    pub attach_loose: bool,
    /// Load capacity wanted over the peak static load (1 = just enough); an actuator under it is flagged.
    #[serde(default = "one")]
    pub safety_factor: f64,
}

fn one() -> f64 {
    1.0
}

fn yes() -> bool {
    true
}

/// What drives one joint: give `max_torque_nmm` (rotating) or `max_force_n` (sliding), or for a tendon the pull
/// `tendon_force_n` and the lever it pulls on, `moment_arm_mm` (the harness report's `moment_arm_mm`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Actuator {
    pub joint: String,
    #[serde(default)]
    pub max_torque_nmm: Option<f64>,
    #[serde(default)]
    pub max_force_n: Option<f64>,
    #[serde(default)]
    pub tendon_force_n: Option<f64>,
    #[serde(default)]
    pub moment_arm_mm: Option<f64>,
}

fn down() -> [f64; 3] {
    [0.0, 0.0, -1.0]
}

fn default_tolerance() -> f64 {
    2.0
}

#[derive(Debug, Serialize)]
pub struct TorqueSample {
    /// Joint value: degrees (revolute, continuous) or mm (prismatic).
    pub q: f64,
    /// Holding torque, N*mm (revolute, continuous) or force, N (prismatic).
    pub load: f64,
}

#[derive(Debug, Serialize)]
pub struct JointCheck {
    pub joint: String,
    pub kind: String,
    pub origin_to_parent_mm: f64,
    pub origin_to_child_mm: f64,
    /// The child and everything below it in the tree: what the joint holds up.
    pub carries: Vec<String>,
    pub carried_mass_g: f64,
    /// Peak static load over the range, N*mm for a rotating joint, N for a sliding one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_load: Option<f64>,
    /// Joint value at the peak.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_at: Option<f64>,
    pub samples: Vec<TorqueSample>,
    /// What the joint's actuator can deliver, N*mm or N, when one is given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub actuator_limit: Option<f64>,
    /// The actuator's limit over the peak load: below `safety_factor` it is flagged.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub margin: Option<f64>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct JointsReport {
    /// False when any joint has a warning.
    pub ok: bool,
    pub joints: Vec<JointCheck>,
    pub warnings: Vec<String>,
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// `p` turned `deg` degrees about the line through `o` along unit `k` (Rodrigues).
fn rotate_about(p: Vec3, o: Vec3, k: Vec3, deg: f64) -> Vec3 {
    let (s, c) = deg.to_radians().sin_cos();
    let v = p - o;
    o + v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c))
}

impl crate::LoadedInput {
    /// Checks every joint against the geometry and reports the gravity load it holds over its range (mm input).
    /// Other joints are taken at their rest pose; the load of a joint is that of everything below it in the tree.
    pub fn joints_check(&self, spec: &JointsSpec, default_density: f64) -> Result<JointsReport, String> {
        let names: BTreeSet<String> = crate::harness::part_names(self).into_iter().collect();
        spec.joints.validate(&names)?;
        if !(spec.tolerance_mm.is_finite() && spec.tolerance_mm >= 0.0) {
            return Err("joints: tolerance_mm must be zero or more".into());
        }
        if !(spec.safety_factor.is_finite() && spec.safety_factor > 0.0) {
            return Err("joints: safety_factor must be above zero".into());
        }
        if let Some(a) = spec.actuators.iter().find(|a| !spec.joints.joints.iter().any(|j| j.name == a.joint)) {
            return Err(format!("joints: an actuator names '{}', which is not a joint", a.joint));
        }
        let g = v3(spec.gravity);
        if !g.x.is_finite() || !g.y.is_finite() || !g.z.is_finite() || g.len() < 1e-9 {
            return Err("joints: gravity needs a finite non-zero direction".into());
        }
        let gdir = g * (1.0 / g.len());
        let mass = self.mass_report_with(spec.density_g_cm3.unwrap_or(default_density), &spec.part_density, &spec.inserts)?;
        let by_name: BTreeMap<&str, (f64, Vec3)> = mass.parts.iter().map(|p| (p.name.as_str(), (p.mass_g, v3(p.com_mm)))).collect();
        let probe = sculta_core::primitives::make_sphere(0.05, 8, 6, 1);
        // Parts no joint mentions ride on the link nearest to them.
        let mut loose: BTreeMap<String, Vec<String>> = BTreeMap::new();
        if spec.attach_loose {
            let in_tree: BTreeSet<&str> = spec.joints.joints.iter().flat_map(|j| [j.parent.as_str(), j.child.as_str()]).collect();
            let links: Vec<(&String, sculta_core::mesh::PolyMesh)> = names.iter().filter(|n| in_tree.contains(n.as_str())).map(|n| self.pick_part(Some(n)).map(|m| (n, m))).collect::<Result<_, _>>()?;
            for n in names.iter().filter(|n| !in_tree.contains(n.as_str())) {
                let m = self.pick_part(Some(n))?;
                let nearest = links
                    .iter()
                    .map(|(ln, lm)| {
                        let r = clearance(&m, lm);
                        (if r.intersecting || r.flush_contact { 0.0 } else { r.min_distance }, *ln)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(b.1)));
                if let Some((_, link)) = nearest {
                    loose.entry(link.clone()).or_default().push(n.clone());
                }
            }
        }
        let mut report = Vec::new();
        for j in &spec.joints.joints {
            report.push(check_joint(self, spec, j, &by_name, &probe, gdir, &loose)?);
        }
        let ok = report.iter().all(|c| c.warnings.is_empty());
        Ok(JointsReport { ok, joints: report, warnings: mass.warnings })
    }
}

fn subtree(tree: &KinematicTree, root: &str) -> Vec<String> {
    let mut out = vec![root.to_string()];
    let mut i = 0;
    while i < out.len() {
        let at = out[i].clone();
        for j in &tree.joints {
            if j.parent == at && !out.contains(&j.child) {
                out.push(j.child.clone());
            }
        }
        i += 1;
    }
    out
}

fn check_joint(
    input: &crate::LoadedInput,
    spec: &JointsSpec,
    j: &Joint,
    by_name: &BTreeMap<&str, (f64, Vec3)>,
    probe: &sculta_core::mesh::PolyMesh,
    gdir: Vec3,
    loose: &BTreeMap<String, Vec<String>>,
) -> Result<JointCheck, String> {
    let origin = v3(j.origin);
    let at = |p: Vec3| {
        let mut m = probe.clone();
        m.translate(p);
        m
    };
    let dist = |part: &str| -> Result<f64, String> {
        let mesh = input.pick_part(Some(part))?;
        let r = clearance(&mesh, &at(origin));
        Ok(if r.intersecting || r.flush_contact { 0.0 } else { r.min_distance })
    };
    let (dp, dc) = (dist(&j.parent)?, dist(&j.child)?);
    let mut warnings = Vec::new();
    for (role, n, d) in [("parent", &j.parent, dp), ("child", &j.child, dc)] {
        if d > spec.tolerance_mm {
            warnings.push(format!("the origin is {d:.2} mm from the {role} '{n}': a joint should sit where the two parts meet"));
        }
    }
    let axis = v3(j.axis);
    let k = axis * (1.0 / axis.len());
    let mut carries = subtree(&spec.joints, &j.child);
    let extra: Vec<String> = carries.iter().flat_map(|n| loose.get(n).into_iter().flatten().cloned()).collect();
    carries.extend(extra);
    let (mut m_total, mut weighted) = (0.0, Vec3::ZERO);
    for n in &carries {
        if let Some(&(m, c)) = by_name.get(n.as_str()) {
            m_total += m;
            weighted += c * m;
        }
    }
    let com = if m_total > 0.0 { weighted * (1.0 / m_total) } else { origin };
    // Weight of what the joint carries, N, along gravity.
    let weight = gdir * (m_total / 1000.0 * G);
    let mut samples = Vec::new();
    match j.kind {
        JointKind::Fixed => {}
        JointKind::Revolute | JointKind::Continuous => {
            let (lo, hi) = if j.kind == JointKind::Continuous { (0.0, 360.0) } else { (j.lower.unwrap_or(0.0), j.upper.unwrap_or(0.0)) };
            let n = if j.kind == JointKind::Continuous { 24 } else { 20 };
            if j.kind == JointKind::Revolute && hi - lo > 360.0 {
                warnings.push(format!("the range is {:.0} degrees, more than a full turn", hi - lo));
            }
            for s in 0..=n {
                let q = lo + (hi - lo) * s as f64 / n as f64;
                let c = rotate_about(com, origin, k, q);
                // Torque of the weight about the axis: axis . (r x F), N*mm (r in mm).
                samples.push(TorqueSample { q, load: k.dot((c - origin).cross(weight)) });
            }
        }
        JointKind::Prismatic => {
            // A slide holds the part of the weight along its axis, wherever it is.
            let f = k.dot(weight);
            let (lo, hi) = (j.lower.unwrap_or(0.0), j.upper.unwrap_or(0.0));
            for q in [lo, hi] {
                samples.push(TorqueSample { q, load: f });
            }
        }
    }
    let peak = samples.iter().max_by(|a, b| a.load.abs().total_cmp(&b.load.abs()));
    let (peak_load, peak_at) = (peak.map(|p| p.load.abs()), peak.map(|p| p.q));
    // The actuator, if any: a torque limit, a force limit, or a tendon's pull times its moment arm.
    let mut actuator_limit = None;
    if let Some(a) = spec.actuators.iter().find(|a| a.joint == j.name) {
        let sliding = j.kind == JointKind::Prismatic;
        let limit = match (a.max_torque_nmm, a.max_force_n, a.tendon_force_n, a.moment_arm_mm) {
            (Some(t), None, None, None) if !sliding => Some(t),
            (None, Some(f), None, None) if sliding => Some(f),
            (None, None, Some(f), Some(arm)) if !sliding => Some(f * arm),
            _ => None,
        };
        match limit {
            Some(l) if l.is_finite() && l > 0.0 => actuator_limit = Some(l),
            _ => warnings.push(format!(
                "the actuator for '{}' needs {} (above zero)",
                j.name,
                if sliding { "max_force_n" } else { "max_torque_nmm, or tendon_force_n with moment_arm_mm" }
            )),
        }
    }
    let margin = match (actuator_limit, peak_load) {
        (Some(l), Some(p)) if p > 1e-12 => Some(l / p),
        (Some(_), _) => Some(f64::INFINITY),
        _ => None,
    };
    if let (Some(m), Some(l)) = (margin, actuator_limit) {
        if m < spec.safety_factor {
            warnings.push(format!(
                "the actuator ({l:.1}) is {:.2}x the peak load ({:.1}), under the wanted {:.2}x",
                m,
                peak_load.unwrap_or(0.0),
                spec.safety_factor
            ));
        }
    }
    Ok(JointCheck {
        joint: j.name.clone(),
        kind: format!("{:?}", j.kind).to_lowercase(),
        origin_to_parent_mm: dp,
        origin_to_child_mm: dc,
        carries,
        carried_mass_g: m_total,
        peak_load,
        peak_at,
        samples,
        actuator_limit,
        margin: margin.filter(|m| m.is_finite()),
        warnings,
    })
}
