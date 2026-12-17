// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Wire harness routing: bundles of wires of different types run in channels that branch off a trunk, sized to a
// fill ratio, kept clear of connector bodies, and checked for the slack they need across a joint's range.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::kinematics::{JointKind, KinematicTree};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::routing::{channel_solid, route_path, Route, RoutedPath};
use sculta_core::sdf::swept_tube_mesh;

fn one() -> usize {
    1
}
fn max_fill() -> f64 {
    0.4
}
fn clearance() -> f64 {
    0.3
}
fn widen_steps() -> usize {
    6
}
fn steps() -> usize {
    20
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WireType {
    pub name: String,
    pub diameter: f64,
    /// Tightest bend the wire tolerates, mm (to its centre).
    pub min_bend_radius: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WireUse {
    pub wire: String,
    #[serde(default = "one")]
    pub count: usize,
}

/// A branch leaves its parent at `at` (0 to 1 along the parent's length), as the wires would: it starts with a short
/// run along the parent so the turn into the branch has to respect the bend radius.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Join {
    pub parent: String,
    pub at: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Segment {
    pub name: String,
    /// Waypoints in world mm. For a branch the first point is replaced by the junction on the parent.
    pub points: Vec<[f64; 3]>,
    pub wires: Vec<WireUse>,
    /// Channel radius in mm; left out it is sized so the wires fill `max_fill` of the channel.
    #[serde(default)]
    pub radius: Option<f64>,
    #[serde(default)]
    pub join: Option<Join>,
    /// Keep-outs this segment is allowed to reach (the connector it ends at).
    #[serde(default)]
    pub ends: Vec<String>,
    /// A joint this segment crosses: waypoints from `moving_from` on move with `moves_part` as the joint turns.
    #[serde(default)]
    pub joint: Option<String>,
    #[serde(default)]
    pub moves_part: Option<String>,
    #[serde(default)]
    pub moving_from: Option<usize>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct KeepOut {
    pub name: String,
    pub centre: [f64; 3],
    pub radius: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct HarnessSpec {
    pub wires: Vec<WireType>,
    pub segments: Vec<Segment>,
    #[serde(default)]
    pub keep_outs: Vec<KeepOut>,
    #[serde(default)]
    pub joints: Option<KinematicTree>,
    /// Most of a channel's cross-section the wires may fill.
    #[serde(default = "max_fill")]
    pub max_fill: f64,
    /// Running room added around the bundle when a channel is sized for you, mm.
    #[serde(default = "clearance")]
    pub clearance: f64,
    /// Samples across a joint's range.
    #[serde(default = "steps")]
    pub sweep_steps: usize,
    /// Parts to cut the channels from; all of a scene's parts by default.
    #[serde(default)]
    pub parts: Vec<String>,
    /// Widen the channels of segments that cross a joint so the wire's path through the whole range fits, not just at
    /// rest: the channel as routed at several poses is cut, each in the frame of the part it is cut from.
    #[serde(default)]
    pub widen_for_motion: bool,
    /// Poses across the range used to widen (plus rest); the more, the smoother the swept channel.
    #[serde(default = "widen_steps")]
    pub widen_steps: usize,
}

#[derive(Debug, Serialize)]
pub struct Slack {
    pub joint: String,
    pub length_at_rest_mm: f64,
    pub length_min_mm: f64,
    pub length_max_mm: f64,
    /// Extra wire to leave beyond the rest length so the longest pose is not pulled tight.
    pub extra_needed_mm: f64,
    /// Wire the channel must absorb where the path is shorter than at rest.
    pub excess_to_absorb_mm: f64,
    /// Tightest bend met anywhere in the sweep.
    pub tightest_bend_mm: Option<f64>,
}

#[derive(Debug, Serialize)]
pub struct SegmentReport {
    pub name: String,
    pub length_mm: f64,
    pub channel_radius_mm: f64,
    pub fill_pct: f64,
    pub min_bend_radius_mm: f64,
    pub tightest_bend_mm: Option<f64>,
    /// Angle between the parent and the branch just after the junction, degrees.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub branch_angle_deg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub slack: Option<Slack>,
    /// Poses (besides rest) whose channel was added to the cut, when `widen_for_motion` is on.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub widened_poses: Option<usize>,
}

#[derive(Debug, Serialize)]
pub struct PartCut {
    pub part: String,
    pub removed_mm3: f64,
}

#[derive(Debug, Serialize)]
pub struct HarnessReport {
    pub segments: Vec<SegmentReport>,
    pub parts: Vec<PartCut>,
    pub warnings: Vec<String>,
}

pub struct HarnessOutput {
    pub parts: Vec<(String, PolyMesh)>,
    pub report: HarnessReport,
}

/// A wire's centreline at one joint pose, with every part's transform at that pose.
type PoseLine = (BTreeMap<String, sculta_core::kinematics::Rigid>, Vec<Vec3>);

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// Point and direction at a fraction of the way along a polyline.
fn along(path: &[Vec3], frac: f64) -> (Vec3, Vec3, f64) {
    let total: f64 = path.windows(2).map(|w| (w[1] - w[0]).len()).sum();
    let target = frac.clamp(0.0, 1.0) * total;
    let mut acc = 0.0;
    for w in path.windows(2) {
        let seg = (w[1] - w[0]).len();
        if acc + seg >= target && seg > 0.0 {
            let t = (target - acc) / seg;
            return (w[0] + (w[1] - w[0]) * t, (w[1] - w[0]).normalized(), target);
        }
        acc += seg;
    }
    let n = path.len();
    (path[n - 1], (path[n - 1] - path[n - 2]).normalized(), total)
}

/// The point `dist` mm before arc length `s` on a polyline.
fn point_at_arc(path: &[Vec3], s: f64) -> Vec3 {
    let mut acc = 0.0;
    for w in path.windows(2) {
        let seg = (w[1] - w[0]).len();
        if acc + seg >= s && seg > 0.0 {
            return w[0] + (w[1] - w[0]) * ((s - acc) / seg);
        }
        acc += seg;
    }
    path[path.len() - 1]
}

pub(crate) fn part_names(input: &crate::LoadedInput) -> Vec<String> {
    match &input.geometry {
        crate::LoadedGeometry::Scene(s) => s.placed_nodes().map(|n| n.name.to_string()).collect(),
        crate::LoadedGeometry::Mesh(_) => vec!["part".into()],
    }
}

impl crate::LoadedInput {
    /// Routes the harness and cuts its channels out of the parts (mm input).
    pub fn route_harness(&self, spec: &HarnessSpec) -> Result<HarnessOutput, String> {
        if spec.segments.is_empty() {
            return Err("harness: no segments given".into());
        }
        if !(spec.max_fill.is_finite() && spec.max_fill > 0.0 && spec.max_fill < 1.0 && spec.clearance.is_finite() && spec.clearance >= 0.0) {
            return Err("harness: max_fill must be between 0 and 1 and clearance zero or more".into());
        }
        let mut wires = BTreeMap::new();
        for w in &spec.wires {
            if !(w.diameter.is_finite() && w.diameter > 0.0 && w.min_bend_radius.is_finite() && w.min_bend_radius > 0.0) {
                return Err(format!("harness: wire '{}' needs a positive diameter and bend radius", w.name));
            }
            if wires.insert(w.name.as_str(), w).is_some() {
                return Err(format!("harness: wire '{}' is listed twice", w.name));
            }
        }
        let names = part_names(self);
        let name_set: BTreeSet<String> = names.iter().cloned().collect();
        let cut_parts: Vec<String> = if spec.parts.is_empty() { names } else { spec.parts.clone() };
        for p in &cut_parts {
            if !name_set.contains(p) {
                return Err(format!("harness: no part named '{p}'"));
            }
        }
        let mut done: BTreeMap<String, (RoutedPath, f64)> = BTreeMap::new();
        let mut reports = Vec::new();
        let mut solids = Vec::new();
        // Per segment: the wire's path as routed at other poses, with every part's transform at that pose.
        let mut swept: Vec<Vec<PoseLine>> = Vec::new();
        let mut rest_lines: Vec<(Vec<Vec3>, f64)> = Vec::new();
        let mut warnings = Vec::new();
        for (si, seg) in spec.segments.iter().enumerate() {
            let sn = &seg.name;
            if done.contains_key(sn) {
                return Err(format!("harness: segment '{sn}' is listed twice"));
            }
            if seg.wires.is_empty() {
                return Err(format!("harness: segment '{sn}' carries no wires"));
            }
            // Bundle: total wire area and the stiffest wire sets the bend.
            let (mut area, mut bend, mut widest) = (0.0, 0.0f64, 0.0f64);
            for u in &seg.wires {
                let w = wires.get(u.wire.as_str()).ok_or_else(|| format!("harness: segment '{sn}' uses unknown wire '{}'", u.wire))?;
                if u.count == 0 {
                    return Err(format!("harness: segment '{sn}': a wire count must be at least 1"));
                }
                area += u.count as f64 * std::f64::consts::PI * (w.diameter / 2.0).powi(2);
                bend = bend.max(w.min_bend_radius);
                widest = widest.max(w.diameter);
            }
            let radius = match seg.radius {
                Some(r) => r,
                None => (area / (std::f64::consts::PI * spec.max_fill)).sqrt().max(widest / 2.0) + spec.clearance,
            };
            if !(radius.is_finite() && radius > 0.0) {
                return Err(format!("harness: segment '{sn}': the channel radius must be a positive number"));
            }
            let fill = area / (std::f64::consts::PI * radius * radius);
            if fill > spec.max_fill + 1e-9 {
                return Err(format!("harness: segment '{sn}' fills {:.0}% of its channel, over the {:.0}% allowed; use a radius of at least {:.2} mm", fill * 100.0, spec.max_fill * 100.0, (area / (std::f64::consts::PI * spec.max_fill)).sqrt()));
            }
            if radius < widest / 2.0 {
                return Err(format!("harness: segment '{sn}': the channel is narrower than its widest wire"));
            }
            let min_bend = bend.max(radius);

            // Waypoints; a branch starts from the parent so the turn off it is part of the path.
            let mut points = seg.points.clone();
            let mut branch_angle = None;
            let mut shift = 0usize;
            if let Some(j) = &seg.join {
                let (parent, _) = done.get(&j.parent).ok_or_else(|| format!("harness: segment '{sn}' joins '{}', which must be listed before it", j.parent))?;
                if !(j.at.is_finite() && (0.0..=1.0).contains(&j.at)) {
                    return Err(format!("harness: segment '{sn}': `at` must be between 0 and 1"));
                }
                if points.len() < 2 {
                    return Err(format!("harness: branch '{sn}' needs a start point and at least one more"));
                }
                let (jp, tangent, s) = along(&parent.centerline, j.at);
                let lead = (4.0 * radius).min(s);
                if lead < 1e-6 {
                    return Err(format!("harness: segment '{sn}': the junction is at the very start of '{}'; join further along", j.parent));
                }
                let back = point_at_arc(&parent.centerline, s - lead);
                points[0] = [jp.x, jp.y, jp.z];
                points.insert(0, [back.x, back.y, back.z]);
                shift = 1;
                let out = (v3(points[2]) - jp).normalized();
                branch_angle = Some(tangent.dot(out).clamp(-1.0, 1.0).acos().to_degrees());
            }

            let route = |pts: Vec<[f64; 3]>| Route { name: sn.clone(), points: pts, radius, min_bend_radius: min_bend };
            let path = route_path(&route(points.clone())).map_err(|e| format!("harness: {e} (wires need {bend:.1} mm)"))?;

            // Keep-outs: the channel wall may not reach a connector body unless this segment ends there.
            for k in &spec.keep_outs {
                if seg.ends.iter().any(|e| e == &k.name) {
                    continue;
                }
                let c = v3(k.centre);
                let d = path.centerline.iter().map(|p| (*p - c).len()).fold(f64::INFINITY, f64::min);
                if d < radius + k.radius {
                    return Err(format!("harness: segment '{sn}' passes {:.1} mm from keep-out '{}', which needs {:.1} mm", d, k.name, radius + k.radius));
                }
            }

            // Slack across a joint.
            let mut seg_swept = Vec::new();
            let slack = match (&seg.joint, &seg.moves_part, seg.moving_from) {
                (None, None, None) => None,
                (Some(jn), Some(mp), Some(from)) => {
                    let tree = spec.joints.as_ref().ok_or_else(|| format!("harness: segment '{sn}' crosses joint '{jn}' but no joints were given"))?;
                    let joint = tree.joints.iter().find(|j| &j.name == jn).ok_or_else(|| format!("harness: segment '{sn}': unknown joint '{jn}'"))?;
                    if !matches!(joint.kind, JointKind::Revolute | JointKind::Prismatic) {
                        return Err(format!("harness: segment '{sn}': joint '{jn}' must be revolute or prismatic to have a range"));
                    }
                    if !name_set.contains(mp) {
                        return Err(format!("harness: segment '{sn}': no part named '{mp}'"));
                    }
                    let from = from + shift;
                    if from == 0 || from >= points.len() {
                        return Err(format!("harness: segment '{sn}': moving_from must leave at least one fixed and one moving waypoint"));
                    }
                    let (lo, hi) = (joint.lower.unwrap_or(0.0), joint.upper.unwrap_or(0.0));
                    let n = spec.sweep_steps.clamp(2, 200);
                    let (mut lens, mut tightest) = (Vec::new(), f64::INFINITY);
                    // The sweep always includes rest (0), so lengths are measured against the pose the wire is installed in.
                    let mut qs: Vec<f64> = (0..=n).map(|i| lo + (hi - lo) * i as f64 / n as f64).collect();
                    qs.push(0.0);
                    for q in &qs {
                        let t = tree.link_transforms(&name_set, &BTreeMap::from([(jn.clone(), *q)]), false)?;
                        let rigid = t.get(mp).ok_or_else(|| format!("harness: no transform for '{mp}'"))?;
                        let moved: Vec<[f64; 3]> = points.iter().enumerate().map(|(i, p)| if i >= from { let m = rigid.apply(v3(*p)); [m.x, m.y, m.z] } else { *p }).collect();
                        let pa = route_path(&route(moved)).map_err(|e| format!("harness: at joint '{jn}' = {q:.1}: {e}"))?;
                        tightest = tightest.min(pa.tightest_bend);
                        lens.push((*q, pa.length));
                    }
                    if spec.widen_for_motion {
                        let w = spec.widen_steps.clamp(1, 24);
                        for k in 0..=w {
                            let q = lo + (hi - lo) * k as f64 / w as f64;
                            // The rest pose is already the base cutter; a second identical copy would make coincident faces.
                            if q.abs() < 1e-9 {
                                continue;
                            }
                            let t = tree.link_transforms(&name_set, &BTreeMap::from([(jn.clone(), q)]), false)?;
                            let rigid = t.get(mp).ok_or_else(|| format!("harness: no transform for '{mp}'"))?;
                            let moved: Vec<[f64; 3]> = points.iter().enumerate().map(|(i, p)| if i >= from { let m = rigid.apply(v3(*p)); [m.x, m.y, m.z] } else { *p }).collect();
                            let pa = route_path(&route(moved)).map_err(|e| format!("harness: at joint '{jn}' = {q:.1}: {e}"))?;
                            seg_swept.push((t, pa.centerline));
                        }
                    }
                    let rest = lens.last().map_or(path.length, |l| l.1);
                    let (mn, mx) = lens.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, l| (a.0.min(l.1), a.1.max(l.1)));
                    Some(Slack {
                        joint: jn.clone(),
                        length_at_rest_mm: rest,
                        length_min_mm: mn,
                        length_max_mm: mx,
                        extra_needed_mm: (mx - rest).max(0.0),
                        excess_to_absorb_mm: (rest - mn).max(0.0),
                        tightest_bend_mm: tightest.is_finite().then_some(tightest),
                    })
                }
                _ => return Err(format!("harness: segment '{sn}': joint, moves_part and moving_from go together")),
            };

            let (solid, _) = channel_solid(&route(points), 1 + si as u32).map_err(|e| format!("harness: {e}"))?;
            solids.push(solid);
            let widened_poses = (!seg_swept.is_empty()).then_some(seg_swept.len());
            swept.push(seg_swept);
            rest_lines.push((path.centerline.clone(), radius));
            reports.push(SegmentReport {
                name: sn.clone(),
                length_mm: path.length,
                channel_radius_mm: radius,
                fill_pct: 100.0 * fill,
                min_bend_radius_mm: min_bend,
                tightest_bend_mm: path.tightest_bend.is_finite().then_some(path.tightest_bend),
                branch_angle_deg: branch_angle,
                slack,
                widened_poses,
            });
            if fill > 0.9 * spec.max_fill {
                warnings.push(format!("segment '{sn}' is close to its fill limit ({:.0}%); the wires will be hard to pull", fill * 100.0));
            }
            done.insert(sn.clone(), (path, radius));
        }

        // Cut every channel from every named part; a channel that misses a part leaves it alone.
        let mut out_parts = Vec::new();
        let mut cuts = Vec::new();
        for p in &cut_parts {
            let mut mesh = self.pick_part(Some(p)).map_err(|e| format!("harness: {e}"))?;
            let before = mesh.signed_volume().abs();
            for (i, s) in solids.iter().enumerate() {
                // Widened: one tube around the wire's path at rest and at every sampled pose, each taken back into this
                // part's own frame (the part moves with the joint, so a path fixed in the world is not fixed in it).
                // It comes from one distance field because tubes differing by a hair cannot be unioned reliably.
                let cutter = if swept[i].is_empty() {
                    s.clone()
                } else {
                    let (rest, r) = &rest_lines[i];
                    let mut lines = vec![rest.clone()];
                    for (t, line) in &swept[i] {
                        let inv = t.get(p).map(sculta_core::kinematics::Rigid::inverse);
                        lines.push(line.iter().map(|q| inv.as_ref().map_or(*q, |m| m.apply(*q))).collect());
                    }
                    swept_tube_mesh(&lines, *r, 0.0, 5000 + i as u32).map_err(|e| format!("harness: widening '{}' for '{p}' failed: {e}", spec.segments[i].name))?
                };
                let next = boolean_op(&mesh, &cutter, BoolOp::Difference, Some("harness"), 100 + i as u32).map_err(|e| format!("harness: cutting '{}' from '{p}' failed: {e}", spec.segments[i].name))?;
                if (mesh.signed_volume().abs() - next.signed_volume().abs()).abs() > 1e-9 {
                    if !sculta_core::invariants::MeshInvariants::compute(&next).is_valid_solid() {
                        let hint = if swept[i].is_empty() { "" } else { " (with widen_for_motion the wire's path at the ends of the joint's range may break through the part's wall: move the path away from the surface, narrow the range, or leave widening off)" };
                        return Err(format!("harness: cutting '{}' left '{p}' not a closed solid{hint}", spec.segments[i].name));
                    }
                    mesh = next;
                }
            }
            let removed = before - mesh.signed_volume().abs();
            cuts.push(PartCut { part: p.clone(), removed_mm3: removed });
            if removed > 1e-9 {
                out_parts.push((p.clone(), mesh));
            }
        }
        if out_parts.is_empty() {
            return Err("harness: no channel touches any of the parts".into());
        }
        Ok(HarnessOutput { parts: out_parts, report: HarnessReport { segments: reports, parts: cuts, warnings } })
    }
}

impl HarnessOutput {
    /// Writes each cut part as `<name>.stl` under `dir` (names reduced to plain characters).
    pub fn write_into(&self, dir: &std::path::Path) -> Result<Vec<String>, String> {
        std::fs::create_dir_all(dir).map_err(|e| format!("cannot create '{}': {e}", dir.display()))?;
        let mut files = Vec::new();
        for (i, (name, mesh)) in self.parts.iter().enumerate() {
            // SECURITY: the part name comes from the scene; keep it to plain characters so it cannot leave `dir`.
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
            let file = format!("{}_{safe}.stl", i + 1);
            std::fs::write(dir.join(&file), sculta_core::export::write_stl_binary_bytes(mesh)?).map_err(|e| format!("cannot write '{file}': {e}"))?;
            files.push(file);
        }
        Ok(files)
    }
}
