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

use crate::assembly::{prism_mesh, revolved_mesh};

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

/// A strain-relief clamp: a short pinch of the channel that grips the bundle so a pull on the wire does not reach
/// the connector or the solder joint. It sits on a straight run, `at` (0 to 1) of the way along the segment.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Clamp {
    pub segment: String,
    pub at: f64,
    /// Length of the pinch along the wire, mm.
    #[serde(default = "clamp_len")]
    pub length: f64,
    /// How much the bundle is squeezed, as a fraction of its diameter.
    #[serde(default = "clamp_grip")]
    pub grip: f64,
    /// Ramp at each end, mm: the bore closes down to the grip over this distance instead of in a square step, so the
    /// insulation is not cut by an edge (0 is a square step). The ramps are inside `length`.
    #[serde(default)]
    pub taper: f64,
}

fn clamp_len() -> f64 {
    4.0
}
fn clamp_grip() -> f64 {
    0.12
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
    /// A scene manifest file: `parts` may then select by `#tag`.
    #[serde(default)]
    pub manifest: Option<String>,
    #[serde(default)]
    pub keep_outs: Vec<KeepOut>,
    #[serde(default)]
    pub clamps: Vec<Clamp>,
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
    /// How far the wire's length changes per radian of a rotating joint (mm per mm for a sliding one), averaged over the
    /// range: the lever a tendon pulls on. Tendon force times this is the joint torque.
    pub moment_arm_mm: f64,
    /// The largest of that over any step of the sweep.
    pub peak_moment_arm_mm: f64,
    /// Wire pulled through across the whole range (longest minus shortest).
    pub stroke_mm: f64,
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
pub struct ClampReport {
    pub segment: String,
    /// Distance along the segment to the middle of the pinch, mm.
    pub at_mm: f64,
    pub length_mm: f64,
    pub bore_radius_mm: f64,
    pub channel_radius_mm: f64,
    /// How much the bundle is squeezed (as asked).
    pub grip_pct: f64,
    /// Ramp at each end, mm (0 for a square step).
    pub taper_mm: f64,
    /// True when the wire is also routed at other joint poses and the pinch sits on the run they share.
    pub on_fixed_run: bool,
}

#[derive(Debug, Serialize)]
pub struct PartCut {
    pub part: String,
    pub removed_mm3: f64,
}

#[derive(Debug, Serialize)]
pub struct HarnessReport {
    pub segments: Vec<SegmentReport>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub clamps: Vec<ClampReport>,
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

/// The ring of material that pinches a channel into a clamp, as a solid to take out of the channel's cutter: a wide
/// tube (reaching past the channel wall, so no two faces coincide) with the bore the bundle is squeezed into.
fn clamp_ring(c: &Clamp, path: &RoutedPath, others: &[&[Vec3]], radius: f64, bundle_r: f64, widest: f64, warnings: &mut Vec<String>) -> Result<(PolyMesh, ClampReport), String> {
    let sn = &c.segment;
    if !(c.at.is_finite() && (0.0..=1.0).contains(&c.at) && c.length.is_finite() && c.length > 0.0 && c.grip.is_finite() && c.grip > 0.0 && c.grip <= 0.4) {
        return Err(format!("harness: clamp on '{sn}': `at` must be 0 to 1, `length` above 0 and `grip` above 0 and at most 0.4"));
    }
    if !(c.taper.is_finite() && (c.taper == 0.0 || c.taper >= 0.3) && c.length - 2.0 * c.taper >= 0.5) {
        return Err(format!("harness: clamp on '{sn}': `taper` is a ramp at each end (0 or at least 0.3 mm) and must leave at least 0.5 mm of full grip inside `length`"));
    }
    let total = path.length;
    let mid = c.at * total;
    let (s0, s1) = (mid - c.length / 2.0, mid + c.length / 2.0);
    if s0 < 0.0 || s1 > total {
        return Err(format!("harness: clamp on '{sn}': a {:.1} mm pinch at {:.0}% runs off the segment ({total:.1} mm long)", c.length, c.at * 100.0));
    }
    let a = point_at_arc(&path.centerline, s0);
    let b = point_at_arc(&path.centerline, s1);
    let axis = (b - a).normalized();
    // Straight run: every centreline point in the zone lies on the line from a to b, and the wire routed at any other
    // pose passes through the same zone along the same line (so it is the fixed end of a moving wire).
    let off = |q: Vec3| (q - a).cross(axis).len();
    let zone_bent = |line: &[Vec3]| -> f64 {
        let mut acc = 0.0;
        let mut bent = 0.0f64;
        for w in line.windows(2) {
            let seg = (w[1] - w[0]).len();
            if acc + seg > s0 && acc < s1 {
                bent = bent.max(off(w[0]).max(off(w[1])));
            }
            acc += seg;
        }
        bent
    };
    let bent = zone_bent(&path.centerline);
    if bent > 0.05 {
        return Err(format!("harness: clamp on '{sn}': the run at {:.0}% is not straight there (off the line by {bent:.2} mm); move or shorten the clamp so a bundle can be gripped square", c.at * 100.0));
    }
    if let Some(moved) = others.iter().map(|l| zone_bent(l)).fold(None::<f64>, |m, v| Some(m.map_or(v, |m| m.max(v)))).filter(|v| *v > 0.05) {
        return Err(format!("harness: clamp on '{sn}': the wire moves with the joint here (off the rest line by {moved:.2} mm at another pose); put the clamp on the fixed end, nearer the start of the segment"));
    }
    let bore = bundle_r * (1.0 - c.grip);
    if bore > radius - 0.05 {
        return Err(format!("harness: clamp on '{sn}': the channel ({radius:.2} mm) is already as tight as the squeezed bundle ({bore:.2} mm); raise `grip` or enlarge the channel"));
    }
    if bore < widest / 2.0 * 0.8 {
        warnings.push(format!("clamp on '{sn}' squeezes the bundle to a bore of {bore:.2} mm, less than 80% of the widest wire's radius; the wire insulation may be crushed"));
    }
    let ring = if c.taper > 0.0 {
        // The bore opens from the grip out to a little past the channel wall at each end, so the ring ends in a cone and
        // meets the channel at a slope, not an edge. The tube holding it starts and ends just outside that.
        let big = radius + 0.5;
        let inner = revolved_mesh(a, axis, &[(-0.2, big), (c.taper, bore), (c.length - c.taper, bore), (c.length + 0.2, big)], 24);
        let outer = prism_mesh(a - axis * 0.2, axis, radius + 1.0, c.length + 0.4, 24);
        boolean_op(&outer, &inner, BoolOp::Difference, Some("clamp_ring"), 9500)
    } else {
        let outer = prism_mesh(a, axis, radius + 1.0, c.length, 24);
        let inner = prism_mesh(a - axis * 0.1, axis, bore, c.length + 0.2, 24);
        boolean_op(&outer, &inner, BoolOp::Difference, Some("clamp_ring"), 9500)
    }
    .map_err(|e| format!("harness: clamp on '{sn}': {e}"))?;
    Ok((ring, ClampReport { segment: sn.clone(), at_mm: mid, length_mm: c.length, bore_radius_mm: bore, channel_radius_mm: radius, grip_pct: c.grip * 100.0, taper_mm: c.taper, on_fixed_run: !others.is_empty() }))
}

/// Whether `name` is picked by `pattern`: the exact name, or a prefix when the pattern ends in `*`.
pub fn name_matches(pattern: &str, name: &str) -> bool {
    pattern.strip_suffix('*').map_or(pattern == name, |prefix| name.starts_with(prefix))
}

/// Part tags by part name, from a scene manifest.
pub(crate) type TagMap = std::collections::BTreeMap<String, Vec<String>>;

/// The tags of the manifest file at `path` (none when no manifest is given).
pub(crate) fn manifest_tags(path: Option<&str>) -> Result<TagMap, String> {
    match path {
        Some(p) => Ok(sculta_core::manifest::SceneManifest::read_file(std::path::Path::new(p))?.tag_map()),
        None => Ok(TagMap::new()),
    }
}

/// The scene's part names picked by `patterns` (exact names or `prefix*`), in the order the patterns are given (scene order within a pattern) and without repeats. A
/// pattern that picks no part is an error that lists what it was compared with. A pattern that starts with `#` picks the parts whose manifest tags include the rest (`#bone`).
/// A tag that no part carries is an error that lists the tags there are, so a misspelt tag fails loudly instead of selecting nothing.
pub(crate) fn expand_selectors(patterns: &[String], all: &[String], tags: &TagMap, what: &str) -> Result<Vec<String>, String> {
    let mut seen = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    for p in patterns {
        let picked: Vec<&String> = if let Some(tag) = p.strip_prefix('#') {
            if tags.is_empty() {
                return Err(format!("{what}: '{p}' selects by tag, but no manifest was given (set \"manifest\" to a scene manifest file)"));
            }
            let found: Vec<&String> = all.iter().filter(|n| tags.get(n.as_str()).is_some_and(|t| t.iter().any(|x| x == tag))).collect();
            if found.is_empty() {
                let known: std::collections::BTreeSet<&str> = tags.values().flatten().map(String::as_str).collect();
                let shown: Vec<&str> = known.iter().copied().take(20).collect();
                return Err(format!("{what}: no part has the tag '{tag}' (tags in the manifest: {}{})", shown.join(", "), if known.len() > shown.len() { ", ..." } else { "" }));
            }
            found
        } else {
            if !all.iter().any(|n| name_matches(p, n)) {
                let shown: Vec<&str> = all.iter().map(String::as_str).take(12).collect();
                return Err(format!("{what}: '{p}' matches no part of the scene (parts: {}{})", shown.join(", "), if all.len() > shown.len() { ", ..." } else { "" }));
            }
            all.iter().filter(|n| name_matches(p, n)).collect()
        };
        for n in picked {
            if seen.insert(n.clone()) {
                out.push(n.clone());
            }
        }
    }
    Ok(out)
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
        let cut_parts: Vec<String> = if spec.parts.is_empty() { names } else { expand_selectors(&spec.parts, &names, &manifest_tags(spec.manifest.as_deref())?, "harness")? };
        for p in &cut_parts {
            if !name_set.contains(p) {
                return Err(format!("harness: no part named '{p}'"));
            }
        }
        let mut done: BTreeMap<String, (RoutedPath, f64)> = BTreeMap::new();
        let mut reports = Vec::new();
        let mut solids = Vec::new();
        // Per segment: clamp rings to take out of a widened segment's cutter (its base solid is replaced by the swept tube).
        let mut rings: Vec<Vec<PolyMesh>> = Vec::new();
        // Per segment: the wire's path as routed at other poses, with every part's transform at that pose.
        let mut swept: Vec<Vec<PoseLine>> = Vec::new();
        let mut rest_lines: Vec<(Vec<Vec3>, f64)> = Vec::new();
        let mut warnings = Vec::new();
        let mut clamp_reports = Vec::new();
        for c in &spec.clamps {
            if !spec.segments.iter().any(|s| s.name == c.segment) {
                return Err(format!("harness: clamp names segment '{}', which is not a segment", c.segment));
            }
        }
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
            // The bundle as a round: wires pack about 80% of their circle.
            let bundle_r = (area / (std::f64::consts::PI * 0.8)).sqrt().max(widest / 2.0);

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
                    // Length against joint value over the sweep (not the extra rest sample), in mm per radian or per mm.
                    let per = if joint.kind == sculta_core::kinematics::JointKind::Prismatic { 1.0 } else { std::f64::consts::PI / 180.0 };
                    let sweep = &lens[..lens.len() - 1];
                    let steps: Vec<f64> = sweep.windows(2).filter(|w| (w[1].0 - w[0].0).abs() > 1e-12).map(|w| ((w[1].1 - w[0].1) / ((w[1].0 - w[0].0) * per)).abs()).collect();
                    let range = (hi - lo).abs() * per;
                    let moment_arm = match (sweep.first(), sweep.last()) {
                        (Some(a), Some(b)) if range > 1e-12 => (b.1 - a.1).abs() / range,
                        _ => 0.0,
                    };
                    let peak_arm = steps.iter().copied().fold(0.0, f64::max);
                    let (mn, mx) = lens.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, l| (a.0.min(l.1), a.1.max(l.1)));
                    Some(Slack {
                        joint: jn.clone(),
                        length_at_rest_mm: rest,
                        length_min_mm: mn,
                        length_max_mm: mx,
                        extra_needed_mm: (mx - rest).max(0.0),
                        excess_to_absorb_mm: (rest - mn).max(0.0),
                        tightest_bend_mm: tightest.is_finite().then_some(tightest),
                        moment_arm_mm: moment_arm,
                        peak_moment_arm_mm: peak_arm,
                        stroke_mm: mx - mn,
                    })
                }
                _ => return Err(format!("harness: segment '{sn}': joint, moves_part and moving_from go together")),
            };

            let (mut solid, _) = channel_solid(&route(points), 1 + si as u32).map_err(|e| format!("harness: {e}"))?;
            // Strain relief: leave a ring of material gripping the bundle on a straight run of this segment.
            // On a segment that crosses a joint, the clamp has to sit on the run every pose shares.
            let mut seg_rings = Vec::new();
            let others: Vec<&[Vec3]> = seg_swept.iter().map(|(_, l)| l.as_slice()).collect();
            for (ci, c) in spec.clamps.iter().enumerate().filter(|(_, c)| &c.segment == sn) {
                let (ring, rep) = clamp_ring(c, &path, &others, radius, bundle_r, widest, &mut warnings)?;
                if seg_swept.is_empty() {
                    solid = boolean_op(&solid, &ring, BoolOp::Difference, Some("clamp"), 9000 + ci as u32).map_err(|e| format!("harness: clamp on '{sn}' failed: {e}"))?;
                } else {
                    seg_rings.push(ring);
                }
                clamp_reports.push(rep);
            }
            rings.push(seg_rings);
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
                // A clamp on a widened segment sits on the fixed run, so it only belongs in a part that does not move with the joint.
                let mut cutter = cutter;
                if !swept[i].is_empty() && !rings[i].is_empty() {
                    let probe = Vec3::new(1.0, 2.0, 3.0);
                    let fixed = swept[i].iter().all(|(t, _)| t.get(p).is_none_or(|r| (r.apply(probe) - probe).len() < 1e-9));
                    if fixed {
                        for (k, ring) in rings[i].iter().enumerate() {
                            cutter = boolean_op(&cutter, ring, BoolOp::Difference, Some("clamp"), 9100 + k as u32).map_err(|e| format!("harness: clamp on '{}' failed in '{p}': {e}", spec.segments[i].name))?;
                        }
                    }
                }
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
        Ok(HarnessOutput { parts: out_parts, report: HarnessReport { segments: reports, clamps: clamp_reports, parts: cuts, warnings } })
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
