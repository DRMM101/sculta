// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Assembly order and access for a scene of parts in their final positions. Each part is taken out by sliding it
// straight along one of a few directions; parts are removed one at a time from a free direction, and the order
// reversed is the order to assemble in. A part with no straight way out is tried with a two-leg path (slide out of
// its pocket, then away). Fasteners are checked for a clear path for the tool.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use sculta_core::kinematics::KinematicTree;
use sculta_core::math::{Aabb, Vec3};
use sculta_core::mesh::PolyMesh;
use sculta_core::spatial::{clearance_prepared, within_distance_prepared, PreparedMesh};

/// Most distance checks along one slide before the path is called blocked.
const MAX_STEPS: usize = 6_000;
/// Sides of the round tool path.
const TOOL_SIDES: usize = 16;

fn default_step() -> f64 {
    0.0
}
fn yes() -> bool {
    true
}

/// A screw or bolt, with the path its driver needs.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Fastener {
    pub name: String,
    /// The part it holds on; it is driven once this part is in.
    pub part: String,
    /// The top of the screw head, mm.
    pub head: [f64; 3],
    /// From the head out toward where the driver comes from.
    pub axis: [f64; 3],
    pub tool_radius: f64,
    pub tool_length: f64,
    /// The screw itself if it is a part of the scene (it does not block its own driver).
    #[serde(default)]
    pub screw_part: Option<String>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct AssemblySpec {
    /// Directions to try for every part besides the six axes.
    #[serde(default)]
    pub directions: Vec<[f64; 3]>,
    /// Extra directions for one part, such as the insertion direction of its pocket.
    #[serde(default)]
    pub part_directions: BTreeMap<String, Vec<[f64; 3]>>,
    #[serde(default)]
    pub fasteners: Vec<Fastener>,
    /// Pairs of parts that are printed as one unit (woven or bonded together): they cannot be slid apart by design, so
    /// they do not block each other. Each part still gets its own step in the order.
    #[serde(default)]
    pub fused: Vec<[String; 2]>,
    /// With a joint tree, a part is fitted after the part it hangs off.
    #[serde(default)]
    pub joints: Option<KinematicTree>,
    /// Try a two-leg path (out along one direction for some distance, then away along another) for a part with no
    /// straight way out. On by default; off keeps to straight slides.
    #[serde(default = "yes")]
    pub dogleg: bool,
    /// Sub-assemblies: group name -> member part names (a name ending in `*` takes every part with that prefix). Each
    /// group is ordered on its own (only its parts count), then the groups, and the parts in no group, are ordered as
    /// units, each group moving as one rigid body. For scenes of hundreds or thousands of parts.
    #[serde(default)]
    pub groups: BTreeMap<String, Vec<String>>,
    /// Smallest step along a slide, mm; thinner walls than this can be skipped over. 0 picks one from the scene size.
    #[serde(default = "default_step")]
    pub min_step_mm: f64,
    /// Parts that overlap each other in the scene are meant to (a muscle anchored into bone, scanned parts whose
    /// segmentations overlap): a slide that starts inside such an overlap is clear if the part leaves it and then meets
    /// nothing, instead of being blocked for as long as the overlap lasts. Off by default, where any interference
    /// after the first step blocks (a pin that must not be pressed through a plate).
    #[serde(default)]
    pub overlap_ok: bool,
    /// With `joints`: the two parts of a joint are mated by it (a gel release layer or a clearance, and the joint's own
    /// motion frees them), so they do not block each other's slide. Anything else that locks them in still does.
    #[serde(default)]
    pub joint_release: bool,
    /// Soft tissue that is anchored into whatever it touches (muscle, ligament, capsule): part names or `prefix*`.
    /// With `auto_fuse_mm`, a part named here and any part it touches (within that distance, or overlapping) are one
    /// anchored pair: they are not blockers of each other, like `fused` pairs but found from the geometry.
    #[serde(default)]
    pub soft_parts: Vec<String>,
    /// The other way round: the rigid parts (bone), named or `prefix*`; every part not listed is soft. Easier than
    /// naming all the soft tissue, and a soft part can't be missed. Not with `soft_parts`.
    #[serde(default)]
    pub rigid_parts: Vec<String>,
    /// With `rigid_parts`: two rigid parts that touch or lie within this many mm of each other articulate (a joint, left
    /// unbonded with a release layer between), so they do not block each other either; 0 is off.
    #[serde(default)]
    pub articulate_mm: f64,
    /// How close a soft part must be to another part to count as anchored to it, mm; 0 turns this off.
    #[serde(default)]
    pub auto_fuse_mm: f64,
    /// Report every direction a part can leave in (`parts[].free_directions`). Off by default: each part's scan then
    /// stops at its first free direction, which is all the order needs and far cheaper on scenes of hundreds of parts.
    #[serde(default)]
    pub all_free_directions: bool,
    /// Tissue layers, innermost first (bone, then cartilage and ligament, then muscle): each entry is a list of part
    /// names or `prefix*`. Among the parts free to leave, the outermost layer is taken out first, so reversed the
    /// innermost goes in first wherever the geometry allows it. A part not listed has no layer. A part that still has
    /// to go in ahead of a lower layer is warned about.
    #[serde(default)]
    pub layers: Vec<Vec<String>>,
    /// Bonded bodies: body name -> member part names (or `prefix*`). The members are fused into one rigid body (a rib and
    /// its costal cartilage): they do not block each other, they are taken out together along one common direction, and
    /// they are placed one straight after the other. A part belongs to at most one body.
    #[serde(default)]
    pub bonded: BTreeMap<String, Vec<String>>,
    /// A scene manifest file (JSON): its tags let `soft_parts`, `rigid_parts`, `layers`, `bonded` and `groups` select parts as
    /// `#tag` (all parts carrying that tag) instead of listing names or prefixes.
    #[serde(default)]
    pub manifest: Option<String>,
    /// Most worker threads; 0 uses up to 16 (every core up to that).
    #[serde(default)]
    pub threads: usize,
}

#[derive(Debug, Serialize)]
pub struct AssemblyStep {
    pub step: usize,
    pub part: String,
    /// Direction the part moves in to go into place, unit vector.
    pub move_in: [f64; 3],
    pub direction: String,
    /// For a part that goes in by a two-leg path: after `move_in`, slide this way for this far to seat it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub then: Option<AssemblyLeg>,
    /// For a group of parts fitted as one unit: how many parts it has (its own order is under `groups`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub members: Option<usize>,
    /// The bonded body this part belongs to (its members are consecutive steps).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    /// How far, mm along `move_in`, the part starts from its final place: far enough that its box is entirely behind the whole assembly's box (so it starts clear of every other part).
    pub travel_mm: f64,
    /// Where the part starts, relative to its final place, world mm: minus the whole path in (`move_in` * `travel_mm`, then any `then` leg). Give a part this offset at the first frame and none at the last to animate it going in.
    pub start_offset_mm: [f64; 3],
}

/// The plan for one sub-assembly: built on its own before it goes in as a unit.
#[derive(Debug, Serialize)]
pub struct GroupPlan {
    pub name: String,
    pub parts: usize,
    pub ok: bool,
    pub order: Vec<AssemblyStep>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub stuck: Vec<Stuck>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct AssemblyLeg {
    pub move_in: [f64; 3],
    pub direction: String,
    pub distance_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct PartAccess {
    pub name: String,
    /// Directions it can leave in with every other part in place (only the first one unless `all_free_directions`).
    pub free_directions: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct Stuck {
    pub part: String,
    /// The fewest parts that block it in its best direction; take these out first.
    pub blocked_by: Vec<String>,
    /// Every direction tried: how many of the remaining parts block it there, and the first few by name.
    pub directions: Vec<StuckDirection>,
}

/// One direction a stuck part was tried in.
#[derive(Debug, Serialize)]
pub struct StuckDirection {
    pub direction: String,
    pub blockers: usize,
    pub first: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct FastenerAccess {
    pub name: String,
    pub part: String,
    /// The step the screw is driven at (after the part is in).
    pub driven_at_step: Option<usize>,
    pub accessible: bool,
    pub blocked_by: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct AssemblyReport {
    /// True when every part has a place in the order.
    pub ok: bool,
    pub order: Vec<AssemblyStep>,
    pub parts: Vec<PartAccess>,
    /// Parts left when no part could be taken out: they lock each other in.
    pub stuck: Vec<Stuck>,
    pub fasteners: Vec<FastenerAccess>,
    /// The fused pairs that were taken into account (echoed from the spec).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub fused: Vec<[String; 2]>,
    /// With `groups`: each sub-assembly's own order (the top-level `order` fits the groups and loose parts as units).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub groups: Vec<GroupPlan>,
    pub warnings: Vec<String>,
}

fn dir_name(d: Vec3) -> Option<&'static str> {
    let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
    match (d.x, d.y, d.z) {
        (x, y, z) if near(x, 1.0) && near(y, 0.0) && near(z, 0.0) => Some("+x"),
        (x, y, z) if near(x, -1.0) && near(y, 0.0) && near(z, 0.0) => Some("-x"),
        (x, y, z) if near(x, 0.0) && near(y, 1.0) && near(z, 0.0) => Some("+y"),
        (x, y, z) if near(x, 0.0) && near(y, -1.0) && near(z, 0.0) => Some("-y"),
        (x, y, z) if near(x, 0.0) && near(y, 0.0) && near(z, 1.0) => Some("+z"),
        (x, y, z) if near(x, 0.0) && near(y, 0.0) && near(z, -1.0) => Some("-z"),
        _ => None,
    }
}

/// A round prism of `radius` along `axis` from `from`, `len` long.
fn tool_mesh(from: Vec3, axis: Vec3, radius: f64, len: f64) -> PolyMesh {
    prism_mesh(from, axis, radius, len, TOOL_SIDES)
}

/// The same with a chosen number of sides.
pub(crate) fn prism_mesh(from: Vec3, axis: Vec3, radius: f64, len: f64, sides: usize) -> PolyMesh {
    revolved_mesh(from, axis, &[(0.0, radius), (len, radius)], sides)
}

/// A solid of revolution about `axis` from `from`: `stations` are (distance along the axis, radius), in increasing
/// distance, and neighbours are joined by straight cone or cylinder walls with flat caps at the two ends.
pub(crate) fn revolved_mesh(from: Vec3, axis: Vec3, stations: &[(f64, f64)], sides: usize) -> PolyMesh {
    let w = axis.normalized();
    let helper = if w.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = w.cross(helper).normalized();
    let v = w.cross(u);
    let mut m = PolyMesh::new();
    let rings: Vec<Vec<usize>> = stations
        .iter()
        .map(|&(z, radius)| {
            (0..sides)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / sides as f64;
                    m.add_vert(from + u * (radius * a.cos()) + v * (radius * a.sin()) + w * z)
                })
                .collect()
        })
        .collect();
    for pair in rings.windows(2) {
        for i in 0..sides {
            let j = (i + 1) % sides;
            m.add_face(vec![pair[0][i], pair[0][j], pair[1][j], pair[1][i]], 1, Some("side"));
        }
    }
    if let (Some(lo), Some(hi)) = (rings.first(), rings.last()) {
        m.add_face(lo.iter().rev().copied().collect::<Vec<usize>>(), 1, Some("cap_lo"));
        m.add_face(hi.clone(), 1, Some("cap_hi"));
    }
    m.ensure_outward_winding();
    m
}

/// How far one part's check of one direction has got. The parts it could hit are tried nearest first; the first one
/// found in the way (`witness`) is enough to rule the direction out, and the rest are only tried if that part is later
/// taken out. Candidates before `pos` were tried and are clear (or gone), so nothing is ever tried twice.
#[derive(Clone, Copy)]
struct Scan {
    pos: usize,
    witness: Option<usize>,
}

/// `f(0..n)` on up to `threads` workers (0 = up to 16), results in index order.
fn par_map<T: Send>(n: usize, threads: usize, f: impl Fn(usize) -> T + Sync) -> Result<Vec<T>, String> {
    let cap = if threads > 0 { threads } else { 16 };
    let workers = std::thread::available_parallelism().map_or(1, |c| c.get()).min(cap).min(n.max(1));
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut slots: Vec<Option<T>> = (0..n).map(|_| None).collect();
    let mut panicked = false;
    std::thread::scope(|sc| {
        let handles: Vec<_> = (0..workers)
            .map(|_| {
                sc.spawn(|| {
                    let mut done = Vec::new();
                    loop {
                        let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if i >= n {
                            break;
                        }
                        done.push((i, f(i)));
                    }
                    done
                })
            })
            .collect();
        for h in handles {
            match h.join() {
                Ok(done) => {
                    for (i, r) in done {
                        slots[i] = Some(r);
                    }
                }
                Err(_) => panicked = true,
            }
        }
    });
    if panicked || slots.iter().any(Option::is_none) {
        return Err("assembly: a worker thread failed while checking slides".into());
    }
    Ok(slots.into_iter().flatten().collect())
}

/// Squared distance between two boxes (0 when they touch or overlap).
fn box_gap2(a: &Aabb, b: &Aabb) -> f64 {
    let d = |lo_a: f64, hi_a: f64, lo_b: f64, hi_b: f64| (lo_a - hi_b).max(lo_b - hi_a).max(0.0);
    let (dx, dy, dz) = (d(a.min.x, a.max.x, b.min.x, b.max.x), d(a.min.y, a.max.y, b.min.y, b.max.y), d(a.min.z, a.max.z, b.min.z, b.max.z));
    dx * dx + dy * dy + dz * dz
}

/// A part with what a slide test reuses: its mesh, the prepared triangles and tree, and its box.
#[derive(Clone, Copy)]
struct Body<'a> {
    mesh: &'a PolyMesh,
    prep: &'a PreparedMesh,
    bb: Aabb,
}

/// Whether `p` can slide `dir` for `reach` mm without hitting `other`. Conservative advancement: the distance between
/// the two is how far it can safely move, but never less than `min_step`. Only the smaller of the two meshes is moved
/// (the other way round, by the opposite amount), so a big part with a prepared tree is never re-flattened per step.
fn slides_clear(p: Body, other: Body, dir: Vec3, reach: f64, min_step: f64, overlap_ok: bool) -> bool {
    slides_clear_from(p, Vec3::ZERO, other, dir, reach, min_step, overlap_ok)
}

/// [`slides_clear`] for the part already moved by `start` (a two-leg path's first leg), without building the moved
/// part again: the offset goes into whichever mesh is the one that moves.
fn slides_clear_from(p: Body, start: Vec3, other: Body, dir: Vec3, reach: f64, min_step: f64, overlap_ok: bool) -> bool {
    // The part's swept box must reach the other's box at all.
    let (a, b) = (p.bb, other.bb);
    let (mut lo, mut hi) = (a.min + start, a.max + start);
    let end = dir * reach;
    for c in [lo + end, hi + end] {
        lo = Vec3::new(lo.x.min(c.x), lo.y.min(c.y), lo.z.min(c.z));
        hi = Vec3::new(hi.x.max(c.x), hi.y.max(c.y), hi.z.max(c.z));
    }
    if hi.x < b.min.x || b.max.x < lo.x || hi.y < b.min.y || b.max.y < lo.y || hi.z < b.min.z || b.max.z < lo.z {
        return true;
    }
    // `small` is moved against `still`: the part along `dir`, or the other one along `-dir` when the part is the bigger.
    let part_moves = p.mesh.faces.len() <= other.mesh.faces.len();
    let (small, still, sign) = if part_moves { (p, other, 1.0) } else { (other, p, -1.0) };
    let dir = dir * sign;
    // Only the triangles of `small` that the slide can bring near `still` are measured, in a buffer moved in place:
    // measuring (and copying) a whole 800 000-face part at every step is what made real scanned parts take minutes.
    let mut slider = small.prep.slider(&small.bb, start * sign, dir * reach, &still.bb);
    if slider.is_empty() {
        return true;
    }
    let mut t = 0.0;
    // With `overlap_ok`, an overlap the slide starts inside is the design's own: it is left behind, not a block.
    let mut inside_at_start = false;
    for i in 0..MAX_STEPS {
        let r = slider.clearance_at(dir * t, still.prep, &still.bb);
        if i == 0 {
            inside_at_start = overlap_ok && r.intersecting;
        } else if r.intersecting && !inside_at_start {
            return false;
        } else if !r.intersecting {
            inside_at_start = false;
        }
        // Interference at the start is the design's own (a press fit); it is not a slide that gets blocked.
        let d = if r.intersecting { 0.0 } else { r.min_distance };
        let step = (0.9 * d).max(min_step);
        t += step;
        if t >= reach {
            // Last look at the end of the slide.
            return !slider.clearance_at(dir * reach, still.prep, &still.bb).intersecting;
        }
    }
    false
}

/// Pairs (smaller index first) with at least one part in `soft` that touch, overlap or lie within `tol` mm of each other.
fn anchored_pairs(meshes: &[std::borrow::Cow<'_, PolyMesh>], preps: &[PreparedMesh], bodies: &[Body], soft: &BTreeSet<usize>, only: Option<&BTreeSet<usize>>, tol: f64, threads: usize) -> BTreeSet<(usize, usize)> {
    let cap = if threads > 0 { threads } else { 16 };
    let workers = std::thread::available_parallelism().map_or(1, |n| n.get()).min(cap).min(soft.len().max(1));
    let list: Vec<usize> = soft.iter().copied().collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut out = BTreeSet::new();
    std::thread::scope(|sc| {
        let handles: Vec<_> = (0..workers)
            .map(|_| {
                sc.spawn(|| {
                    let mut found = Vec::new();
                    loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        let Some(&i) = list.get(k) else { break };
                        for j in 0..bodies.len() {
                            if j == i || (soft.contains(&j) && j < i) || only.is_some_and(|o| !o.contains(&j)) {
                                continue;
                            }
                            let (a, b) = (bodies[i].bb, bodies[j].bb);
                            let gap = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(a.min.y - b.max.y).max(b.min.y - a.max.y).max(a.min.z - b.max.z).max(b.min.z - a.max.z);
                            if gap > tol {
                                continue;
                            }
                            if within_distance_prepared(&meshes[i], Some(&preps[i]), &meshes[j], Some(&preps[j]), tol) {
                                found.push((i.min(j), i.max(j)));
                            }
                        }
                    }
                    found
                })
            })
            .collect();
        for h in handles {
            if let Ok(f) = h.join() {
                out.extend(f);
            }
        }
    });
    out
}

/// The eight corners of a box.
fn box_corners(b: Aabb) -> [Vec3; 8] {
    [0, 1, 2, 3, 4, 5, 6, 7].map(|i| Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z }))
}

/// A part taken out: its index, the direction it finally leaves in, and for a two-leg path the first leg and how far.
type Removal = (usize, Vec3, Option<(Vec3, f64)>);

/// Samples along the first leg of a two-leg path.
const DOGLEG_SAMPLES: usize = 24;

/// Most clearance tests one part's two-leg search may run before giving up. A test is charged by the part's size (see
/// `DOGLEG_FACES_PER_TEST`), so the budget is work, not a count of tests.
const DOGLEG_BUDGET: usize = 3000;

/// Faces of the moving part that one budget test pays for. A slide test costs about as many surface samples as the part
/// has faces, so a scanned part of 800 000 faces uses up the budget 400 times faster than a part of 2000: without this
/// a stuck dense scene ran for minutes (128 real anatomical parts: over 9 minutes, 8 GB) while boxes took milliseconds.
const DOGLEG_FACES_PER_TEST: usize = 2000;

/// Most clearance tests all two-leg searches of one plan may run between them: with hundreds of parts stuck, trying
/// every one of them would take minutes, so the search gives up (and the parts are reported stuck) past this.
const DOGLEG_TOTAL_BUDGET: usize = 20_000;

/// A way out for a part with no straight one: slide along `d1` for `len`, then free along `d2`, against `others`.
fn dogleg_path(p: Body, others: &[Body], dirs: &[Vec3], reach: f64, min_step: f64, total: &std::cell::Cell<usize>, overlap_ok: bool) -> Option<(Vec3, f64, Vec3)> {
    // Each clearance test is a slide against every other part; a fixed budget keeps a large stuck scene from running
    // for minutes (and keeps the answer the same every run).
    let tests = std::cell::Cell::new(0usize);
    let cost = (p.mesh.faces.len() / DOGLEG_FACES_PER_TEST).max(1);
    let clear = |start: Vec3, d: Vec3, r: f64| {
        tests.set(tests.get() + cost);
        total.set(total.get().saturating_sub(cost));
        tests.get() <= DOGLEG_BUDGET && total.get() > 0 && others.iter().all(|q| slides_clear_from(p, start, *q, d, r, min_step, overlap_ok))
    };
    for &d1 in dirs {
        // How far it goes along d1 before something stops it.
        if !clear(Vec3::ZERO, d1, min_step) {
            continue;
        }
        let (mut lo, mut hi) = (min_step, reach);
        if clear(Vec3::ZERO, d1, hi) {
            lo = hi;
        } else {
            for _ in 0..14 {
                let mid = 0.5 * (lo + hi);
                if clear(Vec3::ZERO, d1, mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        }
        let max_len = lo;
        for k in 1..=DOGLEG_SAMPLES {
            let len = max_len * k as f64 / DOGLEG_SAMPLES as f64;
            let at = d1 * len;
            for &d2 in dirs {
                if d2.dot(d1).abs() > 0.999 {
                    continue;
                }
                if clear(at, d2, reach) {
                    return Some((d1, len, d2));
                }
            }
        }
    }
    None
}

/// The part tags of the spec's manifest (none when it has no manifest).
fn spec_tags(spec: &AssemblySpec) -> Result<crate::harness::TagMap, String> {
    crate::harness::manifest_tags(spec.manifest.as_deref())
}

impl crate::LoadedInput {
    /// Finds an assembly order for the scene (mm input) and checks fastener access.
    pub fn assembly_plan(&self, spec: &AssemblySpec) -> Result<AssemblyReport, String> {
        if !spec.groups.is_empty() {
            return self.assembly_plan_grouped(spec);
        }
        let names = crate::harness::part_names(self);
        let tags = spec_tags(spec)?;
        if names.len() < 2 {
            return Err("assembly: needs a scene of at least two parts".into());
        }
        let name_set: BTreeSet<String> = names.iter().cloned().collect();
        for k in spec.part_directions.keys() {
            if !name_set.contains(k) {
                return Err(format!("assembly: part_directions names '{k}', which is not a part"));
            }
        }
        for pair in &spec.fused {
            if let Some(bad) = pair.iter().find(|n| !name_set.contains(*n)) {
                return Err(format!("assembly: fused names '{bad}', which is not a part"));
            }
            if pair[0] == pair[1] {
                return Err(format!("assembly: fused pairs '{}' with itself", pair[0]));
            }
        }
        let is_fused = |a: &str, b: &str| spec.fused.iter().any(|p| (p[0] == a && p[1] == b) || (p[0] == b && p[1] == a));
        let meshes: Vec<std::borrow::Cow<'_, PolyMesh>> = names.iter().map(|n| self.pick_part_cow(n)).collect::<Result<_, _>>()?;
        let preps: Vec<PreparedMesh> = meshes.iter().map(|m| PreparedMesh::new(m)).collect();
        let bodies: Vec<Body> = meshes.iter().zip(&preps).map(|(m, pr)| Body { mesh: m, prep: pr, bb: m.aabb() }).collect();
        let joint_pair = |a: &str, b: &str| {
            spec.joint_release && spec.joints.as_ref().is_some_and(|t| t.joints.iter().any(|j| (j.parent == a && j.child == b) || (j.parent == b && j.child == a)))
        };
        let idx: BTreeMap<&str, usize> = names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
        // Placement mistakes that make the whole plan meaningless without an error: print-layout positions, parts loaded twice.
        let shapes: Vec<sculta_core::manifest::PartShape> = names.iter().zip(&bodies).zip(&meshes).map(|((n, b), m)| sculta_core::manifest::PartShape { name: n, faces: m.faces.len(), min: [b.bb.min.x, b.bb.min.y, b.bb.min.z], max: [b.bb.max.x, b.bb.max.y, b.bb.max.z] }).collect();
        let mut warnings = sculta_core::manifest::placement_warnings(&shapes);
        if !spec.soft_parts.is_empty() && !spec.rigid_parts.is_empty() {
            return Err("assembly: give soft_parts or rigid_parts, not both".into());
        }
        let rigid: BTreeSet<usize> = crate::harness::expand_selectors(&spec.rigid_parts, &names, &tags, "assembly rigid_parts")?.iter().filter_map(|n| idx.get(n.as_str()).copied()).collect();
        let mut anchored = BTreeSet::new();
        if spec.auto_fuse_mm > 0.0 && !(spec.soft_parts.is_empty() && spec.rigid_parts.is_empty()) {
            let soft: BTreeSet<usize> = if spec.rigid_parts.is_empty() {
                crate::harness::expand_selectors(&spec.soft_parts, &names, &tags, "assembly soft_parts")?.iter().filter_map(|n| idx.get(n.as_str()).copied()).collect()
            } else {
                (0..names.len()).filter(|i| !rigid.contains(i)).collect()
            };
            let found = anchored_pairs(&meshes, &preps, &bodies, &soft, None, spec.auto_fuse_mm, spec.threads);
            warnings.push(format!("{} anchored pair(s) found from {} soft part(s) within {} mm; they do not block each other", found.len(), soft.len(), spec.auto_fuse_mm));
            anchored = found;
        }
        if spec.articulate_mm > 0.0 {
            if rigid.is_empty() {
                return Err("assembly: articulate_mm needs rigid_parts".into());
            }
            let found = anchored_pairs(&meshes, &preps, &bodies, &rigid, Some(&rigid), spec.articulate_mm, spec.threads);
            warnings.push(format!("{} articulating pair(s) of rigid parts within {} mm; they do not block each other (a release layer goes between them)", found.len(), spec.articulate_mm));
            anchored.extend(found);
        }
        // Bonded bodies: explicit groups of parts that move as one rigid body.
        let mut body_of: Vec<Option<usize>> = vec![None; names.len()];
        let mut bodies_members: Vec<Vec<usize>> = Vec::new();
        let mut body_names: Vec<String> = Vec::new();
        for (bname, list) in &spec.bonded {
            let members: Vec<usize> = crate::harness::expand_selectors(list, &names, &tags, "assembly bonded")?.iter().filter_map(|n| idx.get(n.as_str()).copied()).collect();
            for &m in &members {
                if let Some(other) = body_of[m] {
                    return Err(format!("assembly: part '{}' is in two bonded bodies ('{bname}' and '{}')", names[m], body_names.get(other).map_or("another", String::as_str)));
                }
                body_of[m] = Some(bodies_members.len());
            }
            if members.len() > 1 {
                body_names.push(bname.clone());
                bodies_members.push(members);
            } else {
                for &m in &members {
                    body_of[m] = None;
                }
            }
        }
        if !bodies_members.is_empty() {
            warnings.push(format!("{} bonded body(ies), {} parts: each is taken out as one rigid body", bodies_members.len(), bodies_members.iter().map(Vec::len).sum::<usize>()));
        }
        let same_body = |i: usize, j: usize| body_of[i].is_some() && body_of[i] == body_of[j];
        let anchor_pair = |a: &str, b: &str| match (idx.get(a), idx.get(b)) {
            (Some(&i), Some(&j)) => anchored.contains(&(i.min(j), i.max(j))),
            _ => false,
        };
        let no_block = |a: &str, b: &str| is_fused(a, b) || joint_pair(a, b) || anchor_pair(a, b) || matches!((idx.get(a), idx.get(b)), (Some(&i), Some(&j)) if same_body(i, j));

        // Scene size sets how far a part has to slide to be clear, and the smallest step.
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        for m in &meshes {
            let b = m.aabb();
            lo = Vec3::new(lo.x.min(b.min.x), lo.y.min(b.min.y), lo.z.min(b.min.z));
            hi = Vec3::new(hi.x.max(b.max.x), hi.y.max(b.max.y), hi.z.max(b.max.z));
        }
        let reach = (hi - lo).len() * 1.05;
        let min_step = if spec.min_step_mm > 0.0 { spec.min_step_mm } else { (reach / 4000.0).max(0.05) };
        if !(reach.is_finite() && reach > 0.0 && min_step.is_finite()) {
            return Err("assembly: the scene has no size".into());
        }

        // Directions: six axes, shared extras, then each part's own.
        let unit = |v: [f64; 3]| -> Result<Vec3, String> {
            let d = Vec3::new(v[0], v[1], v[2]);
            if v.iter().any(|c| !c.is_finite()) || d.len() < 1e-9 {
                return Err("assembly: a direction must be finite and non-zero".into());
            }
            Ok(d.normalized())
        };
        // Down from above first, then sideways, then up from below: the order parts are taken out in when several would do.
        let mut shared: Vec<Vec3> = vec![Vec3::Z, Vec3::X, Vec3::X * -1.0, Vec3::Y, Vec3::Y * -1.0, Vec3::Z * -1.0];
        for d in &spec.directions {
            shared.push(unit(*d)?);
        }
        let dirs_of = |pi: usize| -> Result<Vec<Vec3>, String> {
            let mut v = shared.clone();
            if let Some(extra) = spec.part_directions.get(&names[pi]) {
                for d in extra {
                    v.push(unit(*d)?);
                }
            }
            Ok(v)
        };
        let dir_label = |d: Vec3| dir_name(d).map_or_else(|| format!("({:.2}, {:.2}, {:.2})", d.x, d.y, d.z), str::to_string);

        // Which parts could block each part, nearest first. A slide check stops at the first part found in the way, and only
        // goes on to the others if that part is later taken out; so most (part, direction) pairs cost a few slide tests, not one
        // per part in the scene.
        let all_dirs: Vec<Vec<Vec3>> = (0..meshes.len()).map(dirs_of).collect::<Result<_, _>>()?;
        let cands: Vec<Vec<usize>> = (0..bodies.len())
            .map(|pi| {
                let mut v: Vec<usize> = (0..bodies.len()).filter(|&q| q != pi && !no_block(&names[pi], &names[q])).collect();
                v.sort_by(|&a, &b| box_gap2(&bodies[pi].bb, &bodies[a].bb).total_cmp(&box_gap2(&bodies[pi].bb, &bodies[b].bb)).then(a.cmp(&b)));
                v
            })
            .collect();
        let is_free = |pi: usize, s: Scan| s.witness.is_none() && s.pos >= cands[pi].len();
        let advance = |pi: usize, di: usize, mut s: Scan, live: &BTreeSet<usize>| -> Scan {
            if s.witness.is_some_and(|w| live.contains(&w)) {
                return s;
            }
            s.witness = None;
            while s.pos < cands[pi].len() {
                let q = cands[pi][s.pos];
                s.pos += 1;
                if live.contains(&q) && !slides_clear(bodies[pi], bodies[q], all_dirs[pi][di], reach, min_step, spec.overlap_ok) {
                    s.witness = Some(q);
                    break;
                }
            }
            s
        };
        let everyone: BTreeSet<usize> = (0..bodies.len()).collect();
        let mut scans: Vec<Vec<Scan>> = par_map(bodies.len(), spec.threads, |pi| {
            // Without `all_free_directions` the scan stops at the first free direction; the ones after it stay unscanned
            // (not free, no witness), and the removal loop never looks past a part's first free direction.
            let mut v = vec![Scan { pos: 0, witness: None }; all_dirs[pi].len()];
            for (di, s) in v.iter_mut().enumerate() {
                *s = advance(pi, di, *s, &everyone);
                if is_free(pi, *s) && !spec.all_free_directions && body_of[pi].is_none() {
                    break;
                }
            }
            v
        })?;
        let parts: Vec<PartAccess> = scans
            .iter()
            .enumerate()
            .map(|(pi, per)| PartAccess { name: names[pi].clone(), free_directions: per.iter().enumerate().filter(|(_, s)| is_free(pi, **s)).map(|(di, _)| dir_label(all_dirs[pi][di])).collect() })
            .collect();

        // Depth in the joint tree: a part hanging off another is fitted after it, so it is taken out first.
        let mut depth = vec![0usize; names.len()];
        if let Some(tree) = &spec.joints {
            for _ in 0..names.len() {
                for j in &tree.joints {
                    if let (Some(&c), Some(&p)) = (idx.get(j.child.as_str()), idx.get(j.parent.as_str())) {
                        depth[c] = depth[c].max(depth[p] + 1);
                    }
                }
            }
        }

        // Take parts out one at a time from a free direction; reversed, that is the assembly order.
        // Layer rank per part (innermost 1); unlisted parts are 0 and carry no preference.
        let mut layer = vec![0usize; names.len()];
        for (k, list) in spec.layers.iter().enumerate() {
            for n in crate::harness::expand_selectors(list, &names, &tags, "assembly layers")? {
                if let Some(&i) = idx.get(n.as_str()) {
                    layer[i] = k + 1;
                }
            }
        }
        // A bonded body moves as one, so it has one rank: its innermost listed member's (a rib with its cartilage goes in with the bone).
        for members in &bodies_members {
            if let Some(rank) = members.iter().map(|&m| layer[m]).filter(|&l| l > 0).min() {
                for &m in members {
                    layer[m] = rank;
                }
            }
        }
        let mut remaining: BTreeSet<usize> = (0..names.len()).collect();
        let mut dogleg_parts: Vec<String> = Vec::new();
        let dogleg_left = std::cell::Cell::new(DOGLEG_TOTAL_BUDGET);
        // (part, the direction it finally leaves in, and for a two-leg path the first leg out and how far).
        let mut removed: Vec<Removal> = Vec::new();
        while !remaining.is_empty() {
            // A direction ruled out by a part that has now gone is looked at again, from where it left off, on all the cores.
            let stale: Vec<usize> = remaining
                .iter()
                .copied()
                .filter(|&pi| {
                    // A bonded part needs every direction scanned (its body leaves along one common direction).
                    let bonded = body_of[pi].is_some();
                    for s in &scans[pi] {
                        if is_free(pi, *s) {
                            if bonded {
                                continue;
                            }
                            return false;
                        }
                        if !s.witness.is_some_and(|w| remaining.contains(&w)) {
                            return true;
                        }
                    }
                    false
                })
                .collect();
            let fresh = par_map(stale.len(), spec.threads, |k| {
                let pi = stale[k];
                let mut v = scans[pi].clone();
                for (di, s) in v.iter_mut().enumerate() {
                    *s = advance(pi, di, *s, &remaining);
                    if is_free(pi, *s) && body_of[pi].is_none() {
                        break;
                    }
                }
                v
            })?;
            for (&pi, v) in stale.iter().zip(fresh) {
                scans[pi] = v;
            }
            // Among the parts that can leave now: the fused partner of the part just taken out first (so a fused pair
            // is assembled one straight after the other), then hanging-off parts, then the one whose first free way
            // out is the earliest in the direction list (from above), then by name so the answer is the same every run.
            let last = removed.last().map(|&(q, _, _)| q);
            let not_partner = |pi: usize| !last.is_some_and(|l| is_fused(&names[pi], &names[l]));
            let pick = remaining
                .iter()
                .filter_map(|&pi| {
                    let free_at = |di: usize| match body_of[pi] {
                        // A bonded part leaves only along a direction (one of the shared ones) every remaining member is free in.
                        Some(b) => di < shared.len() && bodies_members[b].iter().all(|&m| !remaining.contains(&m) || scans[m].get(di).is_some_and(|s| is_free(m, *s))),
                        None => scans[pi].get(di).is_some_and(|s| is_free(pi, *s)),
                    };
                    (0..scans[pi].len()).find(|&di| free_at(di)).map(|di| (pi, all_dirs[pi][di], di))
                })
                .min_by(|a, b| not_partner(a.0).cmp(&not_partner(b.0)).then(if layer[a.0] > 0 && layer[b.0] > 0 { layer[b.0].cmp(&layer[a.0]) } else { std::cmp::Ordering::Equal }).then(depth[b.0].cmp(&depth[a.0])).then(a.2.cmp(&b.2)).then(names[a.0].cmp(&names[b.0])))
                .map(|(pi, d, _)| (pi, d));
            match pick {
                Some((pi, d)) => {
                    // The whole bonded body goes with it, one straight after the other.
                    let mates: Vec<usize> = body_of[pi].map_or_else(|| vec![pi], |b| bodies_members[b].iter().copied().filter(|m| remaining.contains(m)).collect());
                    for m in mates {
                        remaining.remove(&m);
                        removed.push((m, d, None));
                    }
                }
                None if spec.dogleg => {
                    // No part can leave straight: try a part with a two-leg path, in the usual order (hanging-off parts first).
                    let mut cands: Vec<usize> = remaining.iter().copied().filter(|&pi| body_of[pi].is_none()).collect();
                    cands.sort_by(|&a, &b| depth[b].cmp(&depth[a]).then(names[a].cmp(&names[b])));
                    let mut found = None;
                    for pi in cands {
                        let others: Vec<Body> = remaining.iter().filter(|&&q| q != pi && !no_block(&names[pi], &names[q])).map(|&q| bodies[q]).collect();
                        let dirs = dirs_of(pi)?;
                        if let Some((d1, len, d2)) = dogleg_path(bodies[pi], &others, &dirs, reach, min_step, &dogleg_left, spec.overlap_ok) {
                            found = Some((pi, d1, len, d2));
                            break;
                        }
                    }
                    match found {
                        Some((pi, d1, len, d2)) => {
                            remaining.remove(&pi);
                            removed.push((pi, d2, Some((d1, len))));
                            dogleg_parts.push(names[pi].clone());
                        }
                        None => break,
                    }
                }
                None => break,
            }
        }
        let mut scene_box = Aabb::empty();
        for b in &bodies {
            scene_box.include(b.bb.min);
            scene_box.include(b.bb.max);
        }
        let scene_corners = box_corners(scene_box);
        let order: Vec<AssemblyStep> = removed
            .iter()
            .rev()
            .enumerate()
            .map(|(k, (pi, d, leg))| {
                let m = *d * -1.0;
                // Two legs: it comes in along the way it left last, then is seated by the way it left first.
                let then = leg.map(|(d1, len)| {
                    let s = d1 * -1.0;
                    AssemblyLeg { move_in: [s.x, s.y, s.z], direction: dir_label(s), distance_mm: len }
                });
                // Distance along `m` to leave the whole assembly's box behind: the box's far side minus the part's near side.
                // The part starts on the far side of the assembly from where it goes in: back along `m` until its box is entirely behind the
                // scene's box (the part's highest point along `m` below the scene's lowest), after the seating leg of a two-leg path is undone.
                let lead = leg.map_or(Vec3::ZERO, |(d1, len)| d1 * len);
                let low = scene_corners.iter().map(|c| c.dot(m)).fold(f64::INFINITY, f64::min);
                let high = box_corners(bodies[*pi].bb).iter().map(|c| (*c + lead).dot(m)).fold(f64::NEG_INFINITY, f64::max);
                let travel = (high - low).max(0.0);
                let start = m * (-travel) + lead;
                let body = body_of[*pi].map(|b| body_names.get(b).cloned().unwrap_or_default());
                AssemblyStep { step: k + 1, part: names[*pi].clone(), move_in: [m.x, m.y, m.z], direction: dir_label(m), then, members: None, body, travel_mm: travel, start_offset_mm: [start.x, start.y, start.z] }
            })
            .collect();
        for pair in &spec.fused {
            let at = |n: &str| order.iter().find(|s| s.part == n).map(|s| s.step);
            if let (Some(a), Some(b)) = (at(&pair[0]), at(&pair[1])) {
                if a.abs_diff(b) != 1 {
                    warnings.push(format!("fused pair '{}' + '{}' could not be assembled one straight after the other (steps {a} and {b})", pair[0], pair[1]));
                }
            }
        }
        // Layer order: a part that goes in while a lower layer is still to come was forced by the geometry.
        if !spec.layers.is_empty() {
            let rank_of = |step: &AssemblyStep| idx.get(step.part.as_str()).map_or(0, |&i| layer[i]);
            let mut lowest_after = usize::MAX;
            let mut out_of_order = Vec::new();
            for step in order.iter().rev() {
                let r = rank_of(step);
                if r > 0 {
                    if r > lowest_after {
                        out_of_order.push(step.part.as_str());
                    }
                    lowest_after = lowest_after.min(r);
                }
            }
            if !out_of_order.is_empty() {
                warnings.push(format!("{} part(s) could not go in after the layers below them (the geometry forces them in first): {}", out_of_order.len(), out_of_order.iter().take(12).copied().collect::<Vec<_>>().join(", ")));
            }
        }
        for n in &dogleg_parts {
            warnings.push(format!("part '{n}' has no straight way out and goes in by a two-leg path (see `then`)"));
        }
        // For the parts left, every part in the way in every direction (what the report lists).
        let left: Vec<usize> = remaining.iter().copied().collect();
        let in_way: Vec<Vec<Vec<usize>>> = par_map(left.len(), spec.threads, |k| {
            let pi = left[k];
            (0..all_dirs[pi].len())
                .map(|di| {
                    let mut v: Vec<usize> = cands[pi].iter().copied().filter(|q| remaining.contains(q) && !slides_clear(bodies[pi], bodies[*q], all_dirs[pi][di], reach, min_step, spec.overlap_ok)).collect();
                    v.sort_unstable();
                    v
                })
                .collect()
        })?;
        let stuck: Vec<Stuck> = left
            .iter()
            .zip(&in_way)
            .map(|(&pi, per)| {
                let best = per.iter().min_by_key(|v| v.len()).cloned().unwrap_or_default();
                let directions = per.iter().enumerate().map(|(di, live)| StuckDirection { direction: dir_label(all_dirs[pi][di]), blockers: live.len(), first: live.iter().take(3).map(|&q| names[q].clone()).collect() }).collect();
                Stuck { part: names[pi].clone(), blocked_by: best.into_iter().map(|q| names[q].clone()).collect(), directions }
            })
            .collect();
        if !stuck.is_empty() {
            warnings.push(format!("{} part(s) lock each other in and cannot be taken apart by straight slides: {}", stuck.len(), stuck.iter().map(|s| s.part.as_str()).collect::<Vec<_>>().join(", ")));
        }

        // Fasteners: the driver's path against the parts already in when the screw is turned.
        let mut fasteners = Vec::new();
        for f in &spec.fasteners {
            if !idx.contains_key(f.part.as_str()) {
                return Err(format!("assembly: fastener '{}' names part '{}', which is not a part", f.name, f.part));
            }
            if let Some(sp) = &f.screw_part {
                if !idx.contains_key(sp.as_str()) {
                    return Err(format!("assembly: fastener '{}' names screw_part '{sp}', which is not a part", f.name));
                }
            }
            let axis = unit(f.axis)?;
            if !(f.tool_radius.is_finite() && f.tool_radius > 0.0 && f.tool_length.is_finite() && f.tool_length > 0.0) {
                return Err(format!("assembly: fastener '{}': tool_radius and tool_length must be above zero", f.name));
            }
            let at = order.iter().find(|s| s.part == f.part).map(|s| s.step);
            // Parts in when it is driven: those up to and including its own part (all of them if it is not in the order).
            let present: Vec<usize> = (0..names.len())
                .filter(|&q| order.iter().find(|s| s.part == names[q]).is_none_or(|s| at.is_none_or(|a| s.step <= a)))
                .filter(|&q| f.screw_part.as_deref() != Some(names[q].as_str()))
                .collect();
            let head = Vec3::new(f.head[0], f.head[1], f.head[2]);
            let tool = tool_mesh(head + axis * 0.05, axis, f.tool_radius, f.tool_length);
            let blocked_by: Vec<String> = present
                .iter()
                .filter(|&&q| clearance_prepared(&tool, None, &meshes[q], Some(&preps[q])).intersecting)
                .map(|&q| names[q].clone())
                .collect();
            fasteners.push(FastenerAccess { name: f.name.clone(), part: f.part.clone(), driven_at_step: at, accessible: blocked_by.is_empty(), blocked_by });
        }
        for f in fasteners.iter().filter(|f| !f.accessible) {
            warnings.push(format!("fastener '{}' has no tool access: the driver path is blocked by {}", f.name, f.blocked_by.join(", ")));
        }
        Ok(AssemblyReport { ok: stuck.is_empty(), order, parts, stuck, fasteners, fused: spec.fused.clone(), groups: Vec::new(), warnings })
    }
}

impl crate::LoadedInput {
    /// A scene of the named parts only, each as a mesh in world position (what the planner reads).
    fn sub_input(&self, parts: Vec<(String, PolyMesh)>) -> Result<crate::LoadedInput, String> {
        let mut scene = sculta_core::scene::Scene::new();
        // The parts are only measured here: a unit made of several touching parts is not one clean solid.
        scene.strict_manifold = false;
        // The parent scene already accepted these meshes under the user's face budget; a fresh scene would apply the
        // default 200 000 and refuse any dense part (a scanned bone) that the whole-scene plan took.
        scene.max_faces_per_part = 0;
        for (n, m) in parts {
            scene.set_part(n, m).map_err(|e| format!("assembly: {e}"))?;
        }
        Ok(crate::LoadedInput { source_label: self.source_label.clone(), is_sculta_source: false, mesh_unit: self.mesh_unit, geometry: crate::LoadedGeometry::Scene(scene) })
    }

    /// Plans a scene of many parts as sub-assemblies: each group on its own, then the groups and loose parts as units.
    fn assembly_plan_grouped(&self, spec: &AssemblySpec) -> Result<AssemblyReport, String> {
        let names = crate::harness::part_names(self);
        let tags = spec_tags(spec)?;
        let name_set: BTreeSet<&str> = names.iter().map(String::as_str).collect();
        let mut owner: BTreeMap<&str, &str> = BTreeMap::new();
        let mut members: BTreeMap<&str, Vec<String>> = BTreeMap::new();
        for (g, list) in &spec.groups {
            if g.is_empty() || name_set.contains(g.as_str()) {
                return Err(format!("assembly: group name '{g}' is empty or is also a part name"));
            }
            let mine = members.entry(g.as_str()).or_default();
            for pat in list {
                let picked: BTreeSet<String> = crate::harness::expand_selectors(std::slice::from_ref(pat), &names, &tags, &format!("assembly group '{g}'"))?.into_iter().collect();
                // Borrow the names from the scene's own list, which outlives the group map.
                let hits: Vec<&String> = names.iter().filter(|n| picked.contains(*n)).collect();
                for h in hits {
                    if let Some(other) = owner.insert(h.as_str(), g.as_str()) {
                        if other != g.as_str() {
                            return Err(format!("assembly: part '{h}' is in two groups ('{other}' and '{g}')"));
                        }
                    }
                    if !mine.contains(h) {
                        mine.push(h.clone());
                    }
                }
            }
        }
        // Bonded members as plain names (a `#tag` or `prefix*` entry is resolved here against the whole scene).
        let bonded_names: BTreeMap<String, Vec<String>> =
            spec.bonded.iter().map(|(k, v)| Ok((k.clone(), crate::harness::expand_selectors(v, &names, &tags, "assembly bonded")?))).collect::<Result<_, String>>()?;
        // Selector lists as plain part names, resolved once against the whole scene: a sub-assembly holds only some of the parts, so a list
        // that names (or tags) none of them must not be an error there, and one that does keeps only the parts it has.
        let resolve = |list: &[String], what: &str| crate::harness::expand_selectors(list, &names, &tags, what);
        let (rigid_names, soft_names) = (resolve(&spec.rigid_parts, "assembly rigid_parts")?, resolve(&spec.soft_parts, "assembly soft_parts")?);
        let layer_names: Vec<Vec<String>> = spec.layers.iter().map(|l| resolve(l, "assembly layers")).collect::<Result<_, _>>()?;
        let only = |list: &[String], inside: &BTreeSet<&str>| -> Vec<String> { list.iter().filter(|n| inside.contains(n.as_str())).cloned().collect() };
        let mut warnings = Vec::new();
        for (bname, members) in &bonded_names {
            let owners: BTreeSet<Option<&str>> = members.iter().map(|m| owner.get(m.as_str()).copied()).collect();
            if members.len() > 1 && owners.len() > 1 {
                warnings.push(format!("bonded body '{bname}' has parts in different groups (or loose): it is ignored; put its parts in one group"));
            }
        }
        if !spec.layers.is_empty() {
            warnings.push("layers order the parts inside each group and the loose parts; a group as a whole has no layer".to_string());
        }
        let mesh_of = |n: &str| self.pick_part(Some(n));
        let sub_spec = |inside: &BTreeSet<&str>| AssemblySpec {
            directions: spec.directions.clone(),
            part_directions: spec.part_directions.iter().filter(|(k, _)| inside.contains(k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect(),
            fasteners: spec.fasteners.iter().filter(|f| inside.contains(f.part.as_str())).cloned().collect(),
            fused: spec.fused.iter().filter(|p| inside.contains(p[0].as_str()) && inside.contains(p[1].as_str())).cloned().collect(),
            joints: None,
            dogleg: spec.dogleg,
            groups: BTreeMap::new(),
            min_step_mm: spec.min_step_mm,
            overlap_ok: spec.overlap_ok,
            joint_release: spec.joint_release,
            // A group with no rigid part has only soft ones: they still anchor to each other as they would in the whole scene.
            soft_parts: if !rigid_names.is_empty() && only(&rigid_names, inside).is_empty() { inside.iter().map(|n| n.to_string()).collect() } else { only(&soft_names, inside) },
            rigid_parts: only(&rigid_names, inside),
            // Articulating pairs are pairs of rigid parts: a sub-assembly with none has no pairs to find.
            articulate_mm: if only(&rigid_names, inside).is_empty() { 0.0 } else { spec.articulate_mm },
            auto_fuse_mm: spec.auto_fuse_mm,
            all_free_directions: spec.all_free_directions,
            layers: layer_names.iter().map(|l| only(l, inside)).collect(),
            bonded: bonded_names.iter().map(|(k, v)| (k.clone(), v.iter().filter(|n| inside.contains(n.as_str())).cloned().collect())).filter(|(_, v): &(String, Vec<String>)| v.len() > 1).collect(),
            manifest: spec.manifest.clone(),
            threads: spec.threads,
        };
        if spec.joints.is_some() {
            warnings.push("the joint tree is not used to order a grouped plan".to_string());
        }
        // Each group on its own.
        let mut group_plans = Vec::new();
        let mut units: Vec<(String, PolyMesh, Option<usize>)> = Vec::new();
        for (g, list) in &members {
            let inside: BTreeSet<&str> = list.iter().map(String::as_str).collect();
            let meshes = list.iter().map(|n| Ok((n.clone(), mesh_of(n)?))).collect::<Result<Vec<_>, String>>()?;
            let mut unit = PolyMesh::new();
            for (_, m) in &meshes {
                unit.append_mesh(m);
            }
            units.push((g.to_string(), unit, Some(list.len())));
            if list.len() < 2 {
                group_plans.push(GroupPlan { name: g.to_string(), parts: list.len(), ok: true, order: Vec::new(), stuck: Vec::new(), warnings: Vec::new() });
                continue;
            }
            let rep = self.sub_input(meshes)?.assembly_plan(&sub_spec(&inside)).map_err(|e| format!("group '{g}': {e}"))?;
            group_plans.push(GroupPlan { name: g.to_string(), parts: list.len(), ok: rep.ok && rep.fasteners.iter().all(|f| f.accessible), order: rep.order, stuck: rep.stuck, warnings: rep.warnings });
        }
        // Then the groups and the loose parts, each group one rigid body.
        let loose: Vec<&String> = names.iter().filter(|n| !owner.contains_key(n.as_str())).collect();
        for n in &loose {
            units.push(((*n).clone(), mesh_of(n)?, None));
        }
        if units.len() < 2 {
            return Err("assembly: after grouping there is only one unit; nothing to order between".into());
        }
        let top_names: BTreeSet<&str> = loose.iter().map(|n| n.as_str()).collect();
        let mut top = sub_spec(&top_names);
        // A fastener on a grouped part is checked inside its group (the rest of the scene is not there), so a unit that
        // goes in later can still block it: say so.
        let grouped_fasteners = spec.fasteners.iter().filter(|f| owner.contains_key(f.part.as_str())).count();
        if grouped_fasteners > 0 {
            warnings.push(format!("{grouped_fasteners} fastener(s) on grouped parts are checked inside their group only"));
        }
        top.fused = Vec::new();
        let sizes: BTreeMap<String, usize> = units.iter().filter_map(|(n, _, m)| m.map(|m| (n.clone(), m))).collect();
        let mut rep = self.sub_input(units.into_iter().map(|(n, m, _)| (n, m)).collect())?.assembly_plan(&top)?;
        for st in &mut rep.order {
            st.members = sizes.get(&st.part).copied();
        }
        let ok = rep.ok && group_plans.iter().all(|g| g.ok);
        warnings.extend(rep.warnings);
        for g in &group_plans {
            if !g.ok {
                warnings.push(format!("group '{}' cannot be fully assembled by slides: see groups", g.name));
            }
        }
        Ok(AssemblyReport { ok, order: rep.order, parts: rep.parts, stuck: rep.stuck, fasteners: rep.fasteners, fused: spec.fused.clone(), groups: group_plans, warnings })
    }
}
