// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Locks between two solids of different materials (rigid and soft) that are printed touching: a mushroom post or a
// dovetail rail grows out of the rigid solid into the soft one, and the same shape is taken out of the soft one, so the
// two still meet exactly and the soft material cannot pull straight off.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::fit::Site;
use crate::invariants::MeshInvariants;
use crate::math::Vec3;
use crate::mesh::PolyMesh;
use crate::sdf::{blend_patch_mesh, blend_two_sided_meshes, PatchShape, PatchSpec};
use crate::split::{disc, frame, prism, OVERLAP};

/// A lock between two solids. The site is on the rigid solid's surface and its normal points into the soft solid.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Anchor {
    /// A post with a wider head, like a mushroom. `length` is the whole post out of the rigid surface.
    Post { at: Site, shaft_radius: f64, head_radius: f64, length: f64, head_length: f64 },
    /// A dovetail rail: `neck` wide at the surface, widening to `head` at `depth`, running `length` along `along`.
    Rail { at: Site, along: [f64; 3], neck: f64, head: f64, depth: f64, length: f64 },
}

#[derive(Debug, Clone, Serialize)]
pub struct AnchorReport {
    pub kind: String,
    /// Volume moved from the soft solid to the rigid one.
    pub volume_mm3: f64,
    /// Smallest dimension of the lock (neck width, shaft diameter, or head overhang), mm.
    pub smallest_feature_mm: f64,
}

fn zero() -> f64 {
    0.0
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BlendShape {
    /// Needs `size`.
    Rect,
    /// Needs `radius`.
    Round,
}

/// A woven transition patch: the rigid and soft materials run through each other as interlocking networks, so the
/// soft one is held by its shape. The site is on the rigid surface and its normal points into the soft solid; the
/// surface there is taken as flat over the patch.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Blend {
    pub at: Site,
    pub shape: BlendShape,
    /// `[across, along]` for a rectangle.
    #[serde(default)]
    pub size: Option<[f64; 2]>,
    /// Radius for a round patch.
    #[serde(default)]
    pub radius: Option<f64>,
    /// Size of one gyroid cell, mm.
    pub cell: f64,
    /// How far the weave reaches into the soft side, mm. Leave out to size it from the patch (see `depth_ratio`).
    #[serde(default)]
    pub depth: Option<f64>,
    /// When `depth` is left out: the depth as a share of the patch's smaller width (default 0.4), because a bigger
    /// muscle pulls harder and needs a deeper anchor. It is never less than one cell.
    #[serde(default)]
    pub depth_ratio: Option<f64>,
    /// Voxel size in mm; 0 picks about a tenth of a cell.
    #[serde(default = "zero")]
    pub voxel: f64,
    /// Set when the soft part is infill (a gyroid lattice): the weave then takes the infill's cell and phase and ends
    /// where the rigid network meets the infill sheet, so the anchor flows into the infill with no step.
    #[serde(default)]
    pub infill: Option<InfillMatch>,
    /// Weave both ways in one pass: soft fingers reach `back_depth` mm into the rigid solid while rigid ones reach
    /// `depth` into the soft one, through one gyroid, with no flat plane between them. Needs a solid soft side (no
    /// `infill`) and a rigid solid at least `back_depth` thick under the patch.
    #[serde(default)]
    pub two_sided: bool,
    /// How far the soft network reaches into the rigid side when `two_sided`. Default: the same as `depth`.
    #[serde(default)]
    pub back_depth: Option<f64>,
    /// With `two_sided`: measure the weave depth from the rigid solid's real surface instead of the flat plane at the
    /// site, so it hugs a curved bone. The patch outline stays the flat footprint along the normal.
    #[serde(default)]
    pub follow_surface: bool,
}

/// The gyroid infill the soft part was given with `graded_lattice`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InfillMatch {
    /// Cell size of the infill, mm (the weave uses this cell).
    pub cell: f64,
    /// Strut (sheet) thickness of the infill at the bone end, mm.
    pub strut: f64,
    /// Lowest corner of the bounding box the infill was cut from (the soft part before infill); defaults to the
    /// soft part's own box, which is only right if the infill reaches its extremes.
    #[serde(default)]
    pub origin: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Serialize)]
pub struct BlendReport {
    pub cell_mm: f64,
    /// Depth used (given, or sized from the patch).
    pub depth_mm: f64,
    pub voxel_mm: f64,
    /// Volume moved from the soft solid to the rigid one.
    pub volume_mm3: f64,
    /// Share of the soft side's patch volume that ends up rigid.
    pub rigid_share_pct: f64,
    /// How far soft reaches into the rigid solid (two-sided weave only).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub back_depth_mm: Option<f64>,
}

/// Weaves a patch of rigid material out of `rigid` into `soft`. The soft solid must fill the whole patch (at least
/// `depth` deep) and the site must be on the rigid surface; otherwise it is refused.
pub fn add_blend(rigid: &PolyMesh, soft: &PolyMesh, blend: &Blend, op_id: u32) -> Result<(PolyMesh, PolyMesh, BlendReport), String> {
    let n = Vec3::new(blend.at.normal[0], blend.at.normal[1], blend.at.normal[2]);
    if blend.at.point.iter().chain(blend.at.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err("blend: the site needs a finite point and a non-zero normal".into());
    }
    let o = Vec3::new(blend.at.point[0], blend.at.point[1], blend.at.point[2]);
    let (shape, footprint) = match (blend.shape, blend.size, blend.radius) {
        (BlendShape::Rect, Some(size), _) => (PatchShape::Rect { half: [size[0] / 2.0, size[1] / 2.0] }, size[0] * size[1]),
        (BlendShape::Round, _, Some(radius)) => (PatchShape::Round { radius }, std::f64::consts::PI * radius * radius),
        (BlendShape::Rect, None, _) => return Err("blend: a rect patch needs `size`".into()),
        (BlendShape::Round, _, None) => return Err("blend: a round patch needs `radius`".into()),
    };
    let patch_width = match shape {
        PatchShape::Rect { half } => 2.0 * half[0].min(half[1]),
        PatchShape::Round { radius } => 2.0 * radius,
    };
    let cell = blend.infill.as_ref().map_or(blend.cell, |i| i.cell);
    let depth = match blend.depth {
        Some(d) => d,
        None => {
            let ratio = blend.depth_ratio.unwrap_or(0.4);
            if !(ratio.is_finite() && ratio > 0.0) {
                return Err("blend: depth_ratio must be above zero".into());
            }
            (ratio * patch_width).max(cell)
        }
    };
    let (phase, end_cut) = match &blend.infill {
        None => (None, 1.7),
        Some(i) => {
            if !(i.cell.is_finite() && i.cell > 0.0 && i.strut.is_finite() && i.strut > 0.0 && i.strut < i.cell) {
                return Err("blend: the infill needs a cell above zero and a strut thinner than the cell".into());
            }
            let o = i.origin.map_or_else(|| soft.aabb().min, |c| Vec3::new(c[0], c[1], c[2]));
            // The infill sheet is |g| <= half the strut in field units: end the rigid network where it meets that.
            (Some(o), (0.5 * i.strut * std::f64::consts::TAU * 1.2 / i.cell).min(1.5))
        }
    };
    if blend.two_sided {
        return add_two_sided(rigid, soft, blend, (o, n, shape, footprint, cell, depth), (phase, end_cut), op_id);
    }
    // The weave reaches back into the rigid solid by half a cell so the two join over some depth.
    let spec = PatchSpec { origin: o, frame: frame(n), shape, cell, depth, reach: (cell * 0.5).max(0.5), phase, end_cut };
    let (patch, voxel) = blend_patch_mesh(&spec, blend.voxel, op_id, blend.follow_surface.then_some(rigid))?;
    let new_rigid = boolean_op(rigid, &patch, BoolOp::Union, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    let gained = vol(&new_rigid) - vol(rigid);
    let new_soft = boolean_op(soft, &patch, BoolOp::Difference, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    let taken = vol(soft) - vol(&new_soft);
    let slab = footprint * depth;
    // A weave that follows a curved surface is cut at the iso-surface of a sampled field, a fraction of a voxel off the mesh.
    let sliver = if blend.follow_surface { 0.02 * voxel * footprint } else { 0.0 };
    // Rooted: the patch has to run into the rigid solid, or the site is not on its surface.
    let inside = vol(&patch) - gained;
    if inside < footprint * spec.reach * 0.3 {
        return Err("blend: the site is not on the rigid solid's surface".into());
    }
    // A solid soft side must fill the whole patch, and the match is tight because any weave that reaches past the soft
    // solid leaves rigid material sticking out of it. An infill soft side is mostly air, so only some soft must be there.
    let filled = if blend.infill.is_some() {
        taken > slab * 0.02 && gained > slab * 0.05
    } else {
        gained - taken <= 0.5 + 1e-5 * slab + sliver && gained >= slab * 0.05
    };
    if !filled {
        return Err("blend: the soft solid does not fill the whole patch (it must be at least `depth` deep and wide here)".into());
    }
    for (name, m) in [("rigid", &new_rigid), ("soft", &new_soft)] {
        if !MeshInvariants::compute(m).is_valid_solid() {
            return Err(format!("blend: the {name} solid is no longer a closed solid after weaving"));
        }
    }
    Ok((new_rigid, new_soft, BlendReport { cell_mm: cell, depth_mm: depth, voxel_mm: voxel, volume_mm3: taken, rigid_share_pct: 100.0 * taken / slab, back_depth_mm: None }))
}

/// One-pass two-sided weave: see [`blend_two_sided_meshes`]. The zone is one partition of space between the two parts,
/// so the total volume must not change and each net must sit entirely inside the solid it replaces material in.
fn add_two_sided(
    rigid: &PolyMesh,
    soft: &PolyMesh,
    blend: &Blend,
    geo: (Vec3, Vec3, PatchShape, f64, f64, f64),
    (phase, end_cut): (Option<Vec3>, f64),
    op_id: u32,
) -> Result<(PolyMesh, PolyMesh, BlendReport), String> {
    let (o, n, shape, footprint, cell, depth) = geo;
    let infill = blend.infill.is_some();
    let back = blend.back_depth.unwrap_or(depth);
    if !(back.is_finite() && back > 0.0) {
        return Err("blend: back_depth must be above zero".into());
    }
    let spec = PatchSpec { origin: o, frame: frame(n), shape, cell, depth, reach: 0.0, phase, end_cut };
    let (rigid_net, soft_net, voxel) = blend_two_sided_meshes(&spec, back, blend.voxel, op_id, blend.follow_surface.then_some(rigid))?;
    let (v_rigid_net, v_soft_net) = (vol(&rigid_net), vol(&soft_net));
    // Soft side: the rigid network replaces soft material.
    let soft_cut = boolean_op(soft, &rigid_net, BoolOp::Difference, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    let taken = vol(soft) - vol(&soft_cut);
    // Rigid side: the soft network replaces rigid material.
    let rigid_cut = boolean_op(rigid, &soft_net, BoolOp::Difference, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    let carved = vol(rigid) - vol(&rigid_cut);
    // A weave that follows a curved surface is cut at the iso-surface of a sampled field, which sits a fraction of a
    // voxel off the mesh facets: allow a sliver that thick over the footprint (6x what the tests see) and no more, so
    // a soft side that is a tenth too shallow still fails.
    let sliver = if blend.follow_surface { 0.02 * voxel * footprint } else { 0.0 };
    let tol = |v: f64| 0.5 + 1e-5 * v + sliver;
    // An infill soft side is mostly air, so the rigid network only has to take some soft out of it (and may reach into air).
    let soft_ok = if infill { taken > footprint * depth * 0.02 && taken <= v_rigid_net + tol(footprint * depth) } else { (taken - v_rigid_net).abs() <= tol(footprint * depth) };
    // With infill the soft network's stitch sheet reaches two voxels into the infill, outside the rigid solid.
    let stitch_allow = if infill { 2.0 * voxel * footprint } else { 0.0 };
    if !soft_ok || carved > v_soft_net + tol(footprint * back) || carved < v_soft_net - tol(footprint * back) - stitch_allow {
        return Err("blend: the weave zone is not all inside the two solids (the soft side must be at least `depth` deep and the rigid side at least `back_depth` deep, over the whole patch)".into());
    }
    let mut new_rigid = boolean_op(&rigid_cut, &rigid_net, BoolOp::Union, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    if infill {
        drop_loose_shells(&mut new_rigid, rigid, 2.0 * voxel * footprint);
    }
    let new_soft = boolean_op(&soft_cut, &soft_net, BoolOp::Union, Some("blend"), op_id).map_err(|e| format!("blend failed: {e}"))?;
    for (name, m) in [("rigid", &new_rigid), ("soft", &new_soft)] {
        if !MeshInvariants::compute(m).is_valid_solid() {
            return Err(format!("blend: the {name} solid is no longer a closed solid after weaving"));
        }
    }
    // The two parts only trade material, so the total cannot change (unless the rigid network fills air in an infill).
    let before = vol(rigid) + vol(soft);
    let after = vol(&new_rigid) + vol(&new_soft);
    if !infill && (after - before).abs() > 1.0 + 1e-5 * before + 2.0 * sliver {
        return Err(format!("blend: the weave changed the total volume ({before:.1} to {after:.1} mm3); try another voxel size or cell"));
    }
    let slab = footprint * depth;
    Ok((new_rigid, new_soft, BlendReport { cell_mm: cell, depth_mm: depth, voxel_mm: voxel, volume_mm3: taken, rigid_share_pct: 100.0 * taken / slab, back_depth_mm: Some(back) }))
}

/// A repeated lock laid out for you, for patches too small or too thin for a woven blend.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "pattern", rename_all = "snake_case", deny_unknown_fields)]
pub enum Pattern {
    /// `nu` by `nv` mushroom posts, `pitch` apart, centred on the site.
    PostsGrid { at: Site, nu: usize, nv: usize, pitch: f64, shaft_radius: f64, head_radius: f64, length: f64, head_length: f64 },
    /// `count` parallel dovetail rails, `pitch` apart across `along`, centred on the site.
    RailsRow { at: Site, along: [f64; 3], count: usize, pitch: f64, neck: f64, head: f64, depth: f64, length: f64 },
}

/// Most anchors one pattern may lay out (each is a boolean on the parts).
const MAX_PATTERN: usize = 64;

impl Pattern {
    /// The individual anchors this pattern stands for.
    pub fn expand(&self) -> Result<Vec<Anchor>, String> {
        let site = match self {
            Pattern::PostsGrid { at, .. } | Pattern::RailsRow { at, .. } => at,
        };
        let n = Vec3::new(site.normal[0], site.normal[1], site.normal[2]);
        if site.point.iter().chain(site.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
            return Err("pattern: the site needs a finite point and a non-zero normal".into());
        }
        let n = n.normalized();
        let o = Vec3::new(site.point[0], site.point[1], site.point[2]);
        let at = |p: Vec3| Site { point: [p.x, p.y, p.z], normal: [n.x, n.y, n.z] };
        let centred = |i: usize, count: usize, pitch: f64| (i as f64 - (count as f64 - 1.0) / 2.0) * pitch;
        match self {
            Pattern::PostsGrid { nu, nv, pitch, shaft_radius, head_radius, length, head_length, .. } => {
                if *nu == 0 || *nv == 0 || nu * nv > MAX_PATTERN || !pos(*pitch) {
                    return Err(format!("posts_grid: nu and nv must be at least 1 with at most {MAX_PATTERN} posts, and pitch above zero"));
                }
                if *pitch < 2.0 * head_radius {
                    return Err("posts_grid: the pitch is smaller than a head; posts would overlap".into());
                }
                let (u, v, _) = frame(n);
                let mut out = Vec::with_capacity(nu * nv);
                for i in 0..*nu {
                    for j in 0..*nv {
                        let p = o + u * centred(i, *nu, *pitch) + v * centred(j, *nv, *pitch);
                        out.push(Anchor::Post { at: at(p), shaft_radius: *shaft_radius, head_radius: *head_radius, length: *length, head_length: *head_length });
                    }
                }
                Ok(out)
            }
            Pattern::RailsRow { along, count, pitch, neck, head, depth, length, .. } => {
                let a = Vec3::new(along[0], along[1], along[2]);
                let w = a - n * a.dot(n);
                if along.iter().any(|c| !c.is_finite()) || w.len() < 1e-6 {
                    return Err("rails_row: `along` must run along the surface".into());
                }
                if *count == 0 || *count > MAX_PATTERN || !pos(*pitch) {
                    return Err(format!("rails_row: count must be 1 to {MAX_PATTERN} and pitch above zero"));
                }
                if *pitch < *head {
                    return Err("rails_row: the pitch is smaller than a rail head; rails would overlap".into());
                }
                let side = n.cross(w.normalized());
                Ok((0..*count)
                    .map(|i| Anchor::Rail { at: at(o + side * centred(i, *count, *pitch)), along: *along, neck: *neck, head: *head, depth: *depth, length: *length })
                    .collect())
            }
        }
    }
}

fn poly_area(o: &[(f64, f64)]) -> f64 {
    let n = o.len();
    (0..n).map(|i| o[i].0 * o[(i + 1) % n].1 - o[(i + 1) % n].0 * o[i].1).sum::<f64>().abs() * 0.5
}

fn pos(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

fn vol(m: &PolyMesh) -> f64 {
    m.signed_volume().abs()
}

/// Removes closed shells of at most `max_vol` that the weave left loose, never going below the original part's shell
/// count and never removing a shell that is the original's own. With an infill the soft fingers stop a voxel under the surface and the stitch sheet
/// cuts through the skin of rigid material above them, which can leave a plate of that skin standing alone.
fn drop_loose_shells(m: &mut PolyMesh, original: &PolyMesh, max_vol: f64) {
    let groups = crate::boolean::connected_face_groups(m);
    let keep = crate::boolean::connected_face_groups(original).len();
    if groups.len() <= keep {
        return;
    }
    // A shell whose vertices are all vertices of the original part is the part's own (a boolean leaves untouched
    // pieces as they were); only shells with a new vertex, made by the weave, can be loose plates.
    let key = |v: Vec3| (v.x.to_bits(), v.y.to_bits(), v.z.to_bits());
    let own: std::collections::HashSet<(u64, u64, u64)> = original.verts.iter().map(|&v| key(v)).collect();
    let is_own = |g: &[usize]| g.iter().all(|&f| m.faces[f].verts.iter().all(|&v| own.contains(&key(m.verts[v]))));
    // Signed volume of one shell from its faces (no copy of the mesh).
    let volume = |g: &[usize]| -> f64 {
        let mut v = 0.0;
        for &fi in g {
            for [a, b, c] in m.triangulate_face(fi) {
                v += m.verts[a].dot(m.verts[b].cross(m.verts[c]));
            }
        }
        v / 6.0
    };
    let mut sized: Vec<(f64, usize)> = groups.iter().enumerate().map(|(i, g)| (volume(g), i)).collect();
    // Smallest first; only closed positive shells can be loose plates (a negative one is a void, not for this to remove).
    sized.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut left = groups.len();
    let mut gone = vec![false; m.faces.len()];
    for &(v, i) in &sized {
        if left <= keep || v <= 0.0 || v > max_vol || is_own(&groups[i]) {
            continue;
        }
        for &f in &groups[i] {
            gone[f] = true;
        }
        left -= 1;
    }
    if left == groups.len() {
        return;
    }
    let mut fi = 0;
    m.faces.retain(|_| {
        fi += 1;
        !gone[fi - 1]
    });
    m.compact_unused_verts();
}

/// Grows `anchor` out of `rigid` into `soft`. The soft solid must be there to receive it (at least the lock's own
/// size deep and wide) and the site must be on the rigid surface; otherwise it is refused.
pub fn add_anchor(rigid: &PolyMesh, soft: &PolyMesh, anchor: &Anchor, op_id: u32) -> Result<(PolyMesh, PolyMesh, AnchorReport), String> {
    let (at, kind) = match anchor {
        Anchor::Post { at, .. } | Anchor::Rail { at, .. } => (at, if matches!(anchor, Anchor::Post { .. }) { "post" } else { "rail" }),
    };
    let n = Vec3::new(at.normal[0], at.normal[1], at.normal[2]);
    if at.point.iter().chain(at.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err(format!("{kind}: the site needs a finite point and a non-zero normal"));
    }
    let o = Vec3::new(at.point[0], at.point[1], at.point[2]);
    let n = n.normalized();

    // `tool` is the lock, rooted a little way into the rigid solid; `outside` is its volume beyond the surface;
    // `root` is a thin slab through the rigid surface under the lock, to prove the site is on it.
    let (tool, outside, root, smallest) = match anchor {
        Anchor::Post { shaft_radius: sr, head_radius: hr, length: l, head_length: hl, .. } => {
            if !(pos(*sr) && pos(*hr) && pos(*l) && pos(*hl)) {
                return Err("post: every dimension must be a positive number".into());
            }
            if hr <= sr {
                return Err("post: the head must be wider than the shaft or it does not lock".into());
            }
            if hl >= l {
                return Err("post: the head must be shorter than the whole post".into());
            }
            let f = frame(n);
            // The shaft stops inside the head so the two prisms overlap with no shared face.
            let shaft = prism(o, f, &disc(0.0, 0.0, *sr), -OVERLAP, l - hl * 0.5, op_id);
            let head = prism(o, f, &disc(0.0, 0.0, *hr), l - hl, *l, op_id);
            let tool = boolean_op(&shaft, &head, BoolOp::Union, Some("anchor"), op_id).map_err(|e| format!("post failed: {e}"))?;
            let outside = poly_area(&disc(0.0, 0.0, *sr)) * (l - hl) + poly_area(&disc(0.0, 0.0, *hr)) * hl;
            let root = prism(o, f, &disc(0.0, 0.0, *sr), -OVERLAP, 0.0, op_id);
            (tool, outside, root, (2.0 * sr).min(hr - sr))
        }
        Anchor::Rail { along, neck, head, depth, length, .. } => {
            if !(pos(*neck) && pos(*head) && pos(*depth) && pos(*length)) || along.iter().any(|c| !c.is_finite()) {
                return Err("rail: every dimension must be a positive number".into());
            }
            if head <= neck {
                return Err("rail: the head must be wider than the neck or it does not lock".into());
            }
            let a = Vec3::new(along[0], along[1], along[2]);
            // Run along the part of `along` that lies in the surface.
            let w = a - n * a.dot(n);
            if w.len() < 1e-6 {
                return Err("rail: it must run along the surface, not along the normal".into());
            }
            let w = w.normalized();
            let u = n.cross(w);
            // Profile in (across, depth into the soft solid): rooted in the rigid solid, narrow at the surface, wide at depth.
            let outline = [(-neck / 2.0, -OVERLAP), (neck / 2.0, -OVERLAP), (neck / 2.0, 0.0), (head / 2.0, *depth), (-head / 2.0, *depth), (-neck / 2.0, 0.0)];
            let f = (u, n, w);
            let tool = prism(o, f, &outline, -length / 2.0, length / 2.0, op_id);
            let outside = (neck + head) / 2.0 * depth * length;
            let root = prism(o, f, &[(-neck / 2.0, -OVERLAP), (neck / 2.0, -OVERLAP), (neck / 2.0, 0.0), (-neck / 2.0, 0.0)], -length / 2.0, length / 2.0, op_id);
            (tool, outside, root, neck.min((head - neck) / 2.0))
        }
    };

    // The site must be on the rigid surface: its root slab has to lie mostly inside the rigid solid.
    let rooted = boolean_op(rigid, &root, BoolOp::Intersect, Some("anchor"), op_id).map(|m| vol(&m)).unwrap_or(0.0);
    if rooted < vol(&root) * 0.5 {
        return Err(format!("{kind}: the site is not on the rigid solid's surface"));
    }
    let new_soft = boolean_op(soft, &tool, BoolOp::Difference, Some("anchor"), op_id).map_err(|e| format!("{kind} failed: {e}"))?;
    let taken = vol(soft) - vol(&new_soft);
    if taken < outside * 0.9 {
        return Err(format!("{kind}: the soft solid is not there to receive it (it needs to fill the lock's whole shape, with material to spare)"));
    }
    let new_rigid = boolean_op(rigid, &tool, BoolOp::Union, Some("anchor"), op_id).map_err(|e| format!("{kind} failed: {e}"))?;
    for (name, m) in [("rigid", &new_rigid), ("soft", &new_soft)] {
        if !MeshInvariants::compute(m).is_valid_solid() {
            return Err(format!("{kind}: the {name} solid is no longer a closed solid after adding it"));
        }
    }
    Ok((new_rigid, new_soft, AnchorReport { kind: kind.into(), volume_mm3: taken, smallest_feature_mm: smallest }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::make_box;

    /// A rigid slab with a soft slab sitting on top of it: rigid z in [-10,0], soft z in [0,10].
    fn pair() -> (PolyMesh, PolyMesh) {
        let mut rigid = make_box(40.0, 40.0, 10.0, 1);
        rigid.translate(Vec3::new(0.0, 0.0, -5.0));
        let mut soft = make_box(40.0, 40.0, 10.0, 2);
        soft.translate(Vec3::new(0.0, 0.0, 5.0));
        (rigid, soft)
    }

    fn top() -> Site {
        Site { point: [0.0, 0.0, 0.0], normal: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn a_mushroom_post_moves_material_from_the_soft_solid_to_the_rigid_one_and_nothing_is_lost() {
        let (r, s) = pair();
        let post = Anchor::Post { at: top(), shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        let (r2, s2, rep) = add_anchor(&r, &s, &post, 3).unwrap();
        let ideal = std::f64::consts::PI * (1.0 * 3.0 + 4.0 * 1.0);
        assert!((rep.volume_mm3 - ideal).abs() / ideal < 0.06, "moved {} vs {ideal}", rep.volume_mm3);
        // What the rigid solid gains is what the soft one loses (the rigid also gains a rooted stub inside itself: none).
        let gain = vol(&r2) - vol(&r);
        assert!((gain - rep.volume_mm3).abs() < 0.5, "gain {gain}");
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 0.5);
        assert!(rep.smallest_feature_mm > 0.9);
    }

    #[test]
    fn a_dovetail_rail_locks_across_the_interface() {
        let (r, s) = pair();
        let rail = Anchor::Rail { at: top(), along: [1.0, 0.0, 0.0], neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        let (r2, s2, rep) = add_anchor(&r, &s, &rail, 3).unwrap();
        let ideal = (2.0 + 4.0) / 2.0 * 3.0 * 20.0;
        assert!((rep.volume_mm3 - ideal).abs() / ideal < 0.05, "moved {}", rep.volume_mm3);
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 0.5);
    }

    #[test]
    fn a_lock_that_does_not_lock_or_has_nowhere_to_go_is_refused() {
        let (r, s) = pair();
        let straight = Anchor::Post { at: top(), shaft_radius: 2.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &straight, 3).unwrap_err().contains("wider"));
        let off = Anchor::Post { at: Site { point: [0.0, 0.0, 5.0], normal: [0.0, 0.0, 1.0] }, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &off, 3).is_err());
        let too_long = Anchor::Post { at: top(), shaft_radius: 1.0, head_radius: 2.0, length: 14.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &too_long, 3).is_err());
        let near_edge = Anchor::Post { at: Site { point: [19.5, 0.0, 0.0], normal: [0.0, 0.0, 1.0] }, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(add_anchor(&r, &s, &near_edge, 3).is_err());
        let up = Anchor::Rail { at: top(), along: [0.0, 0.0, 1.0], neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        assert!(add_anchor(&r, &s, &up, 3).unwrap_err().contains("along the surface"));
    }
    #[test]
    fn a_woven_patch_swaps_material_and_keeps_both_solids_closed() {
        let (r, s) = pair();
        let blend = Blend { at: top(), shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        let start = std::time::Instant::now();
        let (r2, s2, rep) = add_blend(&r, &s, &blend, 3).unwrap();
        assert!(start.elapsed().as_secs_f64() < 20.0, "weave took {:?}", start.elapsed());
        // The weave thins from solid to nothing: about half the patch slab ends up rigid.
        assert!(rep.rigid_share_pct > 25.0 && rep.rigid_share_pct < 75.0, "rigid share {}", rep.rigid_share_pct);
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 1.0);
        assert!(rep.voxel_mm > 0.0);
        // The network's thinned-out tips stay joined to the rigid surface: no rigid lump floats in the soft side.
        assert_eq!(MeshInvariants::compute(&r2).components, MeshInvariants::compute(&r).components, "rigid part gained loose pieces");
        let round = Blend { at: top(), shape: BlendShape::Round, size: None, radius: Some(8.0), cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        assert!(add_blend(&r, &s, &round, 3).is_ok());
    }

    #[test]
    fn a_two_sided_weave_locks_soft_into_the_rigid_side_too_and_conserves_material() {
        let (r, s) = pair();
        let mk = |back: Option<f64>| Blend { at: top(), shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: true, back_depth: back, follow_surface: false };
        let start = std::time::Instant::now();
        let (r2, s2, rep) = add_blend(&r, &s, &mk(None), 3).unwrap();
        assert!(start.elapsed().as_secs_f64() < 30.0, "two-sided weave took {:?}", start.elapsed());
        assert_eq!(rep.back_depth_mm, Some(6.0));
        // Soft now reaches below the old interface and rigid above it: each part is locked into the other.
        assert!(s2.aabb().min.z < -3.0, "soft reaches down to {}", s2.aabb().min.z);
        assert!(r2.aabb().max.z > 3.0, "rigid reaches up to {}", r2.aabb().max.z);
        assert!(MeshInvariants::compute(&r2).is_valid_solid() && MeshInvariants::compute(&s2).is_valid_solid());
        // Material only trades places.
        assert!((vol(&r) + vol(&s) - vol(&r2) - vol(&s2)).abs() < 1.0);
        // The ramp is symmetric: rigid takes about as much of the soft side as soft takes of the rigid side, and the
        // rigid network fades from half at the plane to nothing, so its share of the soft slab is well under half.
        assert!(rep.rigid_share_pct > 10.0 && rep.rigid_share_pct < 40.0, "{}", rep.rigid_share_pct);
        assert!((vol(&r2) - vol(&r)).abs() < 0.1 * vol(&r), "{} vs {}", vol(&r2), vol(&r));
        // A one-sided weave leaves the soft solid flat on its underside.
        let one = Blend { two_sided: false, ..mk(None) };
        let (_, s1, _) = add_blend(&r, &s, &one, 3).unwrap();
        assert!(s1.aabb().min.z > -1e-6);
        // Refused: rigid side too thin for the reach, no depth.
        assert!(add_blend(&r, &s, &mk(Some(14.0)), 3).unwrap_err().contains("not all inside"));
        assert!(add_blend(&r, &s, &mk(Some(-1.0)), 3).is_err());
    }

    #[test]
    fn a_two_sided_weave_can_follow_a_curved_rigid_surface() {
        // A sphere of rigid with the soft part filling the space above it: a flat weave plane cuts air at the corners.
        let rigid = crate::primitives::make_sphere(20.0, 48, 24, 1);
        let mut slab = make_box(40.0, 40.0, 20.0, 2);
        slab.translate(Vec3::new(0.0, 0.0, 20.0));
        let soft = boolean_op(&slab, &rigid, BoolOp::Difference, Some("t"), 9).unwrap();
        assert!(MeshInvariants::compute(&soft).is_valid_solid());
        let site = Site { point: [0.0, 0.0, 20.0], normal: [0.0, 0.0, 1.0] };
        let mk = |follow: bool| Blend { at: site, shape: BlendShape::Rect, size: Some([14.0, 14.0]), radius: None, cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.6, infill: None, two_sided: true, back_depth: Some(6.0), follow_surface: follow };
        assert!(add_blend(&rigid, &soft, &mk(false), 3).unwrap_err().contains("not all inside"));
        let start = std::time::Instant::now();
        let (r2, s2, rep) = add_blend(&rigid, &soft, &mk(true), 3).unwrap();
        assert!(start.elapsed().as_secs_f64() < 30.0, "took {:?}", start.elapsed());
        assert!(MeshInvariants::compute(&r2).is_valid_solid() && MeshInvariants::compute(&s2).is_valid_solid());
        assert!((vol(&rigid) + vol(&soft) - vol(&r2) - vol(&s2)).abs() < 1.0 + 1e-5 * vol(&rigid));
        assert!(rep.rigid_share_pct > 8.0 && rep.rigid_share_pct < 45.0, "{}", rep.rigid_share_pct);
        // Soft reaches into the sphere and rigid out of it at the pole.
        assert!(s2.aabb().min.z < 17.0 && r2.aabb().max.z > 22.0);
        // A one-sided weave follows the curved surface too, so its depth is measured from the sphere and not the plane.
        let one = |follow: bool| Blend { two_sided: false, ..mk(follow) };
        let (r3, s3, rep1) = add_blend(&rigid, &soft, &one(true), 3).unwrap();
        let (_, _, flat) = add_blend(&rigid, &soft, &one(false), 3).unwrap();
        // The flat plane reaches `depth` into the soft dips at the corners of the patch; following counts from the sphere.
        assert!(rep1.volume_mm3 > 0.0 && rep1.volume_mm3 < flat.volume_mm3 * 0.95, "following {} vs flat {}", rep1.volume_mm3, flat.volume_mm3);
        assert!(MeshInvariants::compute(&r3).is_valid_solid() && MeshInvariants::compute(&s3).is_valid_solid());
        assert!((vol(&rigid) + vol(&soft) - vol(&r3) - vol(&s3)).abs() < 1.0 + 1e-5 * vol(&rigid));
        assert!(r3.aabb().max.z > 22.0, "rigid reaches {}", r3.aabb().max.z);
    }

    #[test]
    fn following_a_surface_refuses_thin_rigid_shallow_soft_and_bad_voxels_and_handles_round_tilted_patches() {
        let sphere = crate::primitives::make_sphere(20.0, 48, 24, 1);
        let mut slab = make_box(40.0, 40.0, 20.0, 2);
        slab.translate(Vec3::new(0.0, 0.0, 20.0));
        let soft = boolean_op(&slab, &sphere, BoolOp::Difference, Some("t"), 9).unwrap();
        let site = Site { point: [0.0, 0.0, 20.0], normal: [0.0, 0.0, 1.0] };
        let mk = |shape: BlendShape, depth: f64, back: f64, voxel: f64| Blend {
            at: site,
            shape,
            size: Some([14.0, 14.0]),
            radius: Some(7.0),
            cell: 6.0,
            depth: Some(depth),
            depth_ratio: None,
            voxel,
            infill: None,
            two_sided: true,
            back_depth: Some(back),
            follow_surface: true,
        };
        // Round patch, and a rigid reach (4) different from the soft one (6).
        let (r2, s2, rep) = add_blend(&sphere, &soft, &mk(BlendShape::Round, 6.0, 6.0, 0.6), 3).unwrap();
        assert!(MeshInvariants::compute(&r2).is_valid_solid() && MeshInvariants::compute(&s2).is_valid_solid());
        assert!(rep.volume_mm3 > 0.0);
        // Soft side only 3 mm deep at the pole where 6 are asked for (cap at z = 23): refused.
        let mut shallow_slab = make_box(40.0, 40.0, 23.0, 2);
        shallow_slab.translate(Vec3::new(0.0, 0.0, 11.5));
        let shallow = boolean_op(&shallow_slab, &sphere, BoolOp::Difference, Some("t"), 9).unwrap();
        assert!(add_blend(&sphere, &shallow, &mk(BlendShape::Rect, 6.0, 6.0, 0.6), 3).is_err());
        // A rigid plate under 2x the back reach (7 mm vs 12) is refused; with follow the far face must not read as depth.
        let mut plate = make_box(40.0, 40.0, 7.0, 1);
        plate.translate(Vec3::new(0.0, 0.0, -3.5));
        let mut cap = make_box(40.0, 40.0, 12.0, 2);
        cap.translate(Vec3::new(0.0, 0.0, 6.0));
        let flat_site = Site { point: [0.0, 0.0, 0.0], normal: [0.0, 0.0, 1.0] };
        let thin = Blend { at: flat_site, ..mk(BlendShape::Rect, 6.0, 6.0, 0.6) };
        let err = add_blend(&plate, &cap, &thin, 3).unwrap_err();
        assert!(err.contains("twice"), "{err}");
        // Bad voxel sizes: too coarse for the cell, not a number, negative.
        assert!(add_blend(&sphere, &soft, &mk(BlendShape::Rect, 6.0, 6.0, 3.0), 3).unwrap_err().contains("too coarse"));
        assert!(add_blend(&sphere, &soft, &mk(BlendShape::Rect, 6.0, 6.0, f64::NAN), 3).is_err());
        assert!(add_blend(&sphere, &soft, &mk(BlendShape::Rect, 6.0, 6.0, -1.0), 3).is_err());
        // A tilted site: 45 degrees round the sphere, soft all round it in a hollow box.
        let hollow = boolean_op(&make_box(60.0, 60.0, 60.0, 2), &sphere, BoolOp::Difference, Some("t"), 9).unwrap();
        let c = 20.0 / 2f64.sqrt();
        let tilt = Blend { at: Site { point: [c, 0.0, c], normal: [1.0, 0.0, 1.0] }, ..mk(BlendShape::Rect, 6.0, 6.0, 0.6) };
        let (r3, s3, _) = add_blend(&sphere, &hollow, &tilt, 3).unwrap();
        assert!(MeshInvariants::compute(&r3).is_valid_solid() && MeshInvariants::compute(&s3).is_valid_solid());
    }

    #[test]
    fn a_woven_patch_is_refused_off_the_surface_or_where_the_soft_solid_is_too_thin() {
        let (r, s) = pair();
        let off = Blend { at: Site { point: [0.0, 0.0, 5.0], normal: [0.0, 0.0, 1.0] }, shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        assert!(add_blend(&r, &s, &off, 3).is_err());
        let deep = Blend { at: top(), shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(14.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        assert!(add_blend(&r, &s, &deep, 3).unwrap_err().contains("does not fill"));
        let wide = Blend { at: Site { point: [18.0, 0.0, 0.0], normal: [0.0, 0.0, 1.0] }, shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(6.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        assert!(add_blend(&r, &s, &wide, 3).is_err());
        let thin = Blend { at: top(), shape: BlendShape::Rect, size: Some([20.0, 20.0]), radius: None, cell: 6.0, depth: Some(3.0), depth_ratio: None, voxel: 0.5, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        assert!(add_blend(&r, &s, &thin, 3).is_err());
    }
    #[test]
    fn patterns_lay_out_posts_and_rails_and_reject_overlaps() {
        let grid = Pattern::PostsGrid { at: top(), nu: 3, nv: 2, pitch: 6.0, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        let posts = grid.expand().unwrap();
        assert_eq!(posts.len(), 6);
        let (r, s) = pair();
        let (mut rr, mut ss) = (r.clone(), s.clone());
        for a in &posts {
            let (r2, s2, _) = add_anchor(&rr, &ss, a, 3).unwrap();
            (rr, ss) = (r2, s2);
        }
        assert!((vol(&r) + vol(&s) - vol(&rr) - vol(&ss)).abs() < 1.0);
        let rows = Pattern::RailsRow { at: top(), along: [1.0, 0.0, 0.0], count: 3, pitch: 8.0, neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        assert_eq!(rows.expand().unwrap().len(), 3);
        let tight = Pattern::PostsGrid { at: top(), nu: 2, nv: 2, pitch: 3.0, shaft_radius: 1.0, head_radius: 2.0, length: 4.0, head_length: 1.0 };
        assert!(tight.expand().is_err());
        let up = Pattern::RailsRow { at: top(), along: [0.0, 0.0, 1.0], count: 2, pitch: 8.0, neck: 2.0, head: 4.0, depth: 3.0, length: 20.0 };
        assert!(up.expand().is_err());
    }
    #[test]
    fn the_anchor_gets_deeper_as_the_patch_gets_bigger() {
        let (r, s) = pair();
        let mk = |w: f64| Blend { at: top(), shape: BlendShape::Rect, size: Some([w, w]), radius: None, cell: 6.0, depth: None, depth_ratio: None, voxel: 0.8, infill: None, two_sided: false, back_depth: None, follow_surface: false };
        let small = add_blend(&r, &s, &mk(16.0), 3).unwrap().2;
        let big = add_blend(&r, &s, &mk(24.0), 3).unwrap().2;
        assert!((small.depth_mm - 6.4).abs() < 1e-9 && (big.depth_mm - 9.6).abs() < 1e-9, "{} {}", small.depth_mm, big.depth_mm);
        // Too big a patch wants more depth than the soft side has, and is refused rather than cut short.
        assert!(add_blend(&r, &s, &mk(30.0), 3).is_err());
        // A tiny patch never goes under one cell.
        let tiny = Blend { size: Some([8.0, 8.0]), ..mk(8.0) };
        assert!((add_blend(&r, &s, &tiny, 3).unwrap().2.depth_mm - 6.0).abs() < 1e-9);
    }

    #[test]
    fn the_weave_runs_into_the_soft_parts_infill_and_the_bone_stays_one_piece() {
        use crate::sdf::{graded_lattice_mesh, LatticeKind, LatticeSpec};
        let mut rigid = make_box(40.0, 40.0, 10.0, 1);
        rigid.translate(Vec3::new(0.0, 0.0, -5.0));
        let mut muscle = make_box(40.0, 40.0, 24.0, 2);
        muscle.translate(Vec3::new(0.0, 0.0, 12.0));
        let origin = muscle.aabb().min;
        // Muscle infill: gyroid sheet, thick at the bone end and thinning away from it.
        let infill = graded_lattice_mesh(&muscle, &LatticeSpec { cell: 6.0, strut: 2.0, shell: 1.0, kind: LatticeKind::Gyroid }, 2, 1.0, 0.5, false, 3).unwrap();
        // Pieces counts closed shells, so it includes the sealed voids the thick infill leaves.
        let before = MeshInvariants::compute(&infill).components;
        let blend = Blend {
            at: top(),
            shape: BlendShape::Rect,
            size: Some([20.0, 20.0]),
            radius: None,
            cell: 6.0,
            depth: Some(10.0),
            depth_ratio: None,
            voxel: 0.5,
            infill: Some(InfillMatch { cell: 6.0, strut: 2.0, origin: Some([origin.x, origin.y, origin.z]) }),
            two_sided: false,
            follow_surface: false,
            back_depth: None,
        };
        let (r2, s2, rep) = add_blend(&rigid, &infill, &blend, 4).unwrap();
        assert!(rep.volume_mm3 > 0.0);
        assert!(vol(&r2) > vol(&rigid) && vol(&s2) < vol(&infill));
        // The bone with its weave is one piece, so nothing rigid floats free. The muscle gains separate soft pieces near
        // the bone, where the weave leaves islands of soft entombed in the rigid network (they are supported on every
        // side), but it keeps most of its material.
        let (rc, sc) = (MeshInvariants::compute(&r2).components, MeshInvariants::compute(&s2).components);
        assert_eq!(rc, 1, "bone has {rc} pieces");
        assert!(sc >= before, "muscle {sc} pieces vs {before} for the infill alone");
        assert!(vol(&s2) > 0.8 * vol(&infill));
    }

    #[test]
    fn a_two_sided_weave_runs_into_infill_and_the_soft_fingers_join_the_infill() {
        use crate::sdf::{graded_lattice_mesh, LatticeKind, LatticeSpec};
        let mut rigid = make_box(40.0, 40.0, 10.0, 1);
        rigid.translate(Vec3::new(0.0, 0.0, -5.0));
        let mut muscle = make_box(40.0, 40.0, 24.0, 2);
        muscle.translate(Vec3::new(0.0, 0.0, 12.0));
        let origin = muscle.aabb().min;
        let infill = graded_lattice_mesh(&muscle, &LatticeSpec { cell: 6.0, strut: 2.0, shell: 1.0, kind: LatticeKind::Gyroid }, 2, 1.0, 0.5, false, 3).unwrap();
        let before = MeshInvariants::compute(&infill).components;
        let mk = |two: bool| Blend {
            at: top(),
            shape: BlendShape::Rect,
            size: Some([20.0, 20.0]),
            radius: None,
            cell: 6.0,
            depth: Some(10.0),
            depth_ratio: None,
            voxel: 0.5,
            infill: Some(InfillMatch { cell: 6.0, strut: 2.0, origin: Some([origin.x, origin.y, origin.z]) }),
            two_sided: two,
            follow_surface: false,
            back_depth: Some(6.0),
        };
        let (r1, s1, _) = add_blend(&rigid, &infill, &mk(false), 4).unwrap();
        let (r2, s2, rep) = add_blend(&rigid, &infill, &mk(true), 4).unwrap();
        assert_eq!(rep.back_depth_mm, Some(6.0));
        // Soft fingers go into the bone: it loses material that the one-sided weave leaves alone, and the soft part gains it.
        assert!(vol(&r2) < vol(&r1) - 10.0, "bone {} vs {}", vol(&r2), vol(&r1));
        assert!(vol(&s2) > vol(&s1) + 10.0, "muscle {} vs {}", vol(&s2), vol(&s1));
        // The soft fingers are unioned into the infill, so the muscle gains no pieces over the one-sided weave, and the
        // fingertips that thin out inside the bone are not left as sealed pockets: the bone stays one shell.
        let (rc, sc) = (MeshInvariants::compute(&r2).components, MeshInvariants::compute(&s2).components);
        let sc1 = MeshInvariants::compute(&s1).components;
        assert_eq!(rc, 1, "bone has {rc} shells");
        assert!(sc <= sc1, "muscle {sc} pieces vs {sc1} one-sided and {before} for the infill alone");
    }
}
