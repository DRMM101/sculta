// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Multi-material print plan for a scene whose parts are each made of one material: which materials are present in
// every layer, the swap schedule and what it costs in purge and time, enclosed voids that need a drain hole (with a
// suggested site), and soft walls thin enough to tear.

use serde::{Deserialize, Serialize};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;

use crate::bvh::TriBvh;
use crate::profiles::{MaterialProfile, PrinterProfile, Tech};

/// Layers the plan will cover.
const MAX_LAYERS: usize = 50_000;
/// Materials the layer bitmask holds.
const MAX_MATERIALS: usize = 32;
/// A layer holds a material when its middle section is over this, mm^2 (below it is numerical dust).
const MIN_SECTION_MM2: f64 = 1e-3;
/// Soft materials with no stated limit are flagged below this wall, mm.
const DEFAULT_TEAR_WALL_MM: f64 = 0.8;

fn zero() -> f64 {
    0.0
}
fn yes() -> bool {
    true
}
fn two() -> u32 {
    2
}
fn fifth() -> f64 {
    0.2
}
fn sixty() -> f64 {
    60.0
}
fn four() -> f64 {
    4.0
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlanMaterial {
    pub name: String,
    /// Scene parts made of this material.
    pub parts: Vec<String>,
    /// A soft material is checked for walls thin enough to tear.
    #[serde(default)]
    pub soft: bool,
    /// Thinnest wall this material holds, mm (default 0.8 for a soft material).
    #[serde(default)]
    pub tear_min_wall_mm: Option<f64>,
    /// Volumetric flow this material can be pushed at, mm^3/s (a soft filament is much slower than the profile's).
    #[serde(default)]
    pub max_flow_mm3_s: Option<f64>,
    /// Print speed for this material, mm/s (the plan's `speed_mm_s` when left out).
    #[serde(default)]
    pub speed_mm_s: Option<f64>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlanPause {
    /// Pause after this many layers have printed. Give this or `at_z_mm`.
    #[serde(default)]
    pub after_layer: Option<u32>,
    /// Pause once the print reaches this model height, mm (a pocket's `insertion.pause_z_mm`): the plan finds the layer
    /// from its own layer heights and zones, so the pause stays right when the layer height changes.
    #[serde(default)]
    pub at_z_mm: Option<f64>,
    #[serde(default)]
    pub note: String,
}

/// A band of the part printed at its own layer height, for example the thick layers through a woven interface so
/// fewer material swaps are needed there. Heights are model z in mm; zones may not overlap.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LayerZone {
    pub z_from: f64,
    pub z_to: f64,
    pub layer_height: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PlanSpec {
    pub materials: Vec<PlanMaterial>,
    /// A scene manifest file: material `parts` and `unprinted` may then select by `#tag`.
    #[serde(default)]
    pub manifest: Option<String>,
    /// Layer height, mm; the printer's default when left out.
    #[serde(default)]
    pub layer_height: Option<f64>,
    /// Bands printed at a different layer height from `layer_height`.
    #[serde(default)]
    pub layer_zones: Vec<LayerZone>,
    /// Decide which materials are in a layer from a slice through the middle of it (the default). Off, a layer counts a
    /// part as soon as any face of it reaches into the layer, which finds every sliver but counts a swap for each.
    #[serde(default = "yes")]
    pub slice: bool,
    #[serde(default)]
    pub pauses: Vec<PlanPause>,
    /// Scene parts that are not printed (a servo or a wire modelled as a part, dropped in at a pause): left out of the
    /// layers, swaps and volumes, and not required to have a material.
    #[serde(default)]
    pub unprinted: Vec<String>,
    /// Override the printer's purge per swap, mm^3.
    #[serde(default)]
    pub purge_mm3_per_swap: Option<f64>,
    /// Override the printer's time per swap, s.
    #[serde(default)]
    pub swap_time_s: Option<f64>,
    /// Voxel size for the thin-wall check, mm; 0 picks one.
    #[serde(default = "zero")]
    pub thickness_voxel: f64,
    /// Perimeter loops laid on every section, for the print-time estimate.
    #[serde(default = "two")]
    pub walls: u32,
    /// Fraction of the interior (inside the walls) that is filled, for the estimate; modelled lattices are already in
    /// the geometry, so this is for solid interiors only.
    #[serde(default = "fifth")]
    pub infill_fraction: f64,
    /// Default print speed, mm/s.
    #[serde(default = "sixty")]
    pub speed_mm_s: f64,
    /// Time added to each layer for travel, retraction and the layer change, s.
    #[serde(default = "four")]
    pub layer_overhead_s: f64,
    /// Other base layer heights to try (at most `MAX_WHAT_IF`): each is planned again with the same zones and the
    /// swap count, purge and time reported beside the real plan.
    #[serde(default)]
    pub what_if_layer_heights: Vec<f64>,
    /// Internal: a what-if run skips the void and tear checks, which do not depend on the layer height.
    #[serde(skip)]
    quick: bool,
}

/// Layer heights a plan will try as what-ifs.
const MAX_WHAT_IF: usize = 6;
/// Hotspots listed in the report.
const LIST_HOTSPOTS: usize = 20;

#[derive(Debug, Serialize)]
pub struct MaterialUse {
    pub name: String,
    pub parts: Vec<String>,
    pub first_layer: usize,
    pub last_layer: usize,
    pub layers_present: usize,
    /// Volume of the material as sliced, mm^3 (only when the plan slices).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sliced_volume_mm3: Option<f64>,
    /// Largest cross-section in any layer, mm^2 (only when the plan slices).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_area_mm2: Option<f64>,
    /// Plastic laid down, mm^3: walls plus the filled share of the interior (only when the time model runs).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub deposit_mm3: Option<f64>,
    /// Time spent extruding this material, min.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub extrude_time_min: Option<f64>,
}

#[derive(Debug, Serialize)]
pub struct Swap {
    pub layer: usize,
    pub z_mm: f64,
    pub from: String,
    pub to: String,
}

/// A run of consecutive layers that each hold more than one material: where the swaps pile up.
#[derive(Debug, Serialize)]
pub struct Hotspot {
    pub first_layer: usize,
    pub last_layer: usize,
    pub z_from_mm: f64,
    pub z_to_mm: f64,
    pub swaps: usize,
    pub materials: Vec<String>,
}

/// The plan as it would come out at another base layer height.
#[derive(Debug, Serialize)]
pub struct WhatIf {
    pub layer_height_mm: f64,
    pub layers: usize,
    pub mixed_layers: usize,
    pub swap_count: usize,
    pub purge_volume_mm3: f64,
    pub swap_time_min: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub print_time_min: Option<f64>,
}

#[derive(Debug, Serialize)]
pub struct PlannedPause {
    pub after_layer: u32,
    pub z_mm: f64,
    pub note: String,
}

#[derive(Debug, Serialize)]
pub struct DrainSite {
    /// A point on the outside of the part below the void, and the outward normal there: use as a `hole` site.
    pub point: [f64; 3],
    pub normal: [f64; 3],
    /// Depth a `hole` needs to break into the void, mm.
    pub depth_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct Void {
    pub part: String,
    pub volume_mm3: f64,
    pub centre: [f64; 3],
    /// The part that fills it, when another part sits inside (then it is not a problem).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub filled_by: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drain: Option<DrainSite>,
}

#[derive(Debug, Serialize)]
pub struct ThinSoft {
    pub part: String,
    pub material: String,
    pub min_wall_mm: f64,
    pub tear_limit_mm: f64,
    pub faces_below: usize,
}

#[derive(Debug, Serialize)]
pub struct PlanReport {
    /// The base layer height (zones aside).
    pub layer_height_mm: f64,
    /// The zones with their own layer height, echoed from the spec.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub layer_zones: Vec<LayerZone>,
    pub layers: usize,
    /// True when layers were decided from slices through their middles.
    pub sliced: bool,
    /// Materials in the order they are first printed.
    pub material_order: Vec<String>,
    pub materials: Vec<MaterialUse>,
    /// Layers holding more than one material.
    pub mixed_layers: usize,
    /// The worst runs of mixed layers, most swaps first.
    pub hotspots: Vec<Hotspot>,
    /// The plan at the layer heights asked for in `what_if_layer_heights`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub what_if: Vec<WhatIf>,
    pub swap_count: usize,
    /// The first swaps in print order (the rest are counted, not listed).
    pub swaps: Vec<Swap>,
    pub purge_mm3_per_swap: f64,
    pub purge_volume_mm3: f64,
    pub purge_mass_g: f64,
    pub swap_time_min: f64,
    /// Estimated print time, min: extrusion, per-layer overhead and swaps (not pauses, heating or supports). Only when
    /// the plan slices and the printer extrudes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub print_time_min: Option<f64>,
    /// Total plastic laid down, mm^3, and with purge added.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub deposit_mm3: Option<f64>,
    pub pauses: Vec<PlannedPause>,
    pub voids: Vec<Void>,
    pub thin_soft: Vec<ThinSoft>,
    pub warnings: Vec<String>,
}

/// Swaps listed in the report before it just counts.
const LIST_SWAPS: usize = 200;

fn tri_volume(m: &PolyMesh, ia: usize, ib: usize, ic: usize) -> f64 {
    m.verts[ia].dot(m.verts[ib].cross(m.verts[ic])) / 6.0
}

/// Closed shells of a mesh (faces joined through shared vertices) as `(signed volume, face indices)`.
/// An outer surface is positive; a void inside the material is a negative shell.
fn shells(m: &PolyMesh) -> Vec<(f64, Vec<usize>)> {
    let n = m.verts.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for f in &m.faces {
        let first = f.verts[0];
        for &v in &f.verts[1..] {
            let (a, b) = (find(&mut parent, first), find(&mut parent, v));
            if a != b {
                parent[a] = b;
            }
        }
    }
    let mut by_root: std::collections::BTreeMap<usize, (f64, Vec<usize>)> = std::collections::BTreeMap::new();
    for (fi, f) in m.faces.iter().enumerate() {
        let root = find(&mut parent, f.verts[0]);
        let e = by_root.entry(root).or_insert((0.0, Vec::new()));
        for [a, b, c] in m.triangulate_face(fi) {
            e.0 += tri_volume(m, a, b, c);
        }
        e.1.push(fi);
    }
    by_root.into_values().collect()
}

/// Whether `p` lies inside the solid `bvh` was built from (ray crossings, odd = inside).
/// Cross-section area of a closed mesh in the middle plane of each layer, mm^2 (holes count negative). Each triangle
/// that the plane crosses gives one directed segment with the solid on its left, and the area is half the sum of
/// their cross products with the origin (the shoelace formula over every loop at once), so no loops are assembled.
/// A vertex exactly on the plane counts as above it, so two triangles sharing it agree.
fn section_areas(m: &PolyMesh, layers: usize, mid: &dyn Fn(usize) -> f64, layer_of: &dyn Fn(f64) -> usize) -> (Vec<f64>, Vec<f64>) {
    let mut area = vec![0.0f64; layers];
    let mut perim = vec![0.0f64; layers];
    // A mesh wound inwards would read as all holes.
    let sign = if m.signed_volume() < 0.0 { -1.0 } else { 1.0 };
    for fi in 0..m.faces.len() {
        for [ia, ib, ic] in m.triangulate_face(fi) {
            let (a, b, c) = (m.verts[ia], m.verts[ib], m.verts[ic]);
            let (lo, hi) = (a.z.min(b.z).min(c.z), a.z.max(b.z).max(c.z));
            if hi <= lo {
                continue;
            }
            let n = (b - a).cross(c - a);
            let dir = (-n.y, n.x);
            if dir.0 == 0.0 && dir.1 == 0.0 {
                continue;
            }
            for (l, (slot, per)) in area.iter_mut().zip(perim.iter_mut()).enumerate().take(layer_of(hi) + 1).skip(layer_of(lo)) {
                let h = mid(l);
                if h < lo || h >= hi {
                    continue;
                }
                let (mut hit, mut k) = ([(0.0, 0.0); 2], 0);
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    if (u.z >= h) != (v.z >= h) && k < 2 {
                        let t = (h - u.z) / (v.z - u.z);
                        hit[k] = (u.x + (v.x - u.x) * t, u.y + (v.y - u.y) * t);
                        k += 1;
                    }
                }
                if k == 2 {
                    let (mut p, mut q) = (hit[0], hit[1]);
                    if (q.0 - p.0) * dir.0 + (q.1 - p.1) * dir.1 < 0.0 {
                        std::mem::swap(&mut p, &mut q);
                    }
                    *slot += 0.5 * sign * (p.0 * q.1 - q.0 * p.1);
                    *per += (q.0 - p.0).hypot(q.1 - p.1);
                }
            }
        }
    }
    (area, perim)
}

fn inside(bvh: &TriBvh, p: Vec3) -> bool {
    // A skew direction so the ray does not run along a mesh edge or face.
    let d = Vec3::new(0.577_350_3, 0.577_350_1, 0.577_349_9).normalized();
    let (mut o, mut crossings) = (p, 0usize);
    for _ in 0..10_000 {
        match bvh.raycast_min_t(o, d, 1e-7, None) {
            Some(h) => {
                crossings += 1;
                o = h.point + d * 1e-6;
            }
            None => break,
        }
    }
    crossings % 2 == 1
}

impl crate::LoadedInput {
    /// Plans the print of a scene (mm input) whose parts are each one material.
    pub fn print_plan(&self, printer: &PrinterProfile, material: &MaterialProfile, spec: &PlanSpec) -> Result<PlanReport, String> {
        if spec.materials.is_empty() || spec.materials.len() > MAX_MATERIALS {
            return Err(format!("plan: list between 1 and {MAX_MATERIALS} materials"));
        }
        if spec.what_if_layer_heights.len() > MAX_WHAT_IF {
            return Err(format!("plan: try at most {MAX_WHAT_IF} what-if layer heights"));
        }
        if spec.what_if_layer_heights.iter().any(|h| !(h.is_finite() && *h > 0.0)) {
            return Err("plan: a what-if layer height must be above zero".into());
        }
        let lh = spec.layer_height.unwrap_or(printer.default_layer_height_mm);
        if !(lh.is_finite() && lh > 0.0) {
            return Err("plan: layer height must be above zero".into());
        }
        let all_parts = crate::harness::part_names(self);
        let tags = crate::harness::manifest_tags(spec.manifest.as_deref())?;
        let unprinted = crate::harness::expand_selectors(&spec.unprinted, &all_parts, &tags, "plan unprinted")?;
        let scene_parts: Vec<String> = all_parts.iter().filter(|p| !unprinted.contains(p)).cloned().collect();
        if scene_parts.is_empty() {
            return Err("plan: every part is marked unprinted".into());
        }
        let mut mat_of: std::collections::BTreeMap<&str, usize> = std::collections::BTreeMap::new();
        let expanded: Vec<Vec<String>> = spec.materials.iter().map(|m| crate::harness::expand_selectors(&m.parts, &all_parts, &tags, &format!("plan material '{}'", m.name))).collect::<Result<_, _>>()?;
        for (mi, (m, parts)) in spec.materials.iter().zip(&expanded).enumerate() {
            for p in parts {
                if unprinted.contains(p) {
                    return Err(format!("plan: part '{p}' is both unprinted and listed under material '{}'", m.name));
                }
                if mat_of.insert(p.as_str(), mi).is_some() {
                    return Err(format!("plan: part '{p}' is listed under two materials"));
                }
            }
        }
        if let Some(p) = scene_parts.iter().find(|p| !mat_of.contains_key(p.as_str())) {
            return Err(format!("plan: part '{p}' has no material; list it under one"));
        }
        let names: Vec<String> = spec.materials.iter().map(|m| m.name.clone()).collect();
        let meshes: Vec<(String, usize, PolyMesh)> = scene_parts.iter().map(|p| Ok((p.clone(), mat_of[p.as_str()], self.pick_part(Some(p))?))).collect::<Result<_, String>>()?;
        let mut warnings = Vec::new();

        // Layers and which materials are in each one.
        let (mut z0, mut z1) = (f64::INFINITY, f64::NEG_INFINITY);
        for (_, _, m) in &meshes {
            for v in &m.verts {
                z0 = z0.min(v.z);
                z1 = z1.max(v.z);
            }
        }
        if !(z0.is_finite() && z1 > z0) {
            return Err("plan: the parts have no height".into());
        }
        let mut zones = spec.layer_zones.clone();
        for z in &zones {
            if !(z.z_from.is_finite() && z.z_to.is_finite() && z.z_to > z.z_from && z.layer_height.is_finite() && z.layer_height > 0.0) {
                return Err("plan: a layer zone needs z_to above z_from and a layer height above zero".into());
            }
        }
        zones.sort_by(|a, b| a.z_from.total_cmp(&b.z_from));
        if zones.windows(2).any(|w| w[1].z_from < w[0].z_to) {
            return Err("plan: layer zones must not overlap".into());
        }
        let mut layers = ((z1 - z0) / lh).ceil() as usize;
        let mut eff = lh;
        // With zones the layer starts are listed; without, they are z0 + l * eff as before.
        let mut bounds: Option<Vec<f64>> = None;
        if !zones.is_empty() {
            let mut b = vec![z0];
            let mut z = z0;
            while z < z1 - 1e-9 {
                let h = zones.iter().find(|zn| z >= zn.z_from - 1e-9 && z < zn.z_to - 1e-9).map_or(lh, |zn| zn.layer_height);
                z += h;
                b.push(z);
                if b.len() > MAX_LAYERS + 1 {
                    return Err(format!("plan: more than {MAX_LAYERS} layers; use thicker layers"));
                }
            }
            layers = b.len() - 1;
            bounds = Some(b);
        } else if layers > MAX_LAYERS {
            layers = MAX_LAYERS;
            eff = (z1 - z0) / MAX_LAYERS as f64;
            warnings.push(format!("{} layers is more than the plan covers; it is computed at {eff:.3} mm layers", ((z1 - z0) / lh).ceil() as usize));
        }
        let layers = layers.max(1);
        // Layer holding height `z` (a layer owns its bottom plane).
        let layer_of = |z: f64| -> usize {
            match &bounds {
                Some(b) => b.partition_point(|&s| s <= z + 1e-12).saturating_sub(1).min(layers - 1),
                None => (((z - z0) / eff).floor().max(0.0) as usize).min(layers - 1),
            }
        };
        let mut diff = vec![vec![0i32; layers + 1]; spec.materials.len()];
        let layer_start = |l: usize| bounds.as_ref().map_or_else(|| z0 + l as f64 * eff, |b| b[l.min(b.len() - 1)]);
        let mid = |l: usize| 0.5 * (layer_start(l) + layer_start(l + 1).min(z1.max(layer_start(l))));
        // Cross-section of each material in each layer, from the middle plane.
        let mut sect: Vec<Vec<f64>> = vec![vec![0.0; layers]; spec.materials.len()];
        let mut perim: Vec<Vec<f64>> = vec![vec![0.0; layers]; spec.materials.len()];
        // Faces reaching into a layer: for every part when not slicing, and for a part the slice loses altogether.
        let by_faces = |diff: &mut Vec<Vec<i32>>, m: &PolyMesh, mi: usize| {
            for fi in 0..m.faces.len() {
                let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                for &v in &m.faces[fi].verts {
                    lo = lo.min(m.verts[v].z);
                    hi = hi.max(m.verts[v].z);
                }
                let (l0, l1) = (layer_of(lo), layer_of(hi));
                diff[mi][l0] += 1;
                diff[mi][l1 + 1] -= 1;
            }
        };
        for (pname, mi, m) in &meshes {
            if !spec.slice {
                by_faces(&mut diff, m, *mi);
                continue;
            }
            let (a, pm) = section_areas(m, layers, &mid, &layer_of);
            let mut any = false;
            for (l, v) in a.iter().enumerate() {
                sect[*mi][l] += v;
                perim[*mi][l] += pm[l];
                if *v > MIN_SECTION_MM2 {
                    diff[*mi][l] += 1;
                    diff[*mi][l + 1] -= 1;
                    any = true;
                }
            }
            if !any {
                // Thinner than a layer everywhere: the slice never meets it, but a printer may still lay it down.
                warnings.push(format!("part '{pname}' is thinner than a layer everywhere, so no layer's middle meets it; it is counted in every layer it reaches into, and may not print as drawn"));
                by_faces(&mut diff, m, *mi);
            }
        }
        let mut present = vec![0u32; layers];
        let mut uses: Vec<(usize, usize, usize)> = vec![(usize::MAX, 0, 0); spec.materials.len()];
        for (mi, d) in diff.iter().enumerate() {
            let mut run = 0;
            for (l, slot) in present.iter_mut().enumerate() {
                run += d[l];
                if run > 0 {
                    *slot |= 1 << mi;
                    uses[mi].0 = uses[mi].0.min(l);
                    uses[mi].1 = l;
                    uses[mi].2 += 1;
                }
            }
        }

        // Swap schedule: in each layer start on the loaded material if it is there, and end on one the next layer needs.
        let mut swaps_all: Vec<(usize, usize, usize)> = Vec::new();
        let mut cur: Option<usize> = None;
        let mut order_seen: Vec<usize> = Vec::new();
        for l in 0..layers {
            let set = present[l];
            if set == 0 {
                continue;
            }
            let members: Vec<usize> = (0..spec.materials.len()).filter(|m| set & (1 << m) != 0).collect();
            for &m in &members {
                if !order_seen.contains(&m) {
                    order_seen.push(m);
                }
            }
            let next = present[l + 1..].iter().copied().find(|&s| s != 0).unwrap_or(0);
            let mut seq: Vec<usize> = Vec::new();
            if let Some(c) = cur.filter(|c| members.contains(c)) {
                seq.push(c);
            }
            let mut rest: Vec<usize> = members.iter().copied().filter(|m| !seq.contains(m)).collect();
            // The last one printed is whichever the next layer needs, so it does not have to be swapped back.
            rest.sort_by_key(|m| u8::from(next & (1 << m) == 0));
            rest.reverse();
            seq.extend(rest);
            for &m in &seq {
                if let Some(c) = cur {
                    if c != m {
                        swaps_all.push((l, c, m));
                    }
                }
                cur = Some(m);
            }
        }
        let swap_count = swaps_all.len();
        let layer_z = layer_start;
        // Runs of layers that hold more than one material.
        let mut hotspots: Vec<Hotspot> = Vec::new();
        let mut mixed_layers = 0;
        let mut l = 0;
        while l < layers {
            if present[l].count_ones() < 2 {
                l += 1;
                continue;
            }
            let first = l;
            let mut mask = 0u32;
            while l < layers && present[l].count_ones() >= 2 {
                mask |= present[l];
                mixed_layers += 1;
                l += 1;
            }
            let last = l - 1;
            hotspots.push(Hotspot {
                first_layer: first,
                last_layer: last,
                z_from_mm: layer_z(first),
                z_to_mm: layer_z(last + 1),
                swaps: swaps_all.iter().filter(|s| s.0 >= first && s.0 <= last).count(),
                materials: (0..spec.materials.len()).filter(|m| mask & (1 << m) != 0).map(|m| names[m].clone()).collect(),
            });
        }
        hotspots.sort_by(|a, b| b.swaps.cmp(&a.swaps).then(a.first_layer.cmp(&b.first_layer)));
        hotspots.truncate(LIST_HOTSPOTS);
        let swaps: Vec<Swap> = swaps_all.iter().take(LIST_SWAPS).map(|&(l, a, b)| Swap { layer: l, z_mm: layer_z(l), from: names[a].clone(), to: names[b].clone() }).collect();

        // Cost of the swaps.
        let n_used = order_seen.len();
        let (mut purge_each, mut time_each) = if n_used <= 1 || !printer.purge.supported {
            (0.0, 0.0)
        } else if printer.toolheads > 1 && (printer.toolheads as usize) < n_used {
            (450.0, 55.0)
        } else {
            (printer.purge.purge_volume_mm3_per_swap, printer.purge.swap_time_s)
        };
        if n_used > 1 && !printer.purge.supported && spec.purge_mm3_per_swap.is_none() {
            warnings.push(format!("'{}' has no purge model, so purge and swap time read zero; give purge_mm3_per_swap and swap_time_s", printer.id));
        }
        if let Some(v) = spec.purge_mm3_per_swap {
            purge_each = v.max(0.0);
        }
        if let Some(v) = spec.swap_time_s {
            time_each = v.max(0.0);
        }
        if n_used > printer.multi_material_slots as usize {
            warnings.push(format!("{n_used} materials are used but '{}' has {} slot(s)", printer.id, printer.multi_material_slots));
        }
        let purge_volume = swap_count as f64 * purge_each;
        let purge_mass = purge_volume * 1e-3 * material.density_g_cm3;

        // Pauses.
        let mut pauses = Vec::new();
        for p in &spec.pauses {
            let after = match (p.after_layer, p.at_z_mm) {
                (Some(n), None) => n as usize,
                (None, Some(z)) => {
                    if !z.is_finite() {
                        return Err("plan: a pause's at_z_mm must be a number".into());
                    }
                    // The fewest layers whose top reaches z (a layer's start is the previous one's top).
                    (0..=layers).find(|&l| layer_start(l) >= z - 1e-6).ok_or_else(|| format!("plan: a pause at z = {z} mm is above the top of the print"))?
                }
                _ => return Err("plan: each pause needs exactly one of after_layer and at_z_mm".into()),
            };
            if after > layers {
                return Err(format!("plan: a pause after layer {after} is beyond the last layer ({layers})"));
            }
            pauses.push(PlannedPause { after_layer: after as u32, z_mm: layer_z(after), note: p.note.clone() });
        }
        pauses.sort_by_key(|p| p.after_layer);

        // Enclosed voids: negative shells. Filled when another part sits in them.
        let bvhs: Vec<TriBvh> = if spec.quick { Vec::new() } else { meshes.iter().map(|(_, _, m)| TriBvh::build(m)).collect() };
        let mut voids = Vec::new();
        for (pi, (pname, _, m)) in meshes.iter().enumerate().filter(|_| !spec.quick) {
            for (vol, faces) in shells(m) {
                if vol >= -1e-6 {
                    continue;
                }
                let mut centre = Vec3::ZERO;
                let mut weight = 0.0;
                let mut best = (0.0, faces[0]);
                for &fi in &faces {
                    let a = m.face_area(fi);
                    centre += m.face_centroid(fi) * a;
                    weight += a;
                    if a > best.0 {
                        best = (a, fi);
                    }
                }
                let centre = centre * (1.0 / weight.max(1e-12));
                // Points that lie in the void itself (not in this part's material): its centre when that is empty, and a
                // point just off its biggest face, on the empty side.
                let (fc, fnrm) = (m.face_centroid(best.1), m.face_normal(best.1));
                let mut wall = fc + fnrm * 0.05;
                if inside(&bvhs[pi], wall) {
                    wall = fc - fnrm * 0.05;
                }
                let probes: Vec<Vec3> = [centre, wall].into_iter().filter(|p| !inside(&bvhs[pi], *p)).collect();
                let filled_by = meshes.iter().enumerate().find(|(qi, _)| *qi != pi && probes.iter().any(|p| inside(&bvhs[*qi], *p))).map(|(_, (n, _, _))| n.clone());
                // Drain: the lowest point of the void, straight down through the wall to the outside.
                let drain = if filled_by.is_some() {
                    None
                } else {
                    let low = faces.iter().flat_map(|&fi| m.faces[fi].verts.iter().copied()).map(|v| m.verts[v]).fold(None::<Vec3>, |a, v| match a {
                        Some(b) if b.z <= v.z => Some(b),
                        _ => Some(v),
                    });
                    low.and_then(|low| {
                        let down = Vec3::new(0.0, 0.0, -1.0);
                        let hit = bvhs[pi].raycast_min_t(low + down * 0.01, down, 1e-7, None)?;
                        let n = if hit.normal.dot(down) > 0.0 { hit.normal } else { hit.normal * -1.0 };
                        Some(DrainSite { point: [hit.point.x, hit.point.y, hit.point.z], normal: [n.x, n.y, n.z], depth_mm: hit.t + 0.5 })
                    })
                };
                if filled_by.is_none() {
                    let why = match printer.tech {
                        Tech::Fdm => "supports or loose filament would be trapped inside",
                        _ => "resin or powder would be trapped inside",
                    };
                    warnings.push(format!("'{pname}' has an enclosed void of {:.0} mm3 that no part fills: {why}; add a drain hole{}", -vol, if drain.is_some() { " (a site is suggested)" } else { "" }));
                }
                voids.push(Void { part: pname.clone(), volume_mm3: -vol, centre: [centre.x, centre.y, centre.z], filled_by, drain });
            }
        }

        // Soft walls that could tear.
        let mut thin_soft = Vec::new();
        for m in spec.materials.iter().filter(|m| m.soft && !spec.quick) {
            let limit = m.tear_min_wall_mm.unwrap_or(DEFAULT_TEAR_WALL_MM);
            if !(limit.is_finite() && limit > 0.0) {
                return Err(format!("plan: '{}' needs a tear wall above zero", m.name));
            }
            for p in &m.parts {
                let rep = self.thickness_report(Some(p), (limit * 4.0).max(4.0), spec.thickness_voxel, Some(limit))?;
                let below = rep.below_count.unwrap_or(0);
                if below > 0 {
                    warnings.push(format!("soft part '{p}' has {below} face(s) with a wall under the {limit:.2} mm tear limit (thinnest {:.2} mm)", rep.min_mm));
                    thin_soft.push(ThinSoft { part: p.clone(), material: m.name.clone(), min_wall_mm: rep.min_mm, tear_limit_mm: limit, faces_below: below });
                }
            }
        }

        // Print-time estimate from the slices: walls plus a share of the interior, at the slower of the speed limit and
        // the material's flow limit. It is not a slicer (no skins, supports or toolpath): a guide for comparing plans.
        let mut deposit = vec![0.0f64; spec.materials.len()];
        let mut extrude_s = vec![0.0f64; spec.materials.len()];
        let mut time_model = spec.slice && printer.tech == Tech::Fdm;
        if time_model {
            if !(spec.speed_mm_s.is_finite() && spec.speed_mm_s > 0.0 && spec.infill_fraction.is_finite() && (0.0..=1.0).contains(&spec.infill_fraction) && spec.layer_overhead_s.is_finite() && spec.layer_overhead_s >= 0.0) {
                return Err("plan: speed above zero, infill_fraction 0..1 and layer_overhead_s 0 or more".into());
            }
            let w = printer.default_nozzle_mm * 1.1;
            for (mi, m) in spec.materials.iter().enumerate() {
                let flow_cap = m.max_flow_mm3_s.unwrap_or(material.max_volumetric_flow_mm3_s);
                if !(flow_cap.is_finite() && flow_cap > 0.0) {
                    if present.iter().any(|s| s & (1 << mi) != 0) {
                        warnings.push(format!("no flow limit for '{}', so no print time is estimated; give max_flow_mm3_s", m.name));
                        time_model = false;
                    }
                    continue;
                }
                let speed = m.speed_mm_s.unwrap_or(spec.speed_mm_s);
                if !(speed.is_finite() && speed > 0.0) {
                    return Err(format!("plan: speed_mm_s for '{}' must be above zero", m.name));
                }
                for l in 0..layers {
                    let a = sect[mi][l];
                    if a <= MIN_SECTION_MM2 {
                        continue;
                    }
                    let lh_l = (layer_start(l + 1) - layer_start(l)).max(0.0);
                    let shell = (perim[mi][l] * w * f64::from(spec.walls)).min(a);
                    let dep = (shell + (a - shell) * spec.infill_fraction) * lh_l;
                    let flow = flow_cap.min(speed * w * lh_l);
                    deposit[mi] += dep;
                    extrude_s[mi] += dep / flow.max(1e-9);
                }
            }
        }
        let layers_used = present.iter().filter(|s| **s != 0).count();
        let print_time_min = time_model.then(|| (extrude_s.iter().sum::<f64>() + layers_used as f64 * spec.layer_overhead_s) / 60.0 + swap_count as f64 * time_each / 60.0);
        let deposit_total = time_model.then(|| deposit.iter().sum::<f64>());
        let materials = order_seen
            .iter()
            .map(|&mi| {
                // Volume of each layer is its middle section times the layer's own thickness.
                let vol: f64 = (0..layers).map(|l| sect[mi][l].max(0.0) * (layer_start(l + 1) - layer_start(l)).max(0.0)).sum();
                MaterialUse {
                    name: names[mi].clone(),
                    parts: spec.materials[mi].parts.clone(),
                    first_layer: uses[mi].0,
                    last_layer: uses[mi].1,
                    layers_present: uses[mi].2,
                    sliced_volume_mm3: spec.slice.then_some(vol),
                    peak_area_mm2: spec.slice.then(|| sect[mi].iter().copied().fold(0.0, f64::max)),
                    deposit_mm3: time_model.then_some(deposit[mi]),
                    extrude_time_min: time_model.then(|| extrude_s[mi] / 60.0),
                }
            })
            .collect();
        let mut what_if = Vec::new();
        for &h in &spec.what_if_layer_heights {
            let mut s = spec.clone();
            s.layer_height = Some(h);
            s.what_if_layer_heights.clear();
            s.quick = true;
            let r = self.print_plan(printer, material, &s)?;
            what_if.push(WhatIf { layer_height_mm: r.layer_height_mm, layers: r.layers, mixed_layers: r.mixed_layers, swap_count: r.swap_count, purge_volume_mm3: r.purge_volume_mm3, swap_time_min: r.swap_time_min, print_time_min: r.print_time_min });
        }
        Ok(PlanReport {
            layer_height_mm: eff,
            layer_zones: zones.clone(),
            layers,
            sliced: spec.slice,
            material_order: order_seen.iter().map(|&m| names[m].clone()).collect(),
            materials,
            mixed_layers,
            hotspots,
            what_if,
            swap_count,
            swaps,
            purge_mm3_per_swap: purge_each,
            purge_volume_mm3: purge_volume,
            purge_mass_g: purge_mass,
            swap_time_min: swap_count as f64 * time_each / 60.0,
            print_time_min,
            deposit_mm3: deposit_total,
            pauses,
            voids,
            thin_soft,
            warnings,
        })
    }
}
