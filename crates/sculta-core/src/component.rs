// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// Drop-in components (a servo, a board, a battery, a magnet) and the pockets that hold them. A component is
// described by an envelope and a mass; the pocket is the envelope grown by a clearance, cut straight down from
// the surface so the part can be pushed in along the surface normal.

use serde::{Deserialize, Serialize};

use crate::boolean::{boolean_op, BoolOp};
use crate::fit::Site;
use crate::math::Vec3;
use crate::mass::MassProps;
use crate::mesh::PolyMesh;
use crate::split::{disc, frame, prism, OVERLAP, ROUND_SEGS};

/// The outline a component presents to the surface, and how tall it stands along the surface normal.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Envelope {
    /// `size` is `[across, along, height]`; height runs along the surface normal.
    Box { size: [f64; 3] },
    /// A round body; `length` runs along the surface normal.
    Cylinder { radius: f64, length: f64 },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub name: String,
    pub envelope: Envelope,
    /// Mass in grams; carried through to the report for mass-property work.
    #[serde(default)]
    pub mass_g: f64,
}

/// How a component sits in its pocket.
#[derive(Debug, Clone, Copy)]
pub struct PocketSpec {
    /// Turn about the surface normal, in degrees.
    pub spin_deg: f64,
    /// How far below the surface the component's top sits (0 = flush).
    pub recess: f64,
    /// Extra room on every side of the envelope.
    pub clearance: f64,
    /// Least material to leave around and under the pocket.
    pub min_wall: f64,
}

impl Default for PocketSpec {
    fn default() -> Self {
        PocketSpec { spin_deg: 0.0, recess: 0.0, clearance: 0.2, min_wall: 1.0 }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct PocketReport {
    pub name: String,
    /// Volume actually removed from the part.
    pub pocket_volume_mm3: f64,
    pub component_volume_mm3: f64,
    pub mass_g: f64,
    /// Where the component's centre sits once inserted, in the part's frame.
    pub centre: [f64; 3],
    /// Straight insertion direction (out of the part).
    pub insert_dir: [f64; 3],
    /// Tightest material left around the pocket that was checked (mm).
    pub min_wall_mm: f64,
}

fn polygon_area(o: &[(f64, f64)]) -> f64 {
    let n = o.len();
    (0..n).map(|i| o[i].0 * o[(i + 1) % n].1 - o[(i + 1) % n].0 * o[i].1).sum::<f64>().abs() * 0.5
}

/// Footprint outline grown by `grow` on every side, turned by `spin` radians about the normal.
/// Round outlines are circumscribed so the true circle always fits inside the polygon.
fn footprint(env: &Envelope, grow: f64, spin: f64) -> Vec<(f64, f64)> {
    let pts = match *env {
        Envelope::Box { size } => {
            let (hx, hy) = (size[0] * 0.5 + grow, size[1] * 0.5 + grow);
            vec![(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        }
        Envelope::Cylinder { radius, .. } => disc(0.0, 0.0, (radius + grow) / (std::f64::consts::PI / ROUND_SEGS as f64).cos()),
    };
    let (s, c) = spin.sin_cos();
    pts.into_iter().map(|(x, y)| (x * c - y * s, x * s + y * c)).collect()
}

fn height(env: &Envelope) -> f64 {
    match *env {
        Envelope::Box { size } => size[2],
        Envelope::Cylinder { length, .. } => length,
    }
}

fn check(c: &Component) -> Result<(), String> {
    let dims: Vec<f64> = match c.envelope {
        Envelope::Box { size } => size.to_vec(),
        Envelope::Cylinder { radius, length } => vec![radius, length],
    };
    if dims.iter().any(|d| !(d.is_finite() && *d > 0.0)) {
        return Err(format!("component '{}': every dimension must be a positive number", c.name));
    }
    if !(c.mass_g.is_finite() && c.mass_g >= 0.0) {
        return Err(format!("component '{}': mass must be zero or more", c.name));
    }
    Ok(())
}

/// Cuts a pocket for `comp` into `part` at `at`, placed as `spec` says (spin, recess, clearance, wall).
/// Refuses a pocket that would leave less than `min_wall` mm of material around it, or that is not on the part.
pub fn cut_pocket(part: &PolyMesh, comp: &Component, at: &Site, spec: PocketSpec, op_id: u32) -> Result<(PolyMesh, PocketReport), String> {
    let PocketSpec { spin_deg, recess, clearance, min_wall } = spec;
    check(comp)?;
    if !(recess.is_finite() && recess >= 0.0 && clearance.is_finite() && clearance >= 0.0 && min_wall.is_finite() && min_wall >= 0.0 && spin_deg.is_finite()) {
        return Err("pocket: recess, clearance and min_wall must be zero or more".into());
    }
    let n = Vec3::new(at.normal[0], at.normal[1], at.normal[2]);
    if at.point.iter().chain(at.normal.iter()).any(|c| !c.is_finite()) || n.len() < 1e-9 {
        return Err("pocket: the site needs a finite point and a non-zero normal".into());
    }
    let o = Vec3::new(at.point[0], at.point[1], at.point[2]);
    let f = frame(n);
    let h = height(&comp.envelope);
    let spin = spin_deg.to_radians();
    let floor = -(recess + h + clearance);

    // The pocket runs from its floor up through the surface, so the component goes in straight along the normal.
    let pocket_outline = footprint(&comp.envelope, clearance, spin);
    let tool = prism(o, f, &pocket_outline, floor, OVERLAP, op_id);

    // SECURITY-style guard: the wall prism is the pocket plus `min_wall` on every side and below. If the part
    // does not fill it, the pocket is too near an edge, too deep, or off the surface. It stops just under the
    // surface plane so the surface itself is not a coplanar face of the test.
    let wall = prism(o, f, &footprint(&comp.envelope, clearance + min_wall, spin), floor - min_wall, -0.01, op_id);
    let filled = boolean_op(part, &wall, BoolOp::Intersect, Some("pocket"), op_id).map(|m| m.signed_volume().abs()).unwrap_or(0.0);
    if filled < wall.signed_volume().abs() * 0.98 {
        return Err(format!("pocket '{}': the part does not leave {min_wall} mm of wall around it (too close to an edge, too deep, or the site is not on the part)", comp.name));
    }

    let out = boolean_op(part, &tool, BoolOp::Difference, Some("pocket"), op_id).map_err(|e| format!("pocket '{}' failed: {e}", comp.name))?;
    if !crate::invariants::MeshInvariants::compute(&out).is_valid_solid() {
        return Err(format!("pocket '{}': the cut left a part that is not a closed solid", comp.name));
    }
    let removed = part.signed_volume().abs() - out.signed_volume().abs();
    let ideal = polygon_area(&pocket_outline) * (recess + h + clearance);
    if removed < ideal * 0.9 {
        return Err(format!("pocket '{}': it removed less than expected; the site is not on the part's surface", comp.name));
    }
    let centre = o + n.normalized() * (-recess - h * 0.5);
    let component_volume = polygon_area(&footprint(&comp.envelope, 0.0, spin)) * h;
    Ok((
        out,
        PocketReport {
            name: comp.name.clone(),
            pocket_volume_mm3: removed,
            component_volume_mm3: component_volume,
            mass_g: comp.mass_g,
            centre: [centre.x, centre.y, centre.z],
            insert_dir: [n.normalized().x, n.normalized().y, n.normalized().z],
            min_wall_mm: min_wall,
        },
    ))
}

// ── Insertion check (B2) ─────────────────────────────────────────────────────

/// What the printer and the build orientation allow. Defaults describe a generic pause-capable printer.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildSpec {
    /// Build direction (up) in the part's frame.
    #[serde(default = "default_build_dir")]
    pub build_dir: [f64; 3],
    #[serde(default = "default_layer")]
    pub layer_height: f64,
    /// Whether the printer can stop mid-print for a part to be dropped in.
    #[serde(default = "default_pause")]
    pub pause: bool,
}

fn default_build_dir() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}
fn default_layer() -> f64 {
    0.2
}
fn default_pause() -> bool {
    true
}

impl Default for BuildSpec {
    fn default() -> Self {
        BuildSpec { build_dir: default_build_dir(), layer_height: default_layer(), pause: true }
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum InsertMode {
    /// The way in is clear on the finished part: push the component in after printing, no pause.
    AfterPrint,
    /// Material closes the way in, so the component goes in at a pause and printing carries on over it.
    PauseLayer,
}

#[derive(Debug, Clone, Serialize)]
pub struct Insertion {
    pub mode: InsertMode,
    /// Volume of the finished part that sits in the component's way out (0 when clear).
    pub blocked_mm3: f64,
    /// How far along the insertion direction the first blocking material starts, from the seated component's base.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blocked_from_mm: Option<f64>,
    /// Height above the bed at which to pause (top of the seated component), when a pause is needed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pause_z_mm: Option<f64>,
    /// Layers to print before the pause.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pause_after_layer: Option<u32>,
    pub notes: Vec<String>,
}

/// Least cosine between the insertion direction and the build direction for a part to be dropped in at a pause.
const DROP_COS: f64 = 0.707;

/// Checks that a placed component can get into its pocket on `part` (the finished part, after every feature):
/// sweeps the component straight out along its insertion direction and looks for material in the way.
/// A clear path means insert after printing; a blocked path means it must go in at a pause, which needs a
/// pause-capable printer and an opening that faces up (within ~45 degrees). Anything else is an error.
pub fn check_insertion(part: &PolyMesh, comp: &Component, at: &Site, spec: PocketSpec, build: &BuildSpec, op_id: u32) -> Result<Insertion, String> {
    check(comp)?;
    let d = Vec3::new(build.build_dir[0], build.build_dir[1], build.build_dir[2]);
    if build.build_dir.iter().any(|c| !c.is_finite()) || d.len() < 1e-9 || !(build.layer_height.is_finite() && build.layer_height > 0.0) {
        return Err("insertion: the build direction must be non-zero and the layer height positive".into());
    }
    let d = d.normalized();
    let n = Vec3::new(at.normal[0], at.normal[1], at.normal[2]).normalized();
    let o = Vec3::new(at.point[0], at.point[1], at.point[2]);
    let f = frame(n);
    let h = height(&comp.envelope);
    let spin = spec.spin_deg.to_radians();
    let base = -(spec.recess + h);

    // Reach: far enough to leave the part from anywhere inside it.
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut bed = f64::INFINITY;
    for v in &part.verts {
        let t = (*v - o).dot(n);
        lo = lo.min(t);
        hi = hi.max(t);
        bed = bed.min(v.dot(d));
    }
    if !(hi.is_finite() && bed.is_finite()) {
        return Err("insertion: the part has no geometry".into());
    }
    let reach = (hi - base).max(0.0) + 1.0;

    // The swept body is the true envelope: round parts use the inscribed polygon so the pocket's own wall never counts.
    let outline = match comp.envelope {
        Envelope::Cylinder { radius, .. } => disc(0.0, 0.0, radius).into_iter().map(|(x, y)| rotate(x, y, spin)).collect(),
        Envelope::Box { .. } => footprint(&comp.envelope, 0.0, spin),
    };
    let path = prism(o, f, &outline, base + 0.01, base + 0.01 + reach, op_id);
    let hit = boolean_op(part, &path, BoolOp::Intersect, Some("insertion"), op_id).unwrap_or_else(|_| PolyMesh::new());
    let blocked = if hit.faces.is_empty() { 0.0 } else { hit.signed_volume().abs() };
    let mut notes = Vec::new();
    let facing = n.dot(d);
    if facing < -DROP_COS {
        notes.push("the opening faces the bed: the pocket will need support or a raft under it".into());
    }
    if blocked < 0.5 {
        return Ok(Insertion { mode: InsertMode::AfterPrint, blocked_mm3: 0.0, blocked_from_mm: None, pause_z_mm: None, pause_after_layer: None, notes });
    }
    let from = hit.verts.iter().map(|v| (*v - o).dot(n)).fold(f64::INFINITY, f64::min) - base;
    let name = &comp.name;
    if facing < DROP_COS {
        return Err(format!("component '{name}' cannot be inserted: material blocks it {from:.1} mm along the way in, and the opening does not face up, so it cannot be dropped in at a pause either"));
    }
    if !build.pause {
        return Err(format!("component '{name}' needs a pause to be dropped in (material closes it {from:.1} mm along the way in) but this printer cannot pause"));
    }
    // Top of the seated component along the build direction, measured above the bed.
    let top = outline
        .iter()
        .flat_map(|&(x, y)| [base, base + h].map(|z| (o + f.0 * x + f.1 * y + n * z).dot(d)))
        .fold(f64::NEG_INFINITY, f64::max);
    let z = top - bed;
    // The epsilon stops a top that sits exactly on a layer boundary rounding up a whole layer on float noise.
    let layers = (z / build.layer_height - 1e-6).ceil().max(0.0) as u32;
    Ok(Insertion { mode: InsertMode::PauseLayer, blocked_mm3: blocked, blocked_from_mm: Some(from), pause_z_mm: Some(z), pause_after_layer: Some(layers), notes })
}

fn rotate(x: f64, y: f64, spin: f64) -> (f64, f64) {
    let (s, c) = spin.sin_cos();
    (x * c - y * s, x * s + y * c)
}

// ── Inserts in the mass model (B6) ───────────────────────────────────────────

fn default_axis() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

/// A component seated in a part, for mass properties. Take `centre` and `axis` from the pocket's report
/// (`placed.centre` and `placed.insert_dir`).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Insert {
    /// The part it sits in; its mass counts toward that part (and that link in a robot model).
    pub part: String,
    pub component: Component,
    /// Where the component's centre is, mm.
    pub centre: [f64; 3],
    /// The direction its height runs (the pocket's insertion direction).
    #[serde(default = "default_axis")]
    pub axis: [f64; 3],
    #[serde(default)]
    pub spin_deg: f64,
}

impl Insert {
    /// Volume (mm^3), mass (g), centre and inertia (g*mm^2, about the centre, in model axes) of the component as a
    /// solid of its envelope with the mass spread evenly through it.
    pub fn mass_props(&self) -> Result<MassProps, String> {
        check(&self.component)?;
        let name = &self.component.name;
        let m = self.component.mass_g;
        if m <= 0.0 || m.is_nan() {
            return Err(format!("insert '{name}': it needs a mass above zero to count in the mass model"));
        }
        let axis = Vec3::new(self.axis[0], self.axis[1], self.axis[2]);
        if self.centre.iter().chain(self.axis.iter()).any(|c| !c.is_finite()) || axis.len() < 1e-9 || !self.spin_deg.is_finite() {
            return Err(format!("insert '{name}': the centre and axis must be finite and the axis non-zero"));
        }
        // Principal moments in the component's own frame: across (u), along (v), height (n).
        let (volume, d) = match self.component.envelope {
            Envelope::Box { size: [a, b, h] } => (a * b * h, [m / 12.0 * (b * b + h * h), m / 12.0 * (a * a + h * h), m / 12.0 * (a * a + b * b)]),
            Envelope::Cylinder { radius: r, length: l } => {
                let t = m / 12.0 * (3.0 * r * r + l * l);
                (std::f64::consts::PI * r * r * l, [t, t, m * r * r / 2.0])
            }
        };
        let (u, v, n) = frame(axis);
        let (s, c) = self.spin_deg.to_radians().sin_cos();
        let (u, v) = (u * c + v * s, v * c - u * s);
        let cols = [[u.x, u.y, u.z], [v.x, v.y, v.z], [n.x, n.y, n.z]];
        // I = sum_k d_k * e_k e_k^T with e_k the component's axes in model coordinates.
        let mut inertia = [[0.0; 3]; 3];
        for (k, e) in cols.iter().enumerate() {
            for r in 0..3 {
                for q in 0..3 {
                    inertia[r][q] += d[k] * e[r] * e[q];
                }
            }
        }
        Ok(MassProps { volume, mass: m, com: Vec3::new(self.centre[0], self.centre[1], self.centre[2]), inertia })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn servo() -> Component {
        Component { name: "servo".into(), envelope: Envelope::Box { size: [10.0, 6.0, 4.0] }, mass_g: 9.0 }
    }

    fn top() -> Site {
        Site { point: [0.0, 0.0, 10.0], normal: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn a_box_pocket_is_the_envelope_plus_clearance_all_round() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let v0 = host.signed_volume().abs();
        let (out, r) = cut_pocket(&host, &servo(), &top(), PocketSpec::default(), 2).unwrap();
        let ideal = 10.4 * 6.4 * 4.2;
        assert!((v0 - out.signed_volume().abs() - ideal).abs() < 0.5, "removed {}", r.pocket_volume_mm3);
        assert_eq!(r.mass_g, 9.0);
        assert!((r.centre[2] - 8.0).abs() < 1e-9);
        assert!((r.component_volume_mm3 - 240.0).abs() < 1e-6);
    }

    #[test]
    fn a_recessed_round_pocket_keeps_the_true_circle_inside_the_polygon() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let magnet = Component { name: "magnet".into(), envelope: Envelope::Cylinder { radius: 4.0, length: 3.0 }, mass_g: 1.0 };
        let (out, _) = cut_pocket(&host, &magnet, &top(), PocketSpec { recess: 1.0, ..PocketSpec::default() }, 2).unwrap();
        let removed = host.signed_volume().abs() - out.signed_volume().abs();
        let circle = std::f64::consts::PI * 4.2 * 4.2 * 4.2;
        assert!(removed >= circle, "polygon pocket must hold the full circle");
        assert!(removed < circle * 1.02);
    }

    #[test]
    fn a_pocket_too_near_an_edge_too_deep_or_off_the_part_is_refused() {
        let host = crate::primitives::make_box(40.0, 40.0, 20.0, 1);
        let edge = Site { point: [18.0, 0.0, 10.0], normal: [0.0, 0.0, 1.0] };
        assert!(cut_pocket(&host, &servo(), &edge, PocketSpec::default(), 2).is_err());
        let tall = Component { name: "tall".into(), envelope: Envelope::Box { size: [10.0, 6.0, 19.5] }, mass_g: 1.0 };
        assert!(cut_pocket(&host, &tall, &top(), PocketSpec::default(), 2).is_err());
        let off = Site { point: [0.0, 0.0, 30.0], normal: [0.0, 0.0, 1.0] };
        assert!(cut_pocket(&host, &servo(), &off, PocketSpec::default(), 2).is_err());
        let bad = Component { name: "bad".into(), envelope: Envelope::Box { size: [0.0, 6.0, 4.0] }, mass_g: 1.0 };
        assert!(cut_pocket(&host, &bad, &top(), PocketSpec::default(), 2).is_err());
    }

    #[test]
    fn spin_turns_the_pocket_and_ten_pockets_stay_fast() {
        let mut host = crate::primitives::make_box(120.0, 40.0, 20.0, 1);
        let start = std::time::Instant::now();
        for i in 0..10 {
            let at = Site { point: [-50.0 + 10.0 * i as f64, 0.0, 10.0], normal: [0.0, 0.0, 1.0] };
            let small = Component { name: format!("c{i}"), envelope: Envelope::Box { size: [6.0, 3.0, 3.0] }, mass_g: 1.0 };
            host = cut_pocket(&host, &small, &at, PocketSpec { spin_deg: 30.0 * i as f64, ..PocketSpec::default() }, 2 + i).unwrap().0;
        }
        assert!(start.elapsed().as_secs_f64() < 20.0, "ten pockets took {:?}", start.elapsed());
        assert!(crate::invariants::MeshInvariants::compute(&host).is_valid_solid());
    }
    /// A slab over the pocket mouth, sunk a little into the host so the union has no coplanar faces.
    fn roof() -> PolyMesh {
        let mut slab = crate::primitives::make_box(16.0, 12.0, 2.0, 9);
        slab.translate(Vec3::new(0.0, 0.0, 10.8));
        slab
    }

    #[test]
    fn an_open_pocket_is_filled_after_printing_and_a_roofed_one_needs_a_pause() {
        use crate::primitives::make_box;
        let host = make_box(40.0, 40.0, 20.0, 1);
        let (open, _) = cut_pocket(&host, &servo(), &top(), PocketSpec::default(), 2).unwrap();
        let ok = check_insertion(&open, &servo(), &top(), PocketSpec::default(), &BuildSpec::default(), 3).unwrap();
        assert_eq!(ok.mode, InsertMode::AfterPrint);
        assert!(ok.pause_z_mm.is_none());

        // A slab laid over the pocket mouth closes it.
        let slab = roof();
        let roofed = boolean_op(&open, &slab, BoolOp::Union, Some("roof"), 4).unwrap();
        let r = check_insertion(&roofed, &servo(), &top(), PocketSpec::default(), &BuildSpec::default(), 5).unwrap();
        assert_eq!(r.mode, InsertMode::PauseLayer);
        assert!(r.blocked_mm3 > 10.0);
        // The host is centred, so its bed is at z = -10 and the component top (flush) at z = 10: pause at 20 mm = layer 100.
        assert!((r.pause_z_mm.unwrap() - 20.0).abs() < 0.05, "{:?}", r.pause_z_mm);
        assert_eq!(r.pause_after_layer, Some(100));
    }

    #[test]
    fn a_closed_pocket_is_refused_without_a_pause_or_when_it_does_not_face_up() {
        use crate::primitives::make_box;
        let host = make_box(40.0, 40.0, 20.0, 1);
        let (open, _) = cut_pocket(&host, &servo(), &top(), PocketSpec::default(), 2).unwrap();
        let slab = roof();
        let roofed = boolean_op(&open, &slab, BoolOp::Union, Some("roof"), 4).unwrap();
        let no_pause = BuildSpec { pause: false, ..BuildSpec::default() };
        let e = check_insertion(&roofed, &servo(), &top(), PocketSpec::default(), &no_pause, 5).unwrap_err();
        assert!(e.contains("cannot pause"), "{e}");
        // Built on its side, the same closed pocket opens sideways and cannot be dropped in.
        let sideways = BuildSpec { build_dir: [1.0, 0.0, 0.0], ..BuildSpec::default() };
        let e = check_insertion(&roofed, &servo(), &top(), PocketSpec::default(), &sideways, 5).unwrap_err();
        assert!(e.contains("does not face up"), "{e}");
    }
    #[test]
    fn an_insert_has_the_closed_form_inertia_whichever_way_it_points() {
        let servo = Component { name: "servo".into(), envelope: Envelope::Box { size: [10.0, 6.0, 4.0] }, mass_g: 12.0 };
        let up = Insert { part: "p".into(), component: servo.clone(), centre: [1.0, 2.0, 3.0], axis: [0.0, 0.0, 1.0], spin_deg: 0.0 };
        let a = up.mass_props().unwrap();
        // Pointing up, the 10 mm side runs along model y and the 6 mm side along x (the same frame the pocket is cut in):
        // Ixx = m (a^2 + h^2) / 12 = 116, Iyy = m (b^2 + h^2) / 12 = 52, Izz = m (a^2 + b^2) / 12 = 136.
        assert!((a.inertia[0][0] - 116.0).abs() < 1e-9, "{:?}", a.inertia);
        assert!((a.inertia[1][1] - 52.0).abs() < 1e-9);
        assert!((a.inertia[2][2] - 136.0).abs() < 1e-9);
        assert!((a.volume - 240.0).abs() < 1e-9);
        // Turned 90 degrees about its own height the x and y moments swap, and the trace never changes.
        let spun = Insert { spin_deg: 90.0, ..up.clone() }.mass_props().unwrap();
        assert!((spun.inertia[0][0] - 52.0).abs() < 1e-9 && (spun.inertia[1][1] - 116.0).abs() < 1e-9, "{:?}", spun.inertia);
        let tr = |p: &MassProps| p.inertia[0][0] + p.inertia[1][1] + p.inertia[2][2];
        assert!((tr(&a) - tr(&spun)).abs() < 1e-9);
        // Laid on its side (height along x) the height moment moves to the x axis and the trace still holds.
        let side = Insert { axis: [1.0, 0.0, 0.0], ..up.clone() }.mass_props().unwrap();
        assert!((side.inertia[0][0] - 12.0 / 12.0 * (100.0 + 36.0)).abs() < 1e-9, "{:?}", side.inertia);
        assert!((tr(&a) - tr(&side)).abs() < 1e-9);
        let magnet = Component { name: "m".into(), envelope: Envelope::Cylinder { radius: 4.0, length: 3.0 }, mass_g: 2.0 };
        let c = Insert { part: "p".into(), component: magnet, centre: [0.0; 3], axis: [0.0, 0.0, 1.0], spin_deg: 0.0 }.mass_props().unwrap();
        assert!((c.inertia[2][2] - 2.0 * 16.0 / 2.0).abs() < 1e-9 && (c.inertia[0][0] - 2.0 / 12.0 * (48.0 + 9.0)).abs() < 1e-9);
        assert!(Insert { component: Component { mass_g: 0.0, ..servo }, ..up }.mass_props().is_err());
    }
}
