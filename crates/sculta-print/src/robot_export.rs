// Copyright © 2026 D.R.M Manthorpe. All rights reserved.
// Proprietary and confidential. Unauthorised copying, modification,
// or distribution is strictly prohibited.
//
// URDF and MJCF export of a scene driven by a kinematic tree: one link per part with its mass and
// inertia (from the closed mesh and a density), one joint per tree joint, and one STL per link.
//
// Frames: every link's frame sits at its parent joint's origin with the world axes (root: world
// origin), so a joint's axis is the same vector in world and link coordinates. Mesh files hold each
// link's geometry in that frame, in millimetres; the files reference them with a 0.001 scale.
// Output units are SI (metres, kilograms, kg*m^2); MJCF angles are degrees.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use sculta_core::export::write_stl_binary_bytes;
use sculta_core::invariants::MeshInvariants;
use sculta_core::kinematics::{JointKind, KinematicTree};
use sculta_core::mass::mass_properties;
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobotFormat {
    Urdf,
    Mjcf,
}

#[derive(Debug, Clone)]
pub struct RobotOptions {
    pub name: String,
    pub format: RobotFormat,
    /// g/cm^3 for parts not in `part_density`.
    pub default_density: f64,
    pub part_density: BTreeMap<String, f64>,
    /// Components seated in parts; their mass joins the part's link.
    pub inserts: Vec<sculta_core::component::Insert>,
    /// URDF requires effort and velocity limits on revolute and prismatic joints.
    pub effort: f64,
    pub velocity: f64,
    /// Fold each part that no joint mentions (skin, fat, covers) into the link nearest to it, so its mass and inertia
    /// move with that link, instead of fixing it to the root link where it is wrong whenever the joints move.
    pub attach_loose: bool,
}

#[derive(Debug, Clone)]
pub struct RobotExport {
    /// The URDF or MJCF text.
    pub xml: String,
    /// File name of the model, e.g. `arm.urdf`.
    pub model_file: String,
    /// `(file name, STL bytes)`, referenced from the model as `meshes/<file name>`.
    pub meshes: Vec<(String, Vec<u8>)>,
}

struct Link {
    name: String,
    /// Link frame origin in world coordinates, mm.
    frame: Vec3,
    mass_kg: f64,
    /// Centre of mass in the link frame, metres.
    com_m: [f64; 3],
    /// Inertia about the centre of mass, kg*m^2: xx, yy, zz, xy, xz, yz.
    inertia: [f64; 6],
    /// Joint to this link, if not the root.
    joint: Option<usize>,
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn safe_name(n: &str) -> Result<(), String> {
    if !n.is_empty() && n.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.')) && !n.starts_with('.') {
        Ok(())
    } else {
        Err(format!("robot export: name '{n}' must use only letters, digits, '_', '-' and '.' (it becomes a file name)"))
    }
}

fn num(v: f64) -> String {
    // Enough digits to round-trip a mass or an inertia, without exponent noise for ordinary values.
    format!("{v:.9e}").parse::<f64>().map(|x| format!("{x}")).unwrap_or_else(|_| "0".into())
}

pub fn export_robot(
    parts: &BTreeMap<String, PolyMesh>,
    tree: &KinematicTree,
    opts: &RobotOptions,
) -> Result<RobotExport, String> {
    safe_name(&opts.name)?;
    if !(opts.default_density.is_finite() && opts.default_density > 0.0) {
        return Err("robot export: density must be finite and > 0".into());
    }
    if !(opts.effort.is_finite() && opts.effort > 0.0 && opts.velocity.is_finite() && opts.velocity > 0.0) {
        return Err("robot export: effort and velocity must be finite and > 0".into());
    }
    let names: BTreeSet<String> = parts.keys().cloned().collect();
    let order = tree.validate(&names)?;
    for n in &names {
        safe_name(n)?;
    }
    for d in opts.part_density.values() {
        if !(d.is_finite() && *d > 0.0) {
            return Err("robot export: part densities must be finite and > 0".into());
        }
    }
    if let Some(i) = opts.inserts.iter().find(|i| !names.contains(&i.part)) {
        return Err(format!("robot export: insert '{}' names part '{}', which is not a part", i.component.name, i.part));
    }
    // The root: the one part no joint makes a child. Parts with no joint at all hang off it rigidly.
    let children: BTreeSet<&str> = tree.joints.iter().map(|j| j.child.as_str()).collect();
    let roots: Vec<&String> = names.iter().filter(|n| !children.contains(n.as_str())).collect();
    let jointed: BTreeSet<&str> = tree.joints.iter().flat_map(|j| [j.parent.as_str(), j.child.as_str()]).collect();
    let tree_roots: Vec<&&String> = roots.iter().filter(|n| jointed.contains(n.as_str())).collect();
    if tree.joints.is_empty() || tree_roots.len() != 1 {
        return Err(format!(
            "robot export: the joints must form one tree with a single root link (found roots: {})",
            tree_roots.iter().map(|n| n.as_str()).collect::<Vec<_>>().join(", ")
        ));
    }
    let root = tree_roots[0].to_string();
    let mut loose: Vec<String> = roots.iter().filter(|n| !jointed.contains(n.as_str())).map(|n| n.to_string()).collect();
    // With `attach_loose`, each loose part goes to the nearest link (touching counts as zero; ties go by name).
    let mut attached: BTreeMap<String, Vec<String>> = BTreeMap::new();
    if opts.attach_loose {
        for l in std::mem::take(&mut loose) {
            let mut best: Option<(f64, &String)> = None;
            for link in jointed.iter().map(|n| n.to_string()).collect::<Vec<_>>().iter().filter_map(|n| names.get(n)) {
                let r = sculta_core::spatial::clearance(&parts[&l], &parts[link]);
                let d = if r.intersecting || r.flush_contact { 0.0 } else { r.min_distance };
                if best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, link));
                }
            }
            let (_, link) = best.ok_or_else(|| "robot export: no link to attach a loose part to".to_string())?;
            attached.entry(link.clone()).or_default().push(l);
        }
    }

    // Link frames: root at the world origin; a child at its joint's origin.
    let mut frame: BTreeMap<String, Vec3> = BTreeMap::from([(root.clone(), Vec3::ZERO)]);
    for &i in &order {
        let j = &tree.joints[i];
        frame.insert(j.child.clone(), Vec3::new(j.origin[0], j.origin[1], j.origin[2]));
    }
    for l in &loose {
        frame.insert(l.clone(), Vec3::ZERO);
    }

    let mut links: Vec<Link> = Vec::new();
    let mut meshes: Vec<(String, Vec<u8>)> = Vec::new();
    let mut by_name: BTreeMap<String, usize> = BTreeMap::new();
    let mut emit_order: Vec<(String, Option<usize>)> = vec![(root, None)];
    emit_order.extend(order.iter().map(|&i| (tree.joints[i].child.clone(), Some(i))));
    emit_order.extend(loose.iter().map(|l| (l.clone(), None)));
    for (name, joint) in emit_order {
        let mut merged = parts[&name].clone();
        let mesh = &parts[&name];
        if !MeshInvariants::compute(mesh).watertight {
            return Err(format!("robot export: part '{name}' is not watertight, so its mass is undefined"));
        }
        let density = opts.part_density.get(&name).copied().unwrap_or(opts.default_density);
        let mp = mass_properties(mesh, density / 1000.0).map_err(|e| format!("part '{name}': {e}"))?;
        let (mut mp, _, _) = crate::mass_report::with_inserts(mp, &name, &opts.inserts)?;
        // Loose parts folded into this link: their mass and geometry join it.
        for l in attached.get(&name).into_iter().flatten() {
            let lm = &parts[l];
            if !MeshInvariants::compute(lm).watertight {
                return Err(format!("robot export: part '{l}' is not watertight, so its mass is undefined"));
            }
            let ld = opts.part_density.get(l).copied().unwrap_or(opts.default_density);
            let lp = mass_properties(lm, ld / 1000.0).map_err(|e| format!("part '{l}': {e}"))?;
            let (lp, _, _) = crate::mass_report::with_inserts(lp, l, &opts.inserts)?;
            mp = sculta_core::mass::combine_mass_properties(&[mp, lp])?;
            merged.append_mesh(lm);
        }
        let mesh = &merged;
        let f = frame[&name];
        let mut local = mesh.clone();
        for v in &mut local.verts {
            *v = *v - f;
        }
        meshes.push((format!("{name}.stl"), write_stl_binary_bytes(&local)?));
        // g -> kg, mm -> m: mass x1e-3; inertia g*mm^2 -> kg*m^2 is x1e-9.
        let i = mp.inertia;
        by_name.insert(name.clone(), links.len());
        links.push(Link {
            name,
            frame: f,
            mass_kg: mp.mass * 1e-3,
            com_m: [(mp.com.x - f.x) * 1e-3, (mp.com.y - f.y) * 1e-3, (mp.com.z - f.z) * 1e-3],
            inertia: [i[0][0] * 1e-9, i[1][1] * 1e-9, i[2][2] * 1e-9, i[0][1] * 1e-9, i[0][2] * 1e-9, i[1][2] * 1e-9],
            joint,
        });
    }

    let (xml, model_file) = match opts.format {
        RobotFormat::Urdf => (urdf(opts, tree, &links, &by_name, &loose), format!("{}.urdf", opts.name)),
        RobotFormat::Mjcf => (mjcf(opts, tree, &links, &by_name, &loose), format!("{}.xml", opts.name)),
    };
    Ok(RobotExport { xml, model_file, meshes })
}

fn urdf(opts: &RobotOptions, tree: &KinematicTree, links: &[Link], by_name: &BTreeMap<String, usize>, loose: &[String]) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "<?xml version=\"1.0\"?>\n<robot name=\"{}\">", esc(&opts.name));
    for l in links {
        let _ = writeln!(
            s,
            "  <link name=\"{n}\">\n    <inertial>\n      <origin xyz=\"{} {} {}\" rpy=\"0 0 0\"/>\n      <mass value=\"{}\"/>\n      <inertia ixx=\"{}\" iyy=\"{}\" izz=\"{}\" ixy=\"{}\" ixz=\"{}\" iyz=\"{}\"/>\n    </inertial>\n    <visual><geometry><mesh filename=\"meshes/{n}.stl\" scale=\"0.001 0.001 0.001\"/></geometry></visual>\n    <collision><geometry><mesh filename=\"meshes/{n}.stl\" scale=\"0.001 0.001 0.001\"/></geometry></collision>\n  </link>",
            num(l.com_m[0]), num(l.com_m[1]), num(l.com_m[2]), num(l.mass_kg),
            num(l.inertia[0]), num(l.inertia[1]), num(l.inertia[2]), num(l.inertia[3]), num(l.inertia[4]), num(l.inertia[5]),
            n = esc(&l.name)
        );
    }
    for l in links.iter().filter(|l| l.joint.is_some()) {
        let j = &tree.joints[l.joint.unwrap_or(0)];
        let parent = &links[by_name[&j.parent]];
        let at = l.frame - parent.frame;
        let kind = match j.kind {
            JointKind::Revolute => "revolute",
            JointKind::Continuous => "continuous",
            JointKind::Prismatic => "prismatic",
            JointKind::Fixed => "fixed",
        };
        let _ = writeln!(s, "  <joint name=\"{}\" type=\"{kind}\">\n    <parent link=\"{}\"/>\n    <child link=\"{}\"/>\n    <origin xyz=\"{} {} {}\" rpy=\"0 0 0\"/>", esc(&j.name), esc(&j.parent), esc(&j.child), num(at.x * 1e-3), num(at.y * 1e-3), num(at.z * 1e-3));
        if j.kind != JointKind::Fixed {
            let _ = writeln!(s, "    <axis xyz=\"{} {} {}\"/>", num(unit(j.axis)[0]), num(unit(j.axis)[1]), num(unit(j.axis)[2]));
        }
        match j.kind {
            JointKind::Revolute => {
                let _ = writeln!(s, "    <limit lower=\"{}\" upper=\"{}\" effort=\"{}\" velocity=\"{}\"/>", num(j.lower.unwrap_or(0.0).to_radians()), num(j.upper.unwrap_or(0.0).to_radians()), num(opts.effort), num(opts.velocity));
            }
            JointKind::Prismatic => {
                let _ = writeln!(s, "    <limit lower=\"{}\" upper=\"{}\" effort=\"{}\" velocity=\"{}\"/>", num(j.lower.unwrap_or(0.0) * 1e-3), num(j.upper.unwrap_or(0.0) * 1e-3), num(opts.effort), num(opts.velocity));
            }
            JointKind::Continuous => {
                let _ = writeln!(s, "    <limit effort=\"{}\" velocity=\"{}\"/>", num(opts.effort), num(opts.velocity));
            }
            JointKind::Fixed => {}
        }
        let _ = writeln!(s, "  </joint>");
    }
    // Parts no joint mentions ride the root rigidly so the file is one tree.
    let root = &links[0].name;
    for l in loose {
        let _ = writeln!(s, "  <joint name=\"fixed_{n}\" type=\"fixed\">\n    <parent link=\"{}\"/>\n    <child link=\"{n}\"/>\n    <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n  </joint>", esc(root), n = esc(l));
    }
    s.push_str("</robot>\n");
    s
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

fn mjcf(opts: &RobotOptions, tree: &KinematicTree, links: &[Link], by_name: &BTreeMap<String, usize>, loose: &[String]) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "<mujoco model=\"{}\">\n  <compiler angle=\"degree\" meshdir=\"meshes\"/>\n  <asset>", esc(&opts.name));
    for l in links {
        let _ = writeln!(s, "    <mesh name=\"{n}\" file=\"{n}.stl\" scale=\"0.001 0.001 0.001\"/>", n = esc(&l.name));
    }
    let _ = writeln!(s, "  </asset>\n  <worldbody>");
    fn body(s: &mut String, depth: usize, idx: usize, links: &[Link], tree: &KinematicTree, by_name: &BTreeMap<String, usize>, loose: &[String]) {
        let l = &links[idx];
        let pad = "  ".repeat(depth);
        let (pos, joint) = match l.joint {
            Some(ji) => {
                let j = &tree.joints[ji];
                let p = &links[by_name[&j.parent]];
                let at = l.frame - p.frame;
                ([at.x * 1e-3, at.y * 1e-3, at.z * 1e-3], Some(j))
            }
            None => ([0.0; 3], None),
        };
        let _ = writeln!(s, "{pad}<body name=\"{}\" pos=\"{} {} {}\">", esc(&l.name), num(pos[0]), num(pos[1]), num(pos[2]));
        let _ = writeln!(
            s,
            "{pad}  <inertial pos=\"{} {} {}\" mass=\"{}\" fullinertia=\"{} {} {} {} {} {}\"/>",
            num(l.com_m[0]), num(l.com_m[1]), num(l.com_m[2]), num(l.mass_kg),
            num(l.inertia[0]), num(l.inertia[1]), num(l.inertia[2]), num(l.inertia[3]), num(l.inertia[4]), num(l.inertia[5])
        );
        if let Some(j) = joint {
            let a = unit(j.axis);
            let range = |scale: f64| format!(" limited=\"true\" range=\"{} {}\"", num(j.lower.unwrap_or(0.0) * scale), num(j.upper.unwrap_or(0.0) * scale));
            match j.kind {
                JointKind::Revolute => {
                    let _ = writeln!(s, "{pad}  <joint name=\"{}\" type=\"hinge\" axis=\"{} {} {}\"{}/>", esc(&j.name), num(a[0]), num(a[1]), num(a[2]), range(1.0));
                }
                JointKind::Continuous => {
                    let _ = writeln!(s, "{pad}  <joint name=\"{}\" type=\"hinge\" axis=\"{} {} {}\"/>", esc(&j.name), num(a[0]), num(a[1]), num(a[2]));
                }
                JointKind::Prismatic => {
                    let _ = writeln!(s, "{pad}  <joint name=\"{}\" type=\"slide\" axis=\"{} {} {}\"{}/>", esc(&j.name), num(a[0]), num(a[1]), num(a[2]), range(1e-3));
                }
                JointKind::Fixed => {}
            }
        }
        let _ = writeln!(s, "{pad}  <geom type=\"mesh\" mesh=\"{}\"/>", esc(&l.name));
        for (ci, c) in links.iter().enumerate() {
            if c.joint.is_some_and(|ji| tree.joints[ji].parent == l.name) {
                body(s, depth + 1, ci, links, tree, by_name, loose);
            }
        }
        if idx == 0 {
            for n in loose {
                let _ = writeln!(s, "{pad}  <body name=\"{n}\" pos=\"0 0 0\">\n{pad}    <inertial pos=\"{} {} {}\" mass=\"{}\" fullinertia=\"{} {} {} {} {} {}\"/>\n{pad}    <geom type=\"mesh\" mesh=\"{n}\"/>\n{pad}  </body>",
                    num(links[by_name[n]].com_m[0]), num(links[by_name[n]].com_m[1]), num(links[by_name[n]].com_m[2]), num(links[by_name[n]].mass_kg),
                    num(links[by_name[n]].inertia[0]), num(links[by_name[n]].inertia[1]), num(links[by_name[n]].inertia[2]), num(links[by_name[n]].inertia[3]), num(links[by_name[n]].inertia[4]), num(links[by_name[n]].inertia[5]),
                    n = esc(n));
            }
        }
        let _ = writeln!(s, "{pad}</body>");
    }
    body(&mut s, 2, 0, links, tree, by_name, loose);
    s.push_str("  </worldbody>\n</mujoco>\n");
    s
}

impl crate::LoadedInput {
    /// Export this (mm-scaled) scene as a URDF or MJCF model driven by `tree`.
    pub fn export_robot(&self, tree: &KinematicTree, opts: &RobotOptions) -> Result<RobotExport, String> {
        let crate::LoadedGeometry::Scene(s) = &self.geometry else {
            return Err("robot export needs a scene of several named parts, not a single mesh".into());
        };
        let parts: BTreeMap<String, PolyMesh> = s.placed_nodes().map(|n| (n.name.to_string(), n.world_mesh().into_owned())).collect();
        export_robot(&parts, tree, opts)
    }
}

/// Writes `export` under `dir`: the model file and `meshes/*.stl`. Returns the model file's path.
pub fn write_robot_export(export: &RobotExport, dir: &std::path::Path) -> Result<std::path::PathBuf, String> {
    let mesh_dir = dir.join("meshes");
    std::fs::create_dir_all(&mesh_dir).map_err(|e| format!("cannot create '{}': {e}", mesh_dir.display()))?;
    for (name, bytes) in &export.meshes {
        std::fs::write(mesh_dir.join(name), bytes).map_err(|e| format!("cannot write mesh '{name}': {e}"))?;
    }
    let model = dir.join(&export.model_file);
    std::fs::write(&model, export.xml.as_bytes()).map_err(|e| format!("cannot write '{}': {e}", model.display()))?;
    Ok(model)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sculta_core::kinematics::Joint;
    use sculta_core::primitives::make_box;

    fn bx(sx: f64, sy: f64, sz: f64, at: [f64; 3]) -> PolyMesh {
        let mut b = make_box(sx, sy, sz, 1);
        b.translate(Vec3::new(at[0], at[1], at[2]));
        b
    }

    fn arm() -> (BTreeMap<String, PolyMesh>, KinematicTree) {
        // upper arm 100 x 10 x 10 from x = 0..100; forearm 80 x 10 x 10 from x = 100..180; a loose cover.
        let parts = BTreeMap::from([
            ("base".to_string(), bx(20.0, 20.0, 20.0, [-10.0, 0.0, 0.0])),
            ("upper".to_string(), bx(100.0, 10.0, 10.0, [50.0, 0.0, 0.0])),
            ("fore".to_string(), bx(80.0, 10.0, 10.0, [140.0, 0.0, 0.0])),
            ("cover".to_string(), bx(5.0, 5.0, 5.0, [0.0, 30.0, 0.0])),
        ]);
        let hinge = |name: &str, parent: &str, child: &str, at: f64| Joint {
            name: name.into(),
            kind: JointKind::Revolute,
            parent: parent.into(),
            child: child.into(),
            origin: [at, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            lower: Some(-30.0),
            upper: Some(90.0),
        };
        (parts, KinematicTree { joints: vec![hinge("shoulder", "base", "upper", 0.0), hinge("elbow", "upper", "fore", 100.0)] })
    }

    fn opts(format: RobotFormat) -> RobotOptions {
        RobotOptions { name: "arm".into(), format, default_density: 1.0, part_density: BTreeMap::new(), inserts: Vec::new(), effort: 50.0, velocity: 5.0, attach_loose: false }
    }

    fn attr(s: &str, tag: &str, key: &str) -> String {
        let t = s.split(tag).nth(1).unwrap_or_else(|| panic!("no {tag} in {s}"));
        let k = format!("{key}=\"");
        let v = t.split(&k).nth(1).unwrap();
        v.split('"').next().unwrap().to_string()
    }

    #[test]
    fn urdf_has_the_tree_masses_and_relative_joint_origins() {
        let (parts, tree) = arm();
        let e = export_robot(&parts, &tree, &opts(RobotFormat::Urdf)).unwrap();
        assert_eq!(e.model_file, "arm.urdf");
        assert_eq!(e.meshes.len(), 4);
        // Upper arm: 100*10*10 mm = 10 cm^3 at 1 g/cm^3 = 10 g = 0.01 kg.
        let upper = e.xml.split("<link name=\"upper\">").nth(1).unwrap();
        assert!((attr(upper, "<mass", "value").parse::<f64>().unwrap() - 0.01).abs() < 1e-12, "{upper}");
        // Its centre of mass is 50 mm along x from its frame (the shoulder at the origin).
        let origin = attr(upper, "<origin", "xyz");
        let c: Vec<f64> = origin.split(' ').map(|v| v.parse().unwrap()).collect();
        assert!((c[0] - 0.05).abs() < 1e-9 && c[1].abs() < 1e-9, "{origin}");
        // Ixx of a 100 x 10 x 10 mm bar of 10 g about its centre: m (b^2 + c^2) / 12 = 10 * 200 / 12 g*mm^2 -> kg*m^2.
        assert!((attr(upper, "<inertia ", "ixx").parse::<f64>().unwrap() - 10.0 * 200.0 / 12.0 * 1e-9).abs() < 1e-15);
        // The elbow sits 100 mm from the shoulder frame, in metres.
        let elbow = e.xml.split("<joint name=\"elbow\"").nth(1).unwrap();
        let at: Vec<f64> = attr(elbow, "<origin", "xyz").split(' ').map(|v| v.parse().unwrap()).collect();
        assert!((at[0] - 0.1).abs() < 1e-12, "{at:?}");
        assert!(elbow.contains("<parent link=\"upper\"/>") && elbow.contains("<child link=\"fore\"/>"));
        // Limits are radians: -30..90 degrees.
        assert!((attr(elbow, "<limit", "upper").parse::<f64>().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!((attr(elbow, "<limit", "lower").parse::<f64>().unwrap() + 30f64.to_radians()).abs() < 1e-9);
        // The loose cover is attached to the root so the file is a single tree.
        assert!(e.xml.contains("fixed_cover") && e.xml.contains("<child link=\"cover\"/>"));
    }

    #[test]
    fn a_loose_part_can_be_folded_into_its_nearest_link() {
        let (parts, tree) = arm();
        let mut o = opts(RobotFormat::Urdf);
        o.attach_loose = true;
        let e = export_robot(&parts, &tree, &o).unwrap();
        // The cover (5 mm cube, 0.125 g) is nearest the base (its box spans y = -10..10, the cover y = 27.5..32.5).
        assert!(!e.xml.contains("fixed_cover") && !e.meshes.iter().any(|(n, _)| n == "cover.stl"), "the cover is no longer its own link");
        let base = e.xml.split("<link name=\"base\">").nth(1).unwrap();
        // The base is 20 x 20 x 20 mm = 8 g, plus the cover's 0.125 g.
        assert!((attr(base, "<mass", "value").parse::<f64>().unwrap() - 0.008125).abs() < 1e-9, "{base}");
        let c: Vec<f64> = attr(base, "<origin", "xyz").split(' ').map(|v| v.parse().unwrap()).collect();
        assert!(c[1] > 0.0, "the centre of mass moves toward the cover: {c:?}");
    }

    #[test]
    fn link_meshes_are_in_the_link_frame() {
        let (parts, tree) = arm();
        let e = export_robot(&parts, &tree, &opts(RobotFormat::Urdf)).unwrap();
        let fore = &e.meshes.iter().find(|(n, _)| n == "fore.stl").unwrap().1;
        let m = sculta_core::import::read_stl_bytes(fore).unwrap();
        let bb = m.aabb();
        // The forearm spans x = 100..180 in the world; its frame is at the elbow (x = 100), so 0..80.
        assert!(bb.min.x.abs() < 1e-3 && (bb.max.x - 80.0).abs() < 1e-3, "{bb:?}");
    }

    #[test]
    fn mjcf_nests_bodies_with_hinge_ranges_in_degrees() {
        let (parts, tree) = arm();
        let e = export_robot(&parts, &tree, &opts(RobotFormat::Mjcf)).unwrap();
        assert_eq!(e.model_file, "arm.xml");
        let upper_at = e.xml.find("<body name=\"upper\"").unwrap();
        let fore_at = e.xml.find("<body name=\"fore\"").unwrap();
        assert!(fore_at > upper_at, "forearm is nested inside the upper arm");
        assert!(e.xml.contains("range=\"-30 90\"") && e.xml.contains("type=\"hinge\""), "{}", e.xml);
        assert!(e.xml.contains("<compiler angle=\"degree\""));
        assert!(e.xml.contains("fullinertia="));
    }

    #[test]
    fn bad_input_is_refused() {
        let (mut parts, tree) = arm();
        let mut o = opts(RobotFormat::Urdf);
        o.name = "../evil".into();
        assert!(export_robot(&parts, &tree, &o).is_err());
        assert!(export_robot(&parts, &KinematicTree::default(), &opts(RobotFormat::Urdf)).is_err());
        // Open part.
        parts.get_mut("fore").unwrap().faces.pop();
        let e = export_robot(&parts, &tree, &opts(RobotFormat::Urdf)).unwrap_err();
        assert!(e.contains("not watertight"), "{e}");
    }
}
