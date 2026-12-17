# Roadmap: features for designing articulated and biomimetic robots

Goal: let an agent describe a moving, tendon-driven or compliant machine and have Sculta build it, check it
and hand it to a simulator. Everything here is general CAD; no feature knows about any one design.

Requirements that apply to every phase:

* Rust, in the existing crates (`sculta-core` geometry, `sculta-lang` operators, `sculta-print` checks, MCP and CLI
  surfaces). No new heavy dependencies.
* Speed and memory are features. Each phase adds a test with a size or time bound, and reuses the existing
  prepared-mesh caches instead of rebuilding BVHs.
* Synthetic meshes in repo tests only.

## Phases (in dependency order)

| # | Feature | Builds on | Done when |
| --- | --- | --- | --- |
| 1 | **Mass properties**: volume, centre of mass and inertia tensor per part and per assembly, from a density per part or material | `MeshInvariants::signed_volume`, scene parts | Exact for box, sphere, cylinder within 0.1%; assembly sums with the parallel-axis theorem; MCP tool and CLI flag |
| 2 | **Kinematic tree**: named joints (revolute, prismatic, fixed) with parent, child, origin, axis and limits; evaluate a pose | `Scene` parts, `PolyMesh::pivot` | A pose moves a joint's whole subtree rigidly; limits clamp; cycles and unknown parts are rejected |
| 3 | **Swept-motion clearance**: sample each joint over its range, report the first collision angle and the minimum gap over the sweep | 2, `clearance_prepared` | A hinge that clashes at 40 degrees is reported at 40 degrees; a clear hinge passes; one BVH build per part, not per sample |
| 4 | **URDF and MJCF export**: tree, masses, inertias, limits, one STL per link | 1, 2 | Output parses back to the same tree and masses; round-trip test |
| 5 | **Tendon and cable routing**: sweep a channel along a spline, enforce a minimum bend radius, fillet the eyelets, subtract from parts, check clearance to neighbours | `sweep`, `fillet_mesh`, boolean | A path tighter than the radius is refused; the channel cut leaves a watertight part |
| 6 | **Split with keys and fasteners**: cut a part by a plane, add alignment keys, bolt holes and heat-set bosses | boolean, `setback_mesh` | Halves re-union to the original within tolerance; keys fit with the stated clearance |
| 7 | **Compliant and graded structure**: variable-thickness shells, density-graded lattices, flexure and living-hinge generators, thickness map | `lattice_mesh`, `offset_mesh`, wall check | Lattice stiffness grades monotonically with the field; the thickness map matches the wall check on a box |
| 8 | **Fit helpers**: auto-clearance for pin and hole pairs, print compensation, conforming shell wrap | `setback_mesh`, `glue_plate` | A pin and hole pair gets exactly the requested clearance after compensation |

**Status:** phases 1 to 6 are built, 7 and 8 mostly (graded lattice, living hinge, compensated pins and holes) (see `reference/robot-tools.md`); variable-thickness shells, the thickness map and the conforming wrap are open.

Phases 1 to 4 are the spine: they make a design simulatable. Phases 5 to 8 can be done in any order after that.

## Surfaces

Each feature gets: a function in `sculta-core`, a pipe operator in `sculta-lang`, an MCP tool argument or tool, and a
section in `docs/reference/`. Checks (3, parts of 5 to 8) also join `sculta-print check` as opt-in flags, off by
default so existing reports do not change.
