# Roadmap: multi-material hybrid robots with embedded components

Goal: let an agent describe a robot that mixes a biological shape with machinery (a rigid skeleton, drop-in
electronics and wiring, and soft fat and skin layers over the top) and have Sculta build it, check that it can be
printed and assembled, and hand it to the printer and the simulator. Nothing here knows about any one design.

This extends [robotics-roadmap.md](robotics-roadmap.md), which covers the rigid skeleton (mass, joints, swept
clearance, URDF, routing, split, fit, thickness).

Requirements that apply to every phase:

* Rust, in the existing crates. No new heavy dependencies.
* Speed and memory are features. Every phase adds a test with a time or size bound and reuses the prepared-mesh
  caches.
* Synthetic meshes in repo tests only. No data from any real design.
* New checks are opt-in and leave existing reports unchanged.

## Printer-agnostic by design

The printer is a separate project, so no phase assumes a particular machine. Instead the checks read a
**printer capability profile** (an extension of the existing print profiles) with sensible defaults:

* pause and resume at a layer height (yes/no, and how it is signalled in 3MF or G-code)
* number of material slots or tools, tool-change time and purge volume
* per-material minimum wall, minimum feature, bridge span, and which pairs bond
* nozzle sizes and layer heights, build volume

B2 and B7 report "not insertable" or "needs N swaps" against whatever profile is loaded. When the printer is
designed, its numbers go into a profile and every check follows, with no code change. Until then the defaults
describe a generic pause-capable multi-material printer, and a profile with `pause: false` makes B2 report which
cavities could not be filled.

## Tooling the printer project will probably need from Sculta

The intended printer is not a conventional one: a booth that deposits with a variable thermal energy source, picks
and places parts from external component pods or CNC stations, uses several articulated arms with swappable tools,
and may flood the build volume so silicone can be printed in a support bath. Sculta stays a geometry and
checking tool, not a slicer or a controller, but these are the things it can supply. They are outline only; none is
scheduled until the printer's process list is firmer.

| Need | What Sculta would provide | Reuses |
| --- | --- | --- |
| **Process per region** | Every region of a part is tagged with how it is made: deposit (with a material and an energy setting), place (a component), machine (a CNC finish) or flood (cast or suspended-bath fill). One scene can carry all four | B4 layer stack, scene materials |
| **Placement poses** | For each embedded component: its pick pose, approach direction, insertion path and final pose, in the part's frame, ready for an arm planner | B1, B2 |
| **Arm reach and tool access** | Check that a tool of a given shape can reach a surface along a straight or swept approach without hitting the part, the pods or other arms | swept clearance, kinematic tree |
| **Machining access** | For regions flagged as machined, report which surfaces a cutter of a given radius and length can reach, and what stays unreachable | distance field, offset |
| **Flood and bath checks** | For a part printed inside a bath: trapped-air pockets that need a vent, thin parts that float or deflect, closed hollows that cannot fill | wall check, thickness map |
| **Thermal budget** | Per-region wall and mass figures that a process planner can turn into dwell and cooling estimates, plus a flag where an embedded component would be heated beyond its limit | mass properties, B1 |
| **Machine-readable plan** | One export (JSON, alongside the 3MF) listing regions, materials, processes, order, placements and pause points | B7, B9 |

Design rule: all of these hang off the printer capability profile and the process tags. Adding a new printer process
means adding a tag and a profile section, not new geometry code.

## Phases

| # | Feature | Builds on | Done when |
| --- | --- | --- | --- |
| B1 (built: `pocket` feature) | **Component library and pockets**: a component is a mesh or an envelope (box, cylinder) with mass, clearance, keep-out and connector faces. `pocket` subtracts an inflated copy from a host part | `fit`, boolean, `offset_mesh`, mass properties | A servo envelope cut into a block leaves the stated clearance on every side; a pocket that breaks through the host is refused; the component keeps its own mass |
| B2 (built: `insertion` check on every pocket) | **Insertability and pause layer**: find the insertion direction, sweep the component along it, report the pause height and whether the cavity is open from above at that layer | B1, swept clearance, slicing | A cavity open to the top is insertable and gets a pause height; a cavity with a closed roof or a bridged top is reported as not insertable, with the blocking face |
| B3 (built: `harness` command, `print_harness` tool; strain-relief clamps not yet) | **Wire harness routing**: branching routes, wire types with their own bend radius, a fill ratio per channel, connector keep-outs, strain-relief clamps, slack needed across a joint range | `route`, B1, swept clearance | A branch tighter than the bend radius is refused; a channel over its fill ratio is reported; the slack across a joint sweep equals the path-length change |
| B4 (built: `layers` command, `print_layers` tool) | **Layer stack**: generate skin, fat and structure as separate solids from a surface, each with its own thickness (graded) and material | `wrap`, `shell`, thickness map, scene materials | The layers nest without gaps or overlap; their volumes sum to the filled region; each exports as its own 3MF object with its material |
| B5 (built: `interface` command with posts, rails, post grids, rail rows and woven gyroid patches; two-sided weave can follow a curved rigid surface; infill with two-sided and perforations not yet) | **Dissimilar-material interfaces**: dovetails, perforations and anchor posts on the boundary between rigid and soft; a bond table in the print profiles; a check for unbonded interfaces | B4, `fit`, profiles | An interface with no lock and a non-bonding pair gets a warning; adding anchors clears it; features below the material's minimum size are flagged |
| B6 (built: `--inserts` on mass and robot, `stiffness` command) | **Mass and stiffness with components**: per-component mass and density overrides, centre of mass with inserts, effective stiffness for lattices and soft layers | mass properties, graded lattice, B1, B4 | An insert shifts the assembly centre of mass by the exact amount; URDF output uses the new masses; lattice stiffness grades monotonically |
| B7 (built: `plan` command, `print_plan` tool) | **Multi-material print plan**: swap and purge estimate per layer, material order, drain holes for hollow and support-filled cavities, tear checks on thin soft walls | `ams_swap_count`, B4, B5, wall check | Swap count and purge volume match a hand count on a two-material box; a closed hollow gets a drain-hole warning; a soft wall under the tear limit is flagged |
| B8 (built: `skin` command, `print_skin` tool) | **Skin over motion**: sample the joint range and report skin stretch ratio and bunching on the surface, plus anchor points | B4, kinematic tree, swept sweep | A skin over a hinge reports stretch growing with the angle; a clear skin passes |
| B9 (built: `assembly` command, `print_assembly` tool) | **Assembly order and access**: dependency graph over parts, inserts and fasteners; screw access; a valid build order | kinematic tree, B1, B2 | A part buried behind another is reported with the order that frees it; a fastener with no tool access is flagged |
| B10 (built: `tests/hybrid_finger.rs`; the chain takes about a second and under 10 MB a step; two bugs found and fixed) | **Synthetic hybrid fixture and benchmarks**: a tendon-driven finger with a servo pocket, a wire branch, skin and fat, built entirely by the new tools | all above | One script builds and checks it end to end inside the time and memory bounds; finds and fixes real bugs |

## Order

Smallest useful set first: **B1, B2, B4** turn the existing tools into a design that can actually print with parts
dropped in and soft layers on top.

1. B1, B2 (embedded components).
2. B4, then B5 (layers and interfaces).
3. B3 (harness), B6 (mass with components).
4. B7 (print plan), B9 (assembly).
5. B8 (skin over motion), last because it needs B4 and the joint sweep working together.
6. B10 runs alongside from B2 onward, to catch bugs early, and closes the plan.

## Surfaces

Each feature gets a function in `sculta-core`, a pipe operator in `sculta-lang` where it fits, an MCP tool argument
or tool, a CLI subcommand and a section in `docs/reference/`. Checks (B2, B5, B7, B8, B9) also join
`sculta-print check` as opt-in flags.

## Out of scope for now

* Soft-body simulation and muscle bulge under load (research, not CAD).
* Fine skin texture below the printer resolution.
* Printed conductive traces, until a conductive material is confirmed.
