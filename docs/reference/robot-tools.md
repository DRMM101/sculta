# Robot design tools

Four commands in `sculta-print` (and matching MCP tools) for articulated designs: mass properties, a joint tree,
swept-motion clearance, and URDF/MJCF export. They all work on a multi-part scene (a GLB or a Sculta script) in
which the parts sit in their **rest pose**.

## Joint file

```json
{
  "joints": [
    { "name": "shoulder", "type": "revolute", "parent": "base", "child": "upper",
      "origin": [0, 0, 0], "axis": [0, 0, 1], "lower": -30, "upper": 90 },
    { "name": "slide", "type": "prismatic", "parent": "upper", "child": "cart",
      "origin": [0, 0, 0], "axis": [1, 0, 0], "lower": 0, "upper": 20 }
  ]
}
```

* `type`: `revolute` (degrees, limits required), `continuous` (degrees, no limits), `prismatic` (mm, limits
  required) or `fixed`.
* `parent` and `child` are part names. `origin` and `axis` are in **world coordinates at the rest pose** (mm).
* Each part may be the child of one joint only, there must be no cycles, and unknown fields are rejected.
* A joint moves its child and everything below it. Moving joint `j` to value `q` rotates (or slides) the child
  subtree about the rest-pose joint axis, then carries it along with its parent's own motion.

## `mass`

```bash
sculta-print mass scene.sculta --density 1.24 --part-density bone=1.9 --json
```

Exact volume, centre of mass and inertia tensor of each closed part, and of the assembly, from the meshes (no
sampling). Units in the output: cm³, grams, mm, g·mm², inertia about each body's own centre of mass in the model axes.
Density comes from `--material`, `--density`, or `--part-density name=value` (g/cm³). Open or empty parts are skipped
with a warning, and the report warns when parts' bounding boxes overlap (overlapping solids are summed, not
unioned). MCP: `print_mass`.

## `sweep`

```bash
sculta-print sweep scene.sculta --joints joints.json [--joint elbow] [--steps 36] [--min-gap 0.5] \
    [--ignore base:upper] [--json]
```

Moves one joint (or every non-fixed joint) through its range and checks the moving parts against all static parts.
For each pair that collides, or comes closer than `--min-gap`, it reports the closest approach and the first joint
value above and below rest where the violation starts (refined by bisection to about 1% of a step). A pair that
already violates at rest is marked `violates_at_rest` and given no onset value; pass `--ignore a:b` for parts that
overlap by design. Exit code `0` if every sweep is clear, `3` if any collides. MCP: `print_sweep`.

Cost: static parts are prepared once; each sample flattens the moving parts. About 1M faces in three parts, 37
samples plus bisection: 4.3 s and 0.57 GiB including load.

## `scene` (`sculta-print scene`, MCP `print_scene`)

Lists the parts of a scene so nothing about it is guessed: each part's name, bounding box (`min`, `max`, `size`, `centre`, mm, world), face count, whether it is watertight and its volume, and the box of the whole scene. Read joint origins, route points, sites and keep-outs from it. An unknown part name in any tool now answers with the scene's part names.

Part lists take `prefix*` patterns as well as exact names: `print_plan` (`materials[].parts`, `unprinted`), `print_skin` (`under`), `print_harness` (`parts`), `clearance_exemptions` (`part_a`, `part_b`), `print_scene` (`filter`) and `print_assembly` (`groups`). A pattern that matches no part is an error that lists some of the scene's part names. `print_scene` also reports `total_parts` and `families` (counts by name prefix: `finger_1` and `finger_12` are family `finger`); `names_only`, `filter` and `limit` keep its answer short for scenes of thousands of parts.

## `joints` (`sculta-print joints`, MCP `print_joints`)

Checks a joint tree against the geometry and reports the static load each joint holds, before the joints are trusted by `sweep`, `robot`, `skin`, `harness` and `assembly`.

```sh
sculta-print joints scene.sculta --spec joints.json     # {"joints": {...tree...}, "density_g_cm3": 1.1, "gravity": [0,0,-1]}
```

- **Placement.** `origin_to_parent_mm` and `origin_to_child_mm` are how far the joint's origin is from each part's surface (0 when it is inside or touching). Past `tolerance_mm` (default 2) a warning says the joint should sit where the two parts meet, and the check fails (exit 3, `ok: false`).
- **Load.** `carries` is the child and everything below it in the tree, with its mass from the mass model (inserts included). `samples` give the holding torque (N*mm) of a rotating joint at 21 poses across its range (a continuous joint over a full turn), or the force (N) along a sliding joint's axis; `peak_load` and `peak_at` are the worst of them. Gravity is `gravity` (default straight down). Other joints are held at their rest pose.
- **Loose parts.** Parts no joint mentions (skin, fat, covers) are counted in the load of the link nearest to them (`attach_loose`, default true), so a cover rides the arm it sits on; false counts only the joint tree's own parts.
- **Actuators.** `actuators: [{joint, max_torque_nmm | max_force_n | tendon_force_n with moment_arm_mm}]` says what drives each joint (a tendon's moment arm is in the harness slack report). Each joint then reports `actuator_limit` and `margin` (limit over peak load); a margin under `safety_factor` (default 1) is a warning and fails the check. Loads are N*mm (N for a slide).
- **Limits.** Static load only: no inertia, friction or motion. A range of more than 360 degrees is flagged.

## `diff` (`sculta-print diff`, MCP `print_diff`)

Compares two saved reports (the JSON any print tool printed) after an edit, so an agent sees what the edit changed without re-reading each report.

```sh
sculta-print plan scene.sculta --spec plan.json > before.json   # edit the design...
sculta-print plan scene.sculta --spec plan.json > after.json
sculta-print diff before.json after.json                        # exit 3 when something got worse
```

Lists line up by `name`, `part`, `joint`, `segment`, `id` or `step`, so a reordered list still compares; other lists go by index. A number counts as changed past `--rel-tol` (default 0.01 of the before value) or `--abs-tol` (default 1e-9). A change is flagged `worse` when a key where more is worse rises (swaps, purge, print time, mass, stroke, extra wire, thin-wall counts, peak joint load) or one where less is worse falls (clearance, bend radius, wall thickness), or when `ok` goes from true to false; worst first, with keys added and removed listed. The key lists are fixed; a key it does not know is reported as changed but never as worse. Nothing is recomputed.

## `robot`

```bash
sculta-print robot scene.sculta --joints joints.json --out-dir out --format urdf --name arm --density 1.24
```

Writes `out/<name>.urdf` (or `.xml` for `--format mjcf`) and `out/meshes/<part>.stl`. One link per part with mass,
centre of mass and inertia from the closed mesh; one joint per entry. Each link's frame is at its parent joint's
origin with the world axes (the root is at the world origin), and its STL holds the geometry in that frame, in mm
(the model scales it by 0.001). Units are SI; URDF limits are radians and metres, MJCF angles are degrees. Parts no
joint mentions are fixed to the root. URDF needs effort and velocity limits: `--effort` (default 100) and
`--velocity` (default 10). Open parts are refused. MCP: `print_robot` (writes only inside the server's roots).

Parts that no joint mentions (skin, fat, a cover) are fixed to the root link by default, which puts their mass in the wrong place whenever the joints move. `--attach-loose` (MCP `attach_loose`) folds each into the link nearest to it (touching counts as nearest; ties go by name): its mass and inertia are combined into that link and its mesh is merged into the link's mesh. A skin that spans a joint still goes whole to one link.

## Tendon and cable routing (`sculta-print route`, MCP `print_route`)

Cuts round channels for tendons or cables out of a part.

```
sculta-print route finger.sculta --routes routes.json --out finger_cut.stl --unit mm [--part <name>]
```

`routes.json` is a list; every field is required and unknown fields are rejected:

```json
[{"name": "flexor", "points": [[-30,0,0],[0,4,0],[30,0,0]], "radius": 1.5, "min_bend_radius": 6}]
```

- The path is a smooth curve through every waypoint (mm, world coordinates). Extend the end points past the part surface so the channel exits it.
- `radius` is the channel radius (the cable plus running clearance). `min_bend_radius` must be at least `radius`.
- A path whose tightest bend is under `min_bend_radius` is refused with the measured radius, and nothing is written.
- A channel that does not touch the part, or a cut that leaves a non-closed solid, is an error.
- Output is the cut part as STL, plus a JSON report of each route's length and tightest bend (null for a straight run).
- Wall thickness around a channel is not checked here; run `sculta-print check` on the output. To round the eyelets, apply `fillet` before cutting or run the fillet operator on the result.


## Split with keys (`sculta-print split`, MCP `print_split`)

Cuts a part along a plane so it fits the bed, with alignment features.

```
sculta-print split thigh.sculta --spec spec.json --out-dir pieces --unit mm [--part <name>]
```

```json
{"plane": {"point": [0,0,0], "normal": [1,0,0]},
 "keys": [{"kind": "pin", "at": [0,0,0], "radius": 3, "depth": 6},
          {"kind": "bolt", "at": [0,6,0], "radius": 1.6, "depth": 8}],
 "clearance": 0.25}
```

- Half A is on the side the normal points to; output is `half_a.stl` and `half_b.stl`.
- `pin`: a round pin on A reaching `depth` into B, and a socket in B of `radius + clearance`, `depth + clearance` deep. `clearance` defaults to 0.2 mm and is the exact radial gap.
- `bolt`: a hole of `radius` going `depth` into each half. For a heat-set insert, use the insert's hole size.
- Positions are projected onto the plane. A key that is not inside the part, a plane that misses it, an unknown kind, or a half that is not a closed solid is an error and nothing is written.
- Without keys the two halves' volumes sum to the original.


## Compliance and fit features (`sculta-print features`, MCP `print_features`)

Applies a list of steps, in order, to one part and writes the result as STL.

```
sculta-print features link.sculta --spec spec.json --out link_out.stl --unit mm [--part <name>]
```

```json
{"ops": [
  {"op": "hole", "at": {"point": [0,0,10], "normal": [0,0,1]}, "radius": 2, "depth": 8, "clearance": 0.2, "compensation": 0.1},
  {"op": "pin",  "at": {"point": [8,0,10], "normal": [0,0,1]}, "radius": 2, "length": 6, "compensation": 0.1},
  {"op": "living_hinge", "at": {"point": [0,0,10], "normal": [0,0,1]}, "along": [0,1,0], "length": 34, "width": 2, "depth": 6},
  {"op": "graded_lattice", "cell": 6, "strut": 1.0, "strut_end": 2.4, "axis": 2}
]}
```

A site is a point on the surface and the normal pointing out of the part. Every field is checked; unknown fields are rejected, and a feature that is not on the surface is an error with nothing written.

- `hole`: a blind hole. `radius` is the size you want after printing; the modelled radius is `radius + clearance + compensation`, because printed holes come out small.
- `pin`: modelled at `radius - compensation`, because printed pins come out fat. A pin with radius 2 and a hole with radius 2 and clearance 0.2, both with compensation 0.1, print 0.2 mm apart radially. The step report gives the modelled radii.
- `living_hinge`: a straight groove `length` x `width`, `depth` deep, leaving the remaining thickness as the web that bends. A groove that cuts through the part is refused.
- `graded_lattice`: lattice infill whose strut thickness runs linearly from `strut` to `strut_end` along `axis` (0 x, 1 y, 2 z); thicker is stiffer. Optional `shell`, `kind` (`cubic` or `gyroid`) and `voxel`.

- `shell`: hollows the part to a wall that runs from `t_start` to `t_end` along `axis` (default 2, z). The void is closed inside, so add a drain hole (`hole` op) for resin or powder printing. Wall must be at least about 3 voxels.
- `wrap`: a sleeve following the part's outside, from `gap` to `gap + thickness` off the surface. It closes around the part; split it with `split` to get a cover that can be fitted.

### Pockets for drop-in components (`pocket`)

`{"op":"pocket","at":{"point":[0,0,10],"normal":[0,0,1]},"component":{"name":"servo","envelope":{"kind":"box","size":[10,6,4]},"mass_g":9},"spin_deg":0,"recess":0,"clearance":0.2,"min_wall":1}`

Cuts a pocket the shape of the component's envelope, `clearance` mm bigger on every side, straight down from the
surface so the part can be pushed in along the normal. Envelope is a `box` (`size` = across, along, height; height
runs along the normal) or a `cylinder` (`radius`, `length`). `recess` sets how far below the surface the
component's top sits. Round pockets are circumscribed, so the true circle always fits. The step refuses a pocket
that leaves less than `min_wall` mm of material around or under it (too near an edge, too deep, or off the part)
and reports the component's name, mass, centre and insertion direction under `placed`. The wall test assumes a
roughly flat surface at the site. Insertability along a path and the pause layer come in the next roadmap phase.

#### Can it be filled? (insertion check)

After every op has run, each pocket is re-checked against the finished part: the component is swept straight out along its insertion direction and any material in the way is measured.

- Clear path: `insertion.mode` is `after_print`. Push the component in once the print is done.
- Blocked path (a later `wrap`, `pin` or similar closed it): `insertion.mode` is `pause_layer`. The step gives `pause_z_mm` (the top of the seated component above the bed) and `pause_after_layer`. The printer stops there, the component is dropped in, and printing carries on over it.
- A blocked pocket is refused if the printer cannot pause, or if its opening is more than about 45 degrees off the build direction (it cannot be dropped in at a pause). The refusal names the component and how far along the way in the material starts.

Set the print with an optional top-level `build` in the spec: `{"build_dir": [0,0,1], "layer_height": 0.2, "pause": true}` (these are the defaults). An opening that faces the bed is flagged in `insertion.notes` because it needs support under it.

Limits: the pause height assumes the part's lowest point along the build direction is the bed, and the check treats the component as its envelope, not its real shape.

## Layer stack (`sculta-print layers`, MCP `print_layers`)

Cuts one body into concentric layers, outermost first: for example skin, then fat, then the structure left inside. Each is a separate closed solid.

```json
{ "layers": [
    { "name": "skin", "t_start": 1.0 },
    { "name": "fat", "t_start": 2.0, "t_end": 4.0, "color": [250, 226, 150] } ],
  "core": "structure", "axis": 2, "voxel": 0.5 }
```

```
sculta-print layers body.sculta --spec layers.json --out-dir out --unit mm
```

- `t_start` is the layer's thickness at the low end of the part along `axis`; `t_end` (default the same) is at the high end, so a layer can thicken along the part.
- All layers are cut from one distance field, so neighbours share their boundary. The report gives each layer's volume and `filled_pct`, the layers' total as a share of the body (about 100 when they nest without gaps or overlap).
- Writes `<n>_<name>.stl` for each layer (outermost first, then the core) and `layers.3mf` with every layer as its own object and material. Names are reduced to plain file-name characters.
- Limits: layers follow the outer surface, so a layer follows the part's shape rather than a separate internal structure; the outer layers are hollow shells, so print them as shells or bond them to what is inside (see the roadmap, B5); voxel size sets the accuracy (a layer thinner than about three voxels comes out rough).

## Rigid-to-soft interfaces (`sculta-print interface`, MCP `print_interface`)

Two solids of different materials that are printed touching (for example a rigid frame and a soft skin, two parts of one scene) need something to hold them together. This command adds mechanical locks and checks the join.

```json
{ "rigid": "frame", "soft": "skin", "bonds": false, "min_feature": 0.4,
  "anchors": [
    { "kind": "post", "at": { "point": [0,0,0], "normal": [0,0,1] }, "shaft_radius": 1, "head_radius": 2, "length": 4, "head_length": 1 },
    { "kind": "rail", "at": { "point": [10,0,0], "normal": [0,0,1] }, "along": [0,1,0], "neck": 2, "head": 4, "depth": 3, "length": 20 } ] }
```

```
sculta-print interface pair.sculta --spec interface.json --out-dir out --unit mm
```

- The site is a point on the rigid solid's surface with the normal pointing into the soft solid. A `post` is a mushroom (wider head); a `rail` is a dovetail running along `along`.
- The lock grows out of the rigid solid and the same shape is taken out of the soft one, so the two still meet exactly. A head not wider than its shaft, a site off the rigid surface, or a soft solid too thin to receive the lock is refused.
- The report gives `contact_area_mm2` and a `status`: `no_contact`, `bonded` (the pair is listed as bonding with `bonds: true`), `locked`, or `unbonded` (touching, not bonding and no lock: it warns). Locks smaller than `min_feature` are flagged.
- Unknown material pairs are treated as not bonding. Writes `rigid.stl` and `soft.stl`.
- Limits: contact is sampled (three points per triangle) within `touch_tol`; the check does not test how strong a lock is; perforations through a thin rigid wall are not built yet.

### Woven blends and patterns

Different sizes and shapes of interface want different locks. All of these go in the same spec and can be mixed.

| Use | Spec key | What it does |
|-----|----------|--------------|
| A single lock | `anchors` | One `post` or `rail`, placed exactly. |
| Small or thin patch, soft side only a few mm deep | `patterns` | `posts_grid` (a grid of mushroom posts) or `rails_row` (parallel dovetail rails, best when the pull is across the rails). The pitch must clear the head size. |
| Larger patch with room for the soft side | `blends` | A woven gyroid patch: solid rigid at the surface, thinning to nothing `depth` mm into the soft side. Both materials run through the patch as connected networks, so the soft one is held by shape, not glue. |

```json
"blends": [ { "at": { "point": [0,0,0], "normal": [0,0,1] }, "shape": "rect", "size": [20, 20],
              "cell": 6, "depth": 6, "voxel": 0.5 } ]
```

- A round patch uses `"shape": "round", "radius": 8`. `depth` must be at least one cell; the soft solid must fill the whole patch at least `depth` deep, or it is refused (a weave that would poke out of the soft solid is not allowed).
- **Depth scales with size.** Leave `depth` out and it is `depth_ratio` (default 0.4) times the patch's smaller width, never under one cell: a 20 mm patch gets 8 mm, a 40 mm patch 16 mm. A bigger muscle pulls harder and needs a deeper anchor; set `depth` yourself to override.
- **Soft into hard.** `rigid` and `soft` only say which part grows into which. Swap them and the soft part grows posts, rails or a weave into the hard one (a tendon into bone). Two calls, one each way, give a two-sided join.
- **Into infill.** When the soft part has gyroid infill (from `graded_lattice`), add `"infill": {"cell": 6, "strut": 2.0, "origin": [x, y, z]}` to the blend. The weave then uses the infill's cell and counts its phase from `origin` (the lowest corner of the box the infill was cut from; default the soft part's own box), and it ends where the rigid network meets the infill sheet, so the anchor runs into the infill with no step. The fill check then only needs some soft material in the patch, because infill is mostly air. Grade the infill thicker toward the bone with `graded_lattice`'s `strut_end`. With `two_sided` too, the same field runs across the interface centred on the infill sheet (rigid wraps it less going out, soft fingers reach back into the bone); the weave is refused if the sheet is thinner than two voxels. Total volume is not conserved there (the rigid network fills air as well as soft), so that check is skipped; the soft network ends a voxel under the interface in a thin sheet that runs two voxels up inside the infill sheet (nested surfaces, no shared face), so it unions into the infill and the soft fingers become part of it.
- **Both ways in one pass.** Add `"two_sided": true` (and optionally `"back_depth": mm`, default the same as `depth`). One gyroid field then runs across the interface, from all rigid `back_depth` inside the rigid solid to all soft `depth` inside the soft one. Rigid fingers thin out into the soft side and soft fingers thin out into the rigid side, the two are about half and half at the old interface, and there is no flat plane left to peel along. Material only trades places, so the total volume is unchanged (checked). It needs a solid soft side of at least `depth` and a rigid side of at least `back_depth` under the whole patch, or it is refused. The report's `back_depth_mm` is set for these. `rigid_share_pct` is the share of the soft-side slab that ended up rigid (about 18% here, since the network starts at half at the plane).
- **Curved bone.** Add `"follow_surface": true` to a two-sided blend and the depth is measured from the rigid solid's real surface (a signed distance field) instead of the flat plane at the site, so the weave hugs a rounded bone or a sloped face. The patch outline is still the flat footprint along the normal. The rigid surface must lie within `depth` of the site plane (and within half of the larger of `depth` and `back_depth` below it) over the whole footprint, the rigid part must stay solid for twice `back_depth` along the normal under it (checked at 49 points; the distance field takes the nearest face for depth, so a thinner plate is refused), and the soft side must fill the footprint to `depth` above the surface. The volume match is held to a sliver of 2% of a voxel over the footprint, which still refuses a soft side about a tenth too shallow. A voxel coarser than a quarter cell is refused. It needs `two_sided`; the sampling box is half the larger depth taller each way, and the distance field costs one extra pass.
- The status becomes `blended`. Each blend reports `volume_mm3` moved and `rigid_share_pct` (about half for a full-depth weave).
- A cell under four times `min_feature`, or a voxel coarser than a sixth of a cell, produces a warning.
- Limits: a weave takes the surface as flat across the patch unless `follow_surface` is set, which measures depth from the rigid surface for one-sided and two-sided weaves (not tried with a one-sided infill weave); the weave's strength is not tested; a two-sided weave keeps only the part of each network joined to the interface: the soft fingertips that thin out inside the bone and the rigid tips that thin out in the soft side are dropped rather than left as sealed pockets or floating lumps, and with infill a plate of bone skin cut loose by the stitch sheet is removed, so the bone stays one shell; the one-sided weave drops its loose rigid tips the same way. A mix-ratio map for printers that can blend per voxel, are not built.

## Wire harness (`sculta-print harness`, MCP `print_harness`)

Routes bundles of wires through channels in the parts. It extends tendon routing (`route`) with wire types, branches, a fill ratio, connector keep-outs and slack across a joint.

```json
{ "wires": [ { "name": "power", "diameter": 1.0, "min_bend_radius": 6 },
             { "name": "signal", "diameter": 0.5, "min_bend_radius": 3 } ],
  "segments": [
    { "name": "trunk", "points": [[-55,7,0],[-20,7,0],[20,7,0],[55,7,0]],
      "wires": [ { "wire": "power", "count": 2 }, { "wire": "signal", "count": 4 } ],
      "joint": "elbow", "moves_part": "lower", "moving_from": 2 },
    { "name": "spur", "join": { "parent": "trunk", "at": 0.3 }, "points": [[0,0,0],[-5,3,0],[8,12,0]],
      "wires": [ { "wire": "signal", "count": 2 } ] } ],
  "keep_outs": [ { "name": "plug", "centre": [-20, 2, 0], "radius": 2 } ],
  "joints": { "joints": [ ... ] }, "max_fill": 0.4 }
```

```
sculta-print harness arm.sculta --spec harness.json --out-dir out --unit mm
```

- **Channel size.** Left out, a segment's `radius` is sized so the wires fill `max_fill` (default 0.4) of the channel, plus `clearance` (default 0.3 mm). Given, a radius that puts the fill over `max_fill` is refused and the report names the radius that would work.
- **Bend.** The stiffest wire in a segment sets its minimum bend radius. A path tighter than that is refused, naming the wires' limit.
- **Branches.** A segment with `join` leaves its parent at `at` (0 to 1 along it). Its first point is replaced by the junction, and it starts with a short run back along the parent, so the turn off the trunk has to respect the bend radius. The report gives `branch_angle_deg`.
- **Keep-outs.** A sphere around a connector body; a channel passing closer than its own radius plus the keep-out's is refused, unless the segment lists the keep-out in `ends`.
- **Slack across a joint.** Give `joint`, `moves_part` and `moving_from` (waypoints from that index on move with the part), plus a `joints` tree. The joint is swept over its range and the path re-routed at every step: `extra_needed_mm` is how much longer the wire gets than at rest, `excess_to_absorb_mm` how much shorter, and `tightest_bend_mm` the tightest bend met in the sweep (a sweep that forces a bend tighter than the wires allow is refused). A wire running through the joint axis only gets shorter; one offset from it needs extra. `moment_arm_mm` is how far the length changes per radian of a rotating joint (per mm of a sliding one), averaged over the range, `peak_moment_arm_mm` the largest over any step, and `stroke_mm` the wire pulled through (longest minus shortest): tendon force times the moment arm is the joint torque.
- Writes each cut part as `<n>_<name>.stl`. A channel that misses a part leaves it alone; if no channel touches any part the call is refused.
- **Widening for motion.** `"widen_for_motion": true` (with `widen_steps`, default 6) cuts one tube around the wire's path at rest and at poses across each joint's range, instead of the rest-pose channel alone. Each pose's path is taken back into the frame of the part it is cut from (the moving part moves with the joint), so the wire's path through the whole motion has room where it leaves the fixed part and enters the moving one. The tube comes from one distance field (surface within about half a voxel of the exact tube, voxel a sixth of the radius), because tubes that differ by a hair do not union reliably as meshes. The segment report gives `widened_poses`. Off by default; when on, the channel is the voxel tube, not the exact round one. If the swept tube breaks through a part's wall the cut is refused with a hint.
- **Strain-relief clamps.** `"clamps": [{"segment": "trunk", "at": 0.2, "length": 4, "grip": 0.12}]` leaves a ring of material in the channel that squeezes the bundle (its diameter, taken as wires packing 80% of a circle, reduced by `grip`) over `length` mm, so a pull on the wire is held there and does not reach the connector. It needs a straight run (the run must not leave the line by more than 0.05 mm across the pinch), must fit on the segment, and is refused if the channel is already as tight as the squeezed bundle, if `grip` is over 0.4, or where the wire moves with a joint. On a segment widened for motion, a clamp is accepted on the fixed run that every sampled pose shares (it must lie on the same straight line at every pose) and is taken out of the cutter of the parts that do not move with the joint; nearer the joint it is refused with the offset reported. A warning says when the bore is under 80% of the widest wire's radius. `taper` (mm, default 0) ramps the bore in over that distance at each end instead of a square step, so the insulation is not cut by an edge; the ramps lie inside `length` and 0.5 mm of full grip must remain. The report lists each clamp's bore and position.
- Limits: channels are cut at the rest pose only unless widened (the swept channel is the union of the sampled poses, so a pose between samples can poke out a little at tight bends); printed connector pockets are not built (use `pocket` for a connector body); wire stiffness and friction are not modelled.

## Inserts in the mass model, and stiffness estimates

### Inserts (`--inserts`, `inserts`)

A component seated in a pocket adds mass the part's own volume does not have. List the components in a JSON file and pass it to `mass` or `robot` (`--inserts inserts.json`; MCP `inserts`):

```json
[ { "part": "upper",
    "component": { "name": "battery", "envelope": { "kind": "box", "size": [20, 8, 6] }, "mass_g": 5 },
    "centre": [80, 0, 0], "axis": [0, 0, 1], "spin_deg": 0 } ]
```

- `centre` and `axis` come from the pocket's report (`placed.centre` and `placed.insert_dir`). The component is taken as a solid of its envelope with its mass spread evenly, so its inertia is the closed form for a box or cylinder, turned to its axis and spin (the same frame the pocket is cut in).
- Its mass, centre and inertia are folded into the part exactly: masses add, the centre is mass-weighted, inertia moves by the parallel-axis theorem. `mass` reports `insert_mass_g` and the insert names; `robot` gives the link the new mass, centre and inertia in the URDF or MJCF.
- An insert naming a part that is not there, or with no mass, is refused.

### Stiffness (`sculta-print stiffness`, MCP `print_stiffness`)

Needs no geometry. Compares graded lattices and layer stacks:

```json
{ "lattices": [ { "name": "muscle", "kind": "gyroid", "cell": 6, "strut": 0.8, "strut_end": 2.0, "e_solid_mpa": 2000 } ],
  "layers": [ { "name": "bone", "thickness": 2, "e_mpa": 1000 }, { "name": "fat", "thickness": 4, "e_mpa": 10 } ] }
```

- **Lattice:** the solid fraction is measured on the same implicit the lattice geometry is cut from, at points along the grade. Effective modulus is `E_solid x fraction / 3` for a cubic lattice loaded along a strut (exact for ideal struts) and `E_solid x fraction^1.5` for a gyroid sheet, which is an estimate. Set `scale` and `exponent` to replace either law once you have a measurement. The report gives the modulus along the grade (slices in series, so the softest end dominates), across it (side by side, the mean) and whether the grade is monotonic.
- **Layers** (bottom to top, perfectly bonded): through-thickness modulus (series), in-plane modulus (side by side), the neutral axis and the flexural rigidity per mm of width, N*mm^2 per mm.
- These are design estimates for comparing options. Calibrate against a printed test piece before relying on a number. Not modelled: stress limits, buckling, creep, anisotropy from print direction.

## Multi-material print plan (`sculta-print plan`, MCP `print_plan`)

For a scene whose parts are each made of one material (the layer stack, an interface pair, a case with a core): which materials are in each layer, what the swaps cost, voids that trap supports or resin, and soft walls that could tear.

```json
{ "materials": [ { "name": "PLA", "parts": ["frame", "case"] },
                 { "name": "TPU", "parts": ["skin"], "soft": true, "tear_min_wall_mm": 0.8 } ],
  "layer_height": 0.2, "pauses": [ { "after_layer": 120, "note": "drop in the battery" } ] }  // or { "at_z_mm": 24.6 }, a pocket's insertion.pause_z_mm
```

```
sculta-print plan scene.sculta --spec plan.json --printer <id> --unit mm
```

- Every part must be listed under exactly one material. Parts are assumed already oriented with z up.
- **Swaps.** The materials present in each layer come from the parts' faces (as in the DFM check). The schedule starts each layer on the loaded material and ends on one the next layer needs, so it does not swap back needlessly. The first material loaded costs no swap. The report gives the swap count, the first 200 swaps (layer, height, from, to), purge volume and mass, and swap time, from the printer's purge model (`purge_mm3_per_swap` and `swap_time_s` override it; a printer with no purge model warns). Using more materials than the printer has slots warns.
- **Voids.** A closed cavity inside a part (a hollowed case) is reported with its volume and centre. If another part sits in it, `filled_by` names it and nothing is flagged. Otherwise it warns that supports or resin would be trapped and suggests a `drain` site: the outside of the part straight below the void's lowest point, with the outward normal and the depth to break through. Pass it to a `hole` op in `features` and plan again to confirm.
- **Tear.** For `soft` materials the wall thickness is measured (as in `thickness`) and parts with faces under the tear limit are listed with their thinnest wall.
- **Pauses** from the spec are carried into the report with their height; set them from the pocket's `insertion.pause_after_layer`.
- **Slicing.** By default (`"slice": true`) a layer holds a material when a plane through the middle of the layer cuts it, with more than 0.001 mm² of section; the plan adds up each triangle's cut with the shoelace formula, so no loops are assembled and a million-triangle part costs about one pass. A sliver that only grazes a layer's edge no longer counts as a swap, and each material reports `sliced_volume_mm3` and `peak_area_mm2` (the volume checks against the mesh to about 1% on prisms). A part that no layer's middle meets (thinner than a layer everywhere) is flagged and counted by its faces instead. `"slice": false` gives the old count: any face reaching into a layer puts the part in it. Supports and skins are not modelled: this is the geometry's own section, not a slicer's toolpath.
- **Mixed layers and what-ifs.** The report gives `mixed_layers` (layers holding more than one material) and `hotspots`: each run of consecutive mixed layers with its z range, materials and swap count, most swaps first (20 listed). `"what_if_layer_heights": [0.3, 0.4]` (up to 6) plans again at each base height with the same zones, skipping the void and tear checks, and lists layers, mixed layers, swaps, purge and time beside the real plan, so a thicker height through a weave can be compared before it is set.
- **Unprinted parts.** A part that is in the scene but not printed (a servo or wire modelled as a part, dropped in at a pause) goes in `unprinted`: it is left out of the layers, swaps and volumes and needs no material. Naming one under a material too, or one that is not in the scene, is refused.
- **Print-time estimate.** With slicing on and an extruding printer, each layer's deposit is the wall loops (`walls`, default 2, at 1.1 x nozzle width along the section's perimeter, capped at the section) plus `infill_fraction` (default 0.2) of what is inside them, at the slower of `speed_mm_s` (default 60) and the material's flow limit (`max_flow_mm3_s` per material, else the profile's: a soft filament is much slower). `print_time_min` adds `layer_overhead_s` (default 4) per layer and the swap time; each material reports `deposit_mm3` and `extrude_time_min`. A guide for comparing plans (thick vs thin layers, fewer swaps), not a prediction: no skins, supports, travel, heating or pauses.
- **Layer zones.** `"layer_zones": [{"z_from": 2.5, "z_to": 7.5, "layer_height": 0.4}]` prints that band of model z at its own layer height; the rest uses `layer_height`. Use it for thick layers through a woven interface: every layer in the weave holds both materials, so each costs at least one swap and the swap count there is the zone height over its layer height (the finger's 5 mm weave: 23 swaps at 0.2 mm, 15 at 0.3, 13 at 0.4). Zones may not overlap; pause layer numbers count the real layers. The report echoes the zones.
- Limits: layer contents come from face heights, not slicing, so a layer is marked if any face of a part touches it; the plan does not model purge towers, print time apart from swaps, or the purge saved by a tool-changer; a void partly filled by a smaller part counts as filled.

## Assembly order and access (`sculta-print assembly`, MCP `print_assembly`)

For a scene of parts in their final positions: a valid order to put them together in, which parts are buried, and whether a driver can reach each screw.

```json
{ "part_directions": { "battery": [[0, 0, -1]] },
  "fasteners": [ { "name": "lid_screw", "part": "lid", "head": [0, 0, 34], "axis": [0, 0, 1],
                   "tool_radius": 3, "tool_length": 10, "screw_part": "lid_screw_part" } ],
  "joints": { "joints": [ ... ] } }
```

```
sculta-print assembly scene.sculta --spec assembly.json --unit mm      # the spec is optional
```

- **Order.** Every part is slid straight out along each of the six axes (plus `directions` for all parts and `part_directions` for one, such as a pocket's insertion direction). Parts are taken out one at a time from a free direction, preferring from above, then sideways, then below, and a part that hangs off another in the joint tree is taken out first, so it is fitted after. The reversed list is the assembly order, each step with the direction the part moves in.
- **Buried parts.** `parts[].free_directions` lists the first way each part can leave with everything in place (every way with `all_free_directions: true`, which is slower on large scenes). `layers` (a list of name lists, innermost first, e.g. bone, then cartilage and ligament, then muscle) puts the inner layer in first wherever the geometry allows and warns about any part it forces out of order; a part not listed carries no preference. An empty list means it is buried: the order shows what has to come off first. A set of parts that cannot be taken apart by straight slides (a sealed case with a core) is reported under `stuck`, each with the fewest parts blocking it, and `ok` is false.
- **Scene manifest and tags.** A scene can come with a JSON sidecar that names each part's file, places it in world space and tags it: `{"version":1,"units":"mm","parts":[{"name":"C1","file":"C1.stl","tags":["bone","spine"],"transform":[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]}]}` (files are relative to the manifest; `transform` is an optional row-major 4x4, rotation and move only; names are unique). A script loads it with `load_manifest("scene.json", tag="bone")` (`tag=` loads only the parts carrying it; files are read on several threads), and `print_assembly` takes `"manifest": "scene.json"` so `soft_parts`, `rigid_parts`, `layers`, `bonded` and `groups` can say `"#bone"` instead of listing names. An unknown tag is an error that lists the tags there are. `print_scene` with `manifest` shows each part's tags and `tag_counts`; with `manifest_out` it returns the scene as a manifest (CLI: `scene --manifest scene.json --manifest-out`). `print_scene` and `print_assembly` warn when most parts have a corner at the origin (print-layout positions instead of world positions) or when two parts sit in the same place with the same face count and size (one part loaded twice); a plan on such a scene is meaningless, so read those warnings first. `print_plan` (materials `parts`, `unprinted`), `print_skin` (`under`) and `print_harness` (`parts`) take the same `manifest` and `#tag`. The manifest may also be a `.glb`: tags travel as each mesh node's `extras.tags` (a list, or one comma-separated string, which is how a Blender custom property exports) and `extras.collection`, and a scene that was loaded with `load_manifest` writes them into its `.glb`, so one file can carry the scene and its tags. Each `print_assembly` step also carries `body` (its bonded body), `travel_mm` and `start_offset_mm` (world mm, minus the whole path in): give the part that offset on the first frame and none on the last to animate the plan in an engine or in Blender. The exporter that writes world-space meshes and the manifest from Blender, and the script that animates a plan there, are project-specific and live outside this repository.
- **Release layer** (`print_release`, CLI `release --spec`). Joints are not bonded: between the two surfaces of each articulating pair, one print layer (`layer_mm`, default 0.2) of viscous gel keeps the next layer from bonding, and the gel is lost afterwards. It is an added layer: no part is trimmed or resized. Pairs come from `joints` (every parent/child), `pairs`, or `rigid_parts` (names, `prefix*` or `#tag`) with `articulate_mm`; `overrides` gives a pair its own layer. Per pair it reports the film (surfaces within `reach_mm`, default two layers), `gel_volume_mm3`, the closest gap, and any shortfall where the gap is under one layer (`worst_shortfall_mm`, with `suggest_shift_mm`, the move of `b` that opens a full layer; `contact_area_mm2` is where nothing separates the parts). Because the gel must be lost, it also walks the film's edge and tests for a clear way out: `sealed` means none, and `suggest_drain` names the thinnest wall to drill (part, point, direction, `wall_mm`); `max_path_to_exit_mm` is the longest run through the film to an opening, and `max_drain_mm` flags film farther away than that. `removal` (flush, melt, dissolve, air) is recorded; every method needs the film open. Exit code 3 when a layer does not fit or a film is sealed. It is a sampled-surface heuristic: the edge test follows straight headings from the rim, so a film that wraps round a part can read as sealed when it is open; check `suggest_drain` against the geometry. Gaps wider than `reach_mm` need no gel and give an empty film. With `out_dir` (CLI `--out-dir`) it also writes the gel as printable solids: `gel_<a>__<b>.stl` per pair and `release_gel.stl` with all of them, one part to print in the gel material (each pair's `gel_part` gives file, faces, pieces, watertight, volume). The gel is the part of `a`'s surface that faces `b`, cut fine near `b` so a big face touched at one corner still gets its film, thickened toward `b` by one layer (less where the gap is smaller, so it never goes into `b`), closed by a back face and walls; no gel is made where the gap is under a quarter layer, and triangles only partly in the film are left bare (`skipped_triangles`). `space_child` also writes each too-close child moved by its suggested shift as `<b>_spaced.stl` (only that part moves). In a joint pair `a` is the parent and `b` the child; an overlap shows as a negative `min_gap_mm` and the suggested shift includes its depth. A film too big to walk to its edge is reported as unknown (`unwalked_samples`, `ok` false), not sealed. It writes only when `out_dir` is given.
- **Bonded bodies.** `"bonded": {"rib_6": ["Left_rib_6", "Left_costal_cartilage_6"]}` names parts (or `prefix*`) that are one rigid body, such as a rib and its costal cartilage. The members never block each other, leave along one common direction, and are placed one straight after the other (a part is in at most one body; bodies skip the two-leg fallback). With `layers` a body has one rank, its innermost listed member's, so a bone bonded to its soft part is not counted as a layer inversion. Groups are explicit: nothing is merged unless named.
- **Fused pairs.** `"fused": [["bone", "muscle"]]` names parts that are printed as one unit, such as a rigid part and a soft one woven together by `interface`. They are interlocked on purpose, so they do not block each other and the pair is not reported stuck. Each still has its own step, and a fused pair is put one straight after the other in the order (a warning says so if the geometry will not allow it); the report echoes the pairs.
- **Two-leg paths.** When no part can leave by a straight slide, a part is tried with a dogleg (`"dogleg": false` turns this off): it slides along one direction as far as it goes, the distance is sampled in 24 steps, and from each stop it is tested to leave freely along another direction. The first fit is taken, shortest first leg first. The step then carries `then: {move_in, direction, distance_mm}`, the slide that seats the part after `move_in`, and a warning names the part. This finds a pin in an L-shaped tunnel, or a cover that has to be dropped beside its seat and then slid across. It is still rigid, one part at a time, two legs; turns and snaps are not tried. The two parts of a stuck pair are symmetric (the cage can come over the pin, or the pin go up and out): the first one in name order that has a path is the one reported.
- **Fasteners.** A cylinder of `tool_radius` and `tool_length` along `axis` from the screw head is tested against the parts already in when the screw is driven (up to and including `part`), so a screw reachable early can be blocked later. The result names the blocking parts. `screw_part` excludes the screw itself.
- Exit code 3 when `ok` is false or any fastener is blocked; the report is still printed.
- Limits: parts move by a straight slide along fixed directions, or two such slides, so assemblies that need a turn, a snap or two parts moving together are reported stuck; the slide is checked in steps no smaller than `min_step_mm` (default a few hundredths of the scene size), so a wall thinner than that could be skipped; parts overlapping in place are treated as a press fit, not a block; touching parts that slide along each other cost many steps on large meshes.

- **Many parts.** The planner measures each part's slides against the others on every core, tests a slide against only the parts its swept box reaches, moves the smaller of the two meshes (the other by the opposite amount) so a big part is not re-flattened per step, and gives each two-leg search a fixed budget, so a 1000-part scene plans in well under a second and a sealed case holding 1000 parts is reported stuck in a few seconds. Slide tests do not look for one solid wholly inside another without touching (a part buried in a block counts as clear): overlap is the design's own fit here.
- **Sub-assemblies.** `groups: {"finger_1": ["f1_*"], "palm": ["palm_a", "palm_b"]}` (a name ending in `*` takes every part with that prefix) orders each group on its own, then orders the groups and the parts in no group as rigid units. `order` lists those units (`members` is the part count of a group) and `groups` gives each group's own order, so a thousand parts are built as a few dozen sub-assemblies that are then fitted. A part may be in one group; fasteners on grouped parts are checked inside their group only; the joint tree is not used for ordering a grouped plan.

## Skin over motion (`sculta-print skin`, MCP `print_skin`)

Shows where a skin part is asked to stretch or squash as joints move, before anything is printed.

```
sculta-print skin finger.sculta --spec skin.json --unit mm
```

`skin.json`: `skin` (the skin part; it must not be in the joint tree, because it follows the parts under it), `joints` (a kinematic tree, as for `sweep`), and optionally `under` (the parts it rides on, default every other part), `joint` (one joint; default every moving joint, one at a time), `steps` (default 12), `sample_mm` (default 2), `max_stretch` (default 1.5, so 50% longer than rest), `min_ratio` (default 0.7), `blend_power` (default 4), `blend_floor_mm` (default 0.5), `max_samples` (default 200000).

How it works: the skin surface is split until no edge is longer than `sample_mm`. Each sample point is tied to the parts under it, weighted by `1 / (distance + floor)^power` (only the strongest four count). Over one part it follows that part; over a joint it follows both links. Each joint is swept across its range, every sample is moved, and each surface edge is compared with its rest length.

The report gives, per step, the longest and shortest edge as a ratio of rest length and how many edges are past the limits; the worst stretch and the worst squash with the joint value and the rest position where they happen; and a pass or fail. It also gives the **anchor zones** (samples that follow one part with at least 95% of their weight, one box per part, safe to bond to it) and the **blend zone** (everything else, where the skin has to stretch or slide and should be left unbonded). The command exits with code 3 when any joint is past a limit.

Limits to know:

* It is a kinematic estimate: a weighted blend of the rigid link motions, not a soft-body solve. It shows where and by how much the skin is asked to stretch; it does not predict how the material settles.
* A ratio near 0 means the surface folded through itself, which a real skin would bunch up instead. Treat the number as "much too tight", not as a measurement.
* The skin should sit outside the links. Skin surface buried inside a link follows its nearest surface, so a closed skin with end faces inside a link reports stretch that is not real.
* Weights are by distance to each part's surface, so a skin far from every link follows the closest one and ignores the rest.

`suggest_cell` (a gyroid cell size, mm) adds `suggested_blends`: for each anchor zone, a rect weave patch on the part under the skin, at the point nearest the zone's centre with the normal pointing at the skin, sized 0.6 of the zone across, as a `print_interface` blend (`rigid` is the part under, `soft` the skin). A zone smaller than one cell gets a warning instead (use posts), and so does a zone whose centre is on or inside the part, such as a sleeve that wraps it. It is a starting point to run through `interface`, which refuses a patch the soft side cannot fill.

## Wall-thickness map (`sculta-print thickness`, MCP `print_thickness`)

```
sculta-print thickness part.stl --cap 20 --below 1.2 [--voxel 0.2] [--part <name>] [--unit mm]
```

For every face, measures how far the material runs inward along the normal before it ends, and reports min, max, mean, a 10-bin histogram up to `--cap`, the ten thinnest spots with positions, and how many faces are under `--below`. Readings are good to about half a voxel; the report gives `voxel_mm`, and thin walls on large parts need a smaller `--voxel`. Walls thicker than the cap read as the cap and are counted in `capped`.


## In the pipe language

Four of these are also pipeline operators, so a script can build them directly:

```
shelled = box(20, 20, 20) | hollow(2)                    # wall 2; hollow(1, 3) grades 1 -> 3 along z (axis=2)
cover   = sphere(10)      | wrap(2, gap=1)               # a sleeve 1 off the part, 2 thick
graded  = box(24, 24, 24) | lattice(6, 1, strut_end=2.4) # strut grades along axis (default 2)
tendon  = box(40, 20, 20) | channel([(-30,0,0), (0,3,0), (30,0,0)], 1.5, 6)   # points, radius, tightest bend
```

`channel` refuses a path tighter than the bend radius, as `route` does. Units are the script's own units; the CLI and MCP tools work in mm.
