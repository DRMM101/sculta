//! Opt-in JSON-RPC 2.0 stdio MCP server for `sculta-print` (`391` `o200k` tokens).

use crate::dfm::{
    ClearanceExemption, CompactDfmIssue, DfmCheckStatus, DfmOptions, DfmReport, PrintStats,
};
use crate::export_3mf::Export3mfOptions;
use crate::orient::OrientCandidate;
use crate::profiles::{
    default_material_for_printer, get_material, get_printer, list_heat_inserts, list_materials,
    list_printers, MaterialProfile, PrinterProfile,
};
use crate::units::{UnitMode, UnitScale};
use crate::{
    load_input_or_inline_with_limits, parse_tech, LoadedInput, PrintError, DEFAULT_PRINTER_ID,
};
use serde::Serialize;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::io::{self, Write};
use std::path::{Path, PathBuf};


const SERVER_INSTRUCTIONS: &str = "sculta-print checks, plans and prepares multi-part, multi-material 3D prints (rigid and soft parts, woven interfaces, wiring, joints). Every tool takes `input`: a path to a .sculta script or a .stl/.obj/.glb file, or inline Sculta-Pipe script text. In a scene each named part is one part, and parts are referred to by those names everywhere (rigid, soft, parent, child, parts, under, moves_part). Paths, input and output, must be inside the server's roots. Units: model units are guessed (`unit` auto, m or mm) and `scale` multiplies on top; every length argument and result is in mm.\n\nResults are JSON text. A call that cannot run (bad argument, unknown part, path outside the roots, unreadable input) returns isError with text starting `ERR:`; a call that runs always returns a report: print_check says `printable`, print_assembly, print_joints, print_skin and print_diff say `ok`, and the others return measurements plus `warnings` that you should read. Tools marked read-only write nothing; the others write only the files named by out, out_dir or heatmap_out (an existing file there is overwritten), and report what they wrote.\n\nA joint tree is {\"joints\":[{name, type: revolute|continuous|prismatic|fixed, parent, child, origin [x,y,z] in world mm at the rest pose, axis [x,y,z] (default [0,0,1]), lower, upper (degrees for revolute, mm for prismatic; required for those two)}]}. The same object is the `joints` argument of print_sweep, print_robot, print_joints, print_skin, print_assembly and print_harness.\n\nPart lists take `prefix*` patterns (print_plan materials.parts and unprinted, print_skin under, print_harness parts, clearance_exemptions, print_scene filter, print_assembly groups). A woven or channel-cut scene is the one to give print_plan, print_assembly and print_joints once those steps are done; print_check lets a named pair sit in a gap band with clearance_exemptions, e.g. {part_a: \"screw_*\", part_b: \"bone_*\", min_mm: 0, max_mm: 0.3} accepts contact up to a 0.3 mm gap, but an overlap (intersection) of two parts always fails, so model screws and pins with clearance holes; print_joints counts parts no joint mentions in the link nearest to them (attach_loose). With hundreds of parts start print_scene with names_only and read `families`, then plan print_assembly with groups.\n\nStart with print_scene on a scene you have not seen: it lists the parts with their positions and sizes, so joint origins, route points, sites and keep-outs are read from it and not guessed. Joint angles are positive right-handed about the axis (point `axis` along the hinge pin; swap its sign to reverse the direction); a tendon's `tendon_force_n` is the servo's torque in N*mm divided by the spool radius in mm; the root link is the part no joint makes a child. print_check judges every part against the printer and material you give it unless `part_materials` names a material for a part (soft parts need that); print_plan is where materials are assigned to parts for the multi-material print. Skin or fat bonded to bone is held by shape, not glue: weave or lock it with print_interface (blends, posts, rails); `bonds` only says the pair sticks on its own, and an unknown pair is taken not to.\n\nTo carry on with the output of a tool that writes parts (print_interface writes rigid.stl and soft.stl, print_harness the parts with channels cut, print_features and print_split their meshes), write a scene script that loads them, one line per part, and pass that as input: `bone = load(\"out/rigid.stl\")` then `fat = load(\"out/soft.stl\")` and so on (load reads the files; when the server has roots they must be inside them), and keep the other parts as they were. print_route cuts plain channels with no joint awareness; print_harness is for wire bundles, branches, keep-outs, strain-relief clamps and anything crossing a joint, and reports the slack across the joint (extra_needed_mm), the tendon's moment_arm_mm and its stroke_mm. A pause in print_plan takes at_z_mm, the top of the seated component (a pocket made by print_features reports it as insertion.pause_z_mm; for a pocket already in the scene read the component's top from print_scene). A part that is in the scene but not printed (a servo or a wire modelled as a part) is named in print_plan's `unprinted`; print_check has no such switch, so list intentional contacts in `clearance_exemptions` and read the other checks per part (per_part_audit). Tendon across a joint: a print_harness segment with `joint`, `moves_part` (the part that turns) and `moving_from` (index of the first waypoint on the moving part; earlier waypoints stay on the fixed part); give it a wire type {name, diameter, min_bend_radius} (a typical tendon is 0.5-1 mm diameter with a bend radius of a few mm) and a keep-out sphere {name, centre, radius} around the servo or connector, centred on the servo part's `centre` from print_scene with half its size as radius. Tools with readOnlyHint false can write when given out, out_dir or heatmap_out and write nothing otherwise.\n\nA typical order for a hybrid rigid/soft robot: print_scene -> print_profiles (printer and material ids) -> print_check (printability, clearances) -> print_sweep (collisions through the joint range) -> print_skin (stretch over motion; suggest_cell gives ready interface blends for each anchor zone) -> print_interface (weave soft into rigid; its rigid.stl and soft.stl replace the two parts) -> print_harness (wires and tendons; it cuts channels and reports the tendon's moment_arm_mm) -> print_joints (are the joints where the parts meet, and can the actuator, a tendon pulling over that moment arm, hold the load) -> print_plan (material swaps, layers, pauses, time) -> print_assembly (order and screw access) -> print_mass and print_robot (URDF or MJCF). Example, a base and an arm hinged at the top of the base: print_scene {input: \"finger.sculta\"} gives the parts and boxes; then print_joints {input: \"finger.sculta\", joints: {joints: [{name: \"elbow\", type: \"revolute\", parent: \"base\", child: \"arm\", origin: [10, 0, 20], axis: [0, 1, 0], lower: -90, upper: 90}]}, actuators: [{joint: \"elbow\", tendon_force_n: 1, moment_arm_mm: 10}]} says whether the origin sits where the two parts meet and whether the tendon can hold the arm up; print_plan {input, materials: [{name: \"PLA\", parts: [\"base\", \"arm\"]}, {name: \"TPU\", parts: [\"skin\"], soft: true}]} plans the print. After an edit, print_diff compares a saved report with the new one.";

fn property_help(name: &str) -> Option<&'static str> {
    Some(match name {
        "input" => "Path to a .sculta script or a .stl/.obj/.glb file, or inline Sculta-Pipe script text. A scene's named parts are the parts the other arguments refer to. Paths must be inside the server's roots.",
        "printer" => "Printer profile id (see print_profiles); default bambu_p1s.",
        "material" => "Material id (see print_profiles); default is the printer's usual material.",
        "unit" => "Units of the model: auto (guessed from its size, default), m or mm.",
        "scale" => "Extra multiplier on top of the unit, for example 25.4 for a model in inches; above zero.",
        "heatmap_out" => "Optional path for a per-face severity heat map PNG (written, overwriting any file there; inside the server's roots).",
        "part_density" => "Map of part name to density in g/cm^3, overriding the default density for that part.",
        "density_g_cm3" => "Density in g/cm^3 for parts not in part_density; default is the material's.",
        "inserts" => "Components seated in parts (see print_features pockets): [{part, component, centre [x,y,z] mm, axis? [x,y,z]}]; their mass joins that part.",
        "out" => "Output file path (inside the server's roots; overwritten if it exists).",
        "out_dir" => "Directory to write into (created if needed; inside the server's roots; files of the same name are overwritten).",
        _ => return None,
    })
}

/// Help for one tool's own arguments, where the tool's description does not already sit on the property.
fn tool_property_help(tool: &str, prop: &str) -> Option<&'static str> {
    Some(match (tool, prop) {
        ("print_route", "routes") => "Channels to cut: [{name, points: [[x, y, z], ...] world mm, radius mm, min_bend_radius mm}]; the path passes through every point.",
        ("print_plan", "materials") => "[{name, parts: [part names], soft?: bool (checked for tear), tear_min_wall_mm?, max_flow_mm3_s?, speed_mm_s?}]: one entry per material; every part of the scene is listed under exactly one.",
        ("print_plan", "layer_height") => "Layer height in mm; the printer's default when left out.",
        ("print_plan", "layer_zones") => "[{z_from, z_to, layer_height}]: bands of model z (mm) printed at their own layer height; they may not overlap.",
        ("print_plan", "slice") => "Decide each layer's materials from a slice through its middle (default true); false counts a part in any layer a face of it touches.",
        ("print_plan", "pauses") => "[{after_layer | at_z_mm, note}]: where the print stops for a component to be dropped in. Give one of the two per pause; at_z_mm (a pocket's insertion.pause_z_mm) is turned into a layer by this plan's own heights.",
        ("print_plan", "what_if_layer_heights") => "Up to 6 base layer heights (mm) to plan again at, with the same zones, for comparison.",
        ("print_plan", "unprinted") => "Names of scene parts that are not printed (a servo or wire modelled as a part, dropped in at a pause): left out of the layers, swaps and volumes, and not required to have a material.",
        ("print_plan", "walls") => "Perimeter loops, for the print-time estimate (default 2).",
        ("print_plan", "infill_fraction") => "Share of the solid interior that is filled, 0 to 1, for the print-time estimate (default 0.2).",
        ("print_plan", "speed_mm_s") => "Print speed in mm/s for the time estimate (default 60); a material's own speed_mm_s overrides it.",
        ("print_plan", "layer_overhead_s") => "Seconds added per layer in the time estimate (default 4).",
        ("print_plan", "purge_mm3_per_swap") => "Purge volume per material swap in mm^3, overriding the printer's.",
        ("print_plan", "swap_time_s") => "Seconds per material swap, overriding the printer's.",
        ("print_plan", "thickness_voxel") => "Voxel size in mm for the thin-wall check; 0 picks one.",
        ("print_assembly", "directions") => "Extra directions [x, y, z] to try for every part, besides the six axes.",
        ("print_assembly", "part_directions") => "Map of part name to extra directions [[x, y, z], ...] for that part only (its pocket's insertion direction).",
        ("print_assembly", "fasteners") => "[{name, part (driven once this part is in), head [x, y, z] mm, axis [x, y, z] pointing out toward the driver, tool_radius, tool_length, screw_part?}].",
        ("print_assembly", "fused") => "[[part a, part b], ...]: pairs printed as one unit (a woven interface); they do not block each other.",
        ("print_assembly", "groups") => "Sub-assemblies: {group name: [part names, or a prefix ending in *]}. Each group is ordered alone, then the groups and loose parts as rigid units. A part is in at most one group; a group name may not be a part name. Use for hundreds or thousands of parts.",
        ("print_assembly", "dogleg") => "Try a two-leg path for a part with no straight way out (default true).",
        ("print_assembly", "min_step_mm") => "Smallest step along a slide, mm; thinner walls can be skipped over. 0 picks one from the scene size.",
        ("print_assembly", "joint_release") => "True with `joints`: the two parts of a joint do not block each other (the joint's own motion frees them); other parts still do.",
        ("print_assembly", "soft_parts") => "Soft tissue anchored into what it touches (muscle, ligament, capsule): part names or prefix*. Used with auto_fuse_mm.",
        ("print_assembly", "rigid_parts") => "Instead of soft_parts: name the rigid parts (bone), part names or prefix*; every other part is soft tissue. Not with soft_parts.",
        ("print_assembly", "articulate_mm") => "With rigid_parts: two rigid parts touching or within this many mm articulate (a joint with a release layer) and do not block each other. 0 is off.",
        ("print_assembly", "auto_fuse_mm") => "With soft_parts: a soft part and any part within this many mm (or overlapping) are an anchored pair and do not block each other. 0 is off.",
        ("print_scene", "manifest") => "A scene manifest file (JSON): its tags are listed per part (and counted in tag_counts), and `filter` may then select parts as `#tag`.",
        ("print_scene", "manifest_out") => "True to include the scene as a manifest in the result (every part's name and tags, no files), to save as the scene's sidecar.",
        ("print_plan", "manifest") => "A scene manifest file (JSON): material parts and unprinted may then select parts as `#tag`.",
        ("print_skin", "manifest") => "A scene manifest file (JSON): under may then select parts as `#tag`.",
        ("print_harness", "manifest") => "A scene manifest file (JSON): parts may then select parts as `#tag`.",
        ("print_release", "joints") => "A joint tree: every parent/child pair gets a release layer.",
        ("print_release", "pairs") => "More pairs, [[part a, part b], ...].",
        ("print_release", "rigid_parts") => "With articulate_mm: part names, prefix* or #tag; any two of them within articulate_mm of each other are a pair.",
        ("print_release", "articulate_mm") => "How close two rigid_parts must be to articulate (a joint), mm.",
        ("print_release", "layer_mm") => "Thickness of the gel layer, mm: one print layer (default 0.2).",
        ("print_release", "reach_mm") => "How close two surfaces must be for gel to be needed, mm (default twice the layer).",
        ("print_release", "overrides") => "[{a, b, layer_mm}]: a different layer for a named pair.",
        ("print_release", "max_drain_mm") => "Farthest the gel may have to travel through the film to an opening, mm; film farther away is reported (0 = no limit).",
        ("print_release", "removal") => "How the gel is lost afterwards (flush, melt, dissolve or air); recorded in the report. Every method needs the film open to the outside.",
        ("print_release", "manifest") => "A scene manifest file (JSON or .glb) so rigid_parts can select by #tag.",
        ("print_release", "out_dir") => "Folder to write the gel solids to (one STL per pair and release_gel.stl); left out, nothing is written.",
        ("print_release", "space_child") => "With out_dir: also write each too-close child moved by its suggested shift as <b>_spaced.stl; only that part moves, so re-run after applying.",
        ("print_release", "max_samples") => "Most surface samples per pair (default 20000); a bigger surface is sampled more thinly.",
        ("print_assembly", "manifest") => "A scene manifest file (JSON, e.g. saved from print_scene `manifest_out` or written by a scene exporter): its tags let soft_parts, rigid_parts, layers, bonded and groups select parts as `#tag` (every part carrying the tag) instead of listing names, e.g. rigid_parts [\"#bone\"]. An unknown tag is an error that lists the tags there are.",
        ("print_assembly", "bonded") => "Bonded bodies: an object of body name -> list of part names or `prefix*` (e.g. a rib and its costal cartilage). The members are one rigid body: they do not block each other and are taken out, and placed, together along one common direction. A part is in at most one body.",
        ("print_assembly", "layers") => "Tissue layers, innermost first: a list of lists of part names or `prefix*` (e.g. bone, then cartilage and ligament, then muscle). The innermost layer is placed first wherever the geometry allows; a part forced out of layer order is warned about.",
        ("print_assembly", "all_free_directions") => "True to list every direction each part can leave in (parts[].free_directions). Default false: only the first free direction is found, which is much faster on large scenes.",
        ("print_assembly", "threads") => "Most worker threads, 0 for up to 16.",
        ("print_assembly", "overlap_ok") => "True when parts that overlap in the scene are meant to (muscle anchored in bone, scanned parts with overlapping segmentations): a slide that starts inside an overlap is clear once the part leaves it. Default false.",
        ("print_joints", "gravity") => "Direction gravity pulls, [x, y, z] (any length; default [0, 0, -1]).",
        ("print_joints", "tolerance_mm") => "How far a joint origin may be from either part's surface before it is flagged, mm (default 2).",
        ("print_joints", "actuators") => "[{joint, max_torque_nmm (rotating) | max_force_n (sliding) | tendon_force_n with moment_arm_mm}]: what drives each joint, N*mm or N. A tendon's limit is its pull times its moment arm.",
        ("print_joints", "attach_loose") => "Count parts no joint mentions (skin, fat, covers) in the load of the link nearest to them (default true); false counts only the joint tree's own parts.",
        ("print_joints", "safety_factor") => "Wanted capacity over the peak static load (default 1); an actuator below it is flagged.",
        ("print_diff", "before") => "The earlier report: the JSON object a print tool returned.",
        ("print_diff", "after") => "The later report, from the same tool and arguments after the edit.",
        ("print_diff", "rel_tol") => "A number counts as changed past this share of its before value (default 0.01).",
        ("print_diff", "abs_tol") => "A number also counts as unchanged within this absolute amount (default 1e-9).",
        ("print_skin", "skin") => "Name of the skin part; it must not be in the joint tree.",
        ("print_skin", "under") => "Part names the skin rides on (default every part except the skin).",
        ("print_skin", "joint") => "Sweep only this joint (default every moving joint, one at a time).",
        ("print_skin", "steps") => "Steps across each joint's range (default 12).",
        ("print_skin", "sample_mm") => "The skin surface is resampled until no edge is longer than this, mm.",
        ("print_skin", "max_stretch") => "Longest an edge may get as a ratio of its rest length (default 1.5).",
        ("print_skin", "min_ratio") => "Shortest an edge may get before the skin bunches, as a ratio of rest length (default 0.7).",
        ("print_skin", "suggest_cell") => "A gyroid cell size in mm: adds suggested_blends, one weave patch per anchor zone that is big enough.",
        ("print_robot", "density_g_cm3") => "Density in g/cm^3 for parts not in part_density (default the material's).",
        ("print_layers", "axis") => "Axis the layers grade along: 0 x, 1 y, 2 z (default 2).",
        ("print_layers", "core") => "Name of what is left inside the layers (default core).",
        ("print_layers", "core_color") => "Display colour [r, g, b], 0-255, of the core.",
        ("print_layers", "voxel") => "Voxel size, mm; 0 picks one.",
        ("print_interface", "bonds") => "Say the material pair bonds on its own (unknown pairs are taken not to).",
        ("print_interface", "min_feature") => "Smallest lock feature to accept, mm (default 0.4); smaller is warned.",
        ("print_interface", "touch_tol") => "How far apart the two solids may be and still count as touching, mm.",
        ("print_harness", "clearance") => "Running room added around the bundle when a channel is sized for you, mm (default 0.3).",
        ("print_harness", "max_fill") => "Most of a channel's cross-section the wires may fill, 0 to 1 (default 0.4).",
        ("print_harness", "parts") => "Part names to cut the channels from (default all of a scene's parts).",
        ("print_harness", "sweep_steps") => "Samples across a joint's range for slack (default 20).",
        ("print_harness", "widen_for_motion") => "Widen channels that cross a joint so the wire's path through the whole range fits, not only at rest.",
        ("print_harness", "widen_steps") => "Poses across the range used to widen (default 6).",
        ("print_skin", "blend_power") => "How sharply a skin sample prefers its nearest part: weight is 1 / (distance + floor)^power.",
        ("print_skin", "blend_floor_mm") => "The floor in that weight, mm.",
        ("print_skin", "max_samples") => "Refuse a skin that needs more surface samples than this (raise sample_mm instead).",
        ("print_export", "orient") => "Turn the part to its best print orientation first (as print_prep).",
        ("print_profiles", "tech") => "Only this technology: fdm, sla, msla or sls (all when left out).",
        ("print_sweep", "steps") => "Steps across each joint's range.",
        _ => return None,
    })
}

/// One variant of a tagged argument: `tag_key` fixed to `tag`, plus the named fields (each `[name, type, help]`).
fn variant(tag_key: &str, tag: &str, fields: &[(&str, &str, &str)], required: &[&str]) -> Value {
    let mut props = serde_json::Map::new();
    props.insert(tag_key.to_string(), json!({ "const": tag }));
    for (name, ty, help) in fields {
        let v = match *ty {
            "site" => json!({ "type": "object", "description": help, "properties": { "point": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "normal": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } }, "required": ["point", "normal"] }),
            "vec3" => json!({ "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": help }),
            other => json!({ "type": other, "description": help }),
        };
        props.insert((*name).to_string(), v);
    }
    let mut req = vec![tag_key.to_string()];
    req.extend(required.iter().map(|r| (*r).to_string()));
    json!({ "type": "object", "properties": props, "required": req })
}

fn num_array(n: usize, help: &str) -> Value {
    json!({ "type": "array", "items": { "type": "number" }, "minItems": n, "maxItems": n, "description": help })
}

/// Full schemas for the structured arguments that the raw list leaves as a bare `object` or `array`.
fn typed_property(tool: &str, prop: &str) -> Option<Value> {
    let p3 = |h: &str| num_array(3, h);
    let site = json!({
        "type": "object",
        "description": "A place on the rigid part's surface: point [x, y, z] mm and the normal pointing out of the rigid part, into the soft one.",
        "properties": { "point": p3("Point on the surface, mm."), "normal": p3("Surface normal, pointing into the soft part.") },
        "required": ["point", "normal"]
    });
    Some(match (tool, prop) {
        ("print_route", "routes") => json!({
            "type": "array", "description": "Channels to cut: each a smooth path through its waypoints.",
            "items": { "type": "object", "properties": {
                "name": { "type": "string" },
                "points": { "type": "array", "items": num_array(3, "Waypoint, world mm."), "minItems": 2, "description": "Waypoints, world mm; the path passes through every one." },
                "radius": { "type": "number", "description": "Channel radius, mm (cable plus running clearance)." },
                "min_bend_radius": { "type": "number", "description": "Tightest allowed bend of the centreline, mm; at least the channel radius." }
            }, "required": ["name", "points", "radius", "min_bend_radius"] }
        }),
        ("print_harness", "wires") => json!({
            "type": "array", "description": "Wire types the segments carry.",
            "items": { "type": "object", "properties": {
                "name": { "type": "string" },
                "diameter": { "type": "number", "description": "Outer diameter, mm." },
                "min_bend_radius": { "type": "number", "description": "Tightest bend the wire tolerates, mm, to its centre." }
            }, "required": ["name", "diameter", "min_bend_radius"] }
        }),
        ("print_harness", "segments") => json!({
            "type": "array", "description": "Runs of wire; each is cut as one channel (a branch starts on a parent run).",
            "items": { "type": "object", "properties": {
                "name": { "type": "string" },
                "points": { "type": "array", "items": num_array(3, "Waypoint, world mm."), "description": "Waypoints, world mm. For a branch the first point is replaced by the junction on the parent." },
                "wires": { "type": "array", "items": { "type": "object", "properties": { "wire": { "type": "string", "description": "A wire type's name." }, "count": { "type": "integer", "description": "How many (default 1)." } }, "required": ["wire"] } },
                "radius": { "type": "number", "description": "Channel radius, mm; left out it is sized so the wires fill max_fill of the channel." },
                "join": { "type": "object", "description": "Makes this a branch.", "properties": { "parent": { "type": "string", "description": "Name of the parent segment." }, "at": { "type": "number", "description": "0 to 1 along the parent." } }, "required": ["parent", "at"] },
                "ends": { "type": "array", "items": { "type": "string" }, "description": "Names of keep-outs this segment may reach (the connector it ends at)." },
                "joint": { "type": "string", "description": "A joint this segment crosses; give with moves_part and moving_from." },
                "moves_part": { "type": "string", "description": "The part that moves with the joint." },
                "moving_from": { "type": "integer", "description": "Index of the first waypoint that moves with moves_part." }
            }, "required": ["name", "points", "wires"] }
        }),
        ("print_harness", "keep_outs") => json!({
            "type": "array", "description": "Spheres the channels must stay out of (connectors, servos), except a segment's `ends`.",
            "items": { "type": "object", "properties": { "name": { "type": "string" }, "centre": p3("Centre, world mm."), "radius": { "type": "number" } }, "required": ["name", "centre", "radius"] }
        }),
        ("print_harness", "clamps") => json!({
            "type": "array", "description": "Strain-relief clamps: a short pinch of a straight run that grips the bundle.",
            "items": { "type": "object", "properties": {
                "segment": { "type": "string" },
                "at": { "type": "number", "description": "0 to 1 along the segment." },
                "length": { "type": "number", "description": "Length of the pinch, mm (default 4)." },
                "grip": { "type": "number", "description": "How much the bundle is squeezed, as a fraction of its diameter." },
                "taper": { "type": "number", "description": "Ramp at each end, mm (0, or at least 0.3); inside length." }
            }, "required": ["segment", "at"] }
        }),
        ("print_layers", "layers") => json!({
            "type": "array", "description": "Layers under the surface, outermost first; what is left inside becomes the core.",
            "items": { "type": "object", "properties": {
                "name": { "type": "string" },
                "t_start": { "type": "number", "description": "Thickness at the low end of the part along axis, mm." },
                "t_end": { "type": "number", "description": "Thickness at the high end (default t_start)." },
                "color": { "type": "array", "items": { "type": "integer", "minimum": 0, "maximum": 255 }, "minItems": 3, "maxItems": 3, "description": "Display colour [r, g, b], 0-255." }
            }, "required": ["name", "t_start"] }
        }),
        ("print_stiffness", "layers") => json!({
            "type": "array", "description": "Layers bottom to top.",
            "items": { "type": "object", "properties": { "name": { "type": "string" }, "thickness": { "type": "number", "description": "mm" }, "e_mpa": { "type": "number", "description": "Young's modulus, MPa." } }, "required": ["name", "thickness", "e_mpa"] }
        }),
        ("print_stiffness", "lattices") => json!({
            "type": "array", "description": "Lattices whose stiffness is estimated along their grade.",
            "items": { "type": "object", "properties": {
                "name": { "type": "string" },
                "kind": { "type": "string", "enum": ["cubic", "gyroid"] },
                "cell": { "type": "number", "description": "Cell size, mm." },
                "strut": { "type": "number", "description": "Strut thickness at the low end, mm." },
                "strut_end": { "type": "number", "description": "Strut thickness at the high end (default strut)." },
                "e_solid_mpa": { "type": "number", "description": "Modulus of the solid material, MPa." }
            }, "required": ["name", "kind", "cell", "strut", "e_solid_mpa"] }
        }),
        ("print_split", "plane") => json!({
            "type": "object", "description": "The cutting plane; half a is on the side the normal points to.",
            "properties": { "point": p3("A point on the plane, mm."), "normal": p3("Plane normal.") }, "required": ["point", "normal"]
        }),
        ("print_split", "keys") => json!({
            "type": "array", "description": "Features on the cut face.",
            "items": { "type": "object", "properties": {
                "kind": { "type": "string", "enum": ["pin", "bolt"], "description": "pin: a round pin on half a with a socket in half b; bolt: a round hole through both halves." },
                "at": p3("Position, projected onto the plane, mm."),
                "radius": { "type": "number" },
                "depth": { "type": "number", "description": "How far the feature reaches into each half, mm." }
            }, "required": ["kind", "at", "radius", "depth"] }
        }),
        ("print_interface", "anchors") => json!({
            "type": "array", "description": "Single locks on the rigid surface, pointing into the soft part.",
            "items": { "oneOf": [
                variant("kind", "post", &[("at", "site", "Site on the rigid surface."), ("shaft_radius", "number", "mm"), ("head_radius", "number", "mm; wider than the shaft"), ("length", "number", "The whole post out of the rigid surface, mm."), ("head_length", "number", "mm")], &["at", "shaft_radius", "head_radius", "length", "head_length"]),
                variant("kind", "rail", &[("at", "site", "Site on the rigid surface."), ("along", "vec3", "Direction the rail runs."), ("neck", "number", "Width at the surface, mm."), ("head", "number", "Width at depth, mm; wider than the neck."), ("depth", "number", "mm"), ("length", "number", "Along `along`, mm.")], &["at", "along", "neck", "head", "depth", "length"]),
            ] }
        }),
        ("print_interface", "blends") => json!({
            "type": "array", "description": "Woven patches. Each: {at, shape: rect|round, size [across, along] (rect) or radius (round), cell, depth? | depth_ratio?, voxel?, infill? {cell, strut, origin?}, two_sided?, back_depth?, follow_surface?}.",
            "items": { "type": "object", "properties": {
                "at": site, "shape": { "type": "string", "enum": ["rect", "round"] },
                "size": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                "radius": { "type": "number" }, "cell": { "type": "number", "description": "Gyroid cell size, mm." }
            }, "required": ["at", "shape", "cell"] }
        }),
        ("print_interface", "patterns") => json!({
            "type": "array", "description": "Many locks laid out for you, centred on the site.",
            "items": { "oneOf": [
                variant("pattern", "posts_grid", &[("at", "site", "Centre of the grid."), ("nu", "integer", "Posts across."), ("nv", "integer", "Posts along."), ("pitch", "number", "mm between posts"), ("shaft_radius", "number", "mm"), ("head_radius", "number", "mm"), ("length", "number", "mm"), ("head_length", "number", "mm")], &["at", "nu", "nv", "pitch", "shaft_radius", "head_radius", "length", "head_length"]),
                variant("pattern", "rails_row", &[("at", "site", "Centre of the row."), ("along", "vec3", "Direction the rails run."), ("count", "integer", "How many rails."), ("pitch", "number", "mm between rails"), ("neck", "number", "mm"), ("head", "number", "mm"), ("depth", "number", "mm"), ("length", "number", "mm")], &["at", "along", "count", "pitch", "neck", "head", "depth", "length"]),
            ] }
        }),
        ("print_features", "build") => json!({
            "type": "object", "description": "How the part will be printed, for pockets that take a component: where up is, the layer height and whether the printer can pause.",
            "properties": { "build_dir": p3("Build direction (up) in the part's frame; default [0, 0, 1]."), "layer_height": { "type": "number", "description": "mm" }, "pause": { "type": "boolean", "description": "Whether the printer can stop mid-print for a component to be dropped in (default true)." } }
        }),
        ("print_features", "ops") => json!({
            "type": "array", "description": "Steps applied in order to the part; each is one of these (unknown fields are refused). voxel 0 picks a size.",
            "items": { "oneOf": [
                variant("op", "graded_lattice", &[("cell", "number", "mm"), ("strut", "number", "Strut thickness at the low end, mm."), ("strut_end", "number", "At the high end, mm."), ("axis", "integer", "Grade axis: 0 x, 1 y, 2 z."), ("shell", "number", "Outer skin, mm (0 none)."), ("kind", "string", "cubic or gyroid"), ("voxel", "number", "mm")], &["cell", "strut", "strut_end", "axis"]),
                variant("op", "shell", &[("t_start", "number", "Wall at the low end, mm."), ("t_end", "number", "Wall at the high end, mm."), ("axis", "integer", "Default 2 (z)."), ("voxel", "number", "mm")], &["t_start", "t_end"]),
                variant("op", "wrap", &[("thickness", "number", "mm"), ("gap", "number", "Off the surface, mm."), ("voxel", "number", "mm")], &["thickness"]),
                variant("op", "living_hinge", &[("at", "site", "Where the groove is."), ("along", "vec3", "Direction it runs."), ("length", "number", "mm"), ("width", "number", "mm"), ("depth", "number", "mm")], &["at", "along", "length", "width", "depth"]),
                variant("op", "hole", &[("at", "site", "Where the hole starts."), ("radius", "number", "Printed radius, mm."), ("depth", "number", "mm"), ("clearance", "number", "mm"), ("compensation", "number", "mm")], &["at", "radius", "depth"]),
                variant("op", "pocket", &[("at", "site", "On the surface the component is pushed in from."), ("component", "object", "{name, envelope: {kind: box, size: [across, along, height]} | {kind: cylinder, radius, length}, mass_g?}"), ("spin_deg", "number", "Turn about the normal."), ("recess", "number", "How far below the surface the top sits, mm."), ("clearance", "number", "mm (default 0.2)"), ("min_wall", "number", "mm (default 1)")], &["at", "component"]),
                variant("op", "pin", &[("at", "site", "Where the pin stands."), ("radius", "number", "Printed radius, mm."), ("length", "number", "mm"), ("compensation", "number", "mm")], &["at", "radius", "length"]),
            ] }
        }),
        _ => return None,
    })
}

/// What a tool returns (top-level keys, from the report structs; a tool not listed has its result described in its text).
fn result_help(tool: &str) -> Option<&'static str> {
    Some(match tool {
        "print_scene" => "{total_parts, parts: [{name, min, max, size, centre, faces, watertight, volume_mm3}], families: {prefix: count}, min, max}",
        "print_check" => "{printable, printer_id, material_id, checks: {check name: pass|warn|fail|skipped}, issues: [{check, severity, message, location?, measured?, threshold?}], stats}",
        "print_mass" => "{parts: [{name, density_g_cm3, volume_cm3, mass_g, com_mm, inertia_g_mm2, insert_mass_g?, inserts?}], total (the assembly, same fields), warnings}",
        "print_joints" => "{ok, joints: [{joint, kind, origin_to_parent_mm, origin_to_child_mm, carries, carried_mass_g, peak_load, peak_at, samples: [{q, load}], actuator_limit?, margin?, warnings}], warnings}",
        "print_plan" => "{layer_height_mm, layers, sliced, material_order, materials: [{name, parts, first_layer, last_layer, layers_present, sliced_volume_mm3, peak_area_mm2, deposit_mm3, extrude_time_min}], mixed_layers, hotspots, swap_count, swaps: [{layer, z_mm, from, to}], purge_volume_mm3, purge_mass_g, swap_time_min, print_time_min, pauses: [{after_layer, z_mm, note}], voids, thin_soft, what_if?, warnings}",
        "print_assembly" => "{ok, order: [{step, part, move_in, direction, then?, body?, travel_mm, start_offset_mm}] (first step goes in first; start_offset_mm is where the part starts relative to its final place, world mm), parts: [{name, free_directions}], stuck: [{part, blocked_by}], fasteners: [{name, part, driven_at_step, accessible, blocked_by}], warnings}",
        "print_release" => "{ok, layer_mm, removal?, pairs: [{a, b, layer_mm, film_area_mm2, gel_volume_mm3, min_gap_mm? (negative: the parts overlap that deep), short_area_mm2, contact_area_mm2, worst_shortfall_mm, suggest_shift_mm?, edge_samples, open_edge_samples, unwalked_samples, sealed, max_path_to_exit_mm?, far_area_mm2?, suggest_drain?, gel_part?, ok}], total_gel_volume_mm3, warnings, files?, out_dir?}",
        "print_diff" => "{ok, changed, regressions, changes: [{path, before, after, delta?, change_pct?, worse}] (worst first), added, removed}",
        "print_skin" => "{skin, under, vertices, edges, joints: [{joint, unit, lower, upper, samples, worst_stretch, worst_bunch, ok}], anchors: [{part, centroid, min, max}], blend_zone?, suggested_blends?, ok, warnings}",
        "print_interface" => "{report: {status, contact_area_mm2, anchors, blends, warnings}, out_dir, files}",
        "print_harness" => "{report: {segments, clamps?, parts, warnings}, out_dir, files}",
        _ => return None,
    })
}

fn joint_tree_schema() -> Value {
    json!({
        "type": "object",
        "description": "A joint tree: {joints: [...]}. See the server instructions. Part names must match the scene's part names exactly; origin and axis are world coordinates at the rest pose; lower/upper are degrees for revolute and mm for prismatic joints (required for those two, ignored for continuous and fixed).",
        "properties": {
            "joints": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "name": { "type": "string", "description": "Unique joint name." },
                        "type": { "type": "string", "enum": ["revolute", "continuous", "prismatic", "fixed"] },
                        "parent": { "type": "string", "description": "Part name of the link this joint hangs from." },
                        "child": { "type": "string", "description": "Part name of the link that moves (each part is the child of at most one joint)." },
                        "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Joint position [x, y, z], mm, world, at the rest pose." },
                        "axis": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Rotation or slide axis, default [0, 0, 1]." },
                        "lower": { "type": "number" },
                        "upper": { "type": "number" }
                    },
                    "required": ["name", "type", "parent", "child", "origin"]
                }
            }
        },
        "required": ["joints"]
    })
}

/// Tools that only read and report; the rest can write the files named by out, out_dir or heatmap_out.
const READ_ONLY_TOOLS: &[&str] = &["print_scene", "print_mass", "print_sweep", "print_stiffness", "print_plan", "print_assembly", "print_joints", "print_diff", "print_skin", "print_thickness", "print_profiles"];

/// The tool list an agent sees: [`tools_list_json`] with the joint tree typed once, shared argument help filled in
/// where a tool gave none, and read-only hints. (The raw list stays the one arguments are checked against.)
pub fn tools_list_polished() -> Value {
    let mut tools = tools_list_json();
    for t in tools.as_array_mut().into_iter().flatten() {
        let name = t["name"].as_str().unwrap_or("").to_string();
        if let Some(props) = t["inputSchema"]["properties"].as_object_mut() {
            for (k, v) in props.iter_mut() {
                if k == "joints" && v.get("properties").is_none() && v["type"] == "object" {
                    *v = joint_tree_schema();
                } else if let Some(full) = typed_property(&name, k).filter(|_| v.get("properties").is_none() && v.get("items").is_none_or(|i| i.get("properties").is_none())) {
                    *v = full;
                }
                if v.get("description").is_none() {
                    let help = tool_property_help(&name, k).map(str::to_string).or_else(|| typed_property(&name, k).and_then(|t| t["description"].as_str().map(str::to_string))).or_else(|| property_help(k).map(str::to_string));
                    if let (Some(h), Some(o)) = (help, v.as_object_mut()) {
                        o.insert("description".into(), json!(h));
                    }
                }
            }
        }
        if let (Some(r), Some(d)) = (result_help(&name), t["description"].as_str()) {
            if !d.contains("Result: {") {
                t["description"] = json!(format!("{d} Result: {r}."));
            }
        }
        let read_only = READ_ONLY_TOOLS.contains(&name.as_str());
        t["annotations"] = json!({ "readOnlyHint": read_only, "idempotentHint": true, "openWorldHint": false });
    }
    tools
}

pub fn tools_list_json() -> Value {
    json!([
        {
            "name": "print_check",
            "description": "Audit printability of a part or a multi-part scene for a printer and material. Runs these checks: watertight, wall_thickness, overhangs, bridges, floating_islands, bed_adhesion, clearance (gaps between parts, with near-miss patches), material_and_swaps, and fillets when min_fillet_mm is given; the build volume is checked against the printer. Returns printable (true when no check fails), the status of each check, issues (each names its check, severity and, for a scene, the part, with a location and measured value) and stats. Warnings do not make printable false. printer and material default to bambu_p1s and its usual material (see print_profiles). Writes a file only when heatmap_out is given.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" },
                    "unit": { "type": "string", "enum": ["auto", "m", "mm"] },
                    "scale": { "type": "number" },
                    "heatmap_out": { "type": "string" },
                    "min_clearance_mm": {
                        "type": "number",
                        "description": "Minimum gap between parts in a multi-part scene; overrides the printer/material default."
                    },
                    "clearance_only": {
                        "type": "boolean",
                        "description": "Run only the part-to-part clearance check; skip the per-part print audit (much faster on big multi-part scenes). All other checks are reported as skipped, so a pass says nothing about printability."
                    },
                    "strict_clearance": {
                        "type": "boolean",
                        "description": "Fail any gap under the clearance limit (default: only gaps under half the limit fail; the rest warn)."
                    },
                    "min_fillet_mm": {
                        "type": "number",
                        "description": "Check that inside corners and narrow slots have a fillet of at least this radius (mm); adds a 'fillets' check and an issue per sharper join (distance-field closing; off by default; use >= ~3 voxels)."
                    },
                    "part_materials": {
                        "type": "object",
                        "additionalProperties": { "type": "string" },
                        "description": "Material id (see print_profiles) for named parts, each judged by its own material's limits instead of the scene's (a TPU skin is not held to PLA's walls and overhangs). Implies per_part_audit."
                    },
                    "per_part_audit": {
                        "type": "boolean",
                        "description": "Audit each part as its own print (build volume, islands, overhangs, walls per part; issues name the part) instead of one merged mesh. Far less memory on big scenes; use when the parts are printed separately."
                    },
                    "near_miss_max_patches": {
                        "type": "integer",
                        "description": "For each part pair under the clearance limit, list up to this many separate near-miss places (closest first) in stats.clearance_patches. Default 20; 0 turns it off (faster)."
                    },
                    "near_miss_merge_mm": {
                        "type": "number",
                        "description": "Near-miss points on a part within about this distance (mm) count as one place. Default 5."
                    },
                    "clearance_exemptions": {
                        "type": "array",
                        "description": "Part pairs allowed to sit inside [min_mm, max_mm] (e.g. glue pads). Intersections and gaps below min_mm still fail.",
                        "items": {
                            "type": "object",
                            "properties": {
                                "part_a": { "type": "string" },
                                "part_b": { "type": "string" },
                                "min_mm": { "type": "number" },
                                "max_mm": { "type": "number" },
                                "region": {
                                    "type": "object",
                                    "description": "Optional: apply the band only to faces of part_a within radius_mm of a point (scene mm; which faces count as within is set by 'rule', default: the face centroid). The rest of part_a must meet the normal limit.",
                                    "properties": {
                                        "points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } },
                                        "radius_mm": { "type": "number" },
                                        "rule": { "type": "string", "enum": ["centroid", "any_vertex", "all_vertices", "coverage"], "description": "How a face counts as inside: centroid (default), any_vertex (touches the region), all_vertices (wholly inside) or coverage (at least half its area inside). They differ on coarse faces near the region edge." }
                                    },
                                    "required": ["points", "radius_mm"]
                                }
                            },
                            "required": ["part_a", "part_b", "min_mm", "max_mm"]
                        }
                    }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_scene",
            "description": "List the parts of a scene: for each part its name, bounding box (min, max, size, centre, mm, world), face count, whether it is watertight and its volume, and the box of the whole scene. Call this first on a scene you have not seen: every other tool names parts and takes positions (joint origins, route points, sites, keep-outs) that you read from here instead of guessing. A single mesh file is one part named 'part'. For a big scene: families counts the parts by name prefix (finger_1, finger_2 are family finger), filter? [names or prefix*] lists only those parts, names_only? leaves out the boxes and volumes, limit? cuts the list; total_parts is always the whole scene.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "filter": { "type": "array", "items": { "type": "string" } },
                    "names_only": { "type": "boolean" },
                    "limit": { "type": "integer" },
                    "manifest": { "type": "string" },
                    "manifest_out": { "type": "boolean" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_mass",
            "description": "Mass, centre of mass and inertia tensor of every part of a scene (and of the assembly), from the closed meshes: exact, no sampling. Output in cm^3, grams, mm and g*mm^2 about each body's own centre of mass. Open or empty parts are skipped with a warning. Use before building a robot or any moving design to get link masses.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string", "description": "Path to a mesh/scene file, or an inline Sculta script." },
                    "material": { "type": "string", "description": "Material id; its density is the default for every part." },
                    "density_g_cm3": { "type": "number", "description": "Default density in g/cm^3; overrides the material's." },
                    "part_density": { "type": "object", "description": "Per-part densities in g/cm^3, keyed by part name.", "additionalProperties": { "type": "number" } },
                    "inserts": { "type": "array", "description": "Components seated in parts: [{part, component:{name, envelope, mass_g}, centre, axis?, spin_deg?}]. Their mass, centre and inertia join the part.", "items": { "type": "object" } },
                    "unit": { "type": "string", "description": "m, mm or auto (default)." },
                    "scale": { "type": "number" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_sweep",
            "description": "Swept-motion clearance: move a joint (or every joint) of a scene through its range and report which parts collide, the first angle on each side of rest where they do, and the closest approach. The scene is the rest pose; the joint tree gives named joints between named parts (revolute in degrees, prismatic in mm), with origin and axis in world coordinates.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string", "description": "Path to a multi-part scene or an inline Sculta script." },
                    "joints": { "type": "object", "description": "{\"joints\":[{\"name\",\"type\":\"revolute|continuous|prismatic|fixed\",\"parent\",\"child\",\"origin\":[x,y,z],\"axis\":[x,y,z],\"lower\",\"upper\"}]}" },
                    "joint": { "type": "string", "description": "Sweep only this joint; default every non-fixed joint." },
                    "steps": { "type": "integer", "description": "Samples across the range (default 36)." },
                    "min_gap_mm": { "type": "number", "description": "Also flag pairs closer than this (default 0: overlap only)." },
                    "ignore_pairs": { "type": "array", "items": { "type": "array", "items": { "type": "string" }, "minItems": 2, "maxItems": 2 }, "description": "Part pairs to skip, e.g. two links that overlap by design." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "joints"]
            }
        },
        {
            "name": "print_robot",
            "description": "Export a multi-part scene and a joint tree as a URDF or MJCF robot model: a link per part with mass and inertia from the closed mesh, joints with limits, and one STL per link, written under out_dir (model file plus meshes/). Parts not in the tree are fixed to the root. Open parts are refused.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string", "description": "Path to a multi-part scene or an inline Sculta script." },
                    "joints": { "type": "object", "description": "Joint tree, as for print_sweep." },
                    "out_dir": { "type": "string", "description": "Directory to write into (created; must be inside the server's roots)." },
                    "format": { "type": "string", "enum": ["urdf", "mjcf"], "description": "Default urdf." },
                    "name": { "type": "string", "description": "Robot/model name and file stem; letters, digits, _ - . only." },
                    "material": { "type": "string" },
                    "density_g_cm3": { "type": "number" },
                    "part_density": { "type": "object", "additionalProperties": { "type": "number" } },
                    "inserts": { "type": "array", "description": "Components seated in parts: [{part, component:{name, envelope, mass_g}, centre, axis?, spin_deg?}]. Their mass joins the part's link.", "items": { "type": "object" } },
                    "effort": { "type": "number", "description": "URDF joint effort limit (default 100)." },
                    "velocity": { "type": "number", "description": "URDF joint velocity limit (default 10)." },
                    "attach_loose": { "type": "boolean", "description": "Fold each part no joint mentions (skin, fat, covers) into the link nearest to it, so its mass and inertia move with that link; off, it is fixed to the root link." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "joints", "out_dir"]
            }
        },
        {
            "name": "print_route",
            "description": "Cut tendon/cable channels from a part. Each route is a smooth path through waypoints (mm) swept as a round channel and subtracted. A path tighter than min_bend_radius, or a channel that misses the part, is refused. Writes the cut part as STL and returns each path's length and tightest bend.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string", "description": "Path to a part, a multi-part scene, or an inline Sculta script." },
                    "part": { "type": "string", "description": "Part name when input is a scene." },
                    "routes": { "type": "array", "items": { "type": "object", "properties": {
                        "name": { "type": "string" },
                        "points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } },
                        "radius": { "type": "number" },
                        "min_bend_radius": { "type": "number" }
                    }, "required": ["name", "points", "radius", "min_bend_radius"] } },
                    "out": { "type": "string", "description": "Output STL path (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "routes", "out"]
            }
        },
        {
            "name": "print_layers",
            "description": "Cut a body into concentric layers, outermost first (for example skin, fat, then the structure inside), as separate closed solids that nest without gaps. layers: [{name, t_start, t_end? (thickness grades along axis; default even), color? [r,g,b]}]; core? names what is left inside; axis? 0-2 default 2; voxel? mm. Writes one STL per layer plus layers.3mf (one object per layer, each with its own material) under out_dir, and returns each layer's volume and the share of the body they fill.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "part": { "type": "string", "description": "Part name when input is a scene of several parts." },
                    "layers": { "type": "array", "items": { "type": "object", "properties": { "name": { "type": "string" }, "t_start": { "type": "number" }, "t_end": { "type": "number" }, "color": { "type": "array", "items": { "type": "integer" } } }, "required": ["name", "t_start"] } },
                    "core": { "type": "string" },
                    "core_color": { "type": "array", "items": { "type": "integer" } },
                    "axis": { "type": "integer" },
                    "voxel": { "type": "number" },
                    "out_dir": { "type": "string", "description": "Directory to write into (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" }
                },
                "required": ["input", "layers", "out_dir"]
            }
        },
        {
            "name": "print_interface",
            "description": "Lock two touching solids of different materials (a rigid part and a soft one, two parts of one scene) and check the join. anchors: post {at:{point,normal},shaft_radius,head_radius,length,head_length} (a mushroom post) and rail {at,along,neck,head,depth,length} (a dovetail); the site is on the rigid solid's surface and the normal points into the soft one. The same shape is taken out of the soft solid so the two still meet exactly. bonds? says the material pair bonds on its own (unknown pairs do not). patterns lay out many locks: {pattern: posts_grid, at, nu, nv, pitch, shaft_radius, head_radius, length, head_length} or {pattern: rails_row, at, along, count, pitch, neck, head, depth, length}. blends weave the two materials through each other so the soft one is held by shape, not glue: {at, shape: rect, size:[across,along]} or {at, shape: round, radius}, plus cell, depth? (at least one cell; left out it is sized from the patch: depth_ratio? default 0.4 of the smaller width, since a bigger muscle needs a deeper anchor), voxel?, and infill? {cell, strut, origin?} when the soft part is gyroid infill, so the weave takes the infill's cell and phase and runs into it. two_sided? true weaves both ways in one pass: soft fingers reach back_depth? (default depth) into the rigid solid while rigid ones reach depth into the soft one, through one gyroid with no flat plane between them (needs a rigid side at least back_depth thick; with infill the soft side is the infill sheet, the rigid network wraps it less going out, and the soft fingers in the bone join the infill through a thin overlapping sheet). follow_surface? true measures the depth from the rigid solid's real surface, so the weave hugs a curved bone instead of assuming a flat one (the rigid part must then be at least twice back_depth thick). Without it the names rigid and soft only say which part grows into which: swap them to grow the soft part into the hard one; use a weave for larger patches with room for the soft solid to be at least depth deep, and posts or rails for small or thin ones. Reports the contact area, a status (no_contact, bonded, blended, locked, unbonded) and warnings for an unlocked non-bonding join or a lock smaller than min_feature (default 0.4 mm). Writes rigid.stl and soft.stl under out_dir.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "rigid": { "type": "string", "description": "Part name of the rigid solid." },
                    "soft": { "type": "string", "description": "Part name of the soft solid." },
                    "anchors": { "type": "array", "items": { "type": "object", "properties": { "kind": { "type": "string", "enum": ["post", "rail"] } }, "required": ["kind"] } },
                    "patterns": { "type": "array", "items": { "type": "object", "properties": { "pattern": { "type": "string", "enum": ["posts_grid", "rails_row"] } }, "required": ["pattern"] } },
                    "blends": { "type": "array", "items": { "type": "object", "properties": { "shape": { "type": "string", "enum": ["rect", "round"] }, "size": { "type": "array", "items": { "type": "number" } }, "radius": { "type": "number" }, "cell": { "type": "number" }, "depth": { "type": "number" }, "depth_ratio": { "type": "number" }, "voxel": { "type": "number" }, "two_sided": { "type": "boolean" }, "back_depth": { "type": "number" }, "follow_surface": { "type": "boolean" }, "infill": { "type": "object", "properties": { "cell": { "type": "number" }, "strut": { "type": "number" }, "origin": { "type": "array", "items": { "type": "number" } } }, "required": ["cell", "strut"] } }, "required": ["shape", "cell"] } },
                    "bonds": { "type": "boolean" },
                    "min_feature": { "type": "number" },
                    "touch_tol": { "type": "number" },
                    "out_dir": { "type": "string", "description": "Directory to write into (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "rigid", "soft", "out_dir"]
            }
        },
        {
            "name": "print_harness",
            "description": "Route a wire harness and cut its channels out of the parts. wires: [{name, diameter, min_bend_radius}]. segments: [{name, points (waypoints, world mm), wires:[{wire, count?}], radius? (left out, sized so the wires fill max_fill of the channel), join?:{parent, at 0-1} (a branch peels off an earlier segment; its first point is replaced by the junction), ends? (keep-out names it may reach), joint?, moves_part?, moving_from? (slack across a joint: waypoints from that index move with the part as the joint sweeps its range)}]. keep_outs: [{name, centre, radius}] connector bodies the channels must avoid. joints: a kinematic tree (needed for slack). max_fill? default 0.4, clearance? default 0.3, sweep_steps? default 20, parts? (default all), widen_for_motion? true also cuts the channel as routed at widen_steps? (default 6) poses across each joint's range, in each part's own frame, so the wire's path through the whole motion has room (default off: channels are cut at rest only). clamps: [{segment, at 0-1, length? default 4 mm, grip? default 0.12, taper? ramp mm at each end, default 0 = square step}] strain-relief pinches that squeeze the bundle on a straight run (refused on a bend, off the segment, or where the wire moves with a joint: on a widened joint segment only the fixed run before the joint is allowed, and only fixed parts are pinched). Refuses a bend tighter than the stiffest wire allows, a channel over its fill ratio, or a path through a keep-out. Reports each segment's length, channel radius, fill, tightest bend, branch angle, and for a joint-crossing segment the extra wire needed (and wire to absorb) across the range. Writes the cut parts as STL under out_dir.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "wires": { "type": "array", "items": { "type": "object" } },
                    "segments": { "type": "array", "items": { "type": "object" } },
                    "keep_outs": { "type": "array", "items": { "type": "object" } },
                    "clamps": { "type": "array", "items": { "type": "object" } },
                    "joints": { "type": "object" },
                    "max_fill": { "type": "number" },
                    "clearance": { "type": "number" },
                    "sweep_steps": { "type": "integer" },
                    "widen_for_motion": { "type": "boolean" },
                    "widen_steps": { "type": "integer" },
                    "manifest": { "type": "string" },
                    "parts": { "type": "array", "items": { "type": "string" } },
                    "out_dir": { "type": "string", "description": "Directory to write into (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "wires", "segments", "out_dir"]
            }
        },
        {
            "name": "print_stiffness",
            "description": "Estimate stiffness without any geometry. lattices: [{name, kind cubic|gyroid, cell, strut, strut_end? (grades along the axis), e_solid_mpa, samples?, scale?, exponent?}] gives the solid fraction and effective modulus along the grade (series: the softest end dominates) and across it (side by side), and whether the grade runs monotonically. layers: [{name, thickness, e_mpa}] bottom to top gives through-thickness and in-plane modulus, the neutral axis and the flexural rigidity per mm of width. Cubic lattices use E = E_solid x fraction / 3 (struts loaded along an axis); gyroid uses E = E_solid x fraction^1.5, an estimate: calibrate against a printed test piece, or set scale and exponent.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "lattices": { "type": "array", "items": { "type": "object" } },
                    "layers": { "type": "array", "items": { "type": "object" } }
                }
            }
        },
        {
            "name": "print_plan",
            "description": "Plan a multi-material print of a scene whose parts are each one material. materials: [{name, parts:[scene part names], soft? (checked for tear), tear_min_wall_mm? (default 0.8)}]; every part must be listed once. layer_height? (printer default), layer_zones?: [{z_from, z_to, layer_height}] (bands of model z printed at their own layer height, such as thick layers through a woven interface so fewer swaps are needed; they may not overlap), pauses?: [{after_layer or at_z_mm, note}] (where components are dropped in; at_z_mm takes a pocket's insertion.pause_z_mm and finds the layer from this plan's own layer heights and zones, so it stays right when the height changes), purge_mm3_per_swap? and swap_time_s? to override the printer. Reports each material's first and last layer, the order they are first printed, the swap schedule (planned to end each layer on the material the next layer needs) with swap count, purge volume and mass and swap time; enclosed voids that no part fills, each with a suggested drain site you can pass to a hole op; and soft walls under the tear limit. The first material loaded costs no swap. slice? default true decides which materials are in each layer from a slice through the middle of it (so a sliver that only grazes a layer no longer costs a swap) and reports each material's sliced volume and peak cross-section; a part thinner than a layer everywhere is flagged. false counts a part in every layer any face of it reaches into. Reports mixed_layers and hotspots (runs of layers holding more than one material, most swaps first); what_if_layer_heights? [h, ...] (up to 6) plans again at each base height with the same zones and reports layers, mixed layers, swaps, purge and time, so a thicker height through a weave can be compared before committing. With slice on and an extruding printer it also estimates print_time_min and plastic deposited per material from the slices (walls loops, infill_fraction of the interior, speed_mm_s, layer_overhead_s; per material max_flow_mm3_s and speed_mm_s, because a soft filament is far slower): a guide for comparing plans, not a slicer (no skins, supports or travel).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "materials": { "type": "array", "items": { "type": "object", "properties": { "name": { "type": "string" }, "parts": { "type": "array", "items": { "type": "string" } }, "soft": { "type": "boolean" }, "tear_min_wall_mm": { "type": "number" }, "max_flow_mm3_s": { "type": "number" }, "speed_mm_s": { "type": "number" } }, "required": ["name", "parts"] } },
                    "layer_height": { "type": "number" },
                    "slice": { "type": "boolean" },
                    "what_if_layer_heights": { "type": "array", "items": { "type": "number" } },
                    "walls": { "type": "integer" },
                    "infill_fraction": { "type": "number" },
                    "speed_mm_s": { "type": "number" },
                    "layer_overhead_s": { "type": "number" },
                    "layer_zones": { "type": "array", "items": { "type": "object", "properties": { "z_from": { "type": "number" }, "z_to": { "type": "number" }, "layer_height": { "type": "number" } }, "required": ["z_from", "z_to", "layer_height"] } },
                    "pauses": { "type": "array", "items": { "type": "object" } },
                    "unprinted": { "type": "array", "items": { "type": "string" } },
                    "purge_mm3_per_swap": { "type": "number" },
                    "swap_time_s": { "type": "number" },
                    "thickness_voxel": { "type": "number" },
                    "manifest": { "type": "string" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" }
                },
                "required": ["input", "materials"]
            }
        },
        {
            "name": "print_assembly",
            "description": "Find an assembly order for a scene of parts in their final positions, and check screw access. Each part is slid straight out along a few directions (the six axes, plus directions you give for all parts or for one part, such as its pocket's insertion direction); parts are taken out one at a time from a free direction and the reversed list is the assembly order, fitted from above first where several orders work, and parts that hang off another in the joint tree after it. Reports the order with each part's move-in direction, which directions each part can leave in with everything in place (none = buried), and parts that lock each other in with the fewest parts blocking each. fasteners: [{name, part (driven once this part is in), head [x,y,z], axis (out toward the driver), tool_radius, tool_length, screw_part?}] are checked for a clear driver path against the parts in at that step. Parts that overlap in place are treated as a fit, not a block. fused: [[a, b], ...] names pairs printed as one unit (a woven interface): they do not block each other. dogleg? (default true): a part with no straight way out is tried with a two-leg path, out along one direction for a distance and then away along another (a pin in an L-shaped tunnel); the step then carries then: {move_in, distance_mm}, the slide that seats it after move_in. groups? {name: [part names or prefix*]} plans sub-assemblies for scenes of hundreds or thousands of parts: each group is ordered on its own (only its own parts count, so the cost stays small), then the groups and loose parts are ordered as rigid units; order lists the units (members = parts in a group) and groups gives each group's own order.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "directions": { "type": "array", "items": { "type": "array", "items": { "type": "number" } } },
                    "part_directions": { "type": "object", "additionalProperties": { "type": "array", "items": { "type": "array", "items": { "type": "number" } } } },
                    "fasteners": { "type": "array", "items": { "type": "object" } },
                    "fused": { "type": "array", "items": { "type": "array", "items": { "type": "string" } } },
                    "dogleg": { "type": "boolean" },
                    "groups": { "type": "object", "additionalProperties": { "type": "array", "items": { "type": "string" } } },
                    "joints": { "type": "object" },
                    "min_step_mm": { "type": "number" },
                    "overlap_ok": { "type": "boolean" },
                    "joint_release": { "type": "boolean" },
                    "threads": { "type": "integer" },
                    "soft_parts": { "type": "array", "items": { "type": "string" } },
                    "rigid_parts": { "type": "array", "items": { "type": "string" } },
                    "articulate_mm": { "type": "number" },
                    "auto_fuse_mm": { "type": "number" },
                    "all_free_directions": { "type": "boolean" },
                    "layers": { "type": "array", "items": { "type": "array", "items": { "type": "string" } } },
                    "bonded": { "type": "object", "additionalProperties": { "type": "array", "items": { "type": "string" } } },
                    "manifest": { "type": "string" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_release",
            "description": "Release layer between articulating parts. Joints in a print are not bonded: between the two surfaces of every joint one print layer of viscous gel keeps the next layer from bonding to the one below, and the gel is lost after printing. The gel is an added layer: no part is trimmed or resized. Give joints (a joint tree), pairs, or rigid_parts with articulate_mm (parts within that distance of each other articulate); it applies to every pair in one call, overrides? changes one pair's layer. For each pair reports the film (the space between the surfaces within reach, film_area_mm2), the gel it takes (gel_volume_mm3), the closest the surfaces come and where the gap is under one layer (short_area_mm2, worst_shortfall_mm, with suggest_shift_mm, the move of b that opens a full layer; contact_area_mm2 is where they touch and nothing would separate them), and whether the gel can be lost: the film's edge is walked and tested for a clear way out (edge_samples, open_edge_samples); sealed is true when there is none, and suggest_drain names the thinnest wall to drill through (part, point, direction, wall_mm); max_path_to_exit_mm is the longest way the gel goes through the film to an opening (far_area_mm2 beyond max_drain_mm). ok is true when the layer fits everywhere and the gel can get out. With out_dir the gel is also written as printable solids: gel_<a>__<b>.stl for each pair and release_gel.stl with all of them (one part to print in the gel material); each pair's gel_part gives its file, faces, pieces, watertight and volume_mm3. The gel is the part of a's surface that faces b, thickened toward b by one layer (less where the gap is smaller, so it never goes into b), closed by a back face and walls; where the gap is under a quarter layer no gel is made, and triangles only partly in the film are left bare (skipped_triangles). Writes only when out_dir is given. A heuristic on sampled surfaces (edge tests follow straight headings from the rim): a film that curves round a part may be reported sealed when it is open, so check suggest_drain against the geometry.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "joints": { "type": "object" },
                    "pairs": { "type": "array", "items": { "type": "array", "items": { "type": "string" } } },
                    "rigid_parts": { "type": "array", "items": { "type": "string" } },
                    "articulate_mm": { "type": "number" },
                    "layer_mm": { "type": "number" },
                    "reach_mm": { "type": "number" },
                    "overrides": { "type": "array", "items": { "type": "object" } },
                    "max_drain_mm": { "type": "number" },
                    "removal": { "type": "string" },
                    "manifest": { "type": "string" },
                    "max_samples": { "type": "integer" },
                    "out_dir": { "type": "string" },
                    "space_child": { "type": "boolean" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_joints",
            "description": "Check a joint tree against the geometry and report the static (gravity) load each joint holds. For every joint: how far its origin is from the parent and child surfaces (flagged past tolerance_mm, default 2: a joint should sit where the two parts meet), what it carries (the child and everything below it in the tree, with their mass from the mass model including inserts), and the holding torque (N*mm, revolute and continuous) or force (N, prismatic) at 21 samples across its range with the peak and where it occurs. Other joints are taken at their rest pose. gravity? is a direction (default [0,0,-1]). Uses density_g_cm3? (default the material's) and part_density?. ok is false when any joint has a warning. actuators? [{joint, max_torque_nmm | max_force_n | tendon_force_n with moment_arm_mm}] compares what drives each joint with its peak load: margin is limit over peak, and a margin under safety_factor? (default 1) is a warning and fails ok (a tendon's moment_arm_mm is in the print_harness slack report). Loads are N*mm (N for a slide). Static load only: no motion, friction or inertia.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "joints": { "type": "object" },
                    "density_g_cm3": { "type": "number" },
                    "part_density": { "type": "object", "additionalProperties": { "type": "number" } },
                    "inserts": { "type": "array", "items": { "type": "object" } },
                    "gravity": { "type": "array", "items": { "type": "number" } },
                    "tolerance_mm": { "type": "number" },
                    "actuators": { "type": "array", "items": { "type": "object" } },
                    "safety_factor": { "type": "number" },
                    "attach_loose": { "type": "boolean" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" }
                },
                "required": ["input", "joints"]
            }
        },
        {
            "name": "print_diff",
            "description": "Compare two saved reports (the JSON any print tool returned, for example two print_plan or print_joints results from before and after an edit) and say what changed and which changes are for the worse. Lists line up by name, part, joint, segment or step, so a reordered list still compares. A number counts as changed past rel_tol (default 0.01, a share of the before value) or abs_tol (default 1e-9); regressions are rises in keys where more is worse (swaps, print time, mass, stroke, extra wire, thin-wall counts) and falls in keys where less is worse (clearance, bend radius, wall thickness), and an ok that goes from true to false. Worst first. No geometry is recomputed.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "before": { "type": "object" },
                    "after": { "type": "object" },
                    "rel_tol": { "type": "number" },
                    "abs_tol": { "type": "number" }
                },
                "required": ["before", "after"]
            }
        },
        {
            "name": "print_skin",
            "description": "Check a skin part over the motion of a joint tree. The skin's surface is resampled (sample_mm), each sample is tied to the parts under it by closeness (blend_power, blend_floor_mm; a sample over a joint follows both links), and each moving joint is swept through its range in steps. Reports per step the longest and shortest edge as a ratio of its rest length, the worst stretch and the worst bunching with where they happen, and a pass or fail against max_stretch (default 1.5) and min_ratio (default 0.7). Also reports anchor zones where the skin follows one part and can be bonded, and the blend zone where it must stretch or slide and should stay unbonded. A kinematic estimate, not a soft-body solve. skin: the skin part name (must not be in the joint tree). joints: a kinematic tree. under? (default all other parts), joint? (default every moving joint), steps?, sample_mm?, max_samples?. suggest_cell? (a gyroid cell size, mm) adds suggested_blends: one rect weave patch per anchor zone big enough for it (at a point on the under part facing the skin, size 0.6 of the zone across), ready to pass to print_interface as blends with that rigid and soft part; zones too small are listed in warnings.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string", "description": "Scene file or inline source holding the skin and the parts under it." },
                    "skin": { "type": "string" },
                    "joints": { "type": "object", "description": "Joint tree, as for print_sweep." },
                    "under": { "type": "array", "items": { "type": "string" } },
                    "joint": { "type": "string" },
                    "steps": { "type": "integer" },
                    "sample_mm": { "type": "number" },
                    "blend_power": { "type": "number" },
                    "blend_floor_mm": { "type": "number" },
                    "max_stretch": { "type": "number" },
                    "min_ratio": { "type": "number" },
                    "max_samples": { "type": "integer" },
                    "suggest_cell": { "type": "number" },
                    "manifest": { "type": "string" },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "skin", "joints"]
            }
        },
        {
            "name": "print_split",
            "description": "Split a part along a plane for printing in pieces. Half a is on the side the normal points to. keys: pin (a round pin on half a with a socket of radius + clearance in half b) and bolt (a hole through both halves). A key that is not inside the part, or a result that is not a closed solid, is refused. Writes half_a.stl and half_b.stl under out_dir.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "part": { "type": "string", "description": "Part name when input is a scene of several parts." },
                    "plane": { "type": "object", "properties": { "point": { "type": "array", "items": { "type": "number" } }, "normal": { "type": "array", "items": { "type": "number" } } }, "required": ["point", "normal"] },
                    "keys": { "type": "array", "items": { "type": "object", "properties": {
                        "kind": { "type": "string", "enum": ["pin", "bolt"] },
                        "at": { "type": "array", "items": { "type": "number" } },
                        "radius": { "type": "number" },
                        "depth": { "type": "number" }
                    }, "required": ["kind", "at", "radius", "depth"] } },
                    "clearance": { "type": "number", "description": "Pin-to-socket radial gap in mm (default 0.2)." },
                    "out_dir": { "type": "string", "description": "Directory to write into (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "plane", "out_dir"]
            }
        },
        {
            "name": "print_features",
            "description": "Apply compliance and fit features to one part, in order. ops: shell {t_start, t_end, axis? default 2, voxel?} (hollow wall that grades along the axis); wrap {thickness, gap?, voxel?} (a sleeve around the part); graded_lattice {cell, strut, strut_end, axis 0-2, shell?, kind? cubic|gyroid, voxel?} (strut thickness grades along the axis); living_hinge {at:{point,normal}, along, length, width, depth} (a groove leaving a thin web); hole {at, radius, depth, clearance?, compensation?} (modelled so it prints at radius + clearance); pin {at, radius, length, compensation?} (modelled so it prints at radius); pocket {at, component:{name, envelope:{kind:box,size:[across,along,height]}|{kind:cylinder,radius,length}, mass_g?}, spin_deg?, recess?, clearance? default 0.2, min_wall? default 1} (a pocket cut straight down from the surface for a drop-in component; refused if it leaves less than min_wall of material; the step reports the component mass and centre, and whether it goes in after printing or at a pause layer; a pocket that cannot be filled is refused). build {build_dir? default [0,0,1], layer_height? default 0.2, pause? default true} says how the part is printed. Sites are a surface point and the outward normal; a feature off the surface is refused. Writes the result as STL and returns each step's volume.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "part": { "type": "string", "description": "Part name when input is a scene of several parts." },
                    "ops": { "type": "array", "items": { "type": "object", "properties": { "op": { "type": "string", "enum": ["graded_lattice", "shell", "wrap", "living_hinge", "hole", "pin", "pocket"] } }, "required": ["op"] } },
                    "build": { "type": "object", "properties": { "build_dir": { "type": "array", "items": { "type": "number" } }, "layer_height": { "type": "number" }, "pause": { "type": "boolean" } } },
                    "out": { "type": "string", "description": "Output STL path (must be inside the server's roots)." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input", "ops", "out"]
            }
        },
        {
            "name": "print_thickness",
            "description": "Wall-thickness map of one part: at every face, how far the material runs inward before it ends. Returns min, max, mean, a 10-bin histogram up to cap, and the ten thinnest spots with positions. Accurate to about half a voxel; walls thicker than cap read as cap.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "part": { "type": "string", "description": "Part name when input is a scene of several parts." },
                    "cap": { "type": "number", "description": "Largest wall to measure, mm (default 20)." },
                    "voxel": { "type": "number", "description": "Voxel size in mm (default: automatic)." },
                    "below": { "type": "number", "description": "Also count faces thinner than this, mm." },
                    "unit": { "type": "string" },
                    "scale": { "type": "number" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_prep",
            "description": "Find the orientation that prints best (fewest overhangs and islands, stable on the bed) for a part, and report the best candidate, how many were tried and the print report in that orientation. out? writes the oriented model (format by its extension, as print_export); heatmap_out? writes a severity PNG. Without either it writes nothing.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" },
                    "unit": { "type": "string", "enum": ["auto", "m", "mm"] },
                    "scale": { "type": "number" },
                    "out": { "type": "string" },
                    "heatmap_out": { "type": "string" }
                },
                "required": ["input"]
            }
        },
        {
            "name": "print_export",
            "description": "Write the model to out, in the format of its extension: .3mf (millimetres, compressed, with slicer settings for the printer and material and a thumbnail), .step, .stl, .obj or .glb. orient? turns the part to its best print orientation first (as print_prep). An existing file at out is overwritten. Returns what it wrote.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "input": { "type": "string" },
                    "out": { "type": "string" },
                    "printer": { "type": "string" },
                    "material": { "type": "string" },
                    "unit": { "type": "string", "enum": ["auto", "m", "mm"] },
                    "scale": { "type": "number" },
                    "orient": { "type": "boolean" }
                },
                "required": ["input", "out"]
            }
        },
        {
            "name": "print_profiles",
            "description": "List the built-in printer profiles, material profiles and M2-M5 heat-set inserts, with the ids the printer and material arguments of the other tools take. tech? (fdm, sla, msla, sls) filters printers and materials. Call this first when you need ids or limits (build volume, nozzle, flow, density).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "tech": { "type": "string", "enum": ["fdm", "sla", "msla", "sls"] }
                }
            }
        }
    ])
}

#[derive(Serialize)]
struct McpCheckOutput {
    printable: bool,
    printer_id: String,
    material_id: String,
    part_count: usize,
    unit_scale: UnitScale,
    checks: BTreeMap<String, DfmCheckStatus>,
    issues: Vec<CompactDfmIssue>,
    stats: PrintStats,
    ams_swaps: usize,
    purge_grams: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    heatmap_out: Option<String>,
}

impl McpCheckOutput {
    fn from_report(
        report: DfmReport,
        part_count: usize,
        unit_scale: UnitScale,
        heatmap_out: Option<String>,
    ) -> Self {
        let ams_swaps = report.stats.ams_swap_count;
        let purge_grams = report.stats.purge_mass_g;
        let issues = report.issues.iter().map(CompactDfmIssue::from).collect();
        Self {
            printable: report.printable,
            printer_id: report.printer_id,
            material_id: report.material_id,
            part_count,
            unit_scale,
            checks: report.checks,
            issues,
            stats: report.stats,
            ams_swaps,
            purge_grams,
            heatmap_out,
        }
    }
}

#[derive(Serialize)]
struct McpPrepOutput {
    rotated_from_input: bool,
    candidates_evaluated: usize,
    best: OrientCandidate,
    top_candidates: Vec<OrientCandidate>,
    report: McpCheckOutput,
    #[serde(skip_serializing_if = "Option::is_none")]
    out: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    heatmap_out: Option<String>,
}

#[derive(Serialize)]
struct McpExportOutput {
    ok: bool,
    out: String,
    format: String,
    output_unit: String,
    bytes: usize,
    printer_id: String,
    material_id: String,
    oriented: bool,
    unit_scale: UnitScale,
    parts: usize,
    bbox_min_mm: [f64; 3],
    bbox_max_mm: [f64; 3],
    size_mm: [f64; 3],
}

fn opt_str_arg<'a>(args: &'a Value, keys: &[&str]) -> std::result::Result<Option<&'a str>, String> {
    for &k in keys {
        if let Some(v) = args.get(k) {
            if v.is_null() {
                continue;
            }
            let s = v
                .as_str()
                .ok_or_else(|| format!("'{k}' must be a string"))?;
            return Ok(Some(s));
        }
    }
    Ok(None)
}

fn opt_nonempty_str_arg<'a>(
    args: &'a Value,
    keys: &[&str],
    field_name: &str,
) -> std::result::Result<Option<&'a str>, String> {
    match opt_str_arg(args, keys)? {
        Some(s) if s.trim().is_empty() => Err(format!("'{field_name}' must not be empty")),
        other => Ok(other),
    }
}

fn opt_f64_arg(args: &Value, key: &str) -> std::result::Result<Option<f64>, String> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => {
            let n = v
                .as_f64()
                .ok_or_else(|| format!("'{key}' must be a positive finite number"))?;
            if !n.is_finite() || n <= 0.0 {
                return Err(format!("'{key}' must be finite and > 0, got {n}"));
            }
            Ok(Some(n))
        }
    }
}

fn opt_bool_arg(args: &Value, key: &str, default: bool) -> std::result::Result<bool, String> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v
            .as_bool()
            .ok_or_else(|| format!("'{key}' must be a boolean")),
    }
}

struct CommonResolved {
    loaded_mm: LoadedInput,
    unit_scale: UnitScale,
    printer: &'static PrinterProfile,
    material: &'static MaterialProfile,
}

/// Server-wide settings fixed at start-up (not per call: they protect the server from its caller).
#[derive(Debug, Clone, Copy, Default)]
pub struct McpOptions<'a> {
    /// File reads and writes must be under these folders (empty = unrestricted).
    pub roots: &'a [PathBuf],
    /// Import face cap and per-part face budget (`None` = defaults, `Some(0)` = unlimited).
    pub max_faces: Option<usize>,
}

fn resolve_common(args: &Value, opts: McpOptions<'_>) -> std::result::Result<CommonResolved, String> {
    let input = opt_str_arg(args, &["input", "path", "file", "code", "script"])?
        .ok_or_else(|| "missing 'input' string".to_string())?;
    let printer_id = opt_str_arg(args, &["printer", "printer_id", "profile"])?.unwrap_or(DEFAULT_PRINTER_ID);
    let printer = get_printer(printer_id)
        .ok_or_else(|| PrintError::UnknownPrinter(printer_id.to_string()).to_string())?;
    let material = match opt_str_arg(args, &["material", "material_id", "filament"])? {
        Some(mid) => get_material(mid)
            .ok_or_else(|| PrintError::UnknownMaterial(mid.to_string()).to_string())?,
        None => default_material_for_printer(printer),
    };
    let unit_mode = match opt_str_arg(args, &["unit", "units"])? {
        Some(u) => UnitMode::parse(u).map_err(|e| e.to_string())?,
        None => UnitMode::Auto,
    };
    let scale_mult = opt_f64_arg(args, "scale")?;

    let loaded = load_input_or_inline_with_limits(input, opts.roots, opts.max_faces).map_err(|e| e.to_string())?;
    let unit_scale = loaded
        .resolve_units_and_scale(unit_mode, scale_mult)
        .map_err(|e| e.to_string())?;
    let loaded_mm = loaded
        .try_scaled_to_mm(unit_scale.scale_to_mm)
        .map_err(|e| e.to_string())?;

    Ok(CommonResolved {
        loaded_mm,
        unit_scale,
        printer,
        material,
    })
}

/// Refuse the whole call, before anything is read or written, if any output is outside the roots.
fn check_out_paths(roots: &[PathBuf], paths: &[Option<&String>]) -> std::result::Result<(), String> {
    for p in paths.iter().flatten() {
        sculta_core::fs_roots::check_inside_roots(roots, p, "output path")?;
    }
    Ok(())
}

fn handle_print_check(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let roots = opts.roots;
    let heatmap_out = opt_nonempty_str_arg(args, &["heatmap_out"], "heatmap_out")?.map(str::to_string);
    check_out_paths(roots, &[heatmap_out.as_ref()])?;
    let resolved = resolve_common(args, opts)?;

    let clearance_exemptions: Vec<ClearanceExemption> = match args.get("clearance_exemptions") {
        None | Some(Value::Null) => Vec::new(),
        Some(v) => serde_json::from_value(v.clone())
            .map_err(|e| format!("'clearance_exemptions' is invalid: {e}"))?,
    };
    ClearanceExemption::validate_all(&clearance_exemptions)?;
    let mut part_materials = std::collections::BTreeMap::new();
    match args.get("part_materials") {
        None | Some(Value::Null) => {}
        Some(Value::Object(m)) => {
            for (k, v) in m {
                let id = v.as_str().ok_or_else(|| format!("'part_materials.{k}' must be a material id"))?;
                get_material(id).ok_or_else(|| PrintError::UnknownMaterial(id.to_string()).to_string())?;
                part_materials.insert(k.clone(), id.to_string());
            }
        }
        Some(_) => return Err("'part_materials' must be an object of part name -> material id".into()),
    }
    let opts = DfmOptions {
        min_clearance_mm: opt_f64_arg(args, "min_clearance_mm")?,
        strict_clearance: opt_bool_arg(args, "strict_clearance", false)?,
        clearance_only: opt_bool_arg(args, "clearance_only", false)?,
        per_part_audit: opt_bool_arg(args, "per_part_audit", false)?,
        part_materials,
        min_fillet_mm: opt_f64_arg(args, "min_fillet_mm")?,
        clearance_exemptions,
        near_miss_max_patches: match args.get("near_miss_max_patches") {
            None | Some(Value::Null) => DfmOptions::default().near_miss_max_patches,
            Some(v) => v
                .as_u64()
                .and_then(|n| usize::try_from(n).ok())
                .ok_or("'near_miss_max_patches' must be a whole number >= 0")?,
        },
        near_miss_merge_mm: opt_f64_arg(args, "near_miss_merge_mm")?.unwrap_or(DfmOptions::default().near_miss_merge_mm),
        ..Default::default()
    };
    let report = resolved
        .loaded_mm
        .audit(resolved.printer, resolved.material, &opts);

    if let Some(ref hm_path) = heatmap_out {
        let png = resolved
            .loaded_mm
            .render_heatmap_png(&report, 512)
            .map_err(|e| e.to_string())?;
        std::fs::write(hm_path, &png)
            .map_err(|e| format!("failed writing heatmap '{hm_path}': {e}"))?;
    }

    let out = McpCheckOutput::from_report(
        report,
        resolved.loaded_mm.part_count(),
        resolved.unit_scale,
        heatmap_out,
    );
    serde_json::to_string_pretty(&out).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_prep(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let roots = opts.roots;
    let out_path = opt_nonempty_str_arg(args, &["out", "output", "out_path"], "out")?.map(str::to_string);
    let heatmap_out = opt_nonempty_str_arg(args, &["heatmap_out"], "heatmap_out")?.map(str::to_string);
    check_out_paths(roots, &[out_path.as_ref(), heatmap_out.as_ref()])?;
    let resolved = resolve_common(args, opts)?;

    let (oriented, mut orient_res) = resolved
        .loaded_mm
        .auto_orient_mm(resolved.printer, resolved.material, &DfmOptions::default())
        .map_err(|e| e.to_string())?;

    if let Some(ref path_str) = out_path {
        let p = Path::new(path_str);
        let ext = p.extension().and_then(|s| s.to_str()).unwrap_or("");
        let opts_3mf = Export3mfOptions {
            part_name: oriented.source_label.clone(),
            scale_to_mm: 1.0,
            ..Default::default()
        };
        let bytes = oriented
            .export_to_format_bytes(ext, resolved.printer, resolved.material, &opts_3mf)
            .map_err(|e| e.to_string())?;
        std::fs::write(p, &bytes).map_err(|e| format!("failed writing '{path_str}': {e}"))?;
    }

    if let Some(ref hm_path) = heatmap_out {
        let png = oriented
            .render_heatmap_png(&orient_res.report, 512)
            .map_err(|e| e.to_string())?;
        std::fs::write(hm_path, &png)
            .map_err(|e| format!("failed writing heatmap '{hm_path}': {e}"))?;
    }

    let top_candidates: Vec<OrientCandidate> = orient_res.candidates.drain(..).take(5).collect();
    let report = McpCheckOutput::from_report(
        orient_res.report,
        oriented.part_count(),
        resolved.unit_scale,
        heatmap_out.clone(),
    );
    let out = McpPrepOutput {
        rotated_from_input: orient_res.rotated_from_input,
        candidates_evaluated: orient_res.candidates_evaluated,
        best: orient_res.best,
        top_candidates,
        report,
        out: out_path,
        heatmap_out,
    };
    serde_json::to_string_pretty(&out).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_export(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let roots = opts.roots;
    let out_path = opt_nonempty_str_arg(args, &["out", "output", "out_path"], "out")?
        .ok_or_else(|| "missing 'out' path".to_string())?
        .to_string();
    check_out_paths(roots, &[Some(&out_path)])?;
    let orient = opt_bool_arg(args, "orient", false)?;
    let resolved = resolve_common(args, opts)?;

    let target = if orient {
        resolved
            .loaded_mm
            .auto_orient_mm(resolved.printer, resolved.material, &DfmOptions::default())
            .map_err(|e| e.to_string())?
            .0
    } else {
        resolved.loaded_mm
    };

    let p = Path::new(&out_path);
    let ext = p
        .extension()
        .and_then(|s| s.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default();
    let opts_3mf = Export3mfOptions {
        part_name: target.source_label.clone(),
        scale_to_mm: 1.0,
        ..Default::default()
    };

    let bytes = target
        .export_to_format_bytes(&ext, resolved.printer, resolved.material, &opts_3mf)
        .map_err(|e| e.to_string())?;
    std::fs::write(p, &bytes).map_err(|e| format!("failed writing '{out_path}': {e}"))?;

    let bb = target.aabb();
    let sz = bb.size();
    let output_unit = crate::export_format_output_unit(&ext).to_string();
    let out = McpExportOutput {
        ok: true,
        out: out_path,
        format: ext,
        output_unit,
        bytes: bytes.len(),
        printer_id: resolved.printer.id.to_string(),
        material_id: resolved.material.id.to_string(),
        oriented: orient,
        unit_scale: resolved.unit_scale,
        parts: target.part_count(),
        bbox_min_mm: bb.min.to_array(),
        bbox_max_mm: bb.max.to_array(),
        size_mm: sz.to_array(),
    };
    serde_json::to_string_pretty(&out).map_err(|e| format!("json serialization failed: {e}"))
}

/// Components seated in parts, from an optional `inserts` array argument.
fn parse_inserts(args: &Value) -> std::result::Result<Vec<sculta_core::component::Insert>, String> {
    match args.get("inserts") {
        None | Some(Value::Null) => Ok(Vec::new()),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| format!("'inserts' is invalid: {e}")),
    }
}

fn handle_print_scene(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let filter: Vec<String> = match args.get("filter") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::String(f)) => vec![f.clone()],
        Some(Value::Array(a)) => a.iter().map(|v| v.as_str().map(str::to_string).ok_or_else(|| "'filter' must be names or prefix* patterns".to_string())).collect::<Result<_, _>>()?,
        Some(_) => return Err("'filter' must be a name, a prefix* pattern or a list of them".into()),
    };
    let q = crate::scene_info::SceneQuery {
        filter,
        names_only: opt_bool_arg(args, "names_only", false)?,
        limit: args.get("limit").and_then(Value::as_u64).map_or(0, |n| n as usize),
        manifest: args.get("manifest").and_then(Value::as_str).map(str::to_string),
        manifest_out: opt_bool_arg(args, "manifest_out", false)?,
    };
    let info = common.loaded_mm.scene_info(&q)?;
    serde_json::to_string_pretty(&info).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_mass(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let density = opt_f64_arg(args, "density_g_cm3")?.unwrap_or(common.material.density_g_cm3);
    let mut part_density = std::collections::BTreeMap::new();
    match args.get("part_density") {
        None | Some(Value::Null) => {}
        Some(Value::Object(m)) => {
            for (k, v) in m {
                let d = v.as_f64().ok_or_else(|| format!("'part_density.{k}' must be a number"))?;
                part_density.insert(k.clone(), d);
            }
        }
        Some(_) => return Err("'part_density' must be an object of name -> g/cm3".into()),
    }
    let report = common.loaded_mm.mass_report_with(density, &part_density, &parse_inserts(args)?)?;
    serde_json::to_string_pretty(&report).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_sweep(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let tree: sculta_core::kinematics::KinematicTree = serde_json::from_value(
        args.get("joints").cloned().ok_or_else(|| "missing 'joints'".to_string())?,
    )
    .map_err(|e| format!("'joints' is invalid: {e}"))?;
    let mut so = crate::sweep::SweepOptions::default();
    if let Some(v) = args.get("steps").filter(|v| !v.is_null()) {
        so.steps = v.as_u64().ok_or_else(|| "'steps' must be a whole number".to_string())? as usize;
    }
    if let Some(g) = opt_f64_arg(args, "min_gap_mm")? {
        so.min_gap_mm = g;
    }
    if let Some(v) = args.get("ignore_pairs").filter(|v| !v.is_null()) {
        let list = v.as_array().ok_or_else(|| "'ignore_pairs' must be a list of [a, b]".to_string())?;
        for p in list {
            let pair = p.as_array().filter(|a| a.len() == 2).ok_or_else(|| "each ignore pair must be [a, b]".to_string())?;
            let (a, b) = (pair[0].as_str(), pair[1].as_str());
            so.ignore_pairs.push((
                a.ok_or_else(|| "ignore pair names must be strings".to_string())?.to_string(),
                b.ok_or_else(|| "ignore pair names must be strings".to_string())?.to_string(),
            ));
        }
    }
    let joint = opt_str_arg(args, &["joint"])?;
    let reports = common.loaded_mm.sweep_joints(&tree, joint, &so)?;
    let clean = reports.iter().all(|r| r.collision_free);
    serde_json::to_string_pretty(&json!({ "collision_free": clean, "sweeps": reports }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_robot(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    use crate::robot_export::{write_robot_export, RobotFormat, RobotOptions};
    let out_dir = opt_str_arg(args, &["out_dir"])?.ok_or_else(|| "missing 'out_dir'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out_dir, "output path")?;
    let common = resolve_common(args, opts)?;
    let tree: sculta_core::kinematics::KinematicTree = serde_json::from_value(
        args.get("joints").cloned().ok_or_else(|| "missing 'joints'".to_string())?,
    )
    .map_err(|e| format!("'joints' is invalid: {e}"))?;
    let format = match opt_str_arg(args, &["format"])? {
        None | Some("urdf") => RobotFormat::Urdf,
        Some("mjcf") => RobotFormat::Mjcf,
        Some(other) => return Err(format!("'format' must be urdf or mjcf, got '{other}'")),
    };
    let mut part_density = std::collections::BTreeMap::new();
    match args.get("part_density") {
        None | Some(Value::Null) => {}
        Some(Value::Object(m)) => {
            for (k, v) in m {
                part_density.insert(k.clone(), v.as_f64().ok_or_else(|| format!("'part_density.{k}' must be a number"))?);
            }
        }
        Some(_) => return Err("'part_density' must be an object of name -> g/cm3".into()),
    }
    let ro = RobotOptions {
        name: opt_str_arg(args, &["name"])?.unwrap_or("robot").to_string(),
        format,
        default_density: opt_f64_arg(args, "density_g_cm3")?.unwrap_or(common.material.density_g_cm3),
        part_density,
        inserts: parse_inserts(args)?,
        effort: opt_f64_arg(args, "effort")?.unwrap_or(100.0),
        velocity: opt_f64_arg(args, "velocity")?.unwrap_or(10.0),
        attach_loose: args.get("attach_loose").and_then(Value::as_bool).unwrap_or(false),
    };
    let export = common.loaded_mm.export_robot(&tree, &ro)?;
    let model = write_robot_export(&export, std::path::Path::new(out_dir))?;
    serde_json::to_string_pretty(&json!({
        "model": model.display().to_string(),
        "meshes": export.meshes.iter().map(|(n, _)| format!("meshes/{n}")).collect::<Vec<_>>(),
    }))
    .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_route(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out = opt_str_arg(args, &["out"])?.ok_or_else(|| "missing 'out'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out, "output path")?;
    let common = resolve_common(args, opts)?;
    let routes: Vec<sculta_core::routing::Route> =
        serde_json::from_value(args.get("routes").cloned().ok_or_else(|| "missing 'routes'".to_string())?)
            .map_err(|e| format!("'routes' is invalid: {e}"))?;
    let res = common.loaded_mm.cut_routes(opt_str_arg(args, &["part"])?, &routes)?;
    let bytes = sculta_core::export::write_stl_binary_bytes(&res.mesh)?;
    std::fs::write(out, bytes).map_err(|e| format!("cannot write '{out}': {e}"))?;
    serde_json::to_string_pretty(&json!({ "out": out, "routes": res.routes }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_split(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out_dir = opt_str_arg(args, &["out_dir"])?.ok_or_else(|| "missing 'out_dir'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out_dir, "output path")?;
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["plane", "keys", "clearance"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::split_part::SplitSpec =
        serde_json::from_value(Value::Object(spec)).map_err(|e| format!("split spec is invalid: {e}"))?;
    let out = common.loaded_mm.split_part(opt_str_arg(args, &["part"])?, &spec)?;
    let d = std::path::Path::new(out_dir);
    std::fs::create_dir_all(d).map_err(|e| format!("cannot create '{out_dir}': {e}"))?;
    for (n, b) in [("half_a.stl", &out.a_stl), ("half_b.stl", &out.b_stl)] {
        std::fs::write(d.join(n), b).map_err(|e| format!("cannot write '{n}': {e}"))?;
    }
    serde_json::to_string_pretty(&json!({
        "half_a": d.join("half_a.stl").display().to_string(),
        "half_b": d.join("half_b.stl").display().to_string(),
        "volume_a_mm3": out.volume_a_mm3,
        "volume_b_mm3": out.volume_b_mm3,
    }))
    .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_assembly(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["directions", "part_directions", "fasteners", "fused", "dogleg", "groups", "joints", "min_step_mm", "overlap_ok", "joint_release", "threads", "soft_parts", "rigid_parts", "articulate_mm", "auto_fuse_mm", "all_free_directions", "layers", "bonded", "manifest"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::assembly::AssemblySpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("assembly spec is invalid: {e}"))?;
    let rep = common.loaded_mm.assembly_plan(&spec)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_release(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out_dir = opt_str_arg(args, &["out_dir"])?;
    if let Some(d) = out_dir {
        sculta_core::fs_roots::check_inside_roots(opts.roots, d, "output path")?;
    }
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["joints", "pairs", "rigid_parts", "articulate_mm", "layer_mm", "reach_mm", "overrides", "max_drain_mm", "removal", "manifest", "max_samples", "space_child"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::release::ReleaseSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("release spec is invalid: {e}"))?;
    let Some(dir) = out_dir else {
        let rep = common.loaded_mm.release_check(&spec)?;
        return serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"));
    };
    let mut out = common.loaded_mm.release_gel(&spec)?;
    let files = out.write_into(std::path::Path::new(dir))?;
    let mut v = serde_json::to_value(&out.report).map_err(|e| format!("json serialization failed: {e}"))?;
    v["out_dir"] = json!(dir);
    v["files"] = json!(files);
    serde_json::to_string_pretty(&v).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_joints(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["joints", "density_g_cm3", "part_density", "inserts", "gravity", "tolerance_mm", "actuators", "safety_factor", "attach_loose"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::joints::JointsSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("joints spec is invalid: {e}"))?;
    let rep = common.loaded_mm.joints_check(&spec, common.material.density_g_cm3)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_diff(args: &Value) -> std::result::Result<String, String> {
    let get = |k: &str| args.get(k).cloned().ok_or_else(|| format!("missing '{k}'"));
    let rel = opt_f64_arg(args, "rel_tol")?.unwrap_or(0.01);
    let abs = opt_f64_arg(args, "abs_tol")?.unwrap_or(1e-9);
    let rep = crate::diff::diff_reports(&get("before")?, &get("after")?, rel, abs)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_skin(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["skin", "joints", "under", "joint", "steps", "sample_mm", "blend_power", "blend_floor_mm", "max_stretch", "min_ratio", "max_samples", "suggest_cell", "manifest"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::skin::SkinSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("skin spec is invalid: {e}"))?;
    let rep = common.loaded_mm.skin_check(&spec)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_plan(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["materials", "layer_height", "layer_zones", "slice", "what_if_layer_heights", "walls", "infill_fraction", "speed_mm_s", "layer_overhead_s", "pauses", "unprinted", "purge_mm3_per_swap", "swap_time_s", "thickness_voxel", "manifest"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::plan::PlanSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("plan spec is invalid: {e}"))?;
    let rep = common.loaded_mm.print_plan(common.printer, common.material, &spec)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_stiffness(args: &Value) -> std::result::Result<String, String> {
    let mut spec = serde_json::Map::new();
    for k in ["lattices", "layers"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::stiffness::StiffnessSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("stiffness spec is invalid: {e}"))?;
    let rep = crate::stiffness::run(&spec)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_harness(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out_dir = opt_str_arg(args, &["out_dir"])?.ok_or_else(|| "missing 'out_dir'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out_dir, "output path")?;
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["wires", "segments", "keep_outs", "clamps", "joints", "max_fill", "clearance", "sweep_steps", "parts", "widen_for_motion", "widen_steps", "manifest"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::harness::HarnessSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("harness spec is invalid: {e}"))?;
    let res = common.loaded_mm.route_harness(&spec)?;
    let files = res.write_into(std::path::Path::new(out_dir))?;
    serde_json::to_string_pretty(&json!({ "report": res.report, "out_dir": out_dir, "files": files }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_interface(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out_dir = opt_str_arg(args, &["out_dir"])?.ok_or_else(|| "missing 'out_dir'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out_dir, "output path")?;
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["rigid", "soft", "anchors", "patterns", "blends", "bonds", "min_feature", "touch_tol"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::interface::InterfaceSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("interface spec is invalid: {e}"))?;
    let res = common.loaded_mm.interface(&spec)?;
    let files = res.write_into(std::path::Path::new(out_dir))?;
    serde_json::to_string_pretty(&json!({ "report": res.report, "out_dir": out_dir, "files": files }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_layers(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out_dir = opt_str_arg(args, &["out_dir"])?.ok_or_else(|| "missing 'out_dir'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out_dir, "output path")?;
    let common = resolve_common(args, opts)?;
    let mut spec = serde_json::Map::new();
    for k in ["layers", "core", "core_color", "axis", "voxel"] {
        if let Some(v) = args.get(k) {
            spec.insert(k.to_string(), v.clone());
        }
    }
    let spec: crate::layers::LayersSpec = serde_json::from_value(Value::Object(spec)).map_err(|e| format!("layers spec is invalid: {e}"))?;
    let res = common.loaded_mm.layer_stack(opt_str_arg(args, &["part"])?, &spec)?;
    let files = res.write_into(std::path::Path::new(out_dir), common.printer, common.material)?;
    serde_json::to_string_pretty(&json!({ "layers": res.layers, "body_volume_mm3": res.body_volume_mm3, "filled_pct": res.filled_pct, "out_dir": out_dir, "files": files }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_features(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let out = opt_str_arg(args, &["out"])?.ok_or_else(|| "missing 'out'".to_string())?;
    sculta_core::fs_roots::check_inside_roots(opts.roots, out, "output path")?;
    let common = resolve_common(args, opts)?;
    let ops = args.get("ops").cloned().ok_or_else(|| "missing 'ops'".to_string())?;
    let spec: crate::features::FeatureSpec =
        serde_json::from_value(json!({ "ops": ops, "build": args.get("build").cloned().unwrap_or_else(|| json!({})) })).map_err(|e| format!("'ops' or 'build' is invalid: {e}"))?;
    let res = common.loaded_mm.apply_features(opt_str_arg(args, &["part"])?, &spec)?;
    std::fs::write(out, &res.stl).map_err(|e| format!("cannot write '{out}': {e}"))?;
    serde_json::to_string_pretty(&json!({ "out": out, "steps": res.steps }))
        .map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_thickness(args: &Value, opts: McpOptions<'_>) -> std::result::Result<String, String> {
    let common = resolve_common(args, opts)?;
    let cap = opt_f64_arg(args, "cap")?.unwrap_or(20.0);
    let voxel = opt_f64_arg(args, "voxel")?.unwrap_or(0.0);
    let rep = common.loaded_mm.thickness_report(opt_str_arg(args, &["part"])?, cap, voxel, opt_f64_arg(args, "below")?)?;
    serde_json::to_string_pretty(&rep).map_err(|e| format!("json serialization failed: {e}"))
}

fn handle_print_profiles(args: &Value) -> std::result::Result<String, String> {
    let tech = match opt_str_arg(args, &["tech", "technology"])? {
        Some(t) => Some(parse_tech(t).map_err(|e| e.to_string())?),
        None => None,
    };
    let payload = json!({
        "printers": list_printers(tech),
        "materials": list_materials(tech),
        "heat_inserts": list_heat_inserts(),
    });
    serde_json::to_string_pretty(&payload).map_err(|e| format!("json serialization failed: {e}"))
}

/// A misspelt argument must not be silently ignored (it would run with defaults and look fine):
/// every key has to be one the tool's own schema lists.
fn reject_unknown_arguments(name: &str, args: &Value) -> std::result::Result<(), String> {
    let tools = tools_list_json();
    let Some(props) = tools
        .as_array()
        .and_then(|t| t.iter().find(|t| t["name"] == name))
        .and_then(|t| t["inputSchema"]["properties"].as_object())
    else {
        return Ok(());
    };
    let known: Vec<&str> = props.keys().map(String::as_str).collect();
    for key in args.as_object().into_iter().flatten().map(|(k, _)| k) {
        if !known.contains(&key.as_str()) {
            return Err(format!("unknown argument '{key}' for {name} (known: {})", known.join(", ")));
        }
    }
    Ok(())
}

fn handle_tool_call(
    name: &str,
    args: &Value,
    opts: McpOptions<'_>,
) -> std::result::Result<String, String> {
    if !args.is_object() {
        return Err("'arguments' must be an object".into());
    }
    reject_unknown_arguments(name, args)?;
    // A manifest is read from disk by six tools: it must be inside the server's roots like every other path an argument names.
    if let Some(m) = args.get("manifest").and_then(Value::as_str) {
        sculta_core::fs_roots::check_inside_roots(opts.roots, m, "manifest path")?;
    }
    match name {
        "print_check" => handle_print_check(args, opts),
        "print_scene" => handle_print_scene(args, opts),
        "print_mass" => handle_print_mass(args, opts),
        "print_sweep" => handle_print_sweep(args, opts),
        "print_robot" => handle_print_robot(args, opts),
        "print_route" => handle_print_route(args, opts),
        "print_split" => handle_print_split(args, opts),
        "print_layers" => handle_print_layers(args, opts),
        "print_interface" => handle_print_interface(args, opts),
        "print_harness" => handle_print_harness(args, opts),
        "print_stiffness" => handle_print_stiffness(args),
        "print_plan" => handle_print_plan(args, opts),
        "print_assembly" => handle_print_assembly(args, opts),
        "print_release" => handle_print_release(args, opts),
        "print_joints" => handle_print_joints(args, opts),
        "print_diff" => handle_print_diff(args),
        "print_skin" => handle_print_skin(args, opts),
        "print_features" => handle_print_features(args, opts),
        "print_thickness" => handle_print_thickness(args, opts),
        "print_prep" => handle_print_prep(args, opts),
        "print_export" => handle_print_export(args, opts),
        "print_profiles" => handle_print_profiles(args),
        other => Err(format!("unknown tool '{other}'")),
    }
}

pub fn handle_jsonrpc_value(req: &Value) -> Option<Value> {
    handle_jsonrpc_value_with_roots(req, &[])
}

/// Like [`handle_jsonrpc_value`], but tool file reads and writes must be under `roots`
/// (empty = unrestricted).
pub fn handle_jsonrpc_value_with_roots(req: &Value, roots: &[PathBuf]) -> Option<Value> {
    handle_jsonrpc_value_with_options(req, McpOptions { roots, max_faces: None })
}

/// Like [`handle_jsonrpc_value`], with explicit server options.
pub fn handle_jsonrpc_value_with_options(req: &Value, opts: McpOptions<'_>) -> Option<Value> {
    let Some(obj) = req.as_object() else {
        return Some(json!({
            "jsonrpc": "2.0",
            "id": null,
            "error": {
                "code": -32600,
                "message": "invalid request: expected JSON object"
            }
        }));
    };
    let id = obj.get("id").cloned()?;
    let method = obj.get("method").and_then(Value::as_str).unwrap_or("");

    let resp = match method {
        "initialize" => json!({
            "jsonrpc": "2.0",
            "id": id,
            "result": {
                "protocolVersion": "2024-11-05",
                "capabilities": { "tools": {} },
                "serverInfo": {
                    "name": "sculta-print-mcp",
                    "version": env!("CARGO_PKG_VERSION")
                },
                "instructions": SERVER_INSTRUCTIONS
            }
        }),
        "ping" => json!({ "jsonrpc": "2.0", "id": id, "result": {} }),
        "tools/list" => json!({
            "jsonrpc": "2.0",
            "id": id,
            "result": { "tools": tools_list_polished() }
        }),
        "tools/call" => {
            let Some(params) = obj.get("params").and_then(Value::as_object) else {
                return Some(json!({
                    "jsonrpc": "2.0",
                    "id": id,
                    "error": {
                        "code": -32602,
                        "message": "invalid params: expected object"
                    }
                }));
            };
            let Some(name) = params
                .get("name")
                .and_then(Value::as_str)
                .filter(|s| !s.trim().is_empty())
            else {
                return Some(json!({
                    "jsonrpc": "2.0",
                    "id": id,
                    "error": {
                        "code": -32602,
                        "message": "invalid params: missing non-empty tool 'name'"
                    }
                }));
            };
            let args = match params.get("arguments") {
                None | Some(Value::Null) => json!({}),
                Some(v) => v.clone(),
            };
            let (is_err, text) = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                handle_tool_call(name, &args, opts)
            })) {
                Ok(Ok(text)) => (false, text),
                Ok(Err(e)) => (true, format!("ERR: {e}")),
                Err(payload) => {
                    let msg = payload
                        .downcast_ref::<&str>()
                        .copied()
                        .or_else(|| payload.downcast_ref::<String>().map(String::as_str))
                        .unwrap_or("internal panic");
                    (true, format!("ERR: internal panic in tool '{name}': {msg}"))
                }
            };
            json!({
                "jsonrpc": "2.0",
                "id": id,
                "result": {
                    "content": [{ "type": "text", "text": text }],
                    "isError": is_err
                }
            })
        }
        _ => json!({
            "jsonrpc": "2.0",
            "id": id,
            "error": {
                "code": -32601,
                "message": format!("method not found: {method}")
            }
        }),
    };
    Some(resp)
}

pub fn handle_jsonrpc_request(line: &str) -> Option<String> {
    handle_jsonrpc_request_with_roots(line, &[])
}

/// Like [`handle_jsonrpc_request`], with file access limited to `roots` (empty = unrestricted).
pub fn handle_jsonrpc_request_with_roots(line: &str, roots: &[PathBuf]) -> Option<String> {
    handle_jsonrpc_request_with_options(line, McpOptions { roots, max_faces: None })
}

/// Like [`handle_jsonrpc_request`], with explicit server options.
pub fn handle_jsonrpc_request_with_options(line: &str, opts: McpOptions<'_>) -> Option<String> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return None;
    }
    let req: Value = match serde_json::from_str(trimmed) {
        Ok(v) => v,
        Err(e) => {
            let err = json!({
                "jsonrpc": "2.0",
                "id": null,
                "error": {
                    "code": -32700,
                    "message": format!("parse error: {e}")
                }
            });
            return Some(err.to_string());
        }
    };
    handle_jsonrpc_value_with_options(&req, opts).map(|v| v.to_string())
}

pub fn run_mcp_stdio() -> crate::Result<()> {
    run_mcp_stdio_with_roots(&[])
}

/// Run the stdio server with file access limited to `roots` (empty = unrestricted).
pub fn run_mcp_stdio_with_roots(roots: &[PathBuf]) -> crate::Result<()> {
    run_mcp_stdio_with_options(McpOptions { roots, max_faces: None })
}

/// Run the stdio server with explicit server options.
pub fn run_mcp_stdio_with_options(opts: McpOptions<'_>) -> crate::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();

    loop {
        let mut line = String::new();
        let n = stdin.read_line(&mut line)?;
        if n == 0 {
            break;
        }
        if let Some(resp) = handle_jsonrpc_request_with_options(&line, opts) {
            let mut out = io::BufWriter::new(stdout.lock());
            writeln!(out, "{resp}")?;
            out.flush()?;
        }
    }
    Ok(())
}
