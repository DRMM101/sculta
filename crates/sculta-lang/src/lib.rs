//! sculta-lang: Parsers and transactional evaluators for Sculta's modeling languages.
//!
//! - `pipeline` (`Sculta-Pipe`, default): Declarative pipe notation
//!   (`name = prim(...) | op(...)`) with named keyword arguments and semantic selectors.
//! - `compact` (`Sculta-DSL`): Positional line-oriented notation
//!   (`new f box 4 2 .4` / `sub f cyl .5 1 @ ...`).

pub mod compact;
pub mod pipeline;

use sculta_core::{Observation, Scene, SceneError};
use std::fmt;
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

/// Typed error returned by `eval_script_typed`, eliminating string-sniffing at CLI/server boundaries.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LangError {
    InvariantViolation {
        context: String,
        part: String,
        reason: String,
    },
    Message(String),
}

impl LangError {
    pub fn from_scene(context: impl Into<String>, err: SceneError) -> Self {
        let context = context.into();
        match err {
            SceneError::InvariantViolation { part, reason } => Self::InvariantViolation {
                context,
                part,
                reason,
            },
            other => Self::Message(format!("{context}: {other}")),
        }
    }

    pub fn is_invariant_violation(&self) -> bool {
        matches!(self, Self::InvariantViolation { .. })
    }
}

impl fmt::Display for LangError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvariantViolation {
                context,
                part,
                reason,
            } => write!(
                f,
                "{context}: invariant violation on '{part}': {reason} (auto-rolled back)"
            ),
            Self::Message(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for LangError {}

impl From<String> for LangError {
    fn from(s: String) -> Self {
        Self::Message(s)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dialect {
    Pipe,
    Compact,
}

impl Dialect {
    pub fn parse_name(s: &str) -> Result<Self, String> {
        match s.to_lowercase().as_str() {
            "pipe" | "sculta-pipe" | "a" | "default" => Ok(Self::Pipe),
            "compact" | "dsl" | "sculta-dsl" | "b" => Ok(Self::Compact),
            _ => Err(format!("unknown dialect '{s}' (use 'pipe' or 'compact')")),
        }
    }
}

/// Evaluate a script in the chosen dialect against a Scene, returning a compact Observation.
/// On any error, the Scene is automatically rolled back to its pre-eval state (transactional!).
pub fn eval_script(scene: &mut Scene, dialect: Dialect, src: &str) -> Result<Observation, String> {
    eval_script_typed(scene, dialect, src).map_err(|e| e.to_string())
}

/// Typed variant of [`eval_script`] returning [`LangError`] so callers can distinguish
/// strict invariant violations without substring sniffing.
pub fn eval_script_typed(
    scene: &mut Scene,
    dialect: Dialect,
    src: &str,
) -> Result<Observation, LangError> {
    eval_script_with_unit_typed(scene, dialect, src, None)
}

/// Apply an optional starting unit inside the same undo/rollback boundary as the script.
pub fn eval_script_with_unit(
    scene: &mut Scene,
    dialect: Dialect,
    src: &str,
    unit: Option<sculta_core::Unit>,
) -> Result<Observation, String> {
    eval_script_with_unit_typed(scene, dialect, src, unit).map_err(|e| e.to_string())
}

/// Typed variant of [`eval_script_with_unit`] using `Scene::with_transaction`.
pub fn eval_script_with_unit_typed(
    scene: &mut Scene,
    dialect: Dialect,
    src: &str,
    unit: Option<sculta_core::Unit>,
) -> Result<Observation, LangError> {
    #[cfg(not(target_arch = "wasm32"))]
    let t0 = Instant::now();
    let prev = scene.invariants_map();
    scene.with_transaction(|sc| {
        if let Some(unit) = unit {
            sc.unit = unit;
        }
        sc.take_notes();
        sc.take_warnings();
        match dialect {
            Dialect::Pipe => pipeline::eval_pipe_typed(sc, src),
            Dialect::Compact => compact::eval_compact(sc, src).map_err(|e| {
                if is_invariant_violation_err(&e) {
                    LangError::InvariantViolation {
                        context: String::new(),
                        part: String::new(),
                        reason: e,
                    }
                } else {
                    LangError::Message(e)
                }
            }),
        }
    })?;
    #[cfg(not(target_arch = "wasm32"))]
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    #[cfg(target_arch = "wasm32")]
    let ms = 0.0;
    Ok(scene.observe(ms, Some(&prev)))
}

/// Import the files a pipe script `load`s on several threads before it runs, so evaluation finds
/// each mesh ready. The script text is scanned for `load("path")` / `import("path")` calls that
/// start with a string literal (optionally followed by a `yup` flag); anything else, such as a
/// path held in a variable, is simply imported when the script reaches it. Results are unchanged:
/// each file is imported exactly as `load` would, and a file that fails is left for the script to
/// report. Worth calling for scripts that load many large meshes.
pub fn prefetch_script_imports(scene: &mut Scene, src: &str) {
    scene.prefetch_imports(&scan_import_calls(src));
}

fn scan_import_calls(src: &str) -> Vec<(String, Option<bool>)> {
    let bytes = src.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        // Byte-wise: `i` advances one byte at a time, so slicing `src` here would panic inside a
        // multi-byte character (a comment like "# 5 µm" in any script).
        let rest = &bytes[i..];
        let kw_len = if rest.starts_with(b"load(") {
            4
        } else if rest.starts_with(b"import(") {
            6
        } else {
            0
        };
        let at_boundary = i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
        if kw_len == 0 || !at_boundary {
            i += 1;
            continue;
        }
        let mut j = i + kw_len + 1; // past the opening paren
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        i = j.max(i + 1);
        if j >= bytes.len() || bytes[j] != b'"' {
            continue;
        }
        let Some(len) = src[j + 1..].find('"') else { break };
        let path = &src[j + 1..j + 1 + len];
        i = j + 2 + len;
        if path.contains('\\') || path.contains('\n') {
            continue;
        }
        let tail = src[i..].trim_start();
        let yup = tail
            .strip_prefix(',')
            .map(str::trim_start)
            .map(|t| t.strip_prefix("yup").map_or(t, |u| u.trim_start().strip_prefix('=').map_or(t, str::trim_start)))
            .and_then(|t| {
                let word_end = t.find(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).unwrap_or(t.len());
                match &t[..word_end] {
                    "true" => Some(true),
                    "false" => Some(false),
                    _ => None,
                }
            });
        out.push((path.to_string(), yup));
    }
    out
}

/// Returns true when an `eval_script` error string originated from a strict manifold/invariant
/// violation (`SceneError::InvariantViolation`), so CLIs can exit with the documented code `3`.
pub fn is_invariant_violation_err(err: &str) -> bool {
    err.contains("invariant violation on '")
}

/// Formal GBNF grammar for zero-syntax-error constrained decoding (llama.cpp / XGrammar / vLLM).
pub const SPEC_PIPE_GBNF: &str = include_str!("../../../grammar/sculta_pipe.gbnf");

/// Concise reference for Sculta-Pipe (~485 o200k tokens).
/// Keeps core MCP tool schemas strictly under 800 tokens; advanced topics load on demand via `spec_topic`.
pub const SPEC_PIPE: &str = r#"Sculta-Pipe (Z-up, watertight, default m; scalars persist):
name = expr | op (multi-line |; _tmp local; del("name"); def f(a=1)=expr; [e for i in range(n)] (a mesh list pipes as its union; add/cut/union([..])); math +-*/ sqrt sin cos tan asin acos atan atan2 abs pi; last exports; pass --scene (CLI) or scene=true (MCP) to export/render ALL parts).
Prims (at=(x,y,z)|[...], z0=Z, rot=(rx,ry,rz)):
box(sx,sy,sz) cyl(r,h,segs=32,axis=z) [6:k*60deg] cone(r0,r1,h,segs=32) sphere(r,segs=32,rings=) torus(R,r,segs=32,rings=) pipe(ro,ri,h)
revolve([(r,z),...],segs=32) extrude2d([(x,y),...],z0,z1,holes=) loft([(z,[(x,y),...]),...],t=0) sheet([[(x,y,z),...],...],t=0.02,closed=false) gear(z,m=,h=,bore=)
arc_tube(center=,rx=,rz=,start=-90,end=90,r=) tube([(x,y,z),...],r=) thread(r0,r1,pitch,turns) text3d("T",height=,depth=)
Ops (| or op(m,...); add/cut take at=):
add(b,at=) cut(b,at=) intersect(b) mirror(x|y|z) array(n,step) radial(n,r=,axis=z) shell(t,open_top=true) subsurf(levels=1,crease=false)
bevel(edges,w,segs=1) [vertical|top_rim|bottom_rim|outer_rim|sharp|all] extrude(faces,d) inset(faces,amt,depth=0) [top|bottom|sides|all]
move(x,y,z) rot(rx,ry,rz) scale(sx,sy,sz) align(x|y|z,min|center|max,val) on(base) align_z0(z)
mat(name,color=(r,g,b[,a]),metallic=0,roughness=0.5,alpha=1,emissive=(r,g,b),transmission=0,double_sided=false) color(r,g,b[,a]) smooth(angle=35) flat() group(path) inst(p,at=,rot=,group=) units("mm") [m|cm|mm|um|in|ft] clearance(a,b) section(part,z) features(part)
Topics (inspect): deform(solidify,deform) curves(bezier,nurbs,sweep) uv(unwrap,decimate,vcolor) remesh(remesh,bisect,load) field(fillet,offset,smooth_add,smooth_cut,lattice,engrave,emboss,glue_plate,setback,hull) scene(group,inst)"#;

/// Compact 1-line usage signature for progressive-topic ops, attached inline on errors to save an `inspect(topic=...)` turn.
pub fn op_usage_hint(name: &str) -> Option<&'static str> {
    match name {
        "solidify" => Some("solidify(t, offset=-1.0, open_top=false)"),
        "deform" => Some("deform(\"bend\"|\"twist\"|\"taper\", axis=x|y|z, angle=45, factor=0.5, subdivs=0) | deform(\"curve\", path=[(x,y,z),...], axis=x|y|z) | deform(\"lattice\", corners=[8 pts])"),
        "bezier" => Some("bezier([(x,y,z),...], segs=24)"),
        "nurbs" | "bspline" => Some("nurbs([(x,y,z),...], degree=3, segs=32, weights=)"),
        "sweep" => Some("sweep(profile2d, path3d, scale_end=1.0, twist=0.0, closed=false)"),
        "unwrap" | "uv" => Some("unwrap(angle=45, margin=0.01)"),
        "vcolor" | "bake_color" => Some("vcolor(color=(r,g,b), low=, high=, axis=z, sun=(x,y,z), shadow=, ambient=0.35, steps=0, ao=0, faces=, multiply=false)"),
        "decimate" | "lod" => Some("decimate(ratio=0.5, faces=)"),
        "remesh" => Some("remesh(voxel_size=0.0)"),
        "hull" => Some("hull() or hull(other, ...) or hull([a, b, c])"),
        "offset" => Some("offset(d, voxel=0) (d > 0 grows, d < 0 shrinks)"),
        "smooth_add" => Some("smooth_add(other, k, voxel=0)"),
        "smooth_cut" => Some("smooth_cut(other, k, voxel=0)"),
        "fillet" => Some("fillet(r, mode=\"all\"|\"concave\"|\"convex\", voxel=0)"),
        "lattice" => Some("lattice(cell, strut, shell=0, kind=\"cubic\"|\"gyroid\", voxel=0, strut_end=, axis=2)"),
        "hollow" => Some("hollow(t, t_end=t, axis=2, voxel=0) (wall t, grading to t_end along axis 0-2)"),
        "wrap" => Some("wrap(thickness, gap=0, voxel=0) (a sleeve around the part)"),
        "channel" => Some("channel([(x,y,z), ...], radius, bend) (cut a cable channel; bend = tightest bend radius)"),
        "engrave" => Some("engrave(tool, depth, voxel=0)"),
        "emboss" => Some("emboss(tool, height, voxel=0)"),
        "glue_plate" => Some("glue_plate(outline_prism, thickness, embed=0, voxel=0)"),
        "setback" => Some("setback(neighbours, distance, keep=mesh, voxel=0)"),
        "bisect" => Some("bisect(normal=(0,0,1), offset=0.0, clear_inner=false)"),
        "load_scene" => Some("load_scene(\"path.glb\", yup=)"),
        "load_solid" => Some("load_solid(\"path.glb\", yup=)"),
        "load_manifest" => Some("load_manifest(\"scene.json\", tag=, yup=) (load a manifest's parts, placed by their transforms; tag= loads only parts with that tag)"),
        "load" | "import" => Some("load(\"path.glb|obj|stl\", yup=)"),
        "group" => Some("group(\"parent/child\") or group(\"parent/child\", [\"a\", \"b\"])"),
        "inst" | "instance" => Some("inst(proto, at=[(x,y,z),...], rot=[(rx,ry,rz),...], scale=, group=, name=)"),
        _ => None,
    }
}

/// Progressive on-demand domain specs (loaded only when requested).
pub fn spec_topic(topic: &str) -> Result<&'static str, String> {
    match topic.trim().to_lowercase().as_str() {
        "deform" => Ok(
            "Sculta-Pipe // Deform & Solidify:\n\
             - `solidify(t, offset=-1.0, open_top=false)` — true vertex-normal offset shell (safe on concave/curved shapes)\n\
             - `deform(\"bend\"|\"twist\"|\"taper\", axis=x|y|z, angle=45, factor=0.5, subdivs=0)` — auto-subdivides & deforms\n\
             - `deform(\"curve\", path=[(x,y,z),...], axis=x|y|z)` — parallel-transport curve warp (accepts `bezier()`/`nurbs()`)\n\
             - `deform(\"lattice\", corners=[8 Vec3 points in (x,y,z) bit order: 000,100,010,110,001,101,011,111])` — trilinear 3D FFD cage"
        ),
        "curves" => Ok(
            "Sculta-Pipe // Curves & Sketch Holes:\n\
             - `bezier([(x,y,z),...], segs=24)` -> returns 3D path list for `tube()`, `sweep()`, `deform(\"curve\")`\n\
             - `nurbs([(x,y,z),...], degree=3, segs=32, weights=)` -> clamped Cox-de Boor NURBS 3D path\n\
             - `extrude2d(outer, z0, z1, holes=[[(x,y),...], ...])` -> watertight extrusion with inner holes (no booleans)\n\
             - `sweep(profile2d, path3d, scale_end=1.0, twist=0.0, closed=false)` -> tapered/twisted 3D rail sweep"
        ),
        "uv" | "normals" => Ok(
            "Sculta-Pipe // Smooth Normals & LSCM UVs:\n\
             - `smooth(angle=35, weighted=true)` / `flat()` — auto-smooth & area/angle-weighted normals in GLB\n\
             - Bare `smooth(50)` or bare `flat()` (no part) changes the default for every part that never calls `smooth()`/`flat()`\n\
             - `unwrap(angle=45, margin=0.01)` — pure-Rust LSCM conformal UV unwrap + MaxRects atlas pack into [0,1]^2\n\
             - `vcolor(color=, low=, high=, axis=z, sun=, shadow=, ambient=0.35, steps=0, ao=0, faces=, multiply=false)` — bake per-corner vertex colors (gradients, directional/toon ramps, base/underside AO) exported as glTF 2.0 `COLOR_0`\n\
             - `decimate(ratio=0.5, faces=)` — Link-Condition QEM LOD reduction keeping WT=ok NM=0"
        ),
        "remesh" => Ok(
            "Sculta-Pipe // Remesh, Bisect & Import:\n\
             - `remesh(voxel_size=0.0)` — Surface Nets voxel remesh (0 = auto diag/28; heals dirty/multi-shell meshes to watertight)\n\
             - `bisect(normal=(0,0,1), offset=0.0, clear_inner=false)` — exact watertight half-space plane cut + planar cap\n\
             - `load(\"path.glb|obj|stl\")` — import external 3D asset (or uploaded key in sculta-server)\n\
             - `features(part)` — compile & cache compact CAD facts (planes, bores/bosses, symmetry, wall thickness)"
        ),
        "field" | "fillet" | "sdf" | "offset" | "lattice" | "hull" => Ok(
            "Sculta-Pipe // Fillets, Blends, Offsets, Lattices & Hulls (distance-field ops):\n\
             - `fillet(r, mode=\"all\"|\"concave\"|\"convex\", voxel=0)` — round the shape with radius r: `concave` fills inside corners with a quarter-round (joins, grooves), `convex` rounds outside edges and corners, `all` does both; features smaller than r on the rounded side are removed\n\
             - `offset(d, voxel=0)` — grow (d > 0) or shrink (d < 0) the solid by d, rounding outside corners\n\
             - `smooth_add(other, k, voxel=0)` / `smooth_cut(other, k, voxel=0)` — union / subtraction with a blend of radius ~k where the surfaces meet (organic joins, rounded pockets)\n\
             - `lattice(cell, strut, shell=0, kind=\"cubic\"|\"gyroid\", voxel=0)` — replace the inside with a lattice of strut thickness `strut` per `cell`, keeping an unbroken skin `shell` thick (0 = cut open at the surface); add `strut_end=` and `axis=` (0-2) to grade the strut thickness along an axis\n\
             - `hollow(t, t_end=t, axis=2, voxel=0)` — hollow the solid to a wall of thickness t (grading to t_end along the axis); `wrap(thickness, gap=0, voxel=0)` — a sleeve around the solid; `channel([(x,y,z), ...], radius, bend)` — cut a smooth cable channel through the solid (refused if tighter than the bend radius)\n\
             - `engrave(tool, depth, voxel=0)` / `emboss(tool, height, voxel=0)` — cut, or build up, only the part of `tool` within `depth` of the surface: text or a pattern on a curved part. Pass a long prism that runs through the surface, e.g. `body | engrave(text3d(\"EVE\", height=10, depth=80) | move(-12, -5, -40), 1)`; use a `voxel` of about a third of the thinnest stroke\n\
             - `glue_plate(outline, thickness, embed=0, voxel=0)` — on a bone (or any surface): returns only the plate, the part of the `outline` prism between `embed` under and `thickness` over the surface, so it follows the bone at constant thickness; add it to the bone or print it apart. Make the outline with `extrude2d` along the projection direction, e.g. `bone | glue_plate(extrude2d([...], 0, 80) | move(x, y, z), 2.0, embed=0.3)`\n\
             - `setback(neighbours, distance, keep=mesh, voxel=0)` — cut the part back so nothing of it is within `distance` of any neighbour (a mesh or a list of meshes), except inside `keep` (a mesh region, e.g. a glue band) which stays as it was; the 0.75 mm rule is `part | setback([n1, n2], 0.75, keep=band)`; `voxel` defaults to a third of `distance`\n\
             - `hull()`, `hull(other, ...)`, `hull([a, b, c])` — convex hull of the meshes' points (capsules, tapered blocks); flat input is an error\n\
             - `voxel` is the grid spacing in model units (0 = automatic: about 1/7 of r, d, strut or k, never finer than 1/220 of the longest side). Results are resolution-limited: use r, k and strut of at least ~2 voxels, and pass a smaller `voxel` for finer detail. An oversized grid errors with the voxel size to use. The result is a new closed mesh; each face takes the tags and material of the nearest source face (plus the op name as a tag). `sharp=false` skips corner fitting (default fits creases and corners so they stay crisp to about 15% of a voxel)."
        ),
        "scene" => Ok(
            "Sculta-Pipe // Multi-Object Scene Graph, Hierarchy & Instancing:\n\
             - `part = expr | group(\"pavilion/drum\")` or `group(\"pavilion/drum\", [\"a\", \"b\"])` — build nested glTF parent/child node hierarchies with zero booleans.\n\
             - `inst(proto, at=[(x,y,z),...], rot=[(rx,ry,rz),...], scale=..., group=\"pavilion/grille\", name=\"bar\")` — spawn lightweight instances sharing 1 `Arc<PolyMesh>` prototype (O(1) RAM, 1-line observe summary, shared glTF mesh).\n\
             - Automatic O(V) GLB deduplication also collapses identical/translated/rotated/scaled parts into 1 shared glTF mesh automatically.\n\
             - Engine-ready GLB nodes: bare `pivot(\"base\"|\"center\"|\"origin\")` sets every node's origin (geometry is stored relative to it; world placement unchanged); per part `| pivot(\"base\")` or a hinge point `| pivot((x,y,z))` (set last). A scene that uses pivots keeps one mesh per part (no deduplication).\n\
             - Pass `scene: true` to MCP `export` (or `--scene` in `sculta eval` / `sculta render` / `sculta draw`) to export ALL named parts & instances together (`.glb`/`.blend` hierarchy, `.obj` `o <name>` groups, multi-`<object>` `.3mf`, multi-solid `.step`, combined `.stl`, and full-scene `.png`/`.svg` previews). Without `--scene`, only the last-modified part exports.\n\
             - Prefix temporary/helper meshes with `_` (e.g. `_bar = ...`) so they stay local and do not appear in `scene.parts` or `scene: true` exports; remove an existing named part or instance set with `del(\"name\")`."
        ),
        other => Err(format!("unknown spec topic '{other}' (valid: deform, curves, uv, remesh, field, scene)")),
    }
}

/// Concise reference and EBNF for Sculta-DSL (compact positional notation).
pub const SPEC_COMPACT: &str = r#"Sculta-DSL (Z-up, default meters, watertight 3D line DSL; last modified part exports):
EBNF:
  stmt := 'new' ID prim | ('add'|'sub'|'int') ID (ID|prim) ['@' x y z (',' x y z)*] | mod | tx
  prim := 'box' sx sy sz [opts] | 'cyl' r h [segs] [ax] [opts] | 'cone' r0 r1 h [segs] [ax] [opts]
        | 'sph' r [opts] | 'tor' R r [opts] | 'rev' segs r0,z0 r1,z1 ...
        | 'arc' cx cy cz rx rz a0 a1 r [segs] | 'tube' r x0,y0,z0 ... | 'ext2' z0 z1 x0,y0 ...
  opts := ('@' x y z | 'z0' z | 'ax' x|y|z | 'rot' rx ry rz)*
  mod  := 'bev' ID vertical|top_rim|bottom_rim|outer_rim|sharp|all w [segs]
        | 'shl' ID t [open|closed] | 'ext' ID top|bottom|sides d | 'ins' ID top|bottom a [d]
        | 'subdiv' ID n | 'mov'|'rot'|'scl' ID a b c | 'z0' ID z | 'mir' ID x|y|z
  tx   := 'ckpt' ID | 'rb' ID | 'undo' | 'units' m|cm|mm|um|in|ft
Notes: centered unless `@ x y z` or `z0 z`. `cyl` 6 segs vertices at k*60deg. `rev` auto-closes to r=0. `arc` is XZ ellipse (deg)."#;

#[cfg(test)]
mod tests {
    #[test]
    fn scan_import_calls_survives_non_ascii_text() {
        use super::scan_import_calls;
        let src = "# 5 µm tolerance, Ä text3d\nx = load(\"/m/µ.stl\")\n# ünïcode tail ✓";
        assert_eq!(scan_import_calls(src), vec![("/m/µ.stl".to_string(), None)]);
    }

    #[test]
    fn scan_import_calls_finds_literal_paths_and_yup_flags() {
        use super::scan_import_calls;
        let src = "a = load(\"/x/a.stl\", yup=false)\nb = import( \"b.glb\" , true) | move(1,0,0)\n\
                   c = load(path_var)\nxload(\"no.stl\")\nd = load(\"d.stl\", rot=(1,0,0))\ne = load(\"unterminated";
        assert_eq!(
            scan_import_calls(src),
            vec![
                ("/x/a.stl".to_string(), Some(false)),
                ("b.glb".to_string(), Some(true)),
                ("d.stl".to_string(), None),
            ]
        );
    }

    use super::*;

    #[test]
    fn test_unknown_kwargs_and_clamp_warnings() {
        let mut s = Scene::new();
        s.strict_manifold = true;
        // Unknown kwarg rejected
        let err = eval_script(&mut s, Dialect::Pipe, "p = box(1, 1, 1, foo=3)").unwrap_err();
        assert!(err.contains("unknown keyword argument 'foo'"), "err={err}");

        // Typo triggers "did you mean" suggestion
        let err2 = eval_script(&mut s, Dialect::Pipe, "p = box(1, 1, 1, widht=2)").unwrap_err();
        assert!(err2.contains("did you mean 'width'"), "err2={err2}");

        let err3 = eval_script(&mut s, Dialect::Pipe, "p = box(1, 1, 1) | bevel(vertical, 0.1, wdth=0.2)").unwrap_err();
        assert!(err3.contains("did you mean 'width'"), "err3={err3}");

        // Clamped segs emits WARN without failing valid geometry
        let obs = eval_script(
            &mut s,
            Dialect::Pipe,
            "p = loft([(0, [(-1,-1),(1,-1),(1,1),(-1,1)]), (2, [(-0.5,-0.5),(0.5,-0.5),(0.5,0.5),(-0.5,0.5)])], segs=5000)",
        )
        .unwrap();
        assert!(obs.ok);
        assert!(
            obs.warnings.iter().any(|w| w.contains("loft: segs=5000 clamped to 2048")),
            "expected clamp warning, got {:?}",
            obs.warnings
        );
        assert!(obs.text.contains("WARN:"));
    }

    #[test]
    fn test_units_statement_sets_scene_unit_and_exports() {
        for (dialect, script) in [
            (Dialect::Pipe, "units(\"mm\")\ncase = box(100, 50, 20)"),
            (Dialect::Pipe, "case = box(100, 50, 20)\nunits(unit=\"MM\")"),
            (Dialect::Compact, "units mm\nnew case box 100 50 20"),
        ] {
            let mut s = Scene::new();
            s.strict_manifold = true;
            let obs = eval_script(&mut s, dialect, script).unwrap();
            assert_eq!(s.unit, sculta_core::Unit::Millimeter, "script: {script}");
            assert!(obs.text.contains("unit=mm"), "obs={}", obs.text);
            let mesh = s.merged_mesh(None).unwrap();
            let step = String::from_utf8(s.export_mesh_bytes(&mesh, "step").unwrap()).unwrap();
            assert!(step.contains("SI_UNIT(.MILLI.,.METRE.)"));
            let zip = s.export_mesh_bytes(&mesh, "3mf").unwrap();
            assert!(String::from_utf8_lossy(&zip).contains("<model unit=\"millimeter\""));
        }
    }

    #[test]
    fn test_units_default_and_errors_roll_back() {
        let mut s = Scene::new();
        let obs = eval_script(&mut s, Dialect::Pipe, "p = box(1, 1, 1)").unwrap();
        assert_eq!(s.unit, sculta_core::Unit::Meter);
        assert!(!obs.text.contains("unit="), "default metre scenes omit the unit= suffix");

        let err = eval_script(&mut s, Dialect::Pipe, "units(\"parsec\")").unwrap_err();
        assert!(err.contains("unknown unit 'parsec'"), "err={err}");
        assert!(eval_script(&mut s, Dialect::Pipe, "units()").is_err());
        assert!(eval_script(&mut s, Dialect::Compact, "units").is_err());

        // A later failure in the same script undoes the unit change too.
        assert!(eval_script(&mut s, Dialect::Pipe, "units(\"in\")\nq = box(1, 1, nope=2)").is_err());
        assert_eq!(s.unit, sculta_core::Unit::Meter);
    }

    #[test]
    fn test_fallback_bevel_segs_warning() {
        let mut s = Scene::new();
        s.strict_manifold = true;
        let obs = eval_script(&mut s, Dialect::Pipe, "a = box(2, 2, 2) | bevel(all, 0.3, segs=4)").unwrap();
        assert!(obs.ok);
        assert!(
            obs.warnings.iter().any(|w| w.contains("fell back to 1-segment chamfer")),
            "expected fallback warning, got {:?}",
            obs.warnings
        );
    }

    #[test]
    fn test_deform_curve_positional_axis() {
        let mut s = Scene::new();
        s.strict_manifold = true;
        let obs = eval_script(
            &mut s,
            Dialect::Pipe,
            "p = box(2, 0.4, 0.4) | deform(\"curve\", [(0,0,0), (1,0.3,0), (2,0,0)], \"x\")",
        )
        .unwrap();
        assert!(obs.ok, "{}", obs.text);
        let p = s.get_part("p").unwrap();
        let bb = p.aabb();
        assert!(bb.max.y > 0.35, "expected X-axis curve warp to displace in Y, got bbox={bb:?}");
    }

    #[test]
    fn test_features_query_in_pipe() {
        let mut s = Scene::new();
        s.strict_manifold = true;
        let obs = eval_script(
            &mut s,
            Dialect::Pipe,
            "units(\"mm\")\n\
             plate = box(40, 20, 4) | cut(cyl(5, 10))\n\
             n = features(plate)\n",
        )
        .unwrap();
        assert!(obs.ok, "{}", obs.text);
        assert!(obs.text.contains("features(plate):"), "{}", obs.text);
        assert!(obs.text.contains("planes(6):"), "{}", obs.text);
        assert!(obs.text.contains("cylinders(1):"), "{}", obs.text);
        assert!(obs.text.contains("bore axis=+z r=5.000"), "{}", obs.text);
        assert!(obs.text.contains("unit=mm"), "{}", obs.text);
        assert_eq!(s.get_scalar("n"), Some(7.0));
    }

    #[test]
    fn test_topic_usage_hints_on_error_and_spec_discovery() {
        for op in ["solidify", "deform", "bezier", "nurbs", "sweep", "unwrap", "decimate", "remesh", "bisect", "load"] {
            assert!(SPEC_PIPE.contains(op), "SPEC_PIPE should advertise topic op '{op}'");
        }
        let mut s = Scene::new();
        s.strict_manifold = true;

        let e_solidify = eval_script(&mut s, Dialect::Pipe, "a = box(1,1,1) | solidify()").unwrap_err();
        assert!(e_solidify.contains("(usage: solidify(t, offset=-1.0, open_top=false))"), "{e_solidify}");

        let e_deform = eval_script(&mut s, Dialect::Pipe, "a = box(1,1,1) | deform()").unwrap_err();
        assert!(e_deform.contains("(usage: deform("), "{e_deform}");

        let e_sweep = eval_script(&mut s, Dialect::Pipe, "a = sweep()").unwrap_err();
        assert!(e_sweep.contains("(usage: sweep(profile2d, path3d"), "{e_sweep}");

        let e_bisect = eval_script(&mut s, Dialect::Pipe, "a = box(1,1,1) | bisect(normal=123)").unwrap_err();
        assert!(e_bisect.contains("(usage: bisect(normal=(0,0,1), offset=0.0, clear_inner=false))"), "{e_bisect}");

        let e_load = eval_script(&mut s, Dialect::Pipe, "a = load()").unwrap_err();
        assert!(e_load.contains("(usage: load(\"path.glb|obj|stl\", yup=))"), "{e_load}");
    }
}
