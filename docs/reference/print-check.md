# Reference: `sculta-print check`

Printability and part-to-part clearance audit for `.sculta` scripts, `.stl`, `.obj` and `.glb` files. A multi-part
scene is audited part by part and pair by pair. The MCP tool `print_check` takes the clearance and fillet options
and the profile and unit settings (names in the last column of each table, snake_case); options marked "CLI only"
are not MCP arguments.

```text
sculta-print check <input|-> [options]
```

Exit codes: `0` printable, `1` runtime error, `2` usage error, `3` the audit ran and something failed.

## Input and units

| Flag | Meaning | MCP |
| --- | --- | --- |
| `<input>` | File to audit, or `-` for a script on stdin. | `input` |
| `--printer <id>` / `--material <id>` | Profile to audit against (`sculta-print profiles` lists them). | `printer`, `material` |
| `--unit m\|mm\|auto`, `--scale <f64>` | Unit of the input (`auto` guesses from the size) or an explicit scale. | `unit`, `scale` |
| `--max-faces <n>` | Import face cap and per-part face budget (default 200000, `0` = no limit). The import size cap scales with it. Raise it for large meshes. | server option: `sculta-print --mcp --max-faces <n>` |

## Which checks run

| Flag | Meaning | MCP |
| --- | --- | --- |
| `--skip-wall-thickness` | Skip the wall-thickness check (the slowest per-part check). | CLI only |
| `--layer-height <mm>`, `--nozzle <mm>` | Override the profile's layer height and nozzle diameter. | CLI only |
| `--per-part` | Audit every part as its own print instead of the scene as one merged mesh. Right when the parts are printed separately: build volume, islands, overhangs and walls are then judged per part (a part is never "supported" by another one), issues name their part (`[part] ...`), and no merged copy is built, so a 9M-face scene needs about half the memory. Each check reports the worst status of any part. Clearance between parts is unchanged. | `per_part_audit` |
| `--clearance-only` | Run only the part-to-part clearance check and the input-validity checks; every other check is reported as `skipped`, so a pass says nothing about printability. Several times faster on big scenes. | `clearance_only` |
| `--min-fillet <mm>` | Also check that joins have a fillet of at least this radius (see below). Off by default. | `min_fillet_mm` |

Checks reported: `watertight`, `build_volume`, `overhangs`, `floating_islands`, `bridges`, `wall_thickness`,
`bed_adhesion`, `clearance`, `material_and_swaps`, plus `fillets` when `--min-fillet` is given.
Each is `pass`, `warn`, `fail` or `skipped`.

## Clearance between parts

| Flag | Meaning | MCP |
| --- | --- | --- |
| `--min-clearance <mm>` | Smallest allowed gap between any two parts. Default: the larger of the printer's and the material's limit. | `min_clearance_mm` |
| `--strict-clearance` | Any gap under the limit fails. By default only gaps under half the limit fail and the rest warn (and leave the part printable). | `strict_clearance` |
| `--clearance-exemptions <file.json>` | Pairs allowed to sit inside a distance band, such as a glue pad on bone. See below. | `clearance_exemptions` |
| `--near-miss-patches <n>` | For each pair under the limit, list up to `n` separate places in `stats.clearance_patches` (closest first) with the total count; for a pair that intersects, the places where the surfaces cross. Default 20, `0` turns it off (faster: about 2.5x on a 9M-face scene). | `near_miss_max_patches` |
| `--near-miss-merge <mm>` | Points within about this distance count as one place (grid cell size). Default 5. | `near_miss_merge_mm` |

A pair report says `clearance between 'a' and 'b' is 0.386 mm (< 0.75 mm limit); 3 separate near-miss places`.
A colliding pair says `parts 'a' and 'b' intersect (collision); 2 separate overlap places`. Each entry of
`stats.clearance_patches` has `part_a`, `part_b`, `total`, `overlap` (true for crossing surfaces) and `patches`
(`distance_mm`, `closest_a`, `closest_b`, `extent_mm`). One closest point per triangle is used, so a patch's
size is approximate; the count and each patch's closest point are what to rely on.

### Exemption file

A JSON list. Names are scene part names, in either order.

```json
[
  { "part_a": "muscle", "part_b": "bone", "min_mm": 0.30, "max_mm": 0.60 },
  {
    "part_a": "muscle", "part_b": "bone", "min_mm": 0.30, "max_mm": 0.60,
    "region": { "points": [[-0.36, 4.0, 10.0]], "radius_mm": 5.0, "rule": "coverage" }
  }
]
```

* The exemption only applies while the gap stays inside `[min_mm, max_mm]`. An intersection or a gap below
  `min_mm` still fails; a gap above `max_mm` is judged against the normal limit. Without a `region`, one closest
  distance is measured per pair, so a near miss elsewhere on an exempt pair stays hidden while the closest point is
  inside the band.
* With a `region`, the band applies only to faces of `part_a` inside it (the part's faces outside must meet the
  normal limit), and the near-miss places inside the region are left out of the list.
* `rule` says how a face counts as inside the region (a ball of `radius_mm` around any point):

| `rule` | A triangle is inside when |
| --- | --- |
| `centroid` (default) | its centroid is in the region. |
| `any_vertex` | any corner is in the region (lenient: touching counts). |
| `all_vertices` | all three corners are in it (strict). |
| `coverage` | at least half its area is in it (independent of how coarsely the surface is triangulated). |

The rules differ only for coarse triangles at the region's edge. Pairs that passed only because of an exemption
are listed in `stats.exempt_clearance_pairs`.

The file is checked strictly: an unknown field (a misspelt `region`, say) is an error rather than ignored, because
a dropped `region` would turn a local exemption into a pair-wide one. A pair may appear only once, in either order;
list every glue pad of that pair in the one `region.points`.

Clearance-only, per-part, strict-clearance and exemptions need a scene of several parts. On a single STL/OBJ they
are ignored, and the report says so in a `single mesh input` warning instead of passing silently.

## Fillet radius at joins (`--min-fillet`)

Reports every inside corner or narrow slot sharper than the given radius. A join with a fillet of at least that
radius passes; elsewhere the check finds what a fillet of that radius would add and where. It builds a distance
field of each part at a grid spacing of a quarter of the radius. A part too big for one grid is checked in tiles on
the same grid (the result does not depend on the tiling), up to two billion grid nodes in all; past that, or with an
explicit `voxel` coarser than a third of the radius, or when the part is not watertight, the check reports `fillet
check skipped` and says why, rather than passing.

```text
join sharper than a 1.50 mm fillet near (46.5, 46.6, 1010.9): a fillet would add 4.1 mm^3 (1 of 74 sharp joins, voxel 0.57 mm)
```

Up to five joins per part are listed (largest first), with their location and the volume a fillet would add.
Fix them with the `fillet(r, mode="concave")` operator, then check again.

## Output

| Flag | Meaning | MCP |
| --- | --- | --- |
| `--json` | Machine-readable report on stdout. | always JSON |
| `--detail summary\|compact\|full` | `summary` is pass/fail and counts, `compact` adds issues and stats, `full` adds per-face severities. | CLI only |
| `--include-faces` | Include the affected face lists in `full` JSON. | CLI only |
| `--heatmap <path.png>` | Write a per-face severity heat map. | `heatmap_out` |

## Speed and memory

Measured on a 39-part scene of 9.2M faces (18 cores): the clearance-only run takes about 2 s and 3.1 GiB,
the merged full check about 6.6 s and 5.6 GiB, `--per-part` about 4 s and 2.9 GiB, and listing near-miss places
adds about 3 s. Parts shared by several pairs are flattened and indexed once, and freed after their last pair.
Results do not depend on the number of threads.


A clearance exemption that names a part not in the scene adds a clearance warning ("no part named ...; it exempts nothing") instead of passing silently. MCP tool calls with an argument the tool does not list are refused with the list of known arguments.

When an exemption region lies on a part that comes second in the pair, the near-miss places skip the region on the right part.
