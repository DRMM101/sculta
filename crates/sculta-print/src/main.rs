//! sculta-print: CLI and opt-in MCP binary for 3D printing DFM audit,
//! orientation, diagnostic heatmaps, and slicer-ready .3mf / .step export.

use sculta_print::{
    default_material_for_printer, get_material, get_printer, list_heat_inserts, list_materials,
    list_printers, load_input_path_with_limits, mcp, parse_tech, ClearanceExemption, DfmCheckStatus, DfmOptions,
    Export3mfOptions, MaterialProfile, OrientCandidate, PrintError, PrinterProfile, Tech,
    UnitMode, UnitScale, DEFAULT_PRINTER_ID,
};
use serde::Serialize;
use std::path::Path;
use std::process;

enum ExitCode {
    Ok = 0,
    RuntimeErr = 1,
    UsageErr = 2,
    DfmFail = 3,
}

struct CliErr {
    code: ExitCode,
    message: String,
}

impl CliErr {
    fn usage(msg: impl Into<String>) -> Self {
        Self {
            code: ExitCode::UsageErr,
            message: msg.into(),
        }
    }

    fn from_print_error(err: PrintError) -> Self {
        let code = match &err {
            PrintError::UnknownPrinter(_)
            | PrintError::UnknownMaterial(_)
            | PrintError::UnknownHeatInsert(_)
            | PrintError::InvalidUnit(_) => ExitCode::UsageErr,
            PrintError::InvalidMesh(_)
            | PrintError::Render(_)
            | PrintError::Export(_)
            | PrintError::Scene(_)
            | PrintError::Lang(_)
            | PrintError::Io(_) => ExitCode::RuntimeErr,
        };
        Self {
            code,
            message: err.to_string(),
        }
    }
}

impl From<PrintError> for CliErr {
    fn from(err: PrintError) -> Self {
        Self::from_print_error(err)
    }
}

fn print_help() {
    println!(
        "sculta-print {} — pure-Rust 3D printing DFM audit, orientation & .3mf/.step export\n\
         \n\
         USAGE:\n\
           sculta-print check <input|-> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--heatmap <path.png>] [--skip-wall-thickness] [--min-clearance <mm>] [--strict-clearance] [--per-part] [--part-material <part=material-id>]... [--min-fillet <mm>] [--near-miss-patches <n>] [--near-miss-merge <mm>] [--clearance-only] [--clearance-exemptions <file.json>] [--layer-height <f64>] [--nozzle <f64>] [--max-faces <n>] [--json] [--detail summary|compact|full] [--include-faces]\n\
           sculta-print mass <input|-> [--material <id>] [--density <g/cm3>] [--part-density <name=g/cm3>]... [--inserts <file.json>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>] [--json]\n\
           sculta-print sweep <input|-> --joints <file.json> [--joint <name>] [--steps <n>] [--min-gap <mm>] [--ignore <partA:partB>]... [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>] [--json]\n\
           sculta-print route <input|-> --routes <file.json> --out <file.stl> [--part <name>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print split <input|-> --spec <file.json> --out-dir <dir> [--part <name>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print features <input|-> --spec <file.json> --out <file.stl> [--part <name>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print layers <input|-> --spec <file.json> --out-dir <dir> [--part <name>] [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print interface <input|-> --spec <file.json> --out-dir <dir> [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print harness <input|-> --spec <file.json> --out-dir <dir> [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print plan <input|-> --spec <file.json> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print skin <input|-> --spec <file.json> [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print scene <input|-> [--filter <name|prefix*>]... [--names-only] [--limit <n>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print diff <before.json> <after.json> [--rel-tol <f64>] [--abs-tol <f64>]\n\
           sculta-print joints <input|-> --spec <file.json> [--unit m|mm|auto] [--scale <f64>] [--material <id>] [--max-faces <n>]\n\
           sculta-print assembly <input|-> [--spec <file.json>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print release <input|-> --spec <file.json> [--out-dir <dir>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print stiffness --spec <file.json>\n\
           sculta-print thickness <input|-> [--part <name>] [--cap <mm>] [--voxel <mm>] [--below <mm>] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print robot <input|-> --joints <file.json> --out-dir <dir> [--format urdf|mjcf] [--name <id>] [--material <id>] [--density <g/cm3>] [--part-density <name=g/cm3>]... [--inserts <file.json>] [--effort <N*m>] [--velocity <rad/s>] [--attach-loose] [--unit m|mm|auto] [--scale <f64>] [--max-faces <n>]\n\
           sculta-print orient <input|-> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--layer-height <f64>] [--nozzle <f64>] [--max-faces <n>] [--out <path>] [--json] [--detail summary|compact|full] [--include-faces]\n\
           sculta-print export <input|-> --out <path.(3mf|step|stl|obj|glb)> [--printer <id>] [--material <id>] [--unit m|mm|auto] [--scale <f64>] [--layer-height <f64>] [--nozzle <f64>] [--max-faces <n>] [--orient] [--no-thumbnail] [--modifier <part>] [--json]\n\
           sculta-print profiles [--tech fdm|sla|msla|sls] [--json]\n\
           sculta-print --mcp [--root DIR]... [--max-faces <n>]   (or SCULTA_MCP_ROOT=DIR[:DIR]) limit MCP file access to DIR\n\
           \n\
           --max-faces <n>  import face cap and per-part face budget (default 200000; 0 = no limit).\n\
                            The import size cap scales with it. Raise it for large trusted meshes.\n\
           sculta-print --version\n\
           sculta-print --help",
        env!("CARGO_PKG_VERSION")
    );
}

#[derive(Serialize)]
struct CheckJson<'a, R: Serialize> {
    #[serde(flatten)]
    report: R,
    unit: &'a UnitScale,
    ams_swaps: usize,
    purge_grams: f64,
}

#[derive(Serialize)]
struct OrientJson<'a, R: Serialize> {
    printer_id: &'a str,
    material_id: &'a str,
    unit: &'a UnitScale,
    rotated_from_input: bool,
    candidates_evaluated: usize,
    best: &'a OrientCandidate,
    report: R,
    ams_swaps: usize,
    purge_grams: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    out_path: Option<String>,
    candidates: &'a [OrientCandidate],
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum JsonDetail {
    Summary,
    Compact,
    Full,
}

impl JsonDetail {
    fn parse(raw: &str) -> Result<Self, CliErr> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "summary" => Ok(Self::Summary),
            "compact" => Ok(Self::Compact),
            "full" => Ok(Self::Full),
            other => Err(CliErr::usage(format!(
                "--detail must be summary, compact, or full (got '{other}')"
            ))),
        }
    }
}

#[derive(Serialize)]
struct ExportJson<'a> {
    ok: bool,
    out: &'a str,
    format: &'a str,
    output_unit: &'static str,
    bytes: usize,
    printer_id: &'a str,
    material_id: &'a str,
    oriented: bool,
    unit: &'a UnitScale,
    parts: usize,
    bbox_min_mm: [f64; 3],
    bbox_max_mm: [f64; 3],
    size_mm: [f64; 3],
}

#[derive(Serialize)]
struct ProfilesJson {
    printers: Vec<&'static PrinterProfile>,
    materials: Vec<&'static MaterialProfile>,
    heat_inserts: &'static [sculta_print::HeatInsertSpec],
}

struct CommonFlags {
    input: Option<String>,
    printer: String,
    material: Option<String>,
    unit: UnitMode,
    scale: Option<f64>,
    json: bool,
    layer_height: Option<f64>,
    nozzle: Option<f64>,
    /// Import face cap and per-part face budget (`0` = unlimited); `None` keeps the defaults.
    max_faces: Option<usize>,
}

impl Default for CommonFlags {
    fn default() -> Self {
        Self {
            input: None,
            printer: DEFAULT_PRINTER_ID.to_string(),
            material: None,
            unit: UnitMode::Auto,
            scale: None,
            json: false,
            layer_height: None,
            nozzle: None,
            max_faces: None,
        }
    }
}

fn split_flag(arg: &str) -> (&str, Option<&str>) {
    match arg.split_once('=') {
        Some((k, v)) => (k, Some(v)),
        None => (arg, None),
    }
}

fn next_value<'a>(
    args: &'a [String],
    idx: &mut usize,
    inline: Option<&'a str>,
    flag: &str,
) -> Result<&'a str, CliErr> {
    if let Some(v) = inline {
        *idx += 1;
        return Ok(v);
    }
    if *idx + 1 >= args.len() {
        return Err(CliErr::usage(format!("{flag} requires a value")));
    }
    let val = args[*idx + 1].as_str();
    *idx += 2;
    Ok(val)
}

fn parse_pos_f64(raw: &str, flag: &str) -> Result<f64, CliErr> {
    let val: f64 = raw
        .parse()
        .map_err(|_| CliErr::usage(format!("{flag} requires a valid number, got '{raw}'")))?;
    if !val.is_finite() || val <= 0.0 {
        return Err(CliErr::usage(format!(
            "{flag} must be finite and > 0, got {raw}"
        )));
    }
    Ok(val)
}

fn parse_max_faces(raw: &str, flag: &str) -> Result<usize, CliErr> {
    raw.parse()
        .map_err(|_| CliErr::usage(format!("{flag} requires a whole number of faces (0 = no limit), got '{raw}'")))
}

/// Pulls `--max-faces N` out of the `--mcp` arguments; the rest go to the shared `--root` parser.
fn take_mcp_max_faces(args: &[String]) -> Result<(Option<usize>, Vec<String>), CliErr> {
    let mut max_faces = None;
    let mut rest = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let (flag, inline) = split_flag(&args[i]);
        if flag == "--max-faces" {
            let v = next_value(args, &mut i, inline, flag)?;
            max_faces = Some(parse_max_faces(v, flag)?);
        } else {
            rest.push(args[i].clone());
            i += 1;
        }
    }
    Ok((max_faces, rest))
}

fn parse_bounded_f64(raw: &str, flag: &str, min: f64, max: f64) -> Result<f64, CliErr> {
    let val = parse_pos_f64(raw, flag)?;
    if val < min || val > max {
        return Err(CliErr::usage(format!(
            "{flag} must be in [{min}, {max}] mm, got {raw}"
        )));
    }
    Ok(val)
}

fn parse_common_flag(
    flag: &str,
    inline: Option<&str>,
    args: &[String],
    idx: &mut usize,
    common: &mut CommonFlags,
) -> Result<bool, CliErr> {
    match flag {
        "--printer" => {
            common.printer = next_value(args, idx, inline, flag)?.to_string();
            Ok(true)
        }
        "--material" => {
            common.material = Some(next_value(args, idx, inline, flag)?.to_string());
            Ok(true)
        }
        "--unit" => {
            let v = next_value(args, idx, inline, flag)?;
            common.unit = UnitMode::parse(v)?;
            Ok(true)
        }
        "--scale" => {
            let v = next_value(args, idx, inline, flag)?;
            common.scale = Some(parse_pos_f64(v, flag)?);
            Ok(true)
        }
        "--max-faces" => {
            let v = next_value(args, idx, inline, flag)?;
            common.max_faces = Some(parse_max_faces(v, flag)?);
            Ok(true)
        }
        "--layer-height" => {
            let v = next_value(args, idx, inline, flag)?;
            common.layer_height = Some(parse_bounded_f64(v, flag, 0.005, 1.2)?);
            Ok(true)
        }
        "--nozzle" => {
            let v = next_value(args, idx, inline, flag)?;
            common.nozzle = Some(parse_bounded_f64(v, flag, 0.05, 5.0)?);
            Ok(true)
        }
        "--json" => {
            if inline.is_some() {
                return Err(CliErr::usage("--json does not take a value"));
            }
            common.json = true;
            *idx += 1;
            Ok(true)
        }
        _ => Ok(false),
    }
}

fn resolve_printer_and_material(
    printer_id: &str,
    material_id: Option<&str>,
) -> Result<(&'static PrinterProfile, &'static MaterialProfile), CliErr> {
    let printer =
        get_printer(printer_id).ok_or_else(|| PrintError::UnknownPrinter(printer_id.into()))?;
    let material = match material_id {
        Some(m) => get_material(m).ok_or_else(|| PrintError::UnknownMaterial(m.into()))?,
        None => default_material_for_printer(printer),
    };
    Ok((printer, material))
}

fn status_tag(status: DfmCheckStatus) -> &'static str {
    match status {
        DfmCheckStatus::Pass => "pass",
        DfmCheckStatus::Warn => "warn",
        DfmCheckStatus::Fail => "fail",
        DfmCheckStatus::Skipped => "skipped",
    }
}

fn run_check(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut heatmap_path: Option<String> = None;
    let mut skip_wall_thickness = false;
    let mut strict_clearance = false;
    let mut per_part_audit = false;
    let mut part_materials: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
    let mut min_fillet: Option<f64> = None;
    let mut near_miss_max: Option<usize> = None;
    let mut near_miss_merge: Option<f64> = None;
    let mut clearance_only = false;
    let mut min_clearance: Option<f64> = None;
    let mut clearance_exemptions: Vec<ClearanceExemption> = Vec::new();
    let mut detail = JsonDetail::Compact;

    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--heatmap" => {
                heatmap_path = Some(next_value(args, &mut i, inline, flag)?.to_string());
            }
            "--min-clearance" => {
                let v = next_value(args, &mut i, inline, flag)?;
                min_clearance = Some(parse_pos_f64(v, flag)?);
            }
            "--clearance-exemptions" => {
                let path = next_value(args, &mut i, inline, flag)?;
                let raw = std::fs::read_to_string(path)
                    .map_err(|e| CliErr::usage(format!("{flag}: cannot read '{path}': {e}")))?;
                let list: Vec<ClearanceExemption> = serde_json::from_str(&raw).map_err(|e| {
                    CliErr::usage(format!("{flag}: '{path}' is not a JSON list of exemptions: {e}"))
                })?;
                clearance_exemptions.extend(list);
                ClearanceExemption::validate_all(&clearance_exemptions)
                    .map_err(|e| CliErr::usage(format!("{flag}: {e}")))?;
            }
            "--min-fillet" => {
                let v = next_value(args, &mut i, inline, flag)?;
                min_fillet = Some(parse_pos_f64(v, flag)?);
            }
            "--part-material" => {
                let v = next_value(args, &mut i, inline, flag)?;
                let (n, id) = v.rsplit_once('=').ok_or_else(|| CliErr::usage(format!("{flag} expects part=material-id, got '{v}'")))?;
                resolve_printer_and_material("bambu_p1s", Some(id))?;
                part_materials.insert(n.to_string(), id.to_string());
            }
            "--per-part" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--per-part does not take a value"));
                }
                per_part_audit = true;
                i += 1;
            }
            "--near-miss-patches" => {
                let v = next_value(args, &mut i, inline, flag)?;
                near_miss_max = Some(v.parse::<usize>().map_err(|_| {
                    CliErr::usage(format!("{flag} requires a whole number (0 turns it off), got '{v}'"))
                })?);
            }
            "--near-miss-merge" => {
                let v = next_value(args, &mut i, inline, flag)?;
                near_miss_merge = Some(parse_pos_f64(v, flag)?);
            }
            "--clearance-only" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--clearance-only does not take a value"));
                }
                clearance_only = true;
                i += 1;
            }
            "--strict-clearance" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--strict-clearance does not take a value"));
                }
                strict_clearance = true;
                i += 1;
            }
            "--skip-wall-thickness" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--skip-wall-thickness does not take a value"));
                }
                skip_wall_thickness = true;
                i += 1;
            }
            "--detail" => {
                let v = next_value(args, &mut i, inline, flag)?;
                detail = JsonDetail::parse(v)?;
            }
            "--include-faces" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--include-faces does not take a value"));
                }
                detail = JsonDetail::Full;
                i += 1;
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for check")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!(
                        "unexpected positional argument '{raw}'"
                    )));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }

    let input_arg = common
        .input
        .as_deref()
        .ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let (printer, material) =
        resolve_printer_and_material(&common.printer, common.material.as_deref())?;

    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;

    let opts = DfmOptions {
        layer_height_mm: common.layer_height,
        nozzle_mm: common.nozzle,
        skip_wall_thickness,
        min_clearance_mm: min_clearance,
        clearance_exemptions,
        strict_clearance,
        clearance_only,
        per_part_audit,
        part_materials,
        min_fillet_mm: min_fillet,
        near_miss_max_patches: near_miss_max.unwrap_or(DfmOptions::default().near_miss_max_patches),
        near_miss_merge_mm: near_miss_merge.unwrap_or(DfmOptions::default().near_miss_merge_mm),
        ..Default::default()
    };
    let report = mm_input.audit(printer, material, &opts);

    if let Some(ref hm) = heatmap_path {
        let png = mm_input.render_heatmap_png(&report, 512)?;
        std::fs::write(hm, &png).map_err(PrintError::Io)?;
    }

    if common.json {
        let s = match detail {
            JsonDetail::Summary => {
                let payload = CheckJson {
                    report: sculta_print::SummaryDfmReport::from(&report),
                    unit: &unit,
                    ams_swaps: report.stats.ams_swap_count,
                    purge_grams: report.stats.purge_mass_g,
                };
                serde_json::to_string_pretty(&payload)
            }
            JsonDetail::Compact => {
                let payload = CheckJson {
                    report: sculta_print::CompactDfmReport::from(&report),
                    unit: &unit,
                    ams_swaps: report.stats.ams_swap_count,
                    purge_grams: report.stats.purge_mass_g,
                };
                serde_json::to_string_pretty(&payload)
            }
            JsonDetail::Full => {
                let payload = CheckJson {
                    report: &report,
                    unit: &unit,
                    ams_swaps: report.stats.ams_swap_count,
                    purge_grams: report.stats.purge_mass_g,
                };
                serde_json::to_string_pretty(&payload)
            }
        }
        .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        let verdict = if report.printable { "PASS" } else { "FAIL" };
        println!(
            "{verdict} printer={} material={} size={:.1}x{:.1}x{:.1}mm vol={:.2}cm3 mass={:.1}g time={:.1}min swaps={} purge={:.2}g",
            report.printer_id,
            report.material_id,
            report.stats.size_mm[0],
            report.stats.size_mm[1],
            report.stats.size_mm[2],
            report.stats.volume_cm3,
            report.stats.total_mass_g,
            report.stats.total_time_min,
            report.stats.ams_swap_count,
            report.stats.purge_mass_g
        );
        for (name, st) in &report.checks {
            println!("  check {name}: {}", status_tag(*st));
        }
        for iss in &report.issues {
            println!("  [{:?}] {}: {}", iss.severity, iss.check, iss.message);
        }
        if let Some(ref hm) = heatmap_path {
            println!("  heatmap: {hm}");
        }
    }

    if report.printable {
        Ok(ExitCode::Ok)
    } else {
        Ok(ExitCode::DfmFail)
    }
}

/// Reads a JSON array of components seated in parts (see `Insert`).
fn read_inserts(path: &str) -> Result<Vec<sculta_core::component::Insert>, CliErr> {
    let raw = std::fs::read_to_string(path).map_err(|e| CliErr::usage(format!("--inserts: cannot read '{path}': {e}")))?;
    serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--inserts: '{path}' is not a list of inserts: {e}")))
}

fn run_mass(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut density: Option<f64> = None;
    let mut part_density: std::collections::BTreeMap<String, f64> = std::collections::BTreeMap::new();
    let mut inserts = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--inserts" => inserts = read_inserts(next_value(args, &mut i, inline, flag)?)?,
            "--density" => {
                let v = next_value(args, &mut i, inline, flag)?;
                density = Some(parse_pos_f64(v, flag)?);
            }
            "--part-density" => {
                let v = next_value(args, &mut i, inline, flag)?;
                let (name, d) = v
                    .rsplit_once('=')
                    .ok_or_else(|| CliErr::usage(format!("{flag} expects name=g/cm3, got '{v}'")))?;
                part_density.insert(name.to_string(), parse_pos_f64(d, flag)?);
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for mass")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common
        .input
        .as_deref()
        .ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let (_, material) = resolve_printer_and_material(&common.printer, common.material.as_deref())?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let report = mm_input
        .mass_report_with(density.unwrap_or(material.density_g_cm3), &part_density, &inserts)
        .map_err(CliErr::usage)?;
    if common.json {
        let s = serde_json::to_string_pretty(&report)
            .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        for p in report.parts.iter().chain(report.total.iter()) {
            println!(
                "{}: {:.3} cm3 x {:.3} g/cm3 = {:.2} g, centre ({:.2}, {:.2}, {:.2}) mm, inertia diag ({:.1}, {:.1}, {:.1}) g*mm2",
                p.name, p.volume_cm3, p.density_g_cm3, p.mass_g, p.com_mm[0], p.com_mm[1], p.com_mm[2],
                p.inertia_g_mm2[0][0], p.inertia_g_mm2[1][1], p.inertia_g_mm2[2][2]
            );
        }
        for w in &report.warnings {
            println!("  warning: {w}");
        }
    }
    Ok(ExitCode::Ok)
}

fn run_sweep(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut joints_path: Option<String> = None;
    let mut joint: Option<String> = None;
    let mut opts = sculta_print::sweep::SweepOptions::default();
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--joints" => joints_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--joint" => joint = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--steps" => {
                let v = next_value(args, &mut i, inline, flag)?;
                opts.steps = v.parse::<usize>().map_err(|_| CliErr::usage(format!("{flag} expects a whole number, got '{v}'")))?;
            }
            "--min-gap" => {
                let v = next_value(args, &mut i, inline, flag)?;
                opts.min_gap_mm = v.parse::<f64>().map_err(|_| CliErr::usage(format!("{flag} expects a number, got '{v}'")))?;
            }
            "--ignore" => {
                let v = next_value(args, &mut i, inline, flag)?;
                let (a, b) = v.split_once(':').ok_or_else(|| CliErr::usage(format!("{flag} expects partA:partB, got '{v}'")))?;
                opts.ignore_pairs.push((a.to_string(), b.to_string()));
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for sweep")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let jp = joints_path.ok_or_else(|| CliErr::usage("--joints <file.json> is required"))?;
    let raw = std::fs::read_to_string(&jp).map_err(|e| CliErr::usage(format!("--joints: cannot read '{jp}': {e}")))?;
    let tree: sculta_core::kinematics::KinematicTree =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--joints: '{jp}' is not a joint tree: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let reports = mm_input.sweep_joints(&tree, joint.as_deref(), &opts).map_err(CliErr::usage)?;
    let clean = reports.iter().all(|r| r.collision_free);
    if common.json {
        let s = serde_json::to_string_pretty(&serde_json::json!({ "collision_free": clean, "sweeps": reports }))
            .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        for r in &reports {
            let verdict = if r.collision_free { "CLEAR" } else { "COLLIDES" };
            println!("{verdict} joint {} over {:.1}..{:.1} {} ({} steps, moves: {})", r.joint, r.lower, r.upper, r.unit, r.steps, r.moved_parts.join(", "));
            for p in &r.violations {
                let at = |v: Option<f64>| v.map_or("-".to_string(), |x| format!("{x:.2}"));
                println!(
                    "  {} vs {}: closest {:.2} mm at {:.1}{}; first violation above rest {} / below rest {}",
                    p.moving, p.other, p.min_distance_mm, p.at_value, if p.violates_at_rest { " (already touching at rest)" } else { "" },
                    at(p.first_violation_above), at(p.first_violation_below)
                );
            }
            if let Some(p) = r.clear_pairs.first() {
                println!("  closest clear pair: {} vs {} at {:.2} mm", p.moving, p.other, p.min_distance_mm);
            }
        }
    }
    Ok(if clean { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_robot(args: &[String]) -> Result<ExitCode, CliErr> {
    use sculta_print::robot_export::{write_robot_export, RobotFormat, RobotOptions};
    let mut common = CommonFlags::default();
    let mut joints_path: Option<String> = None;
    let mut out_dir: Option<String> = None;
    let mut format = RobotFormat::Urdf;
    let mut name = "robot".to_string();
    let mut density: Option<f64> = None;
    let mut part_density: std::collections::BTreeMap<String, f64> = std::collections::BTreeMap::new();
    let (mut effort, mut velocity) = (100.0, 10.0);
    let mut inserts = Vec::new();
    let mut attach_loose = false;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--attach-loose" => {
                attach_loose = true;
                i += 1;
            }
            "--joints" => joints_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--inserts" => inserts = read_inserts(next_value(args, &mut i, inline, flag)?)?,
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--name" => name = next_value(args, &mut i, inline, flag)?.to_string(),
            "--format" => {
                format = match next_value(args, &mut i, inline, flag)? {
                    "urdf" => RobotFormat::Urdf,
                    "mjcf" => RobotFormat::Mjcf,
                    other => return Err(CliErr::usage(format!("--format expects urdf or mjcf, got '{other}'"))),
                }
            }
            "--density" => density = Some(parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?),
            "--effort" => effort = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            "--velocity" => velocity = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            "--part-density" => {
                let v = next_value(args, &mut i, inline, flag)?;
                let (n, d) = v.rsplit_once('=').ok_or_else(|| CliErr::usage(format!("{flag} expects name=g/cm3, got '{v}'")))?;
                part_density.insert(n.to_string(), parse_pos_f64(d, flag)?);
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for robot")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let jp = joints_path.ok_or_else(|| CliErr::usage("--joints <file.json> is required"))?;
    let dir = out_dir.ok_or_else(|| CliErr::usage("--out-dir <dir> is required"))?;
    let raw = std::fs::read_to_string(&jp).map_err(|e| CliErr::usage(format!("--joints: cannot read '{jp}': {e}")))?;
    let tree: sculta_core::kinematics::KinematicTree =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--joints: '{jp}' is not a joint tree: {e}")))?;
    let (_, material) = resolve_printer_and_material(&common.printer, common.material.as_deref())?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let opts = RobotOptions { name, format, default_density: density.unwrap_or(material.density_g_cm3), part_density, inserts, effort, velocity, attach_loose };
    let export = mm_input.export_robot(&tree, &opts).map_err(CliErr::usage)?;
    let model = write_robot_export(&export, std::path::Path::new(&dir)).map_err(CliErr::usage)?;
    println!("wrote {} and {} mesh files under {}/meshes", model.display(), export.meshes.len(), dir);
    Ok(ExitCode::Ok)
}

fn run_route(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut routes_path, mut out_path, mut part): (Option<String>, Option<String>, Option<String>) = (None, None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--routes" => routes_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out" => out_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--part" => part = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for route")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let rp = routes_path.ok_or_else(|| CliErr::usage("--routes <file.json> is required"))?;
    let out = out_path.ok_or_else(|| CliErr::usage("--out <file.stl> is required"))?;
    let raw = std::fs::read_to_string(&rp).map_err(|e| CliErr::usage(format!("--routes: cannot read '{rp}': {e}")))?;
    let routes: Vec<sculta_core::routing::Route> =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--routes: '{rp}' is not a route list: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let res = mm_input.cut_routes(part.as_deref(), &routes).map_err(CliErr::usage)?;
    let bytes = sculta_core::export::write_stl_binary_bytes(&res.mesh).map_err(CliErr::usage)?;
    std::fs::write(&out, bytes).map_err(|e| CliErr::usage(format!("cannot write '{out}': {e}")))?;
    println!("{}", serde_json::to_string_pretty(&res.routes).map_err(|e| CliErr::usage(e.to_string()))?);
    Ok(ExitCode::Ok)
}

fn run_split(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut spec_path, mut out_dir, mut part): (Option<String>, Option<String>, Option<String>) = (None, None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--part" => part = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for split")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let dir = out_dir.ok_or_else(|| CliErr::usage("--out-dir <dir> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::split_part::SplitSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a split spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let out = mm_input.split_part(part.as_deref(), &spec).map_err(CliErr::usage)?;
    let d = std::path::Path::new(&dir);
    std::fs::create_dir_all(d).map_err(|e| CliErr::usage(format!("cannot create '{dir}': {e}")))?;
    for (n, b) in [("half_a.stl", &out.a_stl), ("half_b.stl", &out.b_stl)] {
        std::fs::write(d.join(n), b).map_err(|e| CliErr::usage(format!("cannot write '{n}': {e}")))?;
    }
    println!("wrote half_a.stl ({:.1} mm3) and half_b.stl ({:.1} mm3) under {dir}", out.volume_a_mm3, out.volume_b_mm3);
    Ok(ExitCode::Ok)
}

fn run_layers(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut spec_path, mut out_dir, mut part): (Option<String>, Option<String>, Option<String>) = (None, None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--part" => part = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for layers")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let dir = out_dir.ok_or_else(|| CliErr::usage("--out-dir <dir> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::layers::LayersSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a layers spec: {e}")))?;
    let (printer, material) = resolve_printer_and_material(&common.printer, common.material.as_deref())?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let res = mm_input.layer_stack(part.as_deref(), &spec).map_err(CliErr::usage)?;
    let files = res.write_into(std::path::Path::new(&dir), printer, material).map_err(CliErr::usage)?;
    let report = serde_json::json!({ "layers": res.layers, "body_volume_mm3": res.body_volume_mm3, "filled_pct": res.filled_pct, "files": files });
    println!("{}", serde_json::to_string_pretty(&report).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_interface(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut spec_path, mut out_dir): (Option<String>, Option<String>) = (None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for interface")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let dir = out_dir.ok_or_else(|| CliErr::usage("--out-dir <dir> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::interface::InterfaceSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not an interface spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let res = mm_input.interface(&spec).map_err(CliErr::usage)?;
    let files = res.write_into(std::path::Path::new(&dir)).map_err(CliErr::usage)?;
    let report = serde_json::json!({ "report": res.report, "files": files });
    println!("{}", serde_json::to_string_pretty(&report).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_skin(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut spec_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for skin")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("skin needs --spec <file.json> naming the skin part and the joint tree"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::skin::SkinSpec = serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec is not a skin spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.skin_check(&spec).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    // A skin stretched or squashed past its limits anywhere in a joint's range is a failed check.
    Ok(if rep.ok { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_scene(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut q = sculta_print::scene_info::SceneQuery::default();
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--filter" => {
                q.filter.push(next_value(args, &mut i, inline, flag)?.to_string());
                continue;
            }
            "--limit" => {
                q.limit = next_value(args, &mut i, inline, flag)?.parse().map_err(|_| CliErr::usage("--limit expects a whole number"))?;
                continue;
            }
            "--names-only" => {
                q.names_only = true;
                i += 1;
                continue;
            }
            "--manifest" => {
                q.manifest = Some(next_value(args, &mut i, inline, flag)?.to_string());
                continue;
            }
            "--manifest-out" => {
                q.manifest_out = true;
                i += 1;
                continue;
            }
            _ => {}
        }
        if raw != "-" && raw.starts_with('-') {
            return Err(CliErr::usage(format!("unknown flag '{raw}' for scene")));
        }
        if common.input.is_some() {
            return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
        }
        common.input = Some(raw.to_string());
        i += 1;
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.scene_info(&q).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_diff(args: &[String]) -> Result<ExitCode, CliErr> {
    let (mut files, mut rel, mut abs) = (Vec::new(), 0.01, 1e-9);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        match flag {
            "--rel-tol" => rel = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            "--abs-tol" => abs = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            _ if raw.starts_with('-') => return Err(CliErr::usage(format!("unknown flag '{raw}' for diff"))),
            _ => {
                files.push(raw.to_string());
                i += 1;
            }
        }
    }
    if files.len() != 2 {
        return Err(CliErr::usage("diff needs two report files: <before.json> <after.json>"));
    }
    let read = |p: &str| -> Result<serde_json::Value, CliErr> {
        let raw = std::fs::read_to_string(p).map_err(|e| CliErr::usage(format!("cannot read '{p}': {e}")))?;
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("'{p}' is not JSON: {e}")))
    };
    let rep = sculta_print::diff::diff_reports(&read(&files[0])?, &read(&files[1])?, rel, abs).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(if rep.ok { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_joints(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut spec_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for joints")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required (it holds the joint tree under \"joints\")"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::joints::JointsSpec = serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec is not a joints spec: {e}")))?;
    let (_, material) = resolve_printer_and_material(&common.printer, common.material.as_deref())?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.joints_check(&spec, material.density_g_cm3).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(if rep.ok { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_assembly(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut spec_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for assembly")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let raw = match &spec_path {
        Some(sp) => std::fs::read_to_string(sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?,
        None => "{}".to_string(),
    };
    let spec: sculta_print::assembly::AssemblySpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec is not an assembly spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.assembly_plan(&spec).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    // A scene that cannot be taken apart, or a fastener the driver cannot reach, is a failed check.
    Ok(if rep.ok && rep.fasteners.iter().all(|f| f.accessible) { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_release(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut spec_path: Option<String> = None;
    let mut out_dir: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for release")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let raw = match &spec_path {
        Some(sp) => std::fs::read_to_string(sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?,
        None => return Err(CliErr::usage("release needs --spec <file.json> (joints, pairs, or rigid_parts with articulate_mm)")),
    };
    let spec: sculta_print::release::ReleaseSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec is not a release spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let mut out = if out_dir.is_some() {
        mm_input.release_gel(&spec).map_err(CliErr::usage)?
    } else {
        sculta_print::release::ReleaseOutput { report: mm_input.release_check(&spec).map_err(CliErr::usage)?, gels: Vec::new(), spaced: Vec::new() }
    };
    if let Some(dir) = &out_dir {
        out.write_into(std::path::Path::new(dir)).map_err(CliErr::usage)?;
    }
    let rep = out.report;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    // A layer that does not fit, or gel that cannot get out, is a failed check.
    Ok(if rep.ok { ExitCode::Ok } else { ExitCode::DfmFail })
}

fn run_plan(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut spec_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for plan")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::plan::PlanSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a plan spec: {e}")))?;
    let (printer, material) = resolve_printer_and_material(&common.printer, common.material.as_deref())?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.print_plan(printer, material, &spec).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_stiffness(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut spec_path: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ => return Err(CliErr::usage(format!("unexpected argument '{raw}' for stiffness"))),
        }
    }
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::stiffness::StiffnessSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a stiffness spec: {e}")))?;
    let res = sculta_print::stiffness::run(&spec).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&res).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_harness(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut spec_path, mut out_dir): (Option<String>, Option<String>) = (None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out-dir" => out_dir = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for harness")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let dir = out_dir.ok_or_else(|| CliErr::usage("--out-dir <dir> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::harness::HarnessSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a harness spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let res = mm_input.route_harness(&spec).map_err(CliErr::usage)?;
    let files = res.write_into(std::path::Path::new(&dir)).map_err(CliErr::usage)?;
    let report = serde_json::json!({ "report": res.report, "files": files });
    println!("{}", serde_json::to_string_pretty(&report).map_err(|e| CliErr::usage(format!("json serialization failed: {e}")))?);
    Ok(ExitCode::Ok)
}

fn run_features(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let (mut spec_path, mut out_path, mut part): (Option<String>, Option<String>, Option<String>) = (None, None, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--spec" => spec_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--out" => out_path = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--part" => part = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for features")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let sp = spec_path.ok_or_else(|| CliErr::usage("--spec <file.json> is required"))?;
    let out = out_path.ok_or_else(|| CliErr::usage("--out <file.stl> is required"))?;
    let raw = std::fs::read_to_string(&sp).map_err(|e| CliErr::usage(format!("--spec: cannot read '{sp}': {e}")))?;
    let spec: sculta_print::features::FeatureSpec =
        serde_json::from_str(&raw).map_err(|e| CliErr::usage(format!("--spec: '{sp}' is not a feature spec: {e}")))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let res = mm_input.apply_features(part.as_deref(), &spec).map_err(CliErr::usage)?;
    std::fs::write(&out, &res.stl).map_err(|e| CliErr::usage(format!("cannot write '{out}': {e}")))?;
    println!("{}", serde_json::to_string_pretty(&res.steps).map_err(|e| CliErr::usage(e.to_string()))?);
    Ok(ExitCode::Ok)
}

fn run_thickness(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut part: Option<String> = None;
    let (mut cap, mut voxel, mut below): (f64, f64, Option<f64>) = (20.0, 0.0, None);
    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--part" => part = Some(next_value(args, &mut i, inline, flag)?.to_string()),
            "--cap" => cap = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            "--voxel" => voxel = parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?,
            "--below" => below = Some(parse_pos_f64(next_value(args, &mut i, inline, flag)?, flag)?),
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for thickness")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!("unexpected positional argument '{raw}'")));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }
    let input_arg = common.input.as_deref().ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;
    let rep = mm_input.thickness_report(part.as_deref(), cap, voxel, below).map_err(CliErr::usage)?;
    println!("{}", serde_json::to_string_pretty(&rep).map_err(|e| CliErr::usage(e.to_string()))?);
    Ok(ExitCode::Ok)
}

fn run_orient(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut out_path: Option<String> = None;
    let mut detail = JsonDetail::Compact;

    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--out" | "-o" => {
                out_path = Some(next_value(args, &mut i, inline, flag)?.to_string());
            }
            "--detail" => {
                let v = next_value(args, &mut i, inline, flag)?;
                detail = JsonDetail::parse(v)?;
            }
            "--include-faces" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--include-faces does not take a value"));
                }
                detail = JsonDetail::Full;
                i += 1;
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for orient")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!(
                        "unexpected positional argument '{raw}'"
                    )));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }

    let input_arg = common
        .input
        .as_deref()
        .ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let (printer, material) =
        resolve_printer_and_material(&common.printer, common.material.as_deref())?;

    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;

    let dfm_opts = DfmOptions {
        layer_height_mm: common.layer_height,
        nozzle_mm: common.nozzle,
        ..Default::default()
    };
    let (oriented, orient_res) = mm_input.auto_orient_mm(printer, material, &dfm_opts)?;

    if let Some(ref out_str) = out_path {
        let p = Path::new(out_str);
        let ext = p.extension().and_then(|s| s.to_str()).unwrap_or("");
        let opts_3mf = Export3mfOptions {
            part_name: oriented.source_label.clone(),
            scale_to_mm: 1.0,
            layer_height_mm: common.layer_height,
            nozzle_mm: common.nozzle,
            ..Default::default()
        };
        let bytes = oriented.export_to_format_bytes(ext, printer, material, &opts_3mf)?;
        std::fs::write(p, &bytes).map_err(PrintError::Io)?;
    }

    if common.json {
        let s = match detail {
            JsonDetail::Summary => {
                let payload = OrientJson {
                    printer_id: printer.id,
                    material_id: material.id,
                    unit: &unit,
                    rotated_from_input: orient_res.rotated_from_input,
                    candidates_evaluated: orient_res.candidates_evaluated,
                    best: &orient_res.best,
                    report: sculta_print::SummaryDfmReport::from(&orient_res.report),
                    ams_swaps: orient_res.report.stats.ams_swap_count,
                    purge_grams: orient_res.report.stats.purge_mass_g,
                    out_path,
                    candidates: &orient_res.candidates,
                };
                serde_json::to_string_pretty(&payload)
            }
            JsonDetail::Compact => {
                let payload = OrientJson {
                    printer_id: printer.id,
                    material_id: material.id,
                    unit: &unit,
                    rotated_from_input: orient_res.rotated_from_input,
                    candidates_evaluated: orient_res.candidates_evaluated,
                    best: &orient_res.best,
                    report: sculta_print::CompactDfmReport::from(&orient_res.report),
                    ams_swaps: orient_res.report.stats.ams_swap_count,
                    purge_grams: orient_res.report.stats.purge_mass_g,
                    out_path,
                    candidates: &orient_res.candidates,
                };
                serde_json::to_string_pretty(&payload)
            }
            JsonDetail::Full => {
                let payload = OrientJson {
                    printer_id: printer.id,
                    material_id: material.id,
                    unit: &unit,
                    rotated_from_input: orient_res.rotated_from_input,
                    candidates_evaluated: orient_res.candidates_evaluated,
                    best: &orient_res.best,
                    report: &orient_res.report,
                    ams_swaps: orient_res.report.stats.ams_swap_count,
                    purge_grams: orient_res.report.stats.purge_mass_g,
                    out_path,
                    candidates: &orient_res.candidates,
                };
                serde_json::to_string_pretty(&payload)
            }
        }
        .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        println!(
            "ORIENT printer={} material={} rotated={} source={} score={:.3} rot_deg=[{:.1},{:.1},{:.1}] overhang_mm2={:.2} bed_mm2={:.2} printable={}",
            printer.id,
            material.id,
            orient_res.rotated_from_input,
            orient_res.best.source,
            orient_res.best.score,
            orient_res.best.rotation_deg[0],
            orient_res.best.rotation_deg[1],
            orient_res.best.rotation_deg[2],
            orient_res.best.overhang_area_mm2,
            orient_res.best.bed_contact_area_mm2,
            orient_res.report.printable
        );
        if let Some(ref p) = out_path {
            println!("  out: {p}");
        }
    }

    Ok(ExitCode::Ok)
}

fn run_export(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut common = CommonFlags::default();
    let mut out_path: Option<String> = None;
    let mut orient = false;
    let mut include_thumbnail = true;
    let mut modifier_parts: Vec<String> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        if parse_common_flag(flag, inline, args, &mut i, &mut common)? {
            continue;
        }
        match flag {
            "--out" | "-o" => {
                out_path = Some(next_value(args, &mut i, inline, flag)?.to_string());
            }
            "--orient" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--orient does not take a value"));
                }
                orient = true;
                i += 1;
            }
            "--no-thumbnail" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--no-thumbnail does not take a value"));
                }
                include_thumbnail = false;
                i += 1;
            }
            "--modifier" => {
                modifier_parts.push(next_value(args, &mut i, inline, flag)?.to_string());
            }
            _ if raw != "-" && raw.starts_with('-') => {
                return Err(CliErr::usage(format!("unknown flag '{raw}' for export")));
            }
            _ => {
                if common.input.is_some() {
                    return Err(CliErr::usage(format!(
                        "unexpected positional argument '{raw}'"
                    )));
                }
                common.input = Some(raw.to_string());
                i += 1;
            }
        }
    }

    let input_arg = common
        .input
        .as_deref()
        .ok_or_else(|| CliErr::usage("missing <input> path (or '-' for stdin)"))?;
    let out_str = out_path
        .as_deref()
        .ok_or_else(|| CliErr::usage("export requires --out <path>"))?;
    let (printer, material) =
        resolve_printer_and_material(&common.printer, common.material.as_deref())?;

    let loaded = load_input_path_with_limits(input_arg, &[], common.max_faces)?;
    let unit = loaded.resolve_units_and_scale(common.unit, common.scale)?;
    let mm_input = loaded.try_scaled_to_mm(unit.scale_to_mm)?;

    let target = if orient {
        let dfm_opts = DfmOptions {
            layer_height_mm: common.layer_height,
            nozzle_mm: common.nozzle,
            ..Default::default()
        };
        let (oriented, _) = mm_input.auto_orient_mm(printer, material, &dfm_opts)?;
        oriented
    } else {
        mm_input
    };

    let p = Path::new(out_str);
    let ext = p
        .extension()
        .and_then(|s| s.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default();
    let opts_3mf = Export3mfOptions {
        part_name: target.source_label.clone(),
        scale_to_mm: 1.0,
        layer_height_mm: common.layer_height,
        nozzle_mm: common.nozzle,
        modifier_parts,
        include_thumbnail,
    };

    let bytes = target.export_to_format_bytes(&ext, printer, material, &opts_3mf)?;
    std::fs::write(p, &bytes).map_err(PrintError::Io)?;

    let bb = target.aabb();
    let sz = bb.size();
    if common.json {
        let payload = ExportJson {
            ok: true,
            out: out_str,
            format: &ext,
            output_unit: sculta_print::export_format_output_unit(&ext),
            bytes: bytes.len(),
            printer_id: printer.id,
            material_id: material.id,
            oriented: orient,
            unit: &unit,
            parts: target.part_count(),
            bbox_min_mm: bb.min.to_array(),
            bbox_max_mm: bb.max.to_array(),
            size_mm: sz.to_array(),
        };
        let s = serde_json::to_string_pretty(&payload)
            .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        println!(
            "OK exported '{}' ({} bytes, format={}, parts={}, size={:.1}x{:.1}x{:.1}mm, oriented={})",
            out_str,
            bytes.len(),
            ext,
            target.part_count(),
            sz.x,
            sz.y,
            sz.z,
            orient
        );
    }

    Ok(ExitCode::Ok)
}

fn run_profiles(args: &[String]) -> Result<ExitCode, CliErr> {
    let mut tech: Option<Tech> = None;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        let raw = args[i].as_str();
        let (flag, inline) = split_flag(raw);
        match flag {
            "--tech" => {
                let v = next_value(args, &mut i, inline, flag)?;
                tech = Some(parse_tech(v)?);
            }
            "--json" => {
                if inline.is_some() {
                    return Err(CliErr::usage("--json does not take a value"));
                }
                as_json = true;
                i += 1;
            }
            _ => {
                return Err(CliErr::usage(format!("unknown argument '{raw}' for profiles")));
            }
        }
    }

    let printers = list_printers(tech);
    let materials = list_materials(tech);
    let heat_inserts = list_heat_inserts();

    if as_json {
        let payload = ProfilesJson {
            printers,
            materials,
            heat_inserts,
        };
        let s = serde_json::to_string_pretty(&payload)
            .map_err(|e| PrintError::Export(format!("json serialization failed: {e}")))?;
        println!("{s}");
    } else {
        println!("Printers ({}):", printers.len());
        for p in &printers {
            println!(
                "  {:<22} {:?} {:?} {:.1}x{:.1}x{:.1}mm nozzle={:.2}mm",
                p.id,
                p.tech,
                p.kinematics,
                p.build_volume_mm[0],
                p.build_volume_mm[1],
                p.build_volume_mm[2],
                p.default_nozzle_mm
            );
        }
        println!("Materials ({}):", materials.len());
        for m in &materials {
            println!(
                "  {:<12} {:?} density={:.2}g/cm3 overhang<={:.0}deg min_wall={:.2}mm",
                m.id, m.tech, m.density_g_cm3, m.max_overhang_deg, m.min_wall_mm
            );
        }
        println!("Heat-Set Inserts ({}):", heat_inserts.len());
        for h in heat_inserts {
            println!(
                "  {:<10} pilot={:.1}mm depth={:.1}mm min_boss={:.1}mm",
                h.id, h.pilot_hole_mm, h.blind_depth_mm, h.min_boss_od_mm
            );
        }
    }

    Ok(ExitCode::Ok)
}

fn run() -> Result<ExitCode, CliErr> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_help();
        return Ok(ExitCode::Ok);
    }

    match args[0].as_str() {
        "-V" | "--version" | "version" => {
            println!("sculta-print {}", env!("CARGO_PKG_VERSION"));
            Ok(ExitCode::Ok)
        }
        "--mcp" => {
            let (max_faces, root_args) = take_mcp_max_faces(&args[1..])?;
            let roots = sculta_core::fs_roots::parse_mcp_root_args(
                &root_args,
                std::env::var(sculta_core::fs_roots::ROOT_ENV).ok(),
            )
            .map_err(CliErr::usage)?;
            mcp::run_mcp_stdio_with_options(mcp::McpOptions { roots: &roots, max_faces })?;
            Ok(ExitCode::Ok)
        }
        "check" => run_check(&args[1..]),
        "mass" => run_mass(&args[1..]),
        "sweep" => run_sweep(&args[1..]),
        "robot" => run_robot(&args[1..]),
        "route" => run_route(&args[1..]),
        "split" => run_split(&args[1..]),
        "features" => run_features(&args[1..]),
        "layers" => run_layers(&args[1..]),
        "interface" => run_interface(&args[1..]),
        "harness" => run_harness(&args[1..]),
        "stiffness" => run_stiffness(&args[1..]),
        "plan" => run_plan(&args[1..]),
        "assembly" => run_assembly(&args[1..]),
        "release" => run_release(&args[1..]),
        "joints" => run_joints(&args[1..]),
        "diff" => run_diff(&args[1..]),
        "scene" => run_scene(&args[1..]),
        "skin" => run_skin(&args[1..]),
        "thickness" => run_thickness(&args[1..]),
        "orient" => run_orient(&args[1..]),
        "export" => run_export(&args[1..]),
        "profiles" => run_profiles(&args[1..]),
        other => Err(CliErr::usage(format!(
            "unknown subcommand '{other}'. Run `sculta-print --help`."
        ))),
    }
}

fn main() {
    match run() {
        Ok(code) => {
            if !matches!(code, ExitCode::Ok) {
                process::exit(code as i32);
            }
        }
        Err(err) => {
            eprintln!("ERR: {}", err.message);
            process::exit(err.code as i32);
        }
    }
}
