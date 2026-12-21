use sculta_core::export::export_mesh_bytes;
use sculta_core::math::Vec3;
use sculta_core::primitives::make_box;
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(prefix: &str) -> Self {
        let base = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
        let id = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = base.join(format!("{prefix}_{}_{}", std::process::id(), id));
        std::fs::create_dir_all(&dir).expect("create test temp dir");
        Self { path: dir }
    }

    fn join(&self, name: &str) -> PathBuf {
        self.path.join(name)
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn bin_path() -> &'static str {
    env!("CARGO_BIN_EXE_sculta-print")
}

fn run_cli(args: &[&str], stdin_data: Option<&[u8]>) -> Output {
    let mut cmd = Command::new(bin_path());
    cmd.args(args);
    if stdin_data.is_some() {
        cmd.stdin(Stdio::piped());
    } else {
        cmd.stdin(Stdio::null());
    }
    cmd.stdout(Stdio::piped()).stderr(Stdio::piped());
    let mut child = cmd.spawn().expect("spawn sculta-print");
    if let Some(bytes) = stdin_data {
        let mut stdin = child.stdin.take().expect("open stdin");
        stdin.write_all(bytes).expect("write stdin");
    }
    child.wait_with_output().expect("wait sculta-print")
}

fn assert_png_valid(bytes: &[u8]) {
    assert!(bytes.len() >= 33);
    assert_eq!(&bytes[0..8], b"\x89PNG\r\n\x1a\n");
    assert_eq!(&bytes[12..16], b"IHDR");
    assert!(bytes.windows(4).any(|w| w == b"IDAT"));
    assert!(bytes.windows(4).any(|w| w == b"IEND"));
}

fn zip_entry_names(zip_bytes: &[u8]) -> Vec<String> {
    let eocd_pos = zip_bytes
        .windows(4)
        .rposition(|w| w == [0x50, 0x4b, 0x05, 0x06])
        .expect("missing ZIP EOCD");
    let total_entries = u16::from_le_bytes([zip_bytes[eocd_pos + 10], zip_bytes[eocd_pos + 11]]) as usize;
    let cd_offset = u32::from_le_bytes([
        zip_bytes[eocd_pos + 16],
        zip_bytes[eocd_pos + 17],
        zip_bytes[eocd_pos + 18],
        zip_bytes[eocd_pos + 19],
    ]) as usize;
    let mut pos = cd_offset;
    let mut out = Vec::with_capacity(total_entries);
    for _ in 0..total_entries {
        assert_eq!(&zip_bytes[pos..pos + 4], &[0x50, 0x4b, 0x01, 0x02]);
        let method = u16::from_le_bytes([zip_bytes[pos + 10], zip_bytes[pos + 11]]);
        assert_eq!(method, 8, "all ZIP entries must use RFC-1951 Deflate");
        let fname_len = u16::from_le_bytes([zip_bytes[pos + 28], zip_bytes[pos + 29]]) as usize;
        let extra_len = u16::from_le_bytes([zip_bytes[pos + 30], zip_bytes[pos + 31]]) as usize;
        let comment_len = u16::from_le_bytes([zip_bytes[pos + 32], zip_bytes[pos + 33]]) as usize;
        let name = std::str::from_utf8(&zip_bytes[pos + 46..pos + 46 + fname_len])
            .expect("valid UTF-8 ZIP entry name")
            .to_string();
        out.push(name);
        pos += 46 + fname_len + extra_len + comment_len;
    }
    out
}

#[test]
fn test_cli_help_version_and_usage_errors() {
    let help = run_cli(&["--help"], None);
    assert_eq!(help.status.code(), Some(0));
    let help_str = String::from_utf8_lossy(&help.stdout);
    assert!(help_str.contains("check") && help_str.contains("orient") && help_str.contains("export"));

    let ver = run_cli(&["--version"], None);
    assert_eq!(ver.status.code(), Some(0));
    assert!(String::from_utf8_lossy(&ver.stdout).contains("sculta-print"));

    let bad_cmd = run_cli(&["bogus_cmd"], None);
    assert_eq!(bad_cmd.status.code(), Some(2));

    let bad_flag = run_cli(&["check", "--unknown-flag", "foo.sculta"], None);
    assert_eq!(bad_flag.status.code(), Some(2));
}

#[test]
fn test_cli_profiles_subcommand() {
    let all = run_cli(&["profiles", "--json"], None);
    assert_eq!(all.status.code(), Some(0));
    let v: Value = serde_json::from_slice(&all.stdout).expect("profiles json");
    assert_eq!(v["printers"].as_array().unwrap().len(), 18);
    assert_eq!(v["materials"].as_array().unwrap().len(), 9);
    assert_eq!(v["heat_inserts"].as_array().unwrap().len(), 6);

    for (tech, expected_printers) in [("fdm", 14), ("sla", 3), ("msla", 3), ("sls", 1)] {
        let out = run_cli(&["profiles", "--tech", tech, "--json"], None);
        assert_eq!(out.status.code(), Some(0));
        let j: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(j["printers"].as_array().unwrap().len(), expected_printers);
    }

    let bad_tech = run_cli(&["profiles", "--tech=invalid"], None);
    assert_eq!(bad_tech.status.code(), Some(2));
}

#[test]
fn test_cli_check_formats_units_heatmap_and_exit_codes() {
    let dir = TempDirGuard::new("cli_check");
    let sculta_path = dir.join("box.sculta");
    std::fs::write(&sculta_path, "p = box(0.04, 0.03, 0.02, z0=0)").unwrap();

    // Clean pass (exit 0)
    let ok = run_cli(
        &[
            "check",
            sculta_path.to_str().unwrap(),
            "--printer",
            "bambu_x1c",
            "--material",
            "PLA",
            "--json",
        ],
        None,
    );
    assert_eq!(ok.status.code(), Some(0));
    let ok_json: Value = serde_json::from_slice(&ok.stdout).unwrap();
    assert_eq!(ok_json["printable"], json!(true));

    // --unit m --scale 2.0 -> 80x60x40 mm
    let scaled = run_cli(
        &[
            "check",
            sculta_path.to_str().unwrap(),
            "--unit",
            "m",
            "--scale",
            "2.0",
            "--json",
        ],
        None,
    );
    assert_eq!(scaled.status.code(), Some(0));
    let scaled_json: Value = serde_json::from_slice(&scaled.stdout).unwrap();
    let sz = scaled_json["stats"]["size_mm"].as_array().unwrap();
    let mut dims: Vec<f64> = sz.iter().map(|x| x.as_f64().unwrap()).collect();
    dims.sort_by(|a, b| a.total_cmp(b));
    assert!((dims[0] - 40.0).abs() < 0.1 && (dims[1] - 60.0).abs() < 0.1 && (dims[2] - 80.0).abs() < 0.1);

    // stdin "-" check + multi-color ams_swaps & purge_grams
    let ams_script = b"combo = (box(0.03, 0.03, 0.01, z0=0) | mat(\"r\", color=(0.9,0.1,0.1))) | add(box(0.02, 0.02, 0.01, z0=0.009) | mat(\"b\", color=(0.1,0.2,0.9)))";
    let stdin_chk = run_cli(&["check", "-", "--printer=bambu_x1c", "--json"], Some(ams_script));
    assert_eq!(stdin_chk.status.code(), Some(0));
    let stdin_json: Value = serde_json::from_slice(&stdin_chk.stdout).unwrap();
    assert!(stdin_json["ams_swaps"].as_u64().unwrap() > 0);
    assert!(stdin_json["purge_grams"].as_f64().unwrap() > 0.0);

    // .stl, .obj, .glb inputs
    let mut box_mm = make_box(40.0, 30.0, 20.0, 1);
    box_mm.translate(Vec3::new(0.0, 0.0, 10.0));
    for ext in ["stl", "obj", "glb"] {
        let p = dir.join(&format!("part.{ext}"));
        std::fs::write(&p, sculta_core::export::export_mesh_bytes_with_unit(&box_mm, ext, sculta_core::Unit::Millimeter).unwrap()).unwrap();
        let out = run_cli(&["check", p.to_str().unwrap(), "--unit", "auto", "--json"], None);
        assert_eq!(out.status.code(), Some(0), "failed on .{ext}");
    }

    // DFM failure -> exit 3 AND writes --heatmap + prints JSON
    let fail_sculta = dir.join("fail_t.sculta");
    std::fs::write(
        &fail_sculta,
        "p = box(0.012, 0.030, 0.030, z0=0) | add(box(0.060, 0.060, 0.008, z0=0.028))",
    )
    .unwrap();
    let hm_path = dir.join("fail_heatmap.png");
    let fail = run_cli(
        &[
            "check",
            fail_sculta.to_str().unwrap(),
            "--heatmap",
            hm_path.to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(fail.status.code(), Some(3));
    let fail_json: Value = serde_json::from_slice(&fail.stdout).unwrap();
    assert_eq!(fail_json["printable"], json!(false));
    assert_png_valid(&std::fs::read(&hm_path).expect("heatmap written before exit 3"));

    // Usage errors (exit 2)
    for bad_args in [
        vec!["check", sculta_path.to_str().unwrap(), "--printer", "no_such_printer"],
        vec!["check", sculta_path.to_str().unwrap(), "--material", "no_such_mat"],
        vec!["check", sculta_path.to_str().unwrap(), "--unit", "km"],
        vec!["check", sculta_path.to_str().unwrap(), "--scale", "-1.0"],
        vec!["check", sculta_path.to_str().unwrap(), "--scale", "0"],
        vec!["check", sculta_path.to_str().unwrap(), "--scale", "abc"],
        vec!["check"],
    ] {
        let out = run_cli(&bad_args, None);
        assert_eq!(out.status.code(), Some(2), "expected exit 2 for {:?}", bad_args);
    }

    // Runtime errors (exit 1, zero panics)
    let missing_out = run_cli(&["check", dir.join("missing.stl").to_str().unwrap()], None);
    assert_eq!(missing_out.status.code(), Some(1));
    assert!(!String::from_utf8_lossy(&missing_out.stderr).to_lowercase().contains("panicked"));

    let empty_stl = dir.join("empty.stl");
    std::fs::write(&empty_stl, b"").unwrap();
    let empty_out = run_cli(&["check", empty_stl.to_str().unwrap()], None);
    assert_eq!(empty_out.status.code(), Some(1));
    assert!(!String::from_utf8_lossy(&empty_out.stderr).to_lowercase().contains("panicked"));

    let bad_hm = run_cli(
        &[
            "check",
            sculta_path.to_str().unwrap(),
            "--heatmap",
            dir.join("nonexistent_subdir/hm.png").to_str().unwrap(),
        ],
        None,
    );
    assert_eq!(bad_hm.status.code(), Some(1));
}

#[test]
fn test_cli_orient_and_export_all_formats() {
    let dir = TempDirGuard::new("cli_orient_export");
    let t_sculta = dir.join("upside_down_t.sculta");
    std::fs::write(
        &t_sculta,
        "p = box(0.012, 0.030, 0.030, z0=0) | add(box(0.060, 0.060, 0.008, z0=0.028))",
    )
    .unwrap();

    for ext in ["stl", "glb", "3mf", "step"] {
        let out_file = dir.join(&format!("oriented.{ext}"));
        let res = run_cli(
            &[
                "orient",
                t_sculta.to_str().unwrap(),
                "--out",
                out_file.to_str().unwrap(),
                "--json",
            ],
            None,
        );
        assert_eq!(res.status.code(), Some(0), "orient --out .{ext} failed");
        let j: Value = serde_json::from_slice(&res.stdout).unwrap();
        assert_eq!(j["rotated_from_input"], json!(true));
        assert_eq!(j["report"]["printable"], json!(true));
        assert!(out_file.is_file());
    }

    // Re-check oriented STL in mm -> passes cleanly
    let oriented_stl = dir.join("oriented.stl");
    let recheck = run_cli(
        &["check", oriented_stl.to_str().unwrap(), "--unit", "mm", "--json"],
        None,
    );
    assert_eq!(recheck.status.code(), Some(0));

    // Export multi-part .sculta with --orient, --modifier, --no-thumbnail, and .step
    let multi_sculta = dir.join("multi.sculta");
    std::fs::write(
        &multi_sculta,
        "base = box(0.060, 0.040, 0.015, at=(-0.04, 0, 0), z0=0) | mat(\"a\", color=(0.2,0.3,0.8))\n\
         modbox = box(0.020, 0.020, 0.010, at=(0.04, 0, 0), z0=0) | mat(\"b\", color=(0.9,0.2,0.2))",
    )
    .unwrap();

    let out_3mf = dir.join("multi.3mf");
    let exp_3mf = run_cli(
        &[
            "export",
            multi_sculta.to_str().unwrap(),
            "--orient",
            "--modifier",
            "modbox",
            "--out",
            out_3mf.to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(exp_3mf.status.code(), Some(0));
    let ej: Value = serde_json::from_slice(&exp_3mf.stdout).unwrap();
    assert_eq!(ej["parts"], json!(2));
    assert_eq!(ej["oriented"], json!(true));
    let names = zip_entry_names(&std::fs::read(&out_3mf).unwrap());
    assert_eq!(names.len(), 8);

    // --no-thumbnail produces 7 entries without plate_1.png
    let out_no_thumb = dir.join("no_thumb.3mf");
    let exp_nt = run_cli(
        &[
            "export",
            multi_sculta.to_str().unwrap(),
            "--no-thumbnail",
            "--out",
            out_no_thumb.to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(exp_nt.status.code(), Some(0));
    let nt_names = zip_entry_names(&std::fs::read(&out_no_thumb).unwrap());
    assert_eq!(nt_names.len(), 7);
    assert!(!nt_names.iter().any(|n| n.ends_with("plate_1.png")));

    // .step export
    let out_step = dir.join("multi.step");
    let exp_step = run_cli(
        &[
            "export",
            multi_sculta.to_str().unwrap(),
            "--out",
            out_step.to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(exp_step.status.code(), Some(0));
    let step_txt = std::fs::read_to_string(&out_step).unwrap();
    assert!(step_txt.contains("SI_UNIT(.MILLI.,.METRE.)"));

    // Missing --out (exit 2), unsupported extension (exit 1)
    let missing_out = run_cli(&["export", multi_sculta.to_str().unwrap()], None);
    assert_eq!(missing_out.status.code(), Some(2));
    let bad_ext = run_cli(
        &[
            "export",
            multi_sculta.to_str().unwrap(),
            "--out",
            dir.join("bad.xyz").to_str().unwrap(),
        ],
        None,
    );
    assert_eq!(bad_ext.status.code(), Some(1));
}

#[test]
fn test_mcp_stdio_all_4_tools_and_protocol_boundaries() {
    let dir = TempDirGuard::new("mcp_stdio");
    let t_sculta = dir.join("t.sculta");
    std::fs::write(
        &t_sculta,
        "p = box(0.012, 0.030, 0.030, z0=0) | add(box(0.060, 0.060, 0.008, z0=0.028))",
    )
    .unwrap();
    let multi_sculta = dir.join("multi.sculta");
    std::fs::write(
        &multi_sculta,
        "base = box(0.04, 0.04, 0.01, at=(-0.03, 0, 0), z0=0) | mat(\"a\", color=(0.2,0.4,0.9))\n\
         lid = box(0.04, 0.04, 0.01, at=(0.03, 0, 0), z0=0) | mat(\"b\", color=(0.9,0.5,0.1))",
    )
    .unwrap();

    let mut child = Command::new(bin_path())
        .arg("--mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn sculta-print --mcp");

    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    fn send_and_read(
        stdin: &mut std::process::ChildStdin,
        reader: &mut BufReader<std::process::ChildStdout>,
        line: &str,
    ) -> Value {
        writeln!(stdin, "{line}").unwrap();
        stdin.flush().unwrap();
        let mut resp = String::new();
        reader.read_line(&mut resp).unwrap();
        serde_json::from_str(resp.trim()).expect("valid JSON-RPC response")
    }

    // 1. initialize
    let init = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}"#,
    );
    assert_eq!(init["result"]["protocolVersion"], "2024-11-05");
    assert_eq!(init["result"]["serverInfo"]["name"], "sculta-print-mcp");

    // 2. notifications produce zero stdout (verified by sending notification before ping -> next line is ping id=2)
    stdin
        .write_all(b"{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n")
        .unwrap();
    stdin
        .write_all(b"{\"jsonrpc\":\"2.0\",\"method\":\"notifications/cancelled\",\"params\":{\"requestId\":99}}\n")
        .unwrap();
    stdin.flush().unwrap();
    let ping = send_and_read(&mut stdin, &mut reader, r#"{"jsonrpc":"2.0","id":2,"method":"ping"}"#);
    assert_eq!(ping["id"], 2);
    assert!(ping["result"].is_object());

    // 3. tools/list (22 tools)
    let list = send_and_read(&mut stdin, &mut reader, r#"{"jsonrpc":"2.0","id":3,"method":"tools/list"}"#);
    let tools = list["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 22);
    // What an agent is told: the server overview, a typed joint tree wherever one is taken, read-only hints, and help on
    // the shared arguments.
    let ins = init["result"]["instructions"].as_str().unwrap_or("");
    assert!(ins.contains("joint tree") && ins.contains("isError") && ins.contains("print_profiles"), "{ins}");
    for t in tools {
        assert!(t["annotations"]["readOnlyHint"].is_boolean(), "{} has no readOnlyHint", t["name"]);
        let props = t["inputSchema"]["properties"].as_object().unwrap();
        if let Some(j) = props.get("joints") {
            assert!(j["properties"]["joints"]["items"]["required"].is_array(), "{} takes an untyped joint tree", t["name"]);
        }
        for k in ["input", "printer", "material", "unit", "scale", "out", "out_dir"] {
            if let Some(p) = props.get(k) {
                assert!(p["description"].as_str().is_some_and(|d| d.len() > 10), "{}.{k} has no description", t["name"]);
            }
        }
    }
    // Every structured argument is typed (items with properties) or described, and a described argument names its fields.
    for t in tools {
        for (k, v) in t["inputSchema"]["properties"].as_object().unwrap() {
            let structured = v["type"] == "array" && v["items"]["type"] == "object" || v["type"] == "object" && !["before", "after", "part_density", "part_materials", "groups", "bonded"].contains(&k.as_str());
            if structured && k != "part_directions" && k != "clearance_exemptions" && k != "fasteners" && k != "inserts" {
                assert!(v["description"].is_string(), "{}.{k} is structured but has no description", t["name"]);
                assert!(v["items"]["properties"].is_object() || v["properties"].is_object() || v["items"].get("type").is_some() || v["items"]["oneOf"].is_array(), "{}.{k}", t["name"]);
            }
        }
    }
    let ro: Vec<&str> = tools.iter().filter(|t| t["annotations"]["readOnlyHint"] == true).map(|t| t["name"].as_str().unwrap()).collect();
    assert!(ro.contains(&"print_plan") && ro.contains(&"print_joints") && !ro.contains(&"print_robot") && !ro.contains(&"print_interface"), "{ro:?}");
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(
        names,
        vec!["print_check", "print_scene", "print_mass", "print_sweep", "print_robot", "print_route", "print_layers", "print_interface", "print_harness", "print_stiffness", "print_plan", "print_assembly", "print_release", "print_joints", "print_diff", "print_skin", "print_split", "print_features", "print_thickness", "print_prep", "print_export", "print_profiles"]
    );

    // 4. malformed JSON -> -32700; unknown method -> -32601
    let bad_json = send_and_read(&mut stdin, &mut reader, "{not json");
    assert_eq!(bad_json["error"]["code"], -32700);
    let bad_method = send_and_read(&mut stdin, &mut reader, r#"{"jsonrpc":"2.0","id":4,"method":"nope/method"}"#);
    assert_eq!(bad_method["error"]["code"], -32601);

    // 5. unknown tool / missing input / invalid scale -> isError: true
    let unk_tool = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"bogus","arguments":{}}}"#,
    );
    assert_eq!(unk_tool["result"]["isError"], true);
    let missing_arg = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"print_check","arguments":{}}}"#,
    );
    assert_eq!(missing_arg["result"]["isError"], true);
    let bad_scale = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"print_check","arguments":{"input":"x = box(0.02,0.02,0.02)","scale":"bad"}}}"#,
    );
    assert_eq!(bad_scale["result"]["isError"], true);

    // 6. print_profiles
    let prof = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"print_profiles","arguments":{"tech":"sla"}}}"#,
    );
    assert_eq!(prof["result"]["isError"], false);
    let prof_json: Value = serde_json::from_str(prof["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(prof_json["printers"].as_array().unwrap().len(), 3);

    // 7. print_check (inline script + failing file with heatmap_out)
    let inline_chk = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 9,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": "p = box(0.04, 0.03, 0.02, z0=0)",
                    "printer": "bambu_x1c",
                    "material": "PLA"
                }
            }
        })
        .to_string(),
    );
    assert_eq!(inline_chk["result"]["isError"], false);
    let inline_rep: Value =
        serde_json::from_str(inline_chk["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(inline_rep["printable"], true);
    assert!(inline_rep.get("face_severities").is_none());

    let hm_mcp = dir.join("mcp_hm.png");
    let fail_chk = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": t_sculta.to_str().unwrap(),
                    "heatmap_out": hm_mcp.to_str().unwrap()
                }
            }
        })
        .to_string(),
    );
    assert_eq!(fail_chk["result"]["isError"], false);
    let fail_rep: Value =
        serde_json::from_str(fail_chk["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(fail_rep["printable"], false);
    assert_png_valid(&std::fs::read(&hm_mcp).unwrap());

    // 8. print_prep (auto-orient + out .3mf + heatmap_out)
    let prep_out = dir.join("prep.3mf");
    let prep_hm = dir.join("prep_hm.png");
    let prep = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 11,
            "method": "tools/call",
            "params": {
                "name": "print_prep",
                "arguments": {
                    "input": t_sculta.to_str().unwrap(),
                    "printer": "bambu_x1c",
                    "out": prep_out.to_str().unwrap(),
                    "heatmap_out": prep_hm.to_str().unwrap()
                }
            }
        })
        .to_string(),
    );
    assert_eq!(prep["result"]["isError"], false);
    let prep_json: Value =
        serde_json::from_str(prep["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(prep_json["rotated_from_input"], true);
    assert_eq!(prep_json["report"]["printable"], true);
    assert_eq!(zip_entry_names(&std::fs::read(&prep_out).unwrap()).len(), 8);
    assert_png_valid(&std::fs::read(&prep_hm).unwrap());

    // 9. print_export (.3mf multi-part + orient: true, and .step)
    let exp_3mf = dir.join("exp.3mf");
    let exp_step = dir.join("exp.step");
    let r_exp_3mf = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 12,
            "method": "tools/call",
            "params": {
                "name": "print_export",
                "arguments": {
                    "input": multi_sculta.to_str().unwrap(),
                    "out": exp_3mf.to_str().unwrap(),
                    "orient": true
                }
            }
        })
        .to_string(),
    );
    assert_eq!(r_exp_3mf["result"]["isError"], false);
    let exp_json: Value =
        serde_json::from_str(r_exp_3mf["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(exp_json["parts"], 2);
    assert_eq!(zip_entry_names(&std::fs::read(&exp_3mf).unwrap()).len(), 8);

    let r_exp_step = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 13,
            "method": "tools/call",
            "params": {
                "name": "print_export",
                "arguments": {
                    "input": multi_sculta.to_str().unwrap(),
                    "out": exp_step.to_str().unwrap()
                }
            }
        })
        .to_string(),
    );
    assert_eq!(r_exp_step["result"]["isError"], false);
    assert!(std::fs::read_to_string(&exp_step).unwrap().contains("SI_UNIT(.MILLI.,.METRE.)"));

    // 10. 20-request sequential stability check
    for k in 0..20 {
        let id = 100 + k;
        let r = send_and_read(&mut stdin, &mut reader, &format!(r#"{{"jsonrpc":"2.0","id":{id},"method":"ping"}}"#));
        assert_eq!(r["id"], id);
    }

    // 11. JSON-RPC 2.0 & validation regressions (non-object request, bad params, missing path with '('/'=', empty printer/material)
    let non_obj = send_and_read(&mut stdin, &mut reader, "[1,2,3]");
    assert_eq!(non_obj["error"]["code"], -32600);
    assert_eq!(non_obj["id"], Value::Null);

    let scalar_req = send_and_read(&mut stdin, &mut reader, "42");
    assert_eq!(scalar_req["error"]["code"], -32600);
    assert_eq!(scalar_req["id"], Value::Null);

    let bad_params = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":201,"method":"tools/call","params":"bad"}"#,
    );
    assert_eq!(bad_params["id"], 201);
    assert_eq!(bad_params["error"]["code"], -32602);

    let null_params = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":207,"method":"tools/call","params":null}"#,
    );
    assert_eq!(null_params["id"], 207);
    assert_eq!(null_params["error"]["code"], -32602);

    let empty_name = send_and_read(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":202,"method":"tools/call","params":{"name":""}}"#,
    );
    assert_eq!(empty_name["id"], 202);
    assert_eq!(empty_name["error"]["code"], -32602);

    for missing_path in ["box(1,1,1).stl", "/nonexistent/part=1.stl"] {
        let r = send_and_read(
            &mut stdin,
            &mut reader,
            &json!({
                "jsonrpc": "2.0",
                "id": 203,
                "method": "tools/call",
                "params": {
                    "name": "print_check",
                    "arguments": { "input": missing_path }
                }
            })
            .to_string(),
        );
        assert_eq!(r["result"]["isError"], true);
        let msg = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(
            msg.contains("I/O error"),
            "expected I/O error for '{missing_path}', got: {msg}"
        );
    }

    let bare_inline = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 204,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": "box(0.02, 0.02, 0.02, z0=0)",
                    "printer": null,
                    "material": null
                }
            }
        })
        .to_string(),
    );
    assert_eq!(bare_inline["result"]["isError"], false);
    let bare_rep: Value =
        serde_json::from_str(bare_inline["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(bare_rep["printer_id"], "bambu_p1s");

    let empty_printer = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 205,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": "box(0.02, 0.02, 0.02, z0=0)",
                    "printer": ""
                }
            }
        })
        .to_string(),
    );
    assert_eq!(empty_printer["result"]["isError"], true);
    assert!(empty_printer["result"]["content"][0]["text"]
        .as_str()
        .unwrap()
        .contains("unknown printer profile ''"));

    let empty_material = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 206,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": "box(0.02, 0.02, 0.02, z0=0)",
                    "material": ""
                }
            }
        })
        .to_string(),
    );
    assert_eq!(empty_material["result"]["isError"], true);
    assert!(empty_material["result"]["content"][0]["text"]
        .as_str()
        .unwrap()
        .contains("unknown material profile ''"));

    let comment_ext_inline = send_and_read(
        &mut stdin,
        &mut reader,
        &json!({
            "jsonrpc": "2.0",
            "id": 208,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": {
                    "input": "box(0.02, 0.02, 0.02, z0=0) # save as part.stl"
                }
            }
        })
        .to_string(),
    );
    assert_eq!(comment_ext_inline["result"]["isError"], false);
    let comment_ext_rep: Value = serde_json::from_str(
        comment_ext_inline["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(comment_ext_rep["printable"], true);

    drop(stdin);
    let status = child.wait().unwrap();
    assert!(status.success());
}

#[test]
fn test_cli_stdin_sniffing_and_bounds_regressions() {
    let dir = TempDirGuard::new("cli_regressions");
    let mut box_mm = make_box(20.0, 20.0, 20.0, 1);
    box_mm.translate(Vec3::new(0.0, 0.0, 10.0));

    // 1. Stdin OBJ bytes
    let obj_bytes = export_mesh_bytes(&box_mm, "obj").unwrap();
    let obj_chk = run_cli(&["check", "-", "--unit", "mm", "--json"], Some(&obj_bytes));
    assert_eq!(
        obj_chk.status.code(),
        Some(0),
        "stdin OBJ failed: {}",
        String::from_utf8_lossy(&obj_chk.stderr)
    );
    let obj_json: Value = serde_json::from_slice(&obj_chk.stdout).unwrap();
    assert_eq!(obj_json["printable"], json!(true));

    // 2. Stdin ASCII STL without trailing space after 'solid' (e.g. "solid\n")
    let stl_bytes = export_mesh_bytes(&box_mm, "stl").unwrap();
    // Convert exported STL via ASCII writer or construct closed box ASCII STL starting with "solid\n"
    let p_stl = dir.join("box.stl");
    std::fs::write(&p_stl, &stl_bytes).unwrap();
    let ascii_stl = b"\
solid\n\
  facet normal 0 0 -1\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 20 20 0\n\
      vertex 20 0 0\n\
    endloop\n\
  endfacet\n\
  facet normal 0 0 -1\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 0 20 0\n\
      vertex 20 20 0\n\
    endloop\n\
  endfacet\n\
  facet normal 0 0 1\n\
    outer loop\n\
      vertex 0 0 20\n\
      vertex 20 0 20\n\
      vertex 20 20 20\n\
    endloop\n\
  endfacet\n\
  facet normal 0 0 1\n\
    outer loop\n\
      vertex 0 0 20\n\
      vertex 20 20 20\n\
      vertex 0 20 20\n\
    endloop\n\
  endfacet\n\
  facet normal 0 -1 0\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 20 0 0\n\
      vertex 20 0 20\n\
    endloop\n\
  endfacet\n\
  facet normal 0 -1 0\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 20 0 20\n\
      vertex 0 0 20\n\
    endloop\n\
  endfacet\n\
  facet normal 0 1 0\n\
    outer loop\n\
      vertex 0 20 0\n\
      vertex 20 20 20\n\
      vertex 20 20 0\n\
    endloop\n\
  endfacet\n\
  facet normal 0 1 0\n\
    outer loop\n\
      vertex 0 20 0\n\
      vertex 0 20 20\n\
      vertex 20 20 20\n\
    endloop\n\
  endfacet\n\
  facet normal -1 0 0\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 0 0 20\n\
      vertex 0 20 20\n\
    endloop\n\
  endfacet\n\
  facet normal -1 0 0\n\
    outer loop\n\
      vertex 0 0 0\n\
      vertex 0 20 20\n\
      vertex 0 20 0\n\
    endloop\n\
  endfacet\n\
  facet normal 1 0 0\n\
    outer loop\n\
      vertex 20 0 0\n\
      vertex 20 20 0\n\
      vertex 20 20 20\n\
    endloop\n\
  endfacet\n\
  facet normal 1 0 0\n\
    outer loop\n\
      vertex 20 0 0\n\
      vertex 20 20 20\n\
      vertex 20 0 20\n\
    endloop\n\
  endfacet\n\
endsolid\n";
    let ascii_chk = run_cli(&["check", "-", "--unit", "mm", "--json"], Some(ascii_stl));
    assert_eq!(
        ascii_chk.status.code(),
        Some(0),
        "stdin solid\\n ASCII STL failed: {}",
        String::from_utf8_lossy(&ascii_chk.stderr)
    );

    // 3. Stdin NUL-header truncated binary STL returns invalid mesh error, not sculta-lang syntax error
    let mut trunc_stl = vec![0u8; 80];
    trunc_stl.extend_from_slice(&10u32.to_le_bytes());
    let trunc_chk = run_cli(&["check", "-", "--json"], Some(&trunc_stl));
    assert_eq!(trunc_chk.status.code(), Some(1));
    let trunc_err = String::from_utf8_lossy(&trunc_chk.stderr);
    assert!(
        trunc_err.contains("invalid or empty mesh"),
        "expected invalid mesh error, got: {trunc_err}"
    );

    // 4. Physical bounds on --layer-height and --nozzle
    let t_sculta = dir.join("t.sculta");
    std::fs::write(
        &t_sculta,
        "box(0.010,0.010,0.020,z0=0) | add(box(0.060,0.010,0.005,z0=0.020))",
    )
    .unwrap();
    for bad in [
        vec!["check", t_sculta.to_str().unwrap(), "--layer-height", "1000"],
        vec!["check", t_sculta.to_str().unwrap(), "--layer-height", "0.0001"],
        vec!["check", t_sculta.to_str().unwrap(), "--nozzle", "1e-12"],
        vec!["check", t_sculta.to_str().unwrap(), "--nozzle", "100"],
    ] {
        let out = run_cli(&bad, None);
        assert_eq!(out.status.code(), Some(2), "expected exit 2 for {:?}", bad);
    }

    // 5. export --out without extension prints '<none>' cleanly and exits 1
    let noext = dir.join("noext");
    let exp_noext = run_cli(
        &["export", t_sculta.to_str().unwrap(), "--out", noext.to_str().unwrap()],
        None,
    );
    assert_eq!(exp_noext.status.code(), Some(1));
    let noext_err = String::from_utf8_lossy(&exp_noext.stderr);
    assert!(
        noext_err.contains("unsupported output format '<none>'"),
        "unexpected noext error: {noext_err}"
    );
}

#[test]
fn test_cli_bounds_endpoints_and_stdin_comment_name_sniffing() {
    let dir = TempDirGuard::new("cli_r3_regressions");
    let t_sculta = dir.join("t.sculta");
    std::fs::write(
        &t_sculta,
        "p = box(0.012, 0.030, 0.030, z0=0) | add(box(0.060, 0.060, 0.008, z0=0.028))",
    )
    .unwrap();
    let box_sculta = dir.join("box.sculta");
    std::fs::write(&box_sculta, "b = box(0.02, 0.02, 0.02, z0=0)").unwrap();

    // 1. --layer-height exact endpoints (0.005 and 1.2) across check, orient, and export --orient (no panic!)
    for lh in ["0.005", "1.2"] {
        let chk_box = run_cli(
            &["check", box_sculta.to_str().unwrap(), "--layer-height", lh, "--json"],
            None,
        );
        assert_eq!(
            chk_box.status.code(),
            Some(0),
            "check box --layer-height {lh} failed: {}",
            String::from_utf8_lossy(&chk_box.stderr)
        );

        let chk_t = run_cli(
            &["check", t_sculta.to_str().unwrap(), "--layer-height", lh, "--json"],
            None,
        );
        assert_eq!(
            chk_t.status.code(),
            Some(3),
            "check t --layer-height {lh} unexpected code: {}",
            String::from_utf8_lossy(&chk_t.stderr)
        );

        let ori = run_cli(
            &["orient", t_sculta.to_str().unwrap(), "--layer-height", lh, "--json"],
            None,
        );
        assert_eq!(
            ori.status.code(),
            Some(0),
            "orient --layer-height {lh} failed: {}",
            String::from_utf8_lossy(&ori.stderr)
        );
        let ori_json: Value = serde_json::from_slice(&ori.stdout).unwrap();
        assert_eq!(ori_json["rotated_from_input"], json!(true));

        let out_3mf = dir.join(&format!("orient_{lh}.3mf"));
        let exp = run_cli(
            &[
                "export",
                t_sculta.to_str().unwrap(),
                "--orient",
                "--layer-height",
                lh,
                "--out",
                out_3mf.to_str().unwrap(),
                "--json",
            ],
            None,
        );
        assert_eq!(
            exp.status.code(),
            Some(0),
            "export --orient --layer-height {lh} failed: {}",
            String::from_utf8_lossy(&exp.stderr)
        );
        assert!(!zip_entry_names(&std::fs::read(&out_3mf).unwrap()).is_empty());
    }

    // 2. --layer-height out-of-range returns exit 2 cleanly (never panics with 101)
    for bad_lh in ["0.0049", "1.21", "1.26", "1.5", "2.0", "1000"] {
        let chk = run_cli(
            &["check", box_sculta.to_str().unwrap(), "--layer-height", bad_lh],
            None,
        );
        assert_eq!(chk.status.code(), Some(2), "check --layer-height {bad_lh} should exit 2");
        let ori = run_cli(
            &["orient", t_sculta.to_str().unwrap(), "--layer-height", bad_lh],
            None,
        );
        assert_eq!(ori.status.code(), Some(2), "orient --layer-height {bad_lh} should exit 2");
    }

    // 3. --nozzle exact endpoints (0.05 and 5.0) across check and orient, plus out-of-range
    for nz in ["0.05", "5.0"] {
        let chk = run_cli(
            &["check", box_sculta.to_str().unwrap(), "--nozzle", nz, "--json"],
            None,
        );
        assert_eq!(
            chk.status.code(),
            Some(0),
            "check --nozzle {nz} failed: {}",
            String::from_utf8_lossy(&chk.stderr)
        );
        let ori = run_cli(
            &["orient", t_sculta.to_str().unwrap(), "--nozzle", nz, "--json"],
            None,
        );
        assert_eq!(
            ori.status.code(),
            Some(0),
            "orient --nozzle {nz} failed: {}",
            String::from_utf8_lossy(&ori.stderr)
        );
    }
    for bad_nz in ["0.049", "5.01", "100"] {
        let chk = run_cli(
            &["check", box_sculta.to_str().unwrap(), "--nozzle", bad_nz],
            None,
        );
        assert_eq!(chk.status.code(), Some(2), "check --nozzle {bad_nz} should exit 2");
    }

    // 4. Stdin .obj with Blender/CAD '#' comments containing '(' / '=' and 'o box(1)' object name
    let mut box_mm = make_box(20.0, 20.0, 20.0, 1);
    box_mm.translate(Vec3::new(0.0, 0.0, 10.0));
    let raw_obj = String::from_utf8(export_mesh_bytes(&box_mm, "obj").unwrap()).unwrap();
    let commented_obj = format!(
        "# Created by Blender (3.6.0)\n# units = mm | export (v2)\no box(1)\ng part=1\n{raw_obj}"
    );
    let obj_res = run_cli(
        &["check", "-", "--unit", "mm", "--json"],
        Some(commented_obj.as_bytes()),
    );
    assert_eq!(
        obj_res.status.code(),
        Some(0),
        "commented/named OBJ stdin failed: {}",
        String::from_utf8_lossy(&obj_res.stderr)
    );
    let obj_json: Value = serde_json::from_slice(&obj_res.stdout).unwrap();
    assert_eq!(obj_json["printable"], json!(true));

    // Open single-triangle OBJ with comment & 'o box(1)' must parse as OBJ (exit 3 watertight fail), not sculta-lang
    let open_obj = b"# Created by Blender (3.6.0)\n# units = mm\no box(1)\nv 0 0 0\nv 10 0 0\nv 0 10 0\nf 1 2 3\n";
    let open_obj_res = run_cli(&["check", "-", "--unit", "mm", "--json"], Some(open_obj));
    assert_eq!(
        open_obj_res.status.code(),
        Some(3),
        "open commented OBJ should fail DFM watertightness, stderr: {}",
        String::from_utf8_lossy(&open_obj_res.stderr)
    );
    let open_obj_json: Value = serde_json::from_slice(&open_obj_res.stdout).unwrap();
    assert_eq!(open_obj_json["checks"]["watertight"], json!("fail"));

    // 5. Valid Sculta-Pipe scripts starting with OBJ/STL-like tokens still evaluate in sculta-lang
    for script in [
        "v = box(0.02, 0.02, 0.02, z0=0)\nv",
        "o = box(0.02, 0.02, 0.02, z0=0)\no",
        "# v 0 0 0\nbox(0.02, 0.02, 0.02, z0=0)",
        "solid = box(0.02, 0.02, 0.02, z0=0)\nfacet = box(0.02, 0.02, 0.02, at=(0.03,0,0), z0=0)",
    ] {
        let res = run_cli(&["check", "-", "--json"], Some(script.as_bytes()));
        assert_eq!(
            res.status.code(),
            Some(0),
            "Sculta-Pipe stdin script failed:\n{script}\nstderr: {}",
            String::from_utf8_lossy(&res.stderr)
        );
    }

    // "solid facet = box(...)" must NOT be misclassified as ASCII STL
    let solid_facet = run_cli(
        &["check", "-", "--json"],
        Some(b"solid facet = box(0.02, 0.02, 0.02, z0=0)"),
    );
    assert_eq!(solid_facet.status.code(), Some(1));
    let sf_err = String::from_utf8_lossy(&solid_facet.stderr);
    assert!(
        sf_err.contains("sculta-lang evaluation error"),
        "expected sculta-lang error (not STL), got: {sf_err}"
    );
}

#[test]
fn test_cli_orient_overhang_cone_stl_recheck_passes() {
    let dir = TempDirGuard::new("cli_orient_cone_stl");
    let cone_sculta = dir.join("overhang_cone.sculta");
    std::fs::write(&cone_sculta, "part = cone(0.010, 0.040, 0.020, z0=0)\n").unwrap();

    let cone_stl = dir.join("cone_orient.stl");
    let ori = run_cli(
        &[
            "orient",
            cone_sculta.to_str().unwrap(),
            "--out",
            cone_stl.to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(
        ori.status.code(),
        Some(0),
        "orient overhang_cone failed: {}",
        String::from_utf8_lossy(&ori.stderr)
    );
    let ori_json: Value = serde_json::from_slice(&ori.stdout).unwrap();
    assert_eq!(ori_json["rotated_from_input"], json!(true));
    assert!(cone_stl.is_file());

    let chk = run_cli(
        &[
            "check",
            cone_stl.to_str().unwrap(),
            "--unit",
            "mm",
            "--printer",
            "bambu_x1c",
            "--json",
        ],
        None,
    );
    assert_eq!(
        chk.status.code(),
        Some(0),
        "check cone_orient.stl failed: stdout={}, stderr={}",
        String::from_utf8_lossy(&chk.stdout),
        String::from_utf8_lossy(&chk.stderr)
    );
    let chk_json: Value = serde_json::from_slice(&chk.stdout).unwrap();
    assert_eq!(chk_json["printable"], json!(true));
    assert_eq!(chk_json["checks"]["wall_thickness"], json!("pass"));
    assert_eq!(chk_json["issues"], json!([]));
}

#[test]
fn test_tier5_adversarial_remediation_regressions() {
    let dir = TempDirGuard::new("cli_tier5_remediation");

    fn build_glb(json_str: &str, bin: &[u8]) -> Vec<u8> {
        let mut json_bytes = json_str.as_bytes().to_vec();
        while !json_bytes.len().is_multiple_of(4) {
            json_bytes.push(b' ');
        }
        let mut bin_bytes = bin.to_vec();
        while !bin_bytes.len().is_multiple_of(4) {
            bin_bytes.push(0);
        }
        let total_len = 12 + 8 + json_bytes.len() + 8 + bin_bytes.len();
        let mut out = Vec::with_capacity(total_len);
        out.extend_from_slice(b"glTF");
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(&(total_len as u32).to_le_bytes());
        out.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
        out.extend_from_slice(&json_bytes);
        out.extend_from_slice(&(bin_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&0x004E_4942u32.to_le_bytes());
        out.extend_from_slice(&bin_bytes);
        out
    }

    // 1. Finding 2: 2-pillar + 10 mm cantilever must fail bridges (rc=3)
    let canti_script = b"\
p = box(0.010, 0.020, 0.020, at=(0.005, 0.010, 0.010))
  | add(box(0.010, 0.010, 0.020, at=(0.025, 0.010, 0.010)))
  | add(box(0.040, 0.020, 0.005, at=(0.020, 0.010, 0.0225)))
";
    let canti_res = run_cli(
        &["check", "-", "--printer", "bambu_x1c", "--material", "PLA", "--json"],
        Some(canti_script),
    );
    assert_eq!(canti_res.status.code(), Some(3));
    let canti_json: Value = serde_json::from_slice(&canti_res.stdout).unwrap();
    assert_eq!(canti_json["printable"], json!(false));
    assert_eq!(canti_json["checks"]["bridges"], json!("fail"));
    assert!(canti_json["stats"]["unsupported_ceiling_count"].as_u64().unwrap() > 0);

    // 2. Finding 3: Crafted overflow_offset.glb & overflow_count.glb -> CLI rc=1 (no panic) & MCP isError=true
    let bin = vec![0u8; 36];
    let off_glb = dir.join("overflow_offset.glb");
    std::fs::write(
        &off_glb,
        build_glb(
            r#"{
                "asset":{"version":"2.0"},
                "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
                "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","byteOffset":18446744073709551610}],
                "bufferViews":[{"buffer":0,"byteOffset":10,"byteLength":36}]
            }"#,
            &bin,
        ),
    )
    .unwrap();

    let cnt_glb = dir.join("overflow_count.glb");
    std::fs::write(
        &cnt_glb,
        build_glb(
            r#"{
                "asset":{"version":"2.0"},
                "meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
                "accessors":[
                    {"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},
                    {"bufferView":0,"componentType":5125,"count":4611686018427387904,"type":"SCALAR"}
                ],
                "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36}]
            }"#,
            &bin,
        ),
    )
    .unwrap();

    for p in [&off_glb, &cnt_glb] {
        let out = run_cli(&["check", p.to_str().unwrap(), "--json"], None);
        assert_eq!(out.status.code(), Some(1), "expected rc=1 for {:?}", p);
        assert!(!String::from_utf8_lossy(&out.stderr).to_lowercase().contains("panicked"));
    }

    let mut child = Command::new(bin_path())
        .arg("--mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn sculta-print --mcp");
    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    for (id, path) in [(1, &off_glb), (2, &cnt_glb)] {
        let req = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": {
                "name": "print_check",
                "arguments": { "input": path.to_str().unwrap() }
            }
        });
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        let resp: Value = serde_json::from_str(line.trim()).unwrap();
        assert_eq!(resp["id"], id);
        assert_eq!(resp["result"]["isError"], true);
    }
    writeln!(stdin, r#"{{"jsonrpc":"2.0","id":3,"method":"ping"}}"#).unwrap();
    stdin.flush().unwrap();
    let mut ping_line = String::new();
    reader.read_line(&mut ping_line).unwrap();
    let ping_resp: Value = serde_json::from_str(ping_line.trim()).unwrap();
    assert_eq!(ping_resp["id"], 3);
    assert!(ping_resp["result"].is_object());
    drop(stdin);
    assert!(child.wait().unwrap().success());

    // 3. Finding 4: Unit-scaling overflow -> rc=1, and .3mf export rejects 1e308 & collinear zero-area -> rc=1
    let max_obj = dir.join("max_f64.obj");
    std::fs::write(&max_obj, "v 0 0 0\nv 1e308 0 0\nv 0 1e308 0\nf 1 2 3\n").unwrap();
    let max_chk = run_cli(&["check", max_obj.to_str().unwrap(), "--unit", "m", "--json"], None);
    assert_eq!(max_chk.status.code(), Some(1));
    let max_3mf = run_cli(
        &[
            "export",
            max_obj.to_str().unwrap(),
            "--out",
            dir.join("max.3mf").to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(max_3mf.status.code(), Some(1));

    let col_obj = dir.join("collinear.obj");
    std::fs::write(&col_obj, "v 0 0 0\nv 10 0 0\nv 20 0 0\nf 1 2 3\n").unwrap();
    let col_3mf = run_cli(
        &[
            "export",
            col_obj.to_str().unwrap(),
            "--out",
            dir.join("col.3mf").to_str().unwrap(),
            "--json",
        ],
        None,
    );
    assert_eq!(col_3mf.status.code(), Some(1));

    // 4. Finding 5: 3-sided sharp needle fails wall_thickness (rc=3), broad 3-sided frustum passes (rc=0)
    let needle_chk = run_cli(
        &["check", "-", "--printer", "bambu_x1c", "--material", "PLA", "--json"],
        Some(b"p = cone(0.005, 0.0001, 0.040, segs=3, z0=0)\n"),
    );
    assert_eq!(needle_chk.status.code(), Some(3));
    let needle_json: Value = serde_json::from_slice(&needle_chk.stdout).unwrap();
    assert_eq!(needle_json["checks"]["wall_thickness"], json!("fail"));

    let broad_chk = run_cli(
        &["check", "-", "--printer", "bambu_x1c", "--material", "PLA", "--json"],
        Some(b"p = cone(0.020, 0.005, 0.020, segs=3, z0=0)\n"),
    );
    assert_eq!(broad_chk.status.code(), Some(0));
    let broad_json: Value = serde_json::from_slice(&broad_chk.stdout).unwrap();
    assert_eq!(broad_json["checks"]["wall_thickness"], json!("pass"));

    // 5. Finding 7: Uppercase SOLID ASCII STL & OBJ with inline '#' comments containing '(' / '='
    let upper_stl = b"\
SOLID cube
  FACET normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 20 20 0
      vertex 20 0 0
    endloop
  endfacet
ENDSOLID cube
";
    let upper_res = run_cli(&["check", "-", "--unit", "mm", "--json"], Some(upper_stl));
    assert_eq!(upper_res.status.code(), Some(3));
    let upper_json: Value = serde_json::from_slice(&upper_res.stdout).unwrap();
    assert_eq!(upper_json["checks"]["watertight"], json!("fail"));

    let comment_obj = b"v 0 0 0 # pt (0,0,0)\nv 20 0 0 # x=20\nv 0 20 0 # y=20\nf 1 2 3\n";
    let cobj_res = run_cli(&["check", "-", "--unit", "mm", "--json"], Some(comment_obj));
    assert_eq!(cobj_res.status.code(), Some(3));
    let cobj_json: Value = serde_json::from_slice(&cobj_res.stdout).unwrap();
    assert_eq!(cobj_json["checks"]["watertight"], json!("fail"));
}

fn export_fixture(script: &str, ext: &str, flags: &[&str]) -> (Value, Vec<u8>) {
    let dir = TempDirGuard::new("print_export");
    let path = dir.join(&format!("model.{ext}"));
    let mut args = vec![
        "export",
        "-",
        "--json",
        "--out",
        path.to_str().expect("UTF-8 fixture path"),
    ];
    args.extend_from_slice(flags);
    let out = run_cli(&args, Some(script.as_bytes()));
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    (
        serde_json::from_slice(&out.stdout).expect("CLI export summary"),
        std::fs::read(path).expect("exported model"),
    )
}

#[test]
fn print_instances_survive_check_orientation_and_export() {
    let pins = "_pin=box(2,2,2)\ninst(_pin,at=[(20,0,0),(40,0,0)],name=\"pin\")";
    let assembly = format!("body=box(10,10,10)\n{pins}");
    let check = run_cli(
        &["check", "-", "--unit", "mm", "--json"],
        Some(assembly.as_bytes()),
    );
    let report: Value = serde_json::from_slice(&check.stdout).unwrap();
    assert_eq!(report["stats"]["size_mm"], json!([46.0, 10.0, 10.0]));
    for (script, count) in [(assembly.as_str(), 3), (pins, 2)] {
        let (summary, bytes) =
            export_fixture(script, "obj", &["--unit", "mm", "--scale", "2", "--orient"]);
        assert_eq!(summary["parts"], count);
        let mesh = sculta_core::import::import_mesh_bytes_with_opts(&bytes, "obj", None).unwrap();
        let mut dims = mesh.aabb().size().to_array();
        dims.sort_by(f64::total_cmp);
        assert!((dims[2] - if count == 3 { 92.0 } else { 44.0 }).abs() < 1e-5);
    }
}

#[test]
fn print_auto_units_follow_the_script_and_glb_format() {
    for (unit, width_mm) in [
        ("mm", 10.0),
        ("cm", 100.0),
        ("in", 254.0),
        ("ft", 3048.0),
        ("um", 0.01),
    ] {
        let src = format!("units(\"{unit}\")\np=box(10,1,1)");
        let (summary, bytes) = export_fixture(&src, "stl", &[]);
        assert_eq!(summary["unit"]["source_unit"], unit);
        let mesh = sculta_core::import::import_mesh_bytes_with_opts(&bytes, "stl", None).unwrap();
        assert!((mesh.aabb().size().x - width_mm).abs() < 1e-5);
    }
    let (overridden, _) = export_fixture(
        "units(\"cm\")\np=box(10,1,1)",
        "stl",
        &["--unit", "mm", "--scale", "2"],
    );
    assert_eq!(overridden["size_mm"], json!([20.0, 2.0, 2.0]));
    let glb = export_mesh_bytes(&make_box(3.0, 0.1, 0.1, 1), "glb").unwrap();
    let check = run_cli(&["check", "-", "--json"], Some(&glb));
    let report: Value = serde_json::from_slice(&check.stdout).unwrap();
    assert_eq!(report["stats"]["size_mm"][0], 3000.0);
    assert_eq!(report["checks"]["build_volume"], "fail");
}

#[test]
fn print_glb_uses_metres_for_vertices_and_placements() {
    for (script, width_m) in [
        ("p=box(0.01,0.01,0.01)", 0.01),
        (
            "a=box(0.01,0.01,0.01)\nb=box(0.01,0.01,0.01,at=(0.03,0,0))",
            0.04,
        ),
    ] {
        let (_, bytes) = export_fixture(script, "glb", &[]);
        let mesh = sculta_core::import::read_glb_bytes(&bytes).unwrap();
        assert!((mesh.aabb().size().x - width_m).abs() < 1e-7);
    }
}

#[test]
fn print_step_keeps_cavities_and_disjoint_solids() {
    for (script, plain, hollow) in [
        ("p=box(4,4,4) | cut(box(2,2,2))", 0, 1),
        ("p=box(1,1,1) | array(2,(3,0,0))", 2, 0),
    ] {
        let (_, bytes) = export_fixture(script, "step", &["--unit", "mm"]);
        let step = String::from_utf8(bytes).unwrap();
        assert!(step.contains("SI_UNIT(.MILLI.,.METRE.)"));
        assert_eq!(step.matches("=CLOSED_SHELL(").count(), plain + 2 * hollow);
        assert_eq!(step.matches("=MANIFOLD_SOLID_BREP(").count(), plain);
        assert_eq!(step.matches("=BREP_WITH_VOIDS(").count(), hollow);
        assert_eq!(step.matches("=ORIENTED_CLOSED_SHELL(").count(), hollow);
    }
}

#[test]
fn test_compact_json_detail_modes_and_output_unit() {
    let sphere_src = b"units(\"mm\")\ns = sphere(20, segs=64, z0=0)\n";
    let compact = run_cli(&["check", "-", "--json"], Some(sphere_src));
    assert_eq!(compact.status.code(), Some(3));
    let compact_json: Value = serde_json::from_slice(&compact.stdout).unwrap();
    assert!(compact_json.get("face_severities").is_none());
    let issues = compact_json["issues"].as_array().unwrap();
    assert!(!issues.is_empty());
    for iss in issues {
        assert!(
            iss.get("affected_faces").is_none(),
            "compact CLI JSON must omit affected_faces: {iss}"
        );
    }

    let full = run_cli(&["check", "-", "--json", "--include-faces"], Some(sphere_src));
    assert_eq!(full.status.code(), Some(3));
    let full_json: Value = serde_json::from_slice(&full.stdout).unwrap();
    assert!(full_json["face_severities"].as_array().unwrap().len() > 100);
    assert!(compact.stdout.len() * 4 < full.stdout.len());

    let summary = run_cli(&["check", "-", "--json", "--detail", "summary"], Some(sphere_src));
    assert_eq!(summary.status.code(), Some(3));
    let summary_json: Value = serde_json::from_slice(&summary.stdout).unwrap();
    assert_eq!(summary_json["printable"], json!(false));
    assert!(summary_json["issue_count"].as_u64().unwrap() >= 1);
    assert!(summary_json.get("issues").is_none());
    assert!(summary.stdout.len() < compact.stdout.len());

    let bad_detail = run_cli(&["check", "-", "--json", "--detail", "verbose"], Some(sphere_src));
    assert_eq!(bad_detail.status.code(), Some(2));

    let (glb_sum, _) = export_fixture("units(\"mm\")\np = box(40, 20, 10, z0=0)\n", "glb", &[]);
    assert_eq!(glb_sum["output_unit"], json!("m"));
    let (tm_sum, _) = export_fixture("units(\"mm\")\np = box(40, 20, 10, z0=0)\n", "3mf", &[]);
    assert_eq!(tm_sum["output_unit"], json!("mm"));
}

/// A closed, outward-facing tetrahedron for `load()` tests.
const TET_OBJ: &str = "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 0 0 10\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";

/// Send `calls` (tool name, arguments) to `sculta-print --mcp <extra>` and return each result.
fn run_mcp_calls(extra: &[&str], calls: &[(&str, Value)]) -> Vec<(bool, String)> {
    let mut child = Command::new(bin_path())
        .arg("--mcp")
        .args(extra)
        .env_remove("SCULTA_MCP_ROOT")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn sculta-print --mcp");
    {
        let mut stdin = child.stdin.take().expect("child stdin");
        for (i, (name, args)) in calls.iter().enumerate() {
            let req = json!({
                "jsonrpc": "2.0", "id": i + 1, "method": "tools/call",
                "params": { "name": name, "arguments": args }
            });
            writeln!(stdin, "{req}").expect("write MCP request");
        }
    }
    let out = child
        .wait_with_output()
        .expect("wait for sculta-print --mcp");
    assert_eq!(
        out.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .map(|l| {
            let v: Value = serde_json::from_str(l).expect("MCP response is JSON");
            let r = &v["result"];
            (
                r["isError"].as_bool().expect("isError flag"),
                r["content"][0]["text"]
                    .as_str()
                    .expect("text content")
                    .to_string(),
            )
        })
        .collect()
}

#[test]
fn test_mcp_root_limits_reads_writes_and_load() {
    let tmp = TempDirGuard::new("print_mcp_root");
    let root = tmp.join("root");
    let outside = tmp.join("outside");
    std::fs::create_dir_all(&root).unwrap();
    std::fs::create_dir_all(&outside).unwrap();
    std::fs::write(root.join("tet.obj"), TET_OBJ).unwrap();
    std::fs::write(outside.join("tet.obj"), TET_OBJ).unwrap();
    let p = |d: &PathBuf, f: &str| d.join(f).to_str().unwrap().to_string();
    let script = "p = box(20, 20, 10, z0=0)";
    let load_outside = format!("p = load(\"{}\")", p(&outside, "tet.obj"));
    let load_inside = format!("p = load(\"{}\")", p(&root, "tet.obj"));

    let calls = vec![
        // 1. Output outside the root.
        (
            "print_export",
            json!({ "input": script, "out": p(&outside, "a.stl") }),
        ),
        // 2. One output inside, one outside: refused whole, nothing written.
        (
            "print_prep",
            json!({ "input": script, "out": p(&root, "b.stl"), "heatmap_out": p(&outside, "b.png") }),
        ),
        (
            "print_check",
            json!({ "input": script, "heatmap_out": p(&outside, "c.png") }),
        ),
        // 3. Input file outside the root.
        (
            "print_export",
            json!({ "input": p(&outside, "tet.obj"), "out": p(&root, "d.stl") }),
        ),
        // 4. load() of a file outside the root.
        (
            "print_export",
            json!({ "input": load_outside, "out": p(&root, "e.stl") }),
        ),
        // 5. '..' that climbs out of the root.
        (
            "print_export",
            json!({ "input": script, "out": p(&root, "../outside/f.stl") }),
        ),
        // 6. Everything inside the root still works, load() included.
        (
            "print_export",
            json!({ "input": load_inside, "out": p(&root, "g.stl") }),
        ),
        (
            "print_prep",
            json!({ "input": p(&root, "tet.obj"), "out": p(&root, "h.3mf"), "heatmap_out": p(&root, "h.png") }),
        ),
    ];
    let res = run_mcp_calls(&["--root", root.to_str().unwrap()], &calls);
    assert_eq!(res.len(), calls.len());
    for (i, (is_err, text)) in res[..6].iter().enumerate() {
        assert!(is_err, "call {} should be refused: {text}", i + 1);
        assert!(
            text.contains("outside the allowed --root"),
            "call {}: {text}",
            i + 1
        );
    }
    assert!(res[3].1.contains("input path"), "{}", res[3].1);
    for (i, (is_err, text)) in res[6..].iter().enumerate() {
        assert!(!is_err, "call {} should succeed: {text}", i + 7);
    }
    let mut outside_files: Vec<_> = std::fs::read_dir(&outside)
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    outside_files.sort();
    assert_eq!(
        outside_files,
        vec!["tet.obj"],
        "nothing may be written outside the root"
    );
    assert!(
        !root.join("b.stl").exists(),
        "a refused call must write nothing"
    );
    for f in ["g.stl", "h.3mf", "h.png"] {
        assert!(
            root.join(f).is_file(),
            "{f} should be written inside the root"
        );
    }

    // Symlinks inside the root that point out of it, dangling ones included.
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&outside, root.join("escape")).unwrap();
        std::os::unix::fs::symlink(outside.join("missing.stl"), root.join("dangling.stl")).unwrap();
        let calls = vec![
            (
                "print_export",
                json!({ "input": script, "out": p(&root, "escape/i.stl") }),
            ),
            (
                "print_export",
                json!({ "input": script, "out": p(&root, "dangling.stl") }),
            ),
        ];
        let res = run_mcp_calls(&["--root", root.to_str().unwrap()], &calls);
        for (is_err, text) in &res {
            assert!(
                *is_err && text.contains("outside the allowed --root"),
                "{text}"
            );
        }
        assert!(!outside.join("i.stl").exists() && !outside.join("missing.stl").exists());
    }

    // Without a root the server keeps its unrestricted behaviour.
    let res = run_mcp_calls(
        &[],
        &[(
            "print_export",
            json!({ "input": script, "out": p(&outside, "j.stl") }),
        )],
    );
    assert!(!res[0].0, "{}", res[0].1);
    assert!(outside.join("j.stl").is_file());

    // A mistyped flag must fail instead of starting an unrestricted server.
    let typo = run_cli(&["--mcp", "--roots", root.to_str().unwrap()], None);
    assert_eq!(typo.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&typo.stderr).contains("--root"));
}

#[test]
fn test_check_clearance_exemptions_cli_and_mcp() {
    let tmp = TempDirGuard::new("print_clearance_exempt");
    std::fs::create_dir_all(&tmp.path).unwrap();
    // Two 10 mm cubes 0.4 mm apart: inside a 0.30-0.60 mm glue band, under a 0.75 mm rule.
    let script = tmp.join("pad.sculta");
    std::fs::write(
        &script,
        "pad = box(0.010, 0.010, 0.010, at=(-0.0052, 0.05, 0), z0=0)\n\
         bone = box(0.010, 0.010, 0.010, at=(0.0052, 0.05, 0), z0=0)",
    )
    .unwrap();
    let ex_ok = tmp.join("ex_ok.json");
    std::fs::write(
        &ex_ok,
        r#"[{"part_a":"bone","part_b":"pad","min_mm":0.30,"max_mm":0.60}]"#,
    )
    .unwrap();
    let ex_bad = tmp.join("ex_bad.json");
    std::fs::write(
        &ex_bad,
        r#"[{"part_a":"bone","part_b":"pad","min_mm":0.60,"max_mm":0.30}]"#,
    )
    .unwrap();
    let s = script.to_str().unwrap();

    let plain = run_cli(&["check", s, "--unit", "m", "--min-clearance", "0.75", "--json"], None);
    let v: Value = serde_json::from_slice(&plain.stdout).expect("check --json output");
    assert_eq!(v["checks"]["clearance"], "warn", "{v}");

    // --clearance-only judges the same gap but reports every other check as skipped.
    let only = run_cli(&["check", s, "--unit", "m", "--min-clearance", "0.75", "--clearance-only", "--json"], None);
    let v: Value = serde_json::from_slice(&only.stdout).expect("check --json output");
    assert_eq!(v["checks"]["clearance"], "warn", "{v}");
    assert_eq!(v["checks"]["watertight"], "skipped", "{v}");
    assert_eq!(v["checks"]["bed_adhesion"], "skipped", "{v}");

    // 0.4 mm is over half of 0.75, so it only warns; --strict-clearance makes it fail.
    let strict = run_cli(&["check", s, "--unit", "m", "--min-clearance", "0.75", "--strict-clearance", "--json"], None);
    let v: Value = serde_json::from_slice(&strict.stdout).expect("check --json output");
    assert_eq!(v["checks"]["clearance"], "fail", "{v}");

    let exempt = run_cli(
        &["check", s, "--unit", "m", "--min-clearance", "0.75", "--clearance-exemptions", ex_ok.to_str().unwrap(), "--json"],
        None,
    );
    let v: Value = serde_json::from_slice(&exempt.stdout).expect("check --json output");
    assert_eq!(v["checks"]["clearance"], "pass", "{v}");
    let pairs = v["stats"]["exempt_clearance_pairs"].as_array().expect("exempt pairs listed");
    assert_eq!(pairs.len(), 1);
    assert!((pairs[0]["distance_mm"].as_f64().unwrap() - 0.4).abs() < 1e-3);

    let bad = run_cli(
        &["check", s, "--unit", "m", "--clearance-exemptions", ex_bad.to_str().unwrap()],
        None,
    );
    assert_eq!(bad.status.code(), Some(2), "{}", String::from_utf8_lossy(&bad.stderr));

    let root = tmp.path.to_str().unwrap();
    let res = run_mcp_calls(
        &["--root", root],
        &[
            (
                "print_check",
                json!({"input": s, "unit": "m", "min_clearance_mm": 0.75,
                       "clearance_exemptions": [{"part_a": "pad", "part_b": "bone", "min_mm": 0.30, "max_mm": 0.60}]}),
            ),
            (
                "print_check",
                json!({"input": s, "unit": "m", "min_clearance_mm": 0.75,
                       "clearance_exemptions": [{"part_a": "pad", "part_b": "bone", "min_mm": 0.60, "max_mm": 0.30}]}),
            ),
        ],
    );
    assert!(!res[0].0, "{}", res[0].1);
    let v: Value = serde_json::from_str(&res[0].1).unwrap();
    assert_eq!(v["checks"]["clearance"], "pass", "{v}");
    assert_eq!(v["stats"]["exempt_clearance_pairs"].as_array().unwrap().len(), 1);
    assert!(res[1].0, "inverted band must be rejected: {}", res[1].1);

    // Region points are in scene mm even when the input is in metres: the pad's facing side is
    // centred at (-0.2, 50, 5) mm; a 12 mm radius covers every triangle of this coarse cube. The same
    // point written in metres selects no faces and must fail.
    let region_call = |point: [f64; 3]| {
        json!({"input": s, "unit": "m", "min_clearance_mm": 0.75,
               "clearance_exemptions": [{"part_a": "pad", "part_b": "bone", "min_mm": 0.30, "max_mm": 0.60,
                                         "region": {"points": [point], "radius_mm": 12.0}}]})
    };
    let res = run_mcp_calls(
        &["--root", root],
        &[
            ("print_check", region_call([-0.2, 50.0, 5.0])),
            ("print_check", region_call([-0.0002, 0.05, 0.005])),
        ],
    );
    assert!(!res[0].0, "{}", res[0].1);
    let v: Value = serde_json::from_str(&res[0].1).unwrap();
    assert_eq!(v["checks"]["clearance"], "pass", "{v}");
    assert!((v["stats"]["exempt_clearance_pairs"][0]["distance_mm"].as_f64().unwrap() - 0.4).abs() < 1e-3);
    let v: Value = serde_json::from_str(&res[1].1).unwrap();
    assert_eq!(v["checks"]["clearance"], "fail", "{v}");
    assert!(v.to_string().contains("selects no faces"), "{v}");
}

#[test]
fn test_max_faces_cli_script_and_mcp() {
    let tmp = TempDirGuard::new("print_max_faces");
    std::fs::create_dir_all(&tmp.path).unwrap();
    let stl = tmp.join("cube.stl");
    let mut cube = make_box(20.0, 20.0, 20.0, 1);
    cube.translate(Vec3::new(0.0, 0.0, 10.0));
    std::fs::write(&stl, export_mesh_bytes(&cube, "stl").unwrap()).unwrap();
    let s = stl.to_str().unwrap();
    let script = tmp.join("load.sculta");
    std::fs::write(&script, format!("part = load(\"{s}\")")).unwrap();
    let sc = script.to_str().unwrap();

    // Default caps load the cube; a 10-face cap names the real count, the limit and the flag.
    assert_eq!(run_cli(&["check", s, "--unit", "mm", "--json"], None).status.code(), Some(0));
    let capped = run_cli(&["check", s, "--unit", "mm", "--max-faces", "10"], None);
    assert_ne!(capped.status.code(), Some(0));
    let err = String::from_utf8_lossy(&capped.stderr);
    assert!(err.contains("12 triangles") && err.contains("limit of 10") && err.contains("--max-faces"), "{err}");
    // The same cap applies to load() inside a .sculta script; 0 lifts it.
    assert_ne!(run_cli(&["check", sc, "--unit", "mm", "--max-faces", "10"], None).status.code(), Some(0));
    assert_eq!(run_cli(&["check", sc, "--unit", "mm", "--max-faces", "0", "--json"], None).status.code(), Some(0));
    assert_eq!(run_cli(&["check", s, "--max-faces", "lots"], None).status.code(), Some(2));

    // MCP: the cap is a server start flag, not a per-call argument.
    let call = || ("print_check", json!({"input": s, "unit": "mm"}));
    assert!(run_mcp_calls(&["--max-faces", "10"], &[call()])[0].0, "capped server must refuse");
    assert!(!run_mcp_calls(&["--max-faces", "0"], &[call()])[0].0, "uncapped server must load");
}

#[test]
fn test_mass_cli_and_mcp_report_parts_total_and_density_overrides() {
    let dir = TempDirGuard::new("mass");
    let path = dir.join("two.sculta");
    // Two 40 x 40 x 10 mm boxes (16 cm3 each) side by side, written in metres.
    std::fs::write(
        &path,
        "a = box(0.04, 0.04, 0.01, at=(-0.03, 0, 0), z0=0)\nb = box(0.04, 0.04, 0.01, at=(0.03, 0, 0), z0=0)",
    )
    .unwrap();
    let p = path.to_str().unwrap();
    let out = run_cli(&["mass", p, "--density", "1.0", "--part-density", "b=2.0", "--json"], None);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    let parts = v["parts"].as_array().unwrap();
    assert_eq!(parts.len(), 2);
    let by = |n: &str| parts.iter().find(|x| x["name"] == n).unwrap();
    assert!((by("a")["mass_g"].as_f64().unwrap() - 16.0).abs() < 1e-6, "{v}");
    assert!((by("b")["mass_g"].as_f64().unwrap() - 32.0).abs() < 1e-6, "{v}");
    assert!((by("a")["volume_cm3"].as_f64().unwrap() - 16.0).abs() < 1e-6);
    // Assembly centre of mass is mass-weighted toward the denser box at x = +30 mm.
    let total = &v["total"];
    assert!((total["mass_g"].as_f64().unwrap() - 48.0).abs() < 1e-6);
    let cx = total["com_mm"][0].as_f64().unwrap();
    assert!((cx - (16.0 * -30.0 + 32.0 * 30.0) / 48.0).abs() < 1e-6, "{cx}");
    // A part density naming no part is flagged, a bad density is a usage error.
    let out = run_cli(&["mass", p, "--part-density", "ghost=1.0", "--json"], None);
    assert!(String::from_utf8_lossy(&out.stdout).contains("ghost"));
    let bad = run_cli(&["mass", p, "--density", "-1"], None);
    assert!(!bad.status.success());
    // Same numbers through MCP.
    let r = run_mcp_calls(&[], &[("print_mass", json!({"input": p, "density_g_cm3": 1.0, "part_density": {"b": 2.0}}))]);
    assert!(!r[0].0, "{}", r[0].1);
    let m: Value = serde_json::from_str(&r[0].1).unwrap();
    assert!((m["total"]["mass_g"].as_f64().unwrap() - 48.0).abs() < 1e-6, "{m}");
    let bad = run_mcp_calls(&[], &[("print_mass", json!({"input": p, "part_density": {"b": "heavy"}}))]);
    assert!(bad[0].0);
}

#[test]
fn test_sweep_cli_and_mcp_find_the_collision_angle_and_exit_nonzero() {
    let dir = TempDirGuard::new("sweep");
    let scene = dir.join("arm.sculta");
    // Metres: a 100 mm arm hinged at x = 0 and a wall whose near face is at y = 28 mm.
    std::fs::write(
        &scene,
        "base = box(0.01, 0.01, 0.01, at=(-0.01, 0, 0), z0=-0.005)\n\
         arm = box(0.1, 0.006, 0.006, at=(0.05, 0, 0), z0=-0.003)\n\
         wall = box(0.2, 0.004, 0.02, at=(0.05, 0.03, 0), z0=-0.01)",
    )
    .unwrap();
    let joints = dir.join("joints.json");
    let tree = r#"{"joints":[{"name":"shoulder","type":"revolute","parent":"base","child":"arm","origin":[0,0,0],"axis":[0,0,1],"lower":-90,"upper":90}]}"#;
    std::fs::write(&joints, tree).unwrap();
    let (s, j) = (scene.to_str().unwrap(), joints.to_str().unwrap());
    let out = run_cli(&["sweep", s, "--joints", j, "--ignore", "base:arm", "--json"], None);
    assert_eq!(out.status.code(), Some(3), "a collision exits 3 like a failed check: {}", String::from_utf8_lossy(&out.stderr));
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["collision_free"], false);
    let hit = v["sweeps"][0]["violations"].as_array().unwrap().iter().find(|p| p["other"] == "wall").expect("wall hit");
    let onset = hit["first_violation_above"].as_f64().unwrap();
    assert!((onset - 14.5).abs() < 0.5, "onset {onset}");
    // Limiting the range below the onset is clear and exits 0.
    let narrow = tree.replace("\"upper\":90", "\"upper\":10");
    std::fs::write(&joints, narrow).unwrap();
    let ok = run_cli(&["sweep", s, "--joints", j, "--ignore", "base:arm"], None);
    assert_eq!(ok.status.code(), Some(0), "{}", String::from_utf8_lossy(&ok.stdout));
    assert!(String::from_utf8_lossy(&ok.stdout).contains("CLEAR"));
    // Typos and unknown joints are usage errors, not silent passes.
    std::fs::write(&joints, tree.replace("\"axis\"", "\"axes\"")).unwrap();
    assert!(!run_cli(&["sweep", s, "--joints", j], None).status.success());
    std::fs::write(&joints, tree).unwrap();
    assert!(!run_cli(&["sweep", s, "--joints", j, "--joint", "ghost"], None).status.success());
    // Same through MCP.
    let r = run_mcp_calls(&[], &[("print_sweep", json!({"input": s, "joints": serde_json::from_str::<Value>(tree).unwrap(), "ignore_pairs": [["base", "arm"]]}))]);
    assert!(!r[0].0, "{}", r[0].1);
    let m: Value = serde_json::from_str(&r[0].1).unwrap();
    assert_eq!(m["collision_free"], false);
    let bad = run_mcp_calls(&[], &[("print_sweep", json!({"input": s, "joints": {"joints": [], "extra": 1}}))]);
    assert!(bad[0].0);
}

#[test]
fn test_robot_export_cli_and_mcp_write_model_and_meshes_inside_roots() {
    let dir = TempDirGuard::new("robot");
    let scene = dir.join("arm.sculta");
    std::fs::write(
        &scene,
        "base = box(0.02, 0.02, 0.02, at=(-0.01, 0, 0), z0=-0.01)\n\
         upper = box(0.1, 0.01, 0.01, at=(0.05, 0, 0), z0=-0.005)",
    )
    .unwrap();
    let joints = dir.join("joints.json");
    std::fs::write(&joints, r#"{"joints":[{"name":"shoulder","type":"revolute","parent":"base","child":"upper","origin":[0,0,0],"axis":[0,0,1],"lower":-30,"upper":90}]}"#).unwrap();
    let (s, j) = (scene.to_str().unwrap(), joints.to_str().unwrap());
    let out = dir.join("out");
    let o = out.to_str().unwrap();
    let r = run_cli(&["robot", s, "--joints", j, "--out-dir", o, "--name", "arm", "--density", "1.0"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let urdf = std::fs::read_to_string(out.join("arm.urdf")).unwrap();
    assert!(urdf.contains("<mass value=\"0.01\"/>"), "{urdf}");
    assert!(out.join("meshes/upper.stl").exists() && out.join("meshes/base.stl").exists());
    let r = run_cli(&["robot", s, "--joints", j, "--out-dir", o, "--name", "arm2", "--format", "mjcf"], None);
    assert!(r.status.success());
    assert!(std::fs::read_to_string(out.join("arm2.xml")).unwrap().contains("<mujoco model=\"arm2\">"));
    assert!(!run_cli(&["robot", s, "--joints", j, "--out-dir", o, "--name", "../x"], None).status.success());
    // MCP writes only inside its roots.
    let tree: Value = serde_json::from_str(&std::fs::read_to_string(&joints).unwrap()).unwrap();
    let root = dir.path.to_str().unwrap().to_string();
    let inside = dir.join("mcp_out");
    let ok = run_mcp_calls(&["--root", &root], &[("print_robot", json!({"input": s, "joints": tree, "out_dir": inside.to_str().unwrap(), "name": "m"}))]);
    assert!(!ok[0].0, "{}", ok[0].1);
    assert!(inside.join("m.urdf").exists());
    let outside = std::env::temp_dir().join("sculta_robot_outside_root");
    let bad = run_mcp_calls(&["--root", &root], &[("print_robot", json!({"input": s, "joints": tree, "out_dir": outside.to_str().unwrap()}))]);
    assert!(bad[0].0, "{}", bad[0].1);
    assert!(!outside.exists());
}

#[test]
fn test_route_cli_and_mcp_cut_a_channel_and_refuse_a_tight_bend() {
    let dir = TempDirGuard::new("route");
    let part = dir.join("finger.sculta");
    std::fs::write(&part, "finger = box(40, 20, 20, at=(0, 0, 0), z0=-10)").unwrap();
    let routes = dir.join("routes.json");
    std::fs::write(&routes, r#"[{"name":"flexor","points":[[-30,0,0],[0,4,0],[30,0,0]],"radius":1.5,"min_bend_radius":6}]"#).unwrap();
    let out = dir.join("cut.stl");
    let (p, r, o) = (part.to_str().unwrap(), routes.to_str().unwrap(), out.to_str().unwrap());
    let res = run_cli(&["route", p, "--routes", r, "--out", o, "--unit", "mm"], None);
    assert!(res.status.success(), "{}", String::from_utf8_lossy(&res.stderr));
    let report: Value = serde_json::from_slice(&res.stdout).unwrap();
    assert_eq!(report[0]["name"], "flexor");
    assert!(report[0]["length_mm"].as_f64().unwrap() > 60.0);
    assert!(out.exists() && std::fs::metadata(&out).unwrap().len() > 100);
    // A hairpin is refused, and nothing is written.
    std::fs::write(&routes, r#"[{"name":"kink","points":[[-30,0,0],[10,0,0],[10,2,0],[-30,2,0]],"radius":1.5,"min_bend_radius":6}]"#).unwrap();
    let out2 = dir.join("bad.stl");
    let bad = run_cli(&["route", p, "--routes", r, "--out", out2.to_str().unwrap(), "--unit", "mm"], None);
    assert!(!bad.status.success());
    assert!(String::from_utf8_lossy(&bad.stderr).contains("tighter than the minimum"));
    assert!(!out2.exists());
    // Typos in a route are usage errors; MCP writes only inside its roots.
    std::fs::write(&routes, r#"[{"name":"x","points":[[0,0,0],[1,0,0]],"radius":1,"min_bend_radius":2,"colour":"red"}]"#).unwrap();
    assert!(!run_cli(&["route", p, "--routes", r, "--out", o, "--unit", "mm"], None).status.success());
    let root = dir.path.to_str().unwrap().to_string();
    let routes_json = json!([{"name":"flexor","points":[[-30,0,0],[0,4,0],[30,0,0]],"radius":1.5,"min_bend_radius":6}]);
    let inside = dir.join("mcp_cut.stl");
    let ok = run_mcp_calls(&["--root", &root], &[("print_route", json!({"input": p, "routes": routes_json, "out": inside.to_str().unwrap(), "unit": "mm"}))]);
    assert!(!ok[0].0, "{}", ok[0].1);
    assert!(inside.exists());
    let outside = std::env::temp_dir().join("sculta_route_outside_root.stl");
    let bad = run_mcp_calls(&["--root", &root], &[("print_route", json!({"input": p, "routes": routes_json, "out": outside.to_str().unwrap(), "unit": "mm"}))]);
    assert!(bad[0].0);
    assert!(!outside.exists());
}

#[test]
fn test_split_cli_and_mcp_write_two_halves_and_refuse_a_key_off_the_part() {
    let dir = TempDirGuard::new("split");
    let part = dir.join("thigh.sculta");
    std::fs::write(&part, "thigh = box(40, 20, 20, at=(0, 0, 0), z0=-10)").unwrap();
    let spec = dir.join("spec.json");
    std::fs::write(&spec, r#"{"plane":{"point":[0,0,0],"normal":[1,0,0]},"keys":[{"kind":"pin","at":[0,0,0],"radius":3,"depth":6},{"kind":"bolt","at":[0,6,0],"radius":1.6,"depth":8}],"clearance":0.25}"#).unwrap();
    let out = dir.join("out");
    let (p, sp, o) = (part.to_str().unwrap(), spec.to_str().unwrap(), out.to_str().unwrap());
    let r = run_cli(&["split", p, "--spec", sp, "--out-dir", o, "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    assert!(out.join("half_a.stl").exists() && out.join("half_b.stl").exists());
    std::fs::write(&spec, r#"{"plane":{"point":[0,0,0],"normal":[1,0,0]},"keys":[{"kind":"pin","at":[0,50,0],"radius":3,"depth":6}]}"#).unwrap();
    let bad = run_cli(&["split", p, "--spec", sp, "--out-dir", dir.join("bad").to_str().unwrap(), "--unit", "mm"], None);
    assert!(!bad.status.success());
    assert!(!dir.join("bad/half_a.stl").exists());
    let root = dir.path.to_str().unwrap().to_string();
    let call = |od: &str| run_mcp_calls(&["--root", &root], &[("print_split", json!({"input": p, "unit": "mm", "plane": {"point": [0,0,0], "normal": [1,0,0]}, "out_dir": od}))]);
    let inside = dir.join("mcp");
    let ok = call(inside.to_str().unwrap());
    assert!(!ok[0].0, "{}", ok[0].1);
    assert!(inside.join("half_b.stl").exists());
    let outside = std::env::temp_dir().join("sculta_split_outside_root");
    assert!(call(outside.to_str().unwrap())[0].0);
    assert!(!outside.exists());
}

#[test]
fn test_features_cli_and_mcp_apply_ops_in_order_and_refuse_off_surface_sites() {
    let dir = TempDirGuard::new("features");
    let part = dir.join("link.sculta");
    std::fs::write(&part, "link = box(30, 30, 20, at=(0, 0, 0), z0=-10)").unwrap();
    let spec = dir.join("spec.json");
    std::fs::write(
        &spec,
        r#"{"ops":[
            {"op":"hole","at":{"point":[0,0,10],"normal":[0,0,1]},"radius":2,"depth":8,"clearance":0.2,"compensation":0.1},
            {"op":"pin","at":{"point":[8,0,10],"normal":[0,0,1]},"radius":2,"length":6,"compensation":0.1},
            {"op":"living_hinge","at":{"point":[0,0,10],"normal":[0,0,1]},"along":[0,1,0],"length":34,"width":2,"depth":6}
        ]}"#,
    )
    .unwrap();
    let out = dir.join("out.stl");
    let (p, sp, o) = (part.to_str().unwrap(), spec.to_str().unwrap(), out.to_str().unwrap());
    let r = run_cli(&["features", p, "--spec", sp, "--out", o, "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let steps: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(steps.as_array().unwrap().len(), 3);
    // Hole is modelled at nominal + clearance + compensation; pin at nominal - compensation.
    assert!((steps[0]["modelled_radius_mm"].as_f64().unwrap() - 2.3).abs() < 1e-9);
    assert!((steps[1]["modelled_radius_mm"].as_f64().unwrap() - 1.9).abs() < 1e-9);
    assert!(out.exists());
    std::fs::write(&spec, r#"{"ops":[{"op":"pin","at":{"point":[0,0,60],"normal":[0,0,1]},"radius":2,"length":6}]}"#).unwrap();
    let out2 = dir.join("bad.stl");
    assert!(!run_cli(&["features", p, "--spec", sp, "--out", out2.to_str().unwrap(), "--unit", "mm"], None).status.success());
    assert!(!out2.exists());
    let root = dir.path.to_str().unwrap().to_string();
    let ops = json!([{"op":"hole","at":{"point":[0,0,10],"normal":[0,0,1]},"radius":2,"depth":8}]);
    let inside = dir.join("mcp.stl");
    let ok = run_mcp_calls(&["--root", &root], &[("print_features", json!({"input": p, "unit": "mm", "ops": ops, "out": inside.to_str().unwrap()}))]);
    assert!(!ok[0].0, "{}", ok[0].1);
    assert!(inside.exists());
    let outside = std::env::temp_dir().join("sculta_features_outside_root.stl");
    assert!(run_mcp_calls(&["--root", &root], &[("print_features", json!({"input": p, "unit": "mm", "ops": ops, "out": outside.to_str().unwrap()}))])[0].0);
    assert!(!outside.exists());
}

#[test]
fn test_features_pocket_reports_the_component_and_refuses_a_thin_wall() {
    let dir = TempDirGuard::new("pocket");
    let part = dir.join("host.sculta");
    std::fs::write(&part, "host = box(40, 40, 20, at=(0, 0, 0), z0=-10)").unwrap();
    let spec = dir.join("spec.json");
    let comp = r#"{"name":"servo","envelope":{"kind":"box","size":[10,6,4]},"mass_g":9}"#;
    std::fs::write(&spec, format!(r#"{{"ops":[{{"op":"pocket","at":{{"point":[0,0,10],"normal":[0,0,1]}},"component":{comp}}}]}}"#)).unwrap();
    let out = dir.join("out.stl");
    let (p, sp, o) = (part.to_str().unwrap(), spec.to_str().unwrap(), out.to_str().unwrap());
    let r = run_cli(&["features", p, "--spec", sp, "--out", o, "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let steps: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(steps[0]["op"], "pocket");
    assert_eq!(steps[0]["placed"]["name"], "servo");
    assert_eq!(steps[0]["placed"]["mass_g"].as_f64().unwrap(), 9.0);
    assert!((steps[0]["placed"]["centre"][2].as_f64().unwrap() - 8.0).abs() < 1e-9);
    assert_eq!(steps[0]["insertion"]["mode"], "after_print");
    std::fs::write(&spec, format!(r#"{{"ops":[{{"op":"pocket","at":{{"point":[18,0,10],"normal":[0,0,1]}},"component":{comp}}}]}}"#)).unwrap();
    let bad = dir.join("bad.stl");
    assert!(!run_cli(&["features", p, "--spec", sp, "--out", bad.to_str().unwrap(), "--unit", "mm"], None).status.success());
    assert!(!bad.exists());
}

#[test]
fn test_features_pocket_closed_over_needs_a_pause_layer_or_is_refused() {
    let dir = TempDirGuard::new("pocket_pause");
    let part = dir.join("host.sculta");
    std::fs::write(&part, "host = box(40, 40, 20, at=(0, 0, 0), z0=-10)").unwrap();
    let spec = dir.join("spec.json");
    let comp = r#"{"name":"servo","envelope":{"kind":"box","size":[10,6,4]},"mass_g":9}"#;
    // A round cap over the pocket mouth closes the way in.
    let ops = format!(r#""ops":[{{"op":"pocket","at":{{"point":[0,0,10],"normal":[0,0,1]}},"component":{comp}}},{{"op":"pin","at":{{"point":[0,0,10],"normal":[0,0,1]}},"radius":8,"length":2}}]"#);
    std::fs::write(&spec, format!("{{{ops}}}")).unwrap();
    let out = dir.join("out.stl");
    let (p, sp, o) = (part.to_str().unwrap(), spec.to_str().unwrap(), out.to_str().unwrap());
    let r = run_cli(&["features", p, "--spec", sp, "--out", o, "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let steps: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(steps[0]["insertion"]["mode"], "pause_layer");
    // Host bed at z = -10, component top flush at z = 10: pause at 20 mm, after 100 layers of 0.2.
    assert!((steps[0]["insertion"]["pause_z_mm"].as_f64().unwrap() - 20.0).abs() < 0.1, "{steps}");
    assert_eq!(steps[0]["insertion"]["pause_after_layer"], 100);
    // The same design on a printer that cannot pause is refused and writes nothing.
    std::fs::write(&spec, format!(r#"{{{ops},"build":{{"pause":false}}}}"#)).unwrap();
    let bad = dir.join("bad.stl");
    let r = run_cli(&["features", p, "--spec", sp, "--out", bad.to_str().unwrap(), "--unit", "mm"], None);
    assert!(!r.status.success());
    assert!(String::from_utf8_lossy(&r.stderr).contains("cannot pause"), "{}", String::from_utf8_lossy(&r.stderr));
    assert!(!bad.exists());
}

#[test]
fn test_layers_cli_and_mcp_split_a_body_into_nested_solids_with_materials() {
    let dir = TempDirGuard::new("layers");
    let part = dir.join("body.sculta");
    std::fs::write(&part, "body = box(40, 40, 40, at=(0, 0, 0), z0=-20)").unwrap();
    let spec = dir.join("spec.json");
    std::fs::write(&spec, r#"{"layers":[{"name":"skin","t_start":1.0},{"name":"fat","t_start":2.0,"t_end":4.0,"color":[250,226,150]}],"voxel":0.5}"#).unwrap();
    let out = dir.join("out");
    let (p, sp, o) = (part.to_str().unwrap(), spec.to_str().unwrap(), out.to_str().unwrap());
    let r = run_cli(&["layers", p, "--spec", sp, "--out-dir", o, "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["layers"].as_array().unwrap().len(), 3);
    assert_eq!(v["layers"][2]["name"], "core");
    let pct = v["filled_pct"].as_f64().unwrap();
    assert!((pct - 100.0).abs() < 2.0, "layers fill {pct}% of the body");
    for f in ["1_skin.stl", "2_fat.stl", "3_core.stl", "layers.3mf"] {
        assert!(out.join(f).exists(), "missing {f}");
    }
    // The 3MF is a zip holding every layer as its own object.
    let zip = std::fs::read(out.join("layers.3mf")).unwrap();
    assert_eq!(&zip[..2], b"PK");
    // Names cannot escape the output folder, and a duplicate name is refused.
    std::fs::write(&spec, r#"{"layers":[{"name":"../../evil","t_start":1.0}]}"#).unwrap();
    let out2 = dir.join("out2");
    let r = run_cli(&["layers", p, "--spec", sp, "--out-dir", out2.to_str().unwrap(), "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    assert!(out2.join("1_______evil.stl").exists());
    assert!(!dir.join("evil_1.stl").exists() && !dir.join("evil.stl").exists());
    std::fs::write(&spec, r#"{"layers":[{"name":"a","t_start":1.0},{"name":"a","t_start":1.0}]}"#).unwrap();
    assert!(!run_cli(&["layers", p, "--spec", sp, "--out-dir", out2.to_str().unwrap(), "--unit", "mm"], None).status.success());
    // MCP
    let out3 = dir.join("out3");
    let m = run_mcp_calls(&[], &[("print_layers", json!({"input": p, "unit": "mm", "layers": [{"name": "skin", "t_start": 1.5}], "out_dir": out3.to_str().unwrap(), "voxel": 0.5}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(out3.join("layers.3mf").exists());
}

#[test]
fn test_interface_cli_and_mcp_warn_on_an_unlocked_pair_and_accept_anchors() {
    let dir = TempDirGuard::new("interface");
    let scene = dir.join("pair.sculta");
    std::fs::write(&scene, "frame = box(40, 40, 10, at=(0, 0, 0), z0=-10)\nskin = box(40, 40, 10, at=(0, 0, 0), z0=0)").unwrap();
    let spec = dir.join("spec.json");
    let (p, sp) = (scene.to_str().unwrap(), spec.to_str().unwrap());
    let site = r#"{"point":[0,0,0],"normal":[0,0,1]}"#;
    let run = |body: &str, out: &str| {
        std::fs::write(&spec, body).unwrap();
        let o = dir.join(out);
        let r = run_cli(&["interface", p, "--spec", sp, "--out-dir", o.to_str().unwrap(), "--unit", "mm"], None);
        (r, o)
    };
    // No locks and no bond: the contact is reported and the join is flagged.
    let (r, _) = run(r#"{"rigid":"frame","soft":"skin"}"#, "a");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "unbonded");
    assert!((v["report"]["contact_area_mm2"].as_f64().unwrap() - 1600.0).abs() < 80.0, "{v}");
    assert!(!v["report"]["warnings"].as_array().unwrap().is_empty());
    // Two anchors clear it.
    let anchors = format!(r#""anchors":[{{"kind":"post","at":{site},"shaft_radius":1,"head_radius":2,"length":4,"head_length":1}},{{"kind":"rail","at":{{"point":[10,0,0],"normal":[0,0,1]}},"along":[0,1,0],"neck":2,"head":4,"depth":3,"length":20}}]"#);
    let (r, out) = run(&format!(r#"{{"rigid":"frame","soft":"skin",{anchors}}}"#), "b");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "locked");
    assert_eq!(v["report"]["anchors"].as_array().unwrap().len(), 2);
    assert!(v["report"]["warnings"].as_array().unwrap().is_empty(), "{v}");
    assert!(out.join("rigid.stl").exists() && out.join("soft.stl").exists());
    // A pair listed as bonding needs no lock; a lock below the printer's minimum feature is flagged.
    let (r, _) = run(r#"{"rigid":"frame","soft":"skin","bonds":true}"#, "c");
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "bonded");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","min_feature":1.5,{anchors}}}"#), "d");
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(!v["report"]["warnings"].as_array().unwrap().is_empty(), "{v}");
    // A lock off the rigid surface is refused; so is the same part twice.
    let (r, _) = run(r#"{"rigid":"frame","soft":"skin","anchors":[{"kind":"post","at":{"point":[0,0,5],"normal":[0,0,1]},"shaft_radius":1,"head_radius":2,"length":4,"head_length":1}]}"#, "e");
    assert!(!r.status.success());
    let (r, _) = run(r#"{"rigid":"frame","soft":"frame"}"#, "f");
    assert!(!r.status.success());
    // MCP
    let o = dir.join("m");
    let m = run_mcp_calls(&[], &[("print_interface", json!({"input": p, "unit": "mm", "rigid": "frame", "soft": "skin", "out_dir": o.to_str().unwrap()}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("unbonded"));
}

#[test]
fn test_interface_blend_and_patterns_weave_the_materials_and_refuse_a_thin_soft_side() {
    let dir = TempDirGuard::new("interface_blend");
    let scene = dir.join("pair.sculta");
    std::fs::write(&scene, "frame = box(40, 40, 10, at=(0, 0, 0), z0=-10)\nskin = box(40, 40, 10, at=(0, 0, 0), z0=0)").unwrap();
    let spec = dir.join("spec.json");
    let (p, sp) = (scene.to_str().unwrap(), spec.to_str().unwrap());
    let run = |body: &str, out: &str| {
        std::fs::write(&spec, body).unwrap();
        let o = dir.join(out);
        (run_cli(&["interface", p, "--spec", sp, "--out-dir", o.to_str().unwrap(), "--unit", "mm"], None), o)
    };
    let weave = r#"{"at":{"point":[0,0,0],"normal":[0,0,1]},"shape":"rect","size":[20,20],"cell":6,"depth":6,"voxel":0.5}"#;
    let (r, out) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{weave}]}}"#), "a");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "blended");
    let share = v["report"]["blends"][0]["rigid_share_pct"].as_f64().unwrap();
    assert!(share > 25.0 && share < 75.0, "{v}");
    assert!(out.join("rigid.stl").exists() && out.join("soft.stl").exists());
    // Left out, the depth is sized from the patch (0.4 of its width, never under one cell): a 20 mm patch gets 8 mm.
    let sized = weave.replace(",\"depth\":6", "");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{sized}]}}"#), "a2");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!((v["report"]["blends"][0]["depth_mm"].as_f64().unwrap() - 8.0).abs() < 1e-9, "{v}");
    // Two-sided: soft also reaches back into the rigid side, in one pass, and a rigid side too thin for it is refused.
    let two = weave.replace("\"voxel\":0.5", "\"voxel\":0.5,\"two_sided\":true");
    let (r, out2) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{two}]}}"#), "a3");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "blended");
    assert_eq!(v["report"]["blends"][0]["back_depth_mm"], 6.0, "{v}");
    assert!(out2.join("soft.stl").exists());
    // Following the surface needs a rigid part at least twice back_depth thick (this 10 mm frame is not).
    let follow = two.replace("\"two_sided\":true", "\"two_sided\":true,\"follow_surface\":true");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{follow}]}}"#), "a3f");
    assert!(!r.status.success());
    assert!(String::from_utf8_lossy(&r.stderr).contains("twice"), "{}", String::from_utf8_lossy(&r.stderr));
    let lone = weave.replace("\"voxel\":0.5", "\"voxel\":0.5,\"follow_surface\":true");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{lone}]}}"#), "a3g");
    // A one-sided weave can follow the surface too (its rigid reach is only half a cell, so the 10 mm frame is thick enough).
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let too_deep = two.replace("\"two_sided\":true", "\"two_sided\":true,\"back_depth\":14");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{too_deep}]}}"#), "a4");
    assert!(!r.status.success());
    // Patterns for small patches, and a pattern plus a weave together.
    let grid = r#"{"pattern":"posts_grid","at":{"point":[-12,0,0],"normal":[0,0,1]},"nu":2,"nv":2,"pitch":6,"shaft_radius":1,"head_radius":2,"length":4,"head_length":1}"#;
    let rows = r#"{"pattern":"rails_row","at":{"point":[12,0,0],"normal":[0,0,1]},"along":[0,1,0],"count":2,"pitch":8,"neck":2,"head":4,"depth":3,"length":20}"#;
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","patterns":[{grid},{rows}]}}"#), "b");
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["report"]["status"], "locked");
    assert_eq!(v["report"]["anchors"].as_array().unwrap().len(), 6);
    // A cell below four times the minimum feature is flagged.
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","min_feature":2.0,"blends":[{weave}]}}"#), "c");
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["report"]["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("may not print")), "{v}");
    // A weave deeper than the soft side, and overlapping posts, are refused.
    let deep = weave.replace("\"depth\":6", "\"depth\":14");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","blends":[{deep}]}}"#), "d");
    assert!(!r.status.success());
    assert!(String::from_utf8_lossy(&r.stderr).contains("does not fill"), "{}", String::from_utf8_lossy(&r.stderr));
    let tight = grid.replace("\"pitch\":6", "\"pitch\":3");
    let (r, _) = run(&format!(r#"{{"rigid":"frame","soft":"skin","patterns":[{tight}]}}"#), "e");
    assert!(!r.status.success());
}

#[test]
fn test_harness_cli_and_mcp_route_branch_check_fill_and_report_slack_across_a_joint() {
    let dir = TempDirGuard::new("harness");
    let scene = dir.join("arm.sculta");
    std::fs::write(&scene, "upper = box(60, 20, 20, at=(-30, 0, 0), z0=-10)\nlower = box(60, 20, 20, at=(30, 0, 0), z0=-10)").unwrap();
    let spec = dir.join("spec.json");
    let (p, sp) = (scene.to_str().unwrap(), spec.to_str().unwrap());
    let wires = r#""wires":[{"name":"power","diameter":1.0,"min_bend_radius":6},{"name":"signal","diameter":0.5,"min_bend_radius":3}]"#;
    let joints = r#""joints":{"joints":[{"name":"elbow","type":"revolute","parent":"upper","child":"lower","origin":[0,0,0],"axis":[0,0,1],"lower":-25,"upper":25}]}"#;
    let bundle = r#""wires":[{"wire":"power","count":2},{"wire":"signal","count":4}]"#;
    let trunk = format!(r#"{{"name":"trunk","points":[[-55,7,0],[-20,7,0],[20,7,0],[55,7,0]],{bundle},"joint":"elbow","moves_part":"lower","moving_from":2}}"#);
    let run = |body: &str, out: &str| {
        std::fs::write(&spec, body).unwrap();
        let o = dir.join(out);
        (run_cli(&["harness", p, "--spec", sp, "--out-dir", o.to_str().unwrap(), "--unit", "mm"], None), o)
    };
    let err = |r: &std::process::Output| String::from_utf8_lossy(&r.stderr).to_string();

    // A trunk across the elbow, running 7 mm off the joint axis: the channel is sized for the fill ratio and the
    // slack across the range is reported (a wire through the axis itself would only get shorter).
    let (r, out) = run(&format!(r#"{{{wires},{joints},"segments":[{trunk}]}}"#), "a");
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    let seg = &v["report"]["segments"][0];
    let fill = seg["fill_pct"].as_f64().unwrap();
    assert!(fill <= 40.0 + 1e-6 && fill > 25.0, "{v}");
    let slack = &seg["slack"];
    assert_eq!(slack["joint"], "elbow");
    let (rest, max) = (slack["length_at_rest_mm"].as_f64().unwrap(), slack["length_max_mm"].as_f64().unwrap());
    assert!((rest - seg["length_mm"].as_f64().unwrap()).abs() < 1e-6);
    assert!((slack["extra_needed_mm"].as_f64().unwrap() - (max - rest).max(0.0)).abs() < 1e-9);
    assert!(slack["extra_needed_mm"].as_f64().unwrap() > 0.1, "turning the elbow should need extra wire: {v}");
    assert_eq!(v["report"]["parts"].as_array().unwrap().len(), 2);
    assert!(std::fs::read_dir(&out).unwrap().count() == 2);

    // Independent check on the slack: a straight two-point wire from a fixed end at (-30, 7) to a moving end at (30, 7)
    // that turns about the origin has length |P(theta) - (-30, 7)|, worked out here by hand over -25..25 degrees.
    let two = format!(r#"{{"name":"w","points":[[-30,7,0],[30,7,0]],{bundle},"joint":"elbow","moves_part":"lower","moving_from":1}}"#);
    let (r, _) = run(&format!(r#"{{{wires},{joints},"sweep_steps":50,"segments":[{two}]}}"#), "a2");
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    let len = |deg: f64| {
        let t = deg.to_radians();
        let (x, y) = (30.0 * t.cos() - 7.0 * t.sin(), 30.0 * t.sin() + 7.0 * t.cos());
        ((x + 30.0).powi(2) + (y - 7.0).powi(2)).sqrt()
    };
    let want_max = (-25..=25).map(|d| len(d as f64)).fold(f64::MIN, f64::max);
    let sl = &v["report"]["segments"][0]["slack"];
    assert!((sl["length_at_rest_mm"].as_f64().unwrap() - 60.0).abs() < 0.05, "{v}");
    assert!((sl["extra_needed_mm"].as_f64().unwrap() - (want_max - 60.0)).abs() < 0.1, "wanted {} got {v}", want_max - 60.0);

    // A channel too small for its bundle is refused with the radius that would work.
    let (r, _) = run(&format!(r#"{{{wires},"segments":[{{"name":"t","points":[[-55,0,0],[55,0,0]],{bundle},"radius":1.0}}]}}"#), "b");
    assert!(!r.status.success());
    assert!(err(&r).contains("fills") && err(&r).contains("at least"), "{}", err(&r));

    // A branch that peels off gently is accepted and its angle reported; a sharp turn off the trunk is refused.
    let straight = r#"{"name":"trunk","points":[[-55,0,0],[55,0,0]],"wires":[{"wire":"power","count":2},{"wire":"signal","count":4}]}"#;
    let gentle = r#"{"name":"spur","join":{"parent":"trunk","at":0.3},"points":[[0,0,0],[-5,3,0],[8,12,0]],"wires":[{"wire":"signal","count":2}]}"#;
    let (r, _) = run(&format!(r#"{{{wires},"segments":[{straight},{gentle}]}}"#), "c");
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["report"]["segments"][1]["branch_angle_deg"].as_f64().unwrap() > 0.0, "{v}");
    let sharp = r#"{"name":"spur","join":{"parent":"trunk","at":0.3},"points":[[0,0,0],[-22,3,0],[-22,9,0]],"wires":[{"wire":"power","count":1}]}"#;
    let (r, _) = run(&format!(r#"{{{wires},"segments":[{straight},{sharp}]}}"#), "d");
    assert!(!r.status.success());
    assert!(err(&r).contains("tighter than the minimum"), "{}", err(&r));

    // A connector body in the way is refused unless the segment ends there.
    let ko = r#""keep_outs":[{"name":"plug","centre":[-20,2,0],"radius":2}]"#;
    let (r, _) = run(&format!(r#"{{{wires},{ko},"segments":[{straight}]}}"#), "e");
    assert!(!r.status.success());
    assert!(err(&r).contains("keep-out 'plug'"), "{}", err(&r));
    let ends = straight.replace(r#""wires":["#, r#""ends":["plug"],"wires":["#);
    let (r, _) = run(&format!(r#"{{{wires},{ko},"segments":[{ends}]}}"#), "f");
    assert!(r.status.success(), "{}", err(&r));

    // MCP
    let o = dir.join("m");
    let args = json!({"input": p, "unit": "mm", "out_dir": o.to_str().unwrap(),
        "wires": [{"name":"signal","diameter":0.5,"min_bend_radius":3}],
        "segments": [{"name":"s","points":[[-55,0,0],[55,0,0]],"wires":[{"wire":"signal","count":3}]}]});
    let m = run_mcp_calls(&[], &[("print_harness", args)]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("fill_pct"));
}

#[test]
fn test_inserts_shift_the_centre_of_mass_by_the_exact_amount_and_reach_the_robot_model() {
    let dir = TempDirGuard::new("inserts");
    let path = dir.join("two.sculta");
    std::fs::write(&path, "a = box(0.04, 0.04, 0.01, at=(-0.03, 0, 0), z0=0)\nb = box(0.04, 0.04, 0.01, at=(0.03, 0, 0), z0=0)").unwrap();
    let p = path.to_str().unwrap();
    let ins = dir.join("inserts.json");
    let servo = r#"{"name":"servo","envelope":{"kind":"box","size":[10,6,4]},"mass_g":12}"#;
    std::fs::write(&ins, format!(r#"[{{"part":"a","component":{servo},"centre":[-20,5,8]}}]"#)).unwrap();
    let i = ins.to_str().unwrap();
    let out = run_cli(&["mass", p, "--density", "1.0", "--part-density", "b=2.0", "--inserts", i, "--json"], None);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    let a = v["parts"].as_array().unwrap().iter().find(|x| x["name"] == "a").unwrap();
    // Part a is 16 g centred at (-30, 0, 5); the 12 g servo at (-20, 5, 8) shifts the centre by m_i (c_i - c) / (M + m_i).
    assert!((a["mass_g"].as_f64().unwrap() - 28.0).abs() < 1e-6 && (a["insert_mass_g"].as_f64().unwrap() - 12.0).abs() < 1e-9, "{v}");
    let c = &a["com_mm"];
    for (got, want) in [(c[0].as_f64().unwrap(), -30.0 + 12.0 * 10.0 / 28.0), (c[1].as_f64().unwrap(), 12.0 * 5.0 / 28.0), (c[2].as_f64().unwrap(), 5.0 + 12.0 * 3.0 / 28.0)] {
        assert!((got - want).abs() < 1e-6, "{got} vs {want}");
    }
    assert_eq!(a["inserts"][0], "servo");
    // The assembly includes it: (16 * -30 + 12 * -20 + 32 * 30) / 60 = 4.
    assert!((v["total"]["mass_g"].as_f64().unwrap() - 60.0).abs() < 1e-6, "{v}");
    assert!((v["total"]["com_mm"][0].as_f64().unwrap() - 4.0).abs() < 1e-6, "{v}");
    // An insert naming a part that is not there is refused; so is a massless one.
    std::fs::write(&ins, format!(r#"[{{"part":"ghost","component":{servo},"centre":[0,0,0]}}]"#)).unwrap();
    assert!(!run_cli(&["mass", p, "--inserts", i, "--json"], None).status.success());
    std::fs::write(&ins, r#"[{"part":"a","component":{"name":"x","envelope":{"kind":"box","size":[1,1,1]}},"centre":[0,0,0]}]"#).unwrap();
    assert!(!run_cli(&["mass", p, "--inserts", i, "--json"], None).status.success());
    // MCP carries the same field.
    let m = run_mcp_calls(&[], &[("print_mass", json!({"input": p, "density_g_cm3": 1.0, "inserts": [{"part":"a","component":{"name":"servo","envelope":{"kind":"box","size":[10,6,4]},"mass_g":12},"centre":[-20,5,8]}]}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("insert_mass_g"));

    // The robot model's link carries it too: upper is 10 g, plus a 5 g insert.
    let scene = dir.join("arm.sculta");
    std::fs::write(&scene, "base = box(0.02, 0.02, 0.02, at=(-0.01, 0, 0), z0=-0.01)\nupper = box(0.1, 0.01, 0.01, at=(0.05, 0, 0), z0=-0.005)").unwrap();
    let joints = dir.join("joints.json");
    std::fs::write(&joints, r#"{"joints":[{"name":"shoulder","type":"revolute","parent":"base","child":"upper","origin":[0,0,0],"axis":[0,0,1],"lower":-30,"upper":90}]}"#).unwrap();
    std::fs::write(&ins, r#"[{"part":"upper","component":{"name":"battery","envelope":{"kind":"box","size":[20,8,6]},"mass_g":5},"centre":[80,0,0]}]"#).unwrap();
    let out_dir = dir.join("out");
    let r = run_cli(&["robot", scene.to_str().unwrap(), "--joints", joints.to_str().unwrap(), "--out-dir", out_dir.to_str().unwrap(), "--name", "arm", "--density", "1.0", "--inserts", i], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let urdf = std::fs::read_to_string(out_dir.join("arm.urdf")).unwrap();
    assert!(urdf.contains("<mass value=\"0.015\"/>"), "{urdf}");
}

#[test]
fn test_stiffness_cli_and_mcp_grade_monotonically_and_match_a_layer_stack() {
    let dir = TempDirGuard::new("stiffness");
    let spec = dir.join("spec.json");
    std::fs::write(&spec, r#"{"lattices":[{"name":"muscle","kind":"gyroid","cell":6,"strut":0.8,"strut_end":2.0,"e_solid_mpa":2000}],
        "layers":[{"name":"bone","thickness":2,"e_mpa":1000},{"name":"fat","thickness":4,"e_mpa":10}]}"#).unwrap();
    let r = run_cli(&["stiffness", "--spec", spec.to_str().unwrap()], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["lattices"][0]["monotonic"], true);
    let e: Vec<f64> = v["lattices"][0]["points"].as_array().unwrap().iter().map(|p| p["e_mpa"].as_f64().unwrap()).collect();
    assert!(e.windows(2).all(|w| w[1] > w[0]), "{e:?}");
    assert!((v["stack"]["e_through_thickness_mpa"].as_f64().unwrap() - 6.0 / (2.0 / 1000.0 + 4.0 / 10.0)).abs() < 1e-6);
    // A strut as thick as the cell is refused, and an empty spec says what to give.
    std::fs::write(&spec, r#"{"lattices":[{"name":"x","kind":"gyroid","cell":6,"strut":6,"e_solid_mpa":2000}]}"#).unwrap();
    assert!(!run_cli(&["stiffness", "--spec", spec.to_str().unwrap()], None).status.success());
    std::fs::write(&spec, "{}").unwrap();
    assert!(!run_cli(&["stiffness", "--spec", spec.to_str().unwrap()], None).status.success());
    let m = run_mcp_calls(&[], &[("print_stiffness", json!({"layers": [{"name":"a","thickness":3,"e_mpa":200}]}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("flexural_rigidity"));
}

#[test]
fn test_plan_counts_swaps_and_purge_flags_voids_with_a_drain_site_and_thin_soft_walls() {
    let dir = TempDirGuard::new("plan");
    let spec = dir.join("spec.json");
    let write_scene = |name: &str, body: &str| {
        let f = dir.join(name);
        std::fs::write(&f, body).unwrap();
        f
    };
    let run = |scene: &std::path::Path, body: &str| {
        std::fs::write(&spec, body).unwrap();
        run_cli(&["plan", scene.to_str().unwrap(), "--spec", spec.to_str().unwrap(), "--unit", "mm"], None)
    };
    let err = |r: &std::process::Output| String::from_utf8_lossy(&r.stderr).to_string();
    let base = r#""layer_height":0.2,"purge_mm3_per_swap":300,"swap_time_s":40"#;

    // A rigid block under a soft block: one swap, so 300 mm3 of purge and 40 s, with rigid printed first.
    let two = write_scene("two.sculta", "rigid = box(40, 40, 10, at=(0, 0, 0), z0=0)\nsoft = box(40, 40, 10, at=(0, 0, 0), z0=10)");
    let mats = r#""materials":[{"name":"PLA","parts":["rigid"]},{"name":"TPU","parts":["soft"],"soft":true}]"#;
    let r = run(&two, &format!("{{{mats},{base}}}"));
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["layers"], 100);
    assert_eq!(v["swap_count"], 1, "{v}");
    assert_eq!(v["material_order"], json!(["PLA", "TPU"]));
    assert!((v["purge_volume_mm3"].as_f64().unwrap() - 300.0).abs() < 1e-9);
    assert!((v["swap_time_min"].as_f64().unwrap() - 40.0 / 60.0).abs() < 1e-9);
    assert_eq!(v["swaps"][0]["from"], "PLA");
    assert_eq!(v["swaps"][0]["to"], "TPU");
    assert!((v["swaps"][0]["z_mm"].as_f64().unwrap() - 10.0).abs() < 0.21, "{v}");
    assert!(v["voids"].as_array().unwrap().is_empty() && v["thin_soft"].as_array().unwrap().is_empty());

    // Rigid, soft, rigid: two swaps; a pause is carried through.
    let three = write_scene("three.sculta", "a1 = box(40, 40, 10, at=(0, 0, 0), z0=0)\nb = box(40, 40, 10, at=(0, 0, 0), z0=10)\na3 = box(40, 40, 10, at=(0, 0, 0), z0=20)");
    let mats3 = r#""materials":[{"name":"PLA","parts":["a1","a3"]},{"name":"TPU","parts":["b"]}]"#;
    let r = run(&three, &format!(r#"{{{mats3},{base},"pauses":[{{"after_layer":50,"note":"drop in the battery"}}]}}"#));
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["swap_count"], 2, "{v}");
    assert_eq!(v["pauses"][0]["note"], "drop in the battery");
    assert!((v["pauses"][0]["z_mm"].as_f64().unwrap() - 10.0).abs() < 0.21);

    // A hollow case: the closed void is flagged with a drain site at the bottom, unless a core part fills it.
    let hollow = write_scene("hollow.sculta", "case = box(30, 30, 30, at=(0, 0, 0), z0=-15) | hollow(3)");
    let case = r#""materials":[{"name":"PLA","parts":["case"]}]"#;
    let start = std::time::Instant::now();
    let r = run(&hollow, &format!("{{{case},{base}}}"));
    assert!(start.elapsed().as_secs_f64() < 20.0, "plan took {:?}", start.elapsed());
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    let voids = v["voids"].as_array().unwrap();
    assert_eq!(voids.len(), 1, "{v}");
    assert!((voids[0]["volume_mm3"].as_f64().unwrap() - 13824.0).abs() / 13824.0 < 0.1, "{v}");
    assert!(voids[0].get("filled_by").is_none());
    let drain = &voids[0]["drain"];
    assert!((drain["point"][2].as_f64().unwrap() + 15.0).abs() < 0.5 && drain["normal"][2].as_f64().unwrap() < -0.9, "{v}");
    assert!(v["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("enclosed void")));
    // Cut a hole at the suggested site with `features` and plan again: the void is open to the outside, so no longer a trap.
    let hole = serde_json::json!({"ops":[{"op":"hole","at":{"point":drain["point"],"normal":drain["normal"]},"radius":1.5,"depth":drain["depth_mm"]}]});
    std::fs::write(&spec, hole.to_string()).unwrap();
    let drained = dir.join("drained.stl");
    let f = run_cli(&["features", hollow.to_str().unwrap(), "--part", "case", "--spec", spec.to_str().unwrap(), "--out", drained.to_str().unwrap(), "--unit", "mm"], None);
    assert!(f.status.success(), "{}", err(&f));
    let r = run(&drained, r#"{"materials":[{"name":"PLA","parts":["part"]}],"layer_height":0.2,"purge_mm3_per_swap":300}"#);
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["voids"].as_array().unwrap().is_empty(), "the drain hole should open the void: {v}");
    let filled = write_scene("filled.sculta", "case = box(30, 30, 30, at=(0, 0, 0), z0=-15) | hollow(3)\ncore = box(24, 24, 24, at=(0, 0, 0), z0=-12)");
    let both = r#""materials":[{"name":"PLA","parts":["case"]},{"name":"TPU","parts":["core"],"soft":true}]"#;
    let r = run(&filled, &format!("{{{both},{base}}}"));
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["voids"][0]["filled_by"], "core", "{v}");
    assert!(!v["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("enclosed void")), "{v}");

    // A soft sheet under the tear limit is flagged; at the limit it is not.
    let sheet = write_scene("sheet.sculta", "rigid = box(40, 40, 10, at=(0, 0, 0), z0=0)\nskin = box(40, 40, 0.5, at=(0, 0, 0), z0=10)");
    let sm = |limit: f64| format!(r#"{{"materials":[{{"name":"PLA","parts":["rigid"]}},{{"name":"TPU","parts":["skin"],"soft":true,"tear_min_wall_mm":{limit}}}],{base},"thickness_voxel":0.1}}"#);
    let r = run(&sheet, &sm(0.8));
    assert!(r.status.success(), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["thin_soft"][0]["part"], "skin", "{v}");
    assert!(v["thin_soft"][0]["min_wall_mm"].as_f64().unwrap() < 0.8);
    let r = run(&sheet, &sm(0.3));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["thin_soft"].as_array().unwrap().is_empty(), "{v}");

    // Every part needs one material; unknown and doubled parts are refused.
    assert!(!run(&two, &format!(r#"{{"materials":[{{"name":"PLA","parts":["rigid"]}}],{base}}}"#)).status.success());
    assert!(!run(&two, &format!(r#"{{"materials":[{{"name":"A","parts":["rigid","soft"]}},{{"name":"B","parts":["soft"]}}],{base}}}"#)).status.success());
    assert!(!run(&two, &format!(r#"{{"materials":[{{"name":"A","parts":["rigid","soft","ghost"]}}],{base}}}"#)).status.success());
    // MCP
    let m = run_mcp_calls(&[], &[("print_plan", json!({"input": two.to_str().unwrap(), "unit": "mm", "layer_height": 0.2, "purge_mm3_per_swap": 300, "materials": [{"name":"PLA","parts":["rigid"]},{"name":"TPU","parts":["soft"],"soft":true}]}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("swap_count"));
}

#[test]
fn test_assembly_orders_a_buried_core_checks_screw_access_and_reports_a_sealed_case() {
    let dir = TempDirGuard::new("assembly");
    let spec = dir.join("spec.json");
    let scene = |name: &str, body: &str| {
        let f = dir.join(name);
        std::fs::write(&f, body).unwrap();
        f
    };
    let run = |f: &std::path::Path, body: &str| {
        std::fs::write(&spec, body).unwrap();
        run_cli(&["assembly", f.to_str().unwrap(), "--spec", spec.to_str().unwrap(), "--unit", "mm"], None)
    };
    let err = |r: &std::process::Output| String::from_utf8_lossy(&r.stderr).to_string();

    // An open cup with a core in it and a lid on top: the core is buried until the lid is off.
    let cup = "cup = box(40, 40, 30, at=(0, 0, 0), z0=0) | cut(box(30, 30, 30, at=(0, 0, 0), z0=0), at=(0, 0, 2))\n\
               core = box(24, 24, 20, at=(0, 0, 0), z0=3)\n\
               lid = box(40, 40, 4, at=(0, 0, 0), z0=30)";
    let f = scene("cup.sculta", cup);
    let start = std::time::Instant::now();
    let r = run(&f, "{}");
    assert!(start.elapsed().as_secs_f64() < 30.0, "assembly took {:?}", start.elapsed());
    assert!(r.status.success(), "{}{}", err(&r), String::from_utf8_lossy(&r.stdout));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["ok"], true);
    let order: Vec<&str> = v["order"].as_array().unwrap().iter().map(|s| s["part"].as_str().unwrap()).collect();
    assert_eq!(order, ["cup", "core", "lid"], "{v}");
    // The lid goes on last, coming down; the core goes in from above.
    assert_eq!(v["order"][2]["direction"], "-z");
    assert_eq!(v["order"][1]["direction"], "-z");
    let part = |n: &str| v["parts"].as_array().unwrap().iter().find(|p| p["name"] == n).unwrap();
    assert!(part("core")["free_directions"].as_array().unwrap().is_empty(), "the core is buried: {v}");
    assert!(part("lid")["free_directions"].as_array().unwrap().iter().any(|d| d == "+z"));
    // By default only the first free way out is looked for; `all_free_directions` lists every one, with the same order.
    assert_eq!(part("lid")["free_directions"].as_array().unwrap().len(), 1, "{v}");
    let r_all = run(&f, r#"{"all_free_directions":true}"#);
    let v_all: Value = serde_json::from_slice(&r_all.stdout).unwrap();
    let lid_all = v_all["parts"].as_array().unwrap().iter().find(|p| p["name"] == "lid").unwrap()["free_directions"].as_array().unwrap().len();
    assert!(lid_all > 1, "{v_all}");
    assert_eq!(v_all["order"], v["order"]);

    // Layers: the geometry still decides what can go in, so a layer the geometry contradicts is warned about, not obeyed.
    let r_l = run(&f, r#"{"layers":[["lid"],["core"]]}"#);
    let v_l: Value = serde_json::from_slice(&r_l.stdout).unwrap();
    assert_eq!(v_l["order"], v["order"], "{v_l}");
    assert!(v_l["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("layers below")), "{v_l}");
    // Two parts that don't touch go in layer by layer: the inner layer first, whatever their names sort to.
    let pair = scene("layers.sculta", "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(40, 0, 0))");
    let names_of = |spec: &str| -> Vec<String> {
        let r = run(&pair, spec);
        let v: Value = serde_json::from_slice(&r.stdout).unwrap();
        v["order"].as_array().unwrap().iter().map(|s| s["part"].as_str().unwrap().to_string()).collect()
    };
    assert_eq!(names_of(r#"{"layers":[["b"],["a"]]}"#), ["b", "a"]);
    assert_eq!(names_of(r#"{"layers":[["a"],["b"]]}"#), ["a", "b"]);

    // Bonded bodies: two overlapping parts lock each other in whichever way either is slid, so apart they are stuck;
    // named as one body they are free, and are placed one straight after the other.
    let bond = scene("bonded.sculta", "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(6, 0, 0))\nc = box(10, 10, 10, at=(60, 0, 0))");
    let bonded_run = |spec: &str| -> Value { serde_json::from_slice(&run(&bond, spec).stdout).unwrap() };
    let loose = bonded_run("{}");
    assert_eq!(loose["ok"], false, "{loose}");
    let one = bonded_run(r#"{"bonded":{"unit":["a","b"]}}"#);
    assert_eq!(one["ok"], true, "{one}");
    let at = |n: &str| one["order"].as_array().unwrap().iter().position(|s| s["part"] == n).unwrap();
    assert_eq!(at("a").abs_diff(at("b")), 1, "bonded parts go in one straight after the other: {one}");
    assert_eq!(one["order"][at("a")]["direction"], one["order"][at("b")]["direction"], "{one}");
    assert!(one["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("bonded body")), "{one}");
    let twice = run(&bond, r#"{"bonded":{"x":["a","b"],"y":["b","c"]}}"#);
    assert!(!twice.status.success() && err(&twice).contains("two bonded bodies"), "{}", err(&twice));

    // Screw access depends on when it is driven: a driver from above reaches the core before the lid is on, not after.
    let fasteners = r#""fasteners":[
        {"name":"side","part":"cup","head":[20,0,15],"axis":[1,0,0],"tool_radius":3,"tool_length":10},
        {"name":"into_wall","part":"cup","head":[20,0,15],"axis":[-1,0,0],"tool_radius":3,"tool_length":10},
        {"name":"core_top_early","part":"core","head":[0,0,23],"axis":[0,0,1],"tool_radius":3,"tool_length":8},
        {"name":"core_top_late","part":"lid","head":[0,0,23],"axis":[0,0,1],"tool_radius":3,"tool_length":8}]"#;
    let r = run(&f, &format!("{{{fasteners}}}"));
    assert_eq!(r.status.code(), Some(3), "a blocked fastener fails the check: {}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    let fa = |n: &str| v["fasteners"].as_array().unwrap().iter().find(|p| p["name"] == n).unwrap();
    assert_eq!(fa("side")["accessible"], true, "{v}");
    assert_eq!(fa("into_wall")["accessible"], false);
    assert!(fa("into_wall")["blocked_by"].as_array().unwrap().iter().any(|p| p == "cup"));
    assert_eq!(fa("core_top_early")["accessible"], true, "driven before the lid is on: {v}");
    assert_eq!(fa("core_top_late")["accessible"], false);
    assert!(fa("core_top_late")["blocked_by"].as_array().unwrap().iter().any(|p| p == "lid"));
    assert!(v["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap().contains("no tool access")));

    // A sealed case with a core inside cannot be taken apart by straight slides: both are reported stuck.
    let sealed = scene("sealed.sculta", "case = box(40, 40, 40, at=(0, 0, 0), z0=-20) | hollow(3)\ncore = box(20, 20, 20, at=(0, 0, 0), z0=-10)");
    let r = run(&sealed, "{}");
    assert_eq!(r.status.code(), Some(3), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["ok"], false);
    let stuck: Vec<&str> = v["stuck"].as_array().unwrap().iter().map(|s| s["part"].as_str().unwrap()).collect();
    assert!(stuck.contains(&"core") && stuck.contains(&"case"), "{v}");
    assert_eq!(v["stuck"].as_array().unwrap().iter().find(|s| s["part"] == "core").unwrap()["blocked_by"][0], "case");

    // Every direction of a stuck part is reported with its blockers.
    let core = v["stuck"].as_array().unwrap().iter().find(|s| s["part"] == "core").unwrap();
    assert_eq!(core["directions"].as_array().unwrap().len(), 6, "{core}");
    assert!(core["directions"].as_array().unwrap().iter().all(|d| d["blockers"] == 1 && d["first"][0] == "case"), "{core}");

    // The same pair joined by a joint, with joint_release: the joint frees them, so the core is not locked in.
    let joined = r#"{"joint_release":true,"joints":{"joints":[{"name":"j","type":"revolute","parent":"case","child":"core","origin":[0,0,0],"axis":[0,0,1],"lower":-30,"upper":30}]}}"#;
    let r = run(&sealed, joined);
    assert_eq!(r.status.code(), Some(0), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["ok"], true, "{v}");
    // Without joint_release the joint changes nothing about blocking.
    let r = run(&sealed, &joined.replace("\"joint_release\":true,", ""));
    assert_eq!(r.status.code(), Some(3), "{}", err(&r));

    // A soft part anchored to what is within auto_fuse_mm of it: the core is 7 mm from the case wall, so 8 mm anchors it
    // and 2 mm does not; a soft_parts pattern that matches nothing is refused.
    let r = run(&sealed, r#"{"soft_parts":["co*"],"auto_fuse_mm":8}"#);
    assert_eq!(r.status.code(), Some(0), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["warnings"].to_string().contains("anchored pair"), "{v}");
    assert_eq!(run(&sealed, r#"{"soft_parts":["core"],"auto_fuse_mm":2}"#).status.code(), Some(3));
    assert!(!run(&sealed, r#"{"soft_parts":["ghost*"],"auto_fuse_mm":8}"#).status.success());

    // rigid_parts is soft_parts the other way round: everything not named is soft. articulate_mm lets two rigid parts
    // that lie that close pass (a joint); it needs rigid_parts, and rigid_parts cannot be combined with soft_parts.
    assert_eq!(run(&sealed, r#"{"rigid_parts":["case"],"auto_fuse_mm":8}"#).status.code(), Some(0));
    assert_eq!(run(&sealed, r#"{"rigid_parts":["case"],"auto_fuse_mm":2}"#).status.code(), Some(3));
    assert_eq!(run(&sealed, r#"{"rigid_parts":["case","core"],"articulate_mm":8}"#).status.code(), Some(0));
    assert_eq!(run(&sealed, r#"{"rigid_parts":["case","core"],"articulate_mm":2}"#).status.code(), Some(3));
    assert!(!run(&sealed, r#"{"articulate_mm":8}"#).status.success());
    assert!(!run(&sealed, r#"{"rigid_parts":["case"],"soft_parts":["core"],"auto_fuse_mm":8}"#).status.success());

    // A single part, an unknown part and a bad direction are refused. MCP carries it.
    let one = scene("one.sculta", "a = box(10, 10, 10)");
    assert!(!run(&one, "{}").status.success());
    assert!(!run(&f, r#"{"part_directions":{"ghost":[[0,0,1]]}}"#).status.success());
    assert!(!run(&f, r#"{"directions":[[0,0,0]]}"#).status.success());
    let m = run_mcp_calls(&[], &[("print_assembly", json!({"input": f.to_str().unwrap(), "unit": "mm"}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("free_directions"));
}

#[test]
fn test_scene_manifest_loads_parts_in_world_space_and_specs_select_by_tag() {
    let dir = TempDirGuard::new("manifest");
    std::fs::create_dir_all(&dir.path).unwrap();
    // Three parts, each file modelled about its own origin; the manifest places two of them and tags all three.
    let box_stl = |name: &str, size: f64| {
        std::fs::write(dir.join(name), export_mesh_bytes(&make_box(size, size, size, 1), "stl").unwrap()).unwrap();
    };
    box_stl("a.stl", 10.0);
    box_stl("b.stl", 12.0);
    box_stl("m.stl", 14.0);
    let manifest = dir.join("scene.json");
    std::fs::write(
        &manifest,
        r#"{"version":1,"units":"mm","parts":[
            {"name":"a","file":"a.stl","tags":["bone"]},
            {"name":"b","file":"b.stl","tags":["bone","spine"],"transform":[1,0,0,40, 0,1,0,0, 0,0,1,0, 0,0,0,1]},
            {"name":"m","file":"m.stl","tags":["soft"],"transform":[1,0,0,20, 0,1,0,0, 0,0,1,0, 0,0,0,1]}]}"#,
    )
    .unwrap();
    let mp = manifest.to_str().unwrap();
    let script = dir.join("scene.sculta");
    std::fs::write(&script, format!("load_manifest(\"{mp}\")")).unwrap();
    let sc = script.to_str().unwrap();
    let json_of = |r: &std::process::Output| -> Value { serde_json::from_slice(&r.stdout).unwrap_or_else(|e| panic!("{e}: {}{}", String::from_utf8_lossy(&r.stdout), String::from_utf8_lossy(&r.stderr))) };

    // Import: the transforms placed b and m; print_scene reads the tags and can write the scene back out as a manifest.
    let r = run_cli(&["scene", sc, "--unit", "mm", "--manifest", mp, "--manifest-out"], None);
    let v = json_of(&r);
    let part = |n: &str| v["parts"].as_array().unwrap().iter().find(|p| p["name"] == n).unwrap().clone();
    assert!((part("b")["min"][0].as_f64().unwrap() - 34.0).abs() < 1e-6, "{v}");
    assert!((part("m")["min"][0].as_f64().unwrap() - 13.0).abs() < 1e-6, "{v}");
    assert_eq!(v["tag_counts"], json!({"bone": 2, "soft": 1, "spine": 1}));
    assert_eq!(part("b")["tags"], json!(["bone", "spine"]));
    assert_eq!(v["manifest"]["parts"].as_array().unwrap().len(), 3);
    // A tag filter loads only those parts.
    std::fs::write(&script, format!("load_manifest(\"{mp}\", tag=\"bone\")")).unwrap();
    let only = json_of(&run_cli(&["scene", sc, "--unit", "mm", "--names-only"], None));
    assert_eq!(only["total_parts"], 2, "{only}");
    let missing = std::fs::write(&script, format!("load_manifest(\"{mp}\", tag=\"nope\")")).map(|()| run_cli(&["scene", sc, "--unit", "mm"], None)).unwrap();
    assert!(!missing.status.success() && String::from_utf8_lossy(&missing.stderr).contains("no part has the tag 'nope'"), "{}", String::from_utf8_lossy(&missing.stderr));
    std::fs::write(&script, format!("load_manifest(\"{mp}\")")).unwrap();

    // Parts all lying with a corner at the origin look like print-layout positions, and two the same size look like one part loaded twice.
    let layout = dir.join("layout.sculta");
    std::fs::write(&layout, "a = box(10, 10, 10, at=(5, 5, 5))\nb = box(12, 12, 12, at=(6, 6, 6))\nc = box(14, 14, 14, at=(7, 7, 7))\nd = box(16, 16, 16, at=(8, 8, 8))\ne = box(16, 16, 16, at=(8, 8, 8))").unwrap();
    let w = json_of(&run_cli(&["scene", layout.to_str().unwrap(), "--unit", "mm", "--names-only"], None))["warnings"].to_string();
    assert!(w.contains("print-layout") && w.contains("loaded twice") && w.contains("d = e"), "{w}");
    assert!(json_of(&run_cli(&["scene", sc, "--unit", "mm", "--names-only"], None)).get("warnings").is_none());

    // Specs select by tag: layers put the bone in before the soft part; an unknown tag, or a tag with no manifest, is refused.
    let spec = dir.join("spec.json");
    let plan = |body: &str| {
        std::fs::write(&spec, body).unwrap();
        run_cli(&["assembly", sc, "--spec", spec.to_str().unwrap(), "--unit", "mm"], None)
    };
    let r = plan(&format!(r##"{{"manifest":"{mp}","layers":[["#bone"],["#soft"]]}}"##));
    let v = json_of(&r);
    assert_eq!(v["ok"], true, "{v}");
    let order: Vec<&str> = v["order"].as_array().unwrap().iter().map(|s| s["part"].as_str().unwrap()).collect();
    assert_eq!(order.last(), Some(&"m"), "the soft part goes in after both bones: {v}");
    // Sub-assemblies: selectors (tags, here) that name no part of a group are not an error inside it.
    std::fs::write(
        &spec,
        format!(r##"{{"manifest":"{mp}","groups":{{"G":["#bone"]}},"rigid_parts":["#bone"],"auto_fuse_mm":1,"layers":[["#bone"],["#soft"]]}}"##),
    )
    .unwrap();
    let r = run_cli(&["assembly", sc, "--spec", spec.to_str().unwrap(), "--unit", "mm"], None);
    assert!(r.status.success(), "{}{}", String::from_utf8_lossy(&r.stdout), String::from_utf8_lossy(&r.stderr));
    // Each step also says where the part starts: minus its path in, clear of the whole scene's box.
    for step in v["order"].as_array().unwrap() {
        let (d, t, o) = (&step["move_in"], step["travel_mm"].as_f64().unwrap(), &step["start_offset_mm"]);
        assert!(t > 0.0, "{step}");
        for k in 0..3 {
            assert!((o[k].as_f64().unwrap() + d[k].as_f64().unwrap() * t).abs() < 1e-6, "{step}");
        }
    }
    // The tags can ride in a .glb instead of a sidecar file: node extras, written from the scene and read back.
    let mut sc3 = sculta_core::Scene::new();
    for (n, x, tag) in [("a", 0.0, "bone"), ("m", 30.0, "soft")] {
        let mut m = make_box(10.0, 10.0, 10.0, 1);
        m.translate(Vec3::new(x, 0.0, 0.0));
        sc3.set_part(n, m).unwrap();
        sc3.part_tags.insert(n.into(), vec![tag.into()]);
    }
    let glb = dir.join("tagged.glb");
    std::fs::write(&glb, sc3.export_scene_glb_bytes(true).unwrap()).unwrap();
    let r = plan(&format!(r##"{{"manifest":"{}","layers":[["#bone"],["#soft"]]}}"##, glb.to_str().unwrap()));
    assert!(r.status.success() || json_of(&r)["ok"] == true, "{}", String::from_utf8_lossy(&r.stderr));
    // A bonded body has one layer rank (its innermost member's), so a bone bonded to its soft part is not a layer inversion.
    let bonded_layers = dir.join("bl.sculta");
    std::fs::write(&bonded_layers, "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(6, 0, 0))\nc = box(10, 10, 10, at=(60, 0, 0))").unwrap();
    std::fs::write(&spec, r#"{"bonded":{"u":["a","b"]},"layers":[["a","c"],["b"]]}"#).unwrap();
    let v = json_of(&run_cli(&["assembly", bonded_layers.to_str().unwrap(), "--spec", spec.to_str().unwrap(), "--unit", "mm"], None));
    assert_eq!(v["ok"], true, "{v}");
    assert!(!v["warnings"].to_string().contains("layers below"), "{v}");
    let r = plan(&format!(r##"{{"manifest":"{mp}","rigid_parts":["#bonee"]}}"##));
    let e = String::from_utf8_lossy(&r.stderr).to_string();
    assert!(!r.status.success() && e.contains("no part has the tag 'bonee'") && e.contains("spine"), "{e}");
    let r = plan(r##"{"rigid_parts":["#bone"]}"##);
    assert!(!r.status.success() && String::from_utf8_lossy(&r.stderr).contains("no manifest was given"), "{}", String::from_utf8_lossy(&r.stderr));
}

fn json_of_release(r: &std::process::Output) -> Value {
    serde_json::from_slice(&r.stdout).unwrap_or_else(|e| panic!("{e}: {}{}", String::from_utf8_lossy(&r.stdout), String::from_utf8_lossy(&r.stderr)))
}

#[test]
fn test_release_layer_finds_the_film_the_shortfall_and_whether_the_gel_can_get_out() {
    let dir = TempDirGuard::new("release");
    let scene = |name: &str, body: &str| {
        let f = dir.join(name);
        std::fs::write(&f, body).unwrap();
        f.to_str().unwrap().to_string()
    };
    let spec = dir.join("spec.json");
    let run = |input: &str, body: &str| -> (std::process::Output, Value) {
        std::fs::write(&spec, body).unwrap();
        let r = run_cli(&["release", input, "--spec", spec.to_str().unwrap(), "--unit", "mm"], None);
        let v = serde_json::from_slice(&r.stdout).unwrap_or(Value::Null);
        (r, v)
    };
    let pair = r#"{"pairs":[["a","b"]],"removal":"flush"}"#;

    // Two faces 0.3 mm apart: a film of the face's area, one 0.2 mm layer of gel, open at its edges, nothing to fix.
    let gap = scene("gap.sculta", "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(10.3, 0, 0))");
    let (r, v) = run(&gap, pair);
    assert!(r.status.success(), "{v}");
    let p = &v["pairs"][0];
    assert!((p["film_area_mm2"].as_f64().unwrap() - 100.0).abs() < 1e-6 && (p["gel_volume_mm3"].as_f64().unwrap() - 20.0).abs() < 1e-6, "{v}");
    assert!(p["sealed"] == false && p["open_edge_samples"].as_u64().unwrap() > 0 && p["worst_shortfall_mm"] == 0.0, "{v}");

    // Touching faces leave no room for a layer: a shortfall of a whole layer and the move of b that fixes it; a check that fails.
    let touch = scene("touch.sculta", "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(10, 0, 0))");
    let (r, v) = run(&touch, pair);
    assert_eq!(r.status.code(), Some(3), "{v}");
    let p = &v["pairs"][0];
    assert!((p["worst_shortfall_mm"].as_f64().unwrap() - 0.2).abs() < 1e-6 && p["contact_area_mm2"].as_f64().unwrap() > 99.0, "{v}");
    assert!((p["suggest_shift_mm"][0].as_f64().unwrap() - 0.2).abs() < 1e-6, "{v}");

    // A ball shut in a socket: the film has no opening, so the gel could not be lost; a drain site through the wall is suggested.
    let ball = scene("ball.sculta", "a = box(20, 20, 20, at=(0, 0, 0)) | cut(sphere(5.3))\nb = sphere(5)");
    let (r, v) = run(&ball, pair);
    assert_eq!(r.status.code(), Some(3), "{v}");
    let p = &v["pairs"][0];
    assert_eq!(p["sealed"], true, "{v}");
    assert_eq!(p["suggest_drain"]["through"], "a", "{v}");
    let wall = p["suggest_drain"]["wall_mm"].as_f64().unwrap();
    assert!((3.0..6.0).contains(&wall), "{v}");
    assert!(v["warnings"].to_string().contains("sealed"), "{v}");

    // The same socket opened at the top is not sealed.
    let cup = scene("cup.sculta", "a = box(20, 20, 20, at=(0, 0, 0)) | cut(sphere(5.3)) | cut(box(20, 20, 12, at=(0, 0, 6)))\nb = sphere(5)");
    let (r, v) = run(&cup, pair);
    assert!(r.status.success() && v["pairs"][0]["sealed"] == false, "{v}");

    // Pairs come from a joint tree or from rigid parts close enough to articulate; an override changes one pair's layer.
    let joints = r#"{"joints":{"joints":[{"name":"j","type":"revolute","parent":"a","child":"b","origin":[5,0,0],"axis":[0,0,1],"lower":-10,"upper":10}]},"reach_mm":0.5,"overrides":[{"a":"b","b":"a","layer_mm":0.1}]}"#;
    let (_, v) = run(&gap, joints);
    assert_eq!(v["pairs"][0]["layer_mm"], 0.1, "{v}");
    assert!((v["pairs"][0]["gel_volume_mm3"].as_f64().unwrap() - 10.0).abs() < 1e-6, "{v}");
    let (_, v) = run(&gap, r#"{"rigid_parts":["a","b"],"articulate_mm":1}"#);
    assert_eq!(v["pairs"].as_array().unwrap().len(), 1, "{v}");
    let (r, _) = run(&gap, r#"{"rigid_parts":["a","b"]}"#);
    assert!(!r.status.success());
    let (r, _) = run(&gap, r#"{"pairs":[["a","ghost"]]}"#);
    assert!(!r.status.success());

    // The gel as a printable part: one layer thick against a's face, closed, with the volume the film promised; the files are written.
    let out = dir.join("gel");
    std::fs::write(&spec, pair).unwrap();
    let r = run_cli(&["release", &gap, "--spec", spec.to_str().unwrap(), "--unit", "mm", "--out-dir", out.to_str().unwrap()], None);
    let v = json_of_release(&r);
    let g = &v["pairs"][0]["gel_part"];
    assert!(g["watertight"] == true && g["pieces"] == 1, "{v}");
    assert!((g["volume_mm3"].as_f64().unwrap() - 20.0).abs() < 1e-6, "{v}");
    assert!(out.join("gel_a__b.stl").is_file() && out.join("release_gel.stl").is_file());
    let info = json_of_release(&run_cli(&["scene", out.join("gel_a__b.stl").to_str().unwrap(), "--unit", "mm"], None));
    let (lo, hi) = (info["min"][0].as_f64().unwrap(), info["max"][0].as_f64().unwrap());
    assert!((lo - 5.0).abs() < 1e-6 && (hi - 5.2).abs() < 1e-6, "gel sits on a's face and is one layer thick: {info}");
    // Touching parts have no room for gel: none is written, and with space_child the child comes out moved a layer away.
    std::fs::write(&spec, r#"{"pairs":[["a","b"]],"space_child":true,"removal":"flush"}"#).unwrap();
    let out2 = dir.join("gel2");
    run_cli(&["release", &touch, "--spec", spec.to_str().unwrap(), "--unit", "mm", "--out-dir", out2.to_str().unwrap()], None);
    assert!(!out2.join("gel_a__b.stl").exists() && out2.join("b_spaced.stl").is_file());
    let moved = json_of_release(&run_cli(&["scene", out2.join("b_spaced.stl").to_str().unwrap(), "--unit", "mm"], None));
    assert!((moved["min"][0].as_f64().unwrap() - 5.2).abs() < 1e-6, "{moved}");

    // MCP carries it, and writes only inside its roots when given out_dir.
    let m = run_mcp_calls(&[], &[("print_release", json!({"input": touch, "unit": "mm", "pairs": [["a", "b"]]}))]);
    assert!(!m[0].0, "{}", m[0].1);
    let v: Value = serde_json::from_str(&m[0].1).unwrap();
    assert_eq!(v["ok"], false);
}

#[test]
fn test_qa_regressions_for_release_start_offsets_layers_groups_and_manifest_roots() {
    let dir = TempDirGuard::new("qa_regress");
    std::fs::create_dir_all(&dir.path).unwrap();
    let scene = |name: &str, body: &str| {
        let f = dir.join(name);
        std::fs::write(&f, body).unwrap();
        f.to_str().unwrap().to_string()
    };
    let spec = dir.join("spec.json");
    let cli = |cmd: &str, input: &str, body: &str, extra: &[&str]| -> (std::process::Output, Value) {
        std::fs::write(&spec, body).unwrap();
        let mut args = vec![cmd, input, "--spec", spec.to_str().unwrap(), "--unit", "mm"];
        args.extend_from_slice(extra);
        let r = run_cli(&args, None);
        let v = serde_json::from_slice(&r.stdout).unwrap_or(Value::Null);
        (r, v)
    };
    let pair = r#"{"pairs":[["a","b"]],"removal":"flush"}"#;

    // The film is found whichever of the two parts is the big one (a big face has one centroid, far from a block touching its corner).
    let plate_first = scene("p1.sculta", "a = box(100, 100, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(45, 45, 10))");
    let plate_second = scene("p2.sculta", "b = box(100, 100, 10, at=(0, 0, 0))\na = box(10, 10, 10, at=(45, 45, 10))");
    for f in [&plate_first, &plate_second] {
        let (_, v) = cli("release", f, pair, &[]);
        let p = &v["pairs"][0];
        assert!(p["film_area_mm2"].as_f64().unwrap() >= 99.0 && p["worst_shortfall_mm"].as_f64().unwrap() > 0.19, "{v}");
    }
    // An overlap is reported with its depth, and the suggested shift clears it and leaves a layer.
    let over = scene("over.sculta", "a = box(10, 10, 10, at=(0, 0, 0))\nb = box(10, 10, 10, at=(8, 0, 0))");
    let (_, v) = cli("release", &over, pair, &[]);
    assert!((v["pairs"][0]["min_gap_mm"].as_f64().unwrap() + 2.0).abs() < 1e-6, "{v}");
    assert!((v["pairs"][0]["suggest_shift_mm"][0].as_f64().unwrap() - 2.2).abs() < 1e-6, "{v}");

    // A joint pair keeps its order: the child is the part that moves, whatever the names sort to.
    let jt = scene("jt.sculta", "zbase = box(10, 10, 10, at=(0, 0, 0))\nachild = box(10, 10, 10, at=(10, 0, 0))");
    let joints = r#"{"joints":{"joints":[{"name":"j","type":"revolute","parent":"zbase","child":"achild","origin":[5,0,0],"axis":[0,0,1],"lower":-10,"upper":10}]},"space_child":true,"removal":"flush"}"#;
    let out = dir.join("jt_out");
    let (_, v) = cli("release", &jt, joints, &["--out-dir", out.to_str().unwrap()]);
    assert_eq!(v["pairs"][0]["b"], "achild", "{v}");
    assert!(out.join("achild_spaced.stl").is_file() && !out.join("zbase_spaced.stl").exists());

    // Names that differ only in characters a file name cannot hold do not overwrite each other's gel.
    let twins = scene("twins.sculta", "c = box(10, 10, 10, at=(0, 0, 0))\nRib_001 = box(10, 10, 10, at=(10.3, 0, 0))\nRib_001_x = box(10, 10, 10, at=(-10.3, 0, 0))");
    let out = dir.join("twins_out");
    let (_, v) = cli("release", &twins, r#"{"pairs":[["Rib_001","c"],["Rib_001","c"]],"removal":"flush"}"#, &["--out-dir", out.to_str().unwrap()]);
    assert_eq!(v["pairs"].as_array().unwrap().len(), 1, "a repeated pair is one pair: {v}");
    let names = std::fs::read_dir(&out).unwrap().count();
    assert_eq!(names, 2, "one gel file and the combined one");

    // The same with names a script cannot hold: `Rib.001` and `Rib_001` give the same safe file name, so the second is numbered.
    for (f, x) in [("c.stl", 0.0), ("r1.stl", 10.3), ("r2.stl", -10.3)] {
        let mut m = make_box(10.0, 10.0, 10.0, 1);
        m.translate(Vec3::new(x, 0.0, 0.0));
        std::fs::write(dir.join(f), export_mesh_bytes(&m, "stl").unwrap()).unwrap();
    }
    let mf = scene("dots.json", r#"{"parts":[{"name":"c","file":"c.stl"},{"name":"Rib.001","file":"r1.stl"},{"name":"Rib_001","file":"r2.stl"}]}"#);
    let dots = scene("dots.sculta", &format!("load_manifest(\"{mf}\")"));
    let out = dir.join("dots_out");
    let (_, v) = cli("release", &dots, r#"{"pairs":[["Rib.001","c"],["Rib_001","c"]],"removal":"flush"}"#, &["--out-dir", out.to_str().unwrap()]);
    let files: Vec<String> = v["pairs"].as_array().unwrap().iter().map(|p| p["gel_part"]["file"].as_str().unwrap().to_string()).collect();
    assert_ne!(files[0], files[1], "{v}");
    assert!(out.join(&files[0]).is_file() && out.join(&files[1]).is_file());

    // A plan's start offsets clear the whole scene's box, not just the part's own height.
    let tall = scene("tall.sculta", "tall = box(10, 10, 10, at=(5, 5, 5))\nplate = box(10, 10, 2, at=(30, 5, 1))");
    let (_, v) = cli("assembly", &tall, "{}", &[]);
    for st in v["order"].as_array().unwrap() {
        let m = &st["move_in"];
        let z = if m[2].as_f64().unwrap() < -0.5 { st["start_offset_mm"][2].as_f64().unwrap() } else { 0.0 };
        if z != 0.0 {
            assert!(z >= 10.0 - 1e-9, "a part going in along -z starts above the scene's top (z=10): {st}");
        }
    }

    // Parts not listed in `layers` carry no preference: they do not jump ahead of a listed layer.
    let three = scene("three.sculta", "aa = box(10, 10, 10, at=(0, 0, 0))\nbb = box(10, 10, 10, at=(40, 0, 0))\ncc = box(10, 10, 10, at=(80, 0, 0))");
    let order = |body: &str| -> Vec<String> {
        let (_, v) = cli("assembly", &three, body, &[]);
        v["order"].as_array().unwrap().iter().map(|s| s["part"].as_str().unwrap().to_string()).collect()
    };
    let (listed, unlisted_first) = (order(r#"{"layers":[["aa"],["bb"]]}"#), order("{}"));
    let (ia, ib) = (listed.iter().position(|n| n == "aa").unwrap(), listed.iter().position(|n| n == "bb").unwrap());
    assert!(ia < ib, "the inner layer goes in first: {listed:?}");
    assert_eq!(unlisted_first.len(), 3);

    // Soft parts that touch still anchor to each other inside a group, as they do in the whole scene.
    let soft = scene("soft.sculta", "s1 = box(10, 10, 10, at=(5, 5, 5))\ns2 = box(10, 10, 10, at=(15.5, 5, 5))\nr = box(10, 10, 10, at=(60, 5, 5))");
    let anchored = |body: &str| -> bool {
        let (_, v) = cli("assembly", &soft, body, &[]);
        v["warnings"].to_string().contains("anchored pair")
    };
    assert!(anchored(r#"{"rigid_parts":["r"],"auto_fuse_mm":1}"#));
    assert!(anchored(r#"{"rigid_parts":["r"],"auto_fuse_mm":1,"groups":{"G":["s1","s2"]}}"#), "groups keep the anchoring");

    // Manifests are read only from inside the server's roots, and in the same way the other paths are.
    let root = dir.join("root");
    std::fs::create_dir_all(&root).unwrap();
    let outside = scene("outside_manifest.json", r#"{"parts":[{"name":"a","tags":["t"]}]}"#);
    std::fs::write(root.join("in.sculta"), "a = box(10, 10, 10, at=(0, 0, 0))").unwrap();
    let inside_manifest = root.join("m.json");
    std::fs::write(&inside_manifest, r#"{"parts":[{"name":"a","tags":["t"]}]}"#).unwrap();
    let input = root.join("in.sculta").to_str().unwrap().to_string();
    let calls = [
        ("print_scene", json!({"input": input, "unit": "mm", "manifest": outside})),
        ("print_scene", json!({"input": input, "unit": "mm", "manifest": inside_manifest.to_str().unwrap()})),
    ];
    let res = run_mcp_calls(&["--root", root.to_str().unwrap()], &calls);
    assert!(res[0].0 && res[0].1.contains("manifest path"), "{}", res[0].1);
    assert!(!res[1].0, "{}", res[1].1);
}

#[test]
fn test_skin_stretch_grows_with_the_bend_and_a_clear_skin_passes() {
    let dir = TempDirGuard::new("skin");
    let spec = dir.join("spec.json");
    let scene = dir.join("finger.sculta");
    // A hinge at x=0 about y, a sleeve over both links, and a thin patch lying on the distal link.
    std::fs::write(
        &scene,
        "proximal = box(30, 12, 12, at=(-15, 0, 0))\ndistal = box(30, 12, 12, at=(15, 0, 0))\n\
         sleeve = box(60, 16, 16, at=(0, 0, 0))\npatch = box(20, 12, 1, at=(20, 0, 6.5))",
    )
    .unwrap();
    let joints = r#""joints":{"joints":[{"name":"knuckle","type":"revolute","parent":"proximal","child":"distal","origin":[0,0,0],"axis":[0,1,0],"lower":0,"upper":90}]}"#;
    let run = |body: &str| {
        std::fs::write(&spec, body).unwrap();
        run_cli(&["skin", scene.to_str().unwrap(), "--spec", spec.to_str().unwrap(), "--unit", "mm"], None)
    };
    let err = |r: &std::process::Output| String::from_utf8_lossy(&r.stderr).to_string();

    // Over the hinge the skin stretches more the further it bends, so the default limits fail.
    let start = std::time::Instant::now();
    let r = run(&format!(r#"{{"skin":"sleeve","under":["proximal","distal"],{joints},"steps":6,"sample_mm":3}}"#));
    assert!(start.elapsed().as_secs_f64() < 30.0, "skin took {:?}", start.elapsed());
    assert_eq!(r.status.code(), Some(3), "{}", err(&r));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["ok"], false);
    let j = &v["joints"][0];
    let max: Vec<f64> = j["samples"].as_array().unwrap().iter().map(|s| s["max_ratio"].as_f64().unwrap()).collect();
    assert_eq!(max.len(), 7);
    assert!((max[0] - 1.0).abs() < 1e-9, "rest is unstretched: {max:?}");
    assert!(max.windows(2).all(|w| w[1] > w[0]), "stretch should grow with the angle: {max:?}");
    assert!(j["worst_stretch"]["at_value"].as_f64().unwrap() > 89.0);
    assert!(j["worst_bunch"]["ratio"].as_f64().unwrap() < 0.7);
    // The skin follows each link over its own end and has a blend zone over the joint.
    let anchors: Vec<&str> = v["anchors"].as_array().unwrap().iter().map(|a| a["part"].as_str().unwrap()).collect();
    assert_eq!(anchors, ["proximal", "distal"], "{v}");
    assert!(v["blend_zone"]["vertices"].as_u64().unwrap() > 0);
    let bz = &v["blend_zone"];
    assert!(bz["min"][0].as_f64().unwrap() < -1.0 && bz["max"][0].as_f64().unwrap() > 1.0, "{bz}");

    // Looser limits pass the same skin.
    let r = run(&format!(r#"{{"skin":"sleeve","under":["proximal","distal"],{joints},"steps":6,"sample_mm":3,"max_stretch":3,"min_ratio":0.05}}"#));
    assert!(r.status.success(), "{}{}", err(&r), String::from_utf8_lossy(&r.stdout));

    // A patch lying on the distal link rides it rigidly: its edges stay within a percent.
    let r = run(&format!(r#"{{"skin":"patch","under":["proximal","distal"],{joints},"steps":6,"sample_mm":3}}"#));
    assert!(r.status.success(), "{}{}", err(&r), String::from_utf8_lossy(&r.stdout));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["joints"][0]["worst_stretch"]["ratio"].as_f64().unwrap() < 1.02, "{v}");
    assert!(v["joints"][0]["worst_bunch"]["ratio"].as_f64().unwrap() > 0.98, "{v}");

    // suggest_cell: the patch's anchor zone on the distal link becomes a weave patch on the link's top face.
    let r = run(&format!(r#"{{"skin":"patch","under":["proximal","distal"],{joints},"steps":3,"sample_mm":3,"suggest_cell":4}}"#));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    let sb = &v["suggested_blends"][0];
    assert_eq!((sb["rigid"].as_str(), sb["soft"].as_str()), (Some("distal"), Some("patch")), "{v}");
    assert!(sb["at"]["normal"][2].as_f64().unwrap() > 0.9, "faces up toward the skin: {sb}");
    assert!((sb["at"]["point"][2].as_f64().unwrap() - 6.0).abs() < 0.3, "on the top face: {sb}");
    assert!(sb["size"][0].as_f64().unwrap() >= sb["size"][1].as_f64().unwrap() && sb["size"][1].as_f64().unwrap() >= 4.0, "{sb}");
    // A cell bigger than the zone gets no blend and a warning instead.
    let r = run(&format!(r#"{{"skin":"patch","under":["proximal","distal"],{joints},"steps":3,"sample_mm":3,"suggest_cell":40}}"#));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v.get("suggested_blends").is_none() && v["warnings"].to_string().contains("under one 40"), "{v}");
    assert!(!run(&format!(r#"{{"skin":"patch",{joints},"suggest_cell":0}}"#)).status.success());

    // Bad specs are refused: skin in the joint tree, unknown part, unknown joint, bad limits, too many samples.
    assert!(!run(&format!(r#"{{"skin":"distal",{joints}}}"#)).status.success());
    assert!(!run(&format!(r#"{{"skin":"ghost",{joints}}}"#)).status.success());
    assert!(!run(&format!(r#"{{"skin":"sleeve","joint":"ghost",{joints}}}"#)).status.success());
    assert!(!run(&format!(r#"{{"skin":"sleeve","max_stretch":0.5,{joints}}}"#)).status.success());
    assert!(!run(&format!(r#"{{"skin":"sleeve","sample_mm":0.01,"max_samples":1000,{joints}}}"#)).status.success());
    // MCP carries it.
    let m = run_mcp_calls(
        &[],
        &[("print_skin", json!({"input": scene.to_str().unwrap(), "unit": "mm", "skin": "patch", "steps": 3, "sample_mm": 4,
            "joints": {"joints": [{"name": "knuckle", "type": "revolute", "parent": "proximal", "child": "distal", "origin": [0, 0, 0], "axis": [0, 1, 0], "lower": 0, "upper": 90}]}}))],
    );
    assert!(!m[0].0, "{}", m[0].1);
    assert!(m[0].1.contains("worst_stretch"));
}

#[test]
fn test_thickness_cli_and_mcp_report_a_box_and_a_shelled_part() {
    let dir = TempDirGuard::new("thickness");
    let part = dir.join("slab.sculta");
    std::fs::write(&part, "slab = box(40, 20, 4, at=(0, 0, 0), z0=-2)").unwrap();
    let p = part.to_str().unwrap();
    let r = run_cli(&["thickness", p, "--cap", "30", "--below", "5", "--unit", "mm"], None);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let v: Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!((v["min_mm"].as_f64().unwrap() - 4.0).abs() < 0.6, "{v}");
    assert!(v["max_mm"].as_f64().unwrap() > 15.0, "{v}");
    assert!(v["voxel_mm"].as_f64().unwrap() > 0.0);
    assert!(v["below_count"].as_u64().unwrap() > 0);
    assert_eq!(v["thinnest"].as_array().unwrap().len(), 6);
    // Shell then measure through features + thickness (MCP).
    let m = run_mcp_calls(&[], &[("print_thickness", json!({"input": p, "unit": "mm", "cap": 30}))]);
    assert!(!m[0].0, "{}", m[0].1);
    assert!(!run_cli(&["thickness", p, "--cap", "0", "--unit", "mm"], None).status.success());
    let spec = dir.join("spec.json");
    std::fs::write(&spec, r#"{"ops":[{"op":"shell","t_start":1.0,"t_end":1.0},{"op":"wrap","thickness":1.0,"gap":0.5}]}"#).unwrap();
    let out = dir.join("o.stl");
    let f = run_cli(&["features", p, "--spec", spec.to_str().unwrap(), "--out", out.to_str().unwrap(), "--unit", "mm"], None);
    assert!(f.status.success(), "{}", String::from_utf8_lossy(&f.stderr));
    assert!(out.exists());
}

#[test]
fn test_mcp_rejects_a_misspelt_argument_instead_of_ignoring_it() {
    let r = run_mcp_calls(&[], &[("print_mass", json!({"input": "x = box(10, 10, 10)", "densty_g_cm3": 2.0}))]);
    assert!(r[0].0, "{}", r[0].1);
    assert!(r[0].1.contains("unknown argument 'densty_g_cm3'"), "{}", r[0].1);
}

/// The top-level keys named in a tool description's "Result: {...}" text.
fn promised_keys(desc: &str) -> Vec<String> {
    let body = desc.split("Result: {").nth(1).expect("a Result clause");
    let (mut depth, mut cur, mut keys) = (1, String::new(), Vec::new());
    let mut at_key = true;
    for c in body.chars() {
        match c {
            '{' | '[' | '(' => depth += 1,
            '}' | ']' | ')' => {
                depth -= 1;
                if depth == 0 {
                    break;
                }
            }
            ':' if depth == 1 && at_key => {
                keys.push(cur.trim().trim_end_matches('?').to_string());
                at_key = false;
            }
            ',' if depth == 1 => {
                if at_key && !cur.trim().is_empty() {
                    keys.push(cur.trim().trim_end_matches('?').to_string());
                }
                cur.clear();
                at_key = true;
                continue;
            }
            _ => {}
        }
        if at_key && depth == 1 && c != ':' {
            cur.push(c);
        }
    }
    if at_key && !cur.trim().is_empty() {
        keys.push(cur.trim().trim_end_matches('?').to_string());
    }
    keys.into_iter().map(|k| k.split_whitespace().next().unwrap_or("").to_string()).filter(|k| !k.is_empty()).collect()
}

#[test]
fn test_the_result_text_in_tool_descriptions_names_keys_the_tools_really_return() {
    let dir = TempDirGuard::new("returns");
    let scene = dir.join("arm.sculta");
    std::fs::write(&scene, "base = box(20, 20, 40, at=(0, 0, 0))\narm = box(100, 10, 10, at=(60, 0, 25))\nskin = box(60, 14, 14, at=(40, 0, 25))\n").unwrap();
    let s = scene.to_str().unwrap();
    let joints = json!({"joints": [{"name": "elbow", "type": "revolute", "parent": "base", "child": "arm", "origin": [10, 0, 20], "axis": [0, 1, 0], "lower": -90, "upper": 90}]});
    let mats = json!([{"name": "PLA", "parts": ["base", "arm"]}, {"name": "TPU", "parts": ["skin"], "soft": true}]);
    let calls = [
        ("print_scene", json!({"input": s, "unit": "mm"})),
        ("print_mass", json!({"input": s, "unit": "mm"})),
        ("print_joints", json!({"input": s, "unit": "mm", "joints": joints})),
        ("print_plan", json!({"input": s, "unit": "mm", "materials": mats})),
        ("print_assembly", json!({"input": s, "unit": "mm"})),
        ("print_diff", json!({"before": {"ok": true}, "after": {"ok": true}})),
        ("print_check", json!({"input": s, "unit": "mm"})),
    ];
    let tools = polished_tools();
    let results = run_mcp_calls(&[], &calls);
    for ((name, _), (is_err, text)) in calls.iter().zip(&results) {
        assert!(!is_err, "{name}: {text}");
        let v: Value = serde_json::from_str(text).unwrap_or_else(|e| panic!("{name} did not return JSON: {e}"));
        let desc = tools.iter().find(|t| t["name"] == *name).and_then(|t| t["description"].as_str()).unwrap();
        for k in promised_keys(desc) {
            // `?` keys are optional; the others must be there.
            if desc.contains(&format!("{k}?")) {
                continue;
            }
            assert!(v.get(&k).is_some(), "{name}: the description promises `{k}` and the result has {:?}", v.as_object().map(|o| o.keys().collect::<Vec<_>>()));
        }
    }
}

fn polished_tools() -> Vec<Value> {
    let mut child = Command::new(bin_path()).arg("--mcp").env_remove("SCULTA_MCP_ROOT").stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::null()).spawn().expect("spawn the server");
    let mut stdin = child.stdin.take().expect("stdin");
    let mut out = std::io::BufReader::new(child.stdout.take().expect("stdout"));
    stdin.write_all(b"{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}\n").expect("write");
    stdin.flush().expect("flush");
    let mut line = String::new();
    std::io::BufRead::read_line(&mut out, &mut line).expect("read");
    drop(stdin);
    let _ = child.wait();
    let v: Value = serde_json::from_str(line.trim()).expect("json");
    v["result"]["tools"].as_array().expect("tools").clone()
}
