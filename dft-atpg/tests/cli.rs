//! Runs the `dft-atpg` binary on a small mapped counter.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use dft_atpg::atpg::{Flow, ShiftFlow, TransitionFlow};
use dft_atpg::scan::{parse_structural_module, Design, ParsedModule};

#[path = "common/oracle.rs"]
mod oracle;

const COUNTER: &str = include_str!("fixtures/counter.v");
const ARTIFACTS: [&str; 5] = [
    "chain_map.json",
    "coverage.json",
    "patterns.stil",
    "stitched.v",
    "testbench.v",
];

/// A fresh directory, removed when dropped.
struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let path =
            Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir(&path).expect("a new scratch directory");
        Self(path)
    }

    fn file(&self, name: &str, content: &str) -> PathBuf {
        let path = self.0.join(name);
        fs::write(&path, content).expect("a scratch file");
        path
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run(chains: &str, mode: Option<&str>, input: &Path, out: &Path) -> Output {
    let mut command = Command::new(env!("CARGO_BIN_EXE_dft-atpg"));
    command.args(["--chains", chains]);
    if let Some(mode) = mode {
        command.args(["--mode", mode]);
    }
    command.arg("--out-dir").arg(out).arg(input);
    command.output().expect("the binary runs")
}

/// The names in `dir`, sorted.
fn names(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = fs::read_dir(dir)
        .expect("a directory")
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    names
}

fn read(dir: &Path, name: &str) -> String {
    fs::read_to_string(dir.join(name)).expect("an artifact")
}

fn counter() -> Design {
    match parse_structural_module(COUNTER) {
        Ok(ParsedModule::Sequential(design)) => design,
        _ => panic!("the counter is sequential"),
    }
}

/// The coverage the library reports for `mode`.
fn library_coverage(mode: &str) -> String {
    let design = counter();
    let stitched = design.stitch(2).unwrap();
    match mode {
        "stuck-at" => Flow::new(&stitched.capture_netlist().unwrap())
            .run()
            .coverage_json(),
        "loc" => TransitionFlow::new(design.netlist()).run().coverage_json(),
        "los" => ShiftFlow::new(&design, &stitched)
            .unwrap()
            .run()
            .coverage_json(),
        other => panic!("unknown mode {other}"),
    }
}

fn check_mode(mode: &str, option: Option<&str>) {
    let scratch = Scratch::new(mode);
    let input = scratch.file("counter.v", COUNTER);
    let (first, second) = (scratch.0.join("first"), scratch.0.join("second"));
    for out in [&first, &second] {
        let output = run("2", option, &input, out);
        assert!(output.status.success(), "{output:?}");
        assert_eq!(names(out), ARTIFACTS);
    }
    for name in ARTIFACTS {
        assert_eq!(read(&first, name), read(&second, name), "{name}");
    }

    let stitched = counter().stitch(2).unwrap();
    assert_eq!(read(&first, "chain_map.json"), stitched.chain_map_json());
    assert_eq!(read(&first, "stitched.v"), stitched.verilog());
    assert_eq!(read(&first, "coverage.json"), library_coverage(mode));

    // Both replay formats hold the launch sequence of the mode.
    let stil = read(&first, "patterns.stil");
    assert_eq!(stil.contains("Call \"launch_capture\""), mode == "loc");
    assert_eq!(stil.contains("Call \"shift_launch\""), mode == "los");

    if oracle::available("iverilog") && oracle::available("vvp") {
        let replay = scratch.0.join("replay");
        let compile = Command::new("iverilog")
            .arg("-o")
            .arg(&replay)
            .arg(first.join("stitched.v"))
            .arg(first.join("testbench.v"))
            .output()
            .unwrap();
        assert!(compile.status.success(), "{compile:?}");
        let simulation = Command::new("vvp").arg("-N").arg(&replay).output().unwrap();
        assert!(simulation.status.success(), "{simulation:?}");
        assert!(
            String::from_utf8_lossy(&simulation.stdout).contains("pass:"),
            "{simulation:?}"
        );
    }
}

#[test]
fn stuck_at_is_the_default() {
    check_mode("stuck-at", None);
}

#[test]
fn launch_on_capture() {
    check_mode("loc", Some("loc"));
}

#[test]
fn launch_on_shift() {
    check_mode("los", Some("los"));
}

/// Fails on `source` with `code`, once with no output directory and once with
/// earlier outputs in it, and leaves both as they were.
fn check_failure(name: &str, source: &str, chains: &str, mode: Option<&str>, code: i32) {
    let scratch = Scratch::new(name);
    let input = scratch.file("input.v", source);

    let absent = scratch.0.join("absent");
    let output = run(chains, mode, &input, &absent);
    assert_eq!(output.status.code(), Some(code), "{output:?}");
    assert!(!absent.exists());

    let kept = scratch.0.join("kept");
    fs::create_dir(&kept).unwrap();
    for artifact in ARTIFACTS {
        fs::write(kept.join(artifact), "earlier").unwrap();
    }
    let output = run(chains, mode, &input, &kept);
    assert_eq!(output.status.code(), Some(code), "{output:?}");
    assert_eq!(names(&kept), ARTIFACTS);
    for artifact in ARTIFACTS {
        assert_eq!(read(&kept, artifact), "earlier");
    }
}

#[test]
fn malformed_verilog_is_bad_input() {
    check_failure("malformed", "module m (a; endmodule", "1", None, 3);
}

#[test]
fn more_chains_than_flip_flops_is_a_drc_rejection() {
    check_failure("chains", COUNTER, "4", None, 4);
}

#[test]
fn a_reset_is_bad_input_for_a_transition_mode() {
    let source = "module m (clk, rst, q);\n input clk, rst;\n output q;\n wire d;\n\
                  \\$_NOT_ n (.A(q), .Y(d));\n SDFF f (.C(clk), .R(rst), .D(d), .Q(q));\n\
                  endmodule\n";
    check_failure("reset-loc", source, "1", Some("loc"), 3);
    check_failure("reset-los", source, "1", Some("los"), 3);
}

#[test]
fn a_write_failure_part_way_restores_the_directory() {
    let scratch = Scratch::new("write-failure");
    let input = scratch.file("counter.v", COUNTER);
    let out = scratch.0.join("out");
    fs::create_dir(&out).unwrap();
    // Two files are replaced and one is new before the fourth, a directory,
    // stops the run.
    fs::write(out.join("stitched.v"), "earlier").unwrap();
    fs::write(out.join("patterns.stil"), "earlier").unwrap();
    fs::write(out.join("coverage.json"), "earlier").unwrap();
    fs::create_dir(out.join("testbench.v")).unwrap();

    let output = run("2", None, &input, &out);
    assert_eq!(output.status.code(), Some(5), "{output:?}");
    assert_eq!(
        names(&out),
        [
            "coverage.json",
            "patterns.stil",
            "stitched.v",
            "testbench.v"
        ]
    );
    for name in ["coverage.json", "patterns.stil", "stitched.v"] {
        assert_eq!(read(&out, name), "earlier");
    }
}
