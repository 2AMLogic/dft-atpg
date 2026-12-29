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

    replay(&scratch, &first, "pass:");
}

/// Replays the bench in `out` under Icarus Verilog, where it is installed,
/// and expects `report` of it.
fn replay(scratch: &Scratch, out: &Path, report: &str) {
    if oracle::available("iverilog") && oracle::available("vvp") {
        let replay = scratch.0.join("replay");
        let compile = Command::new("iverilog")
            .arg("-o")
            .arg(&replay)
            .arg(out.join("stitched.v"))
            .arg(out.join("testbench.v"))
            .output()
            .unwrap();
        assert!(compile.status.success(), "{compile:?}");
        let simulation = Command::new("vvp").arg("-N").arg(&replay).output().unwrap();
        assert!(simulation.status.success(), "{simulation:?}");
        assert!(
            String::from_utf8_lossy(&simulation.stdout).contains(report),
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

#[cfg(unix)]
#[test]
fn failure_to_open_a_new_output_directory_cleans_it_up() {
    use std::os::unix::fs::DirBuilderExt as _;

    let scratch = Scratch::new("lock-failure");
    let probe = scratch.0.join("no-read-permission");
    fs::DirBuilder::new().mode(0o300).create(&probe).unwrap();
    let can_open = fs::File::open(&probe).is_ok();
    fs::remove_dir(probe).unwrap();
    if can_open {
        // A privileged test runner can bypass the directory permissions.
        return;
    }

    let input = scratch.file("counter.v", COUNTER);
    let out = scratch.0.join("out");
    let output = Command::new("sh")
        .args(["-c", "umask 0477; exec \"$@\"", "sh"])
        .arg(env!("CARGO_BIN_EXE_dft-atpg"))
        .args(["--chains", "2", "--out-dir"])
        .arg(&out)
        .arg(input)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(5), "{output:?}");
    assert!(String::from_utf8_lossy(&output.stderr).contains("cannot lock"));
    assert!(!out.exists());
}

/// Provenance: original construction. A flip-flop clocked and fed by one
/// net, with and without a buffer reading that net; no expected values.
#[test]
fn capturing_the_clock_is_bad_input() {
    let direct = "module m (clk, q);\n input clk;\n output q;\n\
                  DFF a (.C(clk), .D(clk), .Q(q));\nendmodule\n";
    let read = "module m (clk, q, y);\n input clk;\n output q, y;\n\
                \\$_BUF_ b (.A(clk), .Y(y));\n DFF a (.C(clk), .D(clk), .Q(q));\nendmodule\n";
    let buffered = "module m (clk, q);\n input clk;\n output q;\n wire d;\n\
                    \\$_BUF_ b (.A(clk), .Y(d));\n DFF a (.C(clk), .D(d), .Q(q));\nendmodule\n";
    for (name, source) in [("direct", direct), ("read", read), ("buffered", buffered)] {
        for mode in [None, Some("loc"), Some("los")] {
            let name = format!("clock-{name}-{}", mode.unwrap_or("stuck-at"));
            check_failure(&name, source, "1", mode, 3);
        }
    }
}

/// Provenance: original construction. An unobserved flip-flop takes `a`,
/// and a buffer exposes the clock at the only output. The clock does not
/// reach the flip-flop's data pin.
#[test]
fn transition_modes_reject_a_clock_read_by_output_logic() {
    let source = "module m (clk, a, y);\n input clk, a;\n output y;\n wire q;\n\
                  DFF f (.C(clk), .D(a), .Q(q));\n BUF b (.A(clk), .Y(y));\nendmodule\n";
    for mode in ["loc", "los"] {
        let name = format!("clock-output-{mode}");
        check_failure(&name, source, "1", Some(mode), 3);
    }
}

/// Provenance: original construction. A flip-flop that holds its state has
/// no transition under launch on capture, so it has no detectable
/// transition fault.
#[test]
fn a_run_without_a_test_still_reports_coverage() {
    let source = "module m (clk, q);\n input clk;\n output q;\n\
                  DFF a (.C(clk), .D(q), .Q(q));\nendmodule\n";
    let scratch = Scratch::new("no-test");
    let input = scratch.file("hold.v", source);
    let out = scratch.0.join("out");
    let output = run("1", Some("loc"), &input, &out);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(names(&out), ARTIFACTS);

    let Ok(ParsedModule::Sequential(design)) = parse_structural_module(source) else {
        panic!("the module is sequential");
    };
    let coverage = TransitionFlow::new(design.netlist()).run();
    assert!(coverage.patterns().is_empty());
    assert_eq!(read(&out, "coverage.json"), coverage.coverage_json());
    let stil = read(&out, "patterns.stil");
    assert!(stil.contains("this document has 0 patterns"));
    assert!(!stil.contains("PatternBurst") && !stil.contains("Pattern \""));
    assert!(read(&out, "testbench.v").contains("replays 0 patterns"));
    replay(&scratch, &out, "pass: 0 patterns, 0 comparisons");
}

/// Writers of different designs into one directory leave the files of one.
#[test]
fn overlapping_writers_leave_one_run() {
    let other = "module m (clk, a, q);\n input clk, a;\n output q;\n wire d;\n\
                 \\$_NOT_ n (.A(a), .Y(d));\n DFF f (.C(clk), .D(d), .Q(q));\nendmodule\n";
    let scratch = Scratch::new("overlap");
    let inputs = [
        scratch.file("counter.v", COUNTER),
        scratch.file("other.v", other),
    ];
    let set = |dir: &Path| ARTIFACTS.map(|name| read(dir, name));
    let alone = [0, 1].map(|which| {
        let out = scratch.0.join(format!("alone-{which}"));
        assert!(run("1", None, &inputs[which], &out).status.success());
        set(&out)
    });

    let shared = scratch.0.join("shared");
    for _ in 0..10 {
        let writers: Vec<_> = (0..8)
            .map(|writer| {
                Command::new(env!("CARGO_BIN_EXE_dft-atpg"))
                    .args(["--chains", "1", "--out-dir"])
                    .arg(&shared)
                    .arg(&inputs[writer % 2])
                    .spawn()
                    .expect("the binary runs")
            })
            .collect();
        for mut writer in writers {
            assert!(writer.wait().unwrap().success());
        }
        assert_eq!(names(&shared), ARTIFACTS);
        assert!(alone.contains(&set(&shared)));
    }
}
