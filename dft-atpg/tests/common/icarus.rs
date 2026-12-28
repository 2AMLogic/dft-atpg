//! What the Icarus oracle tests share: the runner of the external
//! simulator and the placement of a fault site on the lines of a stitched
//! design. Written from scratch for this crate.
//!
//! Each test that needs it declares it with `#[path = "common/icarus.rs"]`.

// Every test binary compiles this module for itself and uses only part of
// it.
#![allow(dead_code)]

use std::collections::BTreeMap;
use std::fmt;
use std::fs::File;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

use dft_atpg::export::{Load, Pattern as ScanTest, Testbench};
use dft_atpg::fault::{
    Driver, FaultSite, GateId, GateKind, Netlist, PinId, ScanCellId, Sink, StuckAtFault,
};
use dft_atpg::scan::{Design, Stitched};

#[path = "oracle.rs"]
mod oracle;

/// How long one `iverilog` or `vvp` process may run before the test gives
/// up on it. The bound is there to stop a process that hangs, not to time
/// one that works.
pub const BUDGET: Duration = Duration::from_secs(60);

/// Names `fault`, a fault of the netlist of `design`, for a report.
pub fn describe(design: &Design, fault: StuckAtFault) -> String {
    let netlist = design.netlist();
    let site = match fault.site {
        FaultSite::Stem(net) => format!("the stem of {}", netlist.net_name(net)),
        FaultSite::Pin(pin) => {
            let read = netlist.pin(pin);
            let net = netlist.net_name(read.net);
            match read.sink {
                Sink::GateInput { gate, position } => format!(
                    "input {position} of {}, which reads {net}",
                    netlist.net_name(netlist.gate(gate).output())
                ),
                Sink::PrimaryOutput(_) => format!("the primary output {net}"),
                Sink::PseudoPrimaryOutput(cell) => format!(
                    "the data input of {}, which reads {net}",
                    design.flip_flop(cell).name()
                ),
            }
        }
    };
    format!("{site} stuck at {}", u8::from(fault.stuck_at))
}

/// What a faulted copy forces at one gate of the stitched design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Forced {
    /// The value the gate drives, whatever it reads.
    pub output: Option<bool>,
    /// The value the gate reads at an input position, whatever the net
    /// there holds.
    pub inputs: BTreeMap<usize, bool>,
}

pub fn constant(value: bool) -> &'static str {
    if value {
        "1'b1"
    } else {
        "1'b0"
    }
}

/// The expression of one gate over `operands`, in pin order, with the
/// operators of IEEE 1364 for the function documented on [`GateKind`].
pub fn expression(kind: GateKind, operands: &[&str]) -> String {
    let joined = |operator: &str| operands.join(operator);
    match kind {
        GateKind::Buf => operands[0].to_owned(),
        GateKind::Not => format!("~{}", operands[0]),
        GateKind::And => joined(" & "),
        GateKind::Nand => format!("~({})", joined(" & ")),
        GateKind::Or => joined(" | "),
        GateKind::Nor => format!("~({})", joined(" | ")),
        GateKind::Xor => joined(" ^ "),
        GateKind::Xnor => format!("~({})", joined(" ^ ")),
        GateKind::Mux => format!(
            "{} ? {} : {}",
            operands[GateKind::MUX_SELECT],
            operands[GateKind::MUX_DATA1],
            operands[GateKind::MUX_DATA0]
        ),
        GateKind::Tie0 => constant(false).to_owned(),
        GateKind::Tie1 => constant(true).to_owned(),
    }
}

/// The line that assigns the output of `gate`, with `forced` applied.
pub fn assignment(netlist: &Netlist, gate: GateId, forced: &Forced) -> String {
    let view = netlist.gate(gate);
    let value = match forced.output {
        Some(value) => constant(value).to_owned(),
        None => {
            let operands: Vec<&str> = view
                .inputs()
                .iter()
                .enumerate()
                .map(|(position, &net)| match forced.inputs.get(&position) {
                    Some(&value) => constant(value),
                    None => netlist.net_name(net),
                })
                .collect();
            expression(view.kind(), &operands)
        }
    };
    format!("  assign {} = {value};\n", netlist.net_name(view.output()))
}

/// The gate of `stitched` that `gate` of `design` became: the one that
/// drives the net of the same name, with the same function of the same
/// nets.
pub fn twin(design: &Design, stitched: &Stitched, gate: GateId) -> GateId {
    let (before, after) = (design.netlist(), stitched.design().netlist());
    let shape = |netlist: &Netlist, gate: GateId| {
        let view = netlist.gate(gate);
        let inputs: Vec<String> = view
            .inputs()
            .iter()
            .map(|&net| netlist.net_name(net).to_owned())
            .collect();
        (view.kind(), inputs)
    };
    let name = before.net_name(before.gate(gate).output());
    let driven = after
        .net_id(name)
        .unwrap_or_else(|| panic!("the stitched design has no net called {name}"));
    let Driver::Gate(twin) = after.driver(driven) else {
        panic!("no gate drives {name} in the stitched design");
    };
    assert_eq!(
        shape(before, gate),
        shape(after, twin),
        "the gate that drives {name} changed with scan insertion"
    );
    twin
}

/// The multiplexer scan insertion put in front of the flip-flop `cell` of
/// `design`: its input [`GateKind::MUX_DATA0`] is the read the data input
/// of the flip-flop made.
pub fn scan_multiplexer(design: &Design, stitched: &Stitched, cell: ScanCellId) -> GateId {
    let (before, after) = (design.netlist(), stitched.design().netlist());
    let name = design.flip_flop(cell).name();
    let scanned = after
        .scan_cells()
        .find(|&scanned| stitched.design().flip_flop(scanned).name() == name)
        .unwrap_or_else(|| panic!("the stitched design has no flip-flop called {name}"));
    let Driver::Gate(multiplexer) = after.driver(after.pin(after.scan_cell(scanned).d).net) else {
        panic!("no gate drives the data input of {name} in the stitched design");
    };
    let view = after.gate(multiplexer);
    let data = before.pin(before.scan_cell(cell).d).net;
    assert_eq!(
        (
            view.kind(),
            after.net_name(view.inputs()[GateKind::MUX_DATA0])
        ),
        (GateKind::Mux, before.net_name(data)),
        "the scan multiplexer of {name} does not pass its data input"
    );
    multiplexer
}

/// Returns what injects `fault`, a fault of the netlist of `design`, into
/// `stitched`: what is forced at each gate of the stitched design, by gate
/// index. Nothing is forced when no pin reads the site.
///
/// # Panics
///
/// Panics for a primary output pin that is not the only read of a gate
/// output: the port is the net, so no line of the module separates that
/// read from the others.
pub fn injection(
    design: &Design,
    stitched: &Stitched,
    fault: StuckAtFault,
) -> BTreeMap<usize, Forced> {
    let netlist = design.netlist();
    let mut forced: BTreeMap<usize, Forced> = BTreeMap::new();
    let mut drive = |gate: GateId| {
        let twin = twin(design, stitched, gate).index();
        forced.entry(twin).or_default().output = Some(fault.stuck_at);
    };
    let mut pins: Vec<PinId> = Vec::new();
    match fault.site {
        FaultSite::Stem(net) => match netlist.driver(net) {
            Driver::Gate(gate) => drive(gate),
            Driver::PrimaryInput(_) | Driver::PseudoPrimaryInput(_) => {
                pins.extend(netlist.fanout(net));
            }
        },
        FaultSite::Pin(pin) => pins.push(pin),
    }
    for pin in pins {
        let read = netlist.pin(pin);
        match read.sink {
            Sink::GateInput { gate, position } => {
                let twin = twin(design, stitched, gate).index();
                forced
                    .entry(twin)
                    .or_default()
                    .inputs
                    .insert(position as usize, fault.stuck_at);
            }
            Sink::PseudoPrimaryOutput(cell) => {
                let multiplexer = scan_multiplexer(design, stitched, cell).index();
                forced
                    .entry(multiplexer)
                    .or_default()
                    .inputs
                    .insert(GateKind::MUX_DATA0, fault.stuck_at);
            }
            Sink::PrimaryOutput(_) => match netlist.driver(read.net) {
                Driver::Gate(gate) if netlist.fanout(read.net) == [pin] => {
                    let twin = twin(design, stitched, gate).index();
                    forced.entry(twin).or_default().output = Some(fault.stuck_at);
                }
                _ => panic!(
                    "{} cannot be injected: the port is not the only read of a gate output",
                    describe(design, fault)
                ),
            },
        }
    }
    forced
}

/// Writes one line to standard error past the capture of the test
/// harness, so that a run of `cargo test` shows it.
pub fn announce(line: &str) {
    let mut text = line.to_owned();
    text.push('\n');
    // Nothing depends on the line being read.
    let _ = std::io::stderr().write_all(text.as_bytes());
}

/// The compiler and the runtime of a Verilog simulator, by the names they
/// are launched under, and how long one process of each may run.
#[derive(Clone, Copy, Debug)]
pub struct Simulator<'a> {
    pub compiler: &'a str,
    pub runtime: &'a str,
    pub compile_budget: Duration,
    pub run_budget: Duration,
}

/// Icarus Verilog.
pub const ICARUS: Simulator<'static> = Simulator {
    compiler: "iverilog",
    runtime: "vvp",
    compile_budget: BUDGET,
    run_budget: BUDGET,
};

/// How a replay ended, once it was compiled and ran to its end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Replay {
    /// The exit status of the runtime, or `None` when a signal ended it.
    pub status: Option<i32>,
    /// What the runtime wrote, standard output and standard error.
    pub output: String,
}

/// Why a replay has no end to report. Each of these fails the test that
/// asked for the replay.
#[derive(Debug)]
pub enum ReplayError {
    /// A binary could not be launched, or could not be waited for.
    Launch {
        program: String,
        error: std::io::Error,
    },
    /// The compiler refused the design or the bench.
    Compile { output: String },
    /// A process was still running when its budget ran out. It was killed.
    Timeout { program: String, budget: Duration },
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReplayError::Launch { program, error } => {
                write!(f, "cannot run `{program}`: {error}")
            }
            ReplayError::Compile { output } => {
                write!(f, "the design and its bench do not compile:\n{output}")
            }
            ReplayError::Timeout { program, budget } => {
                write!(f, "`{program}` was still running after {budget:?}")
            }
        }
    }
}

/// Counts the directories the process makes for its replays.
pub static REPLAYS: AtomicUsize = AtomicUsize::new(0);

/// A directory of its own for one replay, under the temporary directory
/// Cargo gives the integration tests.
pub fn scratch() -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "icarus-oracle-{}-{}",
        std::process::id(),
        REPLAYS.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("create a directory for the replay");
    dir
}

/// Runs `command`, launched as `program`, until it exits or `budget` runs
/// out, and returns its exit status with what it wrote. The output goes
/// through the file `log`, so a process that writes much never waits for
/// a reader. A process out of budget is killed; a helper it started
/// itself is not tracked and is left to end by its own means.
pub fn run(
    command: &mut Command,
    program: &str,
    log: &Path,
    budget: Duration,
) -> Result<(ExitStatus, String), ReplayError> {
    let launch = |error: std::io::Error| ReplayError::Launch {
        program: program.to_owned(),
        error,
    };
    let stdout = File::create(log).expect("create the log of the process");
    let stderr = stdout.try_clone().expect("share the log of the process");
    let mut child = command
        .stdin(Stdio::null())
        .stdout(stdout)
        .stderr(stderr)
        .spawn()
        .map_err(launch)?;
    let deadline = Instant::now() + budget;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline => {
                std::thread::sleep(Duration::from_millis(2));
            }
            ended => {
                // Out of budget, or the process cannot be waited for:
                // either way it must not outlive the test.
                let _ = child.kill();
                let _ = child.wait();
                return Err(match ended {
                    Err(error) => launch(error),
                    Ok(_) => ReplayError::Timeout {
                        program: program.to_owned(),
                        budget,
                    },
                });
            }
        }
    };
    let output = std::fs::read(log).expect("read the log of the process");
    Ok((status, String::from_utf8_lossy(&output).into_owned()))
}

impl Simulator<'_> {
    /// Compiles `design` with `bench` and runs the result to its end.
    pub fn replay(&self, design: &str, bench: &str) -> Result<Replay, ReplayError> {
        let dir = scratch();
        std::fs::write(dir.join("design.v"), design).expect("write the design");
        std::fs::write(dir.join("bench.v"), bench).expect("write the bench");
        let replay = self.replay_in(&dir);
        let removed = std::fs::remove_dir_all(&dir);
        // A replay that failed is reported as it failed, whatever became
        // of its directory.
        if replay.is_ok() {
            removed.expect("remove the directory of the replay");
        }
        replay
    }

    fn replay_in(&self, dir: &Path) -> Result<Replay, ReplayError> {
        let image = dir.join("replay.vvp");
        let (compiled, output) = run(
            Command::new(self.compiler)
                .arg("-o")
                .arg(&image)
                .arg(dir.join("design.v"))
                .arg(dir.join("bench.v")),
            self.compiler,
            &dir.join("compile.log"),
            self.compile_budget,
        )?;
        if !compiled.success() {
            return Err(ReplayError::Compile { output });
        }
        // `-N` makes `$stop` end the run with status 1. Without it the
        // runtime would wait for a command.
        let (ran, output) = run(
            Command::new(self.runtime).arg("-N").arg(&image),
            self.runtime,
            &dir.join("replay.log"),
            self.run_budget,
        )?;
        Ok(Replay {
            status: ran.code(),
            output,
        })
    }
}

/// Returns whether both binaries of Icarus Verilog are on `PATH`. The
/// first call that finds one absent says so on standard error. A binary
/// that is there and cannot be run is not a reason to skip.
pub fn have_icarus() -> bool {
    static FOUND: OnceLock<bool> = OnceLock::new();
    *FOUND.get_or_init(|| {
        for binary in [ICARUS.compiler, ICARUS.runtime] {
            if !oracle::available(binary) {
                announce(&format!(
                    "icarus oracle: skipped, `{binary}` is not on PATH"
                ));
                return false;
            }
        }
        true
    })
}

/// What the bench concluded about the design it was replayed on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Every response was the expected one and the bench finished.
    Passed,
    /// The bench stopped on a response that differs from the expected
    /// one.
    Mismatch,
}

/// Reads the verdict of the bench from the end of `replay`.
///
/// # Panics
///
/// Panics for an end that is neither: an exit status other than 0 and 1,
/// a death by signal, or a status that what the bench wrote contradicts.
pub fn verdict(replay: &Replay) -> Verdict {
    let passed = replay.output.contains("pass: ");
    let mismatch = replay.output.contains("mismatch: ");
    match (replay.status, passed, mismatch) {
        (Some(0), true, false) => Verdict::Passed,
        (Some(1), false, true) => Verdict::Mismatch,
        _ => panic!(
            "the replay ended neither in a pass nor in a mismatch: exit status {:?}\n{}",
            replay.status, replay.output
        ),
    }
}

/// Replays `bench` on `design` with Icarus Verilog and returns the
/// verdict. A replay with no end to report fails the test.
pub fn oracle(design: &str, bench: &str) -> Verdict {
    match ICARUS.replay(design, bench) {
        Ok(replay) => verdict(&replay),
        Err(error) => panic!("{error}"),
    }
}

/// A serial bench and a parallel one that judged a scan test differently,
/// with what each replay wrote.
#[derive(Debug)]
pub struct Disagreement {
    /// The test, numbered from 0 in the list given, the two benches
    /// judged differently, or `None` where the parallel bench stopped in
    /// its chain check and so judged no test.
    pub pattern: Option<usize>,
    /// What the replay of the serial bench wrote.
    pub serial: String,
    /// What the replay of the parallel bench wrote.
    pub parallel: String,
}

impl fmt::Display for Disagreement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.pattern {
            Some(pattern) => write!(f, "the benches judge pattern {pattern} differently"),
            None => write!(f, "the parallel bench stops in its chain check"),
        }?;
        write!(
            f,
            "\nserial bench:\n{}\nparallel bench:\n{}",
            self.serial, self.parallel
        )
    }
}

/// Where a replay of a bench that takes a list of tests stopped: `None`
/// where it finished, `Some(None)` where it stopped in a chain check and
/// `Some(Some(i))` where it stopped at the test `i` of the list, numbered
/// from 0.
fn stopped_at(replay: &Replay) -> Option<Option<usize>> {
    match verdict(replay) {
        Verdict::Passed => None,
        Verdict::Mismatch => Some(
            replay
                .output
                .lines()
                .find_map(|line| line.strip_prefix("mismatch: pattern "))
                .and_then(|rest| rest.split(' ').next())
                .map(|number| number.parse().expect("a pattern number")),
        ),
    }
}

/// Replays `tests` on `copy` with the serial bench and with the parallel
/// bench that keeps `kept` shift cycles, and returns whether the two
/// judge every test alike.
///
/// A bench stops at its first mismatch, so one replay of a list judges
/// the tests up to the one it stops at. The two benches are therefore
/// replayed on the tests neither has judged yet until both finish, and
/// each pair must stop at the same test or both finish: then every test
/// passed in one exactly when it passed in the other. A parallel bench
/// that stops in its chain check judges no test and disagrees.
pub fn forms_agree(
    copy: &str,
    stitched: &Stitched,
    tests: &[ScanTest],
    kept: usize,
) -> Result<(), Disagreement> {
    let replay = |load: Load, tests: &[ScanTest]| {
        let bench = Testbench::with_load(stitched, tests.to_vec(), load)
            .unwrap_or_else(|error| panic!("a scan test does not fit the design: {error}"));
        ICARUS
            .replay(copy, &bench.verilog())
            .unwrap_or_else(|error| panic!("{error}"))
    };
    let mut judged = 0;
    while judged < tests.len() {
        let rest = &tests[judged..];
        let serial = replay(Load::Serial, rest);
        let parallel = replay(Load::Parallel { kept_shifts: kept }, rest);
        let stopped = |replay: &Replay| stopped_at(replay).map(|at| at.map(|at| judged + at));
        match (stopped(&serial), stopped(&parallel)) {
            (None, None) => return Ok(()),
            (Some(Some(a)), Some(Some(b))) if a == b => judged = a + 1,
            (serial_stops, parallel_stops) => {
                let pattern = match (serial_stops, parallel_stops) {
                    (Some(None), _) | (_, Some(None)) => None,
                    (Some(Some(a)), Some(Some(b))) => Some(a.min(b)),
                    (Some(Some(a)), None) | (None, Some(Some(a))) => Some(a),
                    _ => unreachable!("both benches finished"),
                };
                return Err(Disagreement {
                    pattern,
                    serial: serial.output,
                    parallel: parallel.output,
                });
            }
        }
    }
    Ok(())
}

/// The good copy and every second faulty one of `copies`, which lists
/// the good copy first. A replay is one compile and one run of Icarus
/// Verilog, so a comparison that replays a copy once per failing pattern
/// keeps to this sample of the faulty ones: the direct set and read of a
/// parallel bench are the same on every copy, as a fault changes the
/// logic around the chains and not the chains.
pub fn every_other(copies: &[(String, String)]) -> Vec<&(String, String)> {
    copies
        .iter()
        .enumerate()
        .filter(|(index, _)| index % 2 == 0)
        .map(|(_, copy)| copy)
        .collect()
}
