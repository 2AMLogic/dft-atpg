//! `dft-atpg`: mapped sequential Verilog and a chain count in; stitched
//! netlist, chain map, STIL, testbench and coverage report out.

mod output;

use std::ffi::OsString;
use std::fmt;
use std::fs::File;
use std::io::Read as _;
use std::path::PathBuf;
use std::process::ExitCode;

use dft_atpg::atpg::{Flow, ShiftFlow, TransitionFlow};
use dft_atpg::export::{
    launch_on_capture, launch_on_shift, single_capture, Pattern, Stil, Testbench,
};
use dft_atpg::fault::Netlist;
use dft_atpg::scan::{parse_structural_module, Design, ParsedModule, Stitched};
use dft_atpg::sim::{LaunchOnShiftSimulator, TransitionSimulator};

const USAGE: &str = "\
Usage: dft-atpg --chains N [--mode MODE] --out-dir DIR INPUT.v

Inserts N scan chains into the mapped sequential module of INPUT.v, generates
tests and writes five files into DIR, which is created if only it is missing:
  stitched.v  chain_map.json  patterns.stil  testbench.v  coverage.json

Options:
  -c, --chains N     number of scan chains
  -o, --out-dir DIR  output directory; the five files are replaced
  -m, --mode MODE    stuck-at (default), loc (launch on capture)
                     or los (launch on shift)
  -h, --help         print this help

Exit status:
  0  success
  2  invalid command line
  3  bad input: unreadable, malformed or unsupported in the chosen mode
  4  scan design-rule check rejected the design
  5  an output could not be written
";

/// The largest source read, the limit of the Verilog reader.
const MAX_SOURCE_BYTES: u64 = 16 * 1024 * 1024;

/// Why the command failed, one variant per nonzero exit status.
#[derive(Debug)]
enum Failure {
    Usage(String),
    Input(String),
    Drc(String),
    Output(String),
}

impl Failure {
    fn code(&self) -> u8 {
        match self {
            Failure::Usage(_) => 2,
            Failure::Input(_) => 3,
            Failure::Drc(_) => 4,
            Failure::Output(_) => 5,
        }
    }
}

impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Failure::Usage(message) => write!(f, "{message}\n\n{USAGE}"),
            Failure::Input(message) => write!(f, "bad input: {message}"),
            Failure::Drc(message) => write!(f, "scan DRC rejected the design: {message}"),
            Failure::Output(message) => write!(f, "output failed: {message}"),
        }
    }
}

#[derive(Clone, Copy)]
enum Mode {
    StuckAt,
    LaunchOnCapture,
    LaunchOnShift,
}

struct Options {
    chains: usize,
    mode: Mode,
    out_dir: PathBuf,
    input: PathBuf,
}

/// Returns the options, or `None` if help was asked for.
fn options(mut args: impl Iterator<Item = OsString>) -> Result<Option<Options>, Failure> {
    let usage = |message: &str| Failure::Usage(message.to_owned());
    let (mut chains, mut mode, mut out_dir, mut input) = (None, None, None, None);
    while let Some(arg) = args.next() {
        let text = arg.to_str().unwrap_or_default();
        let mut value = || {
            args.next()
                .ok_or_else(|| Failure::Usage(format!("`{text}` needs a value")))
        };
        let repeated = match text {
            "-h" | "--help" => return Ok(None),
            "-c" | "--chains" => {
                let count = value()?
                    .to_str()
                    .and_then(|count| count.parse::<usize>().ok())
                    .ok_or_else(|| usage("the chain count must be a whole number"))?;
                chains.replace(count).is_some()
            }
            "-m" | "--mode" => {
                let chosen = match value()?.to_str() {
                    Some("stuck-at") => Mode::StuckAt,
                    Some("loc") => Mode::LaunchOnCapture,
                    Some("los") => Mode::LaunchOnShift,
                    _ => return Err(usage("the mode must be `stuck-at`, `loc` or `los`")),
                };
                mode.replace(chosen).is_some()
            }
            "-o" | "--out-dir" => out_dir.replace(PathBuf::from(value()?)).is_some(),
            _ if text.starts_with('-') => {
                return Err(Failure::Usage(format!("unknown option `{text}`")))
            }
            _ => input.replace(PathBuf::from(&arg)).is_some(),
        };
        if repeated {
            return Err(usage("an option or the input is given more than once"));
        }
    }
    Ok(Some(Options {
        chains: chains.ok_or_else(|| usage("missing `--chains`"))?,
        mode: mode.unwrap_or(Mode::StuckAt),
        out_dir: out_dir.ok_or_else(|| usage("missing `--out-dir`"))?,
        input: input.ok_or_else(|| usage("missing the input file"))?,
    }))
}

fn read_design(options: &Options) -> Result<Design, Failure> {
    let path = options.input.display();
    let unreadable = |error| Failure::Input(format!("cannot read {path}: {error}"));
    let mut source = String::new();
    File::open(&options.input)
        .map_err(unreadable)?
        .take(MAX_SOURCE_BYTES + 1)
        .read_to_string(&mut source)
        .map_err(unreadable)?;
    if source.len() as u64 > MAX_SOURCE_BYTES {
        return Err(Failure::Input(format!(
            "{path} exceeds {MAX_SOURCE_BYTES} bytes"
        )));
    }
    match parse_structural_module(&source)
        .map_err(|error| Failure::Input(format!("{path}:{error}")))?
    {
        ParsedModule::Sequential(design) => Ok(design),
        ParsedModule::Combinational {
            pre_cut_scan: true, ..
        } => Err(Failure::Input(format!(
            "{path}: `DFT_SCAN` cuts carry no clock; instantiate clocked flip-flop cells"
        ))),
        ParsedModule::Combinational { .. } => Err(Failure::Drc(
            "the module has no flip-flop to scan".to_owned(),
        )),
    }
}

/// Generates the tests of `mode` and returns them with their coverage JSON.
fn generate(
    mode: Mode,
    design: &Design,
    stitched: &Stitched,
    capture: &Netlist,
) -> Result<(Vec<Pattern>, String), Failure> {
    let input = |error: &dyn fmt::Display| Failure::Input(error.to_string());
    match mode {
        Mode::StuckAt => {
            let tests = Flow::new(capture).run();
            Ok((
                single_capture(stitched, capture, tests.patterns()),
                tests.coverage_json(),
            ))
        }
        Mode::LaunchOnCapture => {
            let netlist = design.netlist();
            // Refuses an unsupported design before any test is generated.
            launch_on_capture_supports(design, stitched)?;
            let tests = TransitionFlow::new(netlist).run();
            let reports = TransitionSimulator::with_faults(netlist, [])
                .simulate(tests.patterns())
                .map_err(|e| input(&e))?;
            let mut patterns = Vec::with_capacity(tests.patterns().len());
            for (batch, report) in tests.patterns().chunks(64).zip(&reports) {
                patterns.extend(
                    launch_on_capture(design, stitched, batch, report, false)
                        .map_err(|e| input(&e))?,
                );
            }
            Ok((patterns, tests.coverage_json()))
        }
        Mode::LaunchOnShift => {
            let tests = ShiftFlow::new(design, stitched)
                .map_err(|e| input(&e))?
                .run();
            let reports = LaunchOnShiftSimulator::with_faults(design, stitched, [])
                .map_err(|e| input(&e))?
                .simulate(tests.patterns())
                .map_err(|e| input(&e))?;
            let mut patterns = Vec::with_capacity(tests.patterns().len());
            for (batch, report) in tests.patterns().chunks(64).zip(&reports) {
                patterns.extend(
                    launch_on_shift(design, stitched, batch, report, false)
                        .map_err(|e| input(&e))?,
                );
            }
            Ok((patterns, tests.coverage_json()))
        }
    }
}

/// Runs the checks [`launch_on_capture`] makes of the design, on an empty
/// batch.
fn launch_on_capture_supports(design: &Design, stitched: &Stitched) -> Result<(), Failure> {
    let netlist = design.netlist();
    let zero = dft_atpg::sim::Pattern::new(vec![
        dft_atpg::sim::Tri::Zero;
        netlist.combinational_inputs().len()
    ]);
    let patterns = [zero];
    let reports = TransitionSimulator::with_faults(netlist, [])
        .simulate(&patterns)
        .map_err(|error| Failure::Input(error.to_string()))?;
    launch_on_capture(design, stitched, &patterns, &reports[0], false)
        .map(drop)
        .map_err(|error| Failure::Input(error.to_string()))
}

fn run(options: &Options) -> Result<(), Failure> {
    let design = read_design(options)?;
    let stitched = design
        .stitch(options.chains)
        .map_err(|diagnostics| Failure::Drc(diagnostics.to_string().trim_end().to_owned()))?;
    // Every mode models the clock apart from the data, so a design that
    // captures its clock is refused before any test is generated.
    let capture = stitched
        .capture_netlist()
        .map_err(|error| Failure::Input(error.to_string()))?;
    let (patterns, coverage) = generate(options.mode, &design, &stitched, &capture)?;
    // A run can find no detectable fault. Its coverage is still a result,
    // and both replay formats then say that they hold no test.
    let input = |error: &dyn fmt::Display| Failure::Input(error.to_string());
    let (stil, testbench) = if patterns.is_empty() {
        (
            Stil::without_patterns(&stitched).map_err(|e| input(&e))?,
            Testbench::without_patterns(&stitched),
        )
    } else {
        (
            Stil::new(&stitched, patterns.clone()).map_err(|e| input(&e))?,
            Testbench::new(&stitched, patterns).map_err(|e| input(&e))?,
        )
    };
    let (stil, testbench) = (stil.stil(), testbench.verilog());
    output::write_all(
        &options.out_dir,
        &options.input,
        &[
            ("stitched.v", stitched.verilog()),
            ("chain_map.json", stitched.chain_map_json()),
            ("patterns.stil", stil),
            ("testbench.v", testbench),
            ("coverage.json", coverage),
        ],
    )
    .map_err(Failure::Output)
}

fn main() -> ExitCode {
    let outcome = match options(std::env::args_os().skip(1)) {
        Ok(Some(options)) => run(&options),
        Ok(None) => {
            print!("{USAGE}");
            Ok(())
        }
        Err(failure) => Err(failure),
    };
    match outcome {
        Ok(()) => ExitCode::SUCCESS,
        Err(failure) => {
            eprintln!("dft-atpg: {failure}");
            ExitCode::from(failure.code())
        }
    }
}
