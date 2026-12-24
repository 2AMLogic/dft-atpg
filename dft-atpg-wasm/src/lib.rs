//! Pure-`std` WebAssembly (`wasm32-wasip1`) workbench driver for `dft-atpg`.
//!
//! Accepts a delimited text request over stdin (`===SCAN_CHAINS===`,
//! `===COMPACT===`, `===VERILOG===`) and emits a bounded, deterministic JSON
//! report containing scan DRC status, balanced scan-chain map, collapsed
//! stuck-at fault table, per-pattern bit vectors and cumulative fault-drop
//! curve, stitched scan Verilog, and a self-checking IEEE 1364 Verilog replay
//! testbench.

pub mod json;
pub mod verilog_seq;

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use dft_atpg::atpg::{Aborted, Atpg, Fill, Flow, Outcome, Status, Summary};
use dft_atpg::export::{Expect, Pattern as ExportPattern, Testbench};
use dft_atpg::fault::{
    CollapsedFaults, Driver, FaultCoverage, FaultSite, GateKind, NetId, Netlist, NetlistBuilder,
    PinId, ScanCellId, Sink, StuckAtFault,
};
use dft_atpg::scan::{Design, Diagnostic, Diagnostics, Stitched};
use dft_atpg::sim::{BatchReport, FaultSimulator, Pattern, Tri};
use dft_atpg::verilog_name::is_plain_name;

use crate::json::JsonWriter;
use crate::verilog_seq::{parse_structural_module, ParsedModule};

/// Maximum stdin payload accepted by the WASI binary (2 MiB).
pub const MAX_STDIN_BYTES: usize = 2 * 1024 * 1024;

/// Maximum collapsed fault rows emitted in the JSON table.
pub const MAX_FAULT_ROWS: usize = 512;

/// Maximum pattern vectors emitted in the JSON pattern matrix.
pub const MAX_PATTERNS_EXPORTED: usize = 256;

/// Parsed workbench request options and Verilog source.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Request {
    pub scan_chains: usize,
    pub compact: bool,
    pub verilog: String,
}

/// Parses the delimited stdin payload:
///
/// ```text
/// ===SCAN_CHAINS===
/// 2
/// ===COMPACT===
/// 1
/// ===VERILOG===
/// module ...
/// ```
///
/// If no delimiter header is present, treats the entire input as Verilog with
/// `scan_chains = 2` and `compact = true`.
pub fn parse_request(input: &str) -> Result<Request, String> {
    if input.len() > MAX_STDIN_BYTES {
        return Err(format!(
            "request exceeds {} bytes ({} bytes received)",
            MAX_STDIN_BYTES,
            input.len()
        ));
    }

    let trimmed = input.trim_start();
    if !trimmed.starts_with("===") {
        if trimmed.is_empty() {
            return Err("Verilog input is empty".to_owned());
        }
        return Ok(Request {
            scan_chains: 2,
            compact: true,
            verilog: input.to_owned(),
        });
    }

    let mut scan_chains: usize = 2;
    let mut compact = true;
    let mut current_key: Option<&str> = None;
    let mut value_buf = String::new();
    let mut verilog: Option<String> = None;

    let mut offset = 0usize;
    for raw_line in input.split_inclusive('\n') {
        offset += raw_line.len();
        let line = raw_line.trim_end_matches(['\r', '\n']);
        if let Some(header) = line.strip_prefix("===").and_then(|s| s.strip_suffix("===")) {
            if let Some(prev) = current_key.take() {
                apply_header_value(prev, value_buf.trim(), &mut scan_chains, &mut compact)?;
                value_buf.clear();
            }
            if header == "VERILOG" {
                verilog = Some(input[offset..].to_owned());
                break;
            }
            current_key = Some(header);
        } else if current_key.is_some() {
            value_buf.push_str(line);
            value_buf.push('\n');
        }
    }

    if let Some(prev) = current_key.take() {
        apply_header_value(prev, value_buf.trim(), &mut scan_chains, &mut compact)?;
    }

    let verilog = verilog.ok_or_else(|| "missing `===VERILOG===` section".to_owned())?;
    if verilog.trim().is_empty() {
        return Err("Verilog source is empty".to_owned());
    }

    Ok(Request {
        scan_chains,
        compact,
        verilog,
    })
}

fn apply_header_value(
    key: &str,
    val: &str,
    scan_chains: &mut usize,
    compact: &mut bool,
) -> Result<(), String> {
    match key {
        "SCAN_CHAINS" => {
            *scan_chains = val
                .parse::<usize>()
                .map_err(|_| format!("invalid `SCAN_CHAINS` count `{val}`"))?;
        }
        "COMPACT" => {
            *compact = match val {
                "1" | "true" | "TRUE" | "yes" | "on" => true,
                "0" | "false" | "FALSE" | "no" | "off" => false,
                other => return Err(format!("invalid `COMPACT` flag `{other}`")),
            };
        }
        other => return Err(format!("unknown request section `{other}`")),
    }
    Ok(())
}

/// Runs scan DRC, full-scan stitching (when sequential flip-flops are present),
/// fault collapse, PODEM + CDCL-SAT ATPG, 64-way bit-parallel fault simulation,
/// and Verilog testbench generation, returning a JSON string.
pub fn run_workbench(stdin_payload: &str) -> String {
    match run_inner(stdin_payload) {
        Ok(json) => json,
        Err((kind, message)) => {
            let mut w = JsonWriter::new();
            w.raw("{");
            w.key("ok");
            w.bool(false);
            w.raw(",");
            w.key("error_kind");
            w.str(kind);
            w.raw(",");
            w.key("error");
            w.str(&message);
            w.raw("}");
            w.finish()
        }
    }
}

#[derive(Clone, Debug)]
struct InputMeta {
    name: String,
    kind: &'static str,
    flop: Option<String>,
    chain: Option<usize>,
    pos: Option<usize>,
}

#[derive(Clone, Debug)]
struct OutputMeta {
    name: String,
    kind: &'static str,
    flop: Option<String>,
    chain: Option<usize>,
    pos: Option<usize>,
}

struct AtpgArtifacts {
    faults: CollapsedFaults,
    patterns: Vec<Pattern>,
    statuses: Vec<Status>,
    summary: Summary,
    coverage: FaultCoverage,
    targets_evaluated: usize,
    uncompacted_cubes: usize,
    sat_fallbacks: u64,
    sat_detected: u64,
    batch_reports: Vec<BatchReport>,
    detecting_pattern: HashMap<StuckAtFault, usize>,
    newly_detected_per_pattern: Vec<usize>,
}

fn run_inner(stdin_payload: &str) -> Result<String, (&'static str, String)> {
    let req = parse_request(stdin_payload).map_err(|e| ("request_error", e))?;
    let parsed = parse_structural_module(&req.verilog).map_err(|e| ("verilog_error", e))?;

    match parsed {
        ParsedModule::Sequential(design) => run_sequential(&req, &design),
        ParsedModule::Combinational {
            module,
            netlist,
            pre_cut_scan,
        } => run_combinational(&req, &module, &netlist, pre_cut_scan),
    }
}

fn run_sequential(req: &Request, design: &Design) -> Result<String, (&'static str, String)> {
    match design.stitch(req.scan_chains) {
        Err(diagnostics) => Ok(write_drc_failure_json(req, design, &diagnostics)),
        Ok(stitched) => {
            let (capture_nl, input_meta, output_meta) =
                build_capture_netlist(design, &stitched).map_err(|e| ("netlist_error", e))?;
            let artifacts = execute_atpg(&capture_nl, req.compact);
            let testbench_verilog = build_scan_testbench(&stitched, &capture_nl, &artifacts)?;

            Ok(write_success_json(
                req,
                design.module(),
                "full_scan",
                &capture_nl,
                Some(&stitched),
                &input_meta,
                &output_meta,
                &artifacts,
                &stitched.verilog(),
                &stitched.chain_map_json(),
                &testbench_verilog,
            ))
        }
    }
}

fn run_combinational(
    req: &Request,
    module: &str,
    netlist: &Netlist,
    pre_cut_scan: bool,
) -> Result<String, (&'static str, String)> {
    let mode = if pre_cut_scan {
        "pre_cut_scan"
    } else {
        "combinational"
    };

    let mut input_meta = Vec::with_capacity(netlist.combinational_inputs().len());
    for &pi in netlist.primary_inputs() {
        input_meta.push(InputMeta {
            name: netlist.net_name(pi).to_owned(),
            kind: "PI",
            flop: None,
            chain: None,
            pos: None,
        });
    }
    for (idx, &ppi) in netlist.pseudo_primary_inputs().iter().enumerate() {
        input_meta.push(InputMeta {
            name: netlist.net_name(ppi).to_owned(),
            kind: "PPI",
            flop: Some(format!("scan_{idx}")),
            chain: Some(0),
            pos: Some(idx),
        });
    }

    let mut output_meta = Vec::with_capacity(netlist.combinational_outputs().len());
    for &po in netlist.primary_outputs() {
        output_meta.push(OutputMeta {
            name: netlist.net_name(netlist.pin(po).net).to_owned(),
            kind: "PO",
            flop: None,
            chain: None,
            pos: None,
        });
    }
    for (idx, &ppo) in netlist.pseudo_primary_outputs().iter().enumerate() {
        output_meta.push(OutputMeta {
            name: netlist.net_name(netlist.pin(ppo).net).to_owned(),
            kind: "PPO",
            flop: Some(format!("scan_{idx}")),
            chain: Some(0),
            pos: Some(idx),
        });
    }

    let artifacts = execute_atpg(netlist, req.compact);
    let netlist_verilog = render_combinational_verilog(module, netlist);
    let testbench_verilog = render_combinational_testbench(module, netlist, &artifacts);

    Ok(write_success_json(
        req,
        module,
        mode,
        netlist,
        None,
        &input_meta,
        &output_meta,
        &artifacts,
        &netlist_verilog,
        "",
        &testbench_verilog,
    ))
}

/// Extracts the capture-mode combinational [`Netlist`] from a validated
/// [`Stitched`] design (`scan_en = 0`, clock held steady, synchronous resets
/// lowered into functional data gates `<ff>_fd`).
fn build_capture_netlist(
    design: &Design,
    stitched: &Stitched,
) -> Result<(Netlist, Vec<InputMeta>, Vec<OutputMeta>), String> {
    let stitched_nl = stitched.design().netlist();
    let clock_net = stitched.design().flip_flop(ScanCellId(0)).clock().net;
    let orig_pi_count = design.netlist().primary_inputs().len();
    let orig_po_count = design.netlist().primary_outputs().len();

    let mut scan_mux_gates = HashSet::with_capacity(stitched_nl.num_scan_cells());
    let mut functional_d_nets = Vec::with_capacity(stitched_nl.num_scan_cells());

    for cell in stitched_nl.scan_cells() {
        let sd_net = stitched_nl.pin(stitched_nl.scan_cell(cell).d).net;
        let Driver::Gate(mux_id) = stitched_nl.driver(sd_net) else {
            return Err(
                "internal error: stitched flip-flop D input is not driven by scan mux".into(),
            );
        };
        let mux_gate = stitched_nl.gate(mux_id);
        scan_mux_gates.insert(mux_id);
        functional_d_nets.push(mux_gate.inputs()[GateKind::MUX_DATA0]);
    }

    let orig_pis = &stitched_nl.primary_inputs()[..orig_pi_count];
    let orig_pos = &stitched_nl.primary_outputs()[..orig_po_count];

    let clock_has_comb_reader = stitched_nl
        .gates()
        .filter(|g| !scan_mux_gates.contains(g))
        .any(|g| stitched_nl.gate(g).inputs().contains(&clock_net))
        || orig_pos
            .iter()
            .any(|&pin| stitched_nl.pin(pin).net == clock_net);

    let mut builder = NetlistBuilder::new();
    let mut net_map: HashMap<NetId, NetId> = HashMap::new();
    let mut map_net = |b: &mut NetlistBuilder, old: NetId| -> NetId {
        *net_map
            .entry(old)
            .or_insert_with(|| b.net(stitched_nl.net_name(old)))
    };

    let mut input_meta = Vec::new();
    for &pi in orig_pis {
        if pi == clock_net {
            continue;
        }
        let mapped = map_net(&mut builder, pi);
        builder.add_primary_input(mapped);
        input_meta.push(InputMeta {
            name: stitched_nl.net_name(pi).to_owned(),
            kind: "PI",
            flop: None,
            chain: None,
            pos: None,
        });
    }

    if clock_has_comb_reader {
        let mapped_clk = map_net(&mut builder, clock_net);
        builder.add_gate(GateKind::Tie0, mapped_clk, &[]);
    }

    let mut cell_chain_pos: Vec<(usize, usize)> = vec![(0, 0); stitched_nl.num_scan_cells()];
    for chain in stitched.chain_map().chains() {
        for (pos, &cell) in chain.flip_flops().iter().enumerate() {
            cell_chain_pos[cell.index()] = (chain.index(), pos);
        }
    }

    let mut ppo_meta = Vec::with_capacity(stitched_nl.num_scan_cells());
    for cell in stitched_nl.scan_cells() {
        let q_old = stitched_nl.scan_cell(cell).q;
        let d_old = functional_d_nets[cell.index()];
        let q_new = map_net(&mut builder, q_old);
        let d_new = map_net(&mut builder, d_old);
        builder.add_scan_cell(q_new, d_new);

        let ff_name = stitched.design().flip_flop(cell).name().to_owned();
        let (chain_idx, pos_idx) = cell_chain_pos[cell.index()];
        input_meta.push(InputMeta {
            name: stitched_nl.net_name(q_old).to_owned(),
            kind: "PPI",
            flop: Some(ff_name.clone()),
            chain: Some(chain_idx),
            pos: Some(pos_idx),
        });
        ppo_meta.push(OutputMeta {
            name: stitched_nl.net_name(d_old).to_owned(),
            kind: "PPO",
            flop: Some(ff_name),
            chain: Some(chain_idx),
            pos: Some(pos_idx),
        });
    }

    for gate_id in stitched_nl.gates() {
        if scan_mux_gates.contains(&gate_id) {
            continue;
        }
        let view = stitched_nl.gate(gate_id);
        let out_new = map_net(&mut builder, view.output());
        let in_new: Vec<NetId> = view
            .inputs()
            .iter()
            .map(|&n| map_net(&mut builder, n))
            .collect();
        builder.add_gate(view.kind(), out_new, &in_new);
    }

    let mut output_meta = Vec::with_capacity(orig_pos.len() + ppo_meta.len());
    for &po_pin in orig_pos {
        let po_old = stitched_nl.pin(po_pin).net;
        let po_new = map_net(&mut builder, po_old);
        builder.add_primary_output(po_new);
        output_meta.push(OutputMeta {
            name: stitched_nl.net_name(po_old).to_owned(),
            kind: "PO",
            flop: None,
            chain: None,
            pos: None,
        });
    }
    output_meta.extend(ppo_meta);

    let capture_nl = builder.build().map_err(|e| e.to_string())?;
    Ok((capture_nl, input_meta, output_meta))
}

fn execute_atpg(netlist: &Netlist, compact_enabled: bool) -> AtpgArtifacts {
    if compact_enabled {
        let test_set = Flow::new(netlist).fill(Fill::Random(0)).run();
        let patterns = test_set.patterns().to_vec();
        let statuses = test_set.statuses().to_vec();
        let summary = test_set.summary();
        let coverage = test_set.coverage();
        let counters = test_set.counters();
        let faults = test_set.faults().clone();

        let (batch_reports, detecting_pattern, newly_detected_per_pattern) =
            replay_for_curve(netlist, &patterns);

        AtpgArtifacts {
            faults,
            patterns,
            statuses,
            summary,
            coverage,
            targets_evaluated: counters.targets,
            uncompacted_cubes: counters.cubes,
            sat_fallbacks: counters.generator.sat_fallbacks,
            sat_detected: counters.generator.sat_detected,
            batch_reports,
            detecting_pattern,
            newly_detected_per_pattern,
        }
    } else {
        let faults = CollapsedFaults::new(netlist);
        let reps = faults.representatives();
        let mut drop_sim = FaultSimulator::with_faults(netlist, reps.iter().copied());
        let mut atpg = Atpg::new(netlist);
        let mut verdicts: Vec<Option<Status>> = vec![None; reps.len()];
        let mut patterns = Vec::new();
        let mut targets_evaluated = 0usize;

        for (index, &fault) in reps.iter().enumerate() {
            if drop_sim.detected(fault) {
                continue;
            }
            targets_evaluated += 1;
            match atpg.generate(fault) {
                Outcome::Detected(cube) => {
                    let filled = Pattern::new(
                        cube.values()
                            .iter()
                            .map(|&v| if v == Tri::One { Tri::One } else { Tri::Zero })
                            .collect::<Vec<_>>(),
                    );
                    let ok = drop_sim.simulate(std::slice::from_ref(&filled)).is_ok()
                        && drop_sim.detected(fault);
                    if ok {
                        patterns.push(filled);
                    } else {
                        verdicts[index] = Some(Status::Aborted(Aborted::UnverifiedModel));
                    }
                }
                Outcome::Redundant => verdicts[index] = Some(Status::Redundant),
                Outcome::Aborted(why) => verdicts[index] = Some(Status::Aborted(why)),
            }
        }

        let stats = atpg.statistics();
        let (batch_reports, detecting_pattern, newly_detected_per_pattern) =
            replay_for_curve(netlist, &patterns);

        let mut detected_count = 0usize;
        let mut redundant_count = 0usize;
        let mut aborted_count = 0usize;
        let mut statuses = Vec::with_capacity(reps.len());

        for (&fault, verdict) in reps.iter().zip(verdicts) {
            let status = if detecting_pattern.contains_key(&fault) {
                Status::Detected
            } else {
                verdict.unwrap_or(Status::Aborted(Aborted::UnverifiedModel))
            };
            match status {
                Status::Detected => detected_count += 1,
                Status::Redundant => redundant_count += 1,
                Status::Aborted(_) => aborted_count += 1,
            }
            statuses.push(status);
        }

        let summary = Summary {
            total_faults: faults.raw_count(),
            collapsed_faults: faults.collapsed_count(),
            detected: detected_count,
            redundant: redundant_count,
            aborted: aborted_count,
            pattern_count: patterns.len(),
        };
        let coverage = faults.coverage(|f| detecting_pattern.contains_key(&f));
        let uncompacted_cubes = patterns.len();

        AtpgArtifacts {
            faults,
            patterns,
            statuses,
            summary,
            coverage,
            targets_evaluated,
            uncompacted_cubes,
            sat_fallbacks: stats.sat_fallbacks,
            sat_detected: stats.sat_detected,
            batch_reports,
            detecting_pattern,
            newly_detected_per_pattern,
        }
    }
}

fn replay_for_curve(
    netlist: &Netlist,
    patterns: &[Pattern],
) -> (Vec<BatchReport>, HashMap<StuckAtFault, usize>, Vec<usize>) {
    let mut sim = FaultSimulator::new(netlist);
    let reports = sim
        .simulate(patterns)
        .expect("every generated pattern matches combinational_inputs length");
    let mut detecting_pattern = HashMap::with_capacity(sim.detections().len());
    let mut newly = vec![0usize; patterns.len()];
    for det in sim.detections() {
        detecting_pattern.insert(det.fault, det.pattern);
        if let Some(slot) = newly.get_mut(det.pattern) {
            *slot += 1;
        }
    }
    (reports, detecting_pattern, newly)
}

fn good_output_tri(reports: &[BatchReport], pat_idx: usize, out_idx: usize) -> Tri {
    let batch = &reports[pat_idx / 64];
    let lane = pat_idx % 64;
    batch.good_outputs[out_idx].lane(lane)
}

fn tri_to_expect(tri: Tri) -> Expect {
    match tri {
        Tri::Zero => Expect::Zero,
        Tri::One => Expect::One,
        Tri::Unknown => Expect::DontCare,
    }
}

fn build_scan_testbench(
    stitched: &Stitched,
    capture_nl: &Netlist,
    artifacts: &AtpgArtifacts,
) -> Result<String, (&'static str, String)> {
    if artifacts.patterns.is_empty() {
        return Ok(
            "// No detectable stuck-at faults generated test patterns for scan replay.\n"
                .to_owned(),
        );
    }

    let num_pis = capture_nl.primary_inputs().len();
    let num_pos = capture_nl.primary_outputs().len();
    let chain_lengths: Vec<usize> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|c| c.length())
        .collect();

    let mut export_patterns = Vec::with_capacity(artifacts.patterns.len());
    for (p_idx, pat) in artifacts.patterns.iter().enumerate() {
        let vals = pat.values();
        let inputs: Vec<bool> = vals[..num_pis].iter().map(|&v| v == Tri::One).collect();

        let mut load = Vec::with_capacity(chain_lengths.len());
        let mut ppi_cursor = num_pis;
        for &len in &chain_lengths {
            let chain_bits: Vec<bool> = vals[ppi_cursor..ppi_cursor + len]
                .iter()
                .map(|&v| v == Tri::One)
                .collect();
            load.push(chain_bits);
            ppi_cursor += len;
        }

        let outputs: Vec<Expect> = (0..num_pos)
            .map(|o| tri_to_expect(good_output_tri(&artifacts.batch_reports, p_idx, o)))
            .collect();

        let mut response = Vec::with_capacity(chain_lengths.len());
        let mut ppo_cursor = num_pos;
        for &len in &chain_lengths {
            let chain_resp: Vec<Expect> = (ppo_cursor..ppo_cursor + len)
                .map(|o| tri_to_expect(good_output_tri(&artifacts.batch_reports, p_idx, o)))
                .collect();
            response.push(chain_resp);
            ppo_cursor += len;
        }

        export_patterns.push(ExportPattern {
            name: format!("p{p_idx}"),
            load,
            inputs,
            outputs,
            response,
        });
    }

    let bench = Testbench::new(stitched, export_patterns)
        .map_err(|e| ("testbench_error", e.to_string()))?;
    Ok(bench.verilog())
}

#[derive(Clone, Debug)]
struct GroupedPort {
    base: String,
    width: usize,
    escaped: bool,
}

fn group_ports(names: &[String]) -> Vec<GroupedPort> {
    let mut groups: Vec<GroupedPort> = Vec::new();
    for name in names {
        if let Some((base, idx_part)) = name.rsplit_once('[') {
            if let Some(digits) = idx_part.strip_suffix(']') {
                if !base.is_empty()
                    && is_plain_name(base)
                    && !digits.is_empty()
                    && digits.bytes().all(|b| b.is_ascii_digit())
                {
                    if let Some(last) = groups.last_mut() {
                        if !last.escaped && last.base == base {
                            last.width += 1;
                            continue;
                        }
                    }
                    groups.push(GroupedPort {
                        base: base.to_owned(),
                        width: 1,
                        escaped: false,
                    });
                    continue;
                }
            }
        }
        groups.push(GroupedPort {
            base: name.clone(),
            width: 1,
            escaped: !is_plain_name(name),
        });
    }
    groups
}

fn fmt_ident(name: &str) -> String {
    if is_plain_name(name) {
        name.to_owned()
    } else {
        format!("\\{name} ")
    }
}

fn render_combinational_verilog(module: &str, netlist: &Netlist) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "// Levelized combinational gate netlist for `{module}` (no flip-flops; no scan chains inserted)."
    );
    let pi_names: Vec<String> = netlist
        .primary_inputs()
        .iter()
        .map(|&n| netlist.net_name(n).to_owned())
        .collect();
    let po_names: Vec<String> = netlist
        .primary_outputs()
        .iter()
        .map(|&p| netlist.net_name(netlist.pin(p).net).to_owned())
        .collect();
    let ppi_names: Vec<String> = netlist
        .pseudo_primary_inputs()
        .iter()
        .map(|&n| netlist.net_name(n).to_owned())
        .collect();
    let ppo_names: Vec<String> = netlist
        .pseudo_primary_outputs()
        .iter()
        .map(|&p| netlist.net_name(netlist.pin(p).net).to_owned())
        .collect();

    let mut all_inputs = pi_names;
    all_inputs.extend(ppi_names);
    let mut all_outputs = po_names;
    for ppo in ppo_names {
        if !all_outputs.contains(&ppo) && !all_inputs.contains(&ppo) {
            all_outputs.push(ppo);
        }
    }

    let in_groups = group_ports(&all_inputs);
    let out_groups = group_ports(&all_outputs);

    let mod_ident = fmt_ident(module);
    let mut header_ports = Vec::with_capacity(in_groups.len() + out_groups.len());
    for g in &in_groups {
        header_ports.push(fmt_ident(&g.base));
    }
    for g in &out_groups {
        header_ports.push(fmt_ident(&g.base));
    }
    let _ = writeln!(out, "module {mod_ident} ({});", header_ports.join(", "));

    for g in &in_groups {
        if g.width > 1 {
            let _ = writeln!(
                out,
                "  input wire [{}:0] {};",
                g.width - 1,
                fmt_ident(&g.base)
            );
        } else {
            let _ = writeln!(out, "  input wire {};", fmt_ident(&g.base));
        }
    }
    for g in &out_groups {
        if g.width > 1 {
            let _ = writeln!(
                out,
                "  output wire [{}:0] {};",
                g.width - 1,
                fmt_ident(&g.base)
            );
        } else {
            let _ = writeln!(out, "  output wire {};", fmt_ident(&g.base));
        }
    }

    // Map each vector bit name back to `base[pos]` for clean vector expressions.
    let mut bit_expr: HashMap<String, String> = HashMap::new();
    let mut register_groups = |raw_names: &[String], groups: &[GroupedPort]| {
        let mut cursor = 0usize;
        for g in groups {
            if g.width == 1 {
                bit_expr.insert(raw_names[cursor].clone(), fmt_ident(&g.base));
                cursor += 1;
            } else {
                for bit_idx in (0..g.width).rev() {
                    bit_expr.insert(
                        raw_names[cursor].clone(),
                        format!("{}[{bit_idx}]", fmt_ident(&g.base)),
                    );
                    cursor += 1;
                }
            }
        }
    };
    register_groups(&all_inputs, &in_groups);
    register_groups(&all_outputs, &out_groups);

    let mut internal_wires = Vec::new();
    for net in netlist.nets() {
        let raw = netlist.net_name(net);
        if raw == "1'b0" || raw == "1'b1" || bit_expr.contains_key(raw) {
            continue;
        }
        let expr = fmt_ident(raw);
        bit_expr.insert(raw.to_owned(), expr.clone());
        internal_wires.push(expr);
    }
    if !internal_wires.is_empty() {
        for w in &internal_wires {
            let _ = writeln!(out, "  wire {w};");
        }
    }
    out.push('\n');

    let expr_of = |net: NetId| -> String {
        let raw = netlist.net_name(net);
        if raw == "1'b0" || raw == "1'b1" {
            raw.to_owned()
        } else {
            bit_expr.get(raw).cloned().unwrap_or_else(|| fmt_ident(raw))
        }
    };

    for &gate_id in netlist.topological_order() {
        let gate = netlist.gate(gate_id);
        let out_raw = netlist.net_name(gate.output());
        if matches!(gate.kind(), GateKind::Tie0 | GateKind::Tie1)
            && (out_raw == "1'b0" || out_raw == "1'b1")
        {
            continue;
        }
        let lhs = expr_of(gate.output());
        let ins: Vec<String> = gate.inputs().iter().map(|&n| expr_of(n)).collect();
        let rhs = match gate.kind() {
            GateKind::Buf => ins[0].clone(),
            GateKind::Not => format!("~{}", ins[0]),
            GateKind::And => ins.join(" & "),
            GateKind::Nand => format!("~({})", ins.join(" & ")),
            GateKind::Or => ins.join(" | "),
            GateKind::Nor => format!("~({})", ins.join(" | ")),
            GateKind::Xor => ins.join(" ^ "),
            GateKind::Xnor => format!("~({})", ins.join(" ^ ")),
            GateKind::Mux => format!(
                "{} ? {} : {}",
                ins[GateKind::MUX_SELECT],
                ins[GateKind::MUX_DATA1],
                ins[GateKind::MUX_DATA0]
            ),
            GateKind::Tie0 => "1'b0".to_owned(),
            GateKind::Tie1 => "1'b1".to_owned(),
        };
        let _ = writeln!(out, "  assign {lhs} = {rhs};");
    }

    let _ = writeln!(out, "endmodule");
    out
}

fn render_combinational_testbench(
    module: &str,
    netlist: &Netlist,
    artifacts: &AtpgArtifacts,
) -> String {
    if artifacts.patterns.is_empty() {
        return "// No detectable stuck-at faults generated test patterns for combinational replay.\n"
            .to_owned();
    }

    let pi_names: Vec<String> = netlist
        .combinational_inputs()
        .iter()
        .map(|&n| netlist.net_name(n).to_owned())
        .collect();
    let po_names: Vec<String> = netlist
        .combinational_outputs()
        .iter()
        .map(|&p| netlist.net_name(netlist.pin(p).net).to_owned())
        .collect();

    let in_groups = group_ports(&pi_names);
    let out_groups = group_ports(&po_names);

    let tb_mod = if is_plain_name(module) {
        format!("{module}_tb")
    } else {
        "comb_replay_tb".to_owned()
    };

    let mut out = String::new();
    let _ = writeln!(
        out,
        "// Self-checking combinational ATPG replay testbench for `{module}`, written by dft-atpg."
    );
    let _ = writeln!(out, "//");
    let _ = writeln!(out, "// Compile with the combinational netlist and replay:");
    let _ = writeln!(out, "//   iverilog -o replay netlist.v {tb_mod}.v");
    let _ = writeln!(out, "//   vvp -N replay");
    let _ = writeln!(out, "module {tb_mod};");

    for (i, g) in in_groups.iter().enumerate() {
        if g.width > 1 {
            let _ = writeln!(out, "  reg [{}:0] tb_in_{i};", g.width - 1);
        } else {
            let _ = writeln!(out, "  reg tb_in_{i};");
        }
    }
    for (i, g) in out_groups.iter().enumerate() {
        if g.width > 1 {
            let _ = writeln!(out, "  wire [{}:0] tb_out_{i};", g.width - 1);
        } else {
            let _ = writeln!(out, "  wire tb_out_{i};");
        }
    }
    out.push('\n');

    let _ = writeln!(out, "  {} tb_dut (", fmt_ident(module));
    let total_conns = in_groups.len() + out_groups.len();
    let mut conn_idx = 0usize;
    for (i, g) in in_groups.iter().enumerate() {
        conn_idx += 1;
        let comma = if conn_idx < total_conns { "," } else { "" };
        let _ = writeln!(out, "    . {}(tb_in_{i}){comma}", fmt_ident(&g.base));
    }
    for (i, g) in out_groups.iter().enumerate() {
        conn_idx += 1;
        let comma = if conn_idx < total_conns { "," } else { "" };
        let _ = writeln!(out, "    . {}(tb_out_{i}){comma}", fmt_ident(&g.base));
    }
    let _ = writeln!(out, "  );\n");

    let _ = writeln!(out, "  initial begin");
    let mut comparisons = 0usize;
    for (p_idx, pat) in artifacts.patterns.iter().enumerate() {
        let _ = writeln!(out, "    // Pattern {p_idx}");
        let vals = pat.values();
        let mut in_cursor = 0usize;
        for (i, g) in in_groups.iter().enumerate() {
            let bits: String = vals[in_cursor..in_cursor + g.width]
                .iter()
                .map(|&v| if v == Tri::One { '1' } else { '0' })
                .collect();
            let _ = writeln!(out, "    tb_in_{i} = {}'b{bits};", g.width);
            in_cursor += g.width;
        }
        let _ = writeln!(out, "    #5;");
        let mut out_cursor = 0usize;
        for (i, g) in out_groups.iter().enumerate() {
            let slice_tris: Vec<Tri> = (out_cursor..out_cursor + g.width)
                .map(|o| good_output_tri(&artifacts.batch_reports, p_idx, o))
                .collect();
            out_cursor += g.width;
            if slice_tris.iter().all(|t| t.is_known()) {
                let bits: String = slice_tris
                    .iter()
                    .map(|&v| if v == Tri::One { '1' } else { '0' })
                    .collect();
                comparisons += 1;
                let _ = writeln!(out, "    if (tb_out_{i} !== {}'b{bits}) begin", g.width);
                let _ = writeln!(
                    out,
                    "      $display(\"mismatch: pattern {p_idx}: output `{}` expected {}'b{bits}, got %b\", tb_out_{i});",
                    g.base, g.width
                );
                let _ = writeln!(out, "      $stop;");
                let _ = writeln!(out, "    end");
            }
        }
    }
    let _ = writeln!(
        out,
        "    $display(\"pass: {} patterns, {} comparisons\");",
        artifacts.patterns.len(),
        comparisons
    );
    let _ = writeln!(out, "    $finish;");
    let _ = writeln!(out, "  end");
    let _ = writeln!(out, "endmodule");
    out
}

fn diagnostic_code(diag: &Diagnostic) -> &'static str {
    match diag {
        Diagnostic::NoFlipFlops => "NO_FLIP_FLOPS",
        Diagnostic::NotAnIdentifier { .. } => "NOT_AN_IDENTIFIER",
        Diagnostic::Keyword { .. } => "VERILOG_KEYWORD",
        Diagnostic::DuplicateFlipFlop { .. } => "DUPLICATE_FLIP_FLOP",
        Diagnostic::FallingEdgeClock { .. } => "FALLING_EDGE_CLOCK",
        Diagnostic::MultipleClocks { .. } => "MULTIPLE_CLOCKS",
        Diagnostic::GatedClock { .. } => "GATED_CLOCK",
        Diagnostic::AsynchronousControl { .. } => "ASYNCHRONOUS_CONTROL",
        Diagnostic::ReservedName { .. } => "RESERVED_SCAN_PORT",
        Diagnostic::NoChains => "NO_CHAINS",
        Diagnostic::TooManyChains { .. } => "TOO_MANY_CHAINS",
        _ => "DRC_VIOLATION",
    }
}

fn write_drc_failure_json(req: &Request, design: &Design, diagnostics: &Diagnostics) -> String {
    let nl = design.netlist();
    let mut w = JsonWriter::new();
    w.raw("{");
    w.key("ok");
    w.bool(true);
    w.raw(",");
    w.key("drc_failed");
    w.bool(true);
    w.raw(",");
    w.key("module");
    w.str(design.module());
    w.raw(",");
    w.key("mode");
    w.str("full_scan");
    w.raw(",");
    w.key("options");
    w.raw("{");
    w.key("scan_chains");
    w.usize(req.scan_chains);
    w.raw(",");
    w.key("compact");
    w.bool(req.compact);
    w.raw("},");

    write_netlist_stats(&mut w, nl, design.flip_flops().len());
    w.raw(",");

    w.key("scan_drc");
    w.raw("{");
    w.key("applicable");
    w.bool(true);
    w.raw(",");
    w.key("status");
    w.str("FAIL");
    w.raw(",");
    w.key("requested_chains");
    w.usize(req.scan_chains);
    w.raw(",");
    w.key("clock_net");
    w.null();
    w.raw(",");
    w.key("shift_cycles");
    w.usize(0);
    w.raw(",");
    w.key("total_violations");
    w.usize(diagnostics.total());
    w.raw(",");
    w.key("truncated_violations");
    w.usize(diagnostics.truncated());
    w.raw(",");
    w.key("diagnostics");
    w.raw("[");
    for (idx, d) in diagnostics.reported().iter().enumerate() {
        if idx > 0 {
            w.raw(",");
        }
        w.raw("{");
        w.key("code");
        w.str(diagnostic_code(d));
        w.raw(",");
        w.key("message");
        w.str(&d.to_string());
        w.raw("}");
    }
    w.raw("],");
    w.key("chains");
    w.raw("[]},");

    w.key("summary");
    w.null();
    w.raw(",");
    w.key("inputs");
    w.raw("[],");
    w.key("outputs");
    w.raw("[],");
    w.key("patterns");
    w.raw("[],");
    w.key("patterns_truncated");
    w.bool(false);
    w.raw(",");
    w.key("faults");
    w.raw("[],");
    w.key("faults_truncated");
    w.bool(false);
    w.raw(",");
    w.key("stitched_verilog");
    w.str(&format!(
        "// Scan stitching halted: Design::drc reported {} violation(s).\n// Resolve the clock/reset violations above and re-run.\n",
        diagnostics.total()
    ));
    w.raw(",");
    w.key("chain_map_json");
    w.str("");
    w.raw(",");
    w.key("testbench_verilog");
    w.str("// Self-checking scan replay testbench unavailable until scan DRC passes.\n");
    w.raw("}");
    w.finish()
}

#[allow(clippy::too_many_arguments)]
fn write_success_json(
    req: &Request,
    module: &str,
    mode: &str,
    netlist: &Netlist,
    stitched: Option<&Stitched>,
    input_meta: &[InputMeta],
    output_meta: &[OutputMeta],
    artifacts: &AtpgArtifacts,
    stitched_verilog: &str,
    chain_map_json: &str,
    testbench_verilog: &str,
) -> String {
    let mut w = JsonWriter::new();
    w.raw("{");
    w.key("ok");
    w.bool(true);
    w.raw(",");
    w.key("drc_failed");
    w.bool(false);
    w.raw(",");
    w.key("module");
    w.str(module);
    w.raw(",");
    w.key("mode");
    w.str(mode);
    w.raw(",");
    w.key("options");
    w.raw("{");
    w.key("scan_chains");
    w.usize(req.scan_chains);
    w.raw(",");
    w.key("compact");
    w.bool(req.compact);
    w.raw("},");

    write_netlist_stats(&mut w, netlist, netlist.num_scan_cells());
    w.raw(",");

    // Scan DRC & balanced chain map
    w.key("scan_drc");
    w.raw("{");
    if let Some(st) = stitched {
        let st_design = st.design();
        let st_nl = st_design.netlist();
        let clk_name = st_nl.net_name(st_design.flip_flop(ScanCellId(0)).clock().net);
        let cmap = st.chain_map();
        w.key("applicable");
        w.bool(true);
        w.raw(",");
        w.key("status");
        w.str("PASS");
        w.raw(",");
        w.key("requested_chains");
        w.usize(cmap.num_chains());
        w.raw(",");
        w.key("clock_net");
        w.str(clk_name);
        w.raw(",");
        w.key("shift_cycles");
        w.usize(cmap.shift_cycles());
        w.raw(",");
        w.key("total_violations");
        w.usize(0);
        w.raw(",");
        w.key("truncated_violations");
        w.usize(0);
        w.raw(",");
        w.key("diagnostics");
        w.raw("[],");
        w.key("chains");
        w.raw("[");
        for (c_idx, chain) in cmap.chains().iter().enumerate() {
            if c_idx > 0 {
                w.raw(",");
            }
            w.raw("{");
            w.key("index");
            w.usize(chain.index());
            w.raw(",");
            w.key("scan_in");
            w.str(&format!("scan_in[{}]", chain.index()));
            w.raw(",");
            w.key("scan_out");
            w.str(&format!("scan_out[{}]", chain.index()));
            w.raw(",");
            w.key("length");
            w.usize(chain.length());
            w.raw(",");
            w.key("flops");
            w.raw("[");
            for (f_idx, &cell) in chain.flip_flops().iter().enumerate() {
                if f_idx > 0 {
                    w.raw(",");
                }
                w.str(st_design.flip_flop(cell).name());
            }
            w.raw("],");
            w.key("q_nets");
            w.raw("[");
            for (f_idx, &cell) in chain.flip_flops().iter().enumerate() {
                if f_idx > 0 {
                    w.raw(",");
                }
                w.str(st_nl.net_name(st_nl.scan_cell(cell).q));
            }
            w.raw("]}");
        }
        w.raw("]");
    } else {
        w.key("applicable");
        w.bool(false);
        w.raw(",");
        w.key("status");
        w.str("SKIPPED_COMBINATIONAL");
        w.raw(",");
        w.key("requested_chains");
        w.usize(req.scan_chains);
        w.raw(",");
        w.key("clock_net");
        w.null();
        w.raw(",");
        w.key("shift_cycles");
        w.usize(0);
        w.raw(",");
        w.key("total_violations");
        w.usize(0);
        w.raw(",");
        w.key("truncated_violations");
        w.usize(0);
        w.raw(",");
        w.key("diagnostics");
        w.raw("[],");
        w.key("chains");
        w.raw("[]");
    }
    w.raw("},");

    // Summary
    let sum = artifacts.summary;
    w.key("summary");
    w.raw("{");
    w.key("total_faults");
    w.usize(sum.total_faults);
    w.raw(",");
    w.key("collapsed_faults");
    w.usize(sum.collapsed_faults);
    w.raw(",");
    w.key("collapse_ratio_pct");
    w.f64_4(artifacts.faults.retention_ratio() * 100.0);
    w.raw(",");
    w.key("inferred_raw_detected");
    w.usize(artifacts.coverage.inferred_raw_detections);
    w.raw(",");
    w.key("detected");
    w.usize(sum.detected);
    w.raw(",");
    w.key("redundant");
    w.usize(sum.redundant);
    w.raw(",");
    w.key("aborted");
    w.usize(sum.aborted);
    w.raw(",");
    w.key("fault_coverage_pct");
    w.f64_4(sum.fault_coverage_pct());
    w.raw(",");
    w.key("test_efficiency_pct");
    w.f64_4(sum.test_efficiency_pct());
    w.raw(",");
    w.key("pattern_count");
    w.usize(sum.pattern_count);
    w.raw(",");
    w.key("uncompacted_cubes");
    w.usize(artifacts.uncompacted_cubes);
    w.raw(",");
    w.key("targets_evaluated");
    w.usize(artifacts.targets_evaluated);
    w.raw(",");
    w.key("sat_fallbacks");
    w.u64(artifacts.sat_fallbacks);
    w.raw(",");
    w.key("sat_detected");
    w.u64(artifacts.sat_detected);
    w.raw("},");

    // Inputs metadata
    w.key("inputs");
    w.raw("[");
    for (idx, inp) in input_meta.iter().enumerate() {
        if idx > 0 {
            w.raw(",");
        }
        w.raw("{");
        w.key("name");
        w.str(&inp.name);
        w.raw(",");
        w.key("kind");
        w.str(inp.kind);
        w.raw(",");
        w.key("flop");
        match &inp.flop {
            Some(f) => w.str(f),
            None => w.null(),
        }
        w.raw(",");
        w.key("chain");
        match inp.chain {
            Some(c) => w.usize(c),
            None => w.null(),
        }
        w.raw(",");
        w.key("pos");
        match inp.pos {
            Some(p) => w.usize(p),
            None => w.null(),
        }
        w.raw("}");
    }
    w.raw("],");

    // Outputs metadata
    w.key("outputs");
    w.raw("[");
    for (idx, outp) in output_meta.iter().enumerate() {
        if idx > 0 {
            w.raw(",");
        }
        w.raw("{");
        w.key("name");
        w.str(&outp.name);
        w.raw(",");
        w.key("kind");
        w.str(outp.kind);
        w.raw(",");
        w.key("flop");
        match &outp.flop {
            Some(f) => w.str(f),
            None => w.null(),
        }
        w.raw(",");
        w.key("chain");
        match outp.chain {
            Some(c) => w.usize(c),
            None => w.null(),
        }
        w.raw(",");
        w.key("pos");
        match outp.pos {
            Some(p) => w.usize(p),
            None => w.null(),
        }
        w.raw("}");
    }
    w.raw("],");

    // Patterns & cumulative fault-drop curve
    let total_patterns = artifacts.patterns.len();
    let exported_patterns = total_patterns.min(MAX_PATTERNS_EXPORTED);
    let num_outputs = netlist.combinational_outputs().len();
    let mut cumulative = 0usize;

    w.key("patterns");
    w.raw("[");
    for (p_idx, pat) in artifacts
        .patterns
        .iter()
        .enumerate()
        .take(exported_patterns)
    {
        if p_idx > 0 {
            w.raw(",");
        }
        let bits: String = pat
            .values()
            .iter()
            .map(|&v| match v {
                Tri::Zero => '0',
                Tri::One => '1',
                Tri::Unknown => 'X',
            })
            .collect();
        let outs: String = (0..num_outputs)
            .map(
                |o| match good_output_tri(&artifacts.batch_reports, p_idx, o) {
                    Tri::Zero => '0',
                    Tri::One => '1',
                    Tri::Unknown => 'X',
                },
            )
            .collect();
        let newly = artifacts.newly_detected_per_pattern[p_idx];
        cumulative += newly;
        let cum_pct = if sum.collapsed_faults == 0 {
            100.0
        } else {
            cumulative as f64 / sum.collapsed_faults as f64 * 100.0
        };

        w.raw("{");
        w.key("index");
        w.usize(p_idx);
        w.raw(",");
        w.key("bits");
        w.str(&bits);
        w.raw(",");
        w.key("outputs");
        w.str(&outs);
        w.raw(",");
        w.key("newly_detected");
        w.usize(newly);
        w.raw(",");
        w.key("cumulative_detected");
        w.usize(cumulative);
        w.raw(",");
        w.key("cumulative_coverage_pct");
        w.f64_4(cum_pct);
        w.raw("}");
    }
    w.raw("],");
    w.key("patterns_truncated");
    w.bool(total_patterns > MAX_PATTERNS_EXPORTED);
    w.raw(",");

    // Collapsed fault table
    let mut class_sizes: HashMap<StuckAtFault, usize> =
        HashMap::with_capacity(artifacts.faults.collapsed_count());
    for mapping in artifacts.faults.mappings() {
        *class_sizes.entry(mapping.representative).or_insert(0) += 1;
    }

    let reps = artifacts.faults.representatives();
    let exported_faults = reps.len().min(MAX_FAULT_ROWS);
    w.key("faults");
    w.raw("[");
    for (idx, (&rep, &status)) in reps
        .iter()
        .zip(&artifacts.statuses)
        .enumerate()
        .take(exported_faults)
    {
        if idx > 0 {
            w.raw(",");
        }
        let (site_kind, net_name, location, site_label) =
            describe_site(netlist, stitched, output_meta, rep.site);
        let class_size = class_sizes.get(&rep).copied().unwrap_or(1);

        w.raw("{");
        w.key("id");
        w.usize(idx);
        w.raw(",");
        w.key("site_kind");
        w.str(site_kind);
        w.raw(",");
        w.key("net");
        w.str(&net_name);
        w.raw(",");
        w.key("location");
        w.str(&location);
        w.raw(",");
        w.key("site");
        w.str(&site_label);
        w.raw(",");
        w.key("stuck_at");
        w.usize(usize::from(rep.stuck_at));
        w.raw(",");
        w.key("class_size");
        w.usize(class_size);
        w.raw(",");
        w.key("status");
        match status {
            Status::Detected => w.str("DETECTED"),
            Status::Redundant => w.str("REDUNDANT"),
            Status::Aborted(_) => w.str("ABORTED"),
        }
        w.raw(",");
        w.key("detecting_pattern");
        match artifacts.detecting_pattern.get(&rep) {
            Some(&p) => w.usize(p),
            None => w.null(),
        }
        w.raw("}");
    }
    w.raw("],");
    w.key("faults_truncated");
    w.bool(reps.len() > MAX_FAULT_ROWS);
    w.raw(",");

    w.key("stitched_verilog");
    w.str(stitched_verilog);
    w.raw(",");
    w.key("chain_map_json");
    w.str(chain_map_json);
    w.raw(",");
    w.key("testbench_verilog");
    w.str(testbench_verilog);
    w.raw("}");
    w.finish()
}

fn write_netlist_stats(w: &mut JsonWriter, netlist: &Netlist, num_flops: usize) {
    w.key("netlist_stats");
    w.raw("{");
    w.key("num_nets");
    w.usize(netlist.num_nets());
    w.raw(",");
    w.key("num_gates");
    w.usize(netlist.num_gates());
    w.raw(",");
    w.key("num_pins");
    w.usize(netlist.num_pins());
    w.raw(",");
    w.key("num_primary_inputs");
    w.usize(netlist.primary_inputs().len());
    w.raw(",");
    w.key("num_primary_outputs");
    w.usize(netlist.primary_outputs().len());
    w.raw(",");
    w.key("num_flops");
    w.usize(num_flops);
    w.raw(",");
    w.key("logic_depth");
    w.u32(netlist.depth());
    w.raw("}");
}

fn describe_site(
    netlist: &Netlist,
    stitched: Option<&Stitched>,
    output_meta: &[OutputMeta],
    site: FaultSite,
) -> (&'static str, String, String, String) {
    match site {
        FaultSite::Stem(net) => {
            let name = netlist.net_name(net).to_owned();
            let driver = match netlist.driver(net) {
                Driver::PrimaryInput(_) => "PI stem".to_owned(),
                Driver::PseudoPrimaryInput(cell) => {
                    if let Some(st) = stitched {
                        format!("PPI {}.Q", st.design().flip_flop(cell).name())
                    } else {
                        format!("PPI scan_{}.Q", cell.index())
                    }
                }
                Driver::Gate(g) => format!("{} output stem", netlist.gate(g).kind()),
            };
            let label = format!("{name} ({driver})");
            ("STEM", name, driver, label)
        }
        FaultSite::Pin(pin_id) => describe_pin(netlist, stitched, output_meta, pin_id),
    }
}

fn describe_pin(
    netlist: &Netlist,
    stitched: Option<&Stitched>,
    output_meta: &[OutputMeta],
    pin_id: PinId,
) -> (&'static str, String, String, String) {
    let pin = netlist.pin(pin_id);
    let net_name = netlist.net_name(pin.net).to_owned();
    let loc = match pin.sink {
        Sink::GateInput { gate, position } => {
            let g = netlist.gate(gate);
            let out_name = netlist.net_name(g.output());
            let pin_label = gate_pin_name(g.kind(), position as usize);
            format!("{}({out_name}).{pin_label}", g.kind())
        }
        Sink::PrimaryOutput(idx) => {
            let po_name = output_meta
                .get(idx as usize)
                .map(|m| m.name.as_str())
                .unwrap_or(&net_name);
            format!("PO({po_name})")
        }
        Sink::PseudoPrimaryOutput(cell) => {
            if let Some(st) = stitched {
                format!("PPO({}.D)", st.design().flip_flop(cell).name())
            } else {
                format!("PPO(scan_{}.D)", cell.index())
            }
        }
    };
    let label = format!("{loc} <- {net_name}");
    ("PIN", net_name, loc, label)
}

fn gate_pin_name(kind: GateKind, position: usize) -> String {
    match kind {
        GateKind::Buf | GateKind::Not => "A".to_owned(),
        GateKind::Mux => match position {
            GateKind::MUX_DATA0 => "A".to_owned(),
            GateKind::MUX_DATA1 => "B".to_owned(),
            GateKind::MUX_SELECT => "S".to_owned(),
            other => format!("IN{other}"),
        },
        _ => match position {
            0 => "A".to_owned(),
            1 => "B".to_owned(),
            2 => "C".to_owned(),
            3 => "D".to_owned(),
            other => format!("IN{other}"),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::ErrorKind;
    use std::process::Command;
    use std::sync::atomic::{AtomicUsize, Ordering};

    const PRESET_REG_ALU4: &str = r#"// 4-bit registered ALU / accumulator with synchronous active-high reset.
// mode = 0 selects 4-bit ripple add (acc + b + cin); mode = 1 selects bitwise XOR.
module reg_alu4 (
  clk, rst, mode, cin,
  b0, b1, b2, b3,
  y0, y1, y2, y3, cout, zero_flag
);
  input clk, rst, mode, cin;
  input b0, b1, b2, b3;
  output y0, y1, y2, y3, cout, zero_flag;

  wire acc0, acc1, acc2, acc3;
  wire x0, x1, x2, x3;
  wire sum0, sum1, sum2, sum3;
  wire g0, g1, g2, g3;
  wire p0, p1, p2, p3;
  wire c1, c2, c3, c4;
  wire alu0, alu1, alu2, alu3;
  wire or01, or23, any_bit;

  XOR u_x0 (.A(acc0), .B(b0), .Y(x0));
  XOR u_s0 (.A(x0),   .B(cin), .Y(sum0));
  AND u_g0 (.A(acc0), .B(b0), .Y(g0));
  AND u_p0 (.A(x0),   .B(cin), .Y(p0));
  OR  u_c1 (.A(g0),   .B(p0), .Y(c1));
  MUX u_m0 (.A(sum0), .B(x0), .S(mode), .Y(alu0));

  XOR u_x1 (.A(acc1), .B(b1), .Y(x1));
  XOR u_s1 (.A(x1),   .B(c1), .Y(sum1));
  AND u_g1 (.A(acc1), .B(b1), .Y(g1));
  AND u_p1 (.A(x1),   .B(c1), .Y(p1));
  OR  u_c2 (.A(g1),   .B(p1), .Y(c2));
  MUX u_m1 (.A(sum1), .B(x1), .S(mode), .Y(alu1));

  XOR u_x2 (.A(acc2), .B(b2), .Y(x2));
  XOR u_s2 (.A(x2),   .B(c2), .Y(sum2));
  AND u_g2 (.A(acc2), .B(b2), .Y(g2));
  AND u_p2 (.A(x2),   .B(c2), .Y(p2));
  OR  u_c3 (.A(g2),   .B(p2), .Y(c3));
  MUX u_m2 (.A(sum2), .B(x2), .S(mode), .Y(alu2));

  XOR u_x3 (.A(acc3), .B(b3), .Y(x3));
  XOR u_s3 (.A(x3),   .B(c3), .Y(sum3));
  AND u_g3 (.A(acc3), .B(b3), .Y(g3));
  AND u_p3 (.A(x3),   .B(c3), .Y(p3));
  OR  u_c4 (.A(g3),   .B(p3), .Y(c4));
  MUX u_m3 (.A(sum3), .B(x3), .S(mode), .Y(alu3));

  SDFF ff_acc0 (.C(clk), .R(rst), .D(alu0), .Q(acc0));
  SDFF ff_acc1 (.C(clk), .R(rst), .D(alu1), .Q(acc1));
  SDFF ff_acc2 (.C(clk), .R(rst), .D(alu2), .Q(acc2));
  SDFF ff_acc3 (.C(clk), .R(rst), .D(alu3), .Q(acc3));

  assign y0 = acc0;
  assign y1 = acc1;
  assign y2 = acc2;
  assign y3 = acc3;
  assign cout = c4;

  OR  u_z01 (.A(acc0), .B(acc1), .Y(or01));
  OR  u_z23 (.A(acc2), .B(acc3), .Y(or23));
  OR  u_zany (.A(or01), .B(or23), .Y(any_bit));
  NOT u_zflag (.A(any_bit), .Y(zero_flag));
endmodule
"#;

    const PRESET_RECONVERGENT_REDUNDANT: &str = r#"// 2-bit hazard-free multiplexer with consensus terms.
// Each channel computes y[i] = (a[i] & ~sel) | (b[i] & sel) | (a[i] & b[i]).
// The consensus gates hz0 and hz1 prevent static-1 glitches during sel transitions,
// making hz0 stuck-at-0 and hz1 stuck-at-0 logically untestable (redundant).
module reconvergent_hazard_mux (a, b, sel, en, y, parity);
  input [1:0] a;
  input [1:0] b;
  input sel, en;
  output [1:0] y;
  output parity;

  wire sel_n;
  wire t0_a, t0_b, hz0, or0_ab;
  wire t1_a, t1_b, hz1, or1_ab;
  wire p_raw;

  NOT u_seln (.A(sel), .Y(sel_n));

  AND u_t0a (.A(a[0]), .B(sel_n), .Y(t0_a));
  AND u_t0b (.A(b[0]), .B(sel),   .Y(t0_b));
  AND u_hz0 (.A(a[0]), .B(b[0]),  .Y(hz0));
  OR  u_o0  (.A(t0_a), .B(t0_b),  .Y(or0_ab));
  OR  u_y0  (.A(or0_ab), .B(hz0), .Y(y[0]));

  AND u_t1a (.A(a[1]), .B(sel_n), .Y(t1_a));
  AND u_t1b (.A(b[1]), .B(sel),   .Y(t1_b));
  AND u_hz1 (.A(a[1]), .B(b[1]),  .Y(hz1));
  OR  u_o1  (.A(t1_a), .B(t1_b),  .Y(or1_ab));
  OR  u_y1  (.A(or1_ab), .B(hz1), .Y(y[1]));

  XOR u_par (.A(y[0]), .B(y[1]), .Y(p_raw));
  AND u_pen (.A(p_raw), .B(en),  .Y(parity));
endmodule
"#;

    const PRESET_PRIORITY_ARBITER: &str = r#"// 4-request fixed-priority arbiter and binary winner encoder (req[3] highest).
module prio_arbiter4 (req, mask, en, gnt, enc, valid);
  input [3:0] req;
  input [3:0] mask;
  input en;
  output [3:0] gnt;
  output [1:0] enc;
  output valid;

  wire r0, r1, r2, r3;
  wire n3, n2, n1;
  wire hi32, hi321;
  wire g2_pre, g1_pre, g0_pre;
  wire any32, any10, any_req;

  AND u_r3 (.A(req[3]), .B(mask[3]), .Y(r3));
  AND u_r2 (.A(req[2]), .B(mask[2]), .Y(r2));
  AND u_r1 (.A(req[1]), .B(mask[1]), .Y(r1));
  AND u_r0 (.A(req[0]), .B(mask[0]), .Y(r0));

  NOT u_n3 (.A(r3), .Y(n3));
  NOT u_n2 (.A(r2), .Y(n2));
  NOT u_n1 (.A(r1), .Y(n1));

  AND u_hi32  (.A(n3),   .B(n2), .Y(hi32));
  AND u_hi321 (.A(hi32), .B(n1), .Y(hi321));

  AND u_g2p (.A(n3),    .B(r2), .Y(g2_pre));
  AND u_g1p (.A(hi32),  .B(r1), .Y(g1_pre));
  AND u_g0p (.A(hi321), .B(r0), .Y(g0_pre));

  AND u_g3 (.A(r3),     .B(en), .Y(gnt[3]));
  AND u_g2 (.A(g2_pre), .B(en), .Y(gnt[2]));
  AND u_g1 (.A(g1_pre), .B(en), .Y(gnt[1]));
  AND u_g0 (.A(g0_pre), .B(en), .Y(gnt[0]));

  OR  u_e1 (.A(gnt[3]), .B(gnt[2]), .Y(enc[1]));
  OR  u_e0 (.A(gnt[3]), .B(gnt[1]), .Y(enc[0]));

  OR  u_a32 (.A(r3), .B(r2), .Y(any32));
  OR  u_a10 (.A(r1), .B(r0), .Y(any10));
  OR  u_any (.A(any32), .B(any10), .Y(any_req));
  AND u_val (.A(any_req), .B(en), .Y(valid));
endmodule
"#;

    const PRESET_DRC_VIOLATION: &str = r#"// Sequential controller with two scan DRC violations:
//   1. `gclk` is gated by `AND u_clk_gate` rather than driven directly by a PI.
//   2. `ff_err` uses an unmasked asynchronous reset (`DFFR` on `async_rst`).
module scan_drc_fixture (clk, pwr_en, async_rst, req, ack, err_out);
  input clk, pwr_en, async_rst, req;
  output ack, err_out;

  wire gclk, q0, q1, d0, d1, err_d, err_q;

  AND  u_clk_gate (.A(clk), .B(pwr_en), .Y(gclk));
  XOR  u_d0 (.A(q0), .B(req), .Y(d0));
  AND  u_d1 (.A(q0), .B(req), .Y(d1));
  OR   u_ed (.A(q1), .B(req), .Y(err_d));

  DFF  ff_state0 (.C(gclk), .D(d0), .Q(q0));
  DFF  ff_state1 (.C(gclk), .D(d1), .Q(q1));
  DFFR ff_err    (.C(clk),  .R(async_rst), .D(err_d), .Q(err_q));

  assign ack = q1;
  assign err_out = err_q;
endmodule
"#;

    fn payload(chains: usize, compact: bool, verilog: &str) -> String {
        format!(
            "===SCAN_CHAINS===\n{chains}\n===COMPACT===\n{}\n===VERILOG===\n{verilog}",
            usize::from(compact)
        )
    }

    static SIM_COUNTER: AtomicUsize = AtomicUsize::new(0);

    fn have_icarus() -> bool {
        for bin in ["iverilog", "vvp"] {
            match Command::new(bin).arg("-V").output() {
                Ok(_) => {}
                Err(e) if e.kind() == ErrorKind::NotFound => return false,
                Err(e) => panic!("failed running {bin}: {e}"),
            }
        }
        true
    }

    fn verify_icarus_replay(netlist_v: &str, bench_v: &str) {
        if !have_icarus() {
            return;
        }
        let dir = std::env::temp_dir().join(format!(
            "dft-atpg-wasm-replay-{}-{}",
            std::process::id(),
            SIM_COUNTER.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).expect("mkdir temp");
        let design_path = dir.join("design.v");
        let bench_path = dir.join("bench.v");
        let vvp_path = dir.join("sim.vvp");
        std::fs::write(&design_path, netlist_v).expect("write design.v");
        std::fs::write(&bench_path, bench_v).expect("write bench.v");

        let comp = Command::new("iverilog")
            .arg("-o")
            .arg(&vvp_path)
            .arg(&design_path)
            .arg(&bench_path)
            .output()
            .expect("run iverilog");
        if !comp.status.success() {
            let stderr = String::from_utf8_lossy(&comp.stderr).into_owned();
            let _ = std::fs::remove_dir_all(&dir);
            panic!("iverilog compilation failed:\n{stderr}\n--- DESIGN ---\n{netlist_v}\n--- BENCH ---\n{bench_v}");
        }
        let run = Command::new("vvp")
            .arg("-N")
            .arg(&vvp_path)
            .output()
            .expect("run vvp");
        let _ = std::fs::remove_dir_all(&dir);
        let out = format!(
            "{}{}",
            String::from_utf8_lossy(&run.stdout),
            String::from_utf8_lossy(&run.stderr)
        );
        assert!(
            run.status.success(),
            "vvp -N replay failed:\n{out}\n--- BENCH ---\n{bench_v}"
        );
        assert!(out.contains("pass:"), "missing pass summary in:\n{out}");
    }

    #[test]
    fn preset_1_reg_alu4_passes_drc_reaches_100_pct_and_replays_in_icarus() {
        for chains in [1usize, 2, 4] {
            let json = run_workbench(&payload(chains, true, PRESET_REG_ALU4));
            assert!(json.contains("\"ok\":true"), "{json}");
            assert!(json.contains("\"drc_failed\":false"), "{json}");
            assert!(json.contains("\"status\":\"PASS\""), "{json}");
            assert!(json.contains("\"redundant\":0"), "{json}");
            assert!(json.contains("\"aborted\":0"), "{json}");
            assert!(json.contains("\"fault_coverage_pct\":100.0000"), "{json}");
            assert!(json.contains("\"test_efficiency_pct\":100.0000"), "{json}");
        }

        // Verify compaction reduces pattern count relative to uncompacted ATPG.
        let ParsedModule::Sequential(design) =
            parse_structural_module(PRESET_REG_ALU4).expect("parse reg_alu4")
        else {
            panic!("expected sequential design");
        };
        let stitched = design.stitch(2).expect("stitch 2 chains");
        assert_eq!(stitched.chain_map().shift_cycles(), 2);
        let (capture_nl, _, _) = build_capture_netlist(&design, &stitched).expect("capture nl");
        let compacted = execute_atpg(&capture_nl, true);
        let uncompacted = execute_atpg(&capture_nl, false);
        assert_eq!(compacted.summary.fault_coverage_pct(), 100.0);
        assert_eq!(uncompacted.summary.fault_coverage_pct(), 100.0);
        assert!(
            compacted.patterns.len() < uncompacted.patterns.len(),
            "compacted={} vs uncompacted={}",
            compacted.patterns.len(),
            uncompacted.patterns.len()
        );

        let tb_v = build_scan_testbench(&stitched, &capture_nl, &compacted).expect("scan tb");
        verify_icarus_replay(&stitched.verilog(), &tb_v);
    }

    #[test]
    fn preset_2_reconvergent_hazard_proves_redundant_faults_via_sat_miter() {
        let json = run_workbench(&payload(2, true, PRESET_RECONVERGENT_REDUNDANT));
        assert!(json.contains("\"ok\":true"), "{json}");
        assert!(json.contains("\"mode\":\"combinational\""), "{json}");
        assert!(json.contains("\"redundant\":2"), "{json}");
        assert!(json.contains("\"aborted\":0"), "{json}");
        assert!(json.contains("\"test_efficiency_pct\":100.0000"), "{json}");
        assert!(json.contains("\"status\":\"REDUNDANT\""), "{json}");

        let ParsedModule::Combinational {
            module, netlist, ..
        } = parse_structural_module(PRESET_RECONVERGENT_REDUNDANT).expect("parse")
        else {
            panic!("expected combinational");
        };
        let artifacts = execute_atpg(&netlist, true);
        assert_eq!(artifacts.summary.redundant, 2);
        assert!(artifacts.sat_fallbacks >= 2);
        let nl_v = render_combinational_verilog(&module, &netlist);
        let tb_v = render_combinational_testbench(&module, &netlist, &artifacts);
        verify_icarus_replay(&nl_v, &tb_v);
    }

    #[test]
    fn preset_3_priority_arbiter_compacts_and_replays_in_icarus() {
        let ParsedModule::Combinational {
            module, netlist, ..
        } = parse_structural_module(PRESET_PRIORITY_ARBITER).expect("parse")
        else {
            panic!("expected combinational");
        };
        let compacted = execute_atpg(&netlist, true);
        let uncompacted = execute_atpg(&netlist, false);
        assert_eq!(compacted.summary.fault_coverage_pct(), 100.0);
        assert_eq!(compacted.summary.aborted, 0);
        assert!(
            compacted.patterns.len() < uncompacted.patterns.len(),
            "compacted={} vs uncompacted={}",
            compacted.patterns.len(),
            uncompacted.patterns.len()
        );
        let nl_v = render_combinational_verilog(&module, &netlist);
        let tb_v = render_combinational_testbench(&module, &netlist, &compacted);
        verify_icarus_replay(&nl_v, &tb_v);
    }

    #[test]
    fn preset_4_drc_fixture_flags_gated_clock_and_async_reset_and_passes_when_fixed() {
        let json = run_workbench(&payload(2, true, PRESET_DRC_VIOLATION));
        assert!(json.contains("\"ok\":true"), "{json}");
        assert!(json.contains("\"drc_failed\":true"), "{json}");
        assert!(json.contains("\"status\":\"FAIL\""), "{json}");
        assert!(json.contains("\"code\":\"GATED_CLOCK\""), "{json}");
        assert!(json.contains("\"code\":\"ASYNCHRONOUS_CONTROL\""), "{json}");
        assert!(json.contains("\"code\":\"MULTIPLE_CLOCKS\""), "{json}");

        // Live fix 1: route `clk` directly to all flip-flops and convert `DFFR` to `SDFF`.
        // The orphaned `u_clk_gate` becomes logically redundant (100% test efficiency).
        let fixed = PRESET_DRC_VIOLATION
            .replace(".C(gclk)", ".C(clk)")
            .replace("DFFR ff_err", "SDFF ff_err");
        let fixed_json = run_workbench(&payload(2, true, &fixed));
        assert!(fixed_json.contains("\"drc_failed\":false"), "{fixed_json}");
        assert!(fixed_json.contains("\"status\":\"PASS\""), "{fixed_json}");
        assert!(
            fixed_json.contains("\"test_efficiency_pct\":100.0000"),
            "{fixed_json}"
        );
        assert!(fixed_json.contains("\"redundant\":3"), "{fixed_json}");

        // Live fix 2: also remove the orphaned clock-gate cell so 100% of collapsed faults
        // are observable and detected.
        let clean_fixed = fixed
            .replace(
                "clk, pwr_en, async_rst, req, ack, err_out",
                "clk, async_rst, req, ack, err_out",
            )
            .replace(
                "input clk, pwr_en, async_rst, req;",
                "input clk, async_rst, req;",
            )
            .replace(
                "wire gclk, q0, q1, d0, d1, err_d, err_q;",
                "wire q0, q1, d0, d1, err_d, err_q;",
            )
            .replace("  AND  u_clk_gate (.A(clk), .B(pwr_en), .Y(gclk));\n", "");
        let clean_json = run_workbench(&payload(2, true, &clean_fixed));
        assert!(
            clean_json.contains("\"fault_coverage_pct\":100.0000"),
            "{clean_json}"
        );
    }

    #[test]
    fn syntax_errors_return_structured_error_json() {
        let bad = payload(
            2,
            true,
            "module broken(a, y); input a; output y; UNKNOWN u(.A(a), .Y(y)); endmodule",
        );
        let json = run_workbench(&bad);
        assert!(json.contains("\"ok\":false"), "{json}");
        assert!(json.contains("\"error_kind\":\"verilog_error\""), "{json}");
        assert!(json.contains("unsupported cell `UNKNOWN`"), "{json}");
    }

    #[test]
    fn sequential_module_parses_with_non_ascii_comments_and_form_feeds() {
        // Provenance: original construction. One rising-edge flip-flop, then
        // the same module with a non-ASCII comment and a form feed, which
        // the core lexer skips. Each report is the report of the plain one.
        const PLAIN: &str = "module m(clk, d, q);\n  input clk, d;\n  output q;\n  DFF u1 (.C(clk), .D(d), .Q(q));\nendmodule\n";
        let plain = run_workbench(&payload(1, true, PLAIN));
        assert!(plain.contains("\"ok\":true"), "{plain}");
        assert!(plain.contains("\"mode\":\"full_scan\""), "{plain}");
        assert!(plain.contains("\"num_flops\":1"), "{plain}");
        for source in [
            "module m(clk, d, q); // caf\u{e9} register\n  input clk, d;\n  output q;\n  DFF u1 (.C(clk), .D(d), .Q(q));\nendmodule\n",
            "module m(clk, d, q);\n  input clk, d;\u{c}\n  output q;\n  DFF u1 (.C(clk), .D(d), .Q(q));\nendmodule\n",
            "module m(clk, d, q);\n  input clk, d;\n  /* caf\u{e9} */ output q;\n  DFF u1 (.C(clk),\u{c}.D(d), .Q(q));\nendmodule\n",
        ] {
            assert!(
                matches!(
                    parse_structural_module(source),
                    Ok(ParsedModule::Sequential(_))
                ),
                "{source:?}"
            );
            assert_eq!(run_workbench(&payload(1, true, source)), plain, "{source:?}");
        }
    }

    #[test]
    fn malformed_sequential_module_reports_the_token_at_fault() {
        // Provenance: original construction. The flip-flop above with one
        // lexical fault each. The core lexer reports an open comment and the
        // core parser a stray cell; a damaged pin comes from the flip-flop
        // scan. A cut the scan rewrote keeps the line of the original.
        for (tail, error) in [
            (
                "  /* open\n  DFF u1 (.C(clk), .D(d), .Q(q));\nendmodule\n",
                "4:3: unterminated block comment",
            ),
            (
                "  @ u1 ();\n  DFF u1 (.C(clk), .D(d), .Q(q));\nendmodule\n",
                "4:3: expected an identifier",
            ),
            (
                "  DFF u1 (.C(clk), .D(d), .Q(q@));\nendmodule\n",
                "4:27: expected `)`",
            ),
            (
                "  DFF u1 (.C(clk), .D(d));\nendmodule\n",
                "4:25: missing pin `Q` on `u1`",
            ),
            (
                "  DFF u1 (.C(clk\u{e9}), .D(d), .Q(q));\nendmodule\n",
                "4:14: pin `C` requires a 1-bit declared net",
            ),
        ] {
            let source = format!("module m(clk, d, q);\n  input clk, d;\n  output q;\n{tail}");
            let json = run_workbench(&payload(1, true, &source));
            assert!(json.contains("\"error_kind\":\"verilog_error\""), "{json}");
            assert!(json.contains(&format!("\"error\":\"{error}\"")), "{json}");
        }
    }

    #[test]
    fn keyword_named_net_is_emitted_as_an_escaped_identifier() {
        let verilog = r#"module m(a, \wire , y);
  input a;
  input \wire ;
  output y;
  AND u1 (.A(a), .B(\wire ), .Y(y));
endmodule
"#;
        let json = run_workbench(&payload(2, true, verilog));
        assert!(json.contains("\"ok\":true"), "{json}");
        assert!(json.contains(r"module m (a, \\wire , y);\n"), "{json}");
        assert!(json.contains(r"    . \\wire (tb_in_1),\n"), "{json}");

        let ParsedModule::Combinational {
            module, netlist, ..
        } = parse_structural_module(verilog).expect("parse")
        else {
            panic!("expected combinational");
        };
        let artifacts = execute_atpg(&netlist, true);
        let nl_v = render_combinational_verilog(&module, &netlist);
        let tb_v = render_combinational_testbench(&module, &netlist, &artifacts);
        assert!(nl_v.contains("module m (a, \\wire , y);\n"), "{nl_v}");
        assert!(nl_v.contains("  input wire \\wire ;\n"), "{nl_v}");
        assert!(nl_v.contains("  assign y = a & \\wire ;\n"), "{nl_v}");
        verify_icarus_replay(&nl_v, &tb_v);
    }
}
