/* Interactive browser workbench for dft-atpg.2amlogic.com */
"use strict";

const PRESETS = {
  reg_alu4: {
    id: "reg_alu4",
    defaultChains: 2,
    description:
      "4-bit registered ripple-add / bitwise-XOR accumulator with synchronous active-high reset (SDFF). Select 1, 2, or 4 scan chains to re-stitch balanced muxed-D scan chains and regenerate the IEEE 1364 scan replay testbench.",
    verilog: `// 4-bit registered ALU / accumulator with synchronous active-high reset.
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

  XOR u_x0 (.A(acc0), .B(b0),  .Y(x0));
  XOR u_s0 (.A(x0),   .B(cin), .Y(sum0));
  AND u_g0 (.A(acc0), .B(b0),  .Y(g0));
  AND u_p0 (.A(x0),   .B(cin), .Y(p0));
  OR  u_c1 (.A(g0),   .B(p0),  .Y(c1));
  MUX u_m0 (.A(sum0), .B(x0),  .S(mode), .Y(alu0));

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

  OR  u_z01   (.A(acc0), .B(acc1), .Y(or01));
  OR  u_z23   (.A(acc2), .B(acc3), .Y(or23));
  OR  u_zany  (.A(or01), .B(or23), .Y(any_bit));
  NOT u_zflag (.A(any_bit), .Y(zero_flag));
endmodule`
  },

  reconvergent_hazard: {
    id: "reconvergent_hazard",
    defaultChains: 2,
    description:
      "2-bit hazard-free multiplexer: y[i] = (a[i] & ~sel) | (b[i] & sel) | (a[i] & b[i]). Designers add consensus gates hz0 and hz1 to suppress static-1 select glitches; PODEM hands hz0 SA0 and hz1 SA0 to the CDCL-SAT miter, proving both mathematically REDUNDANT (100.00% test efficiency, 0 aborted).",
    verilog: `// 2-bit hazard-free multiplexer with reconvergent consensus terms.
// Consensus terms hz0 = a[0] & b[0] and hz1 = a[1] & b[1] suppress static-1
// hazards during sel transitions, making hz0 SA0 and hz1 SA0 untestable.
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

  AND u_t0a (.A(a[0]),   .B(sel_n), .Y(t0_a));
  AND u_t0b (.A(b[0]),   .B(sel),   .Y(t0_b));
  AND u_hz0 (.A(a[0]),   .B(b[0]),  .Y(hz0));
  OR  u_o0  (.A(t0_a),   .B(t0_b),  .Y(or0_ab));
  OR  u_y0  (.A(or0_ab), .B(hz0),   .Y(y[0]));

  AND u_t1a (.A(a[1]),   .B(sel_n), .Y(t1_a));
  AND u_t1b (.A(b[1]),   .B(sel),   .Y(t1_b));
  AND u_hz1 (.A(a[1]),   .B(b[1]),  .Y(hz1));
  OR  u_o1  (.A(t1_a),   .B(t1_b),  .Y(or1_ab));
  OR  u_y1  (.A(or1_ab), .B(hz1),   .Y(y[1]));

  XOR u_par (.A(y[0]),  .B(y[1]), .Y(p_raw));
  AND u_pen (.A(p_raw), .B(en),   .Y(parity));
endmodule`
  },

  prio_arbiter4: {
    id: "prio_arbiter4",
    defaultChains: 2,
    description:
      "Combinational 4-request masked priority arbiter and binary winner encoder (req[3] highest priority). Toggle Compaction ON vs OFF to compare merged + reverse-compacted vectors against single-target vectors.",
    verilog: `// 4-request fixed-priority arbiter and binary winner encoder (req[3] highest).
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

  OR  u_a32 (.A(r3),      .B(r2),    .Y(any32));
  OR  u_a10 (.A(r1),      .B(r0),    .Y(any10));
  OR  u_any (.A(any32),   .B(any10), .Y(any_req));
  AND u_val (.A(any_req), .B(en),    .Y(valid));
endmodule`
  },

  scan_drc_violation: {
    id: "scan_drc_violation",
    defaultChains: 2,
    description:
      "Sequential controller containing two silicon scan bugs: an uncontrollable gated clock (AND u_clk_gate driving gclk) and an unmasked asynchronous reset (DFFR on async_rst). Design::drc blocks stitching and lists every violation; click Apply Clean Scan Fix or edit the Verilog directly to repair it.",
    fixedVerilog: `// Repaired scan-clean controller:
//   1. clk drives every flip-flop directly; pwr_en muxes functional data instead of gating the clock.
//   2. ff_err uses synchronous active-high reset (SDFF) so scan_en = 1 overrides reset during shift.
module scan_drc_fixture (clk, pwr_en, sync_rst, req, ack, err_out);
  input clk, pwr_en, sync_rst, req;
  output ack, err_out;

  wire q0, q1, d0_raw, d1_raw, d0, d1, err_d, err_q;

  XOR  u_d0  (.A(q0), .B(req), .Y(d0_raw));
  AND  u_d1  (.A(q0), .B(req), .Y(d1_raw));
  MUX  u_en0 (.A(q0), .B(d0_raw), .S(pwr_en), .Y(d0));
  MUX  u_en1 (.A(q1), .B(d1_raw), .S(pwr_en), .Y(d1));
  OR   u_ed  (.A(q1), .B(req), .Y(err_d));

  DFF  ff_state0 (.C(clk), .D(d0), .Q(q0));
  DFF  ff_state1 (.C(clk), .D(d1), .Q(q1));
  SDFF ff_err    (.C(clk), .R(sync_rst), .D(err_d), .Q(err_q));

  assign ack = q1;
  assign err_out = err_q;
endmodule`,
    verilog: `// Sequential controller with two scan DRC violations:
//   1. gclk is gated by AND u_clk_gate rather than driven directly by a primary input.
//   2. ff_err uses an unmasked asynchronous reset (DFFR on async_rst).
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
endmodule`
  }
};

const state = {
  presetId: "reg_alu4",
  scanChains: 2,
  compact: true,
  activeTab: "stitched",
  faultStatusFilter: "ALL",
  faultSearch: "",
  selectedPattern: null,
  lastResult: null,
  lastWallMs: null,
  wasmBytes: 0,
  reqCounter: 0,
  pending: new Map(),
  worker: null
};

const el = {};

function bindElements() {
  el.wasmPill = document.getElementById("wasm-status-pill");
  el.presetStrip = document.getElementById("preset-strip");
  el.chainSelector = document.getElementById("chain-selector");
  el.compactToggle = document.getElementById("compact-toggle");
  el.compactLabel = document.getElementById("compact-label");
  el.resetBtn = document.getElementById("reset-btn");
  el.runBtn = document.getElementById("run-btn");
  el.errorBanner = document.getElementById("error-banner");
  el.errorTitle = document.getElementById("error-title");
  el.errorBody = document.getElementById("error-body");
  el.moduleBadge = document.getElementById("module-badge");
  el.netlistDims = document.getElementById("netlist-dims");
  el.presetDesc = document.getElementById("preset-description");
  el.gutter = document.getElementById("line-gutter");
  el.editor = document.getElementById("verilog-editor");
  el.drcPanel = document.getElementById("drc-panel");
  el.drcBadge = document.getElementById("drc-status-badge");
  el.drcContent = document.getElementById("drc-content");
  el.solveTiming = document.getElementById("solve-timing");

  el.mCoverage = document.getElementById("m-coverage");
  el.mEfficiency = document.getElementById("m-efficiency");
  el.mUniverse = document.getElementById("m-universe");
  el.mCollapseRatio = document.getElementById("m-collapse-ratio");
  el.mDetected = document.getElementById("m-detected");
  el.mRawInferred = document.getElementById("m-raw-inferred");
  el.mRedundant = document.getElementById("m-redundant");
  el.mSatStats = document.getElementById("m-sat-stats");
  el.mAborted = document.getElementById("m-aborted");
  el.mTargets = document.getElementById("m-targets");
  el.mPatterns = document.getElementById("m-patterns");
  el.mCompactionDelta = document.getElementById("m-compaction-delta");

  el.chartWrap = document.getElementById("coverage-chart-wrap");
  el.matrixWrap = document.getElementById("bit-matrix-wrap");
  el.faultCountLabel = document.getElementById("fault-count-label");
  el.faultPills = document.getElementById("fault-filter-pills");
  el.clearPatternChip = document.getElementById("clear-pattern-filter");
  el.faultSearch = document.getElementById("fault-search");
  el.faultTbody = document.getElementById("fault-tbody");

  el.artifactCode = document.getElementById("artifact-code-view");
  el.artifactMeta = document.getElementById("artifact-meta-bar");
  el.copyBtn = document.getElementById("copy-artifact-btn");
  el.downloadBtn = document.getElementById("download-artifact-btn");
}

function escapeHtml(str) {
  return String(str)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function formatKb(bytes) {
  if (!bytes) return "";
  return `${Math.round(bytes / 1024)} KB`;
}

function setWasmStatus(kind, text) {
  el.wasmPill.className = `status-pill status-${kind}`;
  el.wasmPill.textContent = text;
}

function updateLineGutter() {
  const lines = el.editor.value.split("\n").length;
  const nums = [];
  for (let i = 1; i <= lines; i++) nums.push(i);
  el.gutter.textContent = nums.join("\n");
  el.gutter.scrollTop = el.editor.scrollTop;
}

function initWorker() {
  const workerUrl = new URL("/assets/workbench-worker.js", window.location.origin);
  state.worker = new Worker(workerUrl.toString());
  state.worker.onmessage = (ev) => {
    const msg = ev.data || {};
    const entry = state.pending.get(msg.id);
    if (!entry) return;
    state.pending.delete(msg.id);
    if (msg.wasmBytes) state.wasmBytes = msg.wasmBytes;
    if (msg.type === "error") {
      entry.reject(new Error(msg.error || "WASM worker error"));
    } else {
      entry.resolve(msg);
    }
  };
  state.worker.onerror = (err) => {
    setWasmStatus("error", "WASM · WORKER ERROR");
    console.error("WASM worker failure:", err);
  };
}

function callWorker(type, extra) {
  const id = ++state.reqCounter;
  return new Promise((resolve, reject) => {
    state.pending.set(id, { resolve, reject });
    state.worker.postMessage(Object.assign({ id, type }, extra));
  });
}

async function runSolve() {
  setWasmStatus("running", "WASM · RUNNING...");
  el.runBtn.disabled = true;
  try {
    const res = await callWorker("solve", {
      request: {
        scanChains: state.scanChains,
        compact: state.compact,
        verilog: el.editor.value
      }
    });
    state.lastWallMs = res.wallMs;
    const kb = formatKb(state.wasmBytes);
    setWasmStatus("ready", `WASM READY${kb ? " · " + kb : ""} · ${res.wallMs.toFixed(1)} ms`);
    el.solveTiming.textContent = `WASM: ${res.wallMs.toFixed(2)} ms`;
    renderResponse(res.response);
  } catch (err) {
    setWasmStatus("error", "WASM · RUNTIME ERROR");
    showError("WASM RUNTIME ERROR", err.message || String(err));
  } finally {
    el.runBtn.disabled = false;
  }
}

function showError(title, message) {
  el.errorTitle.textContent = title;
  el.errorBody.textContent = message;
  el.errorBanner.classList.remove("hidden");
}

function hideError() {
  el.errorBanner.classList.add("hidden");
}

function renderResponse(resp) {
  if (!resp || !resp.ok) {
    showError(
      resp && resp.error_kind === "verilog_error"
        ? "STRUCTURAL VERILOG ERROR"
        : "REQUEST ERROR",
      (resp && resp.error) || "Unknown error"
    );
    return;
  }

  hideError();
  state.lastResult = resp;
  if (
    state.selectedPattern !== null &&
    (!resp.patterns || state.selectedPattern >= resp.patterns.length)
  ) {
    state.selectedPattern = null;
  }

  el.moduleBadge.textContent = `module: ${resp.module}`;
  const st = resp.netlist_stats;
  el.netlistDims.textContent = `${st.num_gates} gates · ${st.num_nets} nets · ${st.num_flops} DFFs · depth ${st.logic_depth}`;

  renderDrcPanel(resp);
  renderMetrics(resp);
  renderCoverageChart(resp);
  renderBitMatrix(resp);
  renderFaultTable();
  renderActiveArtifact();
}

function renderDrcPanel(resp) {
  const drc = resp.scan_drc;
  el.drcPanel.classList.toggle("drc-fail-border", Boolean(resp.drc_failed));

  if (!drc.applicable) {
    el.drcBadge.className = "verdict-badge verdict-neutral";
    el.drcBadge.textContent = resp.mode === "pre_cut_scan" ? "PRE-CUT DFT_SCAN" : "COMBINATIONAL";
    el.drcContent.innerHTML = `<div class="dim-text">No clocked flip-flops instantiated in <code>${escapeHtml(resp.module)}</code>; ATPG evaluated the combinational fault universe directly without inserting scan muxes.</div>`;
    return;
  }

  if (drc.status === "FAIL") {
    el.drcBadge.className = "verdict-badge verdict-fail";
    el.drcBadge.textContent = `DRC FAIL (${drc.total_violations})`;

    const items = drc.diagnostics
      .map(
        (d) =>
          `<li class="drc-violation-item"><span class="drc-code-tag">${escapeHtml(d.code)}</span>${escapeHtml(d.message)}</li>`
      )
      .join("");

    const canAutoFix =
      state.presetId === "scan_drc_violation" &&
      PRESETS.scan_drc_violation.fixedVerilog &&
      el.editor.value.includes("u_clk_gate");

    const fixButton = canAutoFix
      ? `<button type="button" id="apply-drc-fix-btn" class="btn-ghost btn-fix btn-sm">Apply Clean Scan Fix (Direct Clock + Sync SDFF)</button>`
      : "";

    el.drcContent.innerHTML = `
      <ul class="drc-violation-list">${items}</ul>
      <div style="display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap;">
        <span class="dim-text"><code>Design::stitch</code> refuses to emit broken scan chains while DRC violations remain.</span>
        ${fixButton}
      </div>
    `;

    const fixBtn = document.getElementById("apply-drc-fix-btn");
    if (fixBtn) {
      fixBtn.addEventListener("click", () => {
        el.editor.value = PRESETS.scan_drc_violation.fixedVerilog;
        updateLineGutter();
        runSolve();
      });
    }
    return;
  }

  el.drcBadge.className = "verdict-badge verdict-pass";
  el.drcBadge.textContent = `DRC PASS · ${drc.requested_chains} CHAIN${drc.requested_chains === 1 ? "" : "S"}`;

  const lanesHtml = drc.chains
    .map((ch) => {
      const flopsHtml = ch.flops
        .map(
          (f, idx) =>
            `<span class="chain-flop" title="Q net: ${escapeHtml(ch.q_nets[idx])}">${escapeHtml(f)}</span>`
        )
        .join(`<span class="chain-arrow">&#8594;</span>`);
      return `
        <div class="chain-lane">
          <span class="chain-port">${escapeHtml(ch.scan_in)}</span>
          <span class="chain-arrow">&#8594;</span>
          ${flopsHtml}
          <span class="chain-arrow">&#8594;</span>
          <span class="chain-port">${escapeHtml(ch.scan_out)}</span>
          <span class="chain-len-tag">${ch.length} cell${ch.length === 1 ? "" : "s"}</span>
        </div>
      `;
    })
    .join("");

  el.drcContent.innerHTML = `
    <div class="drc-meta-row">
      <span>Clock: <strong>${escapeHtml(drc.clock_net || "clk")}</strong> (rising PI)</span>
      <span>Scan Enable: <strong>scan_en</strong></span>
      <span>Shift Cycles / Pattern: <strong>${drc.shift_cycles}</strong></span>
    </div>
    <div class="chain-lanes">${lanesHtml}</div>
  `;
}

function renderMetrics(resp) {
  if (resp.drc_failed || !resp.summary) {
    el.mCoverage.textContent = "HALTED";
    el.mCoverage.className = "metric-value accent-red";
    el.mEfficiency.textContent = "Scan DRC blocked stitching";
    el.mUniverse.textContent = "-- / --";
    el.mCollapseRatio.textContent = "Fix DRC violations to run ATPG";
    el.mDetected.textContent = "--";
    el.mRawInferred.textContent = "--";
    el.mRedundant.textContent = "--";
    el.mSatStats.textContent = "CDCL-SAT idle";
    el.mAborted.textContent = "--";
    el.mAborted.className = "metric-value";
    el.mTargets.textContent = "Targets queried: 0";
    el.mPatterns.textContent = "0";
    el.mCompactionDelta.textContent = "No scan vectors generated";
    return;
  }

  const s = resp.summary;
  el.mCoverage.className = "metric-value accent-cyan";
  el.mCoverage.textContent = `${s.fault_coverage_pct.toFixed(2)}%`;
  el.mEfficiency.textContent = `Test efficiency: ${s.test_efficiency_pct.toFixed(2)}%`;

  el.mUniverse.textContent = `${s.collapsed_faults} / ${s.total_faults}`;
  el.mCollapseRatio.textContent = `${s.collapse_ratio_pct.toFixed(1)}% retained after collapse`;

  el.mDetected.textContent = String(s.detected);
  el.mRawInferred.textContent = `${s.inferred_raw_detected} / ${s.total_faults} raw covered`;

  el.mRedundant.textContent = String(s.redundant);
  el.mSatStats.textContent = `SAT miter calls: ${s.sat_fallbacks} (${s.sat_detected} SAT, ${Math.max(0, s.sat_fallbacks - s.sat_detected - s.aborted)} UNSAT)`;

  el.mAborted.textContent = String(s.aborted);
  el.mAborted.className = s.aborted > 0 ? "metric-value accent-red" : "metric-value";
  el.mTargets.textContent = `Generator targets: ${s.targets_evaluated}`;

  el.mPatterns.textContent = String(s.pattern_count);
  if (state.compact) {
    const saved = Math.max(0, s.uncompacted_cubes - s.pattern_count);
    el.mCompactionDelta.textContent =
      saved > 0
        ? `Compacted from ${s.uncompacted_cubes} merged cubes (-${saved})`
        : `${s.uncompacted_cubes} merged cubes (minimal)`;
  } else {
    el.mCompactionDelta.textContent = "Uncompacted (1 vector / target)";
  }
}

function renderCoverageChart(resp) {
  if (resp.drc_failed || !resp.summary || !resp.patterns || resp.patterns.length === 0) {
    const msg = resp.drc_failed
      ? "Resolve scan DRC violations on the left to run fault simulation and plot the coverage curve."
      : "No detectable faults generated patterns for this netlist.";
    el.chartWrap.innerHTML = `<div class="chart-empty">${escapeHtml(msg)}</div>`;
    return;
  }

  const pats = resp.patterns;
  const s = resp.summary;
  const W = 640;
  const H = 206;
  const padL = 46;
  const padR = 18;
  const padT = 18;
  const padB = 34;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;

  const maxNew = Math.max(1, ...pats.map((p) => p.newly_detected));
  const xFor = (idx) =>
    pats.length === 1
      ? padL + plotW / 2
      : padL + (idx / (pats.length - 1)) * plotW;
  const yForPct = (pct) => padT + plotH - (Math.max(0, Math.min(100, pct)) / 100) * plotH;

  const gridLines = [0, 25, 50, 75, 100]
    .map((pct) => {
      const y = yForPct(pct).toFixed(1);
      return `
        <line x1="${padL}" y1="${y}" x2="${W - padR}" y2="${y}" stroke="#232a36" stroke-width="1"/>
        <text x="${padL - 8}" y="${Number(y) + 3.5}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, monospace" font-size="10">${pct}%</text>
      `;
    })
    .join("");

  // Show testable ceiling line when proven redundant faults exist
  let ceilingHtml = "";
  if (s.redundant > 0 && s.collapsed_faults > 0) {
    const maxTestablePct = ((s.collapsed_faults - s.redundant) / s.collapsed_faults) * 100;
    const cy = yForPct(maxTestablePct).toFixed(1);
    ceilingHtml = `
      <line x1="${padL}" y1="${cy}" x2="${W - padR}" y2="${cy}" stroke="#ffa028" stroke-width="1.2" stroke-dasharray="5,4"/>
      <text x="${W - padR - 4}" y="${Number(cy) - 5}" text-anchor="end" fill="#ffa028" font-family="ui-monospace, monospace" font-size="9.5">
        Max testable ceiling (${maxTestablePct.toFixed(1)}% · ${s.redundant} proven redundant)
      </text>
    `;
  }

  const barWidth = Math.max(6, Math.min(26, (plotW / Math.max(1, pats.length)) * 0.46));
  const barsHtml = pats
    .map((p, idx) => {
      const cx = xFor(idx);
      const bh = (p.newly_detected / maxNew) * (plotH * 0.44);
      const bx = (cx - barWidth / 2).toFixed(1);
      const by = (padT + plotH - bh).toFixed(1);
      const selected = state.selectedPattern === p.index;
      const fill = selected ? "#ffa028" : "rgba(255, 160, 40, 0.34)";
      return `<rect x="${bx}" y="${by}" width="${barWidth.toFixed(1)}" height="${Math.max(1.5, bh).toFixed(1)}" rx="2" fill="${fill}" class="chart-bar" data-pat="${p.index}">
        <title>P${p.index}: +${p.newly_detected} newly detected (${p.cumulative_coverage_pct.toFixed(2)}% cumulative)</title>
      </rect>`;
    })
    .join("");

  const polyPoints = pats
    .map((p, idx) => `${xFor(idx).toFixed(1)},${yForPct(p.cumulative_coverage_pct).toFixed(1)}`)
    .join(" ");

  const areaPoints = `${xFor(0).toFixed(1)},${(padT + plotH).toFixed(1)} ${polyPoints} ${xFor(pats.length - 1).toFixed(1)},${(padT + plotH).toFixed(1)}`;

  const labelStep = Math.max(1, Math.ceil(pats.length / 14));
  const dotsHtml = pats
    .map((p, idx) => {
      const cx = xFor(idx).toFixed(1);
      const cy = yForPct(p.cumulative_coverage_pct).toFixed(1);
      const selected = state.selectedPattern === p.index;
      const r = selected ? "5.2" : "3.6";
      const fill = selected ? "#ffa028" : "#3ee0e8";
      const showLabel = idx % labelStep === 0 || idx === pats.length - 1;
      const xLbl = showLabel
        ? `<text x="${cx}" y="${H - 10}" text-anchor="middle" fill="${selected ? "#ffa028" : "#8d97a5"}" font-family="ui-monospace, monospace" font-size="10">P${p.index}</text>`
        : "";
      return `
        <g class="chart-point-group" data-pat="${p.index}">
          <circle cx="${cx}" cy="${cy}" r="11" fill="transparent"/>
          <circle cx="${cx}" cy="${cy}" r="${r}" fill="${fill}" stroke="#0b0e13" stroke-width="1.5"/>
          <title>Pattern P${p.index}: ${p.cumulative_coverage_pct.toFixed(2)}% (${p.cumulative_detected}/${s.collapsed_faults} collapsed faults, +${p.newly_detected} new)</title>
          ${xLbl}
        </g>
      `;
    })
    .join("");

  el.chartWrap.innerHTML = `
    <svg viewBox="0 0 ${W} ${H}" class="coverage-svg" role="img" aria-label="Cumulative stuck-at fault coverage progression across generated test patterns">
      <defs>
        <linearGradient id="cov-area-grad" x1="0" y1="0" x2="0" y2="1">
          <stop offset="0%" stop-color="#3ee0e8" stop-opacity="0.22"/>
          <stop offset="100%" stop-color="#3ee0e8" stop-opacity="0.01"/>
        </linearGradient>
      </defs>
      ${gridLines}
      ${ceilingHtml}
      <polygon points="${areaPoints}" fill="url(#cov-area-grad)"/>
      ${barsHtml}
      <polyline points="${polyPoints}" fill="none" stroke="#3ee0e8" stroke-width="2.3" stroke-linejoin="round" stroke-linecap="round"/>
      ${dotsHtml}
    </svg>
  `;

  el.chartWrap.querySelectorAll("[data-pat]").forEach((node) => {
    node.addEventListener("click", () => {
      const idx = Number(node.getAttribute("data-pat"));
      togglePatternSelection(idx);
    });
  });
}

function renderBitMatrix(resp) {
  if (resp.drc_failed || !resp.patterns || resp.patterns.length === 0) {
    el.matrixWrap.innerHTML = `<div class="chart-empty">No pattern vectors to display.</div>`;
    return;
  }

  const inputs = resp.inputs || [];
  const piCols = [];
  const chainMap = new Map();
  inputs.forEach((inp, colIdx) => {
    if (inp.kind === "PI") {
      piCols.push({ inp, colIdx });
    } else {
      const c = inp.chain !== null ? inp.chain : 0;
      if (!chainMap.has(c)) chainMap.set(c, []);
      chainMap.get(c).push({ inp, colIdx });
    }
  });

  const groups = [];
  if (piCols.length > 0) {
    groups.push({ label: `PRIMARY INPUTS (${piCols.length})`, cls: "group-pi", cols: piCols });
  }
  Array.from(chainMap.keys())
    .sort((a, b) => a - b)
    .forEach((cIdx) => {
      const cols = chainMap.get(cIdx);
      groups.push({
        label: `CHAIN ${cIdx} LOAD (${cols.length})`,
        cls: "group-ppi",
        cols
      });
    });

  const groupRowHtml = groups
    .map(
      (g, gIdx) =>
        `<th colspan="${g.cols.length}" class="${g.cls} ${gIdx > 0 ? "group-divider" : ""}">${escapeHtml(g.label)}</th>`
    )
    .join("");

  const orderedCols = [];
  const pinHeadersHtml = groups
    .map((g, gIdx) =>
      g.cols
        .map((entry, cPos) => {
          const divider = gIdx > 0 && cPos === 0 ? "group-divider" : "";
          orderedCols.push({
            colIdx: entry.colIdx,
            kind: entry.inp.kind,
            divider
          });
          const label = entry.inp.flop
            ? `${entry.inp.name}`
            : entry.inp.name;
          const tip = entry.inp.flop
            ? `Scan flop ${entry.inp.flop} (chain ${entry.inp.chain}, pos ${entry.inp.pos}), Q=${entry.inp.name}`
            : `Primary input ${entry.inp.name}`;
          return `<th class="pin-col-hdr ${divider}" title="${escapeHtml(tip)}">${escapeHtml(label)}</th>`;
        })
        .join("")
    )
    .join("");

  const rowsHtml = resp.patterns
    .map((p) => {
      const selected = state.selectedPattern === p.index ? "selected" : "";
      const cells = orderedCols
        .map((col) => {
          const bit = p.bits[col.colIdx] || "0";
          const pillCls =
            bit === "1"
              ? col.kind === "PPI"
                ? "bit-ppi-one"
                : "bit-pi-one"
              : "bit-zero";
          return `<td class="${col.divider}"><span class="bit-pill ${pillCls}">${escapeHtml(bit)}</span></td>`;
        })
        .join("");
      return `
        <tr class="pat-row ${selected}" data-pat-row="${p.index}">
          <td class="pat-id-cell">P${p.index}</td>
          ${cells}
          <td class="pat-drop-cell">+${p.newly_detected} (${p.cumulative_coverage_pct.toFixed(0)}%)</td>
        </tr>
      `;
    })
    .join("");

  el.matrixWrap.innerHTML = `
    <table class="bit-matrix-table">
      <thead>
        <tr class="group-row">
          <th>VEC</th>
          ${groupRowHtml}
          <th>DROP</th>
        </tr>
        <tr>
          <th>#</th>
          ${pinHeadersHtml}
          <th>FAULTS</th>
        </tr>
      </thead>
      <tbody>${rowsHtml}</tbody>
    </table>
  `;

  el.matrixWrap.querySelectorAll("[data-pat-row]").forEach((tr) => {
    tr.addEventListener("click", () => {
      togglePatternSelection(Number(tr.getAttribute("data-pat-row")));
    });
  });
}

function togglePatternSelection(patIdx) {
  state.selectedPattern = state.selectedPattern === patIdx ? null : patIdx;
  if (state.lastResult) {
    renderCoverageChart(state.lastResult);
    renderBitMatrix(state.lastResult);
    renderFaultTable();
  }
}

function renderFaultTable() {
  const resp = state.lastResult;
  if (!resp || resp.drc_failed || !resp.faults) {
    el.faultCountLabel.textContent = "0 representatives";
    el.clearPatternChip.classList.add("hidden");
    el.faultTbody.innerHTML = `<tr><td colspan="6" class="chart-empty">No collapsed fault universe available until scan DRC passes.</td></tr>`;
    return;
  }

  if (state.selectedPattern !== null) {
    el.clearPatternChip.textContent = `First detected by P${state.selectedPattern} ×`;
    el.clearPatternChip.classList.remove("hidden");
  } else {
    el.clearPatternChip.classList.add("hidden");
  }

  const allFaults = resp.faults;
  const counts = { ALL: allFaults.length, DETECTED: 0, REDUNDANT: 0, ABORTED: 0 };
  allFaults.forEach((f) => {
    if (counts[f.status] !== undefined) counts[f.status]++;
  });

  el.faultPills.querySelectorAll("[data-status]").forEach((btn) => {
    const st = btn.getAttribute("data-status");
    const labelMap = {
      ALL: `All (${counts.ALL})`,
      DETECTED: `Detected (${counts.DETECTED})`,
      REDUNDANT: `Redundant (${counts.REDUNDANT})`,
      ABORTED: `Aborted (${counts.ABORTED})`
    };
    btn.textContent = labelMap[st] || st;
    btn.classList.toggle("active", st === state.faultStatusFilter);
  });

  const q = state.faultSearch.trim().toLowerCase();
  const filtered = allFaults.filter((f) => {
    if (state.faultStatusFilter !== "ALL" && f.status !== state.faultStatusFilter) {
      return false;
    }
    if (state.selectedPattern !== null && f.detecting_pattern !== state.selectedPattern) {
      return false;
    }
    if (q) {
      const pol = f.stuck_at === 1 ? "sa1" : "sa0";
      const hay = `${f.site} ${f.net} ${f.location} ${pol} ${f.status}`.toLowerCase();
      if (!hay.includes(q)) return false;
    }
    return true;
  });

  el.faultCountLabel.textContent =
    filtered.length === allFaults.length
      ? `${allFaults.length} representatives`
      : `${filtered.length} of ${allFaults.length} shown`;

  if (filtered.length === 0) {
    el.faultTbody.innerHTML = `<tr><td colspan="6" class="chart-empty">No collapsed faults match the active filter.</td></tr>`;
    return;
  }

  el.faultTbody.innerHTML = filtered
    .map((f) => {
      const pol = f.stuck_at === 1 ? "SA1" : "SA0";
      let badgeCls = "verdict-pass";
      let badgeText = "DETECTED";
      if (f.status === "REDUNDANT") {
        badgeCls = "verdict-warn";
        badgeText = "REDUNDANT (UNSAT)";
      } else if (f.status === "ABORTED") {
        badgeCls = "verdict-fail";
        badgeText = "ABORTED";
      }
      const detCell =
        f.detecting_pattern !== null && f.detecting_pattern !== undefined
          ? `<button type="button" class="det-pat-btn" data-jump-pat="${f.detecting_pattern}">P${f.detecting_pattern}</button>`
          : `<span class="dim-text">--</span>`;
      return `
        <tr>
          <td class="dim-text">${f.id}</td>
          <td>${escapeHtml(f.site)}</td>
          <td><span class="pol-tag">${pol}</span></td>
          <td class="dim-text">${f.class_size} raw</td>
          <td><span class="verdict-badge ${badgeCls}">${badgeText}</span></td>
          <td>${detCell}</td>
        </tr>
      `;
    })
    .join("");

  el.faultTbody.querySelectorAll("[data-jump-pat]").forEach((btn) => {
    btn.addEventListener("click", () => {
      togglePatternSelection(Number(btn.getAttribute("data-jump-pat")));
    });
  });
}

function activeArtifactContent() {
  const resp = state.lastResult;
  if (!resp) {
    return { filename: "design.v", meta: "", text: "" };
  }
  const mod = resp.module || "design";
  if (state.activeTab === "stitched") {
    const isScan = resp.mode === "full_scan" && !resp.drc_failed;
    return {
      filename: isScan ? `${mod}_stitched.v` : `${mod}_netlist.v`,
      meta: isScan
        ? `IEEE 1364 stitched module with scan_in[${resp.options.scan_chains - 1}:0], scan_out[${resp.options.scan_chains - 1}:0], and scan_en.`
        : `Levelized combinational netlist representation for ${mod}.`,
      text: resp.stitched_verilog || ""
    };
  }
  if (state.activeTab === "testbench") {
    return {
      filename: `${mod}_tb.v`,
      meta: `Replay locally: iverilog -o replay ${mod}_stitched.v ${mod}_tb.v && vvp -N replay`,
      text: resp.testbench_verilog || ""
    };
  }
  // chainmap / coverage json
  let jsonText = resp.chain_map_json || "";
  if (!jsonText && resp.summary) {
    jsonText = JSON.stringify(
      {
        schema: "dft-atpg/atpg-coverage/1",
        module: resp.module,
        mode: resp.mode,
        total_faults: resp.summary.total_faults,
        collapsed_faults: resp.summary.collapsed_faults,
        detected: resp.summary.detected,
        redundant: resp.summary.redundant,
        aborted: resp.summary.aborted,
        fault_coverage_pct: Number(resp.summary.fault_coverage_pct.toFixed(4)),
        test_efficiency_pct: Number(resp.summary.test_efficiency_pct.toFixed(4)),
        pattern_count: resp.summary.pattern_count
      },
      null,
      2
    );
  } else if (!jsonText) {
    jsonText = JSON.stringify({ module: resp.module, scan_drc: resp.scan_drc }, null, 2);
  }
  return {
    filename: resp.chain_map_json ? `${mod}_chains.json` : `${mod}_coverage.json`,
    meta: resp.chain_map_json
      ? "Deterministic dft-atpg/scan-chain-map/1 shift-order manifest."
      : "Deterministic dft-atpg/atpg-coverage/1 coverage report.",
    text: jsonText
  };
}

function renderActiveArtifact() {
  const art = activeArtifactContent();
  el.artifactMeta.textContent = art.meta;
  el.artifactCode.textContent = art.text;
}

function selectPreset(presetId) {
  const preset = PRESETS[presetId];
  if (!preset) return;
  state.presetId = presetId;
  state.selectedPattern = null;
  state.scanChains = preset.defaultChains;

  document.querySelectorAll(".preset-card").forEach((btn) => {
    btn.classList.toggle("active", btn.getAttribute("data-preset") === presetId);
  });
  syncChainButtons();
  el.presetDesc.textContent = preset.description;
  el.editor.value = preset.verilog;
  updateLineGutter();
  runSolve();
}

function syncChainButtons() {
  el.chainSelector.querySelectorAll("[data-chains]").forEach((btn) => {
    btn.classList.toggle(
      "active",
      Number(btn.getAttribute("data-chains")) === state.scanChains
    );
  });
}

function syncCompactButton() {
  el.compactToggle.classList.toggle("active", state.compact);
  el.compactToggle.setAttribute("aria-pressed", String(state.compact));
  el.compactLabel.textContent = state.compact
    ? "ON (Dynamic + Reverse)"
    : "OFF (Single-Target)";
}

function wireEvents() {
  el.presetStrip.querySelectorAll("[data-preset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      selectPreset(btn.getAttribute("data-preset"));
    });
  });

  el.chainSelector.querySelectorAll("[data-chains]").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.scanChains = Number(btn.getAttribute("data-chains"));
      syncChainButtons();
      runSolve();
    });
  });

  el.compactToggle.addEventListener("click", () => {
    state.compact = !state.compact;
    state.selectedPattern = null;
    syncCompactButton();
    runSolve();
  });

  el.resetBtn.addEventListener("click", () => {
    selectPreset(state.presetId);
  });

  el.runBtn.addEventListener("click", () => {
    state.selectedPattern = null;
    runSolve();
  });

  el.editor.addEventListener("input", updateLineGutter);
  el.editor.addEventListener("scroll", () => {
    el.gutter.scrollTop = el.editor.scrollTop;
  });
  el.editor.addEventListener("keydown", (ev) => {
    if ((ev.metaKey || ev.ctrlKey) && ev.key === "Enter") {
      ev.preventDefault();
      state.selectedPattern = null;
      runSolve();
      return;
    }
    if (ev.key === "Tab") {
      ev.preventDefault();
      const start = el.editor.selectionStart;
      const end = el.editor.selectionEnd;
      el.editor.value =
        el.editor.value.slice(0, start) + "  " + el.editor.value.slice(end);
      el.editor.selectionStart = el.editor.selectionEnd = start + 2;
      updateLineGutter();
    }
  });

  el.faultPills.querySelectorAll("[data-status]").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.faultStatusFilter = btn.getAttribute("data-status");
      renderFaultTable();
    });
  });

  el.clearPatternChip.addEventListener("click", () => {
    state.selectedPattern = null;
    if (state.lastResult) {
      renderCoverageChart(state.lastResult);
      renderBitMatrix(state.lastResult);
    }
    renderFaultTable();
  });

  el.faultSearch.addEventListener("input", () => {
    state.faultSearch = el.faultSearch.value;
    renderFaultTable();
  });

  document.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.activeTab = btn.getAttribute("data-tab");
      document.querySelectorAll(".tab-btn").forEach((b) => {
        const active = b === btn;
        b.classList.toggle("active", active);
        b.setAttribute("aria-selected", String(active));
      });
      renderActiveArtifact();
    });
  });

  el.copyBtn.addEventListener("click", async () => {
    const art = activeArtifactContent();
    try {
      await navigator.clipboard.writeText(art.text);
      const orig = el.copyBtn.textContent;
      el.copyBtn.textContent = "Copied";
      setTimeout(() => {
        el.copyBtn.textContent = orig;
      }, 1200);
    } catch (_) {
      // Clipboard unavailable in non-secure context
    }
  });

  el.downloadBtn.addEventListener("click", () => {
    const art = activeArtifactContent();
    const blob = new Blob([art.text], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = art.filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  });
}

async function boot() {
  bindElements();
  wireEvents();
  initWorker();

  const initial = PRESETS[state.presetId];
  el.presetDesc.textContent = initial.description;
  el.editor.value = initial.verilog;
  updateLineGutter();
  syncChainButtons();
  syncCompactButton();

  try {
    const ready = await callWorker("init", {});
    if (ready.wasmBytes) state.wasmBytes = ready.wasmBytes;
    await runSolve();
  } catch (err) {
    setWasmStatus("error", "WASM · INIT FAILED");
    showError("WASM INITIALIZATION ERROR", err.message || String(err));
  }
}

document.addEventListener("DOMContentLoaded", boot);
