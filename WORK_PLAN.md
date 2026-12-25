# Work Plan

Backlog snapshot from current GitHub label state, maintained by the Guide role.
Direction lives in the hand-written roadmap: [`ROADMAP.md`](ROADMAP.md).

The body below is a snapshot of GitHub label state as of the last merged docs-maintenance PR — it may lag live labels until the next one merges. The `_Generated:` stamp at the top of the generated region dates the snapshot; `git log -1 -- WORK_PLAN.md` finds the merge that wrote it.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

<!-- guide:plan-body:start -->
_Generated: 2026-12-25T08:45:40Z (snapshot; compare against live labels)_
## Operator Attention: Merge-Risk-Hold Pileup

Judge-approved PRs under a hold (`loom:blocked` or `loom:operator`) — a human merge decision, or the prerequisite shown, is missing.

_None._

## Very Important

`loom:very-important` (one counts per workspace); every stage takes these first.

- **#67**: Generate launch-on-capture transition tests with PODEM and the SAT fallback

## Important

`loom:important`; taken before unlabelled work.

- **#68**: Replay launch-on-capture transition tests in a Verilog testbench checked by Icarus
- **#71**: Run the Icarus and Yosys oracle tests in CI, and fail there when a tool is missing

## Ready

Human-approved issues (`loom:issue`) ready for implementation — excluding held (`loom:blocked`/`loom:operator`/`loom:frozen`), `loom:building`, and issues with an open linked PR (native admission `OPEN_PR`; listed under Issues with Open PRs).

- **#67**: Generate launch-on-capture transition tests with PODEM and the SAT fallback
- **#68**: Replay launch-on-capture transition tests in a Verilog testbench checked by Icarus
- **#69**: Rank candidate stuck-at faults from the failing responses of a scan test
- **#71**: Run the Icarus and Yosys oracle tests in CI, and fail there when a tool is missing
- **#72**: Simulate launch-on-shift transition tests using the scan chain order
- **#79**: simplify: remove the unreachable "top" module fallback and the redundant GroupedPort::escaped field in the wasm workbench
- **#80**: simplify: write each repeated JSON shape in the wasm workbench once
- **#81**: simplify: write the wasm workbench's flip-flop pin errors once each

## Issues with Open PRs (Not Dispatchable)

`loom:issue` issues an open linked PR already holds — native admission would refuse them (`OPEN_PR`); listed with the PR and its stage, not counted above.

_None._

## In Progress

Issues currently being built (`loom:building`).

_None._

## PRs Awaiting Review

PRs waiting on Judge (`loom:review-requested`).

_None._

## Approved (Awaiting Merge)

PRs that passed review (`loom:pr`); unmarked PRs are queued for Champion auto-merge, PRs marked `*(held …)*` are not (the hold decides).

_None._

## Proposed

Issues carrying `loom:curated`.

- **#67**: Generate launch-on-capture transition tests with PODEM and the SAT fallback *(curated)*
- **#68**: Replay launch-on-capture transition tests in a Verilog testbench checked by Icarus *(curated)*
- **#69**: Rank candidate stuck-at faults from the failing responses of a scan test *(curated)*
- **#71**: Run the Icarus and Yosys oracle tests in CI, and fail there when a tool is missing *(curated)*
- **#72**: Simulate launch-on-shift transition tests using the scan chain order *(curated)*

## Proposed (Architect / Hermit)

_None._

## Epics

_None._

## Backlog Balance

| Bucket | Count |
|------|-------|
| Operator merge-risk holds | 0 |
| Very important | 1 |
| Important | 2 |
| Ready (`loom:issue`, net of holds/building/open-linked-PRs) | 8 |
| In Progress (`loom:building`) | 0 |
| Held, no other bucket | 1 |
| PRs awaiting review | 0 |
| Approved PRs awaiting merge | 0 |
| Curated | 5 |
| Architect / Hermit proposals | 0 |
| Active epics | 0 |
<!-- guide:plan-body:end -->
