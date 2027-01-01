"""Check how the real oracle tests handle missing and unlaunchable tools."""

import json
import os
import shlex
import shutil
import subprocess
import tempfile
from pathlib import Path

# One test from each binary that can skip a live comparison.
ICARUS = ("iverilog", "vvp")
CASES = {
    "dft_atpg": (
        "export::tests::icarus_passes_a_bench_on_the_correct_responses",
        ICARUS,
    ),
    "dft_atpg_wasm": (
        "tests::keyword_named_net_is_emitted_as_an_escaped_identifier",
        ICARUS,
    ),
    "icarus_bridge_oracle": ("icarus_matches_each_pattern_and_bridge_model", ICARUS),
    "icarus_stuck_at_oracle": ("icarus_passes_a_mutant_that_has_no_test", ICARUS),
    "icarus_transition_oracle": (
        "icarus_fails_the_comparison_with_one_functional_edge",
        ICARUS,
    ),
    "yosys_mapped_verilog": ("yosys_maps_a_mux", ("yosys",)),
    "formal_lec_scan_equivalence": (
        "formal_lec_proves_every_stitched_design_keeps_its_function_with_scan_disabled",
        ("formal-lec",),
    ),
}


def build_tests():
    # Compile with the normal PATH. Only the test process sees the reduced PATH.
    build = subprocess.check_output(
        ["cargo", "test", "--workspace", "--lib", "--no-run", "--message-format=json"]
        + ["--test", "icarus_*", "--test", "yosys_*", "--test", "formal_lec_*"]
    )
    return {
        item["target"]["name"]: item["executable"]
        for item in map(json.loads, build.splitlines())
        if item.get("executable") and item["profile"]["test"]
    }


def check_probe(binary, test, tools, missing):
    with tempfile.TemporaryDirectory() as directory:
        for tool in tools:
            if tool != missing:
                executable = shutil.which(tool)
                if not executable:
                    raise SystemExit(f"Put {tool} on PATH before running these checks")
                Path(directory, tool).symlink_to(Path(executable).resolve())
        command = [binary, "--exact", test]
        env = dict(os.environ, PATH=directory, DFT_ATPG_REQUIRE_ORACLES="1")
        result = subprocess.run(
            command,
            env=env,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        expected = f"required oracle `{missing}`"
        if result.returncode == 0 or expected not in result.stdout:
            raise SystemExit(
                f"{test} did not fail for missing {missing}\n{result.stdout}"
            )

        del env["DFT_ATPG_REQUIRE_ORACLES"]
        subprocess.check_output(command, env=env, stderr=subprocess.STDOUT)
        print(f"{test} without {missing} failed in strict mode and passed locally")

        # exec also reports ENOENT for a present script with a missing interpreter.
        broken = Path(directory, missing)
        broken.write_text(f"#!{directory}/missing-interpreter\n")
        broken.chmod(0o755)
        result = subprocess.run(command, env=env, capture_output=True, text=True)
        if result.returncode == 0 or f"cannot run `{missing}`" not in result.stdout:
            raise SystemExit(f"{test} accepted or misdiagnosed {broken}\n{result.stdout}{result.stderr}")
        print(f"{test} failed locally for {missing} with a missing interpreter")


def check_relative_path(binary):
    """The probe and every comparison must run the same formal-lec."""
    real = shutil.which("formal-lec")
    if not real:
        raise SystemExit("Put formal-lec on PATH before running these checks")
    real = Path(real).resolve()
    test = "formal_lec_proves_every_chain_shifts_in_the_map_order"
    crate = Path(__file__).resolve().parent.parent / "dft-atpg"
    with tempfile.TemporaryDirectory() as directory:
        logs = []
        for name in ("first", "second"):
            wrapper = Path(directory, name, "formal-lec")
            wrapper.parent.mkdir()
            log = Path(directory, f"{name}.log")
            wrapper.write_text(
                "#!/bin/sh\n"
                f'echo "$1" >> {shlex.quote(str(log))}\n'
                f'exec {shlex.quote(str(real))} "$@"\n'
            )
            wrapper.chmod(0o755)
            logs.append(log)
        first = os.path.relpath(Path(directory, "first"), crate)
        path = os.pathsep.join([first, str(Path(directory, "second"))])
        env = dict(os.environ, PATH=path, DFT_ATPG_REQUIRE_ORACLES="1")
        subprocess.check_output(
            [binary, "--exact", test], cwd=crate, env=env, stderr=subprocess.STDOUT
        )
        calls = [log.read_text().split() if log.exists() else [] for log in logs]
        if calls[0][:1] != ["--help"] or set(calls[0][1:]) != {"comb"} or calls[1]:
            raise SystemExit(f"{test} ran more than one formal-lec: {calls}")
        print(f"{test} ran the formal-lec of a relative PATH entry throughout")


if __name__ == "__main__":
    binaries = build_tests()
    for target, (test, tools) in CASES.items():
        for missing in tools:
            check_probe(binaries[target], test, tools, missing)
    check_relative_path(binaries["formal_lec_scan_equivalence"])
