#!/usr/bin/env python3
"""
Automated Formal Mutation Testing Harness for tt_um_protocol_emulator (v2.2).
Non-destructively clones src/ and formal/ into /tmp, injects 12 realistic silicon
bugs across all 4 active RTL files, verifies 100% mutant kill rate via SymbiYosys,
and emits formal/RESULTS.md.
"""

import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

BASE_SUITES = [
    ("safety",     "formal/safety",   "top_safety.sby",    "prove", "k-induction (smtbmc bitwuzla)", "Top-level reset hygiene & TT pad deselect clamp"),
    ("fifo",       "formal/fifo",     "sync_fifo.sby",     "prove", "Unbounded IC3 (abc pdr)",       "sync_fifo_v2 data integrity, ordering & wrap"),
    ("core_isa",   "formal/core_isa", "core_isa.sby",      "bmc",   "BMC depth 12 (smtbmc bitwuzla)","execution_core_v2 golden ISA, OD lock & JSRC_TX_DONE"),
    ("crc",        "formal/framing",  "crc.sby",           "bmc",   "BMC depth 45 (smtbmc bitwuzla)","ETH32/USB16/USB5/CAN15 soundness & 1-bit err detect"),
    ("nrzi",       "formal/framing",  "nrzi_bitstuff.sby", "prove", "Unbounded IC3 (abc pdr)",       "USB NRZI & CAN bit-stuffing bijection & run bounds"),
    ("manchester", "formal/framing",  "manchester.sby",    "bmc",   "BMC depth 52 (smtbmc bitwuzla)","10BASE-T differential safety, bijection & TP_IDL EOF"),
    ("dma_arb",    "formal/dma_arb",  "dma_arb.sby",       "bmc",   "BMC depth 18 (smtbmc bitwuzla)","DMA arbiter mutex, 2-clk liveness & RX ring/EOF"),
    ("dma_iso",    "formal/dma_arb",  "dma_iso.sby",       "prove", "Unbounded IC3 (abc pdr)",       "Physical SRAM macro 2 KB TX/RX spatial isolation"),
]

MUTANTS = [
    {
        "id": "M01",
        "name": "Top-level pad clamp drives uio_oe=0xFF in reset/deselect",
        "file": "src/protocol_emulator_v2_top.sv",
        "old": "assign uio_oe  = active_tile ? proto_oe : 8'h00;",
        "new": "assign uio_oe  = active_tile ? proto_oe : 8'hFF;",
        "suite_dir": "formal/safety",
        "sby": "top_safety.sby",
        "task": "prove",
    },
    {
        "id": "M02",
        "name": "Tiny Tapeout tile-deselect pad clamp bypassed (active_tile stuck HIGH)",
        "file": "src/protocol_emulator_v2_top.sv",
        "old": "wire active_tile = ena_q;",
        "new": "wire active_tile = 1'b1;",
        "suite_dir": "formal/safety",
        "sby": "top_safety.sby",
        "task": "prove",
    },
    {
        "id": "M03",
        "name": "sync_fifo_v2 silently overwrites on push while full",
        "file": "src/execution_core_v2.sv",
        "old": "wire do_push    = push && (!full || do_pop);",
        "new": "wire do_push    = push;",
        "suite_dir": "formal/fifo",
        "sby": "sync_fifo.sby",
        "task": "prove",
    },
    {
        "id": "M04",
        "name": "sync_fifo_v2 corrupts count on simultaneous push+pop",
        "file": "src/execution_core_v2.sv",
        "old": "                    wptr_q        <= wptr_q + PTR_ONE;\n                    rptr_q        <= rptr_q + PTR_ONE;",
        "new": "                    wptr_q        <= wptr_q + PTR_ONE;\n                    rptr_q        <= rptr_q + PTR_ONE;\n                    count_q       <= count_q + CNT_ONE;",
        "suite_dir": "formal/fifo",
        "sby": "sync_fifo.sby",
        "task": "prove",
    },
    {
        "id": "M05",
        "name": "Open-drain hardware safety mask bypassed on gpio_out",
        "file": "src/execution_core_v2.sv",
        "old": "assign gpio_out       = gpio_out_q & ~open_drain_mask_q;",
        "new": "assign gpio_out       = gpio_out_q;",
        "suite_dir": "formal/core_isa",
        "sby": "core_isa.sby",
        "task": "bmc",
    },
    {
        "id": "M06",
        "name": "v2.2 osr_empty asserts 1 bit early (premature JSRC_TX_DONE)",
        "file": "src/execution_core_v2.sv",
        "old": "assign osr_empty      = osr_cnt_q[3];",
        "new": "assign osr_empty      = (osr_cnt_q == 4'd7);",
        "suite_dir": "formal/core_isa",
        "sby": "core_isa.sby",
        "task": "bmc",
    },
    {
        "id": "M07",
        "name": "execution_core_v2 escapes ST_HALTED back to ST_EXECUTE",
        "file": "src/execution_core_v2.sv",
        "old": "                    ST_HALTED: begin\n                        state_q <= ST_HALTED;",
        "new": "                    ST_HALTED: begin\n                        state_q <= ST_EXECUTE;",
        "suite_dir": "formal/core_isa",
        "sby": "core_isa.sby",
        "task": "bmc",
    },
    {
        "id": "M08",
        "name": "Ethernet CRC-32 polynomial 1-bit tap corruption (0xEDB88321)",
        "file": "src/framing_coprocessor.sv",
        "old": "crc_q <= {1'b0, crc_q[31:1]} ^ (fb ? 32'hEDB8_8320 : 32'h0000_0000);",
        "new": "crc_q <= {1'b0, crc_q[31:1]} ^ (fb ? 32'hEDB8_8321 : 32'h0000_0000);",
        "suite_dir": "formal/framing",
        "sby": "crc.sby",
        "task": "bmc",
    },
    {
        "id": "M09",
        "name": "CAN 2.0 bit-stuffer resets run counter to 0 (allows 6 same bits)",
        "file": "src/framing_coprocessor.sv",
        "old": "                    if (can_mode) begin\n                        tx_run_cnt_q  <= 3'd1;",
        "new": "                    if (can_mode) begin\n                        tx_run_cnt_q  <= 3'd0;",
        "suite_dir": "formal/framing",
        "sby": "nrzi_bitstuff.sby",
        "task": "prove",
    },
    {
        "id": "M10",
        "name": "10BASE-T Manchester TX drives common-mode (1,1) instead of diff",
        "file": "src/framing_coprocessor.sv",
        "old": "                        tx_p_q       <= ~tx_bit_in; // 0->(1,0), 1->(0,1)\n                        tx_n_q       <=  tx_bit_in;",
        "new": "                        tx_p_q       <= ~tx_bit_in; // 0->(1,0), 1->(0,1)\n                        tx_n_q       <= ~tx_bit_in;",
        "suite_dir": "formal/framing",
        "sby": "manchester.sby",
        "task": "bmc",
    },
    {
        "id": "M11",
        "name": "DMEM SRAM arbiter allows Host SPI + RX DMA grant collision",
        "file": "src/dmem_dma_engine.sv",
        "old": "assign gnt_host   = !rle_sram_req && !rx_dma_req && !tx_dma_req && host_req;",
        "new": "assign gnt_host   = !rle_sram_req && !tx_dma_req && host_req;",
        "suite_dir": "formal/dma_arb",
        "sby": "dma_arb.sby",
        "task": "bmc",
    },
    {
        "id": "M12",
        "name": "RX Ring DMA writes into Lower 2 KB TX buffer (spatial breach)",
        "file": "src/dmem_dma_engine.sv",
        "old": "dmem_addr  = {1'b1, rx_wptr_q[10:2]};",
        "new": "dmem_addr  = {1'b0, rx_wptr_q[10:2]};",
        "suite_dir": "formal/dma_arb",
        "sby": "dma_iso.sby",
        "task": "prove",
    },
]


def ignore_sby_artifacts(_dir, names):
    return [n for n in names if n.endswith(("_prove", "_bmc", "_cover"))]


def extract_failure_reason(out: str) -> str:
    m = re.search(r"failed assertion ([\w.$]+)", out)
    if m:
        return m.group(1)
    m = re.search(r"Assert failed in ([\w.$]+:\s*[\w.$]+)", out)
    if m:
        return m.group(1)
    m = re.search(r"Output \d+ of miter .* was asserted in frame (\d+)", out)
    if m:
        return f"abc pdr CEX @ frame {m.group(1)}"
    return "Formal CEX triggered"


def run_sby(cwd: Path, sby: str, task: str):
    t0 = time.time()
    proc = subprocess.run(
        ["sby", "-f", sby, task],
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    dt = time.time() - t0
    return proc.returncode, dt, proc.stdout


def main():
    print("=== Formal Mutation Testing Suite (v2.2 Frozen RTL) ===")
    killed = 0
    mut_rows = []

    with tempfile.TemporaryDirectory(prefix="fv_mut_") as tmp:
        tmp_root = Path(tmp)
        shutil.copytree(REPO_ROOT / "src", tmp_root / "src")
        shutil.copytree(REPO_ROOT / "formal", tmp_root / "formal", ignore=ignore_sby_artifacts)

        for m in MUTANTS:
            target = tmp_root / m["file"]
            orig_text = target.read_text()
            count = orig_text.count(m["old"])
            if count != 1:
                print(f"ERROR [{m['id']}]: pattern match count={count} in {m['file']}")
                sys.exit(2)

            target.write_text(orig_text.replace(m["old"], m["new"], 1))
            rc, dt, out = run_sby(tmp_root / m["suite_dir"], m["sby"], m["task"])
            # Restore original file immediately for next mutant
            target.write_text(orig_text)

            # In SBY, rc == 2 means FAIL (counterexample found -> mutant KILLED)
            if rc == 2 or ("DONE (FAIL" in out):
                status = "KILLED"
                killed += 1
                reason = extract_failure_reason(out)
            else:
                status = f"SURVIVED (rc={rc})"
                reason = "NO COUNTEREXAMPLE"

            print(f"[{m['id']}] {status:8s} ({dt:4.1f}s) | {m['name']} -> {reason}")
            mut_rows.append((m["id"], m["file"], m["name"], m["sby"], status, f"{dt:.1f}s", reason))

    # Write formal/RESULTS.md scorecard
    lines = [
        "# Phase 5 Formal Verification & Mutation Scorecard (`v2.2-gl-verified`)",
        "",
        "All formal proofs run against the **byte-identical frozen `v2.2` RTL** (`src/*.sv`) using external SystemVerilog verification wrappers under `formal/`.",
        "",
        "## 1. Formal Proof Suites (8 Suites — Prove / BMC + Non-Vacuity Cover)",
        "",
        "| Suite | Target | Method & Engine | Verified Contract |",
        "| :--- | :--- | :--- | :--- |",
    ]
    for name, sdir, sby, task, eng, desc in BASE_SUITES:
        lines.append(f"| `{name}` | `{sdir}/{sby}` | {eng} | {desc} |")

    lines += [
        "",
        f"## 2. Automated Formal Mutation Testing ({killed}/{len(MUTANTS)} Mutants Killed — {100.0*killed/len(MUTANTS):.0f}%)",
        "",
        "| ID | Target File | Injected Silicon Bug | Suite | Result | Time | Triggered Assertion / CEX |",
        "| :--- | :--- | :--- | :--- | :--- | :--- | :--- |",
    ]
    for row in mut_rows:
        lines.append(f"| `{row[0]}` | `{row[1]}` | {row[2]} | `{row[3]}` | **{row[4]}** | {row[5]} | `{row[6]}` |")

    out_md = REPO_ROOT / "formal/RESULTS.md"
    out_md.write_text("\n".join(lines) + "\n")
    print(f"\nScore: {killed}/{len(MUTANTS)} mutants killed ({100.0*killed/len(MUTANTS):.0f}%). Wrote {out_md}")

    if killed != len(MUTANTS):
        sys.exit(1)


if __name__ == "__main__":
    main()
