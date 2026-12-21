#!/usr/bin/env python3
"""
Cutpoint both RM_IHPSG13_1P_1024x32_c2_bm_bist SRAM macros in a Yosys JSON
netlist: promote all SRAM inputs to top-level outputs (checked by equiv_make),
promote A_DOUT[31:0] to shared top-level inputs, and remove the blackbox cells.
"""

import json
import sys
from pathlib import Path

SRAM_TYPE = "RM_IHPSG13_1P_1024x32_c2_bm_bist"


def max_bit_id(mod: dict) -> int:
    hi = 1
    for p in mod.get("ports", {}).values():
        for b in p.get("bits", []):
            if isinstance(b, int) and b > hi:
                hi = b
    for c in mod.get("cells", {}).values():
        for bits in c.get("connections", {}).values():
            for b in bits:
                if isinstance(b, int) and b > hi:
                    hi = b
    for n in mod.get("netnames", {}).values():
        for b in n.get("bits", []):
            if isinstance(b, int) and b > hi:
                hi = b
    return hi


def cutpoint(in_path: Path, out_path: Path, label: str) -> None:
    data = json.loads(in_path.read_text())
    mod = data["modules"]["tt_um_protocol_emulator"]
    cells = mod["cells"]
    ports = mod["ports"]
    netnames = mod.setdefault("netnames", {})

    next_bit = max_bit_id(mod) + 1
    sram_cells = [(k, v) for k, v in cells.items() if v.get("type") == SRAM_TYPE]
    if len(sram_cells) != 2:
        raise RuntimeError(f"[{label}] Expected 2 {SRAM_TYPE} cells, found {len(sram_cells)}: {[k for k, _ in sram_cells]}")

    prefixes_seen = set()
    for cell_name, cell in sram_cells:
        low = cell_name.lower()
        if "imem" in low:
            prefix = "imem_sram_"
        elif "data" in low or "dmem" in low:
            prefix = "data_sram_"
        else:
            raise RuntimeError(f"[{label}] Unrecognized SRAM cell name: {cell_name}")
        prefixes_seen.add(prefix)

        pdirs = cell["port_directions"]
        conns = cell["connections"]
        for pin, pdir in sorted(pdirs.items()):
            top_port = f"{prefix}{pin}"
            bits = list(conns[pin])
            if pdir == "input":
                # Driven by our logic -> promote to top-level output for equivalence checking
                ports[top_port] = {"direction": "output", "bits": bits}
            elif pdir == "output":
                # Drives our logic -> promote to shared top-level input
                clean_bits = []
                for b in bits:
                    if isinstance(b, int):
                        clean_bits.append(b)
                    else:
                        clean_bits.append(next_bit)
                        next_bit += 1
                ports[top_port] = {"direction": "input", "bits": clean_bits}
            else:
                raise RuntimeError(f"[{label}] Unexpected pin direction {pin}: {pdir}")
            netnames[top_port] = {"hide_name": 0, "bits": ports[top_port]["bits"], "attributes": {}}

        del cells[cell_name]

    assert prefixes_seen == {"imem_sram_", "data_sram_"}, f"[{label}] Prefix mismatch: {prefixes_seen}"

    dff_cnt = sum(1 for c in cells.values() if "DFF" in c.get("type", "").upper())
    print(f"[{label}] Cutpointed 2 SRAM macros -> {len(ports)} top ports, {len(cells)} total cells ({dff_cnt} DFFs).")
    data["modules"] = {"tt_um_protocol_emulator": mod}
    out_path.write_text(json.dumps(data))


def main() -> None:
    if len(sys.argv) != 4:
        print("Usage: cutpoint_sram.py <in.json> <out.json> <label>")
        sys.exit(2)
    cutpoint(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])


if __name__ == "__main__":
    main()
