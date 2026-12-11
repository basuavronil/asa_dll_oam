# asa_dll_oam
dll_oam: OAM engine. Sub-blocks: oam_rx, oam_tx, oam_enum, oam_longatom, oam_fifo.

Part of the ASA Data Link Layer (spec v2.0, chapter 5), SystemVerilog-2012.

- Files: dll_oam.sv oam_enum.sv oam_fifo.sv oam_longatom.sv oam_rx.sv oam_tx.sv 
- Compile order: asa_dll_pkg/rtl/dll_pkg.sv first, then this repo's rtl/*.sv (top module: dll_oam)
- Lint: `verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM --top-module dll_oam dll_pkg.sv rtl/*.sv` (0 warnings)
- Interfaces: see section 10 of the micro-architecture doc; internals: section 11.
- Assumptions: spec gaps are marked in comments in the RTL; register addresses are placeholders.

