# Round 6: build PDS project + synthesize sCPU for Pangu 100Pro+
# Run with: pds_shell -file build_round6.tcl -work_dir <dir> -project_name sCPU

# 1) Target device: Logos2 PG2L100H -6 FBG676
set_arch -family Logos2 -device PG2L100H -speedgrade -6 -package FBG676

# 2) Design sources. soc_top.v already `include "vsrc/uart.v" and "vsrc/gpio.v",
#    so only cpu_core.v and soc_top.v are added (tb_top.v is simulation-only).
add_design {vsrc/cpu_core.v}
add_design {vsrc/soc_top.v}

# 3) Constraints: 27 MHz clock + pinout (sCPU.fdc)
add_constraint {sCPU.fdc}

# 4) Compile (elaborate), top = soc_top
compile -top_module soc_top -include_path {vsrc}

# 5) Synthesize with ADS
synthesize -ads
