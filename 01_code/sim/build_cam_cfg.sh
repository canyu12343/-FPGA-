#!/usr/bin/env bash
# =============================================================================
# build_cam_cfg.sh -- build + run the OV5640 configuration test
#   The strict image is compiled with -DSIM_FAST (no real power-up delays) and
#   runs against the 16 bit register models of tb_i2c.v.  The DVP camera models
#   are not needed here, so the testbench is built without +define+CAM_MODEL.
# =============================================================================
set -e
Q=/root/q7
S="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
D=/mnt/d/scpu_d1/vsrc
W=/root/camcfgt
MAXC=${1:-12000000}

echo "== 1. sync RTL =="
cp "$D/soc_top.v"      "$Q/vsrc/soc_top.v"
cp "$D/vis_regs.v"     "$Q/vsrc/vis_regs.v"
cp "$D/i2c_master.v"   "$Q/vsrc/i2c_master.v"
cp "$D/dvp_rx.v"       "$Q/vsrc/dvp_rx.v"
cp "$D/stereo_front.v" "$Q/vsrc/stereo_front.v"
cp "$D/frame_grab.v"   "$Q/vsrc/frame_grab.v"
cp "$D/frame_store.v"  "$Q/vsrc/frame_store.v"
cp "$D/ddr3_axi_master.v" "$Q/vsrc/ddr3_axi_master.v"
cp "$D/ddr3_axi_model.v"  "$Q/vsrc/ddr3_axi_model.v"
cp "$D/ddr3_ctrl.v"       "$Q/vsrc/ddr3_ctrl.v"
cp "$D/cdc_fifo.v"         "$Q/vsrc/cdc_fifo.v"
cp "$D/line_buf7.v"        "$Q/vsrc/line_buf7.v"
cp "$D/row_fetch.v"        "$Q/vsrc/row_fetch.v"
cp "$D/census7.v"          "$Q/vsrc/census7.v"
cp "$D/stereo_match.v"     "$Q/vsrc/stereo_match.v"
cp "$D/match_engine.v"     "$Q/vsrc/match_engine.v"
cp "$D/census7.v"          "$Q/vsrc/census7.v"
cp "$D/stereo_match.v"     "$Q/vsrc/stereo_match.v"
cp "$D/match_engine.v"     "$Q/vsrc/match_engine.v"
cp "$D/row_fetch.v"        "$Q/vsrc/row_fetch.v"
cp "$D/census7.v"          "$Q/vsrc/census7.v"
cp "$D/stereo_match.v"     "$Q/vsrc/stereo_match.v"
cp "$D/match_engine.v"     "$Q/vsrc/match_engine.v"
cp "$D/ddr3_core.v"        "$Q/vsrc/ddr3_core.v"
cp "$D/cpu_core.v"     "$Q/vsrc/cpu_core.v"
cp "$D/uart.v"         "$Q/vsrc/uart.v"
cp "$D/gpio.v"         "$Q/vsrc/gpio.v"
cp "$S/tb_i2c.v"          "$Q/tb_i2c.v"
cp "$S/i2c_slave_model.v" "$Q/i2c_slave_model.v"
cp "$S/dvp_cam_model.v"   "$Q/dvp_cam_model.v"
cp "$S/pll45_sim_stub.v"  "$Q/pll45_sim_stub.v"

echo "== 2. build firmware =="
mkdir -p $W
cd $W
cp "$S/cam_cfg_test.c" "$S/ov5640_regs.h" .
cp $Q/test/start.s $Q/test/test.ld $Q/test/bin2hex.py .
CF="-O2 -march=rv32im -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -Wall"

riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -c start.s -o start.o
riscv64-unknown-elf-gcc $CF -DSIM_FAST -c cam_cfg_test.c -o cam_cfg.o
riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
    start.o cam_cfg.o -T test.ld -Wl,--gc-sections -lgcc -o cam_cfg.elf
riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data cam_cfg.elf cam_cfg.bin
python3 bin2hex.py cam_cfg.bin cam_cfg.hex >/dev/null
riscv64-unknown-elf-size cam_cfg.elf | tail -1

riscv64-unknown-elf-gcc $CF -DBOARD_SCAN -c cam_cfg_test.c -o cam_cfg_board.o
riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
    start.o cam_cfg_board.o -T test.ld -Wl,--gc-sections -lgcc -o cam_cfg_board.elf
riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data cam_cfg_board.elf cam_cfg_board.bin
python3 bin2hex.py cam_cfg_board.bin cam_cfg_board.hex >/dev/null
riscv64-unknown-elf-size cam_cfg_board.elf | tail -1

echo "== 3. verilator build =="
cd $Q
rm -rf obj_cam
verilator --cc --exe --build --top-module tb_top --Mdir obj_cam -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_core.v vsrc/i2c_master.v vsrc/vis_regs.v \
  vsrc/dvp_rx.v vsrc/stereo_front.v vsrc/frame_grab.v vsrc/frame_store.v \
  vsrc/ddr3_axi_master.v vsrc/ddr3_axi_model.v vsrc/ddr3_ctrl.v vsrc/ddr3_core.v vsrc/cdc_fifo.v vsrc/line_buf7.v vsrc/row_fetch.v vsrc/census7.v vsrc/stereo_match.v vsrc/match_engine.v \
  tb_i2c.v i2c_slave_model.v pll45_sim_stub.v \
  csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_cam.log 2>&1 \
  || { echo "VERILATOR BUILD FAILED"; tail -40 /tmp/v_cam.log; exit 1; }
echo "   build ok"

echo "== 4. run =="
cp $W/cam_cfg.hex $Q/vsrc/imem.hex
timeout 900 ./obj_cam/Vtb_top +maxc=$MAXC
