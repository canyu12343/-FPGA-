#!/usr/bin/env bash
# =============================================================================
# regress_all.sh -- complete regression for the current RTL
#
#   CPU tests   (tb_dv.v)     : muldiv / trap / lane1 / misalign2 / lane1_alu /
#                               uart4 / lb / strlen / irq / CoreMark
#   peripheral  (tb_i2c.v)    : I2C master + vision window + DVP front end
#                               (the two OV5640 models are compiled in with
#                                +define+CAM_MODEL)
#
#   All images are compiled from sim/*.c here, so a fresh checkout only needs
#   this one command.
# =============================================================================
set -u
Q=/root/q7
S="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
D=/mnt/d/scpu_d1/vsrc
W=/root/regress

echo "== 1. sync RTL =="
cp "$D/soc_top.v"        "$Q/vsrc/soc_top.v"
cp "$D/vis_regs.v"       "$Q/vsrc/vis_regs.v"
cp "$D/dvp_rx.v"         "$Q/vsrc/dvp_rx.v"
cp "$D/stereo_front.v"   "$Q/vsrc/stereo_front.v"
cp "$D/frame_grab.v"     "$Q/vsrc/frame_grab.v"
cp "$D/frame_store.v"    "$Q/vsrc/frame_store.v"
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
cp "$D/i2c_master.v"     "$Q/vsrc/i2c_master.v"
cp "$D/cpu_core.v"       "$Q/vsrc/cpu_core.v"
cp "$D/uart.v"           "$Q/vsrc/uart.v"
cp "$D/gpio.v"           "$Q/vsrc/gpio.v"
cp "$S/tb_dv.v"          "$Q/tb_dv.v"
cp "$S/tb_i2c.v"         "$Q/tb_i2c.v"
cp "$S/i2c_slave_model.v" "$Q/i2c_slave_model.v"
cp "$S/dvp_cam_model.v"  "$Q/dvp_cam_model.v"
cp "$S/pll45_sim_stub.v" "$Q/pll45_sim_stub.v"

echo "== 2. build firmware images =="
mkdir -p $W; cd $W
cp "$S/i2c_test.c" "$S/vis_test.c" "$S/vision_demo.c" "$S/vision_demo_exp.h" .
cp $Q/test/start.s $Q/test/test.ld $Q/test/bin2hex.py .
riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -c start.s -o start.o
CF="-O2 -march=rv32im -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles"
build_img () {   # $1 source.c, $2 flags, $3 out name
  riscv64-unknown-elf-gcc $CF $2 -c $1 -o $3.o
  riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
      start.o $3.o -T test.ld -Wl,--gc-sections -lgcc -o $3.elf
  riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data $3.elf $3.bin
  python3 bin2hex.py $3.bin $3.hex >/dev/null
}
build_img i2c_test.c ""            i2c_test
build_img vis_test.c ""            vis_test
build_img vision_demo.c ""         vision_demo
echo "   ok"

echo "== 3. verilator builds =="
cd $Q
rm -rf obj_reg obj_vis
verilator --cc --exe --build --top-module tb_top --Mdir obj_reg -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_core.v vsrc/i2c_master.v vsrc/vis_regs.v \
  vsrc/dvp_rx.v vsrc/stereo_front.v \
  vsrc/frame_grab.v vsrc/frame_store.v \
  vsrc/ddr3_axi_master.v vsrc/ddr3_axi_model.v vsrc/ddr3_ctrl.v vsrc/ddr3_core.v vsrc/cdc_fifo.v vsrc/line_buf7.v vsrc/row_fetch.v vsrc/census7.v vsrc/stereo_match.v vsrc/match_engine.v \
  tb_dv.v pll45_sim_stub.v \
  csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_reg.log 2>&1 \
  || { echo "CPU TB BUILD FAILED"; tail -30 /tmp/v_reg.log; exit 1; }
verilator --cc --exe --build --top-module tb_top --Mdir obj_vis -Wno-fatal \
  +define+SIM_VERILATOR +define+CAM_MODEL -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_core.v vsrc/i2c_master.v vsrc/vis_regs.v \
  vsrc/dvp_rx.v vsrc/stereo_front.v \
  vsrc/frame_grab.v vsrc/frame_store.v \
  vsrc/ddr3_axi_master.v vsrc/ddr3_axi_model.v vsrc/ddr3_ctrl.v vsrc/ddr3_core.v vsrc/cdc_fifo.v vsrc/line_buf7.v vsrc/row_fetch.v vsrc/census7.v vsrc/stereo_match.v vsrc/match_engine.v \
  tb_i2c.v i2c_slave_model.v dvp_cam_model.v pll45_sim_stub.v \
  csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_vis.log 2>&1 \
  || { echo "PERIPH TB BUILD FAILED"; tail -30 /tmp/v_vis.log; exit 1; }
echo "   ok"

pass=0; fail=0
check_one () {   # image name maxc pattern...
  img=$1; name=$2; maxc=$3; shift 3
  cp "$img" vsrc/imem.hex
  out=$(timeout 400 ./obj_reg/Vtb_top +maxc=$maxc +dumpat=$((maxc-2000)) 2>&1)
  ok=1
  for pat in "$@"; do echo "$out" | grep -q "$pat" || ok=0; done
  if [ $ok -eq 1 ]; then printf "  %-10s PASS\n" "$name"; pass=$((pass+1));
  else printf "  %-10s FAIL\n" "$name"; fail=$((fail+1)); fi
}

check_periph () {  # image name maxc pattern
  img=$1; name=$2; maxc=$3; pat=$4
  cp "$img" vsrc/imem.hex
  out=$(timeout 400 ./obj_vis/Vtb_top +maxc=$maxc 2>&1)
  if echo "$out" | grep -q "$pat"; then printf "  %-10s PASS\n" "$name"; pass=$((pass+1));
  else printf "  %-10s FAIL\n" "$name"; fail=$((fail+1)); fi
}

echo "== 4. CPU directed tests =="
check_one /root/mdtest/muldiv.hex           muldiv     60000  "RESULT magic=deadbeef"
check_one /root/scpu_trap/test/imem_trap.hex trap      60000  "RESULT magic=deadbeef"
check_one /root/lane1test/lane1.hex         lane1      60000  "RESULT magic=deadbeef"
check_one /root/lane1test/misalign2.hex     misalign2  60000  "RESULT magic=deadbeef"
check_one /root/alu_test/lane1_alu.hex      lane1_alu  60000  "RESULT magic=deadbeef"
check_one /root/lane1test/uart_test4.hex    uart4     200000  "RESULT magic=deadbeef"
check_one /root/lane1test/lb_test.hex       lb         60000  "MEM 0 000000b7" "MEM 2 deadbeef"
check_one /root/lane1test/strlen_test.hex   strlen     60000  "MEM 0 0000000d" "MEM 1 deadbeef"
check_one /root/lane1test/irq_test.hex      irq       300000  "MEM 2 deadbeef"
check_one /root/simfix/test/coremark.hex    coremark   40000000  "MAGIC=DEADBEEF" "RESULT=PASS"

echo "== 5. peripheral tests =="
check_periph $W/i2c_test.hex i2c  4000000 "I2C TEST PASS"
check_periph $W/vis_test.hex vis  6000000 "VISION PATH TEST PASS"
check_periph $W/vision_demo.hex demo 12000000 "VISION DEMO PASS"

echo "== 6. stereo matcher (Census + WTA) =="
census_out=$(bash "$S/build_census.sh" 2>&1 | tail -20)
if echo "$census_out" | grep -q "CENSUS TEST PASS"; then
    printf "  %-10s PASS\n" census; pass=$((pass+1))
else
    printf "  %-10s FAIL\n" census; fail=$((fail+1))
fi

echo "== 7. match engine (two line buffers + matcher) =="
me_out=$(bash "$S/build_match_engine.sh" 2>&1 | tail -20)
if echo "$me_out" | grep -q "MATCH_ENGINE TEST PASS"; then
    printf "  %-10s PASS\n" matcheng; pass=$((pass+1))
else
    printf "  %-10s FAIL\n" matcheng; fail=$((fail+1))
fi

echo "== summary: $pass pass, $fail fail =="
[ $fail -eq 0 ]
