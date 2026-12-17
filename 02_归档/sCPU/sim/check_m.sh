#!/usr/bin/env bash
# build + run the RV32IM self-checking test, then the full regression
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim


# 1) 生成 mul/div 测试
mkdir -p /root/mdtest && cd /root/mdtest
cp $S/muldiv_test.S .
cp /root/q7/test/test.ld .
cp /root/q7/test/bin2hex.py .
riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles muldiv_test.S -T test.ld -o muldiv.elf 2>&1 | head -5 || exit 1
riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data muldiv.elf muldiv.bin
python3 bin2hex.py muldiv.bin muldiv.hex >/dev/null
ls -la muldiv.hex

# 2) 打补�?+ 编译 CPU
cd /root/q7
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_rv32im.py vsrc/cpu_p200s1.v vsrc/cpu_m.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_m.v obj_m >/dev/null || { echo BUILD_FAIL; tail -25 /tmp/v_obj_m.log; exit 1; }

echo "--- mul/div test ---"
cp /root/mdtest/muldiv.hex vsrc/imem.hex
timeout 200 ./obj_m/Vtb_top +maxc=200000 2>&1 | grep -a -e '^RESULT' -e 'MEM 0 ' | head -3

echo "--- regression ---"
for img in /root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex /root/lane1test/misalign2.hex /root/alu_test/lane1_alu.hex /root/lane1test/lb_test.hex /root/lane1test/strlen_test.hex /root/lane1test/uart_test4.hex /root/lane1test/irq_test.hex; do
  cp "$img" vsrc/imem.hex
  printf "%-20s " "$(basename $img)"
  timeout 200 ./obj_m/Vtb_top +maxc=300000 2>&1 | grep -a '^RESULT' | head -1
done
echo "--- coremark ---"
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_m/Vtb_top +maxc=30000000 2>&1 | grep -a -e '^RESULT' -e 'FETCH_ERR' | head -2
