#!/usr/bin/env bash
ls /root/scpu_trap/test/ 2>&1
echo "---- asm/elf files ----"
find /root/scpu_trap -maxdepth 2 -name '*.S' -o -maxdepth 2 -name '*.elf' -o -maxdepth 2 -name '*.ld' 2>/dev/null | head -20
echo "---- disasm of imem_trap 0x80..0x100 ----"
bash /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/dump_hex.sh /root/scpu_trap/test/imem_trap.hex 0x80 0x100
