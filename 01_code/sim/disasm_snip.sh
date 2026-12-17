#!/usr/bin/env bash
E=/root/simfix/test/coremark.elf
for t in riscv-none-elf-objdump riscv64-unknown-elf-objdump riscv32-unknown-elf-objdump objdump; do
  if command -v "$t" >/dev/null 2>&1; then
    echo "using $t"
    "$t" -d --start-address=0x2c --stop-address=0x54 "$E" | tail -16
    exit 0
  fi
done
echo "no objdump; raw words 0x2c..0x50:"
awk 'NR>=12 && NR<=21 {printf "0x%03x : %s\n", (NR-1)*4, $0}' /root/simfix/test/coremark.hex
