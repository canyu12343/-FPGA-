#!/usr/bin/env bash
set -u
D="/mnt/d/紫光同创/盘古200Pro+开发板（MES2L676-200HP）配套资料/4_IC_datasheet/OV5640"
cd "$D" || exit 1
ls -la
for f in *.pdf; do
  base="${f%.pdf}"
  pdftotext -enc UTF-8 "$f" "/tmp/$base.txt" 2>/dev/null
  printf "%-60s %s lines\n" "$f" "$(wc -l < "/tmp/$base.txt" 2>/dev/null || echo 0)"
done
