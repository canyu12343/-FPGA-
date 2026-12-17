#!/usr/bin/env bash
# 找出两条 trace 的第一个分叉点并打印上下文
S=${1:-/tmp/tr_s1.txt}
D=${2:-/tmp/tr_d1.txt}
N=${3:-25}
awk -v N=$N 'NR==FNR{a[FNR]=$0; n=FNR; next}
     { if (FNR<=n && a[FNR]!=$0) {
         printf "FIRST DIFF at trace line %d (of %d)\n", FNR, n;
         for (i=(FNR>N?FNR-N:1); i<=FNR+2 && i<=n; i++) printf "  s1[%d] %s\n", i, a[i];
         for (i=(FNR>N?FNR-N:1); i<=FNR+2; i++) printf "  d1[%d] %s\n", i, (i==FNR? $0 : "?");
         exit } }' "$S" "$D"
echo "=== s1 tail ==="; tail -n 20 "$S"
echo "=== d1 around 1400-1420 ==="; sed -n '1400,1420p' "$D"
