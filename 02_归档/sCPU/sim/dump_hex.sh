#!/usr/bin/env bash
# 反汇编指定 pc 范围：dump_hex.sh <hex> <start_pc> <end_pc>
H=${1:?hex}; A=${2:-0}; B=${3:-256}
python3 - "$H" "$A" "$B" <<'EOF'
import sys
h,a,b=sys.argv[1],int(sys.argv[2],0),int(sys.argv[3],0)
words=[l.strip() for l in open(h) if l.strip()]
for pc in range(a,b,4):
    i=pc//4
    print("%08x %s"%(pc, words[i] if i<len(words) else "--------"))
EOF
