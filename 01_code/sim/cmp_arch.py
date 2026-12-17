import sys
from collections import defaultdict

def load(p):
    w = defaultdict(list)   # rd -> [values]
    s = defaultdict(list)   # addr -> [data]
    for line in open(p):
        t = line.split()
        if not t:
            continue
        if t[0] in ('W0', 'W1'):
            w[int(t[2])].append(int(t[3], 16))
        elif t[0] == 'S':
            s[int(t[1], 16)].append(int(t[2], 16))
    return w, s

wa, sa = load(sys.argv[1])
wb, sb = load(sys.argv[2])
print("reg keys ref/dut", len(wa), len(wb), " store keys", len(sa), len(sb))

bad = 0
for r in sorted(set(wa) | set(wb)):
    a, b = wa.get(r, []), wb.get(r, [])
    if a != b:
        n = min(len(a), len(b))
        i = next((k for k in range(n) if a[k] != b[k]), n)
        print(f"REG x{r} diverges at index {i}: ref_len={len(a)} dut_len={len(b)}")
        for k in range(max(0, i - 3), min(n, i + 4)):
            print(f"   [{k}] ref={a[k]:08x} dut={b[k]:08x}")
        bad += 1
        if bad > 5:
            break
for a0 in sorted(set(sa) | set(sb)):
    a, b = sa.get(a0, []), sb.get(a0, [])
    if a != b:
        n = min(len(a), len(b))
        i = next((k for k in range(n) if a[k] != b[k]), n)
        print(f"STORE {a0:08x} diverges at index {i}: ref_len={len(a)} dut_len={len(b)}")
        for k in range(max(0, i - 3), min(n, i + 4)):
            print(f"   [{k}] ref={a[k]:08x} dut={b[k]:08x}")
        bad += 1
        if bad > 10:
            break
if not bad:
    print("ALL per-destination sequences equal")
