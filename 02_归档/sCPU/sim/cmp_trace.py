import sys

def load(p):
    ev = []
    for line in open(p):
        t = line.split()
        if not t:
            continue
        if t[0] in ('W0', 'W1'):
            ev.append(('W', int(t[1], 16), int(t[2]), int(t[3], 16)))
        elif t[0] == 'S':
            ev.append(('S', int(t[1], 16), -1, int(t[2], 16)))
    return ev

a = load(sys.argv[1])
b = load(sys.argv[2])
print("ref events", len(a), "dut events", len(b))
i = 0
shown = 0
while i < min(len(a), len(b)):
    if a[i] != b[i]:
        print("first mismatch at index", i)
        lo = max(0, i - 8)
        for j in range(lo, i + 10):
            x = a[j] if j < len(a) else None
            y = b[j] if j < len(b) else None
            print(("%5d  REF %-38s DUT %s" % (j, str(x), str(y))))
            if x != y:
                shown += 1
        break
    i += 1
else:
    print("all compared events equal")
