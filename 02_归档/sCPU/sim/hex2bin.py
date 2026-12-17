import sys
src = "/root/scpu_trap/test/imem_trap.hex"
out = "/tmp/trap.bin"
words = []
for line in open(src):
    line = line.strip()
    if line:
        words.append(int(line, 16))
with open(out, "wb") as f:
    for w in words:
        f.write(w.to_bytes(4, "little"))
print("words", len(words))
