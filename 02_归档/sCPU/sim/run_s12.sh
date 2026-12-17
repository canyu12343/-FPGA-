#!/usr/bin/env bash
# fix the bisect line, rebuild obj_s12, run CoreMark
cd /root/q7 || exit 1
python3 - <<'PY'
p = "vsrc/cpu_s12.v"
s = open(p).read()
s = s.replace("1''b0;", "1'b0;")
open(p, "w").write(s)
print("fixed:", [l.strip() for l in s.splitlines() if "BISECT: never" in l])
PY
bash /root/wip/sim/build_cpu.sh cpu_s12.v obj_s12 >/dev/null 2>&1 || { echo BUILD_FAIL; tail -20 /tmp/v_obj_s12.log; exit 1; }
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 500 ./obj_s12/Vtb_top +maxc=60000000 2>&1 | grep -a -e "^RESULT" -e FETCH_ERR | head -3
