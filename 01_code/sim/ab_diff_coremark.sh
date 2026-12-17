#!/usr/bin/env bash
# compare the complete simulation output of the pre-I2C and post-I2C builds
set -u
cd /root/q7 || exit 1
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 300 ./obj_ab/Vtb_top  +maxc=30000000 > /tmp/cm_base.txt 2>&1
timeout 300 ./obj_reg/Vtb_top +maxc=30000000 > /tmp/cm_i2c.txt  2>&1
echo "baseline bytes: $(wc -c < /tmp/cm_base.txt), i2c bytes: $(wc -c < /tmp/cm_i2c.txt)"
if diff -q /tmp/cm_base.txt /tmp/cm_i2c.txt >/dev/null; then
  echo "CORE MARKET OUTPUT IDENTICAL (byte for byte)"
else
  echo "DIFFERENCES:"
  diff /tmp/cm_base.txt /tmp/cm_i2c.txt | head -30
fi
echo "--- tail of the run"
tail -2 /tmp/cm_i2c.txt
