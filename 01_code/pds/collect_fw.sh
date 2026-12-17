#!/usr/bin/env bash
# Copy the firmware build scaffolding into the collection folder.
set -e
DST="/mnt/d/集创赛紫光同创/05_sim"
cp /root/q7/test/start.s      "$DST/"
cp /root/q7/test/test.ld      "$DST/"
cp /root/q7/test/bin2hex.py   "$DST/"
cp /root/q7/csrc/stubs.cpp    "$DST/"
# clean up the four files that landed in / by the earlier quoting accident
for f in /start.s /test.ld /bin2hex.py /stubs.cpp; do
    [ -f "$f" ] && rm -f "$f" && echo "removed stray $f"
done
ls -la "$DST" | head -30
