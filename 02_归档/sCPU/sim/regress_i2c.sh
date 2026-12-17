#!/usr/bin/env bash
# kept for compatibility: the regression grew into regress_all.sh when the
# vision register window was added (it now also covers the peripheral tests).
exec bash "$(dirname "$0")/regress_all.sh"
