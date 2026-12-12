#!/bin/sh
# Copy the protocol + rate-controller code from the firmware repo, so the PC and the drone
# always speak the same format.  Usage: ./sync_fw.sh /path/to/STM32H750-board
set -e
FW=${1:?usage: $0 /path/to/STM32H750-board}
for f in fc_rftlm fc_devscan fc_rate; do
    cp "$FW/Core/Inc/$f.h" fw/include/
    cp "$FW/Core/Src/$f.c" fw/src/
done
echo "fw/ synced from $FW ($(git -C "$FW" rev-parse --short HEAD 2>/dev/null || echo 'no git'))"
