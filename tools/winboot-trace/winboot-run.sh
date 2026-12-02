#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# One winboot-trace run on the test box: exclusive card lock, freshly
# enumerated card, PCI remove / rescan afterwards. Arguments go to
# winboot-trace; output in trace.txt (folded) and full.log (every access).

D=${SPURS_DEV:-0000:02:00.0}
LOCK=${SPURS_LOCK:-/root/spurs/card.lock}
FW=${SPURS_FW:-/lib/firmware/spurs_engine.img}

if [ -z "$WINBOOT_LOCKED" ]; then
	export WINBOOT_LOCKED=1
	exec flock -w 90 "$LOCK" sh "$0" "$@"
fi
cd "$(dirname "$0")" || exit 1
grep -q '^spurs ' /proc/modules && rmmod spurs
echo 1 > /sys/bus/pci/devices/$D/remove
echo 1 > /sys/bus/pci/rescan
sleep 1
./winboot-trace --sys mhx_c1_krnl.sys --fw "$FW" --dev $D --log full.log "$@" > trace.txt 2>&1
echo "exit $?" >> trace.txt
echo 1 > /sys/bus/pci/devices/$D/remove
echo 1 > /sys/bus/pci/rescan
