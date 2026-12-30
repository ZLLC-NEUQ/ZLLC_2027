#!/usr/bin/env bash
# Run from any directory after building the H743 V2 firmware.
set -eu
cd "$(dirname "$0")/../../../.."
tests=src/drivers/mtf02p/tests
work=$(mktemp -d)
trap 'rm -f "$work/mico" "$work/msp" "$work/aid"; rmdir "$work"' EXIT
flags=(-std=gnu++17 -Wall -Wextra -Werror -fsanitize=address,undefined -no-pie)
g++ "${flags[@]}" "$tests/MicoLinkTest.cpp" -o "$work/mico"
"$work/mico"
flags+=(-Wno-unused-parameter -D__PX4_POSIX -D__PX4_LINUX \
    -Iplatforms/common/include -Iplatforms/posix/include -Iplatforms/posix/src/px4/generic/generic/include \
    -Iplatforms/posix/src/px4/common/include -Iboards/px4/sitl/src -Isrc -Isrc/include -Isrc/lib \
    -Iplatforms/common -Ibuild/micoair_h743-v2_default -include visibility.h)
g++ "${flags[@]}" "$tests/MspSensorPairTest.cpp" src/lib/rc/common_rc.cpp -o "$work/msp"
"$work/msp" ${1:+"$1"}
g++ "${flags[@]}" "$tests/MspAidingTest.cpp" -o "$work/aid"
"$work/aid" ${2:+"$2"}
echo 'MTF-02P MicoLink + MSPv2 tests passed'
