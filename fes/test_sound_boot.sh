#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Simulates the sound CPU's start-up program with GHDL. Needs ghdl.
set -eu
cd "$(dirname "$0")/.."
smp=${1:-rtl/SMP.vhd}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
flags="--std=08 --ieee=synopsys -fexplicit -frelaxed --workdir=$work"
r=rtl/SPC700
ghdl -a $flags $r/SPC700_pkg.vhd $r/BCDAdj.vhd $r/AddSub.vhd $r/MulDiv.vhd $r/ALU.vhd $r/AddrGen.vhd \
	$r/MCode.vhd $r/SPC700.vhd "$smp" fes/sound_boot_tb.vhd
ghdl -e $flags -o "$work/tb" sound_boot_tb
for gap in 0 4 8; do
	(cd "$work" && ghdl -r $flags sound_boot_tb -gGAP=$gap --ieee-asserts=disable --stop-time=2sec)
done
