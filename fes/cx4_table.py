#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Write the CX4's table of constants, rtl/chip/CX4/cx4_table.mif.

The CX4 has 1024 24-bit constants for the maths its games do. Each is a plain
function of its place in the table, rounded down, so the core needs no dump of
the chip. Run without arguments to write the file, with --check to compare it.
"""

import sys
from decimal import ROUND_FLOOR, Decimal, getcontext
from pathlib import Path

getcontext().prec = 50
TINY = Decimal(10) ** -45
ONE = 1 << 24  # the largest constant is one less
OUTPUT = Path(__file__).resolve().parents[1] / "rtl/chip/CX4/cx4_table.mif"


def atan(x):
    halvings = 0
    while abs(x) > Decimal("0.05"):
        x = x / (1 + (1 + x * x).sqrt())
        halvings += 1
    total = power = x
    n = 1
    while abs(power) > TINY:
        power = -power * x * x
        n += 2
        total += power / n
    return total * 2**halvings


def sin(x):
    total = term = x
    n = 1
    while abs(term) > TINY:
        term = -term * x * x / ((n + 1) * (n + 2))
        n += 2
        total += term
    return total


PI = 4 * atan(Decimal(1))


def cos(x):
    return sin(PI / 2 - x)


def asin(x):
    return atan(x / (1 - x * x).sqrt())


def constant(value):
    # Exact results such as sin(pi/6) must not fall just below themselves.
    return min(int((value + Decimal(10) ** -40).to_integral_value(ROUND_FLOOR)), ONE - 1)


def table():
    words = [ONE - 1] + [constant(Decimal(1 << 23) / n) for n in range(1, 256)]  # reciprocal
    words += [constant(Decimal(n).sqrt() * (1 << 20)) for n in range(256)]
    angles = [PI * n / 256 for n in range(128)]  # a quarter turn
    words += [constant(ONE * sin(a)) for a in angles]
    words += [constant(ONE * asin(Decimal(n) / 128) / PI) for n in range(128)]
    words += [constant((1 << 16) * sin(a) / cos(a)) for a in angles]
    words += [constant(ONE * cos(a)) for a in angles]
    return words


def render():
    lines = [
        "-- Written by fes/cx4_table.py. Do not edit.",
        "-- Copyright (C) 2026 the FES contributors",
        "-- SPDX-License-Identifier: GPL-3.0-or-later",
        "WIDTH=24;", "DEPTH=1024;", "", "ADDRESS_RADIX=HEX;", "DATA_RADIX=HEX;", "", "CONTENT BEGIN",
    ]
    lines += [f"    {place:04X} : {word:06X};" for place, word in enumerate(table())]
    return "\n".join([*lines, "END;", ""])


if __name__ == "__main__":
    if sys.argv[1:] == ["--check"]:
        sys.exit(0 if OUTPUT.read_text() == render() else f"{OUTPUT} differs: run fes/cx4_table.py")
    OUTPUT.write_text(render())
