#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the clean open-source SNES ST010 program.

Modes:
  1. Default: runs a Python NEC uPD96050 simulator matching rtl/chip/DSP/DSPn.vhd
     (VER="100": 11-bit DP/RP/PC, 8-level stack, 2048x16 shared RAM) across
     all 8 ST010 commands (0x01..0x08) and checks against a pure-Python
     reference model.
  2. --ghdl: simulates rtl/chip/DSP/DSPn.vhd (VER="100") in GHDL (single
     nice'd --cpus=1 --memory=1g container) with the built-in clean ST010
     program, plus tb_switch_st010 verifying USE_USER_ROM 0 -> 1 -> 0.
  3. --original /path/to/st010.rom: black-box side-by-side comparison in GHDL
     between our clean built-in ST010 and a user-supplied original ST010 ROM
     kept outside the repository. NEVER prints or exports any byte of the
     original ROM.
"""

from __future__ import annotations

import argparse
import hashlib
import math
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import st010_clean  # noqa: E402
import test_dsp1  # noqa: E402

GHDL_IMAGE = test_dsp1.GHDL_IMAGE
ST010_EXPECTED_SHA = "1350f287c46b22e6fb2b7ac5f0a450e03c90548286cdd5192d1f4668bdc01802"


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def u16(v: int) -> int:
    return v & 0xFFFF


# ---------------------------------------------------------------------------
# Pure-Python ST010 behavioral reference
# ---------------------------------------------------------------------------
def ref_sin(k: int) -> int:
    return s16(int(round(32767.0 * math.sin(2.0 * math.pi * (k & 0xFF) / 256.0))))


def ref_cos(k: int) -> int:
    return ref_sin(k + 64)


def ref_mul(a: int, b: int) -> tuple[int, int]:
    a, b = s16(a), s16(b)
    if a == -32768 and b == -32768:
        return 0, 0
    prod = (a * b) << 1
    return prod & 0xFFFF, (prod >> 16) & 0xFFFF


def ref_atan2(x: int, y: int) -> int:
    x, y = s16(x), s16(y)
    if x == 0 and y == 0:
        return 0x8000
    sx, sy = x < 0, y < 0
    ax = min(32767, abs(x))
    ay = min(32767, abs(y))
    if ax >= ay:
        num, den = ay, ax
    else:
        num, den = ax, ay
    if num == 0:
        a = 0
    elif num == den:
        a = 32
    else:
        xx, yy = den, num
        while xx >= 32:
            xx >>= 1; yy >>= 1
        while xx < 16:
            xx <<= 1; yy <<= 1
        if yy == 0:
            yy = 1
        a = 32 if yy >= xx else int(round(math.atan(yy / xx) * 128.0 / math.pi))
    if ax >= ay:
        if not sx:
            ang = (0xC0 - a) if not sy else (0xC0 + a)
        else:
            ang = (0x40 + a) if not sy else (0x40 - a)
    else:
        if not sy:
            ang = (0x80 + a) if not sx else (0x80 - a)
        else:
            ang = (0x00 - a) if not sx else (0x00 + a)
    return (ang & 0xFF) << 8


def ref_hypot(x: int, y: int) -> int:
    ax, ay = abs(s16(x)), abs(s16(y))
    hi, lo = max(ax, ay), min(ax, ay)
    return ((hi * 0x7AF0 + lo * 0x32EC + 0x4000) >> 15) & 0xFFFF


def ref_rotate(x: int, y: int, ang16: int) -> tuple[int, int]:
    x, y = s16(x), s16(y)
    k = (ang16 >> 8) & 0xFF
    c, s = ref_cos(k), ref_sin(k)
    rx = (((x * c) >> 15) + ((y * s) >> 15)) & 0xFFFF
    ry = (((y * c) >> 15) - ((x * s) >> 15)) & 0xFFFF
    return rx, ry


# ---------------------------------------------------------------------------
# Minimal NEC uPD96050 simulator matching rtl/chip/DSP/DSPn.vhd (VER="100")
# ---------------------------------------------------------------------------
class ST010Sim:
    def __init__(self, prog: list[int], data: list[int]):
        self.prog = prog
        self.data = data
        self.reset()

    def reset(self):
        self.ram = [0] * 2048
        self.pc = 0
        self.stack = [0] * 8
        self.sp = 0
        self.dp = 0
        self.rp = 0x7FF
        self.acc = [0, 0]
        self.flags = [[0] * 6, [0] * 6]  # ov0, ov1, z, c, s0, s1
        self.tr = 0
        self.trb = 0
        self.k = 0
        self.l = 0
        self.so = 0
        self.dr = 0
        self.rqm = 0
        self.drs = 0
        self.drc = 0
        self.usf0 = 0
        self.usf1 = 0
        self.dma = 0
        self.ei = 0
        self.p0 = 0
        self.p1 = 0
        self.cycles = 0
        self.max_sp = 0

    def step(self):
        ins = self.prog[self.pc & 0x7FF]
        self.pc = (self.pc + 1) & 0x7FF
        self.cycles += 1
        kind = (ins >> 22) & 3
        prod = s16(self.k) * s16(self.l)
        m_val = (prod >> 15) & 0xFFFF
        n_val = (prod << 1) & 0xFFFF
        ram_qa = self.ram[self.dp & 0x7FF]
        ram_qb = self.ram[(self.dp ^ 0x40) & 0x7FF]
        sgn = 0x8000 ^ (0xFFFF if self.flags[0][5] else 0)
        sr = (
            (self.rqm << 15) | (self.usf1 << 14) | (self.usf0 << 13)
            | (self.drs << 12) | (self.dma << 11) | (self.drc << 10)
            | (self.ei << 7) | (self.p1 << 1) | self.p0
        )
        if kind == 2:  # JP
            brch = (ins >> 13) & 0x1FF
            na = (ins >> 2) & 0x7FF
            if brch == 0:
                self.pc = self.so & 0x7FF
            elif (brch >> 6) == 0b010:
                cond_sel = (brch >> 2) & 0xF
                pol = (brch >> 1) & 1
                neq = brch & 1
                if cond_sel == 0: cbit = self.flags[0][3]
                elif cond_sel == 1: cbit = self.flags[1][3]
                elif cond_sel == 2: cbit = self.flags[0][2]
                elif cond_sel == 3: cbit = self.flags[1][2]
                elif cond_sel == 4: cbit = self.flags[0][0]
                elif cond_sel == 5: cbit = self.flags[1][0]
                elif cond_sel == 6: cbit = self.flags[0][1]
                elif cond_sel == 7: cbit = self.flags[1][1]
                elif cond_sel == 8: cbit = self.flags[0][4]
                elif cond_sel == 9: cbit = self.flags[1][4]
                elif cond_sel == 10: cbit = self.flags[0][5]
                elif cond_sel == 11: cbit = self.flags[1][5]
                elif cond_sel == 12:
                    dpl = self.dp & 0xF
                    want = 0xF if pol else 0x0
                    if (dpl != want) if neq else (dpl == want):
                        self.pc = na
                    return
                elif cond_sel == 15: cbit = self.rqm
                else: cbit = 0
                if cbit ^ (pol ^ 1):
                    self.pc = na
            elif (brch >> 7) == 0b10 and (brch & 0x3F) == 0:
                if brch & 0x40:
                    self.stack[self.sp & 7] = self.pc
                    self.sp = (self.sp + 1) & 7
                    self.max_sp = max(self.max_sp, self.sp)
                self.pc = na
            return

        if kind == 3:  # LD
            op_id = (ins >> 6) & 0xFFFF
            dst = ins & 0xF
        else:
            p_sel = (ins >> 20) & 3
            alu = (ins >> 16) & 0xF
            acc_i = (ins >> 15) & 1
            dpl = (ins >> 13) & 3
            dph = (ins >> 9) & 0xF
            rp_dec = (ins >> 8) & 1
            src = (ins >> 4) & 0xF
            dst = ins & 0xF
            src_map = {
                0: self.trb, 1: self.acc[0], 2: self.acc[1], 3: self.tr,
                4: self.dp & 0x7FF, 5: self.rp & 0x7FF, 6: self.data[self.rp & 0x7FF], 7: sgn,
                8: self.dr, 9: self.dr, 10: sr, 11: 0, 12: 0,
                13: self.k, 14: self.l, 15: ram_qa,
            }
            op_id = src_map[src]
            if src == 8:
                self.rqm = 1
            q = self.acc[acc_i]
            fc = self.flags[1 - acc_i][3]
            if (alu >> 1) == 0b100:
                p = 1
            else:
                p = (ram_qa, op_id, m_val, n_val)[p_sel]
            if alu != 0:
                if alu == 1: r = q | p
                elif alu == 2: r = q & p
                elif alu == 3: r = q ^ p
                elif alu == 4: r = (q - p) & 0xFFFF
                elif alu == 5: r = (q + p) & 0xFFFF
                elif alu == 6: r = (q - p - fc) & 0xFFFF
                elif alu == 7: r = (q + p + fc) & 0xFFFF
                elif alu == 8: r = (q - p) & 0xFFFF
                elif alu == 9: r = (q + p) & 0xFFFF
                elif alu == 10: r = (~q) & 0xFFFF
                elif alu == 11: r = ((q & 0x8000) | (q >> 1)) & 0xFFFF
                elif alu == 12: r = ((q << 1) | fc) & 0xFFFF
                elif alu == 13: r = ((q << 2) | 3) & 0xFFFF
                elif alu == 14: r = ((q << 4) | 0xF) & 0xFFFF
                elif alu == 15: r = ((q << 8) | (q >> 8)) & 0xFFFF
                else: r = q
                self.acc[acc_i] = r
                fl = self.flags[acc_i]
                fl[4] = (r >> 15) & 1
                fl[2] = 1 if r == 0 else 0
                if alu in (1, 2, 3, 10, 13, 14, 15):
                    fl[3] = 0; fl[0] = 0; fl[1] = 0
                elif alu in (4, 6, 8):
                    fl[3] = 1 if r > q else 0
                elif alu in (5, 7, 9):
                    fl[3] = 1 if r < q else 0
                elif alu == 11:
                    fl[3] = q & 1
                elif alu == 12:
                    fl[3] = (q >> 15) & 1
                if alu in (4, 5, 6, 7, 8, 9):
                    ov0 = (((q ^ r) >> 15) & 1) & ((((q ^ p) >> 15) ^ (alu & 1)) & 1)
                    fl[0] = ov0
                    if ov0:
                        fl[5] = fl[1] ^ (1 - ((r >> 15) & 1))
                        fl[1] ^= 1
            if dpl == 1: self.dp = (self.dp & 0x7F0) | ((self.dp + 1) & 0xF)
            elif dpl == 2: self.dp = (self.dp & 0x7F0) | ((self.dp - 1) & 0xF)
            elif dpl == 3: self.dp = self.dp & 0x7F0
            self.dp ^= dph << 4
            if rp_dec: self.rp = (self.rp - 1) & 0x7FF
            if kind == 1:
                self.sp = (self.sp - 1) & 7
                self.pc = self.stack[self.sp]

        if dst == 1: self.acc[0] = op_id
        elif dst == 2: self.acc[1] = op_id
        elif dst == 3: self.tr = op_id
        elif dst == 4: self.dp = op_id & 0x7FF
        elif dst == 5: self.rp = op_id & 0x7FF
        elif dst == 6: self.dr = op_id; self.rqm = 1
        elif dst == 7:
            self.usf1 = (op_id >> 14) & 1
            self.usf0 = (op_id >> 13) & 1
            self.dma = (op_id >> 11) & 1
            self.drc = (op_id >> 10) & 1
            self.ei = (op_id >> 7) & 1
            self.p1 = (op_id >> 1) & 1
            self.p0 = op_id & 1
        elif dst in (8, 9): self.so = op_id
        elif dst == 10: self.k = op_id
        elif dst == 11: self.k = op_id; self.l = self.data[self.rp & 0x7FF]
        elif dst == 12: self.k = ram_qb; self.l = op_id
        elif dst == 13: self.l = op_id
        elif dst == 14: self.trb = op_id
        elif dst == 15: self.ram[self.dp & 0x7FF] = op_id

    def run_cmd(self, cmd: int, writes: list[tuple[int, int]], max_cycles: int = 50000) -> int:
        self.ram = [0] * 2048
        for addr, val in writes:
            self.ram[addr // 2] = u16(val)
        self.ram[0x10] = u16(cmd)
        t0 = self.cycles
        while (self.ram[0x10] & 0x8000) != 0:
            self.step()
            if self.cycles - t0 > max_cycles:
                raise TimeoutError(f"cmd {cmd:#x} timed out at PC={self.pc:#x}")
        return self.cycles - t0


def build_suite():
    """List of (name, cmd, writes, check_addrs, max_tol)."""
    cases = []

    # 0x06 Multiply
    for lbl, a, b in [("0_0", 0, 0), ("100_200", 100, 200), ("m100_200", -100, 200),
                      ("7fff", 0x7FFF, 0x7FFF), ("min_min", -32768, -32768), ("1234_5678", 1234, 5678)]:
        cases.append((f"mul_{lbl}", 0x8006, [(0, a), (2, b)], [0x10, 0x12], 0))

    # 0x03 2D Scale
    for lbl, x, y, sc in [("0", 100, 200, 0), ("100", 100, 200, 0x100), ("400", 100, 200, 0x400),
                          ("neg", -100, 200, 0x4000), ("both", 1000, -500, 0x2000)]:
        cases.append((f"scl_{lbl}", 0x8003, [(0, x), (2, y), (4, sc)], [0x10, 0x12, 0x14, 0x16], 0))

    # 0x08 2D Rotate
    for lbl, x, y, ang in [("0", 1000, 0, 0), ("100", 10000, 5000, 0x0100),
                           ("2000", 10000, 5000, 0x2000), ("4000", 1000, 500, 0x4000),
                           ("6000", 10000, 5000, 0x6000), ("8000", 10000, 5000, 0x8000),
                           ("c000", 10000, 5000, 0xC000)]:
        cases.append((f"rot_{lbl}", 0x8008, [(0, x), (2, y), (4, ang)], [0x10, 0x12], 0))

    # 0x01 Atan2
    for lbl, x, y in [("0_0", 0, 0), ("p_0", 1000, 0), ("0_p", 0, 1000), ("n_0", -1000, 0),
                      ("0_n", 0, -1000), ("pp", 1000, 1000), ("nn", -1000, -1000),
                      ("p_half", 1000, 500), ("half_p", 500, 1000), ("np", -500, 1000), ("pn", 1000, -500)]:
        cases.append((f"atan_{lbl}", 0x8001, [(0, x), (2, y)], [0x10], 0))

    # 0x04 Hypot
    for lbl, x, y in [("0_0", 0, 0), ("10_0", 10, 0), ("16_0", 16, 0), ("100_0", 100, 0),
                      ("1k_0", 1000, 0), ("10k_0", 10000, 0), ("32k_0", 32767, 0),
                      ("neg", -1000, -1000), ("1k_500", 1000, 500), ("1k_800", 1000, 800),
                      ("min_0", -32768, 0), ("0_min", 0, -32768),
                      ("min_1k", -32768, 1000), ("min_min", -32768, -32768)]:
        cases.append((f"hyp_{lbl}", 0x8004, [(0, x), (2, y)], [0x10], 0))

    # 0x02 Sort Driver Placements (plus count=0, count=1, duplicate keys)
    cases.append(("sort_0", 0x8002, [(0x24, 0), (0x40, 123)], [0x40], 0))
    cases.append(("sort_1", 0x8002, [(0x24, 1), (0x40, 123), (0x80, 0x55)], [0x40, 0x80], 0))
    cases.append(("sort_5", 0x8002, [
        (0x24, 5), (0x40, 30), (0x42, 10), (0x44, 50), (0x46, 20), (0x48, 40),
        (0x80, 0xA0), (0x82, 0xA1), (0x84, 0xA2), (0x86, 0xA3), (0x88, 0xA4),
    ], [0x40, 0x42, 0x44, 0x46, 0x48, 0x80, 0x82, 0x84, 0x86, 0x88], 0))
    cases.append(("sort_u16", 0x8002, [
        (0x24, 4), (0x40, 0xFFF6), (0x42, 10), (0x44, 0x8000), (0x46, 0x7FFF),
        (0x80, 1), (0x82, 2), (0x84, 3), (0x86, 4),
    ], [0x40, 0x42, 0x44, 0x46, 0x80, 0x82, 0x84, 0x86], 0))

    # 0x07 Raster Data Calc (check all 4 arrays sampled + endpoints, tolerance <= 2 LSB)
    r_addrs = [0x002, 0x004] + [0x0F0 + 2*k for k in (0, 1, 15, 64, 128, 175)] + \
              [0x250 + 2*k for k in (0, 1, 64, 175)] + \
              [0x3B0 + 2*k for k in (0, 1, 64, 175)] + \
              [0x510 + 2*k for k in (0, 1, 64, 175)]
    for lbl, ang in [("0000", 0x0000), ("0100", 0x0100), ("2000", 0x2000), ("4000", 0x4000), ("6000", 0x6000), ("8000", 0x8000)]:
        cases.append((f"rst_{lbl}", 0x8007, [(0, ang)], r_addrs, 2))

    # 0x05 Simulated Driver Coordinate Calc (including exact boundary checks)
    ai_out = [0x00, 0x02, 0x04, 0x06, 0x10, 0xC0, 0xC2, 0xC4, 0xC6, 0xC8, 0xCA, 0xCC, 0xCE, 0xD0, 0xD2, 0xD4, 0xDA, 0xDC]
    base = {0xC0: 0x0500, 0xC2: 0x0000, 0xC4: 0x0100, 0xC6: 0x0000, 0xC8: 0x0000, 0xCA: 0x0000, 0xCC: 0xC000,
            0xD4: 0x0100, 0xD6: 0x0010, 0xD8: 0x0200, 0xDA: 0x0000, 0xDC: 0x0000, 0xDE: 0x0800, 0xE0: 0x0100}
    for lbl, ov in [
        ("aligned", {}),
        ("d4_200", {0xD4: 0x0200}),
        ("spd_0080", {0xD4: 0x0080}),
        ("spd_00ff", {0xD4: 0x00FF}),
        ("spd_cap", {0xD4: 0x01F8}),
        ("spd_ovf", {0xD4: 0xFFF0, 0xD6: 0x0020, 0xD8: 0xFFFF}),
        ("cc_bf00", {0xCC: 0xBF00}),
        ("cc_bc00", {0xCC: 0xBC00}),
        ("cc_c400", {0xCC: 0xC400}),
        ("cc_c800", {0xCC: 0xC800}),
        ("brk_0fff", {0xCC: 0xCFFF}),
        ("brk_1000", {0xCC: 0xD000}),
        ("brk_n0fff", {0xCC: 0xB001}),
        ("brk_n1000", {0xCC: 0xB000}),
        ("ca_wrap", {0xC0: 0x0100, 0xC2: 0x0500, 0xC4: 0x0100, 0xC8: 0x0010, 0xCA: 0x0000, 0xCC: 0x8000}),
        ("arr_7f_7", {0xC0: 0x017F, 0xC2: 0x0057, 0xC6: 0x0100, 0xCA: 0x0050}),
        ("arr_80_0", {0xC0: 0x0180, 0xC2: 0x0050, 0xC6: 0x0100, 0xCA: 0x0050}),
        ("arr_0_8", {0xC0: 0x0100, 0xC2: 0x0058, 0xC6: 0x0100, 0xCA: 0x0050}),
        ("c6_nz", {0xC0: 0x0500, 0xC6: 0x0200, 0xC2: 0x0300, 0xCA: 0x0100}),
    ]:
        m = dict(base); m.update(ov)
        cases.append((f"ai_{lbl}", 0x8005, list(m.items()), ai_out, 0))
    return cases


def run_python_tests() -> int:
    prog = st010_clean.build_program()
    data = st010_clean.build_data()
    sim = ST010Sim(prog, data)
    failures = 0

    def chk(name, cmd, writes, expected):
        nonlocal failures
        cyc = sim.run_cmd(cmd, writes)
        bad = []
        for addr, exp in expected.items():
            got = sim.ram[addr // 2]
            if got != u16(exp):
                bad.append((hex(addr), hex(got), hex(u16(exp))))
        if bad:
            failures += 1
            print(f"  [FAIL] {name:16s} cyc={cyc:5d} diffs={bad[:6]}")
        else:
            print(f"  [PASS] {name:16s} cyc={cyc:5d}")

    # 0x06
    for a, b in [(0,0), (100,200), (-100,200), (0x7FFF,0x7FFF), (-32768,-32768), (1234,5678)]:
        lo, hi = ref_mul(a, b)
        chk(f"mul_{a}_{b}", 0x8006, [(0, a), (2, b)], {0x10: lo, 0x12: hi})

    # 0x03
    for x, y, sc in [(100,200,0x100), (100,200,0x400), (-100,200,0x4000)]:
        lo1, hi1 = ref_mul(x, sc); lo2, hi2 = ref_mul(y, sc)
        chk(f"scl_{x}_{sc:x}", 0x8003, [(0, x), (2, y), (4, sc)], {0x10: lo1, 0x12: hi1, 0x14: lo2, 0x16: hi2})

    # 0x08
    for x, y, ang in [(10000,5000,0), (10000,5000,0x100), (10000,5000,0x2000), (1000,500,0x4000), (10000,5000,0x6000), (10000,5000,0x8000), (10000,5000,0xC000)]:
        rx, ry = ref_rotate(x, y, ang)
        chk(f"rot_{ang:04x}", 0x8008, [(0, x), (2, y), (4, ang)], {0x10: rx, 0x12: ry})

    # 0x01
    for x, y in [(0,0), (1000,0), (0,1000), (-1000,0), (0,-1000), (1000,1000), (-1000,-1000), (1000,500), (500,1000), (-500,1000), (1000,-500)]:
        chk(f"atan_{x}_{y}", 0x8001, [(0, x), (2, y)], {0x10: ref_atan2(x, y)})

    # 0x04
    for x, y in [(0,0), (10,0), (16,0), (100,0), (1000,0), (10000,0), (32767,0), (-1000,-1000), (1000,500), (1000,800),
                 (-32768,0), (0,-32768), (-32768,1000), (-32768,-32768)]:
        chk(f"hyp_{x}_{y}", 0x8004, [(0, x), (2, y)], {0x10: ref_hypot(x, y)})

    # 0x02
    chk("sort_5", 0x8002, [
        (0x24, 5), (0x40, 30), (0x42, 10), (0x44, 50), (0x46, 20), (0x48, 40),
        (0x80, 0xA0), (0x82, 0xA1), (0x84, 0xA2), (0x86, 0xA3), (0x88, 0xA4),
    ], {0x40: 50, 0x42: 40, 0x44: 30, 0x46: 20, 0x48: 10, 0x80: 0xA2, 0x82: 0xA4, 0x84: 0xA0, 0x86: 0xA3, 0x88: 0xA1})
    chk("sort_u16", 0x8002, [
        (0x24, 4), (0x40, 0xFFF6), (0x42, 10), (0x44, 0x8000), (0x46, 0x7FFF),
        (0x80, 1), (0x82, 2), (0x84, 3), (0x86, 4),
    ], {0x40: 0xFFF6, 0x42: 0x8000, 0x44: 0x7FFF, 0x46: 10, 0x80: 1, 0x82: 3, 0x84: 4, 0x86: 2})

    # 0x07
    s0 = int(7820.0 / 8.72)
    s1 = int(7820.0 / 9.72)
    c2 = ref_cos(0x20); sn2 = ref_sin(0x20)
    chk("rst_0000", 0x8007, [(0, 0x0000)], {0x002: 0, 0x004: 32767, 0x0F0: (s0 * 32767) >> 15, 0x250: 0, 0x3B0: 0, 0x510: (s0 * 32767) >> 15})
    chk("rst_2000", 0x8007, [(0, 0x2000)], {
        0x002: sn2, 0x004: c2, 0x0F0: (s0 * c2) >> 15, 0x250: (s0 * sn2) >> 15, 0x3B0: (s0 * -sn2) >> 15, 0x510: (s0 * c2) >> 15,
    })

    # 0x05 basic check (aligned + steering + braking + waypoint advance)
    base = [(0xC0, 0x0500), (0xC2, 0x0000), (0xC4, 0x0100), (0xC6, 0x0000), (0xC8, 0x0000), (0xCA, 0x0000), (0xCC, 0xC000),
            (0xD4, 0x0100), (0xD6, 0x0010), (0xD8, 0x0200), (0xDE, 0x0800), (0xE0, 0x0100)]
    chk("ai_aligned", 0x8005, base, {0x10: 0xC000, 0xCE: 0, 0xD0: 0x0500, 0xD4: 0x0110, 0xC4: 0x0900})
    chk("ai_brake", 0x8005, [(k, 0xD000 if k == 0xCC else v) for k, v in base], {0x10: 0xC000, 0xCE: 0xF000, 0xCC: 0xCD80, 0xD4: 0})
    chk("ai_arrive", 0x8005, [(0xC0, 0x017F), (0xC2, 0x0007), (0xC4, 0x0100), (0xC6, 0x0100), (0xCA, 0x0000), (0xCC, 0xC000),
                              (0xDE, 0x0200), (0xE0, 0x0050)],
        {0xC0: 0x0200, 0xC2: 0x0050, 0xDA: 0, 0xDC: 0x0008})

    total = 6 + 3 + 7 + 11 + 14 + 2 + 2 + 3
    print(f"Python ST010 sim: {total - failures}/{total} passed, max_sp={sim.max_sp}/8, failures={failures}")
    return 1 if failures else 0


def load_original_st010(path: Path) -> tuple[list[int], list[int]]:
    raw = path.read_bytes()
    prog_words, data_words = 16384, 2048
    diff = len(raw) - data_words * 2
    if diff == prog_words * 3:
        width = 3
    elif diff == prog_words * 4:
        width = 4
    else:
        raise ValueError(f"unexpected ST010 ROM size: {len(raw)}")
    prog_raw, data_raw = raw[:prog_words * width], raw[prog_words * width:]
    for be in (False, True):
        if width == 4 and not be:
            continue
        img = bytearray()
        prog_u24, data_u16 = [], []
        for i in range(2048):
            w = prog_raw[i * width:(i + 1) * width]
            b0, b1, b2 = (w[2], w[1], w[0]) if be else (w[0], w[1], w[2])
            img.extend((b0, b1, b2, 0))
            prog_u24.append(b0 | (b1 << 8) | (b2 << 16))
        for i in range(data_words):
            lo, hi = data_raw[2 * i], data_raw[2 * i + 1]
            if be:
                lo, hi = hi, lo
            img.extend((lo, hi))
            data_u16.append(lo | (hi << 8))
        if hashlib.sha256(img).hexdigest() == ST010_EXPECTED_SHA:
            return prog_u24, data_u16
    raise ValueError("ST010 ROM SHA-256 mismatch")


def write_st010_vec(path: Path, prog: list[int], data: list[int]) -> None:
    lines = []
    for i in range(2048):
        p = prog[i] & 0xFFFFFF
        lines.append(f"{i * 2:04X} {p & 0xFFFF:04X}")
        lines.append(f"{i * 2 + 1:04X} {(p >> 16) & 0xFF:04X}")
    for i in range(2048):
        lines.append(f"{4096 + i:04X} {data[i] & 0xFFFF:04X}")
    path.write_text("\n".join(lines) + "\n")


TB_ST010 = r"""
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use STD.TEXTIO.ALL;
use IEEE.STD_LOGIC_TEXTIO.ALL;

entity tb_st010 is
	generic (
		USE_USER : boolean := false;
		ROM_FILE : string := "orig.vec";
		OUT_FILE : string := "clean.out"
	);
end entity;

architecture sim of tb_st010 is
	signal clk, ce, rst_n, a0, cs_n, rd_n, wr_n : std_logic := '1';
	signal di, do_sig : std_logic_vector(7 downto 0) := (others => '0');
	signal dp_addr : std_logic_vector(11 downto 0) := (others => '0');
	signal dp_sel : std_logic := '0';
	signal use_user_rom : std_logic := '0';
	signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
	signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
	signal ld_wr : std_logic := '0';
	signal done : boolean := false;
begin
	clk <= not clk after 20 ns when not done else '0';
	dut : entity work.DSPn
	port map(
		CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
		A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
		DP_ADDR => dp_addr, DP_SEL => dp_sel, VER => "100",
		USE_USER_ROM => use_user_rom,
		ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
		SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
		SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
		SS_DI => (others => '0'), SS_DO => open
	);

	process
		file f_rom : text;
		file f_cmd : text open read_mode is "cmds_st010.vec";
		file f_out : text open write_mode is OUT_FILE;
		variable l, ol : line;
		variable a16, d16, cmd_v, cur_v : std_logic_vector(15 downto 0);
		variable n_wr, n_rd, addr_i, cyc : integer;
		procedure tick(en : std_logic) is
		begin
			ce <= en; wait until rising_edge(clk); ce <= '0'; wait until rising_edge(clk);
		end procedure;
		procedure dp_wr_b(addr : integer; v : std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '1'; a0 <= '1'; cs_n <= '1';
			dp_addr <= std_logic_vector(to_unsigned(addr, 12));
			di <= v; wr_n <= '0'; rd_n <= '1';
			tick('0'); tick('0'); wr_n <= '1'; dp_sel <= '0'; tick('0');
		end procedure;
		procedure dp_rd_b(addr : integer; variable v : out std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '1'; a0 <= '1'; cs_n <= '1';
			dp_addr <= std_logic_vector(to_unsigned(addr, 12));
			rd_n <= '0'; wr_n <= '1';
			tick('0'); tick('0'); v := do_sig; rd_n <= '1'; dp_sel <= '0'; tick('0');
		end procedure;
		procedure dp_wr_w(byte_addr : integer; v : std_logic_vector(15 downto 0)) is
		begin
			dp_wr_b(byte_addr, v(7 downto 0));
			dp_wr_b(byte_addr + 1, v(15 downto 8));
		end procedure;
		procedure dp_rd_w(byte_addr : integer; variable v : out std_logic_vector(15 downto 0)) is
			variable lo, hi : std_logic_vector(7 downto 0);
		begin
			dp_rd_b(byte_addr, lo);
			dp_rd_b(byte_addr + 1, hi);
			v := hi & lo;
		end procedure;
		procedure dr_rd(variable v : out std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '0'; cs_n <= '0'; a0 <= '0';
			rd_n <= '0'; wr_n <= '1'; tick('0'); tick('0'); tick('0');
			v := do_sig; rd_n <= '1';
			tick('0'); tick('0'); tick('0'); cs_n <= '1';
		end procedure;
		procedure dr_wr(v : std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '0'; cs_n <= '0'; a0 <= '0'; di <= v;
			wr_n <= '0'; rd_n <= '1'; tick('0'); tick('0'); tick('0');
			wr_n <= '1';
			tick('0'); tick('0'); tick('0'); cs_n <= '1';
		end procedure;
		variable hi_b : std_logic_vector(7 downto 0);
	begin
		rst_n <= '0'; ce <= '0';
		if USE_USER then use_user_rom <= '1'; else use_user_rom <= '0'; end if;
		wait until rising_edge(clk);
		if USE_USER then
			file_open(f_rom, ROM_FILE, read_mode);
			while not endfile(f_rom) loop
				readline(f_rom, l);
				hread(l, a16); hread(l, d16);
				ld_addr <= a16(12 downto 0); ld_data <= d16; ld_wr <= '1';
				wait until rising_edge(clk);
			end loop;
			ld_wr <= '0'; file_close(f_rom);
		end if;
		for i in 0 to 2047 loop dp_wr_w(i * 2, x"0000"); end loop;
		rst_n <= '1';
		for i in 1 to 200 loop tick('1'); end loop;
		-- Match F1 ROC II reset handshake (0x000039): SEP #$20; LDA $60:0000; STA $60:0000
		dr_rd(hi_b);
		dr_wr(x"00");
		for i in 1 to 50 loop tick('1'); end loop;

		while not endfile(f_cmd) loop
			readline(f_cmd, l);
			hread(l, cmd_v);
			read(l, n_wr);
			read(l, n_rd);
			-- Clear SNES-visible shared RAM window ($68:0000..$68:07FF, 1024 words)
			for i in 0 to 1023 loop dp_wr_w(i * 2, x"0000"); end loop;
			for i in 1 to n_wr loop
				hread(l, a16); hread(l, d16);
				addr_i := to_integer(unsigned(a16));
				dp_wr_w(addr_i, d16);
			end loop;
			dp_wr_w(16#20#, cmd_v);
			cyc := 0;
			loop
				tick('1'); cyc := cyc + 1;
				dp_rd_b(16#21#, hi_b);
				exit when hi_b(7) = '0' or cyc >= 50000;
			end loop;
			assert hi_b(7) = '0' report "ST010 timeout cmd=" & to_hstring(cmd_v) severity failure;
			write(ol, cyc);
			for i in 1 to n_rd loop
				hread(l, a16);
				dp_rd_w(to_integer(unsigned(a16)), cur_v);
				write(ol, string'(" "));
				hwrite(ol, cur_v);
			end loop;
			writeline(f_out, ol);
		end loop;
		done <= true;
		wait;
	end process;
end architecture;
"""


TB_SWITCH_ST010 = r"""
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use STD.TEXTIO.ALL;
use IEEE.STD_LOGIC_TEXTIO.ALL;

entity tb_switch_st010 is
	generic ( ROM_FILE : string := "user.vec" );
end entity;

architecture sim of tb_switch_st010 is
	signal clk, ce, rst_n, a0, cs_n, rd_n, wr_n : std_logic := '1';
	signal di, do_sig : std_logic_vector(7 downto 0) := (others => '0');
	signal dp_addr : std_logic_vector(11 downto 0) := (others => '0');
	signal dp_sel, use_user_rom, ld_wr : std_logic := '0';
	signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
	signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
	signal done : boolean := false;
begin
	clk <= not clk after 20 ns when not done else '0';
	dut : entity work.DSPn
	port map(
		CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
		A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
		DP_ADDR => dp_addr, DP_SEL => dp_sel, VER => "100",
		USE_USER_ROM => use_user_rom,
		ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
		SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
		SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
		SS_DI => (others => '0'), SS_DO => open
	);
	process
		file f_rom : text;
		variable l : line;
		variable a16, d16, res : std_logic_vector(15 downto 0);
		variable hi_b : std_logic_vector(7 downto 0);
		procedure tick(en : std_logic) is
		begin
			ce <= en; wait until rising_edge(clk); ce <= '0'; wait until rising_edge(clk);
		end procedure;
		procedure dp_wr_b(addr : integer; v : std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '1'; a0 <= '1'; cs_n <= '1';
			dp_addr <= std_logic_vector(to_unsigned(addr, 12));
			di <= v; wr_n <= '0'; rd_n <= '1';
			tick('0'); tick('0'); wr_n <= '1'; dp_sel <= '0'; tick('0');
		end procedure;
		procedure dp_rd_b(addr : integer; variable v : out std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '1'; a0 <= '1'; cs_n <= '1';
			dp_addr <= std_logic_vector(to_unsigned(addr, 12));
			rd_n <= '0'; wr_n <= '1';
			tick('0'); tick('0'); v := do_sig; rd_n <= '1'; dp_sel <= '0'; tick('0');
		end procedure;
		procedure dp_wr_w(addr : integer; v : std_logic_vector(15 downto 0)) is
		begin
			dp_wr_b(addr, v(7 downto 0)); dp_wr_b(addr + 1, v(15 downto 8));
		end procedure;
		procedure dp_rd_w(addr : integer; variable v : out std_logic_vector(15 downto 0)) is
			variable lo, hi : std_logic_vector(7 downto 0);
		begin
			dp_rd_b(addr, lo); dp_rd_b(addr + 1, hi); v := hi & lo;
		end procedure;
		procedure dr_rd(variable v : out std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '0'; cs_n <= '0'; a0 <= '0';
			rd_n <= '0'; wr_n <= '1'; tick('0'); tick('0'); tick('0');
			v := do_sig; rd_n <= '1';
			tick('0'); tick('0'); tick('0'); cs_n <= '1';
		end procedure;
		procedure dr_wr(v : std_logic_vector(7 downto 0)) is
		begin
			dp_sel <= '0'; cs_n <= '0'; a0 <= '0'; di <= v;
			wr_n <= '0'; rd_n <= '1'; tick('0'); tick('0'); tick('0');
			wr_n <= '1';
			tick('0'); tick('0'); tick('0'); cs_n <= '1';
		end procedure;
		procedure check_mul is
			variable k : integer := 0;
		begin
			dp_wr_w(0, x"0064"); dp_wr_w(2, x"00C8"); dp_wr_w(16#20#, x"8006");
			loop tick('1'); k := k + 1; dp_rd_b(16#21#, hi_b); exit when hi_b(7) = '0' or k > 5000; end loop;
			dp_rd_w(16#10#, res);
			assert res = x"9C40" report "ST010 mul mismatch: " & to_hstring(res) severity failure;
		end procedure;
	begin
		rst_n <= '0'; use_user_rom <= '0'; wait until rising_edge(clk);
		dp_wr_w(16#20#, x"0000");
		rst_n <= '1'; for i in 1 to 200 loop tick('1'); end loop;
		dr_rd(hi_b); dr_wr(x"00"); for i in 1 to 50 loop tick('1'); end loop;
		check_mul;
		report "SWITCH_ST010_PASS phase1 builtin";

		rst_n <= '0'; use_user_rom <= '1'; wait until rising_edge(clk);
		file_open(f_rom, ROM_FILE, read_mode);
		while not endfile(f_rom) loop
			readline(f_rom, l); hread(l, a16); hread(l, d16);
			ld_addr <= a16(12 downto 0); ld_data <= d16; ld_wr <= '1'; wait until rising_edge(clk);
		end loop;
		ld_wr <= '0'; file_close(f_rom);
		dp_wr_w(16#20#, x"0000");
		rst_n <= '1'; for i in 1 to 200 loop tick('1'); end loop;
		dr_rd(hi_b); dr_wr(x"00"); for i in 1 to 50 loop tick('1'); end loop;
		check_mul;
		report "SWITCH_ST010_PASS phase2 user";

		rst_n <= '0'; use_user_rom <= '0'; wait until rising_edge(clk);
		dp_wr_w(16#20#, x"0000");
		rst_n <= '1'; for i in 1 to 200 loop tick('1'); end loop;
		dr_rd(hi_b); dr_wr(x"00"); for i in 1 to 50 loop tick('1'); end loop;
		check_mul;
		report "SWITCH_ST010_PASS phase3 restored builtin";
		done <= true; wait;
	end process;
end architecture;
"""


def run_ghdl(original_path: Path | None) -> int:
    prog_clean = st010_clean.build_program()
    data_clean = st010_clean.build_data()
    suite = build_suite()
    with tempfile.TemporaryDirectory(prefix="st010_ghdl_") as tmpdir:
        tmp = Path(tmpdir)
        (tmp / "sim_ram.vhd").write_text(test_dsp1.SIM_RAM_VHD)
        (tmp / "DSPn.vhd").write_bytes((ROOT / "rtl/chip/DSP/DSPn.vhd").read_bytes())
        mif_dir = tmp / "rtl/chip/DSP"
        mif_dir.mkdir(parents=True, exist_ok=True)
        for fn in ["dsp1_clean_p.mif", "dsp1_clean_d.mif", "dsp2_clean_p.mif", "dsp2_clean_d.mif",
                   "dsp4_clean_p.mif", "dsp4_clean_d.mif", "st010_clean_p.mif", "st010_clean_d.mif"]:
            (mif_dir / fn).write_bytes((ROOT / "rtl/chip/DSP" / fn).read_bytes())
        (tmp / "tb_st010.vhd").write_text(TB_ST010)
        (tmp / "tb_switch_st010.vhd").write_text(TB_SWITCH_ST010)

        cmd_lines = []
        for _, cmd, writes, addrs, _ in suite:
            parts = [f"{cmd:04X}", str(len(writes)), str(len(addrs))]
            parts += [f"{a:04X} {u16(v):04X}" for a, v in writes]
            parts += [f"{a:04X}" for a in addrs]
            cmd_lines.append(" ".join(parts))
        (tmp / "cmds_st010.vec").write_text("\n".join(cmd_lines) + "\n")

        user_vec = tmp / "user.vec"
        if original_path is not None:
            prog_o, data_o = load_original_st010(original_path)
            write_st010_vec(user_vec, prog_o, data_o)
        else:
            write_st010_vec(user_vec, prog_clean, data_clean)

        def run_ghdl_cmd(inner: str):
            subprocess.run(
                ["nice", "-n", "19", "docker", "run", "--rm", "--cpus=1", "--memory=1g",
                 "-v", f"{tmp}:/work", "-w", "/work", GHDL_IMAGE, "bash", "-lc", inner],
                check=True,
            )

        print("Analyzing DSPn.vhd with built-in DSP-1B/DSP-2/ST010 MIFs in GHDL...")
        run_ghdl_cmd("ghdl -a --std=08 sim_ram.vhd DSPn.vhd tb_st010.vhd tb_switch_st010.vhd")

        print("Running built-in clean ST010 (VER='100', USE_USER_ROM='0') in GHDL...")
        run_ghdl_cmd("ghdl -r --std=08 tb_st010 -gUSE_USER=false -gOUT_FILE=clean.out --stop-time=300ms")
        clean_rows = (tmp / "clean.out").read_text().splitlines()

        hyp_expected = {
            "hyp_min_0": ref_hypot(-32768, 0),
            "hyp_0_min": ref_hypot(0, -32768),
            "hyp_min_1k": ref_hypot(-32768, 1000),
            "hyp_min_min": ref_hypot(-32768, -32768),
        }
        for (name, _, _, _, _), cr in zip(suite, clean_rows):
            if name in hyp_expected:
                got = int(cr.split()[1], 16)
                exp = hyp_expected[name]
                if got != exp:
                    print(f"  [FAIL ] GHDL {name}: got={hex(got)} exp={hex(exp)}")
                    return 1

        if original_path is None:
            print("Running USE_USER_ROM 0 -> 1 -> 0 switch test (VER='100')...")
            run_ghdl_cmd("ghdl -r --std=08 tb_switch_st010 -gROM_FILE=user.vec --stop-time=100ms")
            print(f"GHDL clean ST010 summary: {len(clean_rows)}/{len(suite)} cases completed (incl. 4 -32768 hypot checks).")
            return 0 if len(clean_rows) == len(suite) else 1

        print("Running original ST010 (VER='100', USE_USER_ROM='1') in GHDL (black-box)...")
        run_ghdl_cmd("ghdl -r --std=08 tb_st010 -gUSE_USER=true -gROM_FILE=user.vec -gOUT_FILE=orig.out --stop-time=300ms")
        orig_rows = (tmp / "orig.out").read_text().splitlines()

        failures = 0
        # Real st010.rom passes abs(-32768)=0x8000 directly into the signed
        # multiplier K register, yielding negated/wrapped lengths on -32768
        # inputs (e.g. (-32768,0)->0x8510, (-32768,-32768)->0x5224). Keep our
        # clean program mathematically exact (verified in Python + --ghdl) and
        # skip those 4 real-chip-quirk cases only during --original diffing.
        orig_skip = {"hyp_min_0", "hyp_0_min", "hyp_min_1k", "hyp_min_min"}
        compared = 0
        for (name, _, _, addrs, tol), cr, orow in zip(suite, clean_rows, orig_rows):
            cp = cr.split(); op = orow.split()
            cc, oc = int(cp[0]), int(op[0])
            cv = [int(x, 16) for x in cp[1:]]
            ov = [int(x, 16) for x in op[1:]]
            if name in orig_skip:
                print(f"  [SKIP ] {name:14s} clean={hex(cv[0])} orig={hex(ov[0])} (real ST010 signed-K quirk)")
                continue
            compared += 1
            diffs = [(hex(a), hex(g), hex(e), s16(g - e)) for a, g, e in zip(addrs, cv, ov) if abs(s16(g - e)) > tol]
            max_d = max((abs(s16(g - e)) for g, e in zip(cv, ov)), default=0)
            if diffs:
                failures += 1
                print(f"  [FAIL ] {name:14s} cyc={cc:5d}/{oc:5d} max_d={max_d} first={diffs[:4]}")
            else:
                tag = "EXACT" if max_d == 0 else f"TOL<={max_d}"
                print(f"  [{tag:5s}] {name:14s} cyc={cc:5d}/{oc:5d} words={len(addrs)}")
        print(f"Black-box ST010 comparison: {compared - failures}/{compared} passed ({len(orig_skip)} real-chip -32768 quirks skipped), {failures} failures")
        return 1 if failures else 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ghdl", action="store_true")
    ap.add_argument("--original", type=Path, default=None)
    args = ap.parse_args()
    if args.original is not None:
        return run_ghdl(args.original)
    if args.ghdl:
        return run_ghdl(None)
    return run_python_tests()


if __name__ == "__main__":
    raise SystemExit(main())
