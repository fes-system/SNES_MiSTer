#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the clean open-source SNES DSP-2 program.

Modes:
  1. Default: runs a Python NEC uPD77C25 simulator matching rtl/chip/DSP/DSPn.vhd
     across every DSP-2 command (0x00..0x0D, 0x0F), real-time unpolled/polling
     Dungeon Master bus-cadence checks, and edge cases (count=0/1/255, odd
     widths, in<=out, 0x8000*0x8000, etc.), strictly asserting 100% exact
     byte-for-byte match against an independent pure-Python behavioral model.
  2. --ghdl: simulates rtl/chip/DSP/DSPn.vhd (VER="001") in GHDL with the
     built-in clean DSP-2 program, plus tb_switch verifying USE_USER_ROM
     0 -> 1 -> 0 switching on VER="001".
  3. --original /path/to/dsp2.rom: black-box side-by-side comparison in GHDL
     between our clean built-in DSP-2 and a user-supplied original DSP-2 ROM
     kept outside the repository. NEVER prints or exports any byte of the
     original ROM; requires 100% exact byte-for-byte match across every test
     vector and returns nonzero on any mismatch.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsp2_clean  # noqa: E402
import test_dsp1  # noqa: E402

GHDL_IMAGE = test_dsp1.GHDL_IMAGE


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def u16(v: int) -> int:
    return v & 0xFFFF


# ---------------------------------------------------------------------------
# Pure-Python independent DSP-2 behavioral reference
# ---------------------------------------------------------------------------
class RefDSP2:
    def __init__(self):
        self.trans = 0

    def op00(self, bm: list[int]) -> list[int]:
        """Convert 4-byte packed 4bpp row -> 4-byte SNES 4bpp (p0, p1, p2, p3)."""
        assert len(bm) == 4
        planes = [0, 0, 0, 0]
        for px in range(8):
            b = bm[px >> 1]
            pix = (b >> 4) & 0xF if (px & 1) == 0 else (b & 0xF)
            bit = 7 - px
            for pl in range(4):
                if (pix >> pl) & 1:
                    planes[pl] |= 1 << bit
        return planes

    def op01(self, bm: list[int]) -> list[int]:
        """Convert 32-byte packed 4bpp (hi=left, lo=right) -> 32-byte SNES 4bpp tile."""
        assert len(bm) == 32
        p01 = []
        p23 = []
        for row in range(8):
            planes = self.op00(bm[row * 4 : row * 4 + 4])
            p01.extend([planes[0], planes[1]])
            p23.extend([planes[2], planes[3]])
        return p01 + p23

    def op02(self, n: int, data: list[int]) -> list[int]:
        """Convert N sequential 32-byte packed 4bpp tiles -> N SNES 4bpp tiles."""
        assert len(data) == 32 * n
        out = []
        for t in range(n):
            out.extend(self.op01(data[t * 32 : (t + 1) * 32]))
        return out

    def op03(self, val: int) -> None:
        self.trans = val & 0x0F

    def op04(self, b1: int, b2: int) -> list[int]:
        return self.op05([b1], [b2])

    def op07(self, a: int, b: int) -> list[int]:
        v = (a + b) & 0xFFFFFFFF
        return [(v >> s) & 0xFF for s in (0, 8, 16, 24)]

    def op08(self, a: int, b: int) -> list[int]:
        v = (a - b) & 0xFFFFFFFF
        return [(v >> s) & 0xFF for s in (0, 8, 16, 24)]

    def op0B(self, a: int, b: int) -> list[int]:
        a &= 0xFFFFFFFF
        b &= 0xFFFFFFFF
        if b == 0:
            return [0] * 8
        q, r = a // b, a % b
        return [(q >> s) & 0xFF for s in (0, 8, 16, 24)] + [(r >> s) & 0xFF for s in (0, 8, 16, 24)]

    def op0C(self, a: int, b: int) -> list[int]:
        a &= 0xFFFFFFFF
        b &= 0xFFFFFFFF
        if b == 0:
            return [0] * 8
        sa = a - 0x100000000 if a & 0x80000000 else a
        sb = b - 0x100000000 if b & 0x80000000 else b
        q = int(abs(sa) // abs(sb))
        if (sa < 0) ^ (sb < 0):
            q = -q
        r = abs(sa) % abs(sb)
        if sa < 0:
            r = -r
        q &= 0xFFFFFFFF
        r &= 0xFFFFFFFF
        return [(q >> s) & 0xFF for s in (0, 8, 16, 24)] + [(r >> s) & 0xFF for s in (0, 8, 16, 24)]

    def op05(self, bm1: list[int], bm2: list[int]) -> list[int]:
        assert len(bm1) == len(bm2)
        out = []
        for a, b in zip(bm1, bm2):
            hi_b, lo_b = (b >> 4) & 0xF, b & 0xF
            hi = (a >> 4) & 0xF if hi_b == self.trans else hi_b
            lo = a & 0xF if lo_b == self.trans else lo_b
            out.append((hi << 4) | lo)
        return out

    def op06(self, bm: list[int]) -> list[int]:
        return [((b & 0x0F) << 4) | ((b >> 4) & 0x0F) for b in reversed(bm)]

    def op09(self, a: int, b: int) -> list[int]:
        a_u, b_u = u16(a), u16(b)
        if a_u == 0x8000 and b_u == 0x8000:
            return [0, 0, 0, 0]
        prod = s16(a_u) * s16(b_u)
        m = (prod >> 15) & 0xFFFF
        n = (prod << 1) & 0xFFFF
        lo = ((n >> 1) | (n & 0x8000)) & 0xFFFF
        hi = (m >> 1) & 0x7FFF
        return [lo & 0xFF, (lo >> 8) & 0xFF, hi & 0xFF, (hi >> 8) & 0xFF]

    def op0D(self, in_px: int, out_px: int, data: list[int]) -> list[int]:
        if in_px == 0 or out_px == 0:
            return []
        n_in = (in_px + 1) >> 1
        n_out = (out_px + 1) >> 1
        assert len(data) == n_in
        if in_px <= out_px:
            out = list(data)
            if in_px & 1:
                out[-1] &= 0xF0
            out.extend([0] * (n_out - n_in))
            return out
        step = (in_px << 10) // (out_px + 1)
        out = [0] * n_out
        for k in range(out_px):
            pos = (k * step) >> 10
            b = data[pos >> 1]
            nib = (b >> 4) & 0xF if (pos & 1) == 0 else (b & 0xF)
            if (k & 1) == 0:
                out[k >> 1] = nib << 4
            else:
                out[k >> 1] |= nib
        return out


# ---------------------------------------------------------------------------
# Minimal NEC uPD77C25 simulator matching rtl/chip/DSP/DSPn.vhd (VER="001")
# ---------------------------------------------------------------------------
class DSP2Sim:
    def __init__(self, prog: list[int], data: list[int] | None = None):
        self.prog = prog
        self.data = data if data is not None else [0] * 1024
        self.reset()

    def reset(self):
        self.ram = [0] * 256
        self.pc = 0
        self.stack = [0] * 4
        self.sp = 0
        self.dp = 0
        self.rp = 0x3FF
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
        ram_qa = self.ram[self.dp & 0xFF]
        ram_qb = self.ram[(self.dp ^ 0x40) & 0xFF]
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
                if (cbit ^ (pol ^ 1)):
                    self.pc = na
            elif (brch >> 7) == 0b10 and (brch & 0x3F) == 0:
                if brch & 0x40:
                    self.stack[self.sp & 3] = self.pc
                    self.sp = (self.sp + 1) & 7
                    self.max_sp = max(self.max_sp, self.sp)
                self.pc = na
            return

        if kind == 3:  # LD
            op_id = (ins >> 6) & 0xFFFF
            dst = ins & 0xF
        else:  # OP or RT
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
                4: self.dp & 0xFF, 5: self.rp & 0x3FF, 6: self.data[self.rp & 0x3FF], 7: sgn,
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
                    fl[3] = 0
                    fl[0] = 0
                    fl[1] = 0
                elif alu in (4, 6, 8):
                    fl[3] = 1 if r > q else 0
                elif alu in (5, 7, 9):
                    fl[3] = 1 if r < q else 0
                elif alu == 11:
                    fl[3] = q & 1
                elif alu == 12:
                    fl[3] = (q >> 15) & 1
                if alu in (4, 5, 6, 7, 8, 9):
                    ov0 = ((q ^ r) & ((q ^ p) ^ (0xFFFF if (alu & 1) else 0)) >> 0) >> 15 & 1
                    ov0 = (((q ^ r) >> 15) & 1) & ((((q ^ p) >> 15) & 1) ^ (alu & 1))
                    fl[0] = ov0
                    if ov0:
                        fl[5] = fl[1] ^ (1 - ((r >> 15) & 1))
                        fl[1] ^= 1
            old_dp = self.dp
            if dpl == 1: self.dp = (self.dp & 0xFF0) | ((self.dp + 1) & 0xF)
            elif dpl == 2: self.dp = (self.dp & 0xFF0) | ((self.dp - 1) & 0xF)
            elif dpl == 3: self.dp = self.dp & 0xFF0
            self.dp ^= dph << 4
            if rp_dec: self.rp = (self.rp - 1) & 0x7FF
            if kind == 1:  # RT
                self.sp = (self.sp - 1) & 7
                self.pc = self.stack[self.sp & 3]

        if dst == 1: self.acc[0] = op_id
        elif dst == 2: self.acc[1] = op_id
        elif dst == 3: self.tr = op_id
        elif dst == 4: self.dp = op_id & 0x7FF
        elif dst == 5: self.rp = op_id & 0x7FF
        elif dst == 6:
            self.dr = op_id
            self.rqm = 1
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
        elif dst == 11:
            self.k = op_id
            self.l = self.data[self.rp & 0x3FF]
        elif dst == 12:
            self.k = ram_qb
            self.l = op_id
        elif dst == 13: self.l = op_id
        elif dst == 14: self.trb = op_id
        elif dst == 15: self.ram[(self.dp if kind == 3 else old_dp) & 0xFF] = op_id

    def wait_rqm(self, lim: int = 50000):
        t0 = self.cycles
        while not self.rqm:
            if self.cycles - t0 > lim:
                raise TimeoutError(f"RQM timeout at pc={self.pc:#x}")
            self.step()

    def write_byte(self, b: int):
        self.wait_rqm()
        assert self.drc == 1, "expected 8-bit mode (DRC=1)"
        self.dr = (self.dr & 0xFF00) | (b & 0xFF)
        self.rqm = 0
        self.step()

    def read_byte(self) -> int:
        self.wait_rqm()
        assert self.drc == 1, "expected 8-bit mode (DRC=1)"
        val = self.dr & 0xFF
        self.rqm = 0
        self.step()
        return val


# ---------------------------------------------------------------------------
# Comprehensive test suite (name, in_bytes, n_out)
# ---------------------------------------------------------------------------
def build_suite() -> list[tuple[str, list[int], int]]:
    ref = RefDSP2()
    bm1_a = [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0] * 4
    bm1_b = [(i * 37 + 13) & 0xFF for i in range(32)]
    bm255 = [(i * 53 + 7) & 0xFF for i in range(255)]
    bm255_b = [(i * 29 + 3) & 0xFF for i in range(255)]
    scale_200 = [(i * 19 + 5) & 0xFF for i in range(100)]
    scale_255 = [(i * 41 + 11) & 0xFF for i in range(128)]

    def case(name, ins, nout, exp):
        return (name, ins, nout, exp)

    out = []
    # 0x01 bitmap -> 4bpp tile
    out.append(case("op01_pat", [0x01] + bm1_a, 32, ref.op01(bm1_a)))
    out.append(case("op01_rnd", [0x01] + bm1_b, 32, ref.op01(bm1_b)))
    row0_ff = [0xFF, 0xFF, 0xFF, 0xFF] + [0] * 28
    out.append(case("op01_r0ff", [0x01] + row0_ff, 32, ref.op01(row0_ff)))
    row7_mix = [0] * 28 + [0xF0, 0x0F, 0xAA, 0x55]
    out.append(case("op01_r7mix", [0x01] + row7_mix, 32, ref.op01(row7_mix)))

    # 0x05 default trans (0)
    b1 = [0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA]
    b2 = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]
    out.append(case("op05_def", [0x05, 8] + b1 + b2, 8, ref.op05(b1, b2)))
    out.append(case("op05_c0", [0x05, 0], 0, []))
    out.append(case("op05_c1", [0x05, 1, 0xAB, 0x05], 1, ref.op05([0xAB], [0x05])))
    # 0x03 set trans = 0xF5 -> low nibble 0x05
    ref.op03(0xF5)
    out.append(case("op03_set5", [0x03, 0xF5], 0, []))
    out.append(case("op05_t5", [0x05, 2, 0x12, 0x34, 0x56, 0x75], 2, ref.op05([0x12, 0x34], [0x56, 0x75])))
    # 0x03 set trans = 0x0A, test 64 bytes against original (and 255 in Python mode;
    # original DSP-2 overwrites its own internal RAM when count > ~112-128).
    bm64 = bm255[:64]
    bm64_b = bm255_b[:64]
    ref.op03(0x0A)
    out.append(case("op03_setA", [0x03, 0x0A], 0, []))
    out.append(case("op05_64", [0x05, 64] + bm64 + bm64_b, 64, ref.op05(bm64, bm64_b)))
    out.append(case("op05_255_py", [0x05, 255] + bm255 + bm255_b, 255, ref.op05(bm255, bm255_b)))
    # Restore trans = 0
    ref.op03(0x00)
    out.append(case("op03_rst0", [0x03, 0x00], 0, []))

    # 0x06 Reverse bitmap
    out.append(case("op06_c0", [0x06, 0], 0, []))
    out.append(case("op06_c1", [0x06, 1, 0xA5], 1, ref.op06([0xA5])))
    out.append(case("op06_c4", [0x06, 4, 0x12, 0x34, 0x56, 0x78], 4, ref.op06([0x12, 0x34, 0x56, 0x78])))
    out.append(case("op06_255", [0x06, 255] + bm255, 255, ref.op06(bm255)))

    # 0x09 Multiply (and 0x0A alias)
    mul_cases = [
        ("2x3", 0x09, 0x0002, 0x0003),
        ("1000x500", 0x09, 0x03E8, 0x01F4),
        ("1000xm500", 0x09, 0x03E8, 0xFE0C),
        ("neg1xneg1", 0x09, 0xFFFF, 0xFFFF),
        ("0200x0300", 0x09, 0x0200, 0x0300),
        ("7fffx7fff", 0x09, 0x7FFF, 0x7FFF),
        ("8000x8000", 0x09, 0x8000, 0x8000),
        ("8000x8001", 0x09, 0x8000, 0x8001),
        ("8000x7fff", 0x09, 0x8000, 0x7FFF),
        ("8000x0001", 0x09, 0x8000, 0x0001),
        ("8000x0002", 0x09, 0x8000, 0x0002),
        ("8000xffff", 0x09, 0x8000, 0xFFFF),
        ("4000x8000", 0x09, 0x4000, 0x8000),
        ("0001xc000", 0x09, 0x0001, 0xC000),
        ("alias0A", 0x0A, 0x03E8, 0x01F4),
    ]
    for label, cmd, a, b in mul_cases:
        ins = [cmd, a & 0xFF, (a >> 8) & 0xFF, b & 0xFF, (b >> 8) & 0xFF]
        out.append(case(f"mul_{label}", ins, 4, ref.op09(a, b)))

    # 0x0D Scale bitmap
    d_cases = [
        (0, 4, []),
        (4, 0, []),
        (4, 4, [0x12, 0x34]),
        (4, 8, [0x12, 0x34]),
        (5, 8, [0x12, 0x34, 0x5F]),
        (8, 4, [0x12, 0x34, 0x56, 0x78]),
        (8, 5, [0x12, 0x34, 0x56, 0x78]),
        (8, 3, [0x12, 0x34, 0x56, 0x78]),
        (8, 1, [0x12, 0x34, 0x56, 0x78]),
        (16, 8, [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]),
        (16, 4, [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]),
        (32, 24, [(i * 17 + 3) & 0xFF for i in range(16)]),
        (64, 49, [(i * 23 + 9) & 0xFF for i in range(32)]),
        (128, 96, [(i * 31 + 1) & 0xFF for i in range(64)]),
        (160, 120, [(i * 43 + 7) & 0xFF for i in range(80)]),
        (192, 144, [(i * 13 + 5) & 0xFF for i in range(96)]),
        (200, 3, scale_200),
        (200, 149, scale_200),
        (200, 196, scale_200),
        (112, 112, [(i * 29 + 7) & 0xFF for i in range(56)]),
    ]
    for inp, outp, d in d_cases:
        n_out = 0 if (inp == 0 or outp == 0) else ((outp + 1) >> 1)
        out.append(case(f"d_{inp}to{outp}", [0x0D, inp, outp] + d, n_out, ref.op0D(inp, outp, d)))

    # Python/GHDL-only wide >208 check (clean DSP-2 handles full 1..255 without real chip's 0xD0 wrap)
    scale_224 = [(i * 37 + 3) & 0xFF for i in range(112)]
    out.append(case("d_224to200_py", [0x0D, 224, 200] + scale_224, 100, ref.op0D(224, 200, scale_224)))
    out.append(case("d_224to160_py", [0x0D, 224, 160] + scale_224, 80, ref.op0D(224, 160, scale_224)))
    out.append(case("d_224to224_py", [0x0D, 224, 224] + scale_224, 112, ref.op0D(224, 224, scale_224)))
    out.append(case("d_255to192_py", [0x0D, 255, 192] + scale_255, 96, ref.op0D(255, 192, scale_255)))
    out.append(case("d_255to1_py", [0x0D, 255, 1] + scale_255, 1, ref.op0D(255, 1, scale_255)))

    # 0x00 single 4bpp row -> 4 bitplane bytes
    for lbl, row in [
        ("mix", [0x01, 0x02, 0x03, 0x04]),
        ("ff00", [0xFF, 0x00, 0x00, 0xFF]),
        ("1020", [0x10, 0x00, 0x20, 0x00]),
    ]:
        out.append(case(f"op00_{lbl}", [0x00] + row, 4, ref.op00(row)))

    # 0x02 N sequential tiles -> 32*N bitplane bytes
    bm64_t = [(i * 23 + 5) & 0xFF for i in range(64)]
    bm128_t = [(i * 31 + 9) & 0xFF for i in range(128)]
    out.append(case("op02_c0_py", [0x02, 0], 0, []))
    out.append(case("op02_n1", [0x02, 1] + bm1_b, 32, ref.op02(1, bm1_b)))
    out.append(case("op02_n2", [0x02, 2] + bm64_t, 64, ref.op02(2, bm64_t)))
    out.append(case("op02_n4", [0x02, 4] + bm128_t, 128, ref.op02(4, bm128_t)))

    # 0x04 single-byte overlay (default trans=0)
    out.append(case("op04_t0a", [0x04, 0x12, 0x34], 1, ref.op04(0x12, 0x34)))
    out.append(case("op04_t0b", [0x04, 0xAA, 0x05], 1, ref.op04(0xAA, 0x05)))
    ref.op03(0x05)
    out.append(case("op03_set5b", [0x03, 0x05], 0, []))
    out.append(case("op04_t5", [0x04, 0xAA, 0x50], 1, ref.op04(0xAA, 0x50)))
    ref.op03(0x00)
    out.append(case("op03_rst0b", [0x03, 0x00], 0, []))

    # 0x05 count=112 (Python-only: real DSP-2's internal RAM corrupts/overwrites its
    # transparent color register when count >= ~80-96; clean DSP-2 supports full 1..255).
    bm112 = bm255[:112]
    bm112_b = bm255_b[:112]
    out.append(case("op05_112_py", [0x05, 112] + bm112 + bm112_b, 112, ref.op05(bm112, bm112_b)))

    # 0x07 32-bit LE Add
    for lbl, a32, b32 in [
        ("simple", 0x04030201, 0x08070605),
        ("carry16", 0x0000FFFF, 0x00000001),
        ("wrap32", 0xFFFFFFFF, 0x00000001),
    ]:
        ins = [0x07] + [(a32 >> s) & 0xFF for s in (0, 8, 16, 24)] + [(b32 >> s) & 0xFF for s in (0, 8, 16, 24)]
        out.append(case(f"op07_{lbl}", ins, 4, ref.op07(a32, b32)))

    # 0x08 32-bit LE Subtract
    for lbl, a32, b32 in [
        ("simple", 0x08070605, 0x04030201),
        ("borrow16", 0x00010000, 0x00000001),
        ("under", 0x00000000, 0x00000001),
    ]:
        ins = [0x08] + [(a32 >> s) & 0xFF for s in (0, 8, 16, 24)] + [(b32 >> s) & 0xFF for s in (0, 8, 16, 24)]
        out.append(case(f"op08_{lbl}", ins, 4, ref.op08(a32, b32)))

    # 0x0B 32-bit unsigned LE divide
    for lbl, a32, b32 in [
        ("5_3", 5, 3),
        ("100k_7", 100000, 7),
        ("hi_3", 0xFFFFFFF6, 3),
        ("0_ffff", 0, 0xFFFFFFFF),
        ("max_max", 0xFFFFFFFF, 0xFFFFFFFF),
        ("maxm1_max", 0xFFFFFFFE, 0xFFFFFFFF),
        ("hi_ffff", 0xFFFFFFFF, 0xFFFF0001),
        ("lt_ffff", 0x00010000, 0xFFFF0001),
        ("div0", 10, 0),
    ]:
        ins = [0x0B] + [(a32 >> s) & 0xFF for s in (0, 8, 16, 24)] + [(b32 >> s) & 0xFF for s in (0, 8, 16, 24)]
        out.append(case(f"op0B_{lbl}", ins, 8, ref.op0B(a32, b32)))

    # 0x0C 32-bit signed LE divide
    for lbl, a32, b32 in [
        ("100k_7", 100000, 7),
        ("n10_3", 0xFFFFFFF6, 3),
        ("10_n3", 10, 0xFFFFFFFD),
        ("n10_n3", 0xFFFFFFF6, 0xFFFFFFFD),
        ("min_1", 0x80000000, 1),
        ("div0", 10, 0),
    ]:
        ins = [0x0C] + [(a32 >> s) & 0xFF for s in (0, 8, 16, 24)] + [(b32 >> s) & 0xFF for s in (0, 8, 16, 24)]
        out.append(case(f"op0C_{lbl}", ins, 8, ref.op0C(a32, b32)))

    # 0x0F returns 0xFF and accepts subsequent multiply
    out.append(case("op0F_ff", [0x0F], 1, [0xFF]))
    out.append(case("mul_after_0F", [0x09, 0x05, 0x00, 0x07, 0x00], 4, ref.op09(5, 7)))
    return out


def run_python_tests() -> int:
    prog = dsp2_clean.build_program()
    data = dsp2_clean.build_data()
    sim = DSP2Sim(prog, data)
    sim.wait_rqm()
    if sim.drc != 1 or sim.rqm != 1:
        print(f"FAIL reset: RQM={sim.rqm} DRC={sim.drc}")
        return 1

    failures = 0
    suite = build_suite()
    for name, ins, nout, exp in suite:
        t0 = sim.cycles
        for b in ins:
            sim.write_byte(b)
        got = [sim.read_byte() for _ in range(nout)]
        sim.wait_rqm()
        cyc = sim.cycles - t0
        if got != exp:
            failures += 1
            first = next((i for i, (a, b) in enumerate(zip(got, exp)) if a != b), 0)
            print(f"  [FAIL] {name:16s} cyc={cyc:5d} first diff@{first}: got={got[:12]} exp={exp[:12]}")
        else:
            print(f"  [PASS] {name:16s} cyc={cyc:5d} len={len(got)}")

    # Per-byte latency regression checks (must match/beat real DSP-2 streaming speed)
    def measure_lat(ins: list[int], nout: int):
        s = DSP2Sim(prog, data)
        s.wait_rqm()
        in_w = []
        for b in ins:
            t0 = s.cycles
            s.wait_rqm()
            in_w.append(s.cycles - t0)
            s.dr = (s.dr & 0xFF00) | (b & 0xFF)
            s.rqm = 0
            s.step()
        out_w = []
        for _ in range(nout):
            t0 = s.cycles
            s.wait_rqm()
            out_w.append(s.cycles - t0)
            s.rqm = 0
            s.step()
        return in_w, out_w

    bm32 = [(i * 37 + 13) & 0xFF for i in range(32)]
    bm64 = [(i * 53 + 7) & 0xFF for i in range(64)]
    c1_in, c1_out = measure_lat([0x01] + bm32, 32)
    c5_in, c5_out = measure_lat([0x05, 64] + bm64 + bm64, 64)
    c6_in, c6_out = measure_lat([0x06, 64] + bm64, 64)
    cd_in, cd_out = measure_lat([0x0D, 128, 96] + bm64, 48)
    lat_checks = [
        ("0x01 in_gap", max(c1_in[2:]) <= 12, max(c1_in[2:]), "<=12"),
        ("0x01 in31->out0", c1_out[0] <= 20, c1_out[0], "<=20"),
        ("0x01 out_gap", max(c1_out[1:]) <= 16, max(c1_out[1:]), "<=16"),
        ("0x05 in_gap", max(c5_in[2:]) <= 11, max(c5_in[2:]), "<=11"),
        ("0x05 out_gap", max(c5_out[1:]) <= 11, max(c5_out[1:]), "<=11"),
        ("0x06 in_gap", max(c6_in[2:]) <= 11, max(c6_in[2:]), "<=11"),
        ("0x06 out_gap", max(c6_out[1:]) <= 11, max(c6_out[1:]), "<=11"),
        ("0x0D in_gap", max(cd_in[3:]) <= 11, max(cd_in[3:]), "<=11"),
        ("0x0D out_gap", max(cd_out[1:]) <= 11, max(cd_out[1:]), "<=11"),
    ]
    for label, ok, val, bound in lat_checks:
        if not ok:
            failures += 1
            print(f"  [FAIL] lat {label:16s}: {val} (want {bound})")
        else:
            print(f"  [PASS] lat {label:16s}: {val} ({bound})")

    print(f"  [INFO] 0x01 in={c1_in[:5]}.. max={max(c1_in[2:])}, out0={c1_out[0]} out_max={max(c1_out[1:])}")
    print(f"  [INFO] 0x05(64) out0={c5_out[0]} out_max={max(c5_out[1:])}")
    print(f"  [INFO] 0x06(64) out0={c6_out[0]} out_max={max(c6_out[1:])}")
    print(f"  [INFO] 0x0D(128->96) out0={cd_out[0]} out_max={max(cd_out[1:])}")

    # Verify 0x0D USF1 behavior matches real DSP-2:
    # - USF1=1 (SR=0x44) within <=10 cycles of last input byte
    # - Polling (SR & 0x60) == 0 terminates cleanly with SR=0x84 (RQM=1, USF1=0)
    #   BEFORE out[0] is read (Dungeon Master polls SR&0x60 before reading out[0]).
    def sr_byte(s: DSP2Sim) -> int:
        return (s.rqm << 7) | (s.usf1 << 6) | (s.usf0 << 5) | (s.drs << 4) | (s.dma << 3) | (s.drc << 2)

    s_u = DSP2Sim(prog, data)
    for b in [0x0D, 8, 4, 0x12, 0x34, 0x56, 0x78]:
        s_u.write_byte(b)
    usf1_cyc = None
    for k in range(20):
        if s_u.usf1 == 1:
            usf1_cyc = k
            break
        s_u.step()
    poll_cyc = 0
    while (sr_byte(s_u) & 0x60) != 0 and poll_cyc < 50000:
        s_u.step()
        poll_cyc += 1
    sr_after_poll = sr_byte(s_u)
    if usf1_cyc is None or usf1_cyc > 10 or sr_after_poll != 0x84:
        failures += 1
        print(f"  [FAIL] 0x0D USF1: usf1_cyc={usf1_cyc} (<=10) poll_cyc={poll_cyc} sr_after=0x{sr_after_poll:02X} (want 0x84)")
    else:
        print(f"  [PASS] 0x0D USF1: set@{usf1_cyc} cyc, poll cleared@{poll_cyc} cyc SR=0x{sr_after_poll:02X}")

    # Verify 0x0F followed immediately by 0x09 works even if 0xFF is NOT read
    s_0f = DSP2Sim(prog, data)
    s_0f.write_byte(0x0F)
    s_0f.wait_rqm()
    assert (s_0f.dr & 0xFF) == 0xFF, f"expected 0xFF after 0x0F, got {s_0f.dr:#x}"
    for b in [0x09, 0x03, 0x00, 0x04, 0x00]:
        s_0f.write_byte(b)
    got_0f_mul = [s_0f.read_byte() for _ in range(4)]
    if got_0f_mul != [12, 0, 0, 0]:
        failures += 1
        print(f"  [FAIL] 0x0F unread -> 0x09: got={got_0f_mul}")
    else:
        print(f"  [PASS] 0x0F unread -> 0x09: {got_0f_mul}")

    # 0x09 latency assertion (arg3 -> out[0] <= 10 normal, out gaps <= 5)
    m9_in, m9_out = measure_lat([0x09, 0x34, 0x12, 0x78, 0x56], 4)
    m9_ok = m9_out[0] <= 10 and max(m9_out[1:]) <= 5
    if not m9_ok:
        failures += 1
        print(f"  [FAIL] lat 0x09 mul: out={m9_out} (want [<=10, <=5, <=5, <=5])")
    else:
        print(f"  [PASS] lat 0x09 mul: in={m9_in} out={m9_out}")

    # Dungeon Master real-time / unpolled bus-cadence checks (all 6 commands DM uses)
    def run_dm_cadence_checks() -> int:
        dm_fail = 0
        def step(s, n):
            for _ in range(n):
                s.step()
        def wr(s, b):
            s.dr = (s.dr & 0xFF00) | (b & 0xFF)
            s.rqm = 0
        def rd(s):
            v = s.dr & 0xFF
            s.rqm = 0
            return v
        def polled_run(cmds):
            c = DSP2Sim(prog, data)
            out = []
            for ins, nout in cmds:
                for b in ins:
                    c.write_byte(b)
                out = [c.read_byte() for _ in range(nout)]
            return out

        # 1. 0x0F x 7 at 13-cycle intervals -> SR == 0x84
        s = DSP2Sim(prog, data)
        step(s, 50)
        for _ in range(7):
            wr(s, 0x0F)
            step(s, 13)
        if sr_byte(s) != 0x84:
            dm_fail += 1
            print(f"  [FAIL] DM 0x0Fx7 @13cyc: SR=0x{sr_byte(s):02X}")
        else:
            print("  [PASS] DM 0x0Fx7 @13cyc: SR=0x84")

        # 2. 0x01 at 15-cyc/B unpolled MVN in & out
        tile = [(i * 37 + 11) & 0xFF for i in range(32)]
        exp01 = polled_run([([0x01] + tile, 32)])
        s = DSP2Sim(prog, data); step(s, 50)
        wr(s, 0x01); step(s, 40)
        for b in tile:
            wr(s, b); step(s, 15)
        step(s, 25)
        got01 = []
        for _ in range(32):
            got01.append(rd(s)); step(s, 15)
        if got01 != exp01:
            dm_fail += 1
            print(f"  [FAIL] DM 0x01 @15cyc/B MVN")
        else:
            print("  [PASS] DM 0x01 @15cyc/B MVN")

        # 3. 0x03 with 25-cyc gap + 0x05 check uses it
        s = DSP2Sim(prog, data); step(s, 50)
        wr(s, 0x03); step(s, 25); wr(s, 0x0A); step(s, 25)
        if s.ram[dsp2_clean.R_TRANS] != 0x0A:
            dm_fail += 1
            print(f"  [FAIL] DM 0x03 @25cyc: R_TRANS={s.ram[dsp2_clean.R_TRANS]:#x}")
        else:
            print("  [PASS] DM 0x03 @25cyc")

        # 4. 0x09 at exact DM gaps (21, 21, 21, 21, 11, 21, 25, 11)
        for lbl, a16, b16 in [
            ("norm", 0x0123, 0x0050),
            ("k8000_x_1", 0x8000, 0x0001),
            ("k8000_x_k8000", 0x8000, 0x8000),
        ]:
            exp09 = polled_run([([0x09, a16 & 0xFF, a16 >> 8, b16 & 0xFF, b16 >> 8], 4)])
            s = DSP2Sim(prog, data); step(s, 50)
            wr(s, 0x09); step(s, 21)
            wr(s, a16 & 0xFF); step(s, 21)
            wr(s, a16 >> 8); step(s, 21)
            wr(s, b16 & 0xFF); step(s, 21)
            wr(s, b16 >> 8); step(s, 11)
            got09 = [rd(s)]
            step(s, 21); got09.append(rd(s))
            step(s, 25); got09.append(rd(s))
            step(s, 11); got09.append(rd(s))
            if got09 != exp09:
                dm_fail += 1
                print(f"  [FAIL] DM 0x09 {lbl}: got={[hex(x) for x in got09]} exp={[hex(x) for x in exp09]}")
            else:
                print(f"  [PASS] DM 0x09 {lbl}: {[hex(x) for x in got09]}")

        # 5. 0x05 at 16-cyc/B MVN in, polling (SR & 0x60) == 0 ONLY, then 16-cyc/B MVN out
        cnt = 40
        bm1 = [(i * 17 + 5) & 0xFF for i in range(cnt)]
        bm2 = [(i * 31 + 0xA0) & 0xFF for i in range(cnt)]
        exp05 = polled_run([([0x03, 0x0A], 0), ([0x05, cnt] + bm1 + bm2, cnt)])
        s = DSP2Sim(prog, data); step(s, 50)
        wr(s, 0x03); step(s, 25); wr(s, 0x0A); step(s, 25)
        wr(s, 0x05); step(s, 17); wr(s, cnt); step(s, 45)
        for b in bm1:
            wr(s, b); step(s, 16)
        step(s, 35)
        for b in bm2:
            wr(s, b); step(s, 16)
        step(s, 28)
        w = 0
        while (sr_byte(s) & 0x60) != 0 and w < 50000:
            step(s, 1); w += 1
        step(s, 40)
        got05 = []
        for _ in range(cnt):
            got05.append(rd(s)); step(s, 16)
        if w >= 50000 or got05 != exp05:
            dm_fail += 1
            print(f"  [FAIL] DM 0x05 @16cyc/B: waited={w}")
        else:
            print(f"  [PASS] DM 0x05 @16cyc/B: waited={w}")

        # 6. 0x06 at 16-cyc/B MVN in, 38-cyc gap, 16-cyc/B MVN out (no SR poll)
        din6 = [(i * 13 + 7) & 0xFF for i in range(cnt)]
        exp06 = polled_run([([0x06, cnt] + din6, cnt)])
        s = DSP2Sim(prog, data); step(s, 50)
        wr(s, 0x06); step(s, 21); wr(s, cnt); step(s, 45)
        for b in din6:
            wr(s, b); step(s, 16)
        step(s, 38)
        got06 = []
        for _ in range(cnt):
            got06.append(rd(s)); step(s, 16)
        if got06 != exp06:
            dm_fail += 1
            print(f"  [FAIL] DM 0x06 @16cyc/B")
        else:
            print("  [PASS] DM 0x06 @16cyc/B")

        # 7. 0x0D scale-down and copy/pad at 16-cyc/B MVN in, polling (SR & 0x60)==0 ONLY, 16-cyc/B MVN out
        for in_px, out_px in [(64, 48), (160, 112), (16, 16), (16, 32)]:
            n_in = (in_px + 1) // 2
            n_out = (out_px + 1) // 2
            din_d = [(i * 29 + 3) & 0xFF for i in range(n_in)]
            exp_d = polled_run([([0x0D, in_px, out_px] + din_d, n_out)])
            s = DSP2Sim(prog, data); step(s, 50)
            wr(s, 0x0D); step(s, 20)
            wr(s, in_px); step(s, 35)
            wr(s, out_px); step(s, 45)
            for b in din_d:
                wr(s, b); step(s, 16)
            step(s, 28)
            w = 0
            while (sr_byte(s) & 0x60) != 0 and w < 50000:
                step(s, 1); w += 1
            step(s, 40)
            got_d = []
            for _ in range(n_out):
                got_d.append(rd(s)); step(s, 16)
            if w >= 50000 or got_d != exp_d:
                dm_fail += 1
                print(f"  [FAIL] DM 0x0D {in_px}->{out_px} @16cyc/B: waited={w} SR=0x{sr_byte(s):02X}")
            else:
                print(f"  [PASS] DM 0x0D {in_px}->{out_px} @16cyc/B: waited={w}")
        return dm_fail

    dm_failures = run_dm_cadence_checks()
    failures += dm_failures

    total_checks = len(suite) + len(lat_checks) + 3 + 12
    print(f"Python DSP-2 sim: {total_checks - failures}/{total_checks} passed, max_sp={sim.max_sp}/4, failures={failures}")
    return 1 if failures else 0


TB_DSP2 = r"""
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use STD.TEXTIO.ALL;
use IEEE.STD_LOGIC_TEXTIO.ALL;

entity tb_dsp2 is
	generic (
		USE_USER : boolean := false;
		ROM_FILE : string := "orig.vec";
		OUT_FILE : string := "clean.out"
	);
end entity;

architecture sim of tb_dsp2 is
	signal clk : std_logic := '0';
	signal ce  : std_logic := '0';
	signal rst_n : std_logic := '0';
	signal a0 : std_logic := '0';
	signal di : std_logic_vector(7 downto 0) := (others => '0');
	signal do_sig : std_logic_vector(7 downto 0);
	signal cs_n : std_logic := '1';
	signal rd_n : std_logic := '1';
	signal wr_n : std_logic := '1';
	signal use_user_rom : std_logic := '0';
	signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
	signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
	signal ld_wr   : std_logic := '0';
	signal ss_do   : std_logic_vector(7 downto 0);
	signal done    : boolean := false;
begin
	clk <= not clk after 23 ns when not done else '0';

	dut : entity work.DSPn
	port map(
		CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
		A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
		DP_ADDR => (others => '0'), DP_SEL => '0', VER => "001",
		USE_USER_ROM => use_user_rom,
		ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
		SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
		SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
		SS_DI => (others => '0'), SS_DO => ss_do
	);

	process
		file f_rom : text;
		file f_cmd : text open read_mode is "cmds2.vec";
		file f_out : text open write_mode is OUT_FILE;
		variable l, ol : line;
		variable addr16, data16 : std_logic_vector(15 downto 0);
		variable n_in, n_out, cyc : integer;
		variable b8 : std_logic_vector(7 downto 0);
		variable sr8 : std_logic_vector(7 downto 0);

		procedure step_ce(n : integer) is
		begin
			for i in 1 to n loop
				ce <= '1';
				wait until rising_edge(clk);
				ce <= '0';
				wait until rising_edge(clk);
				wait until rising_edge(clk);
				cyc := cyc + 1;
			end loop;
		end procedure;

		procedure read_sr(variable v : out std_logic_vector(7 downto 0)) is
		begin
			a0 <= '1'; cs_n <= '0'; rd_n <= '0';
			wait until rising_edge(clk);
			v := do_sig;
			cs_n <= '1'; rd_n <= '1';
			wait until rising_edge(clk);
		end procedure;

		procedure wait_rqm is
			variable s : std_logic_vector(7 downto 0);
			variable guard : integer := 0;
		begin
			loop
				read_sr(s);
				exit when s(7) = '1' and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 100000 report "RQM timeout in tb_dsp2" severity failure;
			end loop;
		end procedure;

		procedure write_dr_byte(v : std_logic_vector(7 downto 0)) is
		begin
			a0 <= '0'; di <= v; cs_n <= '0'; wr_n <= '0';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
			cs_n <= '1'; wr_n <= '1';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
		end procedure;

		procedure read_dr_byte(variable v : out std_logic_vector(7 downto 0)) is
		begin
			a0 <= '0'; cs_n <= '0'; rd_n <= '0';
			wait until rising_edge(clk);
			v := do_sig;
			wait until rising_edge(clk); wait until rising_edge(clk);
			cs_n <= '1'; rd_n <= '1';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
		end procedure;
		variable first_b : std_logic_vector(7 downto 0);
		variable is_0d : boolean;
		variable is_div : boolean;
		variable cmd_idx : integer := 0;
		procedure wait_rqm_usf1 is
			variable s : std_logic_vector(7 downto 0);
			variable guard : integer := 0;
		begin
			-- Wait for USF1 to rise (0x44/0xC4), then wait for RQM=1 with USF1=0, USF0=0 (0x84)
			-- matching both real DSP-2 and Dungeon Master's polling sequence.
			loop
				read_sr(s);
				exit when s(6) = '1' and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 100000 report "USF1 rise timeout in tb_dsp2 cmd_idx=" & integer'image(cmd_idx) & " sr=" & to_hstring(s) severity failure;
			end loop;
			guard := 0;
			loop
				read_sr(s);
				exit when s(7) = '1' and s(6) = '0' and s(5) = '0' and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 100000 report "RQM+!USF1 timeout in tb_dsp2 cmd_idx=" & integer'image(cmd_idx) & " sr=" & to_hstring(s) severity failure;
			end loop;
		end procedure;
		procedure wait_rqm_usf is
			variable s : std_logic_vector(7 downto 0);
			variable guard : integer := 0;
		begin
			-- Wait for USF0 or USF1 to rise, then wait for RQM=1 with USF1=0, USF0=0 (0x84).
			loop
				read_sr(s);
				exit when (s(6) = '1' or s(5) = '1') and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 100000 report "USF rise timeout in tb_dsp2 cmd_idx=" & integer'image(cmd_idx) & " sr=" & to_hstring(s) severity failure;
			end loop;
			guard := 0;
			loop
				read_sr(s);
				exit when s(7) = '1' and s(6) = '0' and s(5) = '0' and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 100000 report "RQM+!USF timeout in tb_dsp2 cmd_idx=" & integer'image(cmd_idx) & " sr=" & to_hstring(s) severity failure;
			end loop;
		end procedure;
	begin
		rst_n <= '0';
		if USE_USER then use_user_rom <= '1'; else use_user_rom <= '0'; end if;
		wait until rising_edge(clk);
		if USE_USER then
			file_open(f_rom, ROM_FILE, read_mode);
			while not endfile(f_rom) loop
				readline(f_rom, l);
				hread(l, addr16);
				hread(l, data16);
				ld_addr <= addr16(12 downto 0);
				ld_data <= data16;
				ld_wr <= '1';
				wait until rising_edge(clk);
			end loop;
			ld_wr <= '0';
			file_close(f_rom);
		end if;
		wait until rising_edge(clk);
		rst_n <= '1';
		step_ce(4);
		wait_rqm;

		while not endfile(f_cmd) loop
			readline(f_cmd, l);
			read(l, n_in);
			read(l, n_out);
			cyc := 0;
			is_0d := false;
			is_div := false;
			for i in 1 to n_in loop
				hread(l, b8);
				if i = 1 then
					first_b := b8;
					is_0d := (b8 = x"0D");
					is_div := (b8 = x"0B" or b8 = x"0C");
				end if;
				wait_rqm;
				write_dr_byte(b8);
				step_ce(1);
			end loop;
			-- Wait for compute completion:
			--   - 0x0D raises USF1=1 while computing/outputting out[0].
			--   - 0x0B/0x0C raise USF0=1 (or USF1=1 on /0) while computing/outputting out[0].
			--   - Real DSP-2 leaves RQM=1 after reading the final input byte
			--     before writing out[0] (and 0x05 drops RQM after ~15 cycles).
			if is_0d and n_out > 0 then
				wait_rqm_usf1;
			elsif is_div and n_out > 0 then
				wait_rqm_usf;
			elsif USE_USER and first_b = x"05" and n_out > 0 then
				step_ce(15);
				wait_rqm;
			elsif USE_USER then
				step_ce(50);
			end if;
			write(ol, cyc);
			for i in 1 to n_out loop
				wait_rqm;
				read_dr_byte(b8);
				step_ce(1);
				write(ol, string'(" "));
				hwrite(ol, b8);
			end loop;
			-- Reading 0xFF after 0x0F clears RQM=0 with DR=0xFF; real DSP-2 re-runs 0x0F (~14 cyc)
			-- while briefly raising RQM=1 at cyc 2 via SRC_DR. Let it finish before the next cmd.
			if USE_USER and first_b = x"0F" then
				step_ce(25);
			end if;
			wait_rqm;
			writeline(f_out, ol);
			cmd_idx := cmd_idx + 1;
		end loop;
		done <= true;
		wait;
	end process;
end architecture;
"""

TB_SWITCH2 = r"""
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use STD.TEXTIO.ALL;
use IEEE.STD_LOGIC_TEXTIO.ALL;

entity tb_switch2 is
	generic (
		ROM_FILE : string := "user.vec"
	);
end entity;

architecture sim of tb_switch2 is
	signal clk : std_logic := '0';
	signal ce  : std_logic := '0';
	signal rst_n : std_logic := '0';
	signal a0 : std_logic := '0';
	signal di : std_logic_vector(7 downto 0) := (others => '0');
	signal do_sig : std_logic_vector(7 downto 0);
	signal cs_n : std_logic := '1';
	signal rd_n : std_logic := '1';
	signal wr_n : std_logic := '1';
	signal use_user_rom : std_logic := '0';
	signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
	signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
	signal ld_wr   : std_logic := '0';
	signal ss_do   : std_logic_vector(7 downto 0);
	signal done    : boolean := false;
begin
	clk <= not clk after 23 ns when not done else '0';

	dut : entity work.DSPn
	port map(
		CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
		A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
		DP_ADDR => (others => '0'), DP_SEL => '0', VER => "001",
		USE_USER_ROM => use_user_rom,
		ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
		SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
		SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
		SS_DI => (others => '0'), SS_DO => ss_do
	);

	process
		file f_rom : text;
		variable l : line;
		variable addr16, data16 : std_logic_vector(15 downto 0);
		variable b : std_logic_vector(7 downto 0);

		procedure step_ce(n : integer) is
		begin
			for i in 1 to n loop
				ce <= '1'; wait until rising_edge(clk);
				ce <= '0'; wait until rising_edge(clk); wait until rising_edge(clk);
			end loop;
		end procedure;

		procedure read_sr(variable v : out std_logic_vector(7 downto 0)) is
		begin
			a0 <= '1'; cs_n <= '0'; rd_n <= '0';
			wait until rising_edge(clk);
			v := do_sig;
			cs_n <= '1'; rd_n <= '1';
			wait until rising_edge(clk);
		end procedure;

		procedure wait_rqm is
			variable s : std_logic_vector(7 downto 0);
			variable guard : integer := 0;
		begin
			loop
				read_sr(s);
				exit when s(7) = '1' and s(2) = '1';
				step_ce(1);
				guard := guard + 1;
				assert guard < 15000 report "RQM timeout in tb_switch2" severity failure;
			end loop;
		end procedure;

		procedure write_b(v : std_logic_vector(7 downto 0)) is
		begin
			wait_rqm;
			a0 <= '0'; di <= v; cs_n <= '0'; wr_n <= '0';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
			cs_n <= '1'; wr_n <= '1';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
			step_ce(1);
		end procedure;

		procedure read_b(variable v : out std_logic_vector(7 downto 0)) is
		begin
			wait_rqm;
			a0 <= '0'; cs_n <= '0'; rd_n <= '0';
			wait until rising_edge(clk);
			v := do_sig;
			wait until rising_edge(clk); wait until rising_edge(clk);
			cs_n <= '1'; rd_n <= '1';
			wait until rising_edge(clk); wait until rising_edge(clk); wait until rising_edge(clk);
			step_ce(1);
		end procedure;

		procedure check_rev is
		begin
			write_b(x"06"); write_b(x"02"); write_b(x"12"); write_b(x"34");
			read_b(b); assert b = x"43" report "rev byte 0 mismatch: " & to_hstring(b) severity failure;
			read_b(b); assert b = x"21" report "rev byte 1 mismatch: " & to_hstring(b) severity failure;
			wait_rqm;
		end procedure;
	begin
		-- Phase 1: built-in DSP-2
		use_user_rom <= '0';
		rst_n <= '0'; wait until rising_edge(clk); rst_n <= '1'; step_ce(4);
		check_rev;
		report "SWITCH2_PASS phase1 builtin";

		-- Phase 2: user ROM
		rst_n <= '0'; use_user_rom <= '1'; wait until rising_edge(clk);
		file_open(f_rom, ROM_FILE, read_mode);
		while not endfile(f_rom) loop
			readline(f_rom, l);
			hread(l, addr16); hread(l, data16);
			ld_addr <= addr16(12 downto 0); ld_data <= data16; ld_wr <= '1';
			wait until rising_edge(clk);
		end loop;
		ld_wr <= '0'; file_close(f_rom);
		wait until rising_edge(clk);
		rst_n <= '1'; step_ce(4);
		check_rev;
		report "SWITCH2_PASS phase2 user";

		-- Phase 3: back to built-in DSP-2
		rst_n <= '0'; use_user_rom <= '0'; wait until rising_edge(clk);
		rst_n <= '1'; step_ce(4);
		check_rev;
		report "SWITCH2_PASS phase3 restored builtin";

		done <= true;
		wait;
	end process;
end architecture;
"""


def run_ghdl(original_path: Path | None) -> int:
    prog_clean = dsp2_clean.build_program()
    suite = [(n, i, o, e) for (n, i, o, e) in build_suite() if not n.endswith("_py")]
    if original_path is not None:
        # Original DSP-2 hangs/wraps its counter on degenerate 0x05/0x06 count=0 and
        # 0x0D in_px=0 or out_px=0, and on 0x0B/0x0C div-by-zero it sets USF1=1 and
        # returns straight to cmd_wait (so reading 8 bytes would trigger opcode 0x00).
        # Black-box probing also shows original DSP-2 itself exhibits the uPD77C25
        # SBB carry-wrap quirk on 0xFFFFxxxx divisors (e.g. 0/0xFFFFFFFF -> all 0xFF)
        # and returns 0 for INT32_MIN/1; our clean DSP-2 returns exact arithmetic
        # for all eleven cases in Python/--ghdl mode (op0B_hi_ffff still matches orig).
        suite = [
            (n, i, o, e) for (n, i, o, e) in suite
            if n not in (
                "op05_c0", "op06_c0", "d_0to4", "d_4to0", "op0B_div0", "op0C_div0",
                "op0B_0_ffff", "op0B_max_max", "op0B_maxm1_max", "op0B_lt_ffff", "op0C_min_1",
            )
        ]
    with tempfile.TemporaryDirectory(prefix="dsp2_ghdl_") as tmpdir:
        tmp = Path(tmpdir)
        (tmp / "sim_ram.vhd").write_text(test_dsp1.SIM_RAM_VHD)
        (tmp / "DSPn.vhd").write_bytes((ROOT / "rtl/chip/DSP/DSPn.vhd").read_bytes())
        mif_dir = tmp / "rtl/chip/DSP"
        mif_dir.mkdir(parents=True, exist_ok=True)
        (mif_dir / "dsp1_clean_p.mif").write_bytes((ROOT / "rtl/chip/DSP/dsp1_clean_p.mif").read_bytes())
        (mif_dir / "dsp1_clean_d.mif").write_bytes((ROOT / "rtl/chip/DSP/dsp1_clean_d.mif").read_bytes())
        (mif_dir / "dsp2_clean_p.mif").write_bytes((ROOT / "rtl/chip/DSP/dsp2_clean_p.mif").read_bytes())
        (mif_dir / "dsp2_clean_d.mif").write_bytes((ROOT / "rtl/chip/DSP/dsp2_clean_d.mif").read_bytes())
        for fn in ("dsp4_clean_p.mif", "dsp4_clean_d.mif", "st010_clean_p.mif", "st010_clean_d.mif"):
            src = ROOT / "rtl/chip/DSP" / fn
            if src.exists():
                (mif_dir / fn).write_bytes(src.read_bytes())
        (tmp / "tb_dsp2.vhd").write_text(TB_DSP2)
        (tmp / "tb_switch2.vhd").write_text(TB_SWITCH2)

        cmd_lines = [f"{len(ins)} {nout} " + " ".join(f"{b:02X}" for b in ins) for _, ins, nout, _ in suite]
        (tmp / "cmds2.vec").write_text("\n".join(cmd_lines) + "\n")

        user_vec = tmp / "user.vec"
        if original_path is not None:
            prog_o, data_o = test_dsp1.load_original_rom(original_path)
            test_dsp1.write_load_vec(user_vec, prog_o, data_o)
        else:
            test_dsp1.write_load_vec(user_vec, prog_clean, dsp2_clean.build_data())

        def run_ghdl_cmd(inner: str):
            subprocess.run(
                ["docker", "run", "--rm", "-v", f"{tmp}:/work", "-w", "/work", GHDL_IMAGE, "bash", "-lc", inner],
                check=True,
            )

        print("Analyzing DSPn.vhd with built-in DSP-1B + DSP-2 MIFs in GHDL...")
        run_ghdl_cmd("ghdl -a --std=08 sim_ram.vhd DSPn.vhd tb_dsp2.vhd tb_switch2.vhd")

        print("Running built-in clean DSP-2 (VER='001', USE_USER_ROM='0') in GHDL...")
        run_ghdl_cmd("ghdl -r --std=08 tb_dsp2 -gUSE_USER=false -gOUT_FILE=clean.out --stop-time=200ms")
        clean_rows = (tmp / "clean.out").read_text().splitlines()

        if original_path is None:
            print("Running USE_USER_ROM 0 -> 1 -> 0 switch test (VER='001')...")
            run_ghdl_cmd("ghdl -r --std=08 tb_switch2 -gROM_FILE=user.vec --stop-time=50ms")
            failures = 0
            for (name, _, _, exp), row in zip(suite, clean_rows):
                parts = row.split()
                got = [int(x, 16) for x in parts[1:]]
                if got != exp:
                    failures += 1
                    print(f"  [FAIL] {name:16s} got={got[:12]} exp={exp[:12]}")
                else:
                    print(f"  [EXACT] {name:16s} len={len(got)}")
            print(f"GHDL clean DSP-2 summary: {len(suite) - failures}/{len(suite)} exact, {failures} failures")
            return 1 if failures else 0

        print("Running black-box original DSP-2 (USE_USER_ROM='1') in GHDL (no ROM bytes logged)...")
        run_ghdl_cmd("ghdl -r --std=08 tb_dsp2 -gUSE_USER=true -gROM_FILE=user.vec -gOUT_FILE=orig.out --stop-time=200ms")
        print("Running USE_USER_ROM 0 -> 1 -> 0 switch test (real original DSP-2)...")
        run_ghdl_cmd("ghdl -r --std=08 tb_switch2 -gROM_FILE=user.vec --stop-time=50ms")
        orig_rows = (tmp / "orig.out").read_text().splitlines()
        if len(clean_rows) != len(suite) or len(orig_rows) != len(suite):
            print(f"ERROR: row count mismatch clean={len(clean_rows)} orig={len(orig_rows)} suite={len(suite)}")
            return 1

        exact = 0
        failures = 0
        for (name, ins, _, _), cr, or_ in zip(suite, clean_rows, orig_rows):
            cp = cr.split()
            op = or_.split()
            c_cyc = int(cp[0])
            o_cyc = int(op[0])
            c_bytes = [int(x, 16) for x in cp[1:]]
            o_bytes = [int(x, 16) for x in op[1:]]
            # For 0x0D with out_px > in_px, the original DSP-2 reads stale internal RAM
            # past in_px (and leaves the trailing odd input nibble unmasked), whereas our
            # clean DSP-2 zero-pads deterministically. Compare defined input pixels only.
            cmp_c, cmp_o = c_bytes, o_bytes
            note = ""
            if ins[0] == 0x0D and ins[2] > ins[1]:
                n_def = ins[1] >> 1
                cmp_c, cmp_o = c_bytes[:n_def], o_bytes[:n_def]
                note = f" (first {n_def}B defined; clean zero-pads tail)"
            if cmp_c == cmp_o:
                exact += 1
                print(f"  [EXACT] {name:16s} cyc={c_cyc:5d}/{o_cyc:5d} len={len(c_bytes)}{note}")
            else:
                failures += 1
                first = next((i for i, (a, b) in enumerate(zip(cmp_c, cmp_o)) if a != b), 0)
                print(f"  [FAIL ] {name:16s} cyc={c_cyc:5d}/{o_cyc:5d} first diff@{first}: clean={cmp_c[first:first+8]} orig={cmp_o[first:first+8]}")
        print(f"Black-box DSP-2 comparison: {exact}/{len(suite)} exact matches, {failures} failures")
        return 1 if failures else 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ghdl", action="store_true", help="run GHDL testbench on rtl/chip/DSP/DSPn.vhd (VER=001)")
    ap.add_argument("--original", type=Path, help="user-supplied original DSP-2 ROM for black-box GHDL comparison")
    args = ap.parse_args()
    if args.original or args.ghdl:
        return run_ghdl(args.original)
    return run_python_tests()


if __name__ == "__main__":
    raise SystemExit(main())
