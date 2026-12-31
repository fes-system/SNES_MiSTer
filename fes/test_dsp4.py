#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the clean open-source SNES DSP-4 program (fes/dsp4_clean.py).

Modes:
  python3 fes/test_dsp4.py                  # Python uPD77C25 simulator check
  python3 fes/test_dsp4.py --ghdl           # GHDL DSPn.vhd (VER="011") + switch test
  python3 fes/test_dsp4.py --original PATH  # Black-box GHDL compare vs user dsp4.rom
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "fes"))

import dsp4_clean  # noqa: E402
import test_dsp1  # noqa: E402

GHDL_IMAGE = "ghdl/ghdl:5.0.1-mcode-ubuntu-24.04"


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def u16(v: int) -> int:
    return v & 0xFFFF


def s4(v: int) -> int:
    v &= 0xF
    return v - 16 if v & 8 else v


def mul_m(a: int, b: int) -> int:
    return s16((s16(a) * s16(b)) >> 15)


# ---------------------------------------------------------------------------
# Reference expectations for unit vectors
# ---------------------------------------------------------------------------
def ref_op00(a: int, b: int) -> tuple[int, int]:
    if u16(a) == 0x8000 and u16(b) == 0x8000:
        return 0x0000, 0x0000
    p = s16(a) * s16(b)
    return u16(p), u16(p >> 16)


def ref_op0a(a: int, b: int, c: int) -> list[int]:
    sa = s16(a)
    out = []
    for sh in (12, 8, 4, 0):
        p = s4(b >> sh) * 48
        q = s4(c >> sh) * 48
        out.append(u16(p + (((q - p) * sa) >> 15)))
    return out


def ref_op11(a: int, b: int, c: int, d: int) -> int:
    res = 0
    for v in (a, b, c, d):
        res = ((res << 4) | (((s16(v) * 0x02AA) >> 15) & 0xF)) & 0xFFFF
    return res


def ref_op0f_shade(w0: int, w1: int, e6: int) -> int:
    """OP0F/OP10 per-channel Q15 RGB555 fog lerp: e6_m + mul_m((w1 & m) - e6_m, w0)."""
    out = 0
    for mask in (0x001F, 0x03E0, 0x7C00):
        c_fog = e6 & mask
        c_src = w1 & mask
        out |= (c_fog + mul_m(c_src - c_fog, w0)) & mask
    return out


def dda_q14(start: int, target: int, count: int, pre_step: bool = False) -> list[int]:
    if count <= 0:
        return []
    r = 0x4000 // count
    step = (target - start) * r if count > 1 else (target - start) << 14
    acc = start << 14
    out = []
    for _ in range(count):
        if pre_step:
            acc += step
        out.append(acc >> 14)
        if not pre_step:
            acc += step
    return out


def clamp_u8(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
# Cycle-accurate Python NEC uPD77C25 simulator matching DSPn.vhd (VER="011")
# ---------------------------------------------------------------------------
class DSP4Sim:
    def __init__(self, prog: list[int], data: list[int]):
        self.prog = prog
        self.data = data
        self.reset()

    def reset(self):
        self.ram = [0] * 256
        self.acc = [0, 0]
        # flags: [ov0, ov1, z, c, s0, s1]
        self.flags = [[0] * 6, [0] * 6]
        self.dp = 0
        self.rp = 0x3FF
        self.pc = 0
        self.stack = [0] * 4
        self.sp = 0
        self.max_sp = 0
        self.k = 0
        self.l = 0
        self.tr = 0
        self.trb = 0
        self.so = 0
        self.dr = 0
        self.rqm = 0
        self.usf0 = 0
        self.usf1 = 0
        self.drc = 0
        self.p0 = 0
        self.p1 = 0
        self.ei = 0
        self.dma = 0
        self.steps = 0

    def _mn(self) -> tuple[int, int]:
        prod = (s16(self.k) * s16(self.l)) & 0x7FFFFFFF
        m = (prod >> 15) & 0xFFFF
        n = (prod & 0x7FFF) << 1
        return m, n

    def _sr(self) -> int:
        return (
            (self.rqm << 15) | (self.usf1 << 14) | (self.usf0 << 13)
            | (self.dma << 11) | (self.drc << 10) | (self.ei << 7)
            | (self.p1 << 1) | self.p0
        )

    def step(self):
        ins = self.prog[self.pc]
        op_instr = (ins >> 22) & 3
        op_p = (ins >> 20) & 3
        op_alu = (ins >> 16) & 0xF
        op_a = (ins >> 15) & 1
        op_dpl = (ins >> 13) & 3
        op_dph = (ins >> 9) & 0xF
        op_rp = (ins >> 8) & 1
        op_src = (ins >> 4) & 0xF
        op_dst = ins & 0xF
        op_id_imm = (ins >> 6) & 0xFFFF
        op_na = (ins >> 2) & 0x7FF
        op_brch = (ins >> 13) & 0x1FF

        m, n = self._mn()
        old_dp = self.dp & 0xFF
        ram_a = self.ram[old_dp]
        rom_q = self.data[self.rp & 0x3FF]
        sgn = 0x8000 ^ (0xFFFF if self.flags[0][5] else 0)
        src_map = {
            0x0: self.trb, 0x1: self.acc[0], 0x2: self.acc[1], 0x3: self.tr,
            0x4: self.dp & 0xFF, 0x5: self.rp & 0x3FF, 0x6: rom_q, 0x7: sgn,
            0x8: self.dr, 0x9: self.dr, 0xA: self._sr(), 0xB: 0, 0xC: 0,
            0xD: self.k, 0xE: self.l, 0xF: ram_a,
        }
        idb = src_map[op_src] & 0xFFFF
        op_id = op_id_imm if op_instr == 3 else idb

        next_pc = (self.pc + 1) & 0x7FF
        if op_instr in (0, 1):
            if op_alu != 0:
                q = self.acc[op_a]
                p = 1 if (op_alu >> 1) == 4 else (ram_a if op_p == 0 else (idb if op_p == 1 else (m if op_p == 2 else n)))
                fc = self.flags[1 - op_a][3]
                if op_alu == 1:
                    r = q | p
                elif op_alu == 2:
                    r = q & p
                elif op_alu == 3:
                    r = q ^ p
                elif op_alu in (4, 8):
                    r = (q - p) & 0xFFFF
                elif op_alu in (5, 9):
                    r = (q + p) & 0xFFFF
                elif op_alu == 6:
                    r = (q - p - fc) & 0xFFFF
                elif op_alu == 7:
                    r = (q + p + fc) & 0xFFFF
                elif op_alu == 0xA:
                    r = (~q) & 0xFFFF
                elif op_alu == 0xB:
                    r = ((q & 0x8000) | (q >> 1)) & 0xFFFF
                elif op_alu == 0xC:
                    r = ((q << 1) | fc) & 0xFFFF
                elif op_alu == 0xD:
                    r = ((q << 2) | 3) & 0xFFFF
                elif op_alu == 0xE:
                    r = ((q << 4) | 0xF) & 0xFFFF
                else:
                    r = ((q << 8) | (q >> 8)) & 0xFFFF
                fl = self.flags[op_a]
                fl[4] = 1 if (r & 0x8000) else 0
                fl[2] = 1 if r == 0 else 0
                if op_alu in (1, 2, 3, 0xA, 0xD, 0xE, 0xF):
                    fl[3] = 0
                    fl[0] = 0
                    fl[1] = 0
                elif op_alu in (4, 6, 8):
                    fl[3] = 1 if r > q else 0
                elif op_alu in (5, 7, 9):
                    fl[3] = 1 if r < q else 0
                elif op_alu == 0xB:
                    fl[3] = q & 1
                elif op_alu == 0xC:
                    fl[3] = 1 if (q & 0x8000) else 0
                if op_alu in (4, 5, 6, 7, 8, 9):
                    ov0 = (((q ^ r) & 0x8000) != 0) and ((((q ^ p) >> 15) ^ (op_alu & 1)) != 0)
                    fl[0] = 1 if ov0 else 0
                    if ov0:
                        fl[5] = fl[1] ^ (0 if (r & 0x8000) else 1)
                        fl[1] ^= 1
                self.acc[op_a] = r
            if op_dpl == 1:
                self.dp = (self.dp & 0xF0) | ((self.dp + 1) & 0xF)
            elif op_dpl == 2:
                self.dp = (self.dp & 0xF0) | ((self.dp - 1) & 0xF)
            elif op_dpl == 3:
                self.dp &= 0xF0
            self.dp ^= (op_dph << 4)
            self.dp &= 0xFF
            if op_rp:
                self.rp = (self.rp - 1) & 0x3FF

        if op_instr != 2:
            if op_dst == 0x6:
                self.dr = op_id
                self.rqm = 1
            elif op_src == 0x8 and op_instr in (0, 1):
                self.rqm = 1
            if op_dst == 0x1:
                self.acc[0] = op_id
            elif op_dst == 0x2:
                self.acc[1] = op_id
            elif op_dst == 0x3:
                self.tr = op_id
            elif op_dst == 0x4:
                self.dp = op_id & 0xFF
            elif op_dst == 0x5:
                self.rp = op_id & 0x3FF
            elif op_dst == 0x7:
                self.usf1 = (op_id >> 14) & 1
                self.usf0 = (op_id >> 13) & 1
                self.dma = (op_id >> 11) & 1
                self.drc = (op_id >> 10) & 1
                self.ei = (op_id >> 7) & 1
                self.p1 = (op_id >> 1) & 1
                self.p0 = op_id & 1
            elif op_dst in (0x8, 0x9):
                self.so = op_id
            elif op_dst == 0xA:
                self.k = op_id
            elif op_dst == 0xB:
                self.k = op_id
                self.l = rom_q
            elif op_dst == 0xC:
                self.k = self.ram[self.dp & 0xFF]
                self.l = op_id
            elif op_dst == 0xD:
                self.l = op_id
            elif op_dst == 0xE:
                self.trb = op_id
            elif op_dst == 0xF:
                self.ram[old_dp] = op_id

        if op_instr == 1:
            self.sp = (self.sp - 1) & 3
            next_pc = self.stack[self.sp]
        elif op_instr == 2:
            if op_brch == 0:
                next_pc = self.so & 0x7FF
            elif (op_brch >> 6) == 0b010:
                csel = (op_brch >> 2) & 0xF
                pol = (op_brch >> 1) & 1
                if csel == 0:
                    cond = self.flags[0][3] ^ (1 - pol)
                elif csel == 1:
                    cond = self.flags[1][3] ^ (1 - pol)
                elif csel == 2:
                    cond = self.flags[0][2] ^ (1 - pol)
                elif csel == 3:
                    cond = self.flags[1][2] ^ (1 - pol)
                elif csel == 8:
                    cond = self.flags[0][4] ^ (1 - pol)
                elif csel == 9:
                    cond = self.flags[1][4] ^ (1 - pol)
                elif csel == 15:
                    cond = self.rqm ^ (1 - pol)
                else:
                    cond = 0
                if cond:
                    next_pc = op_na
            elif (op_brch >> 7) == 0b10 and (op_brch & 0x3F) == 0:
                next_pc = op_na
                if (op_brch >> 6) & 1:
                    self.stack[self.sp & 3] = (self.pc + 1) & 0x7FF
                    self.sp = (self.sp + 1) & 7
                    if self.sp > self.max_sp:
                        self.max_sp = self.sp
                    if self.sp > 4:
                        raise RuntimeError(f"DSP-4 hardware stack overflow: sp={self.sp}")
        self.pc = next_pc
        self.steps += 1

    def wait_rqm(self, max_cyc: int = 50000) -> int:
        c = 0
        for _ in range(max_cyc):
            if self.rqm == 1:
                return c
            self.step()
            c += 1
        raise TimeoutError(f"Timed out waiting for RQM=1 at pc={self.pc:#x}")

    def write_word(self, val: int) -> int:
        c = self.wait_rqm()
        self.dr = val & 0xFFFF
        self.rqm = 0
        self.step()
        return c

    def read_word(self) -> tuple[int, int]:
        c = self.wait_rqm()
        v = self.dr
        self.rqm = 0
        self.step()
        return v, c

    def run_seq(self, ops: list[tuple[str, int]]) -> list[int]:
        out = []
        for kind, val in ops:
            if kind == "W":
                self.write_word(val)
            elif kind == "R":
                for _ in range(val):
                    v, _c = self.read_word()
                    out.append(v)
            elif kind == "T":
                for _ in range(val):
                    self.step()
        return out


# ---------------------------------------------------------------------------
# Test suite covering all 16 opcodes + boundaries
# ---------------------------------------------------------------------------
def build_suite():
    """Returns list of (name, ops, expected, tol, orig_ops_override_or_None)."""
    tests = []

    # 1. Boot ready check
    tests.append(("BOOT_FFFF", [("R", 1)], [0xFFFF], 0, None))

    # 2. OP00 multiply (including 0x8000*0x8000 boundary)
    for a, b in [(0x1234, 0x0010), (0x8000, 0x8000), (0x7FFF, 0x7FFF), (0xFF00, 0x0002), (0xFFFF, 0x0002)]:
        lo, hi = ref_op00(a, b)
        tests.append((f"OP00_{a:04X}_{b:04X}",
                      [("W", 0x0000), ("W", a), ("W", b), ("R", 3)],
                      [lo, hi, 0xFFFF], 0,
                      [("W", 0x0000), ("W", a), ("W", b), ("T", 20), ("R", 3)]))

    # 2b. OP00 write-discard lo16 then read hi16 (TG3000 05:c6ac / 02:aa11 / 02:ab63 idiom)
    lo_wd, hi_wd = ref_op00(0x1234, 0x5678)
    tests.append(("OP00_WR_DISCARD_LO",
                  [("W", 0x0000), ("W", 0x1234), ("W", 0x5678), ("W", 0x9999), ("R", 2)],
                  [hi_wd, 0xFFFF], 0,
                  [("W", 0x0000), ("W", 0x1234), ("W", 0x5678), ("T", 20), ("W", 0x9999), ("R", 2)]))

    # 3. OP0A nibble lerp
    for a, b, c in [(0x4000, 0x1234, 0x5678), (0x2000, 0x8765, 0x1234), (0x7FFF, 0x0000, 0x7777)]:
        tests.append((f"OP0A_{a:04X}",
                      [("W", 0x000A), ("W", a), ("W", b), ("W", c), ("R", 5)],
                      ref_op0a(a, b, c) + [0xFFFF], 0,
                      [("W", 0x000A), ("W", a), ("W", b), ("W", c), ("T", 100), ("R", 5)]))

    # 4. OP11 nibble packer (including edge cases verified against real dsp4.rom)
    for a, b, c, d in [
        (48, 49, 768, 800),
        (1500, 2000, 0xFFFF, 100),
        (0x1000, 0x2000, 0x3000, 0x4000),
        (0x0000, 0x7FFF, 0x8000, 0xFFFF),
        (0x3FFF, 0x0010, 0x0100, 0xF000),
    ]:
        tests.append((f"OP11_{a:04X}",
                      [("W", 0x0011), ("W", a), ("W", b), ("W", c), ("W", d), ("R", 2)],
                      [ref_op11(a, b, c, d), 0xFFFF], 0,
                      [("W", 0x0011), ("W", a), ("W", b), ("W", c), ("W", d), ("T", 100), ("R", 2)]))

    # 5. OP13 reciprocal table (first 16 entries)
    tests.append(("OP13_16", [("W", 0x0013), ("R", 16)],
                  [0] + [0x4000 // k for k in range(1, 16)], 0, None))

    # 6. OP0E + OP05 + OP0B (1P/2P visibility + Y=0xE8/E9/EA/-7/-8 + 16/band limit) + OP06
    ops_b = [("W", 0x000E), ("W", 0x0005)]
    exp_b = []
    oam = [0] * 16
    spr_idx = 0
    for p0, p1, p2 in [
        (0x0010, 0x0020, 0x0030), (0xFFF0, 0x0020, 0x0030),
        (0x0110, 0x00E8, 0x0030), (0x0010, 0x00E9, 0x0030),
        (0x0010, 0x00EA, 0x0030), (0x0010, 0xFFF9, 0x0030),
        (0x0010, 0xFFF8, 0x0030),
    ]:
        sp0, sp1 = s16(p0), s16(p1)
        ops_b += [("W", 0x000B), ("W", p0), ("W", p1), ("W", p2)]
        if sp1 < -7 or sp1 > 0xEA or sp1 == 0xE9:
            ops_b.append(("R", 1))
            exp_b.append(0x0000)
        else:
            xmsb = 1 if (sp0 < 0 or sp0 >= 256) else 0
            oam[spr_idx >> 3] |= xmsb << ((spr_idx & 7) * 2)
            spr_idx += 1
            ops_b.append(("R", 3))
            exp_b.extend([0x0001, ((sp1 & 0xFF) << 8) | (sp0 & 0xFF), p2])
    ops_b += [("W", 0x0006), ("R", 16)]
    exp_b.extend(oam)
    tests.append(("OP0E_05_0B_06", ops_b, exp_b, 0, None))

    # 6b. OP03 (1P mode) allows >16 sprites in same band; OP0E (2P) caps at 16
    ops_cap = [("W", 0x0003), ("W", 0x0005)]
    exp_cap = []
    for _ in range(18):
        ops_cap += [("W", 0x000B), ("W", 0x0010), ("W", 0x0020), ("W", 0x0001), ("R", 3)]
        exp_cap += [0x0001, 0x2010, 0x0001]
    ops_cap += [("W", 0x000E), ("W", 0x0005)]
    for i in range(18):
        ops_cap += [("W", 0x000B), ("W", 0x0010), ("W", 0x0020), ("W", 0x0001)]
        if i < 16:
            ops_cap.append(("R", 3))
            exp_cap += [0x0001, 0x2010, 0x0001]
        else:
            ops_cap.append(("R", 1))
            exp_cap += [0x0000]
    tests.append(("OP03_0E_BANDCAP", ops_cap, exp_cap, 0, None))

    # 7. OP09 viewport sprite projector:
    #    - 2 segments + empty typ=0 skipped segment
    #    - non-empty List 1 (16x16) and List 2 (8x8)
    #    - non-zero w9 (+0x10, -0x10)
    #    - y_bot = min(h6, h1 + z) both z < h6 and z >= h6
    #    - border sprites in List 1 (y >= y_bot - 15) and List 2 (y >= y_bot - 7)
    #    - OP06 OAM high table verification
    hdr0 = [0x003C, 0x0039, 0x0000, 0x0000, 0x0078, 0x0004, 0x006C]
    seg1 = [0x006C, 0x9000, 0x0010, 0x0033, 0x0033, 0x0040, 0x0040, 0x1D4C, 0x0040, 0x0005, 0x1002]
    # Seg 1: dy = mul_m(0x33+5, 0x1D4C) = 0x0C, dx = 0, y_bot = min(0x6C, 0x39+0x6C) = 0x6C
    ops_9 = [("W", 0x000E), ("W", 0x0005), ("W", 0x0009)]
    ops_9 += [("W", w) for w in hdr0 + seg1[:9]]
    ops_9 += [("R", 1), ("W", seg1[9]), ("W", seg1[10])]
    # List 1 sprite 1: border + main (y=0x39+0x0C+0x20=0x65 >= 0x6C-15=0x5D)
    ops_9 += [("W", 0x0010), ("W", 0x0020), ("W", 0x0030), ("R", 7)]
    # List 1 sprite 2: clipped (x=0x3C+0x60=0x9C > 0x78)
    ops_9 += [("W", 0x0010), ("W", 0x0010), ("W", 0x0060), ("R", 1)]
    # End List 1, then List 2 sprite (8x8): y=0x39+0x0C+0x20=0x65 >= 0x6C-7=0x65 -> border + main!
    ops_9 += [("W", 0x0000), ("W", 0x0020), ("W", 0x0020), ("W", 0x0008), ("R", 7)]
    # End List 2, empty typ=0 segment lowers monotonic y_bot to min(0x6C, 0x39+0x20)=0x59!
    ops_9 += [("W", 0x0000), ("W", 0x0020), ("W", 0x0000)]
    seg2 = [0x0028, 0x9000, 0x0000, 0x0033, 0x0020, 0x0010, 0x0010, 0x4000, 0x0030, 0xFFF0, 0x3000]
    # Seg 2: ret_2a=0x20, dx=0x10, dy=mul_m(0x20-0x10, 0x4000)=0x08; y_bot stays 0x59 (< 0x39+0x28=0x61)
    ops_9 += [("W", w) for w in seg2[:9]]
    ops_9 += [("R", 1), ("W", seg2[9]), ("W", seg2[10])]
    # List 1 sprite (16x16): x=0x3C+0x10+0=0x4C, y=0x39+0x08+0x10=0x51 >= 0x59-15=0x4A -> border + main!
    ops_9 += [("W", 0x0030), ("W", 0x0010), ("W", 0x0000), ("R", 7)]
    # End List 1, List 2 sprite (8x8): y=0x39+0x08+0x14=0x55 >= 0x59-7=0x52 -> border + main!
    ops_9 += [("W", 0x0000), ("W", 0x0040), ("W", 0x0014), ("W", 0x0004), ("R", 7)]
    # End List 2, End OP09 (0000, 8000), then OP06
    ops_9 += [("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("W", 0x0006), ("R", 17)]
    ops_9_orig = ops_9[:-2] + [("T", 50), ("W", 0x0006), ("R", 17)]
    # OAM high table:
    #   spr0 (L1 border):    sz=2, x=0x6C (msb=0) -> 2 << 0
    #   spr1 (L1 main):      sz=2, x=0x6C (msb=0) -> 2 << 2
    #   spr2 (L2 border):    sz=0, x=0x44 (msb=0) -> 0 << 4
    #   spr3 (L2 main):      sz=0, x=0x44 (msb=0) -> 0 << 6
    #   spr4 (S2 L1 border): sz=2, x=0x4C (msb=0) -> 2 << 8
    #   spr5 (S2 L1 main):   sz=2, x=0x4C (msb=0) -> 2 << 10
    #   spr6 (S2 L2 border): sz=0, x=0x50 (msb=0) -> 0 << 12
    #   spr7 (S2 L2 main):   sz=0, x=0x50 (msb=0) -> 0 << 14
    #   -> 0x0A0A
    exp_9 = [
        0x0000,
        0x0001, 0x6C6C, 0x00EE, 0x0001, 0x656C, 0x1012, 0x0000,
        0x0000,
        0x0001, 0x6C44, 0x00EE, 0x0001, 0x6544, 0x1022, 0x0000,
        0x0020,
        0x0001, 0x594C, 0x00EE, 0x0001, 0x514C, 0x3030, 0x0000,
        0x0001, 0x5950, 0x00EE, 0x0001, 0x5550, 0x3040, 0x0000,
        0x0A0A,
    ] + [0] * 15 + [0xFFFF]
    tests.append(("OP09_2LIST_MULTISEG_06", ops_9, exp_9, 0, ops_9_orig))

    # 7b. OP09 5-word roadside-object segments (typ != 0 and typ != 0x9000):
    #     Tests positive/negative w2..w5, typ=0x4000/0x2000/0x7FFF/0x0001,
    #     List 1 (16x16) + List 2 (8x8), empty typ=0 y_bot update + border trigger,
    #     and a mixed 0x9000 car segment in the same OP09 call.
    def add_sp(ops_l, orig_l, s0, s1, s2, nread):
        ops_l += [("W", s0), ("W", s1), ("W", s2), ("R", nread)]
        orig_l += [("W", s0), ("W", s1), ("W", s2), ("T", 150), ("R", nread)]

    hdr_r = [0x0080, 0x0039, 0x0005, 0x0007, 0x0100, 0x0004, 0x006C]
    ops_r = [("W", 0x0003), ("W", 0x0005), ("W", 0x0009)] + [("W", w) for w in hdr_r]
    orig_r = list(ops_r)
    exp_r = []
    road_cases = [
        # (z, typ, w2, w3, w4, w5, w6, s1_tuple, s2_tuple, exp_words)
        (0x0040, 0x4000, 0x0020, 0x0008, 0x0008, 0x0004, 0x2000,
         (0x0012, 0x0002, 0x0001), (0x0034, 0x0003, 0x0002),
         [0x0001, 0x4565, 0x2012, 0x0000, 0x0001, 0x4666, 0x2034, 0x0000]),
        (0x0040, 0x2000, 0x0020, 0x0008, 0x0040, 0x0020, 0x2000,
         (0x0012, 0x0002, 0x0001), None,
         [0x0001, 0x4B71, 0x2012, 0x0000]),
        (0x0040, 0x7FFF, 0x0020, 0x0008, 0x0010, 0x0008, 0x2000,
         (0x0012, 0x0002, 0x0001), None,
         [0x0001, 0x4A70, 0x2012, 0x0000]),
        (0x0040, 0x4000, 0xFFF0, 0xFFF8, 0xFFE0, 0xFFF0, 0x3000,
         (0x0012, 0x0002, 0x0001), None,
         [0x0001, 0x2B81, 0x3012, 0x0000]),
        (0x0040, 0x0001, 0x0020, 0x0008, 0x7FFF, 0x7FFF, 0x2000,
         (0x0012, 0x0002, 0x0001), None,
         [0x0001, 0x4361, 0x2012, 0x0000]),
    ]
    for z, typ, w2, w3, w4, w5, w6, sp1, sp2, exp_w in road_cases:
        seg_w = [("W", x) for x in (z, typ, w2, w3, w4, w5, w6)]
        ops_r += seg_w
        orig_r += seg_w
        add_sp(ops_r, orig_r, sp1[0], sp1[1], sp1[2], 4)
        ops_r.append(("W", 0x0000))
        orig_r.append(("W", 0x0000))
        if sp2 is not None:
            add_sp(ops_r, orig_r, sp2[0], sp2[1], sp2[2], 4)
        ops_r.append(("W", 0x0000))
        orig_r.append(("W", 0x0000))
        exp_r.extend(exp_w)
    # Empty typ=0 segment lowers monotonic y_bot to min(0x6C, 0x39 + 0x18) = 0x51
    for lst in (ops_r, orig_r):
        lst += [("W", 0x0018), ("W", 0x0000)]
    # Border-triggered 5-word segment (y = 0x39 + 0x0A = 0x43 >= 0x51 - 15 = 0x42)
    bseg = [("W", x) for x in (0x0030, 0x4000, 0x0020, 0x000A, 0x0000, 0x0000, 0x2000)]
    ops_r += bseg
    orig_r += bseg
    add_sp(ops_r, orig_r, 0x0012, 0x0000, 0x0000, 7)
    ops_r += [("W", 0x0000), ("W", 0x0000)]
    orig_r += [("W", 0x0000), ("W", 0x0000)]
    exp_r.extend([0x0001, 0x5160, 0x00EE, 0x0001, 0x4360, 0x2012, 0x0000])
    # Mixed 0x9000 car segment in the same OP09 call (y = 0x39 + 0x08 = 0x41 < 0x42, no border)
    cseg = [("W", x) for x in (0x0028, 0x9000, 0x0000, 0x0033, 0x0020, 0x0010, 0x0010, 0x4000, 0x0030)]
    ops_r += cseg + [("R", 1), ("W", 0xFFF0), ("W", 0x3000)]
    orig_r += cseg + [("T", 30), ("R", 1), ("W", 0xFFF0), ("W", 0x3000)]
    add_sp(ops_r, orig_r, 0x0030, 0x0000, 0x0000, 4)
    ops_r += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("R", 1)]
    orig_r += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("T", 30), ("R", 1)]
    exp_r.extend([0x0020, 0x0001, 0x4190, 0x3030, 0x0000, 0xFFFF])
    tests.append(("OP09_ROADSIDE_5W", ops_r, exp_r, 0, orig_r))

    # 7c. OP09 z == 0x0000 (valid horizon slice!), negative z, and (z != 0, typ == 0x8000) exit
    ops_z = [("W", 0x0003), ("W", 0x0005), ("W", 0x0009)] + [("W", w) for w in hdr_r]
    orig_z = list(ops_z)
    exp_z = []
    # z=0, typ=0 lowers y_bot to h1=0x39 without exiting
    for lst in (ops_z, orig_z):
        lst += [("W", 0x0000), ("W", 0x0000)]
    # z=0, typ=0x4000 5-word roadside object -> border at 0x39, main at 0x2D
    zseg = [("W", x) for x in (0x0000, 0x4000, 0x0020, 0xFFF0, 0x0008, 0x0004, 0x2000)]
    ops_z += zseg
    orig_z += zseg
    add_sp(ops_z, orig_z, 0x0012, 0x0002, 0x0001, 7)
    ops_z += [("W", 0x0000), ("W", 0x0000)]
    orig_z += [("W", 0x0000), ("W", 0x0000)]
    exp_z.extend([0x0001, 0x3965, 0x00EE, 0x0001, 0x2D65, 0x2012, 0x0000])
    # z=0, typ=0x9000 car segment must NOT exit
    zcseg = [("W", x) for x in (0x0000, 0x9000, 0x0000, 0x0033, 0x0020, 0x0010, 0x0010, 0x4000, 0x0030)]
    ops_z += zcseg + [("R", 1), ("W", 0xFFF0), ("W", 0x3000)]
    orig_z += zcseg + [("T", 30), ("R", 1), ("W", 0xFFF0), ("W", 0x3000)]
    add_sp(ops_z, orig_z, 0x0030, 0xFFD0, 0x0000, 4)
    ops_z += [("W", 0x0000), ("W", 0x0000)]
    orig_z += [("W", 0x0000), ("W", 0x0000)]
    exp_z.extend([0x0020, 0x0001, 0x1190, 0x3030, 0x0000])
    # Non-zero z=0x0040 with typ=0x8000 MUST exit OP09 -> 0xFFFF
    ops_z += [("W", 0x0040), ("W", 0x8000), ("R", 1)]
    orig_z += [("W", 0x0040), ("W", 0x8000), ("T", 30), ("R", 1)]
    exp_z.append(0xFFFF)
    # Fresh OP09: negative z=0xFFF0 lowers y_bot to 0x29 -> border at 0x29, then (0, 0x8000) exits
    for lst in (ops_z, orig_z):
        lst += [("W", 0x0009)] + [("W", w) for w in hdr_r] + [("W", 0xFFF0), ("W", 0x0000)]
    nseg = [("W", x) for x in (0x0040, 0x4000, 0x0020, 0xFFE7, 0x0000, 0x0000, 0x2000)]
    ops_z += nseg
    orig_z += nseg
    add_sp(ops_z, orig_z, 0x0012, 0x0000, 0x0000, 7)
    ops_z += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("R", 1)]
    orig_z += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("T", 30), ("R", 1)]
    exp_z.extend([0x0001, 0x2960, 0x00EE, 0x0001, 0x2060, 0x2012, 0x0000, 0xFFFF])
    tests.append(("OP09_ZERO_NEG_Z", ops_z, exp_z, 0, orig_z))

    # 8. OP08 start word + 2-iteration DDA + termination
    def mk_i45(i39=0x0010, i41=0, i42=0, i43=0, i44=0):
        return (
            [0x00FF] * 4 + [0x0000] * 4 + [0x00A6] * 4 + [0x00A5] * 2 + [0x00A7] * 2
            + [0x0081, 0x007F, 0x0081, 0x007F]
            + [0x035C, 0x035C, 0x035E, 0x035E]
            + [0x0033, 0x0033, 0x0033, 0x0033]
            + [0xFF5B] * 4 + [0x2FC8, 0x0034, 0xFF5C, 0x0035, 0x7FFF]
            + [0x0000, 0x0033, i39, 0x0033, i41, i42, i43, i44]
        )

    i45 = mk_i45(i39=0x0000, i41=0x0010, i42=0x0020, i43=0x0030, i44=0x0040)
    lp0 = [0, 0, 0x2F, 0x10, 0x2E, 0, 0, 0, 0]
    ops_8 = [("W", 0x0008)] + [("W", w) for w in i45] + [("R", 1)]
    ops_8 += [("W", w) for w in lp0] + [("R", 1 + 2 * 4 + 1 + 2 * 5)]
    ops_8 += [("W", 0x8000), ("R", 1)]
    # Batch 1: (0x90, 0x9E) -> (0x71, 0x6F) in 4 steps (pre-stepped)
    b1l = dda_q14(0x90, 0x71, 4, pre_step=True)
    b1r = dda_q14(0x9E, 0x6F, 4, pre_step=True)
    b2l = dda_q14(0xB0, 0x71, 5, pre_step=True)
    b2r = dda_q14(0xBE, 0x6F, 5, pre_step=True)
    exp_8 = [0x9E90, 4]
    for i in range(4):
        lv = 0x71 if i == 3 else b1l[i]
        rv = 0x6F if i == 3 else b1r[i]
        exp_8 += [0x035C - 4 * i, (rv << 8) | lv]
    exp_8 += [5]
    for i in range(5):
        lv = 0x71 if i == 4 else b2l[i]
        rv = 0x6F if i == 4 else b2r[i]
        exp_8 += [0x035E - 4 * i, (rv << 8) | lv]
    exp_8 += [0x0000]
    ops_8_orig = ops_8[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP08_OFF_DDA", ops_8, exp_8, 1, ops_8_orig))

    # 9. OP01 full 24-step road + d8=0x01C4 + d8=0x0200 pin + 2-segment + OP0D
    base_op01 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0010, 0x00C0, 0x0000, 0x0000, 0x0000, 0x0000, 0x457B,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    v1_01 = dda_q14(-29, -93, 24)
    v2_01 = dda_q14(0x0190, 0x0188, 24)
    exp_01 = [0x0010, 0x0008, 0x0033, 0x001B, 0x0018]
    for i in range(24):
        exp_01 += [u16(0x0010 - 4 * i), u16(v1_01[i]), u16(v2_01[i])]
    ops_01 = [("W", 0x0001)] + [("W", w) for w in base_op01] + [("R", len(exp_01))]
    ops_01 += [("W", 0x8000), ("R", 1)]
    ops_01_orig = ops_01[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP01_FULL_24", ops_01, exp_01 + [0xFFFF], 1, ops_01_orig))

    # OP01 d8=0x0200 is NOT pinned (val2 = d[8]+d[7] -> d[8]+out1, clamped [-128, 0x0380])
    d_nopin = list(base_op01)
    d_nopin[8] = 0x0200
    v2_nopin = dda_q14(0x0210, 0x0208, 24)
    ops_nopin = [("W", 0x0001)] + [("W", w) for w in d_nopin] + [("R", 5 + 3 * 24)]
    exp_nopin = [0x0010, 0x0008, 0x0033, 0x001B, 0x0018]
    for i in range(24):
        exp_nopin += [u16(0x0010 - 4 * i), u16(v1_01[i]), u16(v2_nopin[i])]
    tests.append(("OP01_D8_200_NO_PIN", ops_nopin, exp_nopin, 1, ops_nopin))

    # OP01 exact val2 clamp boundaries ([-128 = 0xFF80, +896 = 0x0380])
    for label, d8, d7, exp_v2 in [
        ("OP01_V2_CLAMP_M129", 0x0000, 0xFF7F, 0xFF80),
        ("OP01_V2_CLAMP_M128", 0x0000, 0xFF80, 0xFF80),
        ("OP01_V2_CLAMP_M127", 0x0000, 0xFF81, 0xFF81),
        ("OP01_V2_CLAMP_037F", 0x037F, 0x0000, 0x037F),
        ("OP01_V2_CLAMP_0380", 0x0380, 0x0000, 0x0380),
        ("OP01_V2_CLAMP_0381", 0x0381, 0x0000, 0x0380),
    ]:
        dc = list(base_op01)
        dc[7], dc[8], dc[15] = d7, d8, 0x7FFF
        ops_c = [("W", 0x0001)] + [("W", w) for w in dc] + [("R", 8)]
        exp_c = [d7, u16(mul_m(d7, 0x7FFF)), 0x0033, 0x0032, 0x0001, 0x0010, u16(-29), exp_v2]
        tests.append((label, ops_c, exp_c, 1, ops_c))

    # OP0D (21 inputs)
    ops_0d = [("W", 0x000D)] + [("W", w) for w in base_op01[:21]] + [("R", 11)]
    tests.append(("OP0D_HEAD", ops_0d, exp_01[:11], 1, None))

    # 10. OP0F shading (non-zero w1 fog lerp + e6=0x8000 skip + cnt=0 skip + 0x8001 split)
    e6 = 0x001F
    sh_pairs = [(0x4000, 0x7FFF), (0x2000, 0x03E0), (0x6000, 0x7C00), (0x0000, 0x3DEF)]
    ops_0f = [("W", 0x000F), ("W", e6)] + [("W", w) for w in base_op01] + [("R", 5)]
    ops_0f_orig = [("W", 0x000F), ("W", e6), ("T", 20)] + [("W", w) for w in base_op01] + [("R", 5)]
    exp_0f = [0x0010, 0x0008, 0x0033, 0x001B, 0x0018]
    for w0, w1 in sh_pairs:
        ops_0f += [("W", w0), ("W", w1), ("R", 1)]
        ops_0f_orig += [("W", w0), ("T", 10), ("W", w1), ("T", 25), ("R", 1)]
        exp_0f.append(ref_op0f_shade(w0, w1, e6))
    ops_0f += [("R", 72), ("W", 0x8001), ("W", 0x0008), ("W", 0x0010), ("W", 0x0020)]
    ops_0f += [("W", 0x2FAF), ("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("R", 5)]
    ops_0f_orig += [("R", 72), ("W", 0x8001), ("W", 0x0008), ("W", 0x0010), ("W", 0x0020)]
    ops_0f_orig += [("W", 0x2FAF), ("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("R", 5)]
    exp_0f += exp_01[5:] + [0x0040, 0x0017, 0x0033, 0x0012, 0x0009]
    tests.append(("OP0F_SHADE_SPLIT", ops_0f, exp_0f, 1, ops_0f_orig))

    # OP0F with e6=0x8000 (daytime track: skips shading entirely!)
    ops_0f_day = [("W", 0x000F), ("W", 0x8000)] + [("W", w) for w in base_op01] + [("R", 5 + 72)]
    ops_0f_day += [("W", 0x8000), ("R", 1)]
    ops_0f_day_orig = [("W", 0x000F), ("W", 0x8000), ("T", 20)] + [("W", w) for w in base_op01] + [("R", 5 + 72), ("W", 0x8000), ("T", 50), ("R", 1)]
    tests.append(("OP0F_E6_SKIP", ops_0f_day, exp_01 + [0xFFFF], 1, ops_0f_day_orig))

    # OP0F with cnt=0 and e6=0x001F (skips shading AND triplets!)
    # Note: d[1]=h_acc (0x33), d[2]=prev_y (0x30), d[15]=0x7FFF -> out3=0x32 -> cnt=max(0, 0x30-0x32)=0
    d_cnt0 = list(base_op01)
    d_cnt0[1] = 0x0033
    d_cnt0[2] = 0x0030
    d_cnt0[15] = 0x7FFF
    ops_0f_c0 = [("W", 0x000F), ("W", 0x001F)] + [("W", w) for w in d_cnt0] + [("R", 5), ("W", 0x8000), ("R", 1)]
    ops_0f_c0_orig = [("W", 0x000F), ("W", 0x001F), ("T", 20)] + [("W", w) for w in d_cnt0] + [("R", 5), ("W", 0x8000), ("T", 50), ("R", 1)]
    tests.append(("OP0F_CNT0_SKIP", ops_0f_c0, [0x0010, 0x000F, 0x0033, 0x0032, 0x0000, 0xFFFF], 0, ops_0f_c0_orig))

    # OP0F with 0x8001 split on final slice immediately followed by 0x8000
    ops_0f_s8 = [("W", 0x000F), ("W", 0x8000)] + [("W", w) for w in base_op01] + [("R", 5 + 72)]
    ops_0f_s8 += [("W", 0x8001), ("W", 0x0008), ("W", 0x0010), ("W", 0x0020), ("W", 0x8000), ("R", 1)]
    ops_0f_s8_orig = ops_0f_s8[:2] + [("T", 20)] + ops_0f_s8[2:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP0F_SPLIT_THEN_8000", ops_0f_s8, exp_01 + [0xFFFF], 1, ops_0f_s8_orig))

    # 11. OP07 2-segment + OP10 shading (non-zero w1 fog lerp + e6=0x8000 skip)
    op07_17 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0010, 0x00C0, 0x457B, 0x0030, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    ops_07 = [("W", 0x0007)] + [("W", w) for w in op07_17] + [("R", 3 + 3 * 3)]
    ops_07 += [("W", 0x2FAF), ("W", 0x0003), ("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("R", 9)]
    exp_07_s1 = [0x0000, 0x0030, 0x0003]
    v1_7 = dda_q14(-29, -114, 3)
    v2_7 = dda_q14(0x0190, 0x0180, 3)
    for i in range(3):
        exp_07_s1 += [u16(0x0010 - 4 * i), u16(v1_7[i]), u16(v2_7[i])]
    exp_07_s2 = [0x0000, 0x0003, 0x002D, 0x0004, u16(-114), 0x0180, 0x0000, u16(-114), 0x0180]
    tests.append(("OP07_2SEG", ops_07, exp_07_s1 + exp_07_s2, 1, None))

    e6_10 = 0x7FFF
    sh_pairs_10 = [(0x2000, 0x0000), (0x4000, 0x0000), (0x6000, 0x0000), (0x7FFF, 0x1234)]
    ops_10 = [("W", 0x0010), ("W", e6_10)] + [("W", w) for w in op07_17] + [("R", 3)]
    ops_10_orig = [("W", 0x0010), ("W", e6_10), ("T", 20)] + [("W", w) for w in op07_17] + [("R", 3)]
    exp_10 = [0x0000, 0x0030, 0x0003]
    for w0, w1 in sh_pairs_10:
        ops_10 += [("W", w0), ("W", w1), ("R", 1)]
        ops_10_orig += [("W", w0), ("T", 10), ("W", w1), ("T", 25), ("R", 1)]
        exp_10.append(ref_op0f_shade(w0, w1, e6_10))
    tests.append(("OP10_SHADE", ops_10, exp_10, 0, ops_10_orig))

    ops_10_day = [("W", 0x0010), ("W", 0x8000)] + [("W", w) for w in op07_17] + [("R", 3 + 9)]
    ops_10_day_orig = [("W", 0x0010), ("W", 0x8000), ("T", 20)] + [("W", w) for w in op07_17] + [("R", 3 + 9)]
    tests.append(("OP10_E6_SKIP", ops_10_day, exp_07_s1, 1, ops_10_day_orig))

    # 12. Differential tests for 32-bit Q16.16 road integrator, d[3] clip,
    #     0x8001 split velocity override, and OP08 top-clamp/scale.
    # 12a. OP01 3-segment quadratic integrator with non-zero d[11..21] and w1/w2/w3
    q_base01 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0180, 0x00C0, 0xC000, 0xFFFE, 0x4000, 0x0003, 0x457B,
        0xFE80, 0xC000, 0xFFF5, 0x0240, 0xFD80, 0x0012,
    ]
    ops_q01 = (
        [("W", 0x0001)] + [("W", w) for w in q_base01]
        + [("R", 5 + 75)]
        + [("W", w) for w in (0x3000, 0xFF40, 0x0180, 0xFFF0)]
        + [("R", 5 + 24)]
        + [("W", w) for w in (0x2000, 0x0000, 0x0000, 0x0000)]
        + [("R", 5)]
    )
    # Use real dsp4.rom golden headers from black-box GHDL probe (task-4139)
    exp_q01_h = (
        [0x0005, 0x0002, 0x0031, 0x001A, 0x0019]
        + [0x0006, 0x0002, 0x0032, 0x0012, 0x0008]
        + [0x0008, 0x0002, 0x0032, 0x000C, 0x0006]
    )
    # Check headers + first/last triplets of seg1 & seg2 via a compact reference
    # Actually compare exact stream against real dsp4.rom in --original!
    def q01_ref(d, segs):
        def add32_q88(lo, hi, q):
            v = ((s16(q) << 8) & 0xFFFFFFFF)
            t = (((hi << 16) | lo) + v) & 0xFFFFFFFF
            return t & 0xFFFF, (t >> 16) & 0xFFFF
        def add32_p(plo, phi, vlo, vhi):
            t = (((phi << 16) | plo) + ((vhi << 16) | vlo)) & 0xFFFFFFFF
            return t & 0xFFFF, (t >> 16) & 0xFFFF
        xlo, xhi = d[17], u16(d[7] + d[18])
        ylo, yhi = (d[16] << 8) & 0xFF00, u16(d[1] + (s16(d[16]) >> 8))
        yvlo, yvhi = d[11], d[12]
        xvlo, xvhi = d[13], d[14]
        yvlo, yvhi = add32_q88(yvlo, yvhi, d[19])
        xvlo, xvhi = add32_q88(xvlo, xvhi, d[20])
        sc = d[15]
        py = s16(d[2]); raw_y = s16(d[2]); d3 = s16(d[3]); xa = u16(d[9]); pp = s16(d[10])
        v1 = s16(d[4] - d[5]); v1_off = s16(d[21]); v2 = s16(d[8] + d[7])
        out = []
        for si, seg in enumerate(segs):
            if si > 0:
                sc, w1, w2, w3 = seg
                xlo, xhi = add32_p(xlo, xhi, xvlo, xvhi)
                ylo, yhi = add32_p(ylo, yhi, yvlo, yvhi)
                yvlo, yvhi = add32_q88(yvlo, yvhi, w1)
                xvlo, xvhi = add32_q88(xvlo, xvhi, w2)
                v1_off = s16(w3)
            o0 = xhi; o1 = mul_m(xhi, sc)
            o2 = yhi; o3 = mul_m(yhi, sc)
            cnt = 0 if (si == 0 and py >= 0 and o3 < 0) else max(0, py - o3)
            clip = 0
            if cnt > 0 and o3 < d3:
                clip = d3 - o3
                cnt = max(0, py - d3)
            out += [u16(o0), u16(o1), u16(o2), u16(o3), u16(cnt)]
            cp = mul_m(d[10], sc)
            raw = raw_y - o3
            tv1 = s16(v1 + raw - (pp - cp))
            tv2 = s16(d[8] + o1)
            if cnt > 0:
                bot_skip = max(0, raw_y - py)
                d1 = dda_q14(v1 + v1_off, tv1 + v1_off, raw)
                d2 = dda_q14(v2, tv2, raw)
                for i in range(cnt):
                    idx = bot_skip + clip + i
                    out += [u16(xa - 4 * i), u16(d1[idx] - clip), u16(clamp_u8(d2[idx], -128, 0x0380))]
                xa = u16(xa - 4 * cnt)
                py = d3 if clip > 0 else o3
            v1 = tv1; v2 = tv2; pp = cp; raw_y = o3
        return out
    _ = exp_q01_h
    exp_q01 = q01_ref(q_base01, [None, (0x3000, 0xFF40, 0x0180, 0xFFF0), (0x2000, 0, 0, 0)])[:114]
    tests.append(("OP01_QUAD_3SEG", ops_q01, exp_q01, 1, ops_q01))

    # 12b. OP0D 3-segment quadratic integrator (Q8.8 d[17] and d[18..20])
    ops_q0d = (
        [("W", 0x000D)] + [("W", w) for w in q_base01[:21]]
        + [("R", 5 + 75)]
        + [("W", w) for w in (0x3000, 0xFF40, 0x0180, 0xFFF0)]
        + [("R", 5 + 24)]
        + [("W", w) for w in (0x2000, 0x0000, 0x0000, 0x0000)]
        + [("R", 5)]
    )
    q0d_eq = list(q_base01)
    q0d_eq[17] = (q_base01[17] << 8) & 0xFF00
    q0d_eq[18] = u16(s16(q_base01[17]) >> 8)
    q0d_eq[19], q0d_eq[20], q0d_eq[21] = q_base01[18], q_base01[19], q_base01[20]
    exp_q0d = q01_ref(q0d_eq, [None, (0x3000, 0xFF40, 0x0180, 0xFFF0), (0x2000, 0, 0, 0)])[:114]
    tests.append(("OP0D_QUAD_3SEG", ops_q0d, exp_q0d, 1, ops_q0d))

    # 12c. OP0F 0x8001 split with negative a and b across 2 subsequent segments
    ops_spn = (
        [("W", 0x000F), ("W", 0x8000)] + [("W", w) for w in q_base01]
        + [("R", 5 + 75)]
        + [("W", 0x8001), ("W", 0x457B), ("W", 0xFFF0), ("W", 0xFFE0)]
        + [("W", 0x5000), ("W", 0), ("W", 0), ("W", 0), ("R", 5)]
        + [("W", 0x5000), ("W", 0), ("W", 0), ("W", 0), ("R", 5)]
    )
    ops_spn_orig = ops_spn[:2] + [("T", 20)] + ops_spn[2:]
    exp_spn = q01_ref(q_base01, [None])[:5 + 75] + [0xFFD5, 0xFFE5, 0x0032, 0x001F, 0x0000, 0xFFB5, 0xFFD1, 0x0033, 0x001F, 0x0000]
    tests.append(("OP0F_SPLIT_NEG", ops_spn, exp_spn, 1, ops_spn_orig))

    # 12d. OP01 d[3] top-scanline clip + seg-1 negative out3 -> cnt=0
    d_clip = list(base_op01); d_clip[3] = 0x0020
    ops_clip = [("W", 0x0001)] + [("W", w) for w in d_clip] + [("R", 5 + 19 * 3)]
    exp_clip = q01_ref(d_clip, [None])
    tests.append(("OP01_CLIP_D3", ops_clip, exp_clip, 2, ops_clip))

    d_neg = list(base_op01); d_neg[1] = 0xFFFE; d_neg[2] = 0x0010; d_neg[15] = 0x4000
    ops_neg = [("W", 0x0001)] + [("W", w) for w in d_neg] + [("R", 5), ("W", 0x8000), ("R", 1)]
    ops_neg_orig = ops_neg[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP01_S1_NEG_O3", ops_neg, [0x0010, 0x0008, 0xFFFE, 0xFFFF, 0x0000, 0xFFFF], 0, ops_neg_orig))

    # 12d2. OP01 hill cnt==0 bottom-skip (1 and 2 consecutive off-screen segments)
    d_h1 = list(base_op01)
    d_h1[1], d_h1[2], d_h1[7], d_h1[15] = 0x0040, 0x0033, 0x0020, 0x7FFF
    ops_h1 = [("W", 0x0001)] + [("W", w) for w in d_h1] + [("R", 5)] + [("W", 0x457B), ("W", 0), ("W", 0), ("W", 0)] + [("R", 5 + 17 * 3)]
    tests.append(("OP01_HILL_1C0", ops_h1, q01_ref(d_h1, [None, (0x457B, 0, 0, 0)]), 2, ops_h1))

    d_h2 = list(base_op01)
    d_h2[1], d_h2[2], d_h2[7], d_h2[15] = 0x0060, 0x0033, 0x0020, 0x7FFF
    ops_h2 = (
        [("W", 0x0001)] + [("W", w) for w in d_h2] + [("R", 5)]
        + [("W", 0x5800), ("W", 0), ("W", 0), ("W", 0), ("R", 5)]
        + [("W", 0x2FAF), ("W", 0), ("W", 0), ("W", 0), ("R", 5 + 16 * 3)]
    )
    tests.append(("OP01_HILL_2C0", ops_h2, q01_ref(d_h2, [None, (0x5800, 0, 0, 0), (0x2FAF, 0, 0, 0)]), 2, ops_h2))

    # 12e. OP08 INIT[36] scale + unclamped INIT[41..44] + LP[2] < INIT[28] (0xFF5B) clamp
    i45_sc = mk_i45(i39=0x0000, i41=0x00C0, i42=0x00C0, i43=0x0000, i44=0x0000)
    i45_sc[36] = 0x4000
    ops_8s = [("W", 0x0008)] + [("W", w) for w in i45_sc] + [("R", 1)]
    ops_8s += [("W", w) for w in (0x4000, 0, 0x002F, 0x0010, 0x002E, 0, 0, 0, 0)]
    ops_8s += [("R", 1 + 2 * 4 + 1 + 2 * 5), ("W", 0x8000), ("R", 1)]
    # start: l1 = 0x81 + mul_m(0xC0, 0x4000) = 0x81 + 0x60 = 0xE1, r1 = 0x7F + 0x60 = 0xDF
    b1l_s = dda_q14(0xE1, 0x71, 4, pre_step=True)
    b1r_s = dda_q14(0xDF, 0x6F, 4, pre_step=True)
    b2l_s = dda_q14(0x81, 0x71, 5, pre_step=True)
    b2r_s = dda_q14(0x7F, 0x6F, 5, pre_step=True)
    exp_8s = [0xDFE1, 4]
    for i in range(4):
        lv = 0x71 if i == 3 else b1l_s[i]
        rv = 0x6F if i == 3 else b1r_s[i]
        exp_8s += [0x035C - 4 * i, (rv << 8) | lv]
    exp_8s += [5]
    for i in range(5):
        lv = 0x71 if i == 4 else b2l_s[i]
        rv = 0x6F if i == 4 else b2r_s[i]
        exp_8s += [0x035E - 4 * i, (rv << 8) | lv]
    exp_8s += [0x0000]
    ops_8s_orig = ops_8s[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP08_SCALE_INIT36", ops_8s, exp_8s, 1, ops_8s_orig))

    # 13a. OP01 negative d[7] (crossing 0 via X_vel) and d[7]=0x012C val2 page offset
    d_n7 = list(base_op01)
    d_n7[7] = 0xFFEC
    d_n7[14] = 0x0040
    d_n7[15] = 0x7FFF
    s_n7 = [None, (0x5A00, 0, 0, 0), (0x4400, 0, 0, 0)]
    exp_n7 = q01_ref(d_n7, s_n7)
    ops_n7 = (
        [("W", 0x0001)] + [("W", w) for w in d_n7] + [("R", 5 + 1 * 3)]
        + [("W", w) for w in (0x5A00, 0, 0, 0)] + [("R", 5 + 15 * 3)]
        + [("W", w) for w in (0x4400, 0, 0, 0)] + [("R", 5 + 8 * 3)]
        + [("W", 0x8000), ("R", 1)]
    )
    ops_n7_orig = ops_n7[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP01_D7_NEG_VAL2", ops_n7, exp_n7 + [0xFFFF], 1, ops_n7_orig))

    d_p3 = list(base_op01)
    d_p3[7] = 0x012C
    d_p3[15] = 0x7FFF
    s_p3 = [None, (0x5A00, 0, 0, 0), (0x4400, 0, 0, 0)]
    exp_p3 = q01_ref(d_p3, s_p3)
    ops_p3 = (
        [("W", 0x0001)] + [("W", w) for w in d_p3] + [("R", 5 + 1 * 3)]
        + [("W", w) for w in (0x5A00, 0, 0, 0)] + [("R", 5 + 15 * 3)]
        + [("W", w) for w in (0x4400, 0, 0, 0)] + [("R", 5 + 8 * 3)]
        + [("W", 0x8000), ("R", 1)]
    )
    ops_p3_orig = ops_p3[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP01_D7_POS300_VAL2", ops_p3, exp_p3 + [0xFFFF], 1, ops_p3_orig))

    # 13b. OP07 negative d[7] + varying transient d[16] across 4 segments
    def q07_ref(d, segs):
        py = s16(d[2]); raw_y = s16(d[2]); d3 = s16(d[3]); xa = u16(d[9]); pp = s16(d[10])
        v1 = s16(d[4] - d[5]); v2 = s16(d[8] + d[7])
        out = []
        for sc, d12, d13, d14, d15, d16 in segs:
            o1 = s16(d14 + mul_m(d15, sc))
            o3 = s16(d12 + mul_m(d13, sc))
            cnt = max(0, py - o3)
            clip = 0
            if cnt > 0 and o3 < d3:
                clip = d3 - o3
                cnt = max(0, py - d3)
            out += [u16(o1), u16(o3), u16(cnt)]
            cp = mul_m(d[10], sc)
            raw = raw_y - o3
            tv1 = s16(v1 + raw - (pp - cp))
            tv2 = s16(d[8] + o1)
            if cnt > 0:
                bot_skip = max(0, raw_y - py)
                d1 = dda_q14(v1 + s16(d16), tv1 + s16(d16), raw)
                d2 = dda_q14(v2, tv2, raw)
                for i in range(cnt):
                    idx = bot_skip + clip + i
                    out += [u16(xa - 4 * i), u16(d1[idx] - clip), u16(clamp_u8(d2[idx], -128, 0x0380))]
                xa = u16(xa - 4 * cnt)
                py = d3 if clip > 0 else o3
            v1 = tv1; v2 = tv2; pp = cp; raw_y = o3
        return out

    d7_base = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0xFFEC,
        0x0180, 0x0300, 0x00C0, 0x457B, 0x0030, 0x0000, 0x0000, 0x0000, 0x0008,
    ]
    segs_07 = [
        (0x457B, 0x0030, 0x0000, 0x0000, 0x0000, 0x0008),
        (0x3000, 0x002B, 0x0000, 0x0000, 0x0000, 0x0004),
        (0x2500, 0x0026, 0x0000, 0x0000, 0x0000, 0xFFF8),
        (0x2000, 0x0022, 0x0000, 0x0000, 0x0000, 0x0000),
    ]
    ops_07t = [("W", 0x0007)] + [("W", w) for w in d7_base] + [("R", 3 + 3 * 3)]
    for sc, d12, d13, d14, d15, d16 in segs_07[1:]:
        n_rows = {0x3000: 5, 0x2500: 5, 0x2000: 4}[sc]
        ops_07t += [("W", w) for w in (sc, d12, d13, d14, d15, d16)] + [("R", 3 + n_rows * 3)]
    exp_07t = q07_ref(d7_base, segs_07)
    tests.append(("OP07_10_D7_TRANSIENT_D16", ops_07t, exp_07t, 1, ops_07t))

    # 13c. OP08 N==0 slice must still update L1/R1 and L2/R2 targets
    i45_n0 = mk_i45(i39=0x0000)
    lp_n0 = [0x4000, 0, 0x0033, 0x0010, 0x0033, 0x0040, 0x0050, 0x0060, 0x0070]
    lp_n1 = [0x0000, 0, 0x002F, 0x0010, 0x002E, 0, 0, 0, 0]
    ops_8n0 = [("W", 0x0008)] + [("W", w) for w in i45_n0] + [("R", 1)]
    ops_8n0 += [("W", w) for w in lp_n0] + [("R", 2)]
    ops_8n0 += [("W", w) for w in lp_n1] + [("R", 1 + 2 * 4 + 1 + 2 * 5), ("W", 0x8000), ("R", 1)]
    b1l_n0 = dda_q14(0x91, 0x71, 4, pre_step=True)
    b1r_n0 = dda_q14(0x97, 0x6F, 4, pre_step=True)
    b2l_n0 = dda_q14(0xA1, 0x71, 5, pre_step=True)
    b2r_n0 = dda_q14(0xA7, 0x6F, 5, pre_step=True)
    exp_8n0 = [0x7F81, 0x0000, 0x0000, 4]
    for i in range(4):
        lv = 0x71 if i == 3 else b1l_n0[i]
        rv = 0x6F if i == 3 else b1r_n0[i]
        exp_8n0 += [0x035C - 4 * i, (rv << 8) | lv]
    exp_8n0 += [5]
    for i in range(5):
        lv = 0x71 if i == 4 else b2l_n0[i]
        rv = 0x6F if i == 4 else b2r_n0[i]
        exp_8n0 += [0x035E - 4 * i, (rv << 8) | lv]
    exp_8n0 += [0x0000]
    ops_8n0_orig = ops_8n0[:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP08_FIRST_N0_STATE", ops_8n0, exp_8n0, 1, ops_8n0_orig))

    # 13d. OP09 attr = w10 + s0 (carry + flip) and List 1/2 left X-clip using h3
    ops_9x = [("W", 0x0003), ("W", 0x0005), ("W", 0x0009)] + [("W", w) for w in hdr_r]
    orig_9x = list(ops_9x)
    # 5-word roadside segment: w2=0x80 -> dx=-0x80 -> x=s2; y=0x39+0x08=0x41; w6=0x20FF
    for lst in (ops_9x, orig_9x):
        lst += [("W", x) for x in (0x0040, 0x4000, 0x0080, 0x0008, 0x0000, 0x0000, 0x20FF)]
    add_sp(ops_9x, orig_9x, 0x0012, 0x0000, 0xFFF7, 1)  # List1 x=-9 -> clipped (h3=7)
    add_sp(ops_9x, orig_9x, 0x0012, 0x0000, 0xFFF8, 4)  # List1 x=-8 -> emits, attr=0x2111
    ops_9x.append(("W", 0x0000)); orig_9x.append(("W", 0x0000))
    add_sp(ops_9x, orig_9x, 0x0012, 0x0000, 0xFFFF, 1)  # List2 x=-1 -> clipped (h3=7)
    add_sp(ops_9x, orig_9x, 0x0012, 0x0000, 0x0000, 4)  # List2 x=0  -> emits, attr=0x2111
    ops_9x.append(("W", 0x0000)); orig_9x.append(("W", 0x0000))
    # 5-word roadside segment: w6=0x6000, s0=0x4012 -> attr=0xA012
    for lst in (ops_9x, orig_9x):
        lst += [("W", x) for x in (0x0040, 0x4000, 0x0000, 0x0008, 0x0000, 0x0000, 0x6000)]
    add_sp(ops_9x, orig_9x, 0x4012, 0x0000, 0x0000, 4)  # List1 x=0x80 -> emits, attr=0xA012
    ops_9x += [("W", 0x0000), ("W", 0x0000)]
    orig_9x += [("W", 0x0000), ("W", 0x0000)]
    # 0x9000 car segment: w10=0x30FF, s0=0x0012 -> attr=0x3111
    car_x = [("W", x) for x in (0x0028, 0x9000, 0x0000, 0x0033, 0x0020, 0x0010, 0x0010, 0x4000, 0x0030)]
    ops_9x += car_x + [("R", 1), ("W", 0xFFF0), ("W", 0x30FF)]
    orig_9x += car_x + [("T", 30), ("R", 1), ("W", 0xFFF0), ("W", 0x30FF)]
    add_sp(ops_9x, orig_9x, 0x0012, 0x0000, 0x0000, 4)  # List1 x=0x90, y=0x41, attr=0x3111
    ops_9x += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("R", 1), ("W", 0x0006), ("R", 16)]
    orig_9x += [("W", 0x0000), ("W", 0x0000), ("W", 0x0000), ("W", 0x8000), ("T", 30), ("R", 1), ("W", 0x0006), ("T", 30), ("R", 16)]
    exp_9x = [
        0x0000,
        0x0001, 0x41F8, 0x2111, 0x0000,
        0x0000,
        0x0001, 0x4100, 0x2111, 0x0000,
        0x0001, 0x4180, 0xA012, 0x0000,
        0x0020,
        0x0001, 0x4190, 0x3111, 0x0000,
        0xFFFF,
        0x00A3,
    ] + [0] * 15
    tests.append(("OP09_ATTR_ADD_XCLIP", ops_9x, exp_9x, 0, orig_9x))

    # 13e. OP0F cnt==0 state updates (out3==prev_y and mid-road cnt==0) + OP10 cnt==0
    d_c0e = [
        0x0000, 0x0034, 0x0033, 0xFF5B, 0x00BF, 0x00DC, 0x0000, 0x0000,
        0x0180, 0x0350, 0x00C0, 0x0000, 0x0000, 0x0000, 0x0000, 0x7FFF,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    def q01_c0_ref(d, segs):
        xlo, xhi = d[17], u16(d[7] + d[18])
        ylo, yhi = (d[16] << 8) & 0xFF00, u16(d[1] + (s16(d[16]) >> 8))
        yvlo, yvhi = d[11], d[12]; xvlo, xvhi = d[13], d[14]
        sc = d[15]; py = s16(d[2]); raw_y = s16(d[2]); d3 = s16(d[3]); xa = u16(d[9]); pp = s16(d[10])
        v1 = s16(d[4] - d[5]); v2 = s16(d[8] + d[7])
        out = []
        for si, seg in enumerate(segs):
            if si > 0:
                sc, w1, w2, w3 = seg
                t = (((xhi << 16) | xlo) + ((xvhi << 16) | xvlo)) & 0xFFFFFFFF
                xlo, xhi = t & 0xFFFF, (t >> 16) & 0xFFFF
                t = (((yhi << 16) | ylo) + ((yvhi << 16) | yvlo)) & 0xFFFFFFFF
                ylo, yhi = t & 0xFFFF, (t >> 16) & 0xFFFF
            o0 = xhi; o1 = mul_m(xhi, sc); o2 = yhi; o3 = mul_m(yhi, sc)
            cnt = 0 if (si == 0 and py >= 0 and o3 < 0) else max(0, py - o3)
            out += [u16(o0), u16(o1), u16(o2), u16(o3), u16(cnt)]
            cp = mul_m(d[10], sc)
            raw = raw_y - o3
            tv1 = s16(v1 + raw - (pp - cp))
            tv2 = s16(d[8] + o1)
            if cnt > 0:
                bot_skip = max(0, raw_y - py)
                d1 = dda_q14(v1, tv1, raw)
                d2 = dda_q14(v2, tv2, raw)
                for i in range(cnt):
                    idx = bot_skip + i
                    out += [u16(xa - 4 * i), u16(d1[idx]), u16(clamp_u8(d2[idx], -128, 0x0380))]
                xa = u16(xa - 4 * cnt); py = o3
            v1 = tv1; v2 = tv2; pp = cp; raw_y = o3
        return out

    ops_c0e = (
        [("W", 0x000F), ("W", 0x8000)] + [("W", w) for w in d_c0e] + [("R", 5)]
        + [("W", 0x6000), ("W", 0), ("W", 0), ("W", 0), ("R", 5 + 12 * 3)]
        + [("W", 0x4000), ("W", 0), ("W", 0), ("W", 0), ("R", 5 + 13 * 3)]
        + [("W", 0x8000), ("R", 1)]
    )
    ops_c0e_orig = ops_c0e[:2] + [("T", 20)] + ops_c0e[2:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP0F_CNT0_EQ", ops_c0e, q01_c0_ref(d_c0e, [None, (0x6000, 0, 0, 0), (0x4000, 0, 0, 0)]) + [0xFFFF], 1, ops_c0e_orig))

    d_mid = [
        0x0000, 0x0033, 0x0033, 0xFF5B, 0x00BF, 0x00DC, 0x0000, 0x0000,
        0x0180, 0x0350, 0x00C0, 0x0000, 0x0000, 0x0000, 0x0020, 0x6000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    ops_mid = (
        [("W", 0x000F), ("W", 0x8000)] + [("W", w) for w in d_mid] + [("R", 5 + 13 * 3)]
        + [("W", 0x6800), ("W", 0), ("W", 0), ("W", 0), ("R", 5)]
        + [("W", 0x4000), ("W", 0), ("W", 0), ("W", 0), ("R", 5 + 13 * 3)]
        + [("W", 0x8000), ("R", 1)]
    )
    ops_mid_orig = ops_mid[:2] + [("T", 20)] + ops_mid[2:-1] + [("T", 50), ("R", 1)]
    tests.append(("OP0F_CNT0_MID", ops_mid, q01_c0_ref(d_mid, [None, (0x6800, 0, 0, 0), (0x4000, 0, 0, 0)]) + [0xFFFF], 2, ops_mid_orig))

    d10_c0 = [
        0x0000, 0x0033, 0x0033, 0xFF5B, 0x00BF, 0x00DC, 0x0000, 0x0000,
        0x0180, 0x0350, 0x00C0, 0x7FFF, 0x0033, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    ops_10c0 = (
        [("W", 0x0010), ("W", 0x8000)] + [("W", w) for w in d10_c0] + [("R", 3)]
        + [("W", 0x457B), ("W", 0x001B), ("W", 0), ("W", 0), ("W", 0), ("W", 0), ("R", 3 + 24 * 3)]
        + [("W", 0x8000), ("R", 1)]
    )
    ops_10c0_orig = ops_10c0[:2] + [("T", 20)] + ops_10c0[2:-1] + [("T", 50), ("R", 1)]
    cp_10 = mul_m(0x00C0, 0x457B)
    v1_10_s = s16(-29 - 0x00C0 + 0x00C0)  # s0 o3==py updates prev_p = mul_m(0xC0, 0x7FFF)=0xBF
    v1_10_s = s16(-29 - 0x00C0 + mul_m(0x00C0, 0x7FFF))
    v1_10_t = s16(v1_10_s + 24 - (mul_m(0x00C0, 0x7FFF) - cp_10))
    d1_10 = dda_q14(v1_10_s, v1_10_t, 24)
    exp_10c0 = [0x0000, 0x0033, 0x0000, 0x0000, 0x001B, 0x0018]
    for i in range(24):
        exp_10c0 += [u16(0x0350 - 4 * i), u16(d1_10[i]), 0x0180]
    exp_10c0.append(0xFFFF)
    tests.append(("OP10_CNT0_EQ", ops_10c0, exp_10c0, 1, ops_10c0_orig))

    return tests


def check_results(suite, got_all, label: str) -> int:
    ok = bad = 0
    for (name, _ops, exp, tol, _), got in zip(suite, got_all):
        if len(got) != len(exp):
            bad += 1
            print(f"FAIL [{label}] {name}: len exp={len(exp)} got={len(got)}")
            print(f"  exp={[f'{x:04X}' for x in exp[:16]]}")
            print(f"  got={[f'{x:04X}' for x in got[:16]]}")
            continue
        mx = 0
        for a, b in zip(exp, got):
            if a == b:
                continue
            if name.startswith("OP08_"):
                dh = abs(((a >> 8) & 0xFF) - ((b >> 8) & 0xFF))
                dl = abs((a & 0xFF) - (b & 0xFF))
                mx = max(mx, dh, dl)
            else:
                mx = max(mx, abs(s16(a) - s16(b)))
        if mx <= tol:
            ok += 1
        else:
            bad += 1
            print(f"FAIL [{label}] {name}: max_err={mx} (tol={tol})")
            diffs = [(i, f"{a:04X}", f"{b:04X}") for i, (a, b) in enumerate(zip(exp, got)) if a != b]
            print(f"  first diffs: {diffs[:10]}")
    print(f"[{label}] {ok}/{ok+bad} PASSED ({bad} failed)")
    return 0 if bad == 0 else 1


def test_cycle_budgets(prog: list[int], data: list[int]) -> int:
    """Assert every critical unpolled TG3000 7.60 MHz gap stays within budget.

    Budgets are DSP cycles (at 7.60 MHz, 0.353862 DSP cyc per SNES master clock).
    We add +1 cycle slack for wait_rqm() checking RQM after write_word/read_word's
    single trailing step().
    """
    checks: list[tuple[str, int, int]] = []  # (name, measured_cyc, budget_cyc)

    def chk(name: str, cyc: int, budget: int):
        checks.append((name, cyc, budget))

    # 1. OP00 multiply (cmd->a: 10, a->b: 6, b->lo: 10, lo->hi: 6, hi->done: 6)
    #    Use realistic FastROM gaps between inputs so each step measures true
    #    post-RQM=0 latency rather than 0-cycle host overlap with housekeeping.
    def xfer_after(sim, kind, val=0, gap=12):
        sim.wait_rqm()
        for _ in range(gap):
            sim.step()
        if kind == "W":
            sim.dr = val & 0xFFFF
            sim.rqm = 0
        else:
            sim.rqm = 0
        c = 0
        while sim.rqm == 0 and c < 500:
            sim.step()
            c += 1
        return c

    for tag, a, b in [("norm", 0x1234, 0x0010), ("m0_1", 0x0003, 0x4001), ("edge", 0x8000, 0x8000)]:
        sim = DSP4Sim(prog, data)
        sim.read_word()
        c_a = xfer_after(sim, "W", 0x0000, gap=0)
        c_b = xfer_after(sim, "W", a, gap=10)
        c_lo = xfer_after(sim, "W", b, gap=12)
        c_hi = xfer_after(sim, "R", gap=11)
        c_dn = xfer_after(sim, "R", gap=6)
        checks.append((f"OP00_{tag}_cmd->a", c_a - 1, 10))
        checks.append((f"OP00_{tag}_a->b", c_b - 1, 6))
        checks.append((f"OP00_{tag}_b->lo", c_lo - 1, 10))
        checks.append((f"OP00_{tag}_lo->hi", c_hi - 1, 6))
        checks.append((f"OP00_{tag}_hi->done", c_dn - 1, 6))

    # 1b. OP11 nibble packer (cmd->w0: 14, w[i]->w[i+1]: 6, w3->out: 20)
    sim = DSP4Sim(prog, data)
    sim.read_word()
    c_11_w0 = xfer_after(sim, "W", 0x0011, gap=0)
    c_11_rest = [xfer_after(sim, "W", w, gap=22) for w in (0x1000, 0x2000, 0x3000, 0x4000)]
    checks.append(("OP11_cmd->w0", c_11_w0 - 1, 14))
    checks.append(("OP11_w0->w1", c_11_rest[0] - 1, 6))
    checks.append(("OP11_w1->w2", c_11_rest[1] - 1, 6))
    checks.append(("OP11_w2->w3", c_11_rest[2] - 1, 6))
    checks.append(("OP11_w3->out", c_11_rest[3] - 1, 20))

    # 2. OP06 OAM high table (cmd->w0: 20, w[i]->w[i+1]: 12)
    sim = DSP4Sim(prog, data)
    sim.read_word()
    sim.write_word(0x0006)
    _, c0 = sim.read_word()
    c_rest = max(sim.read_word()[1] for _ in range(15))
    chk("OP06_cmd->w0", c0, 20)
    chk("OP06_w->w_max", c_rest, 12)

    # 3. OP08 read_seq 45 init words (back-to-back STA $8000 = 12) + 0x8000->0x0000 (12) + batch loops
    sim = DSP4Sim(prog, data)
    sim.read_word()
    sim.write_word(0x0008)
    i45 = (
        [0x00FF] * 4 + [0x0000] * 4 + [0x00A6] * 4 + [0x00A5] * 2 + [0x00A7] * 2
        + [0x0081, 0x007F, 0x0081, 0x007F]
        + [0x035C, 0x035C, 0x035E, 0x035E]
        + [0x0033, 0x0033, 0x0033, 0x0033]
        + [0xFF5B] * 4 + [0x2FC8, 0x0034, 0xFF5C, 0x0035, 0x7FFF]
        + [0x0000, 0x0033, 0x0000, 0x0033, 0x0010, 0x0020, 0x0030, 0x0040]
    )
    c_in = [sim.write_word(w) for w in i45]
    chk("OP08_init_cmd->i0", c_in[0], 14)
    chk("OP08_init_max_w->w", max(c_in[1:]), 12)
    sim.read_word()  # start word (polled at 01:8773)
    for w in [0, 0, 0x2F, 0x10, 0x2E, 0, 0, 0, 0]:
        sim.write_word(w)
    sim.read_word()  # n1 (polled at 01:89f5)
    c_g1_max = c_g2_max = 0
    # Measure OP08 fast-loop post-RQM=0 latencies with realistic 6-cyc host read gaps
    for i in range(4):
        ca = xfer_after(sim, "R", gap=6)   # consumes addr -> measures until data ready
        c_g1_max = max(c_g1_max, ca - 1)
        cd = xfer_after(sim, "R", gap=6)   # consumes data -> measures until next addr ready
        if i < 3:
            c_g2_max = max(c_g2_max, cd - 1)
    checks.append(("OP08_loop_addr->data", c_g1_max, 10))
    checks.append(("OP08_loop_data->addr", c_g2_max, 25))
    sim.read_word()  # n2
    for _ in range(5):
        sim.read_word()
        sim.read_word()
    sim.write_word(0x8000)
    _, c_end = sim.read_word()
    chk("OP08_8000->0000", c_end, 6)

    # 4. OP09 w8->ret_2a (6) + sub_oam_emit burst (16)
    sim = DSP4Sim(prog, data)
    sim.read_word()
    sim.write_word(0x0009)
    hdr0 = [0x003C, 0x0039, 0x0000, 0x0000, 0x0078, 0x0004, 0x006C]
    c_h = [sim.write_word(w) for w in hdr0]
    chk("OP09_cmd->H0", c_h[0], 14)
    chk("OP09_hdr_max_w->w", max(c_h[1:]), 12)
    seg = [0x006C, 0x9000, 0x0010, 0x0033, 0x0033, 0x0040, 0x0040, 0x1D4C]
    for w in seg:
        sim.write_word(w)
    c_2a = xfer_after(sim, "W", 0x0040, gap=12)
    checks.append(("OP09_w8->ret_2a", c_2a - 1, 6))
    sim.read_word()  # consume ret_2a
    sim.write_word(0x0005)
    sim.write_word(0x1002)
    sim.write_word(0x0010)
    sim.write_word(0x0020)
    sim.write_word(0x0030)
    sim.read_word()  # 0001 (polled)
    _, cyx = sim.read_word()
    _, cattr = sim.read_word()
    chk("OP09_oam_0001->yx", cyx, 16)
    chk("OP09_oam_yx->attr", cattr, 16)

    # 5. OP0A c->out0 (33) and out->out (18)
    sim = DSP4Sim(prog, data)
    sim.read_word()
    sim.write_word(0x000A)
    sim.write_word(0x4000)
    sim.write_word(0x1234)
    ca0 = xfer_after(sim, "W", 0x5678, gap=24)
    ca_rest = max(xfer_after(sim, "R", gap=22) for _ in range(3))
    checks.append(("OP0A_c->out0", ca0 - 1, 33))
    checks.append(("OP0A_out->out", ca_rest - 1, 18))

    # 6. OP0F header d[21]->out0 (37), out->out (25), shade w1->shaded (27), emit loop (12/24/36)
    sim = DSP4Sim(prog, data)
    sim.read_word()
    sim.write_word(0x000F)
    sim.write_word(0x001F)
    base_op01 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0010, 0x00C0, 0x0000, 0x0000, 0x0000, 0x0000, 0x457B,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    for w in base_op01:
        sim.write_word(w)
    _, ch0 = sim.read_word()
    ch_rest = max(sim.read_word()[1] for _ in range(3))
    sim.read_word()  # cnt (polled at 03:d006)
    chk("OP0F_d21->out0", ch0, 37)
    chk("OP0F_out->out", ch_rest, 25)
    c_sh_max = 0
    for w0, w1 in [(0x4000, 0x7FFF), (0x2000, 0x03E0), (0x6000, 0x7C00), (0x0000, 0x3DEF)]:
        sim.write_word(w0)
        sim.write_word(w1)
        _, cs = sim.read_word()
        c_sh_max = max(c_sh_max, cs)
    chk("OP0F_w1->shaded", c_sh_max, 24)
    cx_v1 = cv1_v2 = cv2_x = 0
    for i in range(24):
        _, cx = sim.read_word()
        _, cv1 = sim.read_word()
        _, cv2 = sim.read_word()
        if i > 0:
            cv2_x = max(cv2_x, cx)
        cx_v1 = max(cx_v1, cv1)
        cv1_v2 = max(cv1_v2, cv2)
    chk("OP0F_emit_X->v1", cx_v1, 6)
    chk("OP0F_emit_v1->v2", cv1_v2, 12)
    chk("OP0F_emit_v2->X", cv2_x, 25)
    # Continuation segment w3 -> out0 must stay <= 37 cycles
    sim.write_word(0x3000)
    sim.write_word(0xFF40)
    sim.write_word(0x0180)
    sim.write_word(0xFFF0)
    _, cc0 = sim.read_word()
    cc_rest = max(sim.read_word()[1] for _ in range(3))
    chk("OP0F_cont_w3->out0", cc0, 37)
    chk("OP0F_cont_out->out", cc_rest, 25)

    bad = 0
    for name, cyc, budget in checks:
        # Note: read_word/write_word call step() once before next wait_rqm(), so +1 gives exact gap
        exact = cyc + 1
        ok = exact <= budget
        if not ok:
            bad += 1
        print(f"  {'OK  ' if ok else 'FAIL'} cycle {name:<24} {exact:2d} / {budget:2d} cyc")
    print(f"[cycles] {len(checks)-bad}/{len(checks)} PASSED ({bad} failed)")
    return 0 if bad == 0 else 1


def test_unpolled_tg3000_replay(prog: list[int], data: list[int]) -> int:
    """Strict cycle-accurate unpolled 65C816 bus replay matching TG3000 FastROM gaps.

    Every unpolled write/read steps exact DSP cycles WITHOUT polling RQM and asserts
    sim.rqm == 1 right before the bus transfer completes. A single late arm or overrun
    fails immediately.
    """
    failed = [0]
    checked = [0]

    class StrictReplay:
        def __init__(self, tag: str):
            self.tag = tag
            self.sim = DSP4Sim(prog, data)
            # Boot FFFF consumed by TG3000 before first command
            v, _ = self.sim.read_word()
            assert v == 0xFFFF

        def poll_read(self, label: str) -> int:
            v, _ = self.sim.read_word()
            return v

        def poll_write(self, val: int):
            self.sim.write_word(val)

        def uwrite(self, val: int, gap_cyc: int, label: str):
            for _ in range(gap_cyc):
                self.sim.step()
            checked[0] += 1
            if self.sim.rqm != 1:
                print(f"  FAIL replay [{self.tag}] W {val:04X} ({label}) after {gap_cyc} cyc: RQM=0 (pc={self.sim.pc:#x})")
                failed[0] += 1
                self.sim.wait_rqm()
            self.sim.dr = val & 0xFFFF
            self.sim.rqm = 0
            self.sim.step()

        def uread(self, gap_cyc: int, label: str, exp: int | None = None) -> int:
            for _ in range(gap_cyc):
                self.sim.step()
            checked[0] += 1
            if self.sim.rqm != 1:
                print(f"  FAIL replay [{self.tag}] R ({label}) after {gap_cyc} cyc: RQM=0 (pc={self.sim.pc:#x})")
                failed[0] += 1
                self.sim.wait_rqm()
            v = self.sim.dr
            self.sim.rqm = 0
            self.sim.step()
            if exp is not None and v != exp:
                print(f"  FAIL replay [{self.tag}] R ({label}): exp={exp:04X} got={v:04X}")
                failed[0] += 1
            return v

    base_op01 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0010, 0x00C0, 0x0000, 0x0000, 0x0000, 0x0000, 0x457B,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]
    op07_17 = [
        0x0000, 0x0033, 0x0033, 0xFFCB, 0x00BF, 0x00DC, 0x0010, 0x0010,
        0x0180, 0x0010, 0x00C0, 0x457B, 0x0030, 0x0000, 0x0000, 0x0000, 0x0000,
    ]

    # 1. OP0F 1P full screen (05:b533): both daytime (e4=0x8000) and night/fog (e4=0x001F) + 0x8001 + 0x8000
    for tag, e4 in [("OP0F_1P_day", 0x8000), ("OP0F_1P_fog", 0x001F)]:
        r = StrictReplay(tag)
        r.poll_write(0x000F)
        r.uwrite(e4, 20, "e4")
        r.uwrite(base_op01[0], 24, "d0")
        for i, w in enumerate(base_op01[1:], 1):
            r.uwrite(w, 12, f"d{i}")
        r.uread(34, "out0", 0x0010)
        r.uread(25, "out1", 0x0008)
        r.uread(25, "out2", 0x0033)
        r.uread(25, "out3", 0x001B)
        cnt = r.poll_read("cnt")
        assert cnt == 24
        if (e4 & 0x8000) == 0:
            for pi, (w0, w1) in enumerate([(0x4000, 0x7FFF), (0x2000, 0x03E0), (0x6000, 0x7C00), (0x0000, 0x3DEF)]):
                r.uwrite(w0, 20, f"sh{pi}_w0")
                r.uwrite(w1, 20, f"sh{pi}_w1")
                r.uread(29, f"sh{pi}_out", ref_op0f_shade(w0, w1, e4))
        # Replay unpolled triplet reads at tightened TG3000 FastROM gaps (6/18/28 cyc); wait first triplet X via poll ($c000 at 03:d0c3)
        for i in range(cnt):
            if i == 0:
                r.poll_read("t0_x")
            else:
                r.uread(28, f"t{i}_x")
            r.uread(6, f"t{i}_v1")
            r.uread(18, f"t{i}_v2")
        # 0x8001 split followed immediately by 0x8000 exit
        r.uwrite(0x8001, 24, "8001")
        r.uwrite(0x0008, 12, "off")
        r.uwrite(0x0010, 12, "a")
        r.uwrite(0x0020, 12, "b")
        r.uwrite(0x8000, 32, "8000")
        assert r.poll_read("ffff") == 0xFFFF

    # 2. OP10 1P full screen (05:b957): both daytime and fog
    for tag, e4 in [("OP10_1P_day", 0x8000), ("OP10_1P_fog", 0x7FFF)]:
        r = StrictReplay(tag)
        r.poll_write(0x0010)
        r.uwrite(e4, 20, "e4")
        r.uwrite(op07_17[0], 24, "d0")
        for i, w in enumerate(op07_17[1:], 1):
            r.uwrite(w, 12, f"d{i}")
        r.uread(34, "out1", 0x0000)
        r.uread(25, "out3", 0x0030)
        cnt = r.poll_read("cnt")
        assert cnt == 3
        if (e4 & 0x8000) == 0:
            for pi, (w0, w1) in enumerate([(0x2000, 0x0000), (0x4000, 0x0000), (0x6000, 0x0000), (0x7FFF, 0x1234)]):
                r.uwrite(w0, 20, f"sh{pi}_w0")
                r.uwrite(w1, 20, f"sh{pi}_w1")
                r.uread(29, f"sh{pi}_out", ref_op0f_shade(w0, w1, e4))
        for i in range(cnt):
            if i == 0:
                r.poll_read("t0_x")     # polled at 03:d98d
            else:
                r.uread(28, f"t{i}_x")
            r.uread(6, f"t{i}_v1")
            r.uread(18, f"t{i}_v2")
        r.uwrite(0x8000, 24, "8000")
        assert r.poll_read("ffff") == 0xFFFF

    # 3. OP0D tight caller (05:a8e2: cmd -> 22 -> d0..d20 -> out0..out3)
    r = StrictReplay("OP0D_tight")
    r.poll_write(0x000D)
    r.uwrite(base_op01[0], 22, "d0")
    for i, w in enumerate(base_op01[1:21], 1):
        r.uwrite(w, 12, f"d{i}")
    r.uread(34, "out0", 0x0010)
    r.uread(25, "out1", 0x0008)
    r.uread(25, "out2", 0x0033)
    r.uread(25, "out3", 0x001B)
    assert r.poll_read("cnt") == 24

    # 4. OP08 (01:8617: cmd -> 18 -> 45 init words at 12 cyc -> sw -> lp -> 17/31 cyc -> 8000 -> 12 -> 0000)
    r = StrictReplay("OP08_1P")
    r.poll_write(0x0008)
    i45 = (
        [0x00FF] * 4 + [0x0000] * 4 + [0x00A6] * 4 + [0x00A5] * 2 + [0x00A7] * 2
        + [0x0081, 0x007F, 0x0081, 0x007F]
        + [0x035C, 0x035C, 0x035E, 0x035E]
        + [0x0033, 0x0033, 0x0033, 0x0033]
        + [0xFF5B] * 4 + [0x2FC8, 0x0034, 0xFF5C, 0x0035, 0x7FFF]
        + [0x0000, 0x0033, 0x0000, 0x0033, 0x0010, 0x0020, 0x0030, 0x0040]
    )
    r.uwrite(i45[0], 18, "init0")
    for i, w in enumerate(i45[1:], 1):
        r.uwrite(w, 12, f"init{i}")
    assert r.poll_read("sw") == 0x9E90
    r.poll_write(0)                     # polled at 01:8790 before lp0
    for i, w in enumerate([0, 0x2F, 0x10, 0x2E, 0, 0, 0, 0], 1):
        r.uwrite(w, 12, f"lp{i}")
    n1 = r.poll_read("n1")
    assert n1 == 4
    for i in range(n1):
        if i == 0:
            r.uread(36, f"b1_{i}_a")    # 01:89fa..8a04: BEQ+NOP+NOP+DEY+BEQ+LDX (~36 cyc)
        else:
            r.uread(31, f"b1_{i}_a")
        r.uread(17, f"b1_{i}_d")
    n2 = r.poll_read("n2")
    assert n2 == 5
    for i in range(n2):
        if i == 0:
            r.uread(36, f"b2_{i}_a")
        else:
            r.uread(31, f"b2_{i}_a")
        r.uread(17, f"b2_{i}_d")
    r.uwrite(0x8000, 50, "8000")        # 01:8a45 STA + RTS + LDX/CPX/BEQ + LDA# + STA (~50 cyc)
    r.uread(6, "0000", 0x0000)          # 01:8869 STA $8000; LDA $8000 (6.4 cyc)
    assert r.poll_read("ffff") == 0xFFFF

    # 5. OP09 (02:cc8c + 02:bf66 + 02:cb89 + 02:de7d)
    r = StrictReplay("OP09_1P")
    r.poll_write(0x0009)
    hdr0 = [0x003C, 0x0039, 0x0000, 0x0000, 0x0078, 0x0004, 0x006C]
    r.uwrite(hdr0[0], 18, "h0")
    for i, w in enumerate(hdr0[1:], 1):
        r.uwrite(w, 12, f"h{i}")
    # Empty typ=0 segment (z -> 13 -> typ=0 -> 12 -> next z)
    r.uwrite(0x0020, 12, "z_empty")
    r.uwrite(0x0000, 13, "typ0")
    # Real 0x9000 segment
    r.uwrite(0x0028, 12, "z1")
    r.uwrite(0x9000, 13, "typ9000")
    for i, w in enumerate([0x0000, 0x0033, 0x0020, 0x0010, 0x0010, 0x4000, 0x0030]):
        r.uwrite(w, 12, f"w{i+2}")
    r.uread(6, "ret_2a", 0x0020)        # 02:cb89 STA $8000; LDA $8000 (6.4 cyc)
    r.uwrite(0xFFF0, 18, "w9")
    r.uwrite(0x3000, 12, "w10")
    # List 1 sprite (border + main)
    r.uwrite(0x0030, 12, "l1_s0")
    r.uwrite(0x0010, 12, "l1_s1")
    r.uwrite(0x0000, 12, "l1_s2")
    assert r.poll_read("l1_flag") == 0x0001
    r.uread(16, "l1_b_yx", 0x594C)
    r.uread(16, "l1_b_attr", 0x00EE)
    assert r.poll_read("l1_flag2") == 0x0001
    r.uread(16, "l1_m_yx", 0x514C)
    r.uread(16, "l1_m_attr", 0x3030)
    assert r.poll_read("l1_done") == 0x0000
    # List 1 end -> List 2 end (02:de7d: STZ; STZ back-to-back = 12 cyc!) -> seg end -> 8000
    r.uwrite(0x0000, 12, "end_l1")
    r.uwrite(0x0000, 12, "end_l2")
    r.uwrite(0x0000, 12, "end_seg")
    r.uwrite(0x8000, 18, "8000")
    assert r.poll_read("ffff") == 0xFFFF

    # 5b. OP09 5-word roadside-object segment (02:d934..d985 / 02:d9dd..da10)
    r = StrictReplay("OP09_roadside_5w")
    r.poll_write(0x0009)
    hdr_r = [0x0080, 0x0039, 0x0005, 0x0007, 0x0100, 0x0004, 0x006C]
    r.uwrite(hdr_r[0], 18, "h0")
    for i, w in enumerate(hdr_r[1:], 1):
        r.uwrite(w, 12, f"h{i}")
    r.uwrite(0x0040, 20, "z")
    r.uwrite(0x4000, 20, "typ_scale")
    r.uwrite(0x0020, 20, "w2")
    r.uwrite(0x0008, 16, "w3")
    r.uwrite(0x0008, 16, "w4")
    r.uwrite(0x0004, 26, "w5")
    r.uwrite(0x2000, 20, "w6")
    r.uwrite(0x0012, 12, "l1_s0")
    r.uwrite(0x0002, 12, "l1_s1")
    r.uwrite(0x0001, 12, "l1_s2")
    assert r.poll_read("l1_flag") == 0x0001
    r.uread(16, "l1_yx", 0x4565)
    r.uread(16, "l1_attr", 0x2012)
    assert r.poll_read("l1_done") == 0x0000
    r.uwrite(0x0000, 12, "end_l1")
    r.uwrite(0x0034, 12, "l2_s0")
    r.uwrite(0x0003, 12, "l2_s1")
    r.uwrite(0x0002, 12, "l2_s2")
    assert r.poll_read("l2_flag") == 0x0001
    r.uread(16, "l2_yx", 0x4666)
    r.uread(16, "l2_attr", 0x2034)
    assert r.poll_read("l2_done") == 0x0000
    r.uwrite(0x0000, 12, "end_l2")
    r.uwrite(0x0000, 12, "z0_empty")
    r.uwrite(0x0000, 12, "t0_empty")
    r.uwrite(0x0000, 12, "end_seg")
    r.uwrite(0x8000, 18, "8000")
    assert r.poll_read("ffff") == 0xFFFF

    # 6. OP00 (03:f14a, 02:f13b, 03:eddd, 03:f177, 05:c6ac), OP06 (02:ae19), OP0A (03:e8af, 01:f93d), OP0B (02:d8f7), OP11 (01:e728)
    r = StrictReplay("OP00_tight")
    r.poll_write(0x0000)
    r.uwrite(0x1234, 16, "a")
    r.uwrite(0x0010, 12, "b")
    r.uread(16, "lo", 0x2340)
    r.uread(12, "hi", 0x0001)
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP00_02f13b_long")
    r.poll_write(0x0000)
    r.uwrite(0x1234, 10, "a")           # 03:eddd STZ $8000; NOP; STA $8000 (10.6 cyc)
    r.uwrite(0x5678, 12, "b")
    r.uread(11, "lo", 0x0060)           # 02:f13b STA $308000; LDA $308000 (11.3 cyc end-of-lo)
    r.uread(8, "hi", 0x0626)
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP00_03f177_edge")
    r.poll_write(0x0000)
    r.uwrite(0x8000, 10, "a")
    r.uwrite(0x8000, 12, "b")
    r.uread(11, "lo", 0x0000)
    r.uread(6, "hi", 0x0000)            # 03:f177 BIT $8000; ADC $8000 (6.4 cyc)
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP00_05c6ac_discard")
    r.poll_write(0x0000)
    r.uwrite(0x1234, 12, "a")
    r.uwrite(0x5678, 12, "b")
    r.uwrite(0x9999, 12, "discard_lo")  # 05:c6ac STA $308000; CLC; ADC $308000
    r.uread(12, "hi", 0x0626)
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP11_01e728")
    r.poll_write(0x0011)
    r.uwrite(0x1000, 22, "w0")          # STA $308000; NOP; LDA dp; STA $308000 (22.6 cyc)
    r.uwrite(0x2000, 22, "w1")
    r.uwrite(0x3000, 22, "w2")
    r.uwrite(0x4000, 22, "w3")
    r.uread(40, "out", ref_op11(0x1000, 0x2000, 0x3000, 0x4000))
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP06_tight")
    r.poll_write(0x0006)
    r.uread(20, "oam0")
    for i in range(1, 16):
        r.uread(24, f"oam{i}")
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP0A_tight")
    r.poll_write(0x000A)
    r.uwrite(0x4000, 48, "a")
    r.uwrite(0x1234, 24, "b")
    r.uwrite(0x5678, 31, "c")
    exp_a = ref_op0a(0x4000, 0x1234, 0x5678)
    r.uread(31, "a0", exp_a[0])
    for i in range(1, 4):
        r.uread(22, f"a{i}", exp_a[i])  # 01:f93d LDA $308000; STA dp; NOP; LDA $308000 (22.6 cyc)
    assert r.poll_read("ffff") == 0xFFFF

    r = StrictReplay("OP0B_tight")
    r.poll_write(0x000B)
    r.uwrite(0x0010, 41, "x")
    r.uwrite(0x0020, 16, "y")
    r.uwrite(0x0030, 16, "attr")
    assert r.poll_read("flag") == 0x0001
    r.uread(16, "yx", 0x2010)
    r.uread(16, "attr", 0x0030)
    assert r.poll_read("ffff") == 0xFFFF

    print(f"[replay] {checked[0]-failed[0]}/{checked[0]} unpolled TG3000 transfers PASSED ({failed[0]} failed)")
    return 0 if failed[0] == 0 else 1


def run_python_sim() -> int:
    prog = dsp4_clean.build_program()
    data = dsp4_clean.build_data()
    suite = build_suite()
    got_all = []
    max_sp = 0
    for name, ops, _exp, _tol, _ in suite:
        sim = DSP4Sim(prog, data)
        try:
            got = sim.run_seq(ops)
        except Exception as e:
            print(f"ERR  [python] {name}: {e} (pc={sim.pc:#x}, steps={sim.steps}, rqm={sim.rqm})")
            return 1
        max_sp = max(max_sp, sim.max_sp)
        got_all.append(got)
    rc = check_results(suite, got_all, "python")
    print(f"max_sp = {max_sp}/4")
    if max_sp > 4:
        return 1
    rc_cyc = test_cycle_budgets(prog, data)
    rc_rep = test_unpolled_tg3000_replay(prog, data)
    return 0 if (rc == 0 and rc_cyc == 0 and rc_rep == 0) else 1


# ---------------------------------------------------------------------------
# GHDL testbench (VER="011", built-in + USE_USER_ROM 0 -> 1 -> 0 switch test)
# ---------------------------------------------------------------------------
TB_DSP4 = """
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

entity tb_dsp4 is
    generic (
        USE_USER : integer := 0;
        ROM_FILE : string := "user.vec";
        CMD_FILE : string := "cmds4.vec";
        OUT_FILE : string := "out4.vec"
    );
end tb_dsp4;

architecture sim of tb_dsp4 is
    signal clk : std_logic := '0';
    signal ce  : std_logic := '0';
    signal rst_n : std_logic := '0';
    signal a0 : std_logic := '0';
    signal di : std_logic_vector(7 downto 0) := (others => '0');
    signal do_sig : std_logic_vector(7 downto 0);
    signal cs_n, rd_n, wr_n : std_logic := '1';
    signal use_user_s : std_logic := '0';
    signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
    signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
    signal ld_wr : std_logic := '0';
    signal done : boolean := false;
begin
    clk <= not clk after 20 ns when not done else '0';
    use_user_s <= '1' when USE_USER /= 0 else '0';

    dut : entity work.DSPn
    port map(
        CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
        A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
        DP_ADDR => (others => '0'), DP_SEL => '0', VER => "011",
        USE_USER_ROM => use_user_s,
        ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
        SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
        SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
        SS_DI => (others => '0'), SS_DO => open
    );

    process
        file f_rom, f_cmd, f_out : text;
        variable l, ol : line;
        variable a16, d16, w16 : std_logic_vector(15 downto 0);
        variable op : character;
        variable n, c : integer;
        variable ok : boolean;

        procedure tick(en : std_logic) is
        begin
            ce <= en; wait until rising_edge(clk); ce <= '0'; wait until rising_edge(clk);
        end procedure;
        procedure sr_rd(variable v : out std_logic_vector(7 downto 0)) is
        begin
            cs_n <= '0'; a0 <= '1'; rd_n <= '0'; wr_n <= '1';
            tick('0'); tick('0'); v := do_sig; rd_n <= '1'; tick('0'); cs_n <= '1';
        end procedure;
        procedure dr_rd(variable v : out std_logic_vector(7 downto 0)) is
        begin
            cs_n <= '0'; a0 <= '0'; rd_n <= '0'; wr_n <= '1';
            tick('0'); tick('0'); v := do_sig; rd_n <= '1'; tick('0'); cs_n <= '1';
        end procedure;
        procedure dr_wr(v : std_logic_vector(7 downto 0)) is
        begin
            cs_n <= '0'; a0 <= '0'; di <= v; wr_n <= '0'; rd_n <= '1';
            tick('0'); tick('0'); wr_n <= '1'; tick('0'); cs_n <= '1';
        end procedure;
        procedure wait_rqm(max_t : integer; variable got : out boolean) is
            variable s : std_logic_vector(7 downto 0);
            variable k : integer := 0;
        begin
            got := false;
            loop
                sr_rd(s);
                if s(7) = '1' then got := true; exit; end if;
                exit when k >= max_t;
                tick('1'); k := k + 1;
            end loop;
        end procedure;
    begin
        rst_n <= '0'; ce <= '0'; wait until rising_edge(clk);
        if USE_USER /= 0 then
            file_open(f_rom, ROM_FILE, read_mode);
            while not endfile(f_rom) loop
                readline(f_rom, l); hread(l, a16); hread(l, d16);
                ld_addr <= a16(12 downto 0); ld_data <= d16; ld_wr <= '1';
                wait until rising_edge(clk);
            end loop;
            ld_wr <= '0'; file_close(f_rom);
        end if;
        rst_n <= '1';
        for i in 1 to 20 loop tick('1'); end loop;

        file_open(f_cmd, CMD_FILE, read_mode);
        file_open(f_out, OUT_FILE, write_mode);
        while not endfile(f_cmd) loop
            readline(f_cmd, l);
            next when l'length = 0;
            read(l, op);
            if op = 'K' then
                write(ol, string'("K")); write(ol, l.all); writeline(f_out, ol);
            elsif op = 'Z' then
                rst_n <= '0'; for i in 1 to 4 loop wait until rising_edge(clk); end loop;
                rst_n <= '1'; for i in 1 to 20 loop tick('1'); end loop;
            elsif op = 'W' then
                hread(l, w16); wait_rqm(4000, ok);
                if ok then
                    dr_wr(w16(7 downto 0)); tick('1'); dr_wr(w16(15 downto 8));
                    for i in 1 to 10 loop tick('1'); end loop;
                else
                    write(ol, string'("TOUT_W")); writeline(f_out, ol);
                end if;
            elsif op = 'T' then
                read(l, n); for i in 1 to n loop tick('1'); end loop;
            elsif op = 'R' then
                read(l, n); write(ol, string'("R"));
                for i in 1 to n loop
                    wait_rqm(4000, ok);
                    if ok then
                        dr_rd(w16(7 downto 0)); tick('1'); dr_rd(w16(15 downto 8)); tick('1');
                        write(ol, string'(" ")); hwrite(ol, w16);
                    else
                        write(ol, string'(" DEAD"));
                    end if;
                end loop;
                writeline(f_out, ol);
            end if;
        end loop;
        file_close(f_cmd); file_close(f_out);
        done <= true; wait;
    end process;
end sim;
"""

TB_SWITCH_DSP4 = """
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

entity tb_switch_dsp4 is
    generic (ROM_FILE : string := "user.vec");
end tb_switch_dsp4;

architecture sim of tb_switch_dsp4 is
    signal clk, ce, rst_n, a0, use_user, ld_wr : std_logic := '0';
    signal cs_n, rd_n, wr_n : std_logic := '1';
    signal di, do_sig : std_logic_vector(7 downto 0) := (others => '0');
    signal ld_addr : std_logic_vector(12 downto 0) := (others => '0');
    signal ld_data : std_logic_vector(15 downto 0) := (others => '0');
    signal done : boolean := false;
begin
    clk <= not clk after 20 ns when not done else '0';

    dut : entity work.DSPn
    port map(
        CLK => clk, CE => ce, RST_N => rst_n, ENABLE => '1',
        A0 => a0, DI => di, DO => do_sig, CS_N => cs_n, RD_N => rd_n, WR_N => wr_n,
        DP_ADDR => (others => '0'), DP_SEL => '0', VER => "011",
        USE_USER_ROM => use_user,
        ROM_LD_ADDR => ld_addr, ROM_LD_DATA => ld_data, ROM_LD_WR => ld_wr,
        SS_BUSY => '0', CA => (others => '0'), SS_RAM_A => (others => '0'),
        SS_RAM_WR => '0', SS_RAM_SEL => '0', SS_REGS_SEL => '0',
        SS_DI => (others => '0'), SS_DO => open
    );

    process
        file f_rom : text;
        variable l : line;
        variable a16, d16, w : std_logic_vector(15 downto 0);
        procedure tick(en : std_logic) is
        begin
            ce <= en; wait until rising_edge(clk); ce <= '0'; wait until rising_edge(clk);
        end procedure;
        procedure sr_rd(variable v : out std_logic_vector(7 downto 0)) is
        begin
            cs_n <= '0'; a0 <= '1'; rd_n <= '0'; wr_n <= '1';
            tick('0'); tick('0'); v := do_sig; rd_n <= '1'; tick('0'); cs_n <= '1';
        end procedure;
        procedure dr_rd(variable v : out std_logic_vector(7 downto 0)) is
        begin
            cs_n <= '0'; a0 <= '0'; rd_n <= '0'; wr_n <= '1';
            tick('0'); tick('0'); v := do_sig; rd_n <= '1'; tick('0'); cs_n <= '1';
        end procedure;
        procedure read_boot_word(variable v : out std_logic_vector(15 downto 0)) is
            variable s : std_logic_vector(7 downto 0);
        begin
            v := x"DEAD";
            for i in 1 to 2000 loop
                sr_rd(s);
                if s(7) = '1' then
                    dr_rd(v(7 downto 0)); tick('1'); dr_rd(v(15 downto 8)); tick('1');
                    exit;
                end if;
                tick('1');
            end loop;
        end procedure;
    begin
        -- Load user ROM (copy of clean DSP-4 with boot word patched to 0x1234)
        file_open(f_rom, ROM_FILE, read_mode);
        while not endfile(f_rom) loop
            readline(f_rom, l); hread(l, a16); hread(l, d16);
            ld_addr <= a16(12 downto 0); ld_data <= d16; ld_wr <= '1';
            wait until rising_edge(clk);
        end loop;
        ld_wr <= '0'; file_close(f_rom);
        -- Verify USE_USER_ROM 0 -> 1 -> 0 returns FFFF -> 1234 -> FFFF
        for phase in 0 to 2 loop
            if phase = 1 then use_user <= '1'; else use_user <= '0'; end if;
            rst_n <= '0'; for i in 1 to 4 loop wait until rising_edge(clk); end loop;
            rst_n <= '1'; for i in 1 to 20 loop tick('1'); end loop;
            read_boot_word(w);
            if phase = 1 then
                assert w = x"1234" report "SWITCH_DSP4 phase 1 expected 1234 got " & to_hstring(w) severity failure;
            else
                assert w = x"FFFF" report "SWITCH_DSP4 phase " & integer'image(phase) & " expected FFFF got " & to_hstring(w) severity failure;
            end if;
        end loop;
        report "SWITCH_DSP4_PASS" severity note;
        done <= true; wait;
    end process;
end sim;
"""


def _run_ghdl(original_path: Path | None) -> int:
    suite = build_suite()
    prog_clean = dsp4_clean.build_program()
    data_clean = dsp4_clean.build_data()

    with tempfile.TemporaryDirectory(prefix="dsp4_ghdl_") as tmpdir:
        tmp = Path(tmpdir)
        (tmp / "sim_ram.vhd").write_text(test_dsp1.SIM_RAM_VHD)
        (tmp / "DSPn.vhd").write_bytes((ROOT / "rtl/chip/DSP/DSPn.vhd").read_bytes())
        mif_dir = tmp / "rtl/chip/DSP"
        mif_dir.mkdir(parents=True, exist_ok=True)
        for fn in ["dsp1_clean_p.mif", "dsp1_clean_d.mif", "dsp2_clean_p.mif", "dsp2_clean_d.mif",
                   "dsp4_clean_p.mif", "dsp4_clean_d.mif", "st010_clean_p.mif", "st010_clean_d.mif"]:
            (mif_dir / fn).write_bytes((ROOT / "rtl/chip/DSP" / fn).read_bytes())
        (tmp / "tb_dsp4.vhd").write_text(TB_DSP4)
        (tmp / "tb_switch_dsp4.vhd").write_text(TB_SWITCH_DSP4)

        # Build vector file (use real-chip timing/echo drain when running --original)
        lines = []
        for name, ops, _exp, _tol, orig_ops in suite:
            seq = orig_ops if (original_path is not None and orig_ops is not None) else ops
            lines.append(f"K {name}")
            lines.append("Z")
            for kind, val in seq:
                if kind == "W":
                    lines.append(f"W {val:04X}")
                elif kind == "R":
                    lines.append(f"R {val}")
                elif kind == "T":
                    lines.append(f"T {val}")
        (tmp / "cmds4.vec").write_text("\n".join(lines) + "\n")

        user_vec = tmp / "user.vec"
        if original_path is not None:
            prog_o, data_o = test_dsp1.load_original_rom(original_path)
            test_dsp1.write_load_vec(user_vec, prog_o, data_o)
        else:
            synth_prog = list(prog_clean)
            ld_ffff = (0b11 << 22) | (0xFFFF << 6) | 0x6  # LD DR, 0xFFFF
            for idx, ins in enumerate(synth_prog):
                if ins == ld_ffff:
                    synth_prog[idx] = (0b11 << 22) | (0x1234 << 6) | 0x6
                    break
            test_dsp1.write_load_vec(user_vec, synth_prog, data_clean)

        cmd = (
            "ghdl -a --std=08 -frelaxed --workdir=/work /work/sim_ram.vhd /work/DSPn.vhd "
            "/work/tb_dsp4.vhd /work/tb_switch_dsp4.vhd && "
            "ghdl -e --std=08 -frelaxed --workdir=/work tb_dsp4 && "
            f"ghdl -r --std=08 -frelaxed --workdir=/work tb_dsp4 "
            f"-gUSE_USER={'1' if original_path is not None else '0'} "
            "-gROM_FILE=/work/user.vec -gCMD_FILE=/work/cmds4.vec -gOUT_FILE=/work/out4.vec "
            "--stop-time=500ms"
        )
        if original_path is None:
            cmd += (
                " && ghdl -e --std=08 -frelaxed --workdir=/work tb_switch_dsp4 && "
                "ghdl -r --std=08 -frelaxed --workdir=/work tb_switch_dsp4 "
                "-gROM_FILE=/work/user.vec --stop-time=5ms"
            )
        res = subprocess.run(
            ["nice", "-n", "19", "docker", "run", "--rm", "--cpus=1", "--memory=1g",
             "-v", f"{tmp}:/work", "-w", "/work", GHDL_IMAGE, "bash", "-lc", cmd],
            capture_output=True, text=True, check=False,
        )
        # Immediately remove temporary user.vec
        if user_vec.exists():
            user_vec.unlink()
        if res.returncode != 0:
            print(res.stdout[-2000:])
            print(res.stderr[-2000:], file=sys.stderr)
            return res.returncode

        out_map = {}
        cur = None
        for ln in (tmp / "out4.vec").read_text().splitlines():
            if ln.startswith("K "):
                cur = ln[2:].strip()
                out_map[cur] = []
            elif cur and ln.startswith("R "):
                out_map[cur].extend(int(t, 16) for t in ln.split()[1:])

        label = "ghdl-original" if original_path is not None else "ghdl-clean"
        got_all = [out_map.get(name, []) for name, _ops, _exp, _tol, _orig_ops in suite]
        rc = check_results(suite, got_all, label)
        if original_path is None:
            if "SWITCH_DSP4_PASS" not in res.stdout + res.stderr:
                print("FAIL: SWITCH_DSP4_PASS not seen")
                return 1
            print("SWITCH_DSP4_PASS")
        return rc


def main() -> int:
    if "--original" in sys.argv:
        idx = sys.argv.index("--original")
        if idx + 1 >= len(sys.argv):
            print("usage: test_dsp4.py --original PATH", file=sys.stderr)
            return 2
        return _run_ghdl(Path(sys.argv[idx + 1]))
    if "--ghdl" in sys.argv:
        return _run_ghdl(None)
    return run_python_sim()


if __name__ == "__main__":
    raise SystemExit(main())
