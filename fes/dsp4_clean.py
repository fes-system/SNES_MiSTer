#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate the clean open-source SNES DSP-4 program and data ROMs.

This module produces:
  - rtl/chip/DSP/dsp4_clean_p.mif  (2048 x 24-bit NEC uPD77C25 program ROM)
  - rtl/chip/DSP/dsp4_clean_d.mif  (1024 x 16-bit NEC uPD77C25 data ROM)

All Data ROM entries are computed analytically in Python:
  - 0x000..0x0FF: RECIP[k] = 0 if k == 0 else (0x4000 // k)
  - 0x100..0x3FF: 0x0000 (unused)

Implemented commands (16-bit DR dispatch, VER="011", DRC=0):
  - 0x0000: Signed 16x16 multiply -> (lo16, hi16), no trailing 0xFFFF
  - 0x0001: Road projection (22 inputs, 4-word continuation loop)
  - 0x0003: Select 1P sprite mode (no per-band sprite cap)
  - 0x0005: Reset OAM high table (OP06), sprite index, and 2P band counters
  - 0x0006: Read 16-word OAM high table
  - 0x0007: Secondary road projection (17 inputs, 6-word continuation loop)
  - 0x0008: HDMA window/edge generator (45 init words, 9-word loop)
  - 0x0009: Viewport/object sprite projector (7-word header, 0x9000 car/object
            segments, 5-word roadside-object segments, 2 sprite lists per
            segment: List 1 16x16 and List 2 8x8)
  - 0x000A: 4-lane signed-nibble linear interpolation * 48
  - 0x000B: OAM sprite emitter (Y visibility, 2P 16/band limit, X-MSB pack)
  - 0x000D: Road projection (21 inputs, same engine as 0x0001 without d[21])
  - 0x000E: Select 2P sprite mode (16 sprites per 8-scanline band)
  - 0x000F: Road projection + RGB555 4-pair fog lerp + 0x8001 split branch
  - 0x0010: Secondary road projection + RGB555 4-pair fog lerp
  - 0x0011: 4-nibble distance/bin packer (* 0x02AA >> 15 & 0xF)
  - 0x0013: Stream analytical reciprocal table (0x4000 // k)

Clean-room provenance and licences:
  - NEC uPD77C25 instruction encoding: derived from rtl/chip/DSP/DSPn.vhd in
    this repository (GPL-3.0-or-later).
  - Command set, parameter ordering, 16-bit I/O handshake, fixed-point DDA
    equations, sprite clipping, RGB555 fog lerp math, and unpolled 7.60 MHz
    cycle budgets: derived solely from 65C816 caller analysis of Top Gear 3000
    and black-box external DR/SR bus probing via GHDL (DSPn.vhd VER="011").
  - No original DSP-4 ROM dump, listing, or non-GPL emulator code was read,
    disassembled, or copied when writing this program.

Run without arguments to write both .mif files, or with --check to verify
that the checked-in .mif files match this generator.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_PROG = ROOT / "rtl/chip/DSP/dsp4_clean_p.mif"
OUT_DATA = ROOT / "rtl/chip/DSP/dsp4_clean_d.mif"

PROG_DEPTH = 2048
DATA_DEPTH = 1024

# ---------------------------------------------------------------------------
# NEC uPD77C25 Assembler matching rtl/chip/DSP/DSPn.vhd bit-for-bit
# ---------------------------------------------------------------------------
INSTR_OP = 0
INSTR_RT = 1
INSTR_JP = 2
INSTR_LD = 3

P_RAM = 0
P_IDB = 1
P_M = 2
P_N = 3

ALU_NOP = 0x0
ALU_OR = 0x1
ALU_AND = 0x2
ALU_XOR = 0x3
ALU_SUB = 0x4
ALU_ADD = 0x5
ALU_SBB = 0x6
ALU_ADC = 0x7
ALU_DEC = 0x8
ALU_INC = 0x9
ALU_CMP = 0xA
ALU_SHR1 = 0xB
ALU_SHL1 = 0xC
ALU_SHL2 = 0xD
ALU_SHL4 = 0xE
ALU_XCHG = 0xF

ACC_A = 0
ACC_B = 1

DPL_NOP = 0
DPL_INC = 1
DPL_DEC = 2
DPL_CLR = 3

SRC_TRB = 0x0
SRC_A = 0x1
SRC_B = 0x2
SRC_TR = 0x3
SRC_DP = 0x4
SRC_RP = 0x5
SRC_ROM = 0x6
SRC_SGN = 0x7
SRC_DR = 0x8      # reads DR and sets RQM=1
SRC_DRNF = 0x9    # reads DR without setting RQM
SRC_SR = 0xA
SRC_K = 0xD
SRC_L = 0xE
SRC_RAM = 0xF

DST_NON = 0x0
DST_A = 0x1
DST_B = 0x2
DST_TR = 0x3
DST_DP = 0x4
DST_RP = 0x5
DST_DR = 0x6      # writes DR and sets RQM=1
DST_SR = 0x7
DST_SO = 0x8
DST_K = 0xA
DST_KLR = 0xB
DST_KLM = 0xC
DST_L = 0xD
DST_TRB = 0xE
DST_RAM = 0xF

BR_JMP = 0x100
BR_CALL = 0x140

COND_CA = 0
COND_CB = 1
COND_ZA = 2
COND_ZB = 3
COND_SA0 = 8
COND_SB0 = 9
COND_DPL = 12
COND_RQM = 15


def encode_op(alu=ALU_NOP, acc=ACC_A, p=P_IDB, src=SRC_TRB, dst=DST_NON,
              dpl=DPL_NOP, dph=0, rp=0, ret=False):
    instr = INSTR_RT if ret else INSTR_OP
    return (
        ((instr & 3) << 22)
        | ((p & 3) << 20)
        | ((alu & 0xF) << 16)
        | ((acc & 1) << 15)
        | ((dpl & 3) << 13)
        | ((dph & 0xF) << 9)
        | ((rp & 1) << 8)
        | ((src & 0xF) << 4)
        | (dst & 0xF)
    )


def encode_ld(dst, imm):
    return (INSTR_LD << 22) | ((imm & 0xFFFF) << 6) | (dst & 0xF)


def encode_jp(brch, target=0):
    return (INSTR_JP << 22) | ((brch & 0x1FF) << 13) | ((target & 0x7FF) << 2)


def cond_brch(cond, polarity, dpl_neq=0):
    return (0b010 << 6) | ((cond & 0xF) << 2) | ((polarity & 1) << 1) | (dpl_neq & 1)


class Asm:
    def __init__(self):
        self.words: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, int, str]] = []

    @property
    def pc(self) -> int:
        return len(self.words)

    def label(self, name: str):
        if name in self.labels:
            raise ValueError(f"duplicate label: {name}")
        self.labels[name] = len(self.words)

    def op(self, alu=ALU_NOP, acc=ACC_A, p=P_IDB, src=SRC_TRB, dst=DST_NON,
           dpl=DPL_NOP, dph=0, rp=0, ret=False):
        self.words.append(encode_op(alu, acc, p, src, dst, dpl, dph, rp, ret))

    def ld(self, dst, imm):
        self.words.append(encode_ld(dst, imm))

    def jp(self, target: str):
        self.fixups.append((len(self.words), BR_JMP, target))
        self.words.append(0)

    def call(self, target: str):
        self.fixups.append((len(self.words), BR_CALL, target))
        self.words.append(0)

    def jcond(self, cond: int, polarity: int, target: str, dpl_neq: int = 0):
        self.fixups.append((len(self.words), cond_brch(cond, polarity, dpl_neq), target))
        self.words.append(0)

    def ret(self):
        self.op(ret=True)

    def finalize(self) -> list[int]:
        for idx, brch, target in self.fixups:
            if target not in self.labels:
                raise KeyError(f"unknown label: {target}")
            self.words[idx] = encode_jp(brch, self.labels[target])
        if len(self.words) > PROG_DEPTH:
            raise OverflowError(f"DSP-4 program too large: {len(self.words)} > {PROG_DEPTH}")
        return self.words + [0] * (PROG_DEPTH - len(self.words))


# ---------------------------------------------------------------------------
# Analytical Data ROM (1024 x 16-bit)
# ---------------------------------------------------------------------------
def build_data() -> list[int]:
    data = [0] * DATA_DEPTH
    for k in range(1, 256):
        data[k] = 0x4000 // k
    return data


# ---------------------------------------------------------------------------
# Internal Data RAM map (256 x 16-bit words)
# Page boundaries (0x?F -> 0x?0) matter: DPL_INC/DPL_DEC wrap only DP(3:0).
# ---------------------------------------------------------------------------
R_OAM_HI = 0x00     # 0x00..0x0F: OAM high table (OP06), single 16-word page
R_BAND_CNT = 0x10   # 0x10..0x2F: 2P 16-per-8-scanline band counters (OP0B)

R_MULTI = 0x30      # 0 = 1P (OP03), 1 = 2P (OP0E)
R_SPR_IDX = 0x31    # current OAM sprite index (0..127)
R_E6 = 0x32         # RGB555 fog/target color ($e6) for OP0F/OP10
R_MODE = 0x33       # road engine flags: bit0=is_op07, bit1=has_shade, bit2=has_d21

R_H0 = 0x34         # 0x34..0x3A: OP09 header h0..h6 (same page)
R_H1 = 0x35
R_H3 = 0x37
R_H4 = 0x38
R_H6 = 0x3A
R_9_W4 = 0x3B
R_9_W6 = 0x3C
R_9_W7 = 0x3D
R_9_W9 = 0x3E
R_9_W10 = 0x3F

# Shared scratch + OP0F/OP10 shading table (0x40..0x4F, single page)
R_SH_BASE = 0x40    # 0x40..0x45 consecutive: masks & pre-extracted e6 channels
R_MASK_R = 0x40     # 0x001F
R_E6_R = 0x41       # e6 & 0x001F
R_MASK_G = 0x42     # 0x03E0
R_E6_G = 0x43       # e6 & 0x03E0
R_MASK_B = 0x44     # 0x7C00
R_E6_B = 0x45       # e6 & 0x7C00
T0, T1, T2, T3 = 0x46, 0x47, 0x48, 0x49
T4, T5, T6, T7 = 0x4A, 0x4B, 0x4C, 0x4D
R_9_Z = 0x4E
R_9_YBOT = 0x4F

# Road projection engine state (0x50..0x7F)
R_D = 0x50          # 0x50..0x65: 22 input words (OP07 uses 0x50..0x60)
R_PREV_Y = 0x66
R_V2_BASE = 0x67    # fixed per-call val2 base: (d8+0x100 if d8>=0x100 else d8) - (d7 & 0xFF00)
R_V2_LO_CLAMP = 0x68  # 0xFF80 if d8 < 0 else 0x0000
R_SCALE = 0x69
R_X_ADDR = 0x6A
R_VAL1 = 0x6B
R_VAL2 = 0x6C
R_PREV_P = 0x6D
R_CNT = 0x6E
R_OUT1 = 0x6F

# DDA quads inside page 0x70..0x7F for 6-cycle DPL_INC/DPL_DEC stepping
R_V1_SLO = 0x70
R_V1_LO = 0x71
R_V1_HI = 0x72
R_V1_SHI = 0x73
R_V2_SLO = 0x74
R_V2_LO = 0x75
R_V2_HI = 0x76
R_V2_SHI = 0x77
R_OUT3 = 0x78
R_SHADE_CNT = 0x79
R_RECIP = 0x7A
R_CUR_P = 0x7B
R_D8 = 0x7C
R_D10 = 0x7D
R_V2_PIN = 0x7E     # 1 if d[8] >= 0x0200 (OP01 val2 pinned to 0x0380)
R_FIRST_SEG = 0x7F

# OP08 HDMA window/edge generator state (0x80..0xCF)
R8_INIT = 0x80      # 0x80..0x9F: INIT[0..31] (two 16-word pages)
R8_L1 = 0xA0
R8_R1 = 0xA1
R8_L2 = 0xA2
R8_R2 = 0xA3
R8_LP = 0xA4        # 0xA4..0xAC: LP[0..8] (single page)
R8_ADDR1 = 0xAD
R8_ADDR2 = 0xAE
R8_PY1 = 0xAF

# OP08 DDA quads inside page 0xB0..0xBF for 6-cycle DPL_INC/DPL_DEC stepping
R8_LSL = 0xB0
R8_LL = 0xB1
R8_LH = 0xB2
R8_LSH = 0xB3
R8_RSL = 0xB4
R8_RL = 0xB5
R8_RH = 0xB6
R8_RSH = 0xB7
R8_PY2 = 0xB8
R8_N = 0xB9
R8_TL = 0xBA
R8_TR = 0xBB
R8_IDX = 0xBC
R8_CADDR = 0xBD
R8_LO_L = 0xBE
R8_HI_L = 0xBF

R8_INIT_HI = 0xC0   # 0xC0..0xCC: INIT[32..44] (single page)
R8_LO_R = 0xCD
R8_HI_R = 0xCE
R8_BASE_FLAG = 0xCF # 0 = batch 1, 1 = batch 2

# 32-bit Q16.16 road integrator + clipping state (0xD0..0xDF, single page)
R_YPOS_LO = 0xD0    # consecutive quad: pos_lo, pos_hi, vel_lo, vel_hi
R_YPOS_HI = 0xD1
R_YVEL_LO = 0xD2
R_YVEL_HI = 0xD3
R_XPOS_LO = 0xD4    # consecutive quad: pos_lo, pos_hi, vel_lo, vel_hi
R_XPOS_HI = 0xD5
R_XVEL_LO = 0xD6
R_XVEL_HI = 0xD7
R_D3 = 0xD8         # top-scanline clip threshold d[3]
R_RAW_CNT = 0xD9    # unclipped prev_y - out3
R_CLIP_ROWS = 0xDA  # max(0, d[3] - out3)
R_SEG1_NEG = 0xDB   # 1 during segment 1 of OP01/OP0D/OP0F
R_W_ACC = R_XPOS_HI
R_H_ACC = R_YPOS_HI

# OP09 / OP0B / OP0A / OP11 state (0xE0..0xEF, single page)
R_OAM_X = 0xE0
R_OAM_Y = 0xE1
R_OAM_ATTR = 0xE2
R_OAM_SZ = 0xE3     # 0 (8x8) or 2 (16x16)
R_9_DX = 0xE4
R_9_DY = 0xE5
R_9_S0 = 0xE6
R_9_LIST = 0xE7     # 0 = List 1 (16x16), 1 = List 2 (8x8)
R_0A_A = 0xE8
R_0A_B = 0xE9
R_0A_C = 0xEA
R_0A_SH = 0xEB
R_11_ACC = 0xEC
R_C_7FFF = 0xED     # constant 0x7FFF (consecutive with R_C_8000 for DPL_INC)
R_C_8000 = 0xEE     # constant 0x8000


def build_program() -> list[int]:
    a = Asm()
    _uid = [0]

    def uid(prefix: str) -> str:
        _uid[0] += 1
        return f"{prefix}_{_uid[0]}"

    def dp(addr: int):
        a.ld(DST_DP, addr)

    def ld_a(addr: int):
        dp(addr)
        a.op(src=SRC_RAM, dst=DST_A)

    def ld_b(addr: int):
        dp(addr)
        a.op(src=SRC_RAM, dst=DST_B)

    def st_a(addr: int):
        dp(addr)
        a.op(src=SRC_A, dst=DST_RAM)

    def st_b(addr: int):
        dp(addr)
        a.op(src=SRC_B, dst=DST_RAM)

    def st_imm(addr: int, imm: int):
        dp(addr)
        a.ld(DST_RAM, imm & 0xFFFF)

    def mov(dst_addr: int, src_addr: int):
        ld_a(src_addr)
        st_a(dst_addr)

    def test_a():
        """Set Z/S0 flags from A without modifying A."""
        a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)

    def add_mem(addr: int):
        dp(addr)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)

    def sub_mem(addr: int):
        dp(addr)
        a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)

    def wait_in(dst=DST_A, set_rqm: bool = True):
        """Wait for host write (RQM==0), read DR leaving RQM=0."""
        if dst == DST_A and set_rqm:
            a.call("sub_wait_a")
            return
        if set_rqm:
            a.op(src=SRC_DR, dst=DST_NON)
        lbl = uid("wi")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=SRC_DRNF, dst=dst)

    def wait_in_inline(dst=DST_A, set_rqm: bool = True):
        """Inline wait for host write without call/ret overhead."""
        if set_rqm:
            a.op(src=SRC_DR, dst=DST_NON)
        lbl = uid("wii")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=SRC_DRNF, dst=dst)

    def send_inline(src=SRC_A):
        """Inline write src to DR (sets RQM=1), wait for host read (RQM==0)."""
        a.op(src=src, dst=DST_DR)
        lbl = uid("woi")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)

    def send_out_src(src=SRC_A):
        if src == SRC_A:
            a.call("sub_send_a")
        else:
            send_inline(src)

    def send_imm(imm: int):
        a.ld(DST_DR, imm & 0xFFFF)
        lbl = uid("woim")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)

    def add_imm_a(imm: int):
        a.ld(DST_B, imm & 0xFFFF)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)

    def sub_imm_a(imm: int):
        a.ld(DST_B, imm & 0xFFFF)
        a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)

    def and_imm_a(imm: int):
        a.ld(DST_B, imm & 0xFFFF)
        a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)

    def mul_m_ab(addr_a: int, addr_b: int, dst_addr: int | None = None):
        """A = (s16(addr_a) * s16(addr_b)) >> 15 (M)."""
        ld_a(addr_a)
        a.op(src=SRC_A, dst=DST_K)
        ld_a(addr_b)
        a.op(src=SRC_A, dst=DST_L)
        a.ld(DST_A, 0)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
        if dst_addr is not None:
            st_a(dst_addr)

    def asr8_mem(addr: int):
        """A = s16(RAM[addr]) >> 8 using multiplier (x & 0xFF00) * 0x0080 >> 15."""
        ld_a(addr)
        and_imm_a(0xFF00)
        a.op(src=SRC_A, dst=DST_K)
        a.ld(DST_L, 0x0080)
        a.ld(DST_A, 0)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)

    def dda_advance(slo_addr: int):
        """6-cycle 32-bit DDA advance inside a single 16-word page.
        Layout: [SLO, LO, HI, SHI] at slo_addr..slo_addr+3.
        Total with DP load = 7 cycles.
        """
        dp(slo_addr)
        a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_INC)              # A = SLO, DP = LO
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)                  # A = LO + SLO, CA set
        a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)              # RAM[LO] = A, DP = HI
        a.op(src=SRC_RAM, dst=DST_B, dpl=DPL_INC)              # B = HI, DP = SHI
        a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM, dpl=DPL_DEC)     # B = HI + SHI + CA, DP = HI
        a.op(src=SRC_B, dst=DST_RAM)                           # RAM[HI] = B

    def read_seq(base: int, count: int, set_rqm: bool = True, end_rqm: bool = False):
        """Read count host words into RAM[base..base+count-1] at 3 DSP cyc/word.

        Automatically splits ranges crossing 16-word RAM page boundaries because
        uPD77C25 DPL_INC wraps only DP(3:0). Unless end_rqm=True, uses SRC_DRNF
        on the very last word so RQM stays 0 until a real output word is emitted.
        """
        if count <= 0:
            return
        if set_rqm:
            a.op(src=SRC_DR, dst=DST_NON)
        cur = base
        rem = count
        while rem > 0:
            if rem == 1 and not end_rqm:
                dp(cur)
                lbl = uid("rsf")
                a.label(lbl)
                a.jcond(COND_RQM, 1, lbl)
                a.op(src=SRC_DRNF, dst=DST_RAM)
                break
            page_rem = 16 - (cur & 0xF)
            # Reserve the very last word for SRC_DRNF unless caller chains another read_seq
            chunk = min(rem if end_rqm else rem - 1, page_rem)
            dp(cur)
            if chunk == 1:
                lbl = uid("rs1")
                a.label(lbl)
                a.jcond(COND_RQM, 1, lbl)
                a.op(src=SRC_DR, dst=DST_RAM)
            else:
                a.ld(DST_B, chunk)
                lbl = uid("rseq")
                a.label(lbl)
                a.jcond(COND_RQM, 1, lbl)
                a.op(src=SRC_DR, dst=DST_RAM, dpl=DPL_INC, alu=ALU_DEC, acc=ACC_B)
                a.jcond(COND_ZB, 0, lbl)
            cur += chunk
            rem -= chunk

    def inline_clamp(val_addr: int, lo_addr: int, hi_addr: int, dst_reg=None):
        """Clamp RAM[val_addr] to [RAM[lo_addr], RAM[hi_addr]] -> A (and optional dst_reg).
        Requires hi_addr == lo_addr + 1 in the same 16-word RAM page.
        Clobbers A, B, DP.
        """
        assert hi_addr == lo_addr + 1 and (lo_addr & 0xF0) == (hi_addr & 0xF0)
        ld_a(val_addr)
        a.op(src=SRC_A, dst=DST_B)                             # B = v
        dp(lo_addr)                                            # DP = lo
        a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)                  # A = v - lo
        lo_lbl = uid("cl_lo")
        ok_lbl = uid("cl_ok")
        done_lbl = uid("cl_dn")
        a.jcond(COND_SA0, 1, lo_lbl)
        a.op(src=SRC_B, dst=DST_A, dpl=DPL_INC)                # A = v, DP = hi
        a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)                  # A = v - hi
        a.jcond(COND_SA0, 1, ok_lbl)
        a.op(src=SRC_RAM, dst=DST_A)                           # A = hi
        a.jp(done_lbl)
        a.label(lo_lbl)
        a.op(src=SRC_RAM, dst=DST_A)                           # A = lo
        a.jp(done_lbl)
        a.label(ok_lbl)
        a.op(src=SRC_B, dst=DST_A)                             # A = v
        a.label(done_lbl)
        if dst_reg is not None:
            a.op(src=SRC_A, dst=dst_reg)

    # =======================================================================
    # Reset & Main Dispatch (<= 10 DSP cycles from opcode RQM=0 to handler)
    # =======================================================================
    a.label("reset")
    a.ld(DST_SR, 0x0000)          # DRC=0 (16-bit), USF=0
    st_imm(R_MULTI, 0)
    st_imm(R_SPR_IDX, 0)
    st_imm(R_C_7FFF, 0x7FFF)
    st_imm(R_C_8000, 0x8000)
    a.call("sub_clear_oam")
    # Signal ready with DR=0xFFFF (TG3000 checks this 256 times at boot)
    a.jp("done_ffff")

    a.label("done_ffff")
    a.ld(DST_DR, 0xFFFF)          # set RQM=1 with DR=0xFFFF; dispatch waits RQM==0
    a.ld(DST_A, 0x0013)           # preload max opcode while waiting for host

    a.label("dispatch")
    a.jcond(COND_RQM, 1, "dispatch")
    a.op(src=SRC_DRNF, dst=DST_B) # B = opcode, RQM=0
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZB, 1, "cmd_00") # fast-path OP00 (cyc 4 << 10.6 budget)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)  # CA=1 iff unsigned B > 0x0013
    a.jcond(COND_CA, 1, "done_ffff")
    a.ld(DST_A, 0)                # patched below with label("jtab")
    a._jtab_ld_idx = len(a.words) - 1
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_SO)
    a.words.append(encode_jp(0))  # JP SO (OP_BRCH = 0)
    a.label("jtab")
    a.words[a._jtab_ld_idx] = encode_ld(DST_A, a.labels["jtab"])
    for op_id in range(0x14):
        tgt = {
            0x00: "cmd_00", 0x01: "cmd_01", 0x03: "cmd_03", 0x05: "cmd_05",
            0x06: "cmd_06", 0x07: "cmd_07", 0x08: "cmd_08", 0x09: "cmd_09",
            0x0A: "cmd_0A", 0x0B: "cmd_0B", 0x0D: "cmd_0D", 0x0E: "cmd_0E",
            0x0F: "cmd_0F", 0x10: "cmd_10", 0x11: "cmd_11", 0x13: "cmd_13",
        }.get(op_id, "done_ffff")
        a.jp(tgt)

    # =======================================================================
    # OP00: signed 16x16 multiply -> (lo16, hi16), no trailing 0xFFFF
    #   cmd -> a: 4 cyc (budget 10.6), a -> b: 1 cyc,
    #   b -> lo16: 8/9 cyc (budget 10.6), lo16 -> hi16: 2 cyc (budget 6.4)
    # =======================================================================
    a.label("cmd_00")
    a.op(src=SRC_DR, dst=DST_NON)          # RQM=1 for a
    dp(R_C_7FFF)
    a.label("c00_wa")
    a.jcond(COND_RQM, 1, "c00_wa")
    a.op(src=SRC_DR, dst=DST_K)            # K = a, RQM=1 for b
    a.ld(DST_B, 0)
    a.ld(DST_A, 0)
    a.label("c00_wb")
    a.jcond(COND_RQM, 1, "c00_wb")
    a.op(src=SRC_DRNF, dst=DST_L)          # 1: L = b, RQM=0
    # lo16 = ((M & 1) << 15) | ((N >> 1) & 0x7FFF); hi16 = s16(M) >> 1
    a.op(alu=ALU_OR, acc=ACC_B, p=P_N)     # 2: B = N
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)     # 3: A = M
    a.op(alu=ALU_SHR1, acc=ACC_B)          # 4: B = N >> 1
    a.op(alu=ALU_AND, acc=ACC_B, p=P_RAM)  # 5: B = (N >> 1) & 0x7FFF (DP = R_C_7FFF)
    a.op(alu=ALU_SHR1, acc=ACC_A, dpl=DPL_INC)  # 6: CA = M[0], A = hi16, DP = R_C_8000
    a.jcond(COND_CA, 0, "c00_noc")         # 7
    a.op(alu=ALU_OR, acc=ACC_B, p=P_RAM)   # 8: B |= 0x8000
    a.label("c00_noc")
    # For 0x8000*0x8000: N=0, M=0x8000 -> lo16 is already 0x0000; only hi16 (0xC000) becomes 0x0000.
    a.op(src=SRC_B, dst=DST_DR)            # 8 (M[0]=0) / 9 (M[0]=1): emit lo16
    # Precompute final hi16 -> TR while host consumes/discards lo16 (lo16->hi16 = 2 cyc!)
    a.op(src=SRC_A, dst=DST_TR)
    a.op(src=SRC_K, dst=DST_A)
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_RAM)  # DP is still R_C_8000
    a.jcond(COND_ZA, 0, "c00_wlo")
    a.op(src=SRC_L, dst=DST_A)
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 0, "c00_wlo")
    a.ld(DST_TR, 0x0000)
    a.label("c00_wlo")
    a.jcond(COND_RQM, 1, "c00_wlo")
    a.op(src=SRC_TR, dst=DST_DR)
    a.label("c00_whi")
    a.jcond(COND_RQM, 1, "c00_whi")
    a.jp("done_ffff")

    # =======================================================================
    # OP03 / OP0E: 1P / 2P mode select
    # =======================================================================
    a.label("cmd_03")
    st_imm(R_MULTI, 0)
    a.jp("done_ffff")

    a.label("cmd_0E")
    st_imm(R_MULTI, 1)
    a.jp("done_ffff")

    # =======================================================================
    # OP05: clear OAM high table, sprite_idx, and band counters
    # =======================================================================
    a.label("cmd_05")
    a.call("sub_clear_oam")
    a.jp("done_ffff")

    # =======================================================================
    # OP06: emit 16-word OAM high table (DPL_INC: 13 cyc to word 0, 3 cyc/word)
    # =======================================================================
    a.label("cmd_06")
    dp(R_OAM_HI)
    a.ld(DST_B, 16)
    a.label("c06_lp")
    a.op(src=SRC_RAM, dst=DST_DR, dpl=DPL_INC, alu=ALU_DEC, acc=ACC_B)
    a.label("c06_w")
    a.jcond(COND_RQM, 1, "c06_w")
    a.jcond(COND_ZB, 0, "c06_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP0B: OAM sprite emitter
    # =======================================================================
    a.label("cmd_0B")
    read_seq(R_OAM_X, 3)
    st_imm(R_OAM_SZ, 0)
    # Y visibility: [-7 .. 0xE8] or 0xEA (0xE9 clips!)
    ld_a(R_OAM_Y)
    add_imm_a(7)
    a.jcond(COND_SA0, 1, "c0b_clip")    # y < -7
    ld_a(R_OAM_Y)
    sub_imm_a(0xEB)
    a.jcond(COND_SA0, 0, "c0b_clip")    # y >= 0xEB
    ld_a(R_OAM_Y)
    sub_imm_a(0xE9)
    a.jcond(COND_ZA, 1, "c0b_clip")     # y == 0xE9
    # 2P mode band check: band = (y >> 3) & 31
    ld_a(R_MULTI)
    test_a()
    a.jcond(COND_ZA, 1, "c0b_ok")
    ld_a(R_OAM_Y)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    and_imm_a(0x1F)
    add_imm_a(R_BAND_CNT)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(src=SRC_A, dst=DST_TR)
    sub_imm_a(16)
    a.jcond(COND_SA0, 0, "c0b_clip")    # band_cnt >= 16
    a.op(src=SRC_TR, dst=DST_A)
    a.op(alu=ALU_INC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_RAM)        # DP is still band_addr
    a.label("c0b_ok")
    a.call("sub_oam_emit")
    a.jp("done_ffff")
    a.label("c0b_clip")
    send_imm(0x0000)
    a.jp("done_ffff")

    # =======================================================================
    # OP0A: 4-lane signed-nibble linear interpolation * 48
    #   Uses multiplier identity: (s16(x & 0xF000) * 0x0180) >> 15 == s4(x>>12) * 48
    #   R_0A_C (0xEA) holds 0xF000, consecutive with R_0A_SH (0xEB) for 0-cyc DPL step.
    #   c -> out0: ~24 cyc (budget 33), out -> out: <= 16 cyc (budget 18)
    # =======================================================================
    a.label("cmd_0A")
    st_imm(R_0A_C, 0xF000)
    wait_in_inline(DST_A, set_rqm=True); st_a(R_0A_A)
    wait_in_inline(DST_TR, set_rqm=True)   # TR = b
    wait_in_inline(DST_TRB, set_rqm=True)  # TRB = c
    dp(R_0A_C)                             # DP = 0xF000
    a.ld(DST_L, 0x0180)
    a.op(src=SRC_TR, dst=DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_K)             # K = b & 0xF000
    a.op(src=SRC_TRB, dst=DST_A)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)     # B = p0
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_K)             # K = c & 0xF000
    st_imm(R_0A_SH, 4)
    dp(R_0A_C)
    a.jp("c0a_common")

    a.label("c0a_lp")
    a.op(src=SRC_TRB, dst=DST_A)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)     # B = p
    a.op(alu=ALU_SHL4, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_TRB, alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_K)             # K = next c nibble
    a.label("c0a_common")
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)     # A = q
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_K)             # K = q - p
    dp(R_0A_A)
    a.op(src=SRC_RAM, dst=DST_L)           # L = a
    dp(R_0A_C)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_M)    # B = p + M
    a.op(src=SRC_B, dst=DST_DR)            # emit out
    # Hoist next lane's K=b_nibble and decrement R_0A_SH (0xEB) via DPL_INC/DEC
    a.ld(DST_L, 0x0180)
    a.op(src=SRC_TR, dst=DST_A)
    a.op(alu=ALU_SHL4, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_K, dpl=DPL_INC)  # DP = R_0A_SH (0xEB)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_DEC)  # DP = R_0A_C (0xEA)
    a.label("c0a_w")
    a.jcond(COND_RQM, 1, "c0a_w")
    a.jcond(COND_ZA, 0, "c0a_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP11: 4-nibble packer ((s16(v) * 0x02AA) >> 15) & 0xF (unrolled, early RQM)
    #   cmd -> w0: 11 cyc, w[i] -> w[i+1]: 1 cyc (budget 22.6 at 01:e728)
    # =======================================================================
    a.label("cmd_11")
    a.op(src=SRC_DR, dst=DST_NON)          # arm RQM=1 for w0 at cyc 11
    a.ld(DST_L, 0x02AA)
    st_imm(T0, 0x000F)
    st_imm(T1, 0xFFF0)
    a.ld(DST_A, 0)
    for idx in range(4):
        lbl = uid("c11w")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=(SRC_DR if idx < 3 else SRC_DRNF), dst=DST_K)
        if idx > 0:
            a.op(alu=ALU_SHL4, acc=ACC_A)
            dp(T1)
            a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
        a.ld(DST_B, 0)
        a.op(alu=ALU_OR, acc=ACC_B, p=P_M)
        dp(T0)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_RAM)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_DR)
    a.label("c11_wo")
    a.jcond(COND_RQM, 1, "c11_wo")
    a.jp("done_ffff")

    # =======================================================================
    # OP13: stream analytical reciprocal table 0x4000 // k (k=0..255)
    # =======================================================================
    a.label("cmd_13")
    a.ld(DST_B, 256)
    a.ld(DST_TR, 0)
    a.label("c13_lp")
    a.op(src=SRC_TR, dst=DST_RP)
    a.op(src=SRC_TR, dst=DST_A)
    a.op(alu=ALU_INC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_TR)
    a.op(src=SRC_ROM, dst=DST_DR, alu=ALU_DEC, acc=ACC_B)
    lbl = uid("c13w")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.jcond(COND_ZB, 0, "c13_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP09: viewport/object sprite projector (7-word hdr + segments)
    #   Uses NEC uPD77C25 early RQM arming (SRC_DR) on every unpolled write so
    #   z->typ (13.4 cyc), w10->s0, and List1->List2 (12.0 cyc) never drop words.
    #   Segment types:
    #     typ == 0x0000: empty segment (0 extra words)
    #     typ == 0x9000: 9-word car/object segment (w2..w8 -> ret_2a -> w9, w10)
    #     other typ:     5-word roadside-object segment (w2..w6; typ = scale)
    #   Each non-empty segment has 2 0x0000-terminated lists:
    #     List 1: 16x16 (R_OAM_SZ=2, border if y >= y_bot - 15)
    #     List 2:  8x8  (R_OAM_SZ=0, border if y >= y_bot - 7)
    #   y_bot = min(y_bot, h1 + z) monotonic
    # =======================================================================
    a.label("cmd_09")
    read_seq(R_H0, 7, end_rqm=True)       # leaves RQM=1 armed for first z
    mov(R_9_YBOT, R_H6)                  # monotonic hill-crest occlusion horizon
    a.label("c09_seg_lp")
    a.jcond(COND_RQM, 1, "c09_seg_lp")
    a.op(src=SRC_DR, dst=DST_A)          # z (arms RQM=1 at cyc 1 for typ; z==0 is valid!)
    st_a(R_9_Z)
    # Update monotonic horizon y_bot = min(y_bot, h1 + z) while RQM=1 is already armed
    ld_a(R_H1)
    add_mem(R_9_Z)
    st_a(T0)
    ld_b(R_9_YBOT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)  # y_bot - (h1 + z)
    a.jcond(COND_SB0, 1, "c09_yb_keep")
    mov(R_9_YBOT, T0)
    a.label("c09_yb_keep")
    dp(R_C_8000)                         # preload DP = 0x8000 while waiting for typ
    lbl = uid("c09t")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_A)        # typ without echoing 0x8000
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_XOR, acc=ACC_A, p=P_RAM)  # TR=typ, A=typ^0x8000
    a.jcond(COND_ZA, 1, "done_ffff")     # typ == 0x8000 exits OP09 regardless of z!
    a.op(src=SRC_DR, dst=DST_NON)        # arm RQM=1 at cyc 4 (<< 12 cyc!) for w2 or next z
    a.op(src=SRC_TR, dst=DST_A)          # A = typ
    st_a(R_9_W7)                         # save typ (= scale for 5-word roadside objects)
    test_a()
    a.jcond(COND_ZA, 1, "c09_seg_lp")    # typ == 0x0000: empty segment
    sub_imm_a(0x9000)
    a.jcond(COND_ZA, 1, "c09_car")       # typ == 0x9000: 9-word car/object segment
    # 5-word roadside-object segment (02:d934/d988/d9dd/da11/dc98):
    #   w2, w3, w4, w5, w6 -> dx = mul_m(w4, typ) - w2, dy = mul_m(w5, typ) + w3, attr_base = w6
    lbl = uid("c09r2")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_9_W6)   # w2 (arms RQM=1 for w3)
    lbl = uid("c09r3")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_9_W4)   # w3 (arms RQM=1 for w4)
    lbl = uid("c09r4")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_K)                 # K = w4 (arms RQM=1 for w5)
    ld_a(R_9_W7); a.op(src=SRC_A, dst=DST_L)    # L = typ (scale; kept in L for w5 too!)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    sub_mem(R_9_W6); st_a(R_9_DX)               # dx = mul_m(w4, typ) - w2
    lbl = uid("c09r5")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_K)                 # K = w5 (arms RQM=1 for w6; L is still typ!)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    add_mem(R_9_W4); st_a(R_9_DY)               # dy = mul_m(w5, typ) + w3
    lbl = uid("c09r6")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_9_W10)  # w6 = attr_base (arms RQM=1 for List 1 s0!)
    st_imm(R_9_LIST, 0)                         # start List 1 (16x16)
    a.jp("c09_sp_lp")

    a.label("c09_car")
    # Read w2, w3, w4, w5, w6, w7 with early-armed SRC_DR (2 cyc/w)
    for dst_mem in (None, None, R_9_W4, None, R_9_W6, R_9_W7):
        lbl = uid("c09w")
        a.label(lbl); a.jcond(COND_RQM, 1, lbl)
        if dst_mem is None:
            a.op(src=SRC_DR, dst=DST_NON)
        else:
            a.op(src=SRC_DR, dst=DST_A)
            st_a(dst_mem)
    dp(R_9_W6)
    # Fast w8 -> ret_2a (3 cyc, budget 6.4 at 02:cb89); RQM=1 already armed by w7!
    a.label("c09_w8")
    a.jcond(COND_RQM, 1, "c09_w8")
    a.op(src=SRC_DRNF, dst=DST_A)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_DR)          # emit ret_2a (3 cyc)
    a.op(src=SRC_A, dst=DST_TR)          # TR = ret_2a
    a.label("c09_wr2a")
    a.jcond(COND_RQM, 1, "c09_wr2a")
    # Arm RQM=1 for w9 FIRST, then compute dx while RQM=1 is armed
    a.op(src=SRC_DR, dst=DST_NON)
    a.op(src=SRC_TR, dst=DST_K)
    ld_a(R_9_W7); a.op(src=SRC_A, dst=DST_L)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M); st_a(R_9_DX)
    lbl = uid("c09w9")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_9_W9)     # arms RQM=1 for w10
    lbl = uid("c09w10")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_9_W10)    # arms RQM=1 for first s0!
    # Compute dy and init R_9_LIST while RQM=1 is armed
    ld_a(R_9_W4)
    add_mem(R_9_W9)
    a.op(src=SRC_A, dst=DST_K)
    ld_a(R_9_W7); a.op(src=SRC_A, dst=DST_L)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M); st_a(R_9_DY)
    st_imm(R_9_LIST, 0)                  # start List 1 (16x16)

    a.label("c09_sp_lp")
    a.jcond(COND_RQM, 1, "c09_sp_lp")
    a.op(src=SRC_DR, dst=DST_A)          # s0 (arms RQM=1 at cyc 1 for s1, List2 s0, or next z!)
    st_a(R_9_S0)
    test_a()
    a.jcond(COND_ZA, 0, "c09_sp_body")
    # End of current list: RQM=1 is ALREADY armed for List 2 s0 or next segment z!
    ld_a(R_9_LIST)
    test_a()
    a.jcond(COND_ZA, 0, "c09_seg_lp")
    st_imm(R_9_LIST, 1)
    a.jp("c09_sp_lp")

    a.label("c09_sp_body")
    lbl = uid("c09s1")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(T1)         # s1 (arms RQM=1 for s2)
    lbl = uid("c09s2")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_A); st_a(T2)       # s2 (next is output)
    # x = h0 + s2 + dx
    ld_a(R_H0)
    add_mem(T2)
    add_mem(R_9_DX)
    st_a(R_OAM_X)
    # y = h1 + s1 + dy
    ld_a(R_H1)
    add_mem(T1)
    add_mem(R_9_DY)
    st_a(R_OAM_Y)
    # Clip: x > h4 || y > y_bot || per-list left X-clip (h3) & top Y-clip
    ld_a(R_H4); sub_mem(R_OAM_X)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_9_YBOT); sub_mem(R_OAM_Y)
    a.jcond(COND_SA0, 1, "c09_clip")
    # List-dependent size, left X-clip (h3), lower Y clip, and border threshold
    ld_a(R_9_LIST)
    test_a()
    a.jcond(COND_ZA, 0, "c09_l2")
    # List 1 (16x16): x < h3 - 15 or y < -15 clips; y >= y_bot - 15 adds border at y_bot
    ld_a(R_OAM_X); add_imm_a(15); sub_mem(R_H3)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_OAM_Y); add_imm_a(15)
    a.jcond(COND_SA0, 1, "c09_clip")
    st_imm(R_OAM_SZ, 2)
    ld_a(R_9_YBOT); sub_imm_a(15)
    a.jp("c09_bchk")
    a.label("c09_l2")
    # List 2 (8x8): x < h3 - 7 or y < -7 clips; y >= y_bot - 7 adds border at y_bot
    ld_a(R_OAM_X); add_imm_a(7); sub_mem(R_H3)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_OAM_Y); add_imm_a(7)
    a.jcond(COND_SA0, 1, "c09_clip")
    st_imm(R_OAM_SZ, 0)
    ld_a(R_9_YBOT); sub_imm_a(7)
    a.label("c09_bchk")
    ld_b(R_OAM_Y)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 1, "c09_noborder")
    mov(T3, R_OAM_Y)
    mov(R_OAM_Y, R_9_YBOT)
    st_imm(R_OAM_ATTR, 0x00EE)
    a.call("sub_oam_emit")
    mov(R_OAM_Y, T3)
    a.label("c09_noborder")
    ld_a(R_9_W10)
    add_mem(R_9_S0)
    st_a(R_OAM_ATTR)
    a.call("sub_oam_emit")
    a.label("c09_clip")
    send_imm(0x0000)
    a.op(src=SRC_DR, dst=DST_NON)        # arm RQM=1 for next s0
    a.jp("c09_sp_lp")

    # =======================================================================
    # OP01 / OP0D / OP0F / OP07 / OP10: unified road projection engine
    #   Direct entries arm RQM=1 immediately for d[0] (OP0D budget 22.6 cyc,
    #   OP0F/OP10 e6->d[0] budget 24.1 cyc). sub_init_e6 runs in deferred init.
    # =======================================================================
    a.label("cmd_01")
    st_imm(R_MODE, 0x04)                # has_d21
    a.jp("rd_in22")

    a.label("cmd_0D")
    st_imm(R_MODE, 0x00)
    a.jp("rd_in21")

    a.label("cmd_0F")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 for e6
    st_imm(R_MODE, 0x06)                # has_shade | has_d21
    a.jp("rd_e6_in")

    a.label("cmd_07")
    st_imm(R_MODE, 0x01)                # is_op07
    a.jp("rd_in17")

    a.label("cmd_10")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 for e6
    st_imm(R_MODE, 0x03)                # is_op07 | has_shade

    a.label("rd_e6_in")
    lbl = uid("rde6")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A)         # read e6 AND immediately re-arm RQM=1 for d[0]!
    st_a(R_E6)
    a.jp("rd_in_common")

    a.label("rd_in21")
    a.label("rd_in22")
    a.label("rd_in17")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 for d[0] at cyc ~14 (budget 22.6!)
    a.label("rd_in_common")
    st_imm(R_FIRST_SEG, 1)
    read_seq(R_D, 16, set_rqm=False, end_rqm=True)
    # Tail count in B: OP07/10=1, OP0D=5, OP01/0F=6
    ld_a(R_MODE); and_imm_a(0x01); a.jcond(COND_ZA, 1, "rd_t01")
    a.label("rd_t17")
    dp(R_D + 16)
    lbl = uid("r17f"); a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_RAM)
    a.jp("rd_seg_07")
    a.label("rd_t01")
    ld_a(R_MODE); and_imm_a(0x04); a.jcond(COND_ZA, 1, "rd_t5")
    a.ld(DST_B, 5)
    a.jp("rd_tlp")
    a.label("rd_t5")
    a.ld(DST_B, 4)
    a.label("rd_tlp")
    dp(R_D + 16)
    lbl = uid("rtl"); a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_RAM, dpl=DPL_INC, alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 0, lbl)
    lbl = uid("rtf"); a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_RAM)
    a.jp("rd_init_01_hdr")

    # OP01/0D/0F: emit out0..out3 FIRST (budget 37.5 cyc d[last]->out0)
    a.label("rd_init_01_hdr")
    mov(R_SCALE, R_D + 15)
    ld_a(R_MODE)
    and_imm_a(0x04)
    a.jcond(COND_ZA, 1, "rd_hdr_0d")
    # OP01/OP0F: X_pos = (d[7] + d[18], d[17])
    mov(R_XPOS_LO, R_D + 17)
    ld_a(R_D + 7)
    add_mem(R_D + 18)
    st_a(R_XPOS_HI)
    a.jp("rd_hdr_emit")
    a.label("rd_hdr_0d")
    # OP0D: X_pos = (d[7] << 16) + (s16(d[17]) << 8)
    ld_a(R_D + 17)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    st_a(R_XPOS_LO)
    asr8_mem(R_D + 17)
    add_mem(R_D + 7)
    st_a(R_XPOS_HI)
    a.label("rd_hdr_emit")
    a.op(src=SRC_A, dst=DST_DR)         # emit out0 = X_pos_hi
    a.label("rd_w0")
    a.jcond(COND_RQM, 1, "rd_w0")
    mul_m_ab(R_XPOS_HI, R_SCALE, R_OUT1)
    a.op(src=SRC_A, dst=DST_DR)         # emit out1 = mul_m(X_pos_hi, scale)
    a.label("rd_w1")
    a.jcond(COND_RQM, 1, "rd_w1")
    # Y_pos = (d[1] << 16) + (s16(d[16]) << 8)
    ld_a(R_D + 16)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    st_a(R_YPOS_LO)
    asr8_mem(R_D + 16)
    add_mem(R_D + 1)
    st_a(R_YPOS_HI)
    a.op(src=SRC_A, dst=DST_DR)         # emit out2 = Y_pos_hi
    a.label("rd_w2")
    a.jcond(COND_RQM, 1, "rd_w2")
    mul_m_ab(R_YPOS_HI, R_SCALE, R_OUT3)
    a.op(src=SRC_A, dst=DST_DR)         # emit out3 = mul_m(Y_pos_hi, scale)
    a.label("rd_w3")
    a.jcond(COND_RQM, 1, "rd_w3")
    # Deferred common init (TG3000 polls $c000 before reading cnt!)
    st_imm(R_SEG1_NEG, 1)
    st_imm(R_FIRST_SEG, 0)
    dp(R_D + 11); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_TRB, dpl=DPL_INC)
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_B)
    dp(R_YVEL_LO); a.op(src=SRC_TR, dst=DST_RAM, dpl=DPL_INC); a.op(src=SRC_TRB, dst=DST_RAM)
    dp(R_XVEL_LO); a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC); a.op(src=SRC_B, dst=DST_RAM)
    ld_a(R_D + 4); sub_mem(R_D + 5); st_a(R_VAL1)
    st_imm(T0, R_D + 19)
    ld_a(R_MODE)
    and_imm_a(0x04)
    a.jcond(COND_ZA, 0, "rd_di_apply")
    st_imm(T0, R_D + 18)
    a.label("rd_di_apply")
    a.call("sub_apply_vel_val1")
    a.call("sub_road_common_init")
    a.jp("rd_cnt_common")

    # OP01/0D/0F continuation segment: advance pos += vel FIRST so w3->out0 stays fast,
    # then defer vel += w1/w2<<8 and val1 += w3 until after out3 is consumed.
    a.label("rd_seg_go")
    st_imm(T1, R_XPOS_LO); a.call("sub_add32_pair")
    ld_a(R_XPOS_HI)
    a.op(src=SRC_A, dst=DST_DR)         # emit out0 = X_pos_hi
    a.label("rdsg_w0")
    a.jcond(COND_RQM, 1, "rdsg_w0")
    mul_m_ab(R_XPOS_HI, R_SCALE, R_OUT1)
    a.op(src=SRC_A, dst=DST_DR)         # emit out1
    a.label("rdsg_w1")
    a.jcond(COND_RQM, 1, "rdsg_w1")
    st_imm(T1, R_YPOS_LO); a.call("sub_add32_pair")
    ld_a(R_YPOS_HI)
    a.op(src=SRC_A, dst=DST_DR)         # emit out2 = Y_pos_hi
    a.label("rdsg_w2")
    a.jcond(COND_RQM, 1, "rdsg_w2")
    mul_m_ab(R_YPOS_HI, R_SCALE, R_OUT3)
    a.op(src=SRC_A, dst=DST_DR)         # emit out3
    a.label("rdsg_w3")
    a.jcond(COND_RQM, 1, "rdsg_w3")
    # Deferred velocity + val1 updates (TG3000 polls $c000 for cnt)
    st_imm(T0, R_D + 19)
    a.call("sub_apply_vel_val1")
    st_imm(R_SEG1_NEG, 0)
    a.jp("rd_cnt_common")

    # OP07/10 header (preserves R_VAL1 on segment 2+)
    a.label("rd_seg_07")
    mov(R_SCALE, R_D + 11)
    mul_m_ab(R_D + 15, R_SCALE, T0)
    ld_a(R_D + 14)
    add_mem(T0)
    st_a(R_OUT1)
    a.op(src=SRC_A, dst=DST_DR)         # emit out1
    a.label("rd7_w1")
    a.jcond(COND_RQM, 1, "rd7_w1")
    mul_m_ab(R_D + 13, R_SCALE, T0)
    ld_a(R_D + 12)
    add_mem(T0)
    st_a(R_OUT3)
    a.op(src=SRC_A, dst=DST_DR)         # emit out3
    a.label("rd7_w3")
    a.jcond(COND_RQM, 1, "rd7_w3")
    st_imm(R_SEG1_NEG, 0)
    mov(R_D + 21, R_D + 16)             # transient v1 display offset per segment
    ld_a(R_FIRST_SEG)
    test_a()
    a.jcond(COND_ZA, 1, "rd_cnt_common")
    st_imm(R_FIRST_SEG, 0)
    ld_a(R_D + 4)
    sub_mem(R_D + 5)
    st_a(R_VAL1)
    a.call("sub_road_common_init")

    a.label("rd_cnt_common")
    st_imm(R_CLIP_ROWS, 0)
    # On seg 1 of OP01/0D/0F: if prev_y >= 0 and out3 < 0 -> cnt = 0
    ld_a(R_SEG1_NEG); test_a()
    a.jcond(COND_ZA, 1, "rd_cnt_raw")
    ld_a(R_PREV_Y); test_a()
    a.jcond(COND_SA0, 1, "rd_cnt_raw")
    ld_a(R_OUT3); test_a()
    a.jcond(COND_SA0, 1, "rd_cnt_zero")
    a.label("rd_cnt_raw")
    # raw_cnt = prev_y - out3 (signed; if <= 0, cnt = 0)
    ld_a(R_PREV_Y)
    sub_mem(R_OUT3)
    a.jcond(COND_SA0, 1, "rd_cnt_zero")
    a.jcond(COND_ZA, 1, "rd_cnt_zero")
    st_a(R_RAW_CNT)
    # Check d[3] top-scanline clip: if out3 < d[3] (signed), clip_rows = d[3] - out3
    ld_a(R_OUT3)
    sub_mem(R_D3)
    a.jcond(COND_SA0, 0, "rd_cnt_noclip")
    mov(T7, R_D3)                       # next segment prev_y = d[3] when clipped
    ld_a(R_D3)
    sub_mem(R_OUT3)
    st_a(R_CLIP_ROWS)
    ld_a(R_PREV_Y)
    sub_mem(R_D3)
    a.jcond(COND_SA0, 1, "rd_cnt_zero")
    a.jcond(COND_ZA, 1, "rd_cnt_zero")
    a.jp("rd_cnt_ok")
    a.label("rd_cnt_noclip")
    mov(T7, R_OUT3)                     # next segment prev_y = out3
    ld_a(R_RAW_CNT)
    a.jp("rd_cnt_ok")
    a.label("rd_cnt_zero")
    a.ld(DST_A, 0)
    a.label("rd_cnt_ok")
    st_a(R_CNT)
    send_inline(SRC_A)

    # IMPORTANT: TG3000 skips shading AND triplets when cnt == 0,
    # but real dsp4.rom still updates R_VAL2 (and R_VAL1/R_PREV_P when out3 == prev_y).
    ld_a(R_CNT)
    test_a()
    a.jcond(COND_ZA, 1, "rd_cnt0_upd")

    # Optional 4-pair RGB555 fog lerp (OP0F / OP10 when e6 >= 0)
    # Tight 24-cycle w1 -> shaded loop (budget 27.6 cyc at 03:d067..d06e)
    ld_a(R_MODE)
    and_imm_a(0x02)
    a.jcond(COND_ZA, 1, "rd_noshade")
    ld_a(R_E6)
    test_a()
    a.jcond(COND_SA0, 1, "rd_noshade")  # e6 & 0x8000 != 0 -> skip shading
    st_imm(R_SHADE_CNT, 4)
    a.label("rd_sh_lp")
    # Read w0 directly into K, preload DP = R_SH_BASE while waiting for w1
    a.op(src=SRC_DR, dst=DST_NON)
    a.label("rd_sh_w0")
    a.jcond(COND_RQM, 1, "rd_sh_w0")
    a.op(src=SRC_DR, dst=DST_K)         # K = w0, RQM=1 for w1
    dp(R_SH_BASE)                       # DP = R_MASK_R (0x40)
    a.label("rd_sh_w1")
    a.jcond(COND_RQM, 1, "rd_sh_w1")
    # ---- Critical 22-cycle path: w1 -> shaded (budget 24.8 at 03:d067 / 05:b6ce) ----
    a.op(src=SRC_DRNF, dst=DST_A)                                       # 1: A = w1, RQM=0
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_AND, acc=ACC_A, p=P_RAM, dpl=DPL_INC)  # 2: TR=w1, A=w1_r, DP=E6_R
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)                               # 3: A = w1_r - e6_r
    a.op(src=SRC_A, dst=DST_L)                                          # 4: L = diff_r
    a.op(src=SRC_RAM, dst=DST_B, dpl=DPL_INC)                           # 5: B = e6_r, DP = MASK_G
    a.op(src=SRC_TR, dst=DST_A, alu=ALU_ADD, acc=ACC_B, p=P_M)          # 6: B = out_r, A = w1
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM, dpl=DPL_INC)                  # 7: A = w1_g, DP = E6_G
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)                               # 8: A = w1_g - e6_g
    a.op(src=SRC_A, dst=DST_L)                                          # 9: L = diff_g
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_DEC)                           # 10: A = e6_g, DP = MASK_G
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)                                 # 11: A = e6_g + M
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM, dpl=DPL_INC)                  # 12: A = out_g, DP = E6_G
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_A, dpl=DPL_INC)        # 13: B = out_r|out_g, DP = MASK_B
    a.op(src=SRC_TR, dst=DST_A)                                         # 14: A = w1
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM, dpl=DPL_INC)                  # 15: A = w1_b, DP = E6_B
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)                               # 16: A = w1_b - e6_b
    a.op(src=SRC_A, dst=DST_L)                                          # 17: L = diff_b
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_DEC)                           # 18: A = e6_b, DP = MASK_B
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)                                 # 19: A = e6_b + M
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)                               # 20: A = out_b
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)                     # 21: A = out_r|out_g|out_b
    a.op(src=SRC_A, dst=DST_DR)                                         # 22: DR = shaded, RQM=1!
    a.label("rd_sh_wo")
    a.jcond(COND_RQM, 1, "rd_sh_wo")
    ld_a(R_SHADE_CNT)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(R_SHADE_CNT)
    a.jcond(COND_ZA, 0, "rd_sh_lp")
    a.label("rd_noshade")

    # Setup DDA1 and DDA2 using unclipped raw_cnt (we already know R_CNT > 0)
    ld_a(R_RAW_CNT)
    st_a(T0)
    sub_imm_a(256)
    a.jcond(COND_SA0, 1, "rd_rc_ok")
    st_imm(T0, 255)
    a.label("rd_rc_ok")
    ld_a(T0)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(alu=ALU_NOP)
    a.op(src=SRC_ROM, dst=DST_A)
    st_a(R_RECIP)
    # cur_p = mul_m(d10, scale)
    mul_m_ab(R_D10, R_SCALE, R_CUR_P)
    # t_val1 = val1 + raw_cnt - (prev_p - cur_p)
    ld_a(R_VAL1)
    add_mem(R_RAW_CNT)
    sub_mem(R_PREV_P)
    add_mem(R_CUR_P)
    st_a(T4)                            # t_val1
    # t_val2: if d8 < 0 -> 0xFF80; else if v2_pin -> 0x0380; else R_V2_BASE + out1
    a.call("sub_calc_tv2")
    st_a(T5)                            # t_val2
    # Compact 2-iteration DDA setup for V1 (T4, R_VAL1, R_V1_SLO) and V2 (T5, R_VAL2, R_V2_SLO)
    st_imm(T6, 0)
    a.label("rd_dda_lp")
    ld_a(T6); test_a(); a.jcond(COND_ZA, 0, "rd_dda_2")
    ld_a(T4); sub_mem(R_VAL1); st_a(T0)
    a.jp("rd_dda_go")
    a.label("rd_dda_2")
    ld_a(T5); sub_mem(R_VAL2); st_a(T0)
    a.label("rd_dda_go")
    mov(T1, R_RAW_CNT)
    mov(T2, R_RECIP)
    a.call("sub_dda_step")              # T2=step_lo, T3=step_hi
    dp(T2); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_TRB)
    ld_a(T6); test_a(); a.jcond(COND_ZA, 0, "rd_dda_st2")
    # V1 display starts at R_VAL1 + R_D[21] (transient segment offset, not carried in R_VAL1)
    ld_a(R_VAL1); add_mem(R_D + 21); a.op(src=SRC_A, dst=DST_B)
    dp(R_V1_SLO); a.jp("rd_dda_wr")
    a.label("rd_dda_st2")
    ld_b(R_VAL2); dp(R_V2_SLO)
    a.label("rd_dda_wr")
    a.op(src=SRC_TR, dst=DST_RAM, dpl=DPL_INC)
    a.ld(DST_A, 0); a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)
    a.op(src=SRC_B, dst=DST_RAM, dpl=DPL_INC)
    a.op(src=SRC_TRB, dst=DST_RAM)
    ld_a(T6); test_a(); a.jcond(COND_ZA, 0, "rd_dda_dn")
    st_imm(T6, 1)
    a.jp("rd_dda_lp")
    a.label("rd_dda_dn")
    # If clipped at top scanline d[3], pre-advance DDAs by clip_rows (and adjust v1_hi)
    ld_a(R_CLIP_ROWS); test_a()
    a.jcond(COND_ZA, 1, "rd_clip_done")
    st_a(T0)
    ld_a(R_V1_HI); sub_mem(R_CLIP_ROWS); st_a(R_V1_HI)
    a.label("rd_clip_lp")
    dda_advance(R_V1_SLO)
    dda_advance(R_V2_SLO)
    ld_a(T0); a.op(alu=ALU_DEC, acc=ACC_A); st_a(T0)
    a.jcond(COND_ZA, 0, "rd_clip_lp")
    a.label("rd_clip_done")

    # Tight unpolled emit loop (FastROM 05:B732..B742 budgets: X->v1 <= 6, v1->v2 <= 18.4, v2->X <= 29.0):
    #   X -> val1: 4 cyc
    #   val1 -> val2: 7..9 cyc
    #   val2 -> next X: 23 cyc
    st_imm(T6, 0x0380)                  # upper val2 clamp constant
    st_imm(R_OUT1, 4)                   # stride 4, consecutive after R_CNT (0x6E)
    ld_a(R_X_ADDR)
    a.op(src=SRC_A, dst=DST_TRB)
    a.op(src=SRC_TRB, dst=DST_DR)       # emit first X
    a.label("rd_em_wx")
    a.jcond(COND_RQM, 1, "rd_em_wx")
    ld_a(R_V1_HI)
    a.op(src=SRC_A, dst=DST_DR)         # emit val1 (4 cyc from X)
    a.label("rd_em_w1")
    a.jcond(COND_RQM, 1, "rd_em_w1")
    dp(R_V2_HI)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 1, "rdf_v2_lo")
    dp(T6)                              # DP = 0x0380
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jcond(COND_SA0, 1, "rdf_v2_tr")
    a.op(src=SRC_RAM, dst=DST_DR)       # emit 0x0380 (9 cyc)
    a.jp("rd_em_w2")
    a.label("rdf_v2_lo")
    dp(R_V2_LO_CLAMP)                   # 0x0000 (d8>=0) or 0xFF80 (d8<0)
    a.op(src=SRC_RAM, dst=DST_DR)       # emit lo clamp (7 cyc)
    a.jp("rd_em_w2")
    a.label("rdf_v2_tr")
    a.op(src=SRC_TR, dst=DST_DR)        # emit unclamped v2 (9 cyc)
    a.label("rd_em_w2")
    a.jcond(COND_RQM, 1, "rd_em_w2")
    dp(R_CNT)                           # DP = 0x6E
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)  # DP = R_OUT1 (0x6F = 4)
    a.jcond(COND_ZA, 1, "rd_last_done")
    a.op(src=SRC_TRB, dst=DST_A)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)      # A = X_addr - 4
    a.op(src=SRC_A, dst=DST_TRB)
    dda_advance(R_V1_SLO)
    dda_advance(R_V2_SLO)
    a.op(src=SRC_TRB, dst=DST_DR)       # emit next X (23 cyc)
    a.jp("rd_em_wx")

    # Update segment state while RQM=1 is already armed for 0x8000 / 0x8001 / scale
    a.label("rd_last_done")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 at cyc 6 (budget 24)!
    a.op(src=SRC_TRB, dst=DST_A)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)      # DP is already R_OUT1 (4)
    st_a(R_X_ADDR)
    mov(R_VAL1, T4)
    mov(R_VAL2, T5)
    mov(R_PREV_P, R_CUR_P)
    mov(R_PREV_Y, T7)                   # precomputed: d[3] if clipped, else out3
    a.jp("rd_ns_w")

    # cnt == 0 state update (matches real dsp4.rom)
    a.label("rd_cnt0_upd")
    a.call("sub_calc_tv2")
    st_a(R_VAL2)
    ld_a(R_OUT3); sub_mem(R_PREV_Y)
    a.jcond(COND_ZA, 0, "rd_next_seg")
    mul_m_ab(R_D10, R_SCALE, R_CUR_P)
    ld_a(R_VAL1); sub_mem(R_PREV_P); add_mem(R_CUR_P); st_a(R_VAL1)
    mov(R_PREV_P, R_CUR_P)

    # Next segment command / continuation (SRC_DRNF so 0x8000 never echoes; re-arm at cyc 6 << 12)
    a.label("rd_next_seg")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 for next cmd/scale
    a.label("rd_ns_w")
    a.jcond(COND_RQM, 1, "rd_ns_w")
    a.op(src=SRC_DRNF, dst=DST_A)       # read word without echoing 0x8000
    st_a(T0)
    sub_imm_a(0x8000)
    a.jcond(COND_ZA, 1, "done_ffff")
    a.op(src=SRC_DR, dst=DST_NON)       # arm RQM=1 at cyc 6 (budget 12) for off/w1/d12
    ld_a(T0)
    sub_imm_a(0x8001)
    a.jcond(COND_ZA, 0, "rd_cont")
    # 0x8001 split-road branch (OP0F): read (off, a, b), X_pos_hi += a, X_vel = (b, 0)
    lbl = uid("rds0")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_NON)       # split offset (re-arms RQM=1 for a)
    lbl = uid("rds1")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(T1)  # a (re-arms RQM=1 for b)
    lbl = uid("rds2")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_A); st_a(T2)  # b (next iteration re-arms via rd_next_seg)
    ld_a(R_XPOS_HI); add_mem(T1); st_a(R_XPOS_HI)
    mov(R_XVEL_HI, T2)
    st_imm(R_XVEL_LO, 0)
    a.jp("rd_next_seg")
    a.label("rd_cont")
    mov(R_SCALE, T0)
    ld_a(R_MODE)
    and_imm_a(0x01)
    a.jcond(COND_ZA, 0, "rd_cont_07")
    # OP01/0D/0F continuation: (w1, w2, w3) -> R_D+19..R_D+21; RQM=1 already armed for w1!
    lbl = uid("rdc0")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_D + 19)
    lbl = uid("rdc1")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DR, dst=DST_A); st_a(R_D + 20)
    lbl = uid("rdc2")
    a.label(lbl); a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_A); st_a(R_D + 21)
    a.jp("rd_seg_go")

    a.label("rd_cont_07")
    # OP07/10 continuation: T0 holds scale (d11), RQM=1 already armed for d12!
    mov(R_D + 11, T0)
    read_seq(R_D + 12, 5, set_rqm=False)
    a.jp("rd_seg_07")

    # =======================================================================
    # OP08: HDMA window/edge generator
    # =======================================================================
    a.label("cmd_08")
    read_seq(R8_INIT, 32, end_rqm=True)      # INIT[0..31] -> 0x80..0x9F
    read_seq(R8_INIT_HI, 13, set_rqm=False)  # INIT[32..44] -> 0xC0..0xCC
    # Compute unclamped initial l1, r1, l2, r2 and emit clamped start word (r1<<8)|l1
    st_imm(R8_BASE_FLAG, 0)
    st_imm(T2, R8_INIT + 16)
    st_imm(T3, R8_INIT_HI + 9)
    st_imm(T5, R8_L1)
    st_imm(T6, 4)
    a.label("c08_adj_lp")
    ld_a(T2); a.op(src=SRC_A, dst=DST_DP); a.op(src=SRC_RAM, dst=DST_A); st_a(T0)
    ld_a(T3); a.op(src=SRC_A, dst=DST_DP); a.op(src=SRC_RAM, dst=DST_A); st_a(T1)
    a.call("sub_op08_adj")
    ld_b(T5); a.op(src=SRC_B, dst=DST_DP); a.op(src=SRC_A, dst=DST_RAM)
    ld_a(T2); a.op(alu=ALU_INC, acc=ACC_A); st_a(T2)
    ld_a(T3); a.op(alu=ALU_INC, acc=ACC_A); st_a(T3)
    ld_a(T5); a.op(alu=ALU_INC, acc=ACC_A); st_a(T5)
    ld_a(T6); a.op(alu=ALU_DEC, acc=ACC_A); st_a(T6)
    a.jcond(COND_ZA, 0, "c08_adj_lp")
    dp(R8_INIT + 4); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_B)
    dp(R8_LO_L); a.op(src=SRC_TR, dst=DST_RAM); dp(R8_LO_R); a.op(src=SRC_B, dst=DST_RAM)
    dp(R8_INIT + 0); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_B)
    dp(R8_HI_L); a.op(src=SRC_TR, dst=DST_RAM); dp(R8_HI_R); a.op(src=SRC_B, dst=DST_RAM)
    ld_a(R8_L1); st_imm(T4, R8_LO_L); a.call("sub_clamp_pair"); a.op(src=SRC_A, dst=DST_TR)
    ld_a(R8_R1); st_imm(T4, R8_LO_R); a.call("sub_clamp_pair")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    send_inline(SRC_A)
    # Copy R8_INIT+20/22/24 -> R8_ADDR1/R8_ADDR2/R8_PY1 (consecutive 0xAD..0xAF) and +26 -> R8_PY2
    dp(R8_INIT + 20); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(dpl=DPL_INC)
    a.op(src=SRC_RAM, dst=DST_TRB, dpl=DPL_INC); a.op(dpl=DPL_INC)
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_INC); a.op(dpl=DPL_INC)
    a.op(src=SRC_RAM, dst=DST_B)
    dp(R8_ADDR1); a.op(src=SRC_TR, dst=DST_RAM, dpl=DPL_INC)
    a.op(src=SRC_TRB, dst=DST_RAM, dpl=DPL_INC)
    a.op(src=SRC_A, dst=DST_RAM)
    st_b(R8_PY2)

    # Main 9-word loop (LP[0..8] at 0xA4..0xAC)
    a.label("c08_lp")
    a.op(src=SRC_DR, dst=DST_NON)
    dp(R_C_8000)
    lbl = uid("c08w")
    a.label(lbl)
    a.jcond(COND_RQM, 1, lbl)
    a.op(src=SRC_DRNF, dst=DST_A)
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_XOR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 1, "c08_end")
    a.op(src=SRC_DR, dst=DST_NON)
    dp(R8_LP + 0)
    a.op(src=SRC_TR, dst=DST_RAM)
    read_seq(R8_LP + 1, 8, set_rqm=False)
    st_imm(R8_BASE_FLAG, 0)
    a.call("sub_op08_batch")
    st_imm(R8_BASE_FLAG, 1)
    a.call("sub_op08_batch")
    a.jp("c08_lp")

    # Fast 0x8000 -> 0x0000 exit (4 cyc << 6.4 cyc budget at 01:8869..886c)
    a.label("c08_end")
    a.ld(DST_DR, 0x0000)
    a.label("c08_we")
    a.jcond(COND_RQM, 1, "c08_we")
    a.jp("done_ffff")

    # =======================================================================
    # Subroutines (max call depth = 2 <= 4 hardware stack slots on VER="011")
    # =======================================================================
    a.label("sub_wait_a")
    a.op(src=SRC_DR, dst=DST_NON)
    a.label("swa_lp")
    a.jcond(COND_RQM, 1, "swa_lp")
    a.op(src=SRC_DRNF, dst=DST_A)
    a.ret()

    a.label("sub_send_a")
    a.op(src=SRC_A, dst=DST_DR)
    a.label("ssa_lp")
    a.jcond(COND_RQM, 1, "ssa_lp")
    a.ret()

    a.label("sub_init_e6")
    # Pre-load e6 into TR so DP stays on R_SH_BASE (0x40..0x45) throughout DPL_INC
    ld_a(R_E6)
    a.op(src=SRC_A, dst=DST_TR)
    dp(R_SH_BASE)
    for mask in (0x001F, 0x03E0, 0x7C00):
        a.ld(DST_B, mask)
        a.op(src=SRC_B, dst=DST_RAM, dpl=DPL_INC)
        a.op(src=SRC_TR, dst=DST_A)
        a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
        if mask == 0x7C00:
            a.op(src=SRC_A, dst=DST_RAM)
        else:
            a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)
    a.ret()

    a.label("sub_clamp_pair")
    # In: A = val, T4 = lo_addr (hi_addr == lo_addr + 1 in same 16-word page)
    # Out: A = clamp(val, RAM[lo], RAM[hi]). Clobbers A, B, DP.
    a.op(src=SRC_A, dst=DST_B)
    ld_a(T4); a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_A)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jcond(COND_SA0, 1, "scl_lo")
    a.op(src=SRC_B, dst=DST_A, dpl=DPL_INC)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jcond(COND_SA0, 1, "scl_ok")
    a.op(src=SRC_RAM, dst=DST_A)
    a.ret()
    a.label("scl_lo")
    a.op(src=SRC_RAM, dst=DST_A)
    a.ret()
    a.label("scl_ok")
    a.op(src=SRC_B, dst=DST_A)
    a.ret()

    a.label("sub_apply_vel_val1")
    # In: T0 = R_D+19 (OP01/0F) or R_D+18 (OP0D).
    # Y_vel += s16(RAM[T0]) << 8; X_vel += s16(RAM[T0+1]) << 8; R_VAL1 += RAM[T0+2]
    st_imm(T1, R_YVEL_LO)
    st_imm(T2, 2)
    a.label("savv_lp")
    ld_a(T0); a.op(src=SRC_A, dst=DST_DP); a.op(src=SRC_RAM, dst=DST_A)
    a.op(src=SRC_A, dst=DST_TR, alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00); a.op(src=SRC_A, dst=DST_TRB)
    a.op(src=SRC_TR, dst=DST_A); and_imm_a(0xFF00)
    a.op(src=SRC_A, dst=DST_K); a.ld(DST_L, 0x0080)
    a.ld(DST_B, 0); a.op(alu=ALU_OR, acc=ACC_B, p=P_M)
    ld_a(T1); a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_TRB, dst=DST_A)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM); a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM); a.op(src=SRC_B, dst=DST_RAM)
    ld_a(T0); a.op(alu=ALU_INC, acc=ACC_A); st_a(T0)
    ld_a(T1); add_imm_a(4); st_a(T1)
    ld_a(T2); a.op(alu=ALU_DEC, acc=ACC_A); st_a(T2)
    a.jcond(COND_ZA, 0, "savv_lp")
    ld_a(T0); a.op(src=SRC_A, dst=DST_DP); a.op(src=SRC_RAM, dst=DST_A)
    st_a(R_D + 21)                      # transient v1 offset (d21 / d20 / w3)
    a.ret()

    a.label("sub_add32_pair")
    # In: T1 = RAM addr of pos_lo (pos_lo, pos_hi, vel_lo, vel_hi consecutive in page 0xD0..0xD7)
    ld_a(T1)
    add_imm_a(2)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_INC)   # A = vel_lo, DP = vel_hi
    a.op(src=SRC_RAM, dst=DST_B, dpl=DPL_DEC)   # B = vel_hi, DP = vel_lo
    a.op(dpl=DPL_DEC)                           # DP = pos_hi
    a.op(dpl=DPL_DEC)                           # DP = pos_lo
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)       # A = pos_lo + vel_lo, CA set
    a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC)   # store pos_lo, DP = pos_hi (CA kept)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM)       # B = pos_hi + vel_hi + CA
    a.op(src=SRC_B, dst=DST_RAM)                # store pos_hi
    a.ret()

    a.label("sub_road_common_init")
    mov(R_PREV_Y, R_D + 2)
    mov(R_D3, R_D + 3)
    mov(R_X_ADDR, R_D + 9)
    mov(R_D8, R_D + 8)
    ld_a(R_D + 10); st_a(R_D10); st_a(R_PREV_P)
    ld_a(R_D8)
    sub_imm_a(0x0200)
    st_imm(R_V2_PIN, 0)
    a.jcond(COND_SA0, 1, "srci_nopin")
    st_imm(R_V2_PIN, 1)
    a.label("srci_nopin")
    ld_a(R_D8)
    test_a()
    a.jcond(COND_SA0, 0, "srci_v2pos")
    st_imm(R_VAL2, 0xFF80)
    st_imm(R_V2_LO_CLAMP, 0xFF80)
    a.jp("srci_e6")
    a.label("srci_v2pos")
    st_imm(R_V2_LO_CLAMP, 0x0000)
    ld_a(R_V2_PIN); test_a()
    a.jcond(COND_ZA, 1, "srci_v2np")
    st_imm(R_VAL2, 0x0380)
    a.jp("srci_e6")
    a.label("srci_v2np")
    ld_a(R_D8)
    a.op(src=SRC_A, dst=DST_TR)         # TR = d8
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)  # DP is already R_D8 -> A = 2 * d8
    st_a(R_VAL2)
    ld_a(R_D + 7); and_imm_a(0xFF00)
    a.op(src=SRC_A, dst=DST_TRB)        # TRB = d7 & 0xFF00
    a.op(src=SRC_TR, dst=DST_A)
    sub_imm_a(0x0100)
    a.jcond(COND_SA0, 1, "srci_v2bs")
    a.op(src=SRC_TR, dst=DST_A); add_imm_a(0x0100)
    a.jp("srci_v2bsub")
    a.label("srci_v2bs")
    a.op(src=SRC_TR, dst=DST_A)
    a.label("srci_v2bsub")
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    st_a(R_V2_BASE)
    # Init OP0F/OP10 shading table here (deferred until after out3 is consumed!)
    a.label("srci_e6")
    ld_a(R_MODE)
    and_imm_a(0x02)
    a.jcond(COND_ZA, 1, "srci_ret")
    a.call("sub_init_e6")
    a.label("srci_ret")
    a.ret()

    a.label("sub_clear_oam")
    st_imm(R_SPR_IDX, 0)
    a.ld(DST_A, 0)
    for base in (0x00, 0x10, 0x20):
        dp(base)
        a.ld(DST_B, 16)
        lbl = uid("sco")
        a.label(lbl)
        a.op(src=SRC_A, dst=DST_RAM, dpl=DPL_INC, alu=ALU_DEC, acc=ACC_B)
        a.jcond(COND_ZB, 0, lbl)
    a.ret()

    a.label("sub_oam_emit")
    # Precompute yx = ((y & 0xFF) << 8) | (x & 0xFF) into TR BEFORE emitting 0x0001
    # so the 3 emitted words (0001, yx, attr) stream at 4 cyc/word!
    ld_a(R_OAM_X)
    test_a()
    a.jcond(COND_SA0, 1, "soe_msb")
    sub_imm_a(256)
    a.jcond(COND_SA0, 1, "soe_nomsb")
    a.label("soe_msb")
    ld_b(R_OAM_SZ)
    a.op(alu=ALU_INC, acc=ACC_B)
    a.jp("soe_st")
    a.label("soe_nomsb")
    ld_b(R_OAM_SZ)
    a.label("soe_st")
    st_b(T0)
    ld_a(R_SPR_IDX)
    and_imm_a(0x7F)
    a.op(src=SRC_A, dst=DST_TR)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    add_imm_a(R_OAM_HI)
    st_a(T2)
    a.op(src=SRC_TR, dst=DST_A)
    and_imm_a(7)
    a.jcond(COND_ZA, 1, "soe_sh_done")
    a.op(src=SRC_A, dst=DST_B)
    a.ld(DST_TRB, 0xFFFC)
    ld_a(T0)
    a.label("soe_sh_lp")
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 0, "soe_sh_lp")
    st_a(T0)
    a.label("soe_sh_done")
    ld_b(T0)
    ld_a(T2)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_RAM)        # DP is still T2
    ld_a(R_SPR_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    st_a(R_SPR_IDX)
    # Precompute yx -> TR
    ld_a(R_OAM_Y)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    a.op(src=SRC_A, dst=DST_TRB)
    ld_a(R_OAM_X)
    and_imm_a(0x00FF)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_TR)
    # Fast inline burst: 0001, yx, attr
    send_imm(0x0001)
    send_inline(SRC_TR)
    ld_a(R_OAM_ATTR)
    send_inline(SRC_A)
    a.ret()

    a.label("sub_dda_step")
    # In: T0 = s16(delta), T1 = u16(count), T2 = u16(recip = 0x4000 // count)
    # Out: T2 = step_lo (Q15), T3 = step_hi (integer)
    ld_a(T1)
    sub_imm_a(1)
    a.jcond(COND_ZA, 0, "sdda_mul")
    mov(T3, T0)
    st_imm(T2, 0)
    a.ret()
    a.label("sdda_mul")
    ld_a(T0)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)  # DP is already T0 -> A = 2 * T0
    a.op(src=SRC_A, dst=DST_K)
    ld_a(T2)
    a.op(src=SRC_A, dst=DST_L)
    a.op(alu=ALU_NOP)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    st_a(T3)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    st_a(T2)
    a.ret()

    a.label("sub_op08_adj")
    # In: T0=base, T1=off, R8_INIT_HI+4=INIT[36]=scale, R8_INIT_HI+7=INIT[39]=cam
    # Returns unclamped base + mul_m(off, scale) - cam in A.
    mul_m_ab(T1, R8_INIT_HI + 4)
    add_mem(T0)
    sub_mem(R8_INIT_HI + 7)
    a.ret()

    a.label("sub_op08_batch")
    ld_a(R8_BASE_FLAG)
    test_a()
    a.jcond(COND_ZA, 0, "s8b_b2")
    # Batch 1 setup (T2 = 0 offset)
    st_imm(T2, 0)
    mov(T0, R8_LP + 2); mov(T1, R8_INIT + 28); mov(T3, R8_PY1); mov(R8_CADDR, R8_ADDR1)
    a.jp("s8b_yc")
    a.label("s8b_b2")
    # Batch 2 setup (T2 = 2 offset)
    st_imm(T2, 2)
    mov(T0, R8_LP + 4); mov(T1, R8_INIT + 30); mov(T3, R8_PY2); mov(R8_CADDR, R8_ADDR2)
    a.label("s8b_yc")
    # Clamp y_tgt = max(y_in, y_min) -> T6
    ld_a(T0); sub_mem(T1)
    a.jcond(COND_SA0, 1, "s8b_ymin")
    ld_a(T0)
    a.jp("s8b_yok")
    a.label("s8b_ymin")
    ld_a(T1)
    a.label("s8b_yok")
    st_a(T6)
    ld_a(T3); sub_mem(T6)
    a.jcond(COND_SA0, 0, "s8b_nok"); a.ld(DST_A, 0)
    a.label("s8b_nok"); st_a(R8_N)
    # Compute TL/TR before N == 0 early exit so L1/R1 (or L2/R2) still update when N == 0
    # TL = INIT[16+off] + mul_m(LP[0], LP[5+off]) - LP[3]
    # TR = INIT[17+off] + mul_m(LP[0], LP[6+off]) - LP[3]
    ld_a(R8_LP + 0); a.op(src=SRC_A, dst=DST_K)
    st_imm(T3, 0)
    a.label("s8b_tlr_lp")
    ld_a(T2); add_mem(T3); a.op(src=SRC_A, dst=DST_TR)
    add_imm_a(R8_LP + 5); a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_L)
    a.op(src=SRC_TR, dst=DST_A); add_imm_a(R8_INIT + 16); a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)
    sub_mem(R8_LP + 3)
    ld_b(T3); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZB, 0, "s8b_st_tr")
    st_a(R8_TL)
    st_imm(T3, 1)
    a.jp("s8b_tlr_lp")
    a.label("s8b_st_tr")
    st_a(R8_TR)
    ld_a(R8_N); test_a(); a.jcond(COND_ZA, 0, "s8b_go")
    send_imm(0x0000)                    # N == 0: emit immediately, still save L/R
    a.jp("s8b_sv_lr")
    # Copy INIT[4+off..5+off] -> (LO_L, LO_R), INIT[0+off..1+off] -> (HI_L, HI_R), L1+off -> (LH, RH)
    a.label("s8b_go")
    def rd_pair(src_base: int, dst_lo: int, dst_hi: int):
        a.ld(DST_A, src_base); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TR)
        a.op(src=SRC_A, dst=DST_DP)
        a.op(src=SRC_RAM, dst=DST_TRB, dpl=DPL_INC)
        a.op(src=SRC_RAM, dst=DST_B)
        dp(dst_lo); a.op(src=SRC_TRB, dst=DST_RAM)
        dp(dst_hi); a.op(src=SRC_B, dst=DST_RAM)

    ld_a(T2); a.op(src=SRC_A, dst=DST_TR)
    rd_pair(R8_INIT + 4, R8_LO_L, R8_LO_R)
    rd_pair(R8_INIT + 0, R8_HI_L, R8_HI_R)
    rd_pair(R8_L1, R8_LH, R8_RH)

    a.label("s8b_run")
    ld_a(R8_N); a.op(src=SRC_A, dst=DST_RP); a.op(alu=ALU_NOP); a.op(src=SRC_ROM, dst=DST_A); st_a(T5)
    # Compact 2-iteration DDA setup for L (R8_TL, R8_LH, R8_LSL) and R (R8_TR, R8_RH, R8_RSL)
    st_imm(T3, 0)
    a.label("s8b_dda_lp")
    ld_a(T3); test_a(); a.jcond(COND_ZA, 0, "s8b_dr")
    ld_a(R8_TL); sub_mem(R8_LH); st_a(T0)
    a.jp("s8b_dg")
    a.label("s8b_dr")
    ld_a(R8_TR); sub_mem(R8_RH); st_a(T0)
    a.label("s8b_dg")
    mov(T7, T3)
    mov(T1, R8_N); mov(T2, T5)
    a.call("sub_dda_step")
    dp(T2); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_TRB)
    ld_a(T7); test_a(); a.jcond(COND_ZA, 0, "s8b_dsr")
    dp(R8_LSL); a.jp("s8b_dst")
    a.label("s8b_dsr")
    dp(R8_RSL)
    a.label("s8b_dst")
    a.op(src=SRC_TR, dst=DST_RAM, dpl=DPL_INC)
    a.ld(DST_B, 0); a.op(src=SRC_B, dst=DST_RAM, dpl=DPL_INC)
    a.op(dpl=DPL_INC)
    a.op(src=SRC_TRB, dst=DST_RAM)
    ld_a(T7); test_a(); a.jcond(COND_ZA, 0, "s8b_dda_dn")
    st_imm(T3, 1)
    a.jp("s8b_dda_lp")
    a.label("s8b_dda_dn")

    # Pre-clamp final step targets once before the loop so s8b_last is 10 cyc / 8 cyc!
    # T5 (recip) is dead here -> reuse T5 for packed (clamp(TR)<<8)|clamp(TL).
    ld_a(R8_TL); st_imm(T4, R8_LO_L); a.call("sub_clamp_pair"); a.op(src=SRC_A, dst=DST_TR)
    ld_a(R8_TR); st_imm(T4, R8_LO_R); a.call("sub_clamp_pair")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    st_a(T5)

    # First (R8_N - 1) pre-stepped iterations without checking R8_IDX==1 inside loop
    ld_a(R8_N)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(R8_IDX)
    test_a()
    a.jcond(COND_ZA, 0, "s8b_chk_u8")
    ld_a(R8_N)
    send_inline(SRC_A)
    a.jp("s8b_last")
    a.label("s8b_chk_u8")
    # Use fast [0, 0xFF] loop when LO_L|LO_R == 0 and HI_L == HI_R == 0xFF
    ld_a(R8_LO_L); dp(R8_LO_R); a.op(alu=ALU_OR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 0, "s8b_go_gen")
    ld_a(R8_HI_L); a.op(src=SRC_A, dst=DST_TR); dp(R8_HI_R)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
    sub_imm_a(0x00FF); a.jcond(COND_ZA, 0, "s8b_go_gen")
    a.op(src=SRC_TR, dst=DST_A); a.op(alu=ALU_OR, acc=ACC_A, p=P_RAM)
    sub_imm_a(0x00FF); a.jcond(COND_ZA, 0, "s8b_go_gen")
    st_imm(T7, 0xFF00)
    # Emit R8_N RIGHT before s8b_lp_u8 so b1_0_a/b2_0_a is ready in ~24 cyc << 33.3!
    ld_a(R8_N)
    send_inline(SRC_A)
    ld_a(R8_CADDR)
    a.op(src=SRC_A, dst=DST_TRB)        # keep CADDR in TRB across fast loop
    # Fast [0, 0xFF] loop (overlaps addr decrement, R range test, and IDX dec with RQM=1):
    #   Gap 1 (addr -> packed_lr): <= 7 cyc post-RQM=0 (FastROM budget 12.7)
    #   Gap 2 (packed_lr -> addr): <= 23 cyc post-RQM=0 (FastROM budget 29.0)
    a.label("s8b_lp_u8")
    dda_advance(R8_LSL)                 # ends with B = new_LH
    dp(T7)                              # DP = 0xFF00
    a.op(src=SRC_B, dst=DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 1, "s8u_lok")
    a.jcond(COND_SA0, 1, "s8u_l0")
    a.ld(DST_B, 0x00FF)
    a.jp("s8u_lok")
    a.label("s8u_l0")
    a.ld(DST_B, 0x0000)
    a.label("s8u_lok")
    a.op(src=SRC_B, dst=DST_TR)         # TR = clamped L
    dda_advance(R8_RSL)                 # ends with B = new_RH
    a.op(src=SRC_TRB, dst=DST_DR)       # emit addr
    # Overlap TRB -= 4 (using K, preserving B/TR) and R range test with RQM=1
    a.op(src=SRC_TRB, dst=DST_A)
    a.ld(DST_K, 4)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_K)
    a.op(src=SRC_A, dst=DST_TRB)
    dp(T7)
    a.op(src=SRC_B, dst=DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_RAM)
    a.label("s8u_wa")
    a.jcond(COND_RQM, 1, "s8u_wa")      # preserves ZA/SA0/B/TR
    # Gap 1: clamp B (R) using pre-computed ZA/SA0 + pack + emit (<= 7 cyc)
    a.jcond(COND_ZA, 1, "s8u_rok")
    a.jcond(COND_SA0, 1, "s8u_r0")
    a.ld(DST_B, 0x00FF)
    a.jp("s8u_rok")
    a.label("s8u_r0")
    a.ld(DST_B, 0x0000)
    a.label("s8u_rok")
    a.op(alu=ALU_XCHG, acc=ACC_B)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_B, dst=DST_DR)         # emit (r<<8)|l
    # Overlap R8_IDX decrement with RQM=1
    dp(R8_IDX)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_RAM)
    a.label("s8u_wd")
    a.jcond(COND_RQM, 1, "s8u_wd")      # preserves ZA
    a.jcond(COND_ZA, 0, "s8b_lp_u8")
    a.op(src=SRC_TRB, dst=DST_A); st_a(R8_CADDR)
    a.jp("s8b_last")

    # General arbitrary [lo, hi] fallback loop
    a.label("s8b_go_gen")
    ld_a(R8_N)
    send_inline(SRC_A)
    a.label("s8b_lp")
    dda_advance(R8_LSL)
    dda_advance(R8_RSL)
    ld_a(R8_LH); st_imm(T4, R8_LO_L); a.call("sub_clamp_pair"); a.op(src=SRC_A, dst=DST_TR)
    ld_a(R8_CADDR)
    a.op(src=SRC_A, dst=DST_DR)         # emit addr
    sub_imm_a(4); st_a(R8_CADDR)
    a.label("s8b_wa")
    a.jcond(COND_RQM, 1, "s8b_wa")
    # Gap 1: clamp R + pack + emit
    ld_a(R8_RH); st_imm(T4, R8_LO_R); a.call("sub_clamp_pair")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_A, dst=DST_DR)         # emit (r<<8)|l
    a.label("s8b_wd")
    a.jcond(COND_RQM, 1, "s8b_wd")
    dp(R8_IDX)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_RAM)
    a.jcond(COND_ZA, 0, "s8b_lp")

    # Final step emits pre-clamped packed word in T5 (Gap 2 <= 10 cyc, Gap 1 <= 8 cyc)
    a.label("s8b_last")
    ld_a(R8_CADDR)
    a.op(src=SRC_A, dst=DST_DR)         # emit last addr
    sub_imm_a(4); st_a(R8_CADDR)
    a.label("s8b_lwa")
    a.jcond(COND_RQM, 1, "s8b_lwa")
    ld_a(T5)
    a.op(src=SRC_A, dst=DST_DR)         # emit last (r<<8)|l
    a.label("s8b_lwd")
    a.jcond(COND_RQM, 1, "s8b_lwd")

    # Update addr/py for N > 0, then fall through to save unclamped TL/TR
    ld_a(R8_BASE_FLAG); test_a(); a.jcond(COND_ZA, 0, "s8b_sv2")
    mov(R8_ADDR1, R8_CADDR); mov(R8_PY1, T6)
    a.jp("s8b_sv_lr")
    a.label("s8b_sv2")
    mov(R8_ADDR2, R8_CADDR); mov(R8_PY2, T6)
    a.label("s8b_sv_lr")
    dp(R8_TL); a.op(src=SRC_RAM, dst=DST_TR, dpl=DPL_INC); a.op(src=SRC_RAM, dst=DST_TRB)
    ld_a(R8_BASE_FLAG); test_a(); a.jcond(COND_ZA, 0, "s8b_sv2_lr")
    dp(R8_L1); a.jp("s8b_sv_do")
    a.label("s8b_sv2_lr")
    dp(R8_L2)
    a.label("s8b_sv_do")
    a.op(src=SRC_TR, dst=DST_RAM, dpl=DPL_INC); a.op(src=SRC_TRB, dst=DST_RAM)
    a.ret()

    a.label("sub_calc_tv2")
    # Out: A = 0xFF80 if d8 < 0 else (0x0380 if v2_pin else R_V2_BASE + out1)
    ld_a(R_D8); test_a()
    a.jcond(COND_SA0, 0, "ctv2_p")
    a.ld(DST_A, 0xFF80); a.ret()
    a.label("ctv2_p")
    ld_a(R_V2_PIN); test_a()
    a.jcond(COND_ZA, 1, "ctv2_b")
    a.ld(DST_A, 0x0380); a.ret()
    a.label("ctv2_b")
    ld_a(R_V2_BASE); add_mem(R_OUT1); a.ret()

    return a.finalize()


def write_mif(path: Path, words: list[int], width: int, depth: int):
    hex_w = (width + 3) // 4
    lines = [
        "-- Copyright (C) 2026 the FES contributors",
        "-- SPDX-License-Identifier: GPL-3.0-or-later",
        "-- Clean open-source SNES DSP-4 image generated by fes/dsp4_clean.py; do not edit by hand.",
        f"WIDTH={width};",
        f"DEPTH={depth};",
        "ADDRESS_RADIX=HEX;",
        "DATA_RADIX=HEX;",
        "CONTENT BEGIN",
    ]
    for i, w in enumerate(words):
        lines.append(f"  {i:03X} : {w:0{hex_w}X};")
    lines.append("END;")
    path.write_text("\n".join(lines) + "\n")


def main() -> int:
    prog = build_program()
    data = build_data()
    used = max((i + 1 for i, w in enumerate(prog) if w != 0), default=0)
    if "--check" in sys.argv:
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            tp = Path(td) / "p.mif"
            tdp = Path(td) / "d.mif"
            write_mif(tp, prog, 24, PROG_DEPTH)
            write_mif(tdp, data, 16, DATA_DEPTH)
            ok = (OUT_PROG.read_text() == tp.read_text()) and (OUT_DATA.read_text() == tdp.read_text())
        if not ok:
            print("dsp4_clean MIF mismatch", file=sys.stderr)
            return 1
        print(f"OK ({used}/{PROG_DEPTH} prog words, {DATA_DEPTH} data words)")
        return 0
    write_mif(OUT_PROG, prog, 24, PROG_DEPTH)
    write_mif(OUT_DATA, data, 16, DATA_DEPTH)
    print(f"Wrote {OUT_PROG.name} ({used}/{PROG_DEPTH} words) and {OUT_DATA.name} ({DATA_DEPTH} words)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
