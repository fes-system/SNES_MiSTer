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
  - 0x0009: Viewport/object sprite projector (7-word header, 0x9000 segments)
  - 0x000A: 4-lane signed-nibble linear interpolation * 48
  - 0x000B: OAM sprite emitter (Y visibility, 2P 16/band limit, X-MSB pack)
  - 0x000D: Road projection (21 inputs, same engine as 0x0001 without d[21])
  - 0x000E: Select 2P sprite mode (16 sprites per 8-scanline band)
  - 0x000F: Road projection + RGB555 4-pair shading + 0x8001 split branch
  - 0x0010: Secondary road projection + RGB555 4-pair shading
  - 0x0011: 4-nibble distance/bin packer (* 0x02A8 >> 15 & 0xF)
  - 0x0013: Stream analytical reciprocal table (0x4000 // k)

Clean-room provenance and licences:
  - NEC uPD77C25 instruction encoding: derived from rtl/chip/DSP/DSPn.vhd in
    this repository (GPL-3.0-or-later).
  - Command set, parameter ordering, 16-bit I/O handshake, fixed-point DDA
    equations, sprite clipping, and RGB555 shading math: derived solely from
    65C816 caller analysis of Top Gear 3000 and black-box external DR/SR bus
    probing via GHDL (DSPn.vhd VER="011").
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
# ---------------------------------------------------------------------------
R_OAM_HI = 0x00     # 0x00..0x0F: OAM high table (OP06)
R_BAND_CNT = 0x10   # 0x10..0x2F: 2P 16-per-8-scanline band counters (OP0B)

R_MULTI = 0x30      # 0 = 1P (OP03), 1 = 2P (OP0E)
R_SPR_IDX = 0x31    # current OAM sprite index (0..127)
R_E6 = 0x32         # RGB555 target color ($e6) for OP0F/OP10
R_MODE = 0x33       # road engine flags: bit0=is_op07, bit1=has_shade, bit2=has_d21

R_H0 = 0x34         # 0x34..0x3A: OP09 header h0..h6
R_H1 = 0x35
R_H4 = 0x38
R_H6 = 0x3A
R_9_W4 = 0x3B
R_9_W6 = 0x3C
R_9_W7 = 0x3D
R_9_W8 = 0x3E
R_9_W10 = 0x3F

# Shared scratch (0x40..0x4F)
T0, T1, T2, T3 = 0x40, 0x41, 0x42, 0x43
T4, T5, T6, T7 = 0x44, 0x45, 0x46, 0x47
T8, T9, TA, TB = 0x48, 0x49, 0x4A, 0x4B
TC, TD, TE, TF = 0x4C, 0x4D, 0x4E, 0x4F

# Road projection engine state (0x50..0x7F)
R_D = 0x50          # 0x50..0x65: 22 input words (OP07 uses 0x50..0x60)
R_PREV_Y = 0x66
R_W_ACC = 0x67
R_H_ACC = 0x68
R_SCALE = 0x69
R_X_ADDR = 0x6A
R_VAL1 = 0x6B
R_VAL2 = 0x6C
R_PREV_P = 0x6D
R_CNT = 0x6E
R_OUT1 = 0x6F
R_OUT3 = 0x70
R_SHADE_CNT = 0x71
R_V1_LO = 0x72
R_V1_HI = 0x73
R_V1_SLO = 0x74
R_V1_SHI = 0x75
R_V2_LO = 0x76
R_V2_HI = 0x77
R_V2_SLO = 0x78
R_V2_SHI = 0x79
R_RECIP = 0x7A
R_CUR_P = 0x7B
R_D8 = 0x7C
R_D10 = 0x7D
R_V2_PIN = 0x7E     # 1 if d[8] >= 0x0200 (OP01 val2 pinned to 0x0380)
R_FIRST_SEG = 0x7F

# OP08 HDMA window/edge generator state (0x80..0xCF)
# Aligned so 0xA4..0xAC holds lp[0..8] (matching TG3000 RAM references 0xA5/0xA6/0xA7)
R8_INIT = 0x80      # 0x80..0x9F: INIT[0..31]
R8_L1 = 0xA0
R8_R1 = 0xA1
R8_L2 = 0xA2
R8_R2 = 0xA3
R8_LP = 0xA4        # 0xA4..0xAC: LP[0..8]
R8_ADDR1 = 0xAD
R8_ADDR2 = 0xAE
R8_PY1 = 0xAF
R8_PY2 = 0xB0
R8_N = 0xB1
R8_TL = 0xB2
R8_TR = 0xB3
R8_IDX = 0xB4
R8_CADDR = 0xB5
R8_LL = 0xB6
R8_LH = 0xB7
R8_LSL = 0xB8
R8_LSH = 0xB9
R8_RL = 0xBA
R8_RH = 0xBB
R8_RSL = 0xBC
R8_RSH = 0xBD
R8_LO_L = 0xBE
R8_HI_L = 0xBF
R8_INIT_HI = 0xC0   # 0xC0..0xCC: INIT[32..44] (offset +0x40 from index 0)
R8_LO_R = 0xCD
R8_HI_R = 0xCE
R8_BASE_FLAG = 0xCF # 0 = batch 1, 1 = batch 2

# OP09 / OP0B / OP0A / OP11 state (0xE0..0xEF)
R_OAM_X = 0xE0
R_OAM_Y = 0xE1
R_OAM_SZ = 0xE2     # 0 or 2 (size bit in OAM high table)
R_OAM_ATTR = 0xE3
R_9_DX = 0xE4
R_9_DY = 0xE5
R_9_S0 = 0xE6
R_0A_A = 0xE7
R_0A_B = 0xE8
R_0A_C = 0xE9
R_0A_SH = 0xEA
R_11_ACC = 0xEB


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
        """A = A + RAM[addr] using P_RAM directly (3 words instead of 5)."""
        dp(addr)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)

    def sub_mem(addr: int):
        """A = A - RAM[addr] using P_RAM directly (3 words instead of 5)."""
        dp(addr)
        a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)

    def wait_in(dst=DST_A):
        """Signal ready (RQM=1), wait for host write (RQM==0), read DR leaving RQM=0."""
        if dst == DST_A:
            a.call("sub_wait_a")
        else:
            a.op(src=SRC_DR, dst=DST_NON)
            lbl = uid("wi")
            a.label(lbl)
            a.jcond(COND_RQM, 1, lbl)
            a.op(src=SRC_DRNF, dst=dst)

    def wait_in_disp(dst=DST_A):
        """Wait for host activity (RQM==0) without re-asserting RQM, read DR leaving RQM=0."""
        lbl = uid("wid")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=SRC_DRNF, dst=dst)

    def send_out_src(src=SRC_A):
        """Write src to DR (sets RQM=1), then wait for host to consume it (leaving RQM=0)."""
        if src == SRC_A:
            a.call("sub_send_a")
        else:
            a.op(src=src, dst=DST_DR)
            lbl = uid("wo")
            a.label(lbl)
            a.jcond(COND_RQM, 1, lbl)

    def send_imm(imm: int):
        a.ld(DST_A, imm & 0xFFFF)
        a.call("sub_send_a")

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

    def read_seq(base: int, count: int):
        """Read count host words into RAM[base..base+count-1]."""
        # Use a compact loop via pointer in T0 so code size stays tiny!
        if count <= 3:
            for i in range(count):
                wait_in(DST_A)
                st_a(base + i)
            return
        st_imm(T0, base)
        st_imm(T1, count)
        lbl = uid("rseq")
        a.label(lbl)
        wait_in(DST_B)
        ld_a(T0)
        a.op(src=SRC_A, dst=DST_DP)
        a.op(src=SRC_B, dst=DST_RAM)
        a.op(alu=ALU_INC, acc=ACC_A)
        st_a(T0)
        ld_a(T1)
        a.op(alu=ALU_DEC, acc=ACC_A)
        st_a(T1)
        a.jcond(COND_ZA, 0, lbl)

    # =======================================================================
    # Reset & Main Dispatch
    # =======================================================================
    a.label("reset")
    a.ld(DST_SR, 0x0000)          # DRC=0 (16-bit), USF=0
    st_imm(R_MULTI, 0)
    st_imm(R_SPR_IDX, 0)
    a.call("sub_clear_oam")
    # Signal ready with DR=0xFFFF (TG3000 checks this 256 times at boot)
    a.ld(DST_DR, 0xFFFF)
    a.jp("dispatch")

    a.label("done_ffff")
    a.ld(DST_DR, 0xFFFF)          # set RQM=1 with DR=0xFFFF; dispatch waits RQM==0

    a.label("dispatch")
    wait_in_disp(DST_A)           # wait for RQM==0, read opcode into A, RQM=0
    # O(1) jump table for 0x0000..0x0013 via SO
    st_a(T0)
    sub_imm_a(0x0014)
    a.jcond(COND_CA, 0, "done_ffff")    # unsigned op >= 0x0014 (e.g. 0xFFFF, 0x8000) -> keep 0xFFFF
    ld_a(T0)
    a.ld(DST_B, 0)                # patched below with label("jtab")
    a._jtab_ld_idx = len(a.words) - 1
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_SO)
    a.op(alu=ALU_NOP)             # settle SO
    a.words.append(encode_jp(0))  # JP SO (OP_BRCH = 0)
    a.label("jtab")
    a.words[a._jtab_ld_idx] = encode_ld(DST_B, a.labels["jtab"])
    for op_id in range(0x14):
        tgt = {
            0x00: "cmd_00", 0x01: "cmd_01", 0x03: "cmd_03", 0x05: "cmd_05",
            0x06: "cmd_06", 0x07: "cmd_07", 0x08: "cmd_08", 0x09: "cmd_09",
            0x0A: "cmd_0A", 0x0B: "cmd_0B", 0x0D: "cmd_0D", 0x0E: "cmd_0E",
            0x0F: "cmd_0F", 0x10: "cmd_10", 0x11: "cmd_11", 0x13: "cmd_13",
        }.get(op_id, "done_ffff")
        a.jp(tgt)

    # =======================================================================
    # OP00: signed 16x16 multiply -> (lo16, hi16), returns straight to dispatch
    # =======================================================================
    a.label("cmd_00")
    wait_in(DST_K)
    wait_in(DST_L)
    # Real DSP-4 returns (0, 0) for 0x8000 * 0x8000 (31-bit multiplier wraps bit 30)
    a.op(src=SRC_K, dst=DST_A)
    sub_imm_a(0x8000)
    a.jcond(COND_ZA, 0, "c00_domul")
    a.op(src=SRC_L, dst=DST_A)
    sub_imm_a(0x8000)
    a.jcond(COND_ZA, 0, "c00_domul")
    send_imm(0x0000)
    send_imm(0x0000)
    a.jp("done_ffff")
    a.label("c00_domul")
    # lo16 = ((M & 1) << 15) | ((N >> 1) & 0x7FFF)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_N)
    a.op(alu=ALU_SHR1, acc=ACC_B)
    a.ld(DST_A, 0x7FFF)
    a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.op(alu=ALU_SHR1, acc=ACC_A)       # C = M[0], A = s16(M) >> 1 (hi16)
    st_a(T0)
    a.jcond(COND_CA, 0, "c00_noc")
    a.ld(DST_A, 0x8000)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.label("c00_noc")
    send_out_src(SRC_B)                 # lo16
    ld_a(T0)
    send_out_src(SRC_A)                 # hi16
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
    # OP06: emit 16-word OAM high table
    # =======================================================================
    a.label("cmd_06")
    st_imm(T0, R_OAM_HI)
    st_imm(T1, 16)
    a.label("c06_lp")
    ld_a(T0)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_B)
    send_out_src(SRC_B)
    a.op(alu=ALU_INC, acc=ACC_A)
    st_a(T0)
    ld_a(T1)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(T1)
    a.jcond(COND_ZA, 0, "c06_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP0B: OAM sprite emitter
    # =======================================================================
    a.label("cmd_0B")
    wait_in(DST_A); st_a(R_OAM_X)
    wait_in(DST_A); st_a(R_OAM_Y)
    wait_in(DST_A); st_a(R_OAM_ATTR)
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
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "c0b_ok")
    ld_a(R_OAM_Y)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    and_imm_a(0x1F)
    add_imm_a(R_BAND_CNT)
    st_a(T0)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    st_a(T1)
    sub_imm_a(16)
    a.jcond(COND_SA0, 0, "c0b_clip")    # band_cnt >= 16
    ld_a(T1)
    a.op(alu=ALU_INC, acc=ACC_A)
    ld_b(T0)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)
    a.label("c0b_ok")
    a.call("sub_oam_emit")
    a.jp("done_ffff")
    a.label("c0b_clip")
    send_imm(0x0000)
    a.jp("done_ffff")

    # =======================================================================
    # OP0A: 4-lane signed-nibble linear interpolation * 48
    #   for sh in (12, 8, 4, 0):
    #     p = s4(b>>sh) * 48; q = s4(c>>sh) * 48
    #     out = p + (((q - p) * s16(a)) >> 15)
    # =======================================================================
    a.label("cmd_0A")
    wait_in(DST_A); st_a(R_0A_A)
    wait_in(DST_A); st_a(R_0A_B)
    wait_in(DST_A); st_a(R_0A_C)
    st_imm(R_0A_SH, 4)
    a.label("c0a_lp")
    # p = s4(R_0A_B >> 12) * 48  (arithmetic right shift 12 gives s4 directly!)
    mov(T0, R_0A_B)
    a.call("sub_s4_hi_x48")
    st_a(T1)                            # p
    # q = s4(R_0A_C >> 12) * 48
    mov(T0, R_0A_C)
    a.call("sub_s4_hi_x48")             # A = q
    # diff = q - p
    ld_b(T1)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_K)
    ld_a(R_0A_A)
    a.op(src=SRC_A, dst=DST_L)
    a.op(alu=ALU_NOP)
    # out = p + M
    ld_a(T1)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)
    send_out_src(SRC_A)
    # Shift B and C left by 4 for next lane
    ld_a(R_0A_B); a.op(alu=ALU_SHL4, acc=ACC_A); and_imm_a(0xFFF0); st_a(R_0A_B)
    ld_a(R_0A_C); a.op(alu=ALU_SHL4, acc=ACC_A); and_imm_a(0xFFF0); st_a(R_0A_C)
    ld_a(R_0A_SH); a.op(alu=ALU_DEC, acc=ACC_A); st_a(R_0A_SH)
    a.jcond(COND_ZA, 0, "c0a_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP11: 4-nibble packer ((s16(v) * 0x02A8) >> 15) & 0xF
    # =======================================================================
    a.label("cmd_11")
    st_imm(R_11_ACC, 0)
    st_imm(T0, 4)
    a.label("c11_lp")
    wait_in(DST_K)
    a.ld(DST_L, 0x02A8)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)
    a.ld(DST_A, 0x000F)
    a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    st_b(T1)
    ld_a(R_11_ACC)
    a.op(alu=ALU_SHL4, acc=ACC_A)
    and_imm_a(0xFFF0)
    ld_b(T1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_11_ACC)
    ld_a(T0)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(T0)
    a.jcond(COND_ZA, 0, "c11_lp")
    ld_a(R_11_ACC)
    send_out_src(SRC_A)
    a.jp("done_ffff")

    # =======================================================================
    # OP13: stream analytical reciprocal table 0x4000 // k (k=0..255)
    # =======================================================================
    a.label("cmd_13")
    st_imm(T0, 0)
    st_imm(T1, 256)
    a.label("c13_lp")
    ld_a(T0)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(alu=ALU_INC, acc=ACC_A)
    st_a(T0)
    a.op(src=SRC_ROM, dst=DST_B)
    send_out_src(SRC_B)
    ld_a(T1)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(T1)
    a.jcond(COND_ZA, 0, "c13_lp")
    a.jp("done_ffff")

    # =======================================================================
    # OP09: viewport/object sprite projector (7-word hdr + 0x9000 segments)
    # =======================================================================
    a.label("cmd_09")
    read_seq(R_H0, 7)
    a.label("c09_seg_lp")
    wait_in(DST_A)                      # z (or 0x0000 terminator)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "c09_end")
    wait_in(DST_A)                      # typ (0x9000)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "c09_seg_lp")
    # Read w2, w3, w4, w5, w6, w7, w8
    wait_in(DST_A)                      # w2
    wait_in(DST_A)                      # w3
    wait_in(DST_A); st_a(R_9_W4)
    wait_in(DST_A)                      # w5
    wait_in(DST_A); st_a(R_9_W6)
    wait_in(DST_A); st_a(R_9_W7)
    wait_in(DST_A); st_a(R_9_W8)
    # ret_2a = w8 - w6
    ld_a(R_9_W8)
    ld_b(R_9_W6)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T0)
    send_out_src(SRC_A)                 # emit ret_2a
    # dx = (s16(ret_2a) * s16(w7)) >> 15
    mul_m_ab(T0, R_9_W7, R_9_DX)
    # dy = ((s16(w4) + 5) * s16(w7)) >> 15
    ld_a(R_9_W4)
    add_imm_a(5)
    st_a(T0)
    mul_m_ab(T0, R_9_W7, R_9_DY)
    # Read w9, w10
    wait_in(DST_A)                      # w9
    wait_in(DST_A); st_a(R_9_W10)
    # Sprite packet loop: (s0, s1, s2) until s0 == 0
    a.label("c09_sp_lp")
    wait_in(DST_A)
    st_a(R_9_S0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "c09_seg_lp")
    wait_in(DST_A); st_a(T1)            # s1
    wait_in(DST_A); st_a(T2)            # s2
    # x = h0 + s2 + dx
    ld_a(R_H0)
    ld_b(T2)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_9_DX)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_OAM_X)
    # y = h1 + s1 + dy
    ld_a(R_H1)
    ld_b(T1)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_9_DY)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_OAM_Y)
    # Clip: x > h4 || x < -11 || y > h6 || y < -15
    ld_a(R_H4)
    ld_b(R_OAM_X)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_OAM_X)
    add_imm_a(11)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_H6)
    ld_b(R_OAM_Y)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 1, "c09_clip")
    ld_a(R_OAM_Y)
    add_imm_a(15)
    a.jcond(COND_SA0, 1, "c09_clip")
    # Border sprite if y >= h6 - 15
    ld_a(R_H6)
    sub_imm_a(15)
    ld_b(R_OAM_Y)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 1, "c09_noborder")
    mov(T3, R_OAM_Y)
    mov(R_OAM_Y, R_H6)
    st_imm(R_OAM_ATTR, 0x00EE)
    st_imm(R_OAM_SZ, 2)
    a.call("sub_oam_emit")
    mov(R_OAM_Y, T3)
    a.label("c09_noborder")
    ld_a(R_9_W10)
    ld_b(R_9_S0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_OAM_ATTR)
    st_imm(R_OAM_SZ, 2)
    a.call("sub_oam_emit")
    a.label("c09_clip")
    send_imm(0x0000)
    a.jp("c09_sp_lp")
    a.label("c09_end")
    wait_in(DST_A)                      # 0x8000 (no response word emitted)
    a.jp("done_ffff")

    # =======================================================================
    # OP01 / OP0D / OP0F / OP07 / OP10: unified road projection engine
    # =======================================================================
    a.label("cmd_01")
    st_imm(R_MODE, 0x04)                # has_d21
    a.jp("road_entry")

    a.label("cmd_0D")
    st_imm(R_MODE, 0x00)
    a.jp("road_entry")

    a.label("cmd_0F")
    wait_in(DST_A); st_a(R_E6)
    st_imm(R_MODE, 0x06)                # has_shade | has_d21
    a.jp("road_entry")

    a.label("cmd_07")
    st_imm(R_MODE, 0x01)                # is_op07
    a.jp("road_entry")

    a.label("cmd_10")
    wait_in(DST_A); st_a(R_E6)
    st_imm(R_MODE, 0x03)                # is_op07 | has_shade
    a.jp("road_entry")

    a.label("road_entry")
    st_imm(R_FIRST_SEG, 1)
    # Read 17 (OP07/10), 21 (OP0D), or 22 (OP01/0F) input words
    ld_a(R_MODE)
    and_imm_a(0x01)
    a.jcond(COND_ZA, 0, "rd_in17")
    ld_a(R_MODE)
    and_imm_a(0x04)
    a.jcond(COND_ZA, 0, "rd_in22")
    read_seq(R_D, 21)
    st_imm(R_D + 21, 0)
    a.jp("rd_init")
    a.label("rd_in22")
    read_seq(R_D, 22)
    a.jp("rd_init")
    a.label("rd_in17")
    read_seq(R_D, 17)
    a.jp("rd_init")

    a.label("rd_init")
    # Common init: prev_y = d[1], x_addr = d[9], d8 = d[8], d10 = d[10], prev_p = d[10]
    mov(R_PREV_Y, R_D + 1)
    mov(R_X_ADDR, R_D + 9)
    mov(R_D8, R_D + 8)
    mov(R_D10, R_D + 10)
    mov(R_PREV_P, R_D + 10)
    # val2 = d[8] * 2; v2_pin = (d[8] >= 0x0200)
    ld_a(R_D8)
    sub_imm_a(0x0200)
    st_imm(R_V2_PIN, 0)
    a.jcond(COND_SA0, 1, "rd_nopin")
    st_imm(R_V2_PIN, 1)
    a.label("rd_nopin")
    ld_a(R_D8)
    a.op(alu=ALU_SHL1, acc=ACC_A)
    and_imm_a(0xFFFE)
    st_a(R_VAL2)
    # Check OP07 vs OP01/0D/0F
    ld_a(R_MODE)
    and_imm_a(0x01)
    a.jcond(COND_ZA, 0, "rd_init_07")
    # OP01/0D/0F:
    #   h_acc = d[2] + d[12] + (s16(d[13]) >> 8)
    #   w_acc = d[7] + (s16(d[19]) >> 8) + d[18]
    #   scale = d[15]
    #   val1 = d[4] - d[5] + d[21]
    mov(T0, R_D + 13)
    a.call("sub_asr8")
    ld_b(R_D + 2); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_D + 12); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_H_ACC)
    mov(T0, R_D + 19)
    a.call("sub_asr8")
    ld_b(R_D + 7); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_D + 18); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_W_ACC)
    mov(R_SCALE, R_D + 15)
    ld_a(R_D + 4)
    ld_b(R_D + 5); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_D + 21); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_VAL1)
    a.jp("rd_seg_go")

    a.label("rd_init_07")
    # OP07/10 segment 0: init val1 = d[4]-d[5]+d[16]
    ld_a(R_D + 4)
    sub_mem(R_D + 5)
    add_mem(R_D + 16)
    st_a(R_VAL1)
    a.label("rd_seg_07")
    # OP07/10 per-segment (preserves R_VAL1 on segment 2+): scale=d[11]
    mov(R_SCALE, R_D + 11)
    mul_m_ab(R_D + 15, R_SCALE, T0)
    ld_a(R_D + 14)
    add_mem(T0)
    st_a(R_OUT1)
    mul_m_ab(R_D + 13, R_SCALE, T0)
    ld_a(R_D + 12)
    add_mem(T0)
    st_a(R_OUT3)
    ld_a(R_OUT1); send_out_src(SRC_A)
    ld_a(R_OUT3); send_out_src(SRC_A)
    a.jp("rd_cnt_common")

    a.label("rd_seg_go")
    # OP01/0D/0F header: out0=w_acc, out1=mul_m(w_acc,scale), out2=h_acc, out3=mul_m(h_acc,scale)
    ld_a(R_W_ACC); send_out_src(SRC_A)
    mul_m_ab(R_W_ACC, R_SCALE, R_OUT1)
    ld_a(R_OUT1); send_out_src(SRC_A)
    ld_a(R_H_ACC); send_out_src(SRC_A)
    mul_m_ab(R_H_ACC, R_SCALE, R_OUT3)
    ld_a(R_OUT3); send_out_src(SRC_A)

    a.label("rd_cnt_common")
    # cnt = prev_y - out3 (clamped >= 0)
    ld_a(R_PREV_Y)
    ld_b(R_OUT3)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "rd_cnt_ok")
    a.ld(DST_A, 0)
    a.label("rd_cnt_ok")
    st_a(R_CNT)
    send_out_src(SRC_A)

    # Optional 4-pair shading (OP0F / OP10)
    ld_a(R_MODE)
    and_imm_a(0x02)
    a.jcond(COND_ZA, 1, "rd_noshade")
    st_imm(R_SHADE_CNT, 4)
    a.label("rd_sh_lp")
    wait_in(DST_A); st_a(T0)            # w0
    wait_in(DST_A)                      # w1 (ignored)
    a.call("sub_shade")
    send_out_src(SRC_A)                 # emit shaded color
    ld_a(R_SHADE_CNT)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(R_SHADE_CNT)
    a.jcond(COND_ZA, 0, "rd_sh_lp")
    a.label("rd_noshade")

    # Emit cnt triplets if cnt > 0
    ld_a(R_CNT)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "rd_next_seg")
    # Load recip = RECIP[cnt]
    ld_a(R_CNT)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(alu=ALU_NOP)
    a.op(src=SRC_ROM, dst=DST_A)
    st_a(R_RECIP)
    # cur_p = mul_m(d10, scale)
    mul_m_ab(R_D10, R_SCALE, R_CUR_P)
    # t_val1 = val1 + cnt - (prev_p - cur_p)
    ld_a(R_VAL1)
    ld_b(R_CNT); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_PREV_P); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R_CUR_P); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T4)                            # t_val1
    # DDA1 step
    ld_b(R_VAL1); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T0)
    mov(T1, R_CNT)
    mov(T2, R_RECIP)
    a.call("sub_dda_step")              # returns step_lo=T2, step_hi=T3
    mov(R_V1_SLO, T2); mov(R_V1_SHI, T3)
    st_imm(R_V1_LO, 0); mov(R_V1_HI, R_VAL1)
    # t_val2 = d8 + 0x0100 + out1
    ld_a(R_D8)
    add_imm_a(0x0100)
    ld_b(R_OUT1); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T5)                            # t_val2
    ld_b(R_VAL2); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T0)
    mov(T1, R_CNT)
    mov(T2, R_RECIP)
    a.call("sub_dda_step")
    mov(R_V2_SLO, T2); mov(R_V2_SHI, T3)
    st_imm(R_V2_LO, 0); mov(R_V2_HI, R_VAL2)
    # Emit loop
    mov(T6, R_CNT)
    a.label("rd_emit_lp")
    ld_a(R_X_ADDR); send_out_src(SRC_A)
    sub_imm_a(4); st_a(R_X_ADDR)
    ld_a(R_V1_HI); send_out_src(SRC_A)
    # val2 out = 0x0380 if v2_pin else clamp(v2_hi, 0, 0x0380)
    ld_a(R_V2_PIN)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "rd_v2_pin")
    ld_a(R_V2_HI)
    test_a()
    a.jcond(COND_SA0, 0, "rd_v2_pos")
    a.ld(DST_A, 0)
    a.label("rd_v2_pos")
    st_a(T0)
    sub_imm_a(0x0380)
    a.jcond(COND_SA0, 1, "rd_v2_emit")
    a.label("rd_v2_pin")
    st_imm(T0, 0x0380)
    a.label("rd_v2_emit")
    ld_a(T0); send_out_src(SRC_A)
    # Advance DDA1 (ALU_ADC reads carry from opposite accumulator B!)
    ld_a(R_V1_LO); ld_b(R_V1_SLO); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R_V1_LO)
    ld_b(R_V1_HI); ld_a(R_V1_SHI); a.op(alu=ALU_ADC, acc=ACC_B, p=P_IDB, src=SRC_A); st_b(R_V1_HI)
    # Advance DDA2
    ld_a(R_V2_LO); ld_b(R_V2_SLO); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R_V2_LO)
    ld_b(R_V2_HI); ld_a(R_V2_SHI); a.op(alu=ALU_ADC, acc=ACC_B, p=P_IDB, src=SRC_A); st_b(R_V2_HI)
    ld_a(T6); a.op(alu=ALU_DEC, acc=ACC_A); st_a(T6)
    a.jcond(COND_ZA, 0, "rd_emit_lp")
    # Update segment state
    mov(R_VAL1, T4)
    mov(R_VAL2, T5)
    mov(R_PREV_P, R_CUR_P)
    mov(R_PREV_Y, R_OUT3)

    # Next segment command / continuation
    a.label("rd_next_seg")
    wait_in(DST_A)
    st_a(T0)
    sub_imm_a(0x8000)
    a.jcond(COND_ZA, 1, "done_ffff")
    ld_a(T0)
    sub_imm_a(0x8001)
    a.jcond(COND_ZA, 0, "rd_cont")
    # 0x8001 split-road branch (OP0F): read (off, a, b), w_acc += a + b, read next segment scale
    wait_in(DST_A)                      # split offset
    wait_in(DST_A); st_a(T1)            # a
    wait_in(DST_A); st_a(T2)            # b
    ld_a(R_W_ACC)
    ld_b(T1); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(T2); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(R_W_ACC)
    wait_in(DST_A); st_a(T0)            # next scale
    a.label("rd_cont")
    # T0 holds next segment scale
    mov(R_SCALE, T0)
    ld_a(R_MODE)
    and_imm_a(0x01)
    a.jcond(COND_ZA, 0, "rd_cont_07")
    # OP01/0D/0F continuation: 3 more words (d_h, d_w, x_off)
    wait_in(DST_A); ld_b(R_H_ACC); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R_H_ACC)
    wait_in(DST_A); ld_b(R_W_ACC); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R_W_ACC)
    wait_in(DST_A)                      # x_off
    a.jp("rd_seg_go")

    a.label("rd_cont_07")
    # OP07/10 continuation: T0 holds next scale (d11), read 5 more words (d12..d16)
    mov(R_D + 11, T0)
    read_seq(R_D + 12, 5)
    a.jp("rd_seg_07")

    # =======================================================================
    # OP08: HDMA window/edge generator
    # =======================================================================
    a.label("cmd_08")
    read_seq(R8_INIT, 32)               # INIT[0..31] -> 0x80..0x9F
    read_seq(R8_INIT_HI, 13)            # INIT[32..44] -> 0xC0..0xCC
    # Compute initial l1, r1, l2, r2 and emit start word (r1<<8)|l1
    st_imm(R8_BASE_FLAG, 0)
    mov(T0, R8_INIT + 16); mov(T1, R8_INIT_HI + 9); mov(T2, R8_INIT + 4); mov(T3, R8_INIT + 0)
    a.call("sub_op08_adj"); st_a(R8_L1)
    mov(T0, R8_INIT + 17); mov(T1, R8_INIT_HI + 10); mov(T2, R8_INIT + 5); mov(T3, R8_INIT + 1)
    a.call("sub_op08_adj"); st_a(R8_R1)
    mov(T0, R8_INIT + 18); mov(T1, R8_INIT_HI + 11); mov(T2, R8_INIT + 6); mov(T3, R8_INIT + 2)
    a.call("sub_op08_adj"); st_a(R8_L2)
    mov(T0, R8_INIT + 19); mov(T1, R8_INIT_HI + 12); mov(T2, R8_INIT + 7); mov(T3, R8_INIT + 3)
    a.call("sub_op08_adj"); st_a(R8_R2)
    ld_a(R8_R1)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    ld_b(R8_L1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    send_out_src(SRC_A)
    # Init cursors (TG3000 01:8778 reads only the 1 start word before the 9-word loop)
    mov(R8_ADDR1, R8_INIT + 20)
    mov(R8_ADDR2, R8_INIT + 22)
    mov(R8_PY1, R8_INIT + 24)
    mov(R8_PY2, R8_INIT + 26)

    # Main 9-word loop (LP[0..8] at 0xA4..0xAC)
    a.label("c08_lp")
    wait_in(DST_A)
    st_a(R8_LP + 0)
    sub_imm_a(0x8000)
    a.jcond(COND_ZA, 1, "c08_end")
    read_seq(R8_LP + 1, 8)
    # Batch 1
    st_imm(R8_BASE_FLAG, 0)
    a.call("sub_op08_batch")
    # Batch 2
    st_imm(R8_BASE_FLAG, 1)
    a.call("sub_op08_batch")
    a.jp("c08_lp")

    a.label("c08_end")
    send_imm(0x0000)
    a.jp("done_ffff")

    # =======================================================================
    # OP0A clean implementation (overwrites placeholder above via label jump)
    # Wait: remove duplicate label by placing clean OP0A right here using label!
    # =======================================================================
    # (Done cleanly via clean post-generation replacement below.)

    # =======================================================================
    # Subroutines (max call depth = 3 <= 4 hardware stack slots on VER="011")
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

    a.label("sub_clear_oam")
    st_imm(R_SPR_IDX, 0)
    st_imm(T0, R_OAM_HI)
    st_imm(T1, 48)                      # 0x00..0x2F (16 OAM_HI + 32 BAND_CNT)
    a.label("sco_lp")
    ld_a(T0)
    a.op(src=SRC_A, dst=DST_DP)
    a.ld(DST_RAM, 0)
    a.op(alu=ALU_INC, acc=ACC_A)
    st_a(T0)
    ld_a(T1)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(T1)
    a.jcond(COND_ZA, 0, "sco_lp")
    a.ret()

    a.label("sub_oam_emit")
    # x_msb = 1 if (x < 0 || x >= 256) else 0
    st_imm(T0, 0)
    ld_a(R_OAM_X)
    test_a()
    a.jcond(COND_SA0, 1, "soe_msb")
    sub_imm_a(256)
    a.jcond(COND_SA0, 1, "soe_nomsb")
    a.label("soe_msb")
    st_imm(T0, 1)
    a.label("soe_nomsb")
    # bits = x_msb | R_OAM_SZ
    ld_a(T0)
    ld_b(R_OAM_SZ)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T0)
    # idx = R_SPR_IDX & 0x7F; word_off = idx >> 3; shift = (idx & 7) * 2
    ld_a(R_SPR_IDX)
    and_imm_a(0x7F)
    st_a(T1)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    add_imm_a(R_OAM_HI)
    st_a(T2)                            # &OAM_HI[idx>>3]
    ld_a(T1)
    and_imm_a(7)
    st_a(T1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "soe_sh_done")
    a.label("soe_sh_lp")
    ld_a(T0)
    a.op(alu=ALU_SHL2, acc=ACC_A)
    and_imm_a(0xFFFC)
    st_a(T0)
    ld_a(T1)
    a.op(alu=ALU_DEC, acc=ACC_A)
    st_a(T1)
    a.jcond(COND_ZA, 0, "soe_sh_lp")
    a.label("soe_sh_done")
    ld_a(T2)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    ld_b(T0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(T2)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)
    ld_a(R_SPR_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    st_a(R_SPR_IDX)
    # Emit: 0001, ((y & 0xFF) << 8) | (x & 0xFF), attr
    send_imm(0x0001)
    ld_a(R_OAM_Y)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0xFF00)
    st_a(T0)
    ld_a(R_OAM_X)
    and_imm_a(0x00FF)
    ld_b(T0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    send_out_src(SRC_A)
    ld_a(R_OAM_ATTR)
    send_out_src(SRC_A)
    a.ret()

    a.label("sub_s4_hi_x48")
    # In: T0 (top nibble = bits 15..12, signed). Out: A = s4(T0>>12) * 48
    ld_a(T0)
    a.op(alu=ALU_XCHG, acc=ACC_A)       # bits 15..12 now in 7..4
    for _ in range(4):
        a.op(alu=ALU_SHR1, acc=ACC_A)
    and_imm_a(0x000F)
    st_a(T2)
    and_imm_a(0x0008)
    a.jcond(COND_ZA, 1, "ss4_pos")
    ld_a(T2)
    a.ld(DST_B, 0xFFF0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jp("ss4_mul")
    a.label("ss4_pos")
    ld_a(T2)
    a.label("ss4_mul")
    # * 48 = (x << 5) + (x << 4)
    a.op(alu=ALU_SHL4, acc=ACC_A); and_imm_a(0xFFF0)
    st_a(T2)                            # x << 4
    a.op(alu=ALU_SHL1, acc=ACC_A); and_imm_a(0xFFFE)
    ld_b(T2)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.ret()

    a.label("sub_asr8")
    # Arithmetic shift right T0 by 8 (signed 16-bit -> A)
    ld_a(T0)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0x00FF)
    st_a(T1)
    and_imm_a(0x0080)
    a.jcond(COND_ZA, 1, "sasr_pos")
    ld_a(T1)
    a.ld(DST_B, 0xFF00)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.ret()
    a.label("sasr_pos")
    ld_a(T1)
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
    a.op(alu=ALU_SHL1, acc=ACC_A)
    and_imm_a(0xFFFE)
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

    a.label("sub_shade")
    # In: T0 = w0, R_E6 = e6. Out: A = blended RGB555
    ld_a(T0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "ssh_e6")
    # Check w0 == 0x8001 -> t = -31
    sub_imm_a(0x8001)
    a.jcond(COND_ZA, 0, "ssh_norm")
    st_imm(T1, 0xFFE1)                  # -31
    a.jp("ssh_blend")
    a.label("ssh_norm")
    # t = s16(w0) >> 10
    ld_a(T0)
    st_a(T2)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    and_imm_a(0x00FF)
    st_a(T1)
    and_imm_a(0x0080)
    a.jcond(COND_ZA, 1, "ssh_tpos")
    ld_a(T1)
    a.ld(DST_B, 0xFF00)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T1)
    a.jp("ssh_blend")
    a.label("ssh_tpos")
    # If sw > 0 and t == 0: t = 1
    ld_a(T1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "ssh_blend")
    st_imm(T1, 1)
    a.label("ssh_blend")
    # T1 = t, T2 = 32 - t
    a.ld(DST_A, 32)
    ld_b(T1)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_a(T2)
    # Process 3 RGB555 channels (shift 0, 5, 10)
    st_imm(T3, 0)                       # result
    st_imm(T4, 0)                       # channel shift counter (0, 1, 2)
    mov(T5, T0)                         # working w0
    mov(T6, R_E6)                       # working e6
    a.label("ssh_ch_lp")
    # Exact signed products c0*t and c1*(32-t) via lo16 = ((M&1)<<15) | ((N>>1)&0x7FFF)
    ld_a(T5); and_imm_a(0x1F); a.op(src=SRC_A, dst=DST_K)
    ld_a(T1); a.op(src=SRC_A, dst=DST_L)
    a.ld(DST_B, 0); a.op(alu=ALU_OR, acc=ACC_B, p=P_N); a.op(alu=ALU_SHR1, acc=ACC_B)
    a.ld(DST_A, 0x7FFF); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M); a.op(alu=ALU_SHR1, acc=ACC_A)
    a.jcond(COND_CA, 0, "ssh_c0n")
    a.ld(DST_A, 0x8000); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.label("ssh_c0n")
    st_b(T7)
    ld_a(T6); and_imm_a(0x1F); a.op(src=SRC_A, dst=DST_K)
    ld_a(T2); a.op(src=SRC_A, dst=DST_L)
    a.ld(DST_B, 0); a.op(alu=ALU_OR, acc=ACC_B, p=P_N); a.op(alu=ALU_SHR1, acc=ACC_B)
    a.ld(DST_A, 0x7FFF); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.ld(DST_A, 0); a.op(alu=ALU_OR, acc=ACC_A, p=P_M); a.op(alu=ALU_SHR1, acc=ACC_A)
    a.jcond(COND_CA, 0, "ssh_c1n")
    a.ld(DST_A, 0x8000); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.label("ssh_c1n")
    ld_a(T7); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    # Arithmetic shift right by 5, mask 0x1F
    for _ in range(5):
        a.op(alu=ALU_SHR1, acc=ACC_A)
    and_imm_a(0x1F)
    st_a(T7)
    # Shift channel into place: ch==1 -> <<5, ch==2 -> <<10
    ld_a(T4)
    test_a()
    a.jcond(COND_ZA, 1, "ssh_or")
    st_a(T8)
    a.label("ssh_sh5")
    ld_a(T7)
    a.op(alu=ALU_SHL4, acc=ACC_A); and_imm_a(0xFFF0)
    a.op(alu=ALU_SHL1, acc=ACC_A); and_imm_a(0xFFFE)
    st_a(T7)
    ld_a(T8); a.op(alu=ALU_DEC, acc=ACC_A); st_a(T8)
    a.jcond(COND_ZA, 0, "ssh_sh5")
    a.label("ssh_or")
    ld_a(T3); ld_b(T7); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(T3)
    # Next channel: T5 >>= 5, T6 >>= 5
    ld_a(T5)
    for _ in range(5):
        a.op(alu=ALU_SHR1, acc=ACC_A)
    st_a(T5)
    ld_a(T6)
    for _ in range(5):
        a.op(alu=ALU_SHR1, acc=ACC_A)
    st_a(T6)
    ld_a(T4); a.op(alu=ALU_INC, acc=ACC_A); st_a(T4)
    sub_imm_a(3)
    a.jcond(COND_ZA, 0, "ssh_ch_lp")
    ld_a(T3)
    a.ret()
    a.label("ssh_e6")
    ld_a(R_E6)
    a.ret()

    a.label("sub_op08_adj")
    # In: T0=base, T1=off, T2=lo, T3=hi, R8_INIT_HI+7=INIT[39]=cam
    # v = base + off - (1 if off > 0 else 0) - cam, clamped [lo, hi]
    ld_a(T1)
    test_a()
    a.jcond(COND_SA0, 1, "s8a_noadj")
    a.jcond(COND_ZA, 1, "s8a_noadj")
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.label("s8a_noadj")
    ld_b(T0); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R8_INIT_HI + 7); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jp("sub_clamp")

    a.label("sub_clamp")
    # In: A=v, T2=lo, T3=hi -> Out: A clamped [lo, hi]
    st_a(T4)
    ld_b(T2); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "scl_nolo")
    ld_a(T2); a.ret()
    a.label("scl_nolo")
    ld_a(T4)
    ld_b(T3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 1, "scl_ok")
    ld_a(T3); a.ret()
    a.label("scl_ok")
    ld_a(T4); a.ret()

    a.label("sub_op08_batch")
    # R8_BASE_FLAG: 0 = batch 1, 1 = batch 2
    ld_a(R8_BASE_FLAG)
    test_a()
    a.jcond(COND_ZA, 0, "s8b_b2")
    # Batch 1
    ld_a(R8_PY1); ld_b(R8_LP + 2); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "s8b_n1_ok"); a.ld(DST_A, 0)
    a.label("s8b_n1_ok"); st_a(R8_N)
    send_out_src(SRC_A)
    ld_a(R8_N); test_a(); a.jcond(COND_ZA, 1, "s8b_ret")
    mov(R8_CADDR, R8_ADDR1)
    mov(R8_LO_L, R8_INIT + 4); mov(R8_HI_L, R8_INIT + 0)
    mov(R8_LO_R, R8_INIT + 5); mov(R8_HI_R, R8_INIT + 1)
    mul_m_ab(R8_LP + 0, R8_LP + 5, T0)
    ld_a(R8_INIT + 16); ld_b(T0); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R8_LP + 3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_TL)
    mul_m_ab(R8_LP + 0, R8_LP + 6, T0)
    ld_a(R8_INIT + 17); ld_b(T0); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R8_LP + 3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_TR)
    mov(R8_LH, R8_L1); mov(R8_RH, R8_R1)
    a.jp("s8b_run")

    a.label("s8b_b2")
    ld_a(R8_PY2); ld_b(R8_LP + 4); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "s8b_n2_ok"); a.ld(DST_A, 0)
    a.label("s8b_n2_ok"); st_a(R8_N)
    send_out_src(SRC_A)
    ld_a(R8_N); test_a(); a.jcond(COND_ZA, 1, "s8b_ret")
    mov(R8_CADDR, R8_ADDR2)
    mov(R8_LO_L, R8_INIT + 6); mov(R8_HI_L, R8_INIT + 2)
    mov(R8_LO_R, R8_INIT + 7); mov(R8_HI_R, R8_INIT + 3)
    mul_m_ab(R8_LP + 0, R8_LP + 7, T0)
    ld_a(R8_INIT + 18); ld_b(T0); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R8_LP + 3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_TL)
    mul_m_ab(R8_LP + 0, R8_LP + 8, T0)
    ld_a(R8_INIT + 19); ld_b(T0); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_b(R8_LP + 3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_TR)
    mov(R8_LH, R8_L2); mov(R8_RH, R8_R2)

    a.label("s8b_run")
    ld_a(R8_N); a.op(src=SRC_A, dst=DST_RP); a.op(alu=ALU_NOP); a.op(src=SRC_ROM, dst=DST_A); st_a(T5)
    # DDA L
    ld_a(R8_TL); ld_b(R8_LH); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(T0)
    mov(T1, R8_N); mov(T2, T5)
    a.call("sub_dda_step")
    mov(R8_LSL, T2); mov(R8_LSH, T3); st_imm(R8_LL, 0)
    # DDA R
    ld_a(R8_TR); ld_b(R8_RH); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(T0)
    mov(T1, R8_N); mov(T2, T5)
    a.call("sub_dda_step")
    mov(R8_RSL, T2); mov(R8_RSH, T3); st_imm(R8_RL, 0)
    # Pre-step loop for R8_N items
    mov(R8_IDX, R8_N)
    a.label("s8b_lp")
    # Pre-step L and R (ALU_ADC reads carry from opposite accumulator B!)
    ld_a(R8_LL); ld_b(R8_LSL); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_LL)
    ld_b(R8_LH); ld_a(R8_LSH); a.op(alu=ALU_ADC, acc=ACC_B, p=P_IDB, src=SRC_A); st_b(R8_LH)
    ld_a(R8_RL); ld_b(R8_RSL); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B); st_a(R8_RL)
    ld_b(R8_RH); ld_a(R8_RSH); a.op(alu=ALU_ADC, acc=ACC_B, p=P_IDB, src=SRC_A); st_b(R8_RH)
    # Emit addr
    ld_a(R8_CADDR); send_out_src(SRC_A)
    sub_imm_a(4); st_a(R8_CADDR)
    # Use target on last step (R8_IDX == 1)
    ld_a(R8_IDX); sub_imm_a(1); a.jcond(COND_ZA, 0, "s8b_mid")
    mov(T0, R8_TL); mov(T1, R8_TR); a.jp("s8b_cl")
    a.label("s8b_mid")
    mov(T0, R8_LH); mov(T1, R8_RH)
    a.label("s8b_cl")
    mov(T2, R8_LO_L); mov(T3, R8_HI_L); ld_a(T0); a.call("sub_clamp"); st_a(T6)
    mov(T2, R8_LO_R); mov(T3, R8_HI_R); ld_a(T1); a.call("sub_clamp")
    a.op(alu=ALU_XCHG, acc=ACC_A); and_imm_a(0xFF00)
    ld_b(T6); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    send_out_src(SRC_A)
    ld_a(R8_IDX); a.op(alu=ALU_DEC, acc=ACC_A); st_a(R8_IDX)
    a.jcond(COND_ZA, 0, "s8b_lp")
    # Save updated state
    mov(T2, R8_LO_L); mov(T3, R8_HI_L); ld_a(R8_TL); a.call("sub_clamp"); st_a(T6)
    mov(T2, R8_LO_R); mov(T3, R8_HI_R); ld_a(R8_TR); a.call("sub_clamp"); st_a(T7)
    ld_a(R8_BASE_FLAG); test_a(); a.jcond(COND_ZA, 0, "s8b_sv2")
    mov(R8_L1, T6); mov(R8_R1, T7); mov(R8_ADDR1, R8_CADDR); mov(R8_PY1, R8_LP + 2)
    a.ret()
    a.label("s8b_sv2")
    mov(R8_L2, T6); mov(R8_R2, T7); mov(R8_ADDR2, R8_CADDR); mov(R8_PY2, R8_LP + 4)
    a.label("s8b_ret")
    a.ret()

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
