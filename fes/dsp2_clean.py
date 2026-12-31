#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate the clean open-source SNES DSP-2 program and data ROMs.

This module produces:
  - rtl/chip/DSP/dsp2_clean_p.mif  (2048 x 24-bit NEC uPD77C25 program ROM)
  - rtl/chip/DSP/dsp2_clean_d.mif  (1024 x 16-bit NEC uPD77C25 data ROM)

All Data ROM entries are computed analytically in Python:
  - 0x000..0x0FF: T01[b]   -- SNES 4bpp bitplanes 1:0 for two packed 4bpp pixels
  - 0x100..0x1FF: T23[b]   -- SNES 4bpp bitplanes 3:2 for two packed 4bpp pixels
  - 0x200..0x2FF: TSWAP[b] -- nibble-swapped byte ((b & 0x0F) << 4) | (b >> 4)
  - 0x300..0x3FF: 0x0000   -- unused

Implemented commands (low 4 bits of opcode byte):
  - 0x00: Convert 1 row (4B packed 4bpp -> 4B SNES 4bpp p0,p1,p2,p3)
  - 0x01: Convert 1 tile (32B packed 4bpp -> 32B SNES 4bpp tile)
  - 0x02: Convert N tiles (N + 32*N packed 4bpp -> 32*N SNES 4bpp tiles, N<=15)
  - 0x03: Set transparent color nibble (default 0)
  - 0x04: Single-byte transparent overlay (bm1, bm2 -> out)
  - 0x05: Overlay bitmap with transparency (count, bm1, bm2 -> out; USF0=1 during compute)
  - 0x06: Reverse bitmap with nibble swap (count, bm -> out)
  - 0x07: 32-bit LE add (a[4], b[4] -> sum[4])
  - 0x08: 32-bit LE subtract (a[4], b[4] -> diff[4])
  - 0x09 / 0x0A: Signed 16x16 multiply matching real DSP-2 M/N shift behavior
  - 0x0B: 32-bit unsigned LE divide (a[4], b[4] -> q[4], r[4]; USF0=1, or USF1=1 on /0)
  - 0x0C: 32-bit signed LE divide (a[4], b[4] -> q[4], r[4]; truncating toward zero)
  - 0x0D: Scale bitmap (in_px, out_px, data -> out; USF1=1 during compute, cleared immediately after writing out[0])
  - 0x0F: Returns 0xFF and immediately waits for the next command

Clean-room provenance and licences:
  - NEC uPD77C25 instruction encoding: derived from rtl/chip/DSP/DSPn.vhd in
    this repository (GPL-3.0-or-later).
  - Command set, parameter ordering, 8-bit I/O handshake, USF0/USF1 signaling,
    0x0F -> 0xFF, and per-byte streaming timing: derived solely from public
    hardware specifications (fullsnes / Dungeon Master DSP-2 documentation) and
    black-box SNES bus probing via GHDL (observing only bus inputs, outputs,
    SR flags, and cycle counts).
  - No original DSP-2 ROM dump, listing, or non-GPL emulator code was read,
    disassembled, or copied when writing this program.

Run without arguments to write both .mif files, or with --check to verify
that the checked-in .mif files match this generator.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_PROG = ROOT / "rtl/chip/DSP/dsp2_clean_p.mif"
OUT_DATA = ROOT / "rtl/chip/DSP/dsp2_clean_d.mif"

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
            raise OverflowError(f"DSP-2 program too large: {len(self.words)} > {PROG_DEPTH}")
        return self.words + [0] * (PROG_DEPTH - len(self.words))


# ---------------------------------------------------------------------------
# Analytical Data ROM (1024 x 16-bit)
# ---------------------------------------------------------------------------
def build_data() -> list[int]:
    data = [0] * DATA_DEPTH
    for b in range(256):
        # Packed 4bpp byte: high nibble = left pixel, low nibble = right pixel
        p0 = (((b >> 4) & 1) << 1) | (b & 1)
        p1 = (((b >> 5) & 1) << 1) | ((b >> 1) & 1)
        p2 = (((b >> 6) & 1) << 1) | ((b >> 2) & 1)
        p3 = (((b >> 7) & 1) << 1) | ((b >> 3) & 1)
        data[0x000 + b] = (p1 << 8) | p0
        data[0x100 + b] = (p3 << 8) | p2
        data[0x200 + b] = ((b & 0x0F) << 4) | ((b >> 4) & 0x0F)
    return data


# ---------------------------------------------------------------------------
# Internal Data RAM map (256 x 16-bit words)
# ---------------------------------------------------------------------------
# 0x00..0xEF: completely free buffer region (240 words)!
#   - 0x01 Convert Tile:   0x00..0x1F raw (0x0100|b), 0x20..0x27 p1:p0, 0x30..0x37 p3:p2
#   - 0x02 Convert N:      0x00..0xEF (up to 15 tiles x 16 words: [0..7]=p1:p0, [8..15]=p3:p2)
#   - 0x05 Overlay (<=112): 0x00..0x6F bm1/out, 0x70..0xDF bm2
#   - 0x05 Overlay (>112): packed 2 bytes/word in 0x00..0x7F
#   - 0x06 Reverse:        0x00..0xFE raw bytes (count 1..255)
#   - 0x0D Scale:          0x00..0x7F input (in_px<=255), 0x80..0xEF output (out_px<=224, n_out<=112)
# 0xF0..0xFF: variables (mutually exclusive across commands except R_TRANS)
R_TRANS = 0xF0      # persistent transparent nibble (0..15), initialized to 0 at reset
R_COUNT = 0xF1      # count / in_px / 0x02 N / 0x0B,0x0C sign_a
R_OUT_PX = 0xF2     # 0x0D out_px / 0x0B,0x0C sign_b
R_IDX = 0xF3        # loop index / 0x02 tile index
R_BYTE = 0xF4       # temp byte / 0x02 row index / 0x0D n_in
R_BM2 = 0xF5        # 0x05,0x04 bm2 / 0x0D n_out / 0x02 base / 0x07,0x08 a_lo / 0x0B,0x0C q_lo
R_TMP0 = 0xF6       # 0x05 out_lo / 0x0D num_lo,out_byte / 0x02 t01 / 0x07,0x08 a_hi / 0x0B,0x0C q_hi
R_TMP1 = 0xF7       # 0x0D num_hi / 0x02 t23 / 0x07,0x08 b_lo / 0x0B,0x0C r_lo
R_TMP2 = 0xF8       # 0x0D rem / 0x02 j / 0x07,0x08 b_hi / 0x0B,0x0C r_hi
R_TMP3 = 0xF9       # 0x0D div / 0x09 mul_a / 0x0B,0x0C d_lo
R_TMP4 = 0xFA       # 0x0D step_lo / 0x09 mul_b / 0x0B,0x0C d_hi
R_TMP5 = 0xFB       # 0x0D step_hi / 0x09 r_lo / 0x0B,0x0C div_cnt
R_TMP6 = 0xFC       # 0x0D acc_lo / 0x09 r_hi
R_TMP7 = 0xFD       # 0x0D acc_hi
# 0xFE reserved free (used by 0x06 buffer)
R_06_COUNT = 0xFF   # 0x06 uses 0x00..0xFE

# Aliases for readability
R_MUL_A, R_MUL_B = R_TMP3, R_TMP4
R_N_IN, R_N_OUT = R_BYTE, R_BM2
R_STEP_LO, R_STEP_HI = R_TMP4, R_TMP5
R_ACC_LO, R_ACC_HI = R_TMP6, R_TMP7
R_DIV_SA, R_DIV_SB = R_COUNT, R_OUT_PX
R_Q_LO, R_Q_HI = R_BM2, R_TMP0
R_R_LO, R_R_HI = R_TMP1, R_TMP2
R_D_LO, R_D_HI = R_TMP3, R_TMP4
R_A_LO, R_A_HI = R_BM2, R_TMP0
R_B_LO, R_B_HI = R_TMP1, R_TMP2


def build_program() -> list[int]:
    a = Asm()
    _uid = [0]

    def uid(prefix: str) -> str:
        _uid[0] += 1
        return f"{prefix}_{_uid[0]}"

    def set_dp(addr: int):
        a.ld(DST_DP, addr)

    def load_a(addr: int):
        set_dp(addr)
        a.op(src=SRC_RAM, dst=DST_A)

    def load_b(addr: int):
        set_dp(addr)
        a.op(src=SRC_RAM, dst=DST_B)

    def store_a(addr: int):
        set_dp(addr)
        a.op(src=SRC_A, dst=DST_RAM)

    def store_b(addr: int):
        set_dp(addr)
        a.op(src=SRC_B, dst=DST_RAM)

    def wait_in_dr(dst=DST_A):
        """Wait for RQM==0 (SNES wrote byte), read DR into dst, set RQM=1."""
        lbl = uid("wi")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=SRC_DR, dst=dst)

    def wait_in_drnf(dst=DST_A):
        """Wait for RQM==0 (SNES wrote byte), read DR into dst, leave RQM=0."""
        lbl = uid("winf")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)
        a.op(src=SRC_DRNF, dst=dst)

    def write_out(src=SRC_A):
        """Write src byte to DR (sets RQM=1) and wait for SNES to read it (RQM==0)."""
        a.op(src=src, dst=DST_DR)
        lbl = uid("wo")
        a.label(lbl)
        a.jcond(COND_RQM, 1, lbl)

    def set_sr_drc(usf1: int = 0, usf0: int = 0):
        val = 0x0400 | (0x4000 if usf1 else 0) | (0x2000 if usf0 else 0)
        a.ld(DST_SR, val)

    def shr_a_to_a(k: int):
        """Unsigned right shift of A (0..0x7FFF) by k (1..15) using multiplier M."""
        a.op(src=SRC_A, dst=DST_K)
        a.ld(DST_L, 1 << (15 - k))
        a.ld(DST_A, 0)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)

    def mask_a(imm: int):
        a.ld(DST_TRB, imm)
        a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)

    def mask_b(imm: int):
        a.ld(DST_TRB, imm)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)

    def or_ab():
        a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)

    def read_u16_le(dst_addr: int, last_drnf: bool = False):
        """Read 2 LE bytes into RAM[dst_addr] (clobbers A, B, TRB, DP)."""
        wait_in_dr(DST_A)
        mask_a(0x00FF)
        store_a(dst_addr)
        if last_drnf:
            wait_in_drnf(DST_A)
        else:
            wait_in_dr(DST_A)
        mask_a(0x00FF)
        a.op(alu=ALU_XCHG, acc=ACC_A)
        load_b(dst_addr)
        or_ab()
        store_a(dst_addr)

    def emit_u16_le(src_addr: int):
        """Emit 2 LE bytes from RAM[src_addr], masking each to 0x00FF."""
        load_a(src_addr)
        mask_a(0x00FF)
        write_out(SRC_A)
        load_a(src_addr)
        a.op(alu=ALU_XCHG, acc=ACC_A)
        mask_a(0x00FF)
        write_out(SRC_A)

    def emit_read_packed_a(idx_addr: int):
        l_odd = uid("rpb_odd")
        l_done = uid("rpb_done")
        load_a(idx_addr)
        a.op(alu=ALU_SHR1, acc=ACC_A)
        a.op(src=SRC_A, dst=DST_DP)
        a.jcond(COND_CA, 1, l_odd)
        a.op(src=SRC_RAM, dst=DST_A)
        mask_a(0x00FF)
        a.jp(l_done)
        a.label(l_odd)
        a.op(src=SRC_RAM, dst=DST_A)
        a.op(alu=ALU_XCHG, acc=ACC_A)
        mask_a(0x00FF)
        a.label(l_done)

    def emit_write_packed_a(idx_addr: int, val_addr: int):
        l_odd = uid("wpb_odd")
        l_done = uid("wpb_done")
        load_a(idx_addr)
        a.op(alu=ALU_SHR1, acc=ACC_A)
        a.op(src=SRC_A, dst=DST_TR)
        a.jcond(COND_CA, 1, l_odd)
        a.op(src=SRC_TR, dst=DST_DP)
        a.op(src=SRC_RAM, dst=DST_A)
        mask_a(0xFF00)
        load_b(val_addr)
        mask_b(0x00FF)
        or_ab()
        a.op(src=SRC_TR, dst=DST_DP)
        a.op(src=SRC_A, dst=DST_RAM)
        a.jp(l_done)
        a.label(l_odd)
        a.op(src=SRC_TR, dst=DST_DP)
        a.op(src=SRC_RAM, dst=DST_A)
        mask_a(0x00FF)
        load_b(val_addr)
        mask_b(0x00FF)
        a.op(alu=ALU_XCHG, acc=ACC_B)
        or_ab()
        a.op(src=SRC_TR, dst=DST_DP)
        a.op(src=SRC_A, dst=DST_RAM)
        a.label(l_done)

    def emit_fast_read_seq(base: int, count_reg: int | None, count_val: int | None,
                           last_drnf: bool = True, b_preloaded: bool = False,
                           tr_preloaded: bool = False):
        """Stream `count` bytes from DR into RAM[base..base+count-1] at ~5 cyc/byte (9 on wrap).
        On entry, count >= 1 (if b_preloaded, B=count-1 AND ZB must reflect B).
        Clobbers A, B, TR, DP."""
        if not b_preloaded:
            if count_val is not None:
                a.ld(DST_B, count_val - 1)
                a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
            else:
                load_b(count_reg)
                a.op(alu=ALU_DEC, acc=ACC_B)
        a.ld(DST_DP, base)
        if not tr_preloaded:
            a.ld(DST_TR, 0x0010)
        l_loop = uid("fr_lp")
        l_last = uid("fr_last")
        l_w = uid("fr_w")
        l_wl = uid("fr_wl")
        a.label(l_loop)
        a.jcond(COND_ZB, 1, l_last)
        a.label(l_w)
        a.jcond(COND_RQM, 1, l_w)
        a.op(src=SRC_DR, dst=DST_RAM, dpl=DPL_INC)
        a.op(alu=ALU_DEC, acc=ACC_B)
        a.jcond(COND_DPL, 0, l_loop, dpl_neq=1)
        a.op(src=SRC_DP, dst=DST_A)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TR)
        a.op(src=SRC_A, dst=DST_DP)
        a.jp(l_loop)

        a.label(l_last)
        a.label(l_wl)
        a.jcond(COND_RQM, 1, l_wl)
        a.op(src=SRC_DRNF if last_drnf else SRC_DR, dst=DST_RAM)

    def emit_fast_write_seq(base: int, count_reg: int | None, count_val: int | None,
                            b_preloaded: bool = False, dp_tr_preloaded: bool = False):
        """Stream `count` bytes from RAM[base..base+count-1] to DR at ~5 cyc/byte (9 on wrap).
        On entry, count >= 1."""
        if not b_preloaded:
            if count_val is not None:
                a.ld(DST_B, count_val)
            else:
                load_b(count_reg)
        if not dp_tr_preloaded:
            a.ld(DST_DP, base)
            a.ld(DST_TR, 0x0010)
        l_loop = uid("fw_lp")
        l_w = uid("fw_w")
        l_done = uid("fw_dn")
        a.label(l_loop)
        a.op(src=SRC_RAM, dst=DST_DR, dpl=DPL_INC)
        a.label(l_w)
        a.jcond(COND_RQM, 1, l_w)
        a.op(alu=ALU_DEC, acc=ACC_B)
        a.jcond(COND_ZB, 1, l_done)
        a.jcond(COND_DPL, 0, l_loop, dpl_neq=1)
        a.op(src=SRC_DP, dst=DST_A)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TR)
        a.op(src=SRC_A, dst=DST_DP)
        a.jp(l_loop)
        a.label(l_done)

    # =========================================================================
    # Reset entry (PC = 0)
    # =========================================================================
    a.label("reset")
    set_sr_drc(0, 0)
    a.ld(DST_A, 0)
    store_a(R_TRANS)

    a.label("cmd_ready")
    a.op(src=SRC_DR, dst=DST_NON)  # sets RQM=1

    a.label("cmd_wait")
    a.jcond(COND_RQM, 1, "cmd_wait")
    a.op(src=SRC_DRNF, dst=DST_A)  # read cmd; keep RQM=0 until 0x0F writes 0xFF or other sets RQM=1
    mask_a(0x000F)                 # DSP-2 dispatches on low 4 bits
    a.op(src=SRC_A, dst=DST_TR)

    # Check 0x0F first so it outputs 0xFF cleanly with zero premature RQM=1 glitch
    a.ld(DST_B, 0x0F)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.jcond(COND_ZB, 1, "cmd_0F")

    # Accept first parameter byte for all other commands
    a.op(src=SRC_DR, dst=DST_NON)

    # Fast 2-way split keeps 0x01, 0x05, 0x06, 0x0D dispatch latency <= 11 cyc
    a.ld(DST_B, 0x06)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.jcond(COND_ZB, 1, "cmd_06")
    a.jcond(COND_SB0, 1, "cmd_hi")  # TR > 0x06
    for opcode, target in [
        (0x05, "cmd_05"),
        (0x01, "cmd_01"),
        (0x03, "cmd_03"),
        (0x04, "cmd_04"),
        (0x02, "cmd_02"),
        (0x00, "cmd_00"),
    ]:
        a.ld(DST_B, opcode)
        a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
        a.jcond(COND_ZB, 1, target)
    a.jp("cmd_wait")

    a.label("cmd_hi")
    for opcode, target in [
        (0x0D, "cmd_0D"),
        (0x09, "cmd_09"),
        (0x0A, "cmd_09"),
        (0x0B, "cmd_0B"),
        (0x0C, "cmd_0C"),
        (0x07, "cmd_07"),
        (0x08, "cmd_08"),
    ]:
        a.ld(DST_B, opcode)
        a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
        a.jcond(COND_ZB, 1, target)
    a.jp("cmd_wait")

    # =========================================================================
    # 0x0F: Returns 0xFF and waits for next command (or read of 0xFF)
    # =========================================================================
    a.label("cmd_0F")
    a.ld(DST_DR, 0x00FF)
    a.jp("cmd_wait")

    # =========================================================================
    # 0x03: Set Transparent Color (1 byte in, low nibble kept)
    # =========================================================================
    a.label("cmd_03")
    wait_in_dr(DST_A)
    mask_a(0x000F)
    store_a(R_TRANS)
    a.jp("cmd_wait")

    # =========================================================================
    # Shared subroutine: blend_byte
    # Inputs: R_BYTE (bm1), R_BM2 (bm2), R_TRANS (trans)
    # Output: A = blended byte (0x00..0xFF). Clobbers A, B, TRB, DP.
    # =========================================================================
    a.label("sub_blend")
    # Low nibble
    load_a(R_BM2)
    mask_a(0x000F)
    load_b(R_TRANS)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "bl_lk")
    load_a(R_BYTE)
    mask_a(0x000F)
    a.label("bl_lk")
    store_a(R_TMP0)
    # High nibble
    load_a(R_BM2)
    shr_a_to_a(4)
    mask_a(0x000F)
    load_b(R_TRANS)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "bl_hk")
    load_a(R_BYTE)
    shr_a_to_a(4)
    mask_a(0x000F)
    a.label("bl_hk")
    a.op(alu=ALU_SHL4, acc=ACC_A)
    mask_a(0x00F0)
    load_b(R_TMP0)
    or_ab()
    a.ret()

    # =========================================================================
    # 0x04: Single-byte Transparent Overlay (bm1, bm2 -> out)
    # =========================================================================
    a.label("cmd_04")
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    store_a(R_BYTE)
    wait_in_drnf(DST_A)
    mask_a(0x00FF)
    store_a(R_BM2)
    a.call("sub_blend")
    write_out(SRC_A)
    a.jp("cmd_ready")

    # =========================================================================
    # Shared I/O helpers (keeps total program well under 2048 words; SP <= 2/4)
    # =========================================================================
    a.label("sub_emit_a_u16")
    # Emits low byte then high byte of A (masked to 0x00FF). Clobbers A, TR, TRB.
    a.op(src=SRC_A, dst=DST_TR)
    mask_a(0x00FF)
    write_out(SRC_A)
    a.op(src=SRC_TR, dst=DST_A)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    write_out(SRC_A)
    a.ret()

    a.label("sub_read_u16_dr")
    # Reads 2 LE bytes (with SRC_DR) into A. Clobbers A, B, TR, TRB.
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.op(src=SRC_A, dst=DST_TR)
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.ret()

    a.label("sub_read_8b")
    # Reads 8 LE bytes (last byte SRC_DRNF) into R_Q_LO, R_Q_HI, R_D_LO, R_D_HI.
    a.call("sub_read_u16_dr")
    store_a(R_Q_LO)
    a.call("sub_read_u16_dr")
    store_a(R_Q_HI)
    a.call("sub_read_u16_dr")
    store_a(R_D_LO)
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.op(src=SRC_A, dst=DST_TR)
    wait_in_drnf(DST_A)
    mask_a(0x00FF)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    store_a(R_D_HI)
    a.ret()

    a.label("sub_emit_q")
    load_a(R_Q_LO)
    a.call("sub_emit_a_u16")
    load_a(R_Q_HI)
    a.call("sub_emit_a_u16")
    a.ret()

    # =========================================================================
    # 0x00: Convert 1 row (4B packed 4bpp -> 4B SNES 4bpp p0, p1, p2, p3)
    # =========================================================================
    a.label("cmd_00")
    a.ld(DST_TR, 0x0100)
    a.ld(DST_A, 0)
    store_a(R_TMP0)  # p1:p0
    store_a(R_TMP1)  # p3:p2
    store_a(R_IDX)
    a.label("cmd_00_lp")
    load_a(R_IDX)
    a.ld(DST_B, 3)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 1, "cmd_00_last")
    wait_in_dr(DST_B)
    a.jp("cmd_00_got")
    a.label("cmd_00_last")
    wait_in_drnf(DST_B)
    a.label("cmd_00_got")
    mask_b(0x00FF)
    a.ld(DST_TRB, 0xFCFC)
    a.op(src=SRC_B, dst=DST_RP)
    load_a(R_TMP0)
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    store_a(R_TMP0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_B, dst=DST_RP)
    load_a(R_TMP1)
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    store_a(R_TMP1)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    a.ld(DST_B, 4)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_00_lp")
    load_a(R_TMP0)
    a.call("sub_emit_a_u16")
    load_a(R_TMP1)
    a.call("sub_emit_a_u16")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x02: Convert N sequential tiles (N + 32*N packed -> 32*N SNES 4bpp)
    # Buffers up to 15 tiles in RAM[0x00..0xEF] (16 words/tile: [0..7]=p1:p0, [8..15]=p3:p2).
    # =========================================================================
    a.label("cmd_02")
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.jcond(COND_ZA, 1, "cmd_wait")
    store_a(R_COUNT)
    a.ld(DST_TR, 0x0100)
    a.ld(DST_A, 0)
    store_a(R_IDX)       # tile t = 0..N-1
    store_a(R_BM2)       # tile base = t * 16

    a.label("cmd_02_tin")
    a.ld(DST_A, 0)
    store_a(R_BYTE)      # row r = 0..7
    a.label("cmd_02_rin")
    a.ld(DST_A, 0)
    store_a(R_TMP0)      # p1:p0
    store_a(R_TMP1)      # p3:p2
    store_a(R_TMP2)      # j = 0..3
    a.label("cmd_02_bin")
    # Last byte overall? t == N-1 and r == 7 and j == 3
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_nr")
    load_a(R_BYTE)
    a.ld(DST_B, 7)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_nr")
    load_a(R_TMP2)
    a.ld(DST_B, 3)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 1, "cmd_02_last")
    a.label("cmd_02_nr")
    wait_in_dr(DST_B)
    a.jp("cmd_02_got")
    a.label("cmd_02_last")
    wait_in_drnf(DST_B)
    a.label("cmd_02_got")
    mask_b(0x00FF)
    a.ld(DST_TRB, 0xFCFC)
    a.op(src=SRC_B, dst=DST_RP)
    load_a(R_TMP0)
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    store_a(R_TMP0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_B, dst=DST_RP)
    load_a(R_TMP1)
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    store_a(R_TMP1)

    load_a(R_TMP2)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_TMP2)
    a.ld(DST_B, 4)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_bin")

    # Store p1:p0 at RAM[base + r] and p3:p2 at RAM[base + 8 + r]
    load_a(R_BM2)
    load_b(R_BYTE)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_DP)
    load_b(R_TMP0)
    # reload DP (load_b clobbered DP!)
    load_a(R_BM2)
    set_dp(R_BYTE)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    load_b(R_TMP1)
    load_a(R_BM2)
    set_dp(R_BYTE)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.ld(DST_TRB, 8)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    load_a(R_BYTE)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_BYTE)
    a.ld(DST_B, 8)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_rin")

    load_a(R_BM2)
    a.ld(DST_B, 16)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(R_BM2)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_tin")

    # Output phase: for t = 0..N-1 emit p0/p1 [0..7], then p2/p3 [8..15]
    a.ld(DST_A, 0)
    store_a(R_IDX)
    store_a(R_BM2)
    a.label("cmd_02_tout")
    a.ld(DST_A, 0)
    store_a(R_BYTE)
    a.label("cmd_02_rout")
    load_a(R_BM2)
    set_dp(R_BYTE)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    a.call("sub_emit_a_u16")

    load_a(R_BYTE)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_BYTE)
    a.ld(DST_B, 16)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_rout")

    load_a(R_BM2)
    a.ld(DST_B, 16)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(R_BM2)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_02_tout")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x07 / 0x08: 32-bit LE Add / Subtract (a[4], b[4] -> res[4])
    # =========================================================================
    a.label("cmd_07")
    a.call("sub_read_8b")
    load_a(R_Q_LO)
    set_dp(R_D_LO)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    store_a(R_Q_LO)
    load_b(R_Q_HI)
    set_dp(R_D_HI)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM)  # uses CA!
    store_b(R_Q_HI)
    a.call("sub_emit_q")
    a.jp("cmd_ready")

    a.label("cmd_08")
    a.call("sub_read_8b")
    load_a(R_Q_LO)
    set_dp(R_D_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_Q_LO)
    load_b(R_Q_HI)
    set_dp(R_D_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)  # uses CA!
    store_b(R_Q_HI)
    a.call("sub_emit_q")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x0B / 0x0C: 32-bit Unsigned / Signed LE Divide (a[4], b[4] -> q[4], r[4])
    # Matches real DSP-2 SR flags:
    #   - b == 0: USF1=1 on out[0], then USF1=0, outputs 8 zero bytes
    #   - b != 0: USF0=1 on out[0], then USF0=0, outputs q[0..3], r[0..3]
    # =========================================================================
    a.label("sub_div32")
    # Inputs: R_Q_LO/HI = unsigned dividend, R_D_LO/HI = nonzero unsigned divisor
    # Outputs: R_Q_LO/HI = quotient, R_R_LO/HI = remainder
    a.ld(DST_A, 0)
    store_a(R_R_LO)
    store_a(R_R_HI)
    a.ld(DST_A, 32)
    store_a(R_TMP5)
    a.label("div32_lp")
    # Clear CB (0 + 0)
    a.ld(DST_B, 0)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_B)
    # Shift (R_R_HI : R_R_LO : R_Q_HI : R_Q_LO) left by 1
    load_a(R_Q_LO)
    a.op(alu=ALU_SHL1, acc=ACC_A)   # shifts in CB=0, CA=q_lo[15]
    store_a(R_Q_LO)
    load_b(R_Q_HI)
    a.op(alu=ALU_SHL1, acc=ACC_B)   # shifts in CA, CB=q_hi[15]
    store_b(R_Q_HI)
    load_a(R_R_LO)
    a.op(alu=ALU_SHL1, acc=ACC_A)   # shifts in CB, CA=r_lo[15]
    store_a(R_R_LO)
    load_b(R_R_HI)
    a.op(alu=ALU_SHL1, acc=ACC_B)   # shifts in CA, CB=r_hi[15]
    store_b(R_R_HI)
    a.jcond(COND_CB, 1, "div32_sub")

    # Compare R - D (high words first with plain SUB to avoid ALU_SBB's
    # P==0xFFFF, CA==1 borrow-flag wrap where Q - 0xFFFF - 1 == Q leaves CB=0)
    load_b(R_R_HI)
    set_dp(R_D_HI)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_RAM)
    a.jcond(COND_CB, 1, "div32_next")   # R_R_HI < R_D_HI -> R < D
    a.jcond(COND_ZB, 0, "div32_sub")    # R_R_HI > R_D_HI -> R > D (commit R - D)
    load_a(R_R_LO)
    set_dp(R_D_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jcond(COND_CA, 1, "div32_next")   # R_R_HI == R_D_HI and R_R_LO < R_D_LO
    store_a(R_R_LO)
    store_b(R_R_HI)                     # B == 0 here
    a.jp("div32_setq")

    a.label("div32_sub")
    load_a(R_R_LO)
    set_dp(R_D_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_R_LO)
    load_b(R_R_HI)
    set_dp(R_D_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(R_R_HI)

    a.label("div32_setq")
    load_a(R_Q_LO)
    a.ld(DST_TRB, 0x0001)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    store_a(R_Q_LO)

    a.label("div32_next")
    load_a(R_TMP5)
    a.op(alu=ALU_DEC, acc=ACC_A)
    store_a(R_TMP5)
    a.jcond(COND_ZA, 0, "div32_lp")
    a.ret()

    a.label("div_zero")
    set_sr_drc(usf1=1, usf0=0)
    a.ld(DST_A, 0)
    a.op(src=SRC_A, dst=DST_DR)
    set_sr_drc(usf1=0, usf0=0)
    a.label("div_zero_w0")
    a.jcond(COND_RQM, 1, "div_zero_w0")
    a.ld(DST_B, 7)
    a.label("div_zero_lp")
    write_out(SRC_A)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 0, "div_zero_lp")
    a.jp("cmd_ready")

    a.label("div_emit")
    # Write q[0] while USF0=1, clear USF0=0 immediately before waiting for CPU read
    load_a(R_Q_LO)
    mask_a(0x00FF)
    a.op(src=SRC_A, dst=DST_DR)
    set_sr_drc(usf1=0, usf0=0)
    a.label("div_emit_w0")
    a.jcond(COND_RQM, 1, "div_emit_w0")
    load_a(R_Q_LO)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    write_out(SRC_A)
    load_a(R_Q_HI)
    a.call("sub_emit_a_u16")
    load_a(R_R_LO)
    a.call("sub_emit_a_u16")
    load_a(R_R_HI)
    a.call("sub_emit_a_u16")
    a.jp("cmd_ready")

    a.label("cmd_0B")
    a.call("sub_read_8b")
    load_a(R_D_LO)
    set_dp(R_D_HI)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 1, "div_zero")
    set_sr_drc(usf1=0, usf0=1)
    a.call("sub_div32")
    a.jp("div_emit")

    a.label("cmd_0C")
    a.call("sub_read_8b")
    load_a(R_D_LO)
    set_dp(R_D_HI)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 1, "div_zero")
    set_sr_drc(usf1=0, usf0=1)
    # Record signs and take |a|, |b|
    a.ld(DST_A, 0)
    store_a(R_DIV_SA)
    store_a(R_DIV_SB)
    load_a(R_Q_HI)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "cmd_0C_apos")
    a.ld(DST_A, 1)
    store_a(R_DIV_SA)
    a.ld(DST_A, 0)
    set_dp(R_Q_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_Q_LO)
    a.ld(DST_B, 0)
    set_dp(R_Q_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(R_Q_HI)
    a.label("cmd_0C_apos")
    load_a(R_D_HI)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "cmd_0C_bpos")
    a.ld(DST_A, 1)
    store_a(R_DIV_SB)
    a.ld(DST_A, 0)
    set_dp(R_D_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_D_LO)
    a.ld(DST_B, 0)
    set_dp(R_D_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(R_D_HI)
    a.label("cmd_0C_bpos")
    a.call("sub_div32")
    # Negate q if sign_a != sign_b
    load_a(R_DIV_SA)
    set_dp(R_DIV_SB)
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_RAM)
    a.jcond(COND_ZA, 1, "cmd_0C_qok")
    a.ld(DST_A, 0)
    set_dp(R_Q_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_Q_LO)
    a.ld(DST_B, 0)
    set_dp(R_Q_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(R_Q_HI)
    a.label("cmd_0C_qok")
    # Negate r if sign_a != 0
    load_a(R_DIV_SA)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "div_emit")
    a.ld(DST_A, 0)
    set_dp(R_R_LO)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(R_R_LO)
    a.ld(DST_B, 0)
    set_dp(R_R_HI)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(R_R_HI)
    a.jp("div_emit")

    # =========================================================================
    # 0x09 / 0x0A: Signed 16x16 Multiply with real DSP-2 M/N shift behavior
    # 4 bytes in (a_lo, a_hi, b_lo, b_hi) -> 4 bytes out (LE).
    # Zero RAM traffic: arg3 -> out[0] in 9 cyc (out gaps 2, 4, 3 cyc),
    # matching Dungeon Master's unpolled 11.3-14.1 cyc read window.
    # =========================================================================
    a.label("cmd_09")
    a.ld(DST_TRB, 0x00FF)
    wait_in_dr(DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_TR)
    wait_in_dr(DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_B, 0x8000)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 1, "cmd_09_k8000")

    a.ld(DST_TR, 0x7FFF)
    a.label("cmd_09_w2")
    a.jcond(COND_RQM, 1, "cmd_09_w2")
    a.op(src=SRC_DR, dst=DST_B)
    a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.label("cmd_09_w3")
    a.jcond(COND_RQM, 1, "cmd_09_w3")
    a.op(src=SRC_DRNF, dst=DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_L, alu=ALU_XOR, acc=ACC_A, p=P_IDB)  # L=b16, A=0

    a.label("cmd_09_mul_emit")
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_DR)     # out[0] ready (9 cyc from arg3)
    a.label("cmd_09_wo0")
    a.jcond(COND_RQM, 1, "cmd_09_wo0")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_DR, alu=ALU_XOR, acc=ACC_A, p=P_IDB)  # out[1], A=0
    a.label("cmd_09_wo1")
    a.jcond(COND_RQM, 1, "cmd_09_wo1")
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TR)  # & 0x7FFF
    a.op(src=SRC_A, dst=DST_DR)     # out[2]
    a.label("cmd_09_wo2")
    a.jcond(COND_RQM, 1, "cmd_09_wo2")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)  # & 0x00FF
    a.op(src=SRC_A, dst=DST_DR)     # out[3]
    a.label("cmd_09_wo3")
    a.jcond(COND_RQM, 1, "cmd_09_wo3")
    a.jp("cmd_ready")

    a.label("cmd_09_k8000")
    # Since K == 0x8000 (-2^15), N = (prod << 1) & 0xFFFF == 0 for ALL L.
    # Emit out[0]=0x00 quickly (7 cyc from arg3), then out[1]=0x00 and M (or 0 for L=0x8000).
    a.ld(DST_TR, 0x7FFF)
    a.label("cmd_09_k8w2")
    a.jcond(COND_RQM, 1, "cmd_09_k8w2")
    a.op(src=SRC_DR, dst=DST_B)
    a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.label("cmd_09_k8w3")
    a.jcond(COND_RQM, 1, "cmd_09_k8w3")
    a.op(src=SRC_DRNF, dst=DST_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(src=SRC_A, dst=DST_L)
    a.ld(DST_B, 0)
    a.op(src=SRC_B, dst=DST_DR)     # out[0] = 0x00
    a.ld(DST_B, 0x8000)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 1, "cmd_09_k8_zero")
    a.ld(DST_A, 0)
    a.label("cmd_09_k8_wo0")
    a.jcond(COND_RQM, 1, "cmd_09_k8_wo0")
    a.op(src=SRC_A, dst=DST_DR)     # out[1] = 0x00
    a.jp("cmd_09_wo1")
    a.label("cmd_09_k8_zero")
    a.ld(DST_A, 0)
    for k in range(3):
        lw = f"cmd_09_z{k}"
        a.label(lw)
        a.jcond(COND_RQM, 1, lw)
        a.op(src=SRC_A, dst=DST_DR)
    a.label("cmd_09_z_done")
    a.jcond(COND_RQM, 1, "cmd_09_z_done")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x01: Convert 32-byte packed 4bpp bitmap -> 32-byte SNES 4bpp bitplane tile
    # Uses analytical T01 (0x000..0x0FF) and T23 (0x100..0x1FF) Data ROM tables:
    #   - Input phase unrolled (<=12 cyc/byte)
    #   - p0[0] emitted immediately after byte 31 (<=15 cyc)
    #   - out[0..15] interleaved with T23 compute (<=16 cyc/byte)
    #   - out[16..31] compact loop (masks final p3[7] to 0x00FF so DR[15:8]=0)
    # =========================================================================
    a.label("cmd_01")
    for r in range(8):
        if r > 0:
            a.ld(DST_A, 0)
        for j in range(4):
            idx = r * 4 + j
            is_last = (idx == 31)
            a.ld(DST_DP, idx)
            l_w = uid("c1_wi")
            a.label(l_w)
            a.jcond(COND_RQM, 1, l_w)
            a.op(src=SRC_DRNF if is_last else SRC_DR, dst=DST_B)
            if idx == 0:
                a.ld(DST_TR, 0x0100)
                a.ld(DST_TRB, 0xFCFC)
                a.ld(DST_A, 0)
            a.op(src=SRC_B, dst=DST_RP)
            a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_TR)
            a.op(src=SRC_B, dst=DST_RAM)
            if not is_last:
                if j > 0:
                    a.op(alu=ALU_SHL2, acc=ACC_A)
                    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
                a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
        if r != 7:
            a.ld(DST_DP, 0x20 + r)
            a.op(src=SRC_A, dst=DST_RAM)

    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    a.ld(DST_DP, 0x27)
    a.op(src=SRC_A, dst=DST_RAM)
    a.ld(DST_DP, 0x20)
    a.op(src=SRC_RAM, dst=DST_B)
    a.op(src=SRC_B, dst=DST_DR)     # DR = p0[0], sets RQM=1!

    for r in range(8):
        if r > 0:
            a.ld(DST_DP, 0x20 + r)
            a.op(src=SRC_RAM, dst=DST_A)
            a.op(src=SRC_A, dst=DST_DR)
        a.ld(DST_DP, r * 4)
        a.ld(DST_B, 0)
        a.op(src=SRC_RAM, dst=DST_RP, dpl=DPL_INC)
        a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_ROM)
        a.op(src=SRC_RAM, dst=DST_RP, dpl=DPL_INC)
        a.op(alu=ALU_SHL2, acc=ACC_B)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
        a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_ROM)
        l_w0 = uid("c1_wo0")
        a.label(l_w0)
        a.jcond(COND_RQM, 1, l_w0)

        a.ld(DST_DP, 0x20 + r)
        a.op(src=SRC_RAM, dst=DST_A)
        a.op(alu=ALU_XCHG, acc=ACC_A)
        a.op(src=SRC_A, dst=DST_DR)
        a.ld(DST_DP, r * 4 + 2)
        a.op(src=SRC_RAM, dst=DST_RP, dpl=DPL_INC)
        a.op(alu=ALU_SHL2, acc=ACC_B)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
        a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_ROM)
        a.op(src=SRC_RAM, dst=DST_RP)
        a.op(alu=ALU_SHL2, acc=ACC_B)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
        a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_ROM)
        a.ld(DST_DP, 0x30 + r)
        a.op(src=SRC_B, dst=DST_RAM)
        l_w1 = uid("c1_wo1")
        a.label(l_w1)
        a.jcond(COND_RQM, 1, l_w1)

    # Compact loop for out[16..31] (p2[r], p3[r] from RAM[0x30..0x37])
    a.ld(DST_DP, 0x30)
    a.ld(DST_B, 8)
    a.label("c1_p23_lp")
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(src=SRC_A, dst=DST_DR)
    a.label("c1_p23_w0")
    a.jcond(COND_RQM, 1, "c1_p23_w0")
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_INC)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 1, "c1_p23_last")
    a.op(src=SRC_A, dst=DST_DR)
    a.label("c1_p23_w1")
    a.jcond(COND_RQM, 1, "c1_p23_w1")
    a.jp("c1_p23_lp")
    a.label("c1_p23_last")
    mask_a(0x00FF)
    write_out(SRC_A)
    a.jp("cmd_ready")

    # =========================================================================
    # 0x06: Reverse Bitmap (byte-reverse AND nibble-swap via TSWAP Data ROM)
    # 1 byte/word in RAM[0x00..0xFE], R_06_COUNT at 0xFF[7:0] (count 1..255!).
    # Preserves R_TRANS (0xF0) across count >= 241 in R_06_COUNT[11:8].
    # =========================================================================
    a.label("cmd_06")
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.jcond(COND_ZA, 1, "cmd_wait")
    store_a(R_06_COUNT)
    a.op(src=SRC_A, dst=DST_B)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 1, "cmd_06_one")
    a.ld(DST_DP, 0x00)
    a.ld(DST_TR, 0x0010)
    a.label("cmd_06_f0w")
    a.jcond(COND_RQM, 1, "cmd_06_f0w")
    a.op(src=SRC_DR, dst=DST_RAM)
    set_dp(R_TRANS)
    a.op(src=SRC_RAM, dst=DST_A)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    set_dp(R_06_COUNT)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_RAM)
    a.op(src=SRC_A, dst=DST_RAM)
    a.op(alu=ALU_DEC, acc=ACC_B)
    emit_fast_read_seq(0x01, R_06_COUNT, None, last_drnf=True, b_preloaded=True, tr_preloaded=True)

    load_b(R_06_COUNT)
    mask_b(0x00FF)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.op(src=SRC_B, dst=DST_DP)
    a.ld(DST_TR, 0x0200)
    a.label("cmd_06_wr")
    a.op(src=SRC_RAM, dst=DST_A, dpl=DPL_DEC)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_DR)
    a.label("cmd_06_wo")
    a.jcond(COND_RQM, 1, "cmd_06_wo")
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZB, 1, "cmd_06_done")
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_DPL, 1, "cmd_06_bk", dpl_neq=0)
    a.jp("cmd_06_wr")
    a.label("cmd_06_bk")
    a.op(src=SRC_B, dst=DST_DP)
    a.jp("cmd_06_wr")

    a.label("cmd_06_done")
    load_a(R_06_COUNT)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x000F)
    store_a(R_TRANS)
    a.jp("cmd_ready")

    a.label("cmd_06_one")
    wait_in_drnf(DST_A)
    mask_a(0x00FF)
    a.ld(DST_TR, 0x0200)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_DR)
    a.label("cmd_06_1wo")
    a.jcond(COND_RQM, 1, "cmd_06_1wo")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x05: Overlay Bitmap with Transparent Color
    # Fast path (count <= 112): bm1 in 0x00..0x6F, bm2 in 0x70..0xDF.
    # Fallback (count 113..255): packed 2 bytes/word in 0x00..0x7F.
    # =========================================================================
    a.label("cmd_05")
    a.ld(DST_B, 112)
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    a.jcond(COND_ZA, 1, "cmd_wait")
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 1, "cmd_05_packed_s")

    # --- Fast path (count <= 112) ---
    a.op(src=SRC_A, dst=DST_B)
    a.ld(DST_DP, 0x00)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 1, "cmd_05_f1")
    a.label("cmd_05_f0w")
    a.jcond(COND_RQM, 1, "cmd_05_f0w")
    a.op(src=SRC_DR, dst=DST_RAM, dpl=DPL_INC)
    store_a(R_COUNT)
    a.op(alu=ALU_DEC, acc=ACC_B)
    emit_fast_read_seq(0x01, R_COUNT, None, last_drnf=False, b_preloaded=True)
    load_b(R_COUNT)
    a.op(alu=ALU_DEC, acc=ACC_B)
    emit_fast_read_seq(0x70, R_COUNT, None, last_drnf=True, b_preloaded=True, tr_preloaded=True)
    a.jp("cmd_05_blend")

    a.label("cmd_05_f1")
    store_a(R_COUNT)
    a.ld(DST_DP, 0x00)
    a.label("cmd_05_f1w0")
    a.jcond(COND_RQM, 1, "cmd_05_f1w0")
    a.op(src=SRC_DR, dst=DST_RAM)
    a.ld(DST_DP, 0x70)
    a.label("cmd_05_f1w1")
    a.jcond(COND_RQM, 1, "cmd_05_f1w1")
    a.op(src=SRC_DRNF, dst=DST_RAM)

    a.label("cmd_05_blend")
    set_sr_drc(usf1=0, usf0=1)
    a.ld(DST_A, 0)
    store_a(R_IDX)
    a.label("cmd_05_fb")
    load_a(R_IDX)
    a.ld(DST_TRB, 0x0070)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    store_a(R_BM2)
    load_a(R_IDX)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    store_a(R_BYTE)
    a.call("sub_blend")
    load_b(R_IDX)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)
    a.op(alu=ALU_INC, acc=ACC_B)
    store_b(R_IDX)
    load_a(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZA, 0, "cmd_05_fb")

    load_b(R_COUNT)
    a.ld(DST_DP, 0x00)
    a.ld(DST_TR, 0x0010)
    set_sr_drc(usf1=0, usf0=0)
    emit_fast_write_seq(0x00, None, None, b_preloaded=True, dp_tr_preloaded=True)
    a.jp("cmd_ready")

    # --- Packed fallback (count 113..255) ---
    a.label("cmd_05_packed_s")
    store_a(R_COUNT)
    a.ld(DST_A, 0)
    store_a(R_IDX)
    a.label("cmd_05_bm1")
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    store_a(R_BYTE)
    emit_write_packed_a(R_IDX, R_BYTE)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_05_bm1")

    a.ld(DST_A, 0)
    store_a(R_IDX)
    a.label("cmd_05_bm2")
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 1, "cmd_05_bm2_last")
    wait_in_dr(DST_A)
    a.jp("cmd_05_bm2_got")
    a.label("cmd_05_bm2_last")
    wait_in_drnf(DST_A)
    a.label("cmd_05_bm2_got")
    mask_a(0x00FF)
    store_a(R_BM2)
    emit_read_packed_a(R_IDX)
    store_a(R_BYTE)
    a.call("sub_blend")
    store_a(R_BYTE)
    emit_write_packed_a(R_IDX, R_BYTE)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_05_bm2")

    a.ld(DST_A, 0)
    store_a(R_IDX)
    a.label("cmd_05_out")
    emit_read_packed_a(R_IDX)
    write_out(SRC_A)
    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_05_out")
    a.jp("cmd_ready")

    # =========================================================================
    # 0x0D: Scale Bitmap
    # Input buffer:  RAM[0x00..0x7F] (n_in <= 128, covers in_px 1..255)
    # Output buffer: RAM[0x80..0xEF] (n_out <= 112, covers out_px 1..224!)
    # Matches real DSP-2 USF1 signaling: USF1=1 during compute and on out[0]
    # (SR=0xC4), then USF1=0 (SR=0x84) for out[1..n_out-1].
    # =========================================================================
    a.label("cmd_0D")
    wait_in_dr(DST_A)
    mask_a(0x00FF)
    store_a(R_COUNT)              # in_px
    a.op(alu=ALU_INC, acc=ACC_A)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    store_a(R_N_IN)               # n_in (0 if in_px==0, else 1..128)
    a.op(src=SRC_A, dst=DST_B)
    a.op(alu=ALU_DEC, acc=ACC_B)  # B = n_in - 1 (sets both ZB and SB0!)

    wait_in_dr(DST_A)
    mask_a(0x00FF)
    store_a(R_OUT_PX)             # out_px
    a.jcond(COND_ZA, 1, "cmd_wait")
    a.jcond(COND_SB0, 1, "cmd_wait")  # in_px == 0

    emit_fast_read_seq(0x00, R_N_IN, None, last_drnf=True, b_preloaded=True)
    set_sr_drc(usf1=1, usf0=0)

    load_b(R_OUT_PX)
    a.op(alu=ALU_INC, acc=ACC_B)
    a.op(alu=ALU_SHR1, acc=ACC_B)
    store_b(R_N_OUT)              # n_out (1..128)

    # Clear unused low nibble of last input byte when in_px is odd
    load_a(R_COUNT)
    mask_a(0x0001)
    a.jcond(COND_ZA, 1, "cmd_0D_even_in")
    load_a(R_N_IN)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_B)
    mask_b(0x00F0)
    a.op(src=SRC_B, dst=DST_RAM)
    a.label("cmd_0D_even_in")

    # Copy + zero pad when in_px <= out_px
    load_a(R_OUT_PX)
    load_b(R_COUNT)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "cmd_0D_copy")

    # --- Scale down: 18-bit unsigned restoring division ---
    load_a(R_COUNT)
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_L, 0x0200)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(R_TMP0)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(R_TMP1)

    a.ld(DST_A, 0)
    store_a(R_TMP2)
    store_a(R_STEP_LO)
    store_a(R_STEP_HI)
    load_a(R_OUT_PX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_TMP3)

    a.ld(DST_A, 18)
    store_a(R_IDX)
    a.label("cmd_0D_div")
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B)
    load_a(R_STEP_LO)
    a.op(alu=ALU_SHL1, acc=ACC_A)
    store_a(R_STEP_LO)
    load_b(R_STEP_HI)
    a.op(alu=ALU_SHL1, acc=ACC_B)
    store_b(R_STEP_HI)

    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B)
    load_a(R_TMP2)
    a.op(alu=ALU_SHL1, acc=ACC_A)
    load_b(R_TMP1)
    a.ld(DST_TRB, 0x0002)
    a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.jcond(COND_ZB, 1, "cmd_0D_div_b0")
    a.op(alu=ALU_INC, acc=ACC_A)
    a.label("cmd_0D_div_b0")
    store_a(R_TMP2)

    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B)
    load_a(R_TMP0)
    a.op(alu=ALU_SHL1, acc=ACC_A)
    store_a(R_TMP0)
    load_b(R_TMP1)
    a.op(alu=ALU_SHL1, acc=ACC_B)
    store_b(R_TMP1)

    load_a(R_TMP2)
    load_b(R_TMP3)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 1, "cmd_0D_div_nosub")
    store_a(R_TMP2)
    load_a(R_STEP_LO)
    a.ld(DST_TRB, 0x0001)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    store_a(R_STEP_LO)
    a.label("cmd_0D_div_nosub")

    load_a(R_IDX)
    a.op(alu=ALU_DEC, acc=ACC_A)
    store_a(R_IDX)
    a.jcond(COND_ZA, 0, "cmd_0D_div")

    # Compute scaled pixels into RAM[0x80..0xEF] when n_out <= 112 (out_px <= 224),
    # else stream directly (out_px 225..255). Note: R_TMP0 is reused as out_byte.
    a.ld(DST_A, 0)
    store_a(R_ACC_LO)
    store_a(R_ACC_HI)
    store_a(R_IDX)
    store_a(R_TMP0)

    a.label("cmd_0D_loop")
    load_a(R_ACC_LO)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "cmd_0D_pos_p")
    mask_a(0x7FFF)
    shr_a_to_a(10)
    a.ld(DST_TRB, 0x0020)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.jp("cmd_0D_pos_hi")
    a.label("cmd_0D_pos_p")
    shr_a_to_a(10)
    a.label("cmd_0D_pos_hi")
    load_b(R_ACC_HI)
    a.op(src=SRC_B, dst=DST_K)
    a.ld(DST_L, 0x0020)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)

    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.op(src=SRC_A, dst=DST_DP)
    a.jcond(COND_CA, 1, "cmd_0D_px_odd")
    a.op(src=SRC_RAM, dst=DST_A)
    shr_a_to_a(4)
    mask_a(0x000F)
    a.jp("cmd_0D_px_got")
    a.label("cmd_0D_px_odd")
    a.op(src=SRC_RAM, dst=DST_A)
    mask_a(0x000F)
    a.label("cmd_0D_px_got")

    load_b(R_IDX)
    mask_b(0x0001)
    a.jcond(COND_ZB, 0, "cmd_0D_k_odd")
    a.op(alu=ALU_SHL4, acc=ACC_A)
    mask_a(0x00F0)
    store_a(R_TMP0)
    a.jp("cmd_0D_k_next")
    a.label("cmd_0D_k_odd")
    load_b(R_TMP0)
    or_ab()
    a.op(src=SRC_A, dst=DST_TR)
    # Buffer into RAM[0x80 + (k >> 1)] whenever n_out <= 112 (out_px <= 224)
    load_a(R_N_OUT)
    a.ld(DST_B, 112)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 1, "cmd_0D_k_stream")
    load_a(R_IDX)
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.ld(DST_TRB, 0x0080)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_TR, dst=DST_RAM)
    a.ld(DST_A, 0)
    store_a(R_TMP0)
    a.jp("cmd_0D_k_next")
    a.label("cmd_0D_k_stream")
    a.op(src=SRC_TR, dst=DST_DR)
    # Clear USF1 immediately on out[0] (k == 1) before waiting for CPU read,
    # matching real DSP-2 so polling (SR & 0x60) == 0 cannot deadlock.
    load_a(R_IDX)
    a.ld(DST_B, 1)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_0D_ks_noclr")
    set_sr_drc(usf1=0, usf0=0)
    a.label("cmd_0D_ks_noclr")
    a.label("cmd_0D_ks_w")
    a.jcond(COND_RQM, 1, "cmd_0D_ks_w")
    a.ld(DST_A, 0)
    store_a(R_TMP0)

    a.label("cmd_0D_k_next")
    load_a(R_ACC_LO)
    load_b(R_STEP_LO)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(R_ACC_LO)
    load_b(R_ACC_HI)
    set_dp(R_STEP_HI)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM)
    store_b(R_ACC_HI)

    load_a(R_IDX)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    load_b(R_OUT_PX)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "cmd_0D_loop")

    # Emit buffered RAM[0x80..0x80+n_out-1] if n_out <= 112
    load_a(R_N_OUT)
    a.ld(DST_B, 112)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 1, "cmd_0D_tail_stream")
    load_a(R_OUT_PX)
    mask_a(0x0001)
    a.jcond(COND_ZA, 1, "cmd_0D_buf_emit")
    load_b(R_TMP0)
    load_a(R_N_OUT)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.ld(DST_TRB, 0x0080)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)
    a.label("cmd_0D_buf_emit")
    # Write out[0] to DR, clear USF1=0 immediately (SR=0x84) BEFORE waiting
    # for CPU read so polling (SR & 0x60) == 0 cannot deadlock, then fast-stream out[1..].
    a.ld(DST_DP, 0x80)
    a.op(src=SRC_RAM, dst=DST_DR)
    set_sr_drc(usf1=0, usf0=0)
    a.label("cmd_0D_b0w")
    a.jcond(COND_RQM, 1, "cmd_0D_b0w")
    load_b(R_N_OUT)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.jcond(COND_ZB, 1, "cmd_ready")
    emit_fast_write_seq(0x81, None, None, b_preloaded=True)
    a.jp("cmd_ready")

    a.label("cmd_0D_tail_stream")
    load_a(R_OUT_PX)
    mask_a(0x0001)
    a.jcond(COND_ZA, 1, "cmd_0D_done")
    load_a(R_TMP0)
    write_out(SRC_A)

    a.label("cmd_0D_done")
    set_sr_drc(usf1=0, usf0=0)
    a.jp("cmd_ready")

    # --- Copy + zero pad: in_px <= out_px ---
    a.label("cmd_0D_copy")
    # Zero-pad RAM[R_N_IN..R_N_OUT-1] while USF1=1 (safe in 0x00..0x7F)
    load_a(R_N_IN)
    store_a(R_IDX)
    a.label("cmd_0D_cp_pad")
    load_a(R_IDX)
    load_b(R_N_OUT)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_SA0, 0, "cmd_0D_cp_emit0")
    load_a(R_IDX)
    a.op(src=SRC_A, dst=DST_DP)
    a.ld(DST_B, 0)
    a.op(src=SRC_B, dst=DST_RAM)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_IDX)
    a.jp("cmd_0D_cp_pad")

    a.label("cmd_0D_cp_emit0")
    load_b(R_N_OUT)
    a.ld(DST_DP, 0x00)
    a.ld(DST_TR, 0x0010)
    set_sr_drc(usf1=0, usf0=0)
    emit_fast_write_seq(0x00, None, None, b_preloaded=True, dp_tr_preloaded=True)
    a.jp("cmd_ready")

    return a.finalize()


def write_mif(path: Path, words: list[int], width: int, desc: str) -> str:
    hex_w = (width + 3) // 4
    lines = [
        "-- Copyright (C) 2026 the FES contributors",
        "-- SPDX-License-Identifier: GPL-3.0-or-later",
        f"-- {desc}",
        "-- Generated by fes/dsp2_clean.py; do not edit by hand.",
        f"WIDTH={width};",
        f"DEPTH={len(words)};",
        "ADDRESS_RADIX=HEX;",
        "DATA_RADIX=HEX;",
        "CONTENT BEGIN",
    ]
    for i, w in enumerate(words):
        lines.append(f"  {i:03X} : {w:0{hex_w}X};")
    lines.append("END;")
    return "\n".join(lines) + "\n"


def main() -> int:
    check = "--check" in sys.argv[1:]
    prog = build_program()
    data = build_data()
    used = max((i + 1 for i, w in enumerate(prog) if w != 0), default=0)
    p_text = write_mif(OUT_PROG, prog, 24, "Clean open-source SNES DSP-2 program ROM")
    d_text = write_mif(OUT_DATA, data, 16, "Clean open-source SNES DSP-2 analytical lookup tables")
    if check:
        if not OUT_PROG.exists() or OUT_PROG.read_text() != p_text:
            print("ERROR: dsp2_clean_p.mif is out of date; run python3 fes/dsp2_clean.py")
            return 1
        if not OUT_DATA.exists() or OUT_DATA.read_text() != d_text:
            print("ERROR: dsp2_clean_d.mif is out of date; run python3 fes/dsp2_clean.py")
            return 1
        print(f"OK: dsp2_clean_p.mif ({used}/{PROG_DEPTH}) and dsp2_clean_d.mif ({DATA_DEPTH}) up to date")
        return 0
    OUT_PROG.write_text(p_text)
    OUT_DATA.write_text(d_text)
    print(f"Wrote {OUT_PROG} ({used}/{PROG_DEPTH} prog words) and {OUT_DATA} ({DATA_DEPTH} data words)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
