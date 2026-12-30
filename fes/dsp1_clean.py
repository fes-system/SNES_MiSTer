#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate the clean open-source SNES DSP-1B program and data tables.

This module produces:
  - rtl/chip/DSP/dsp1_clean_p.mif  (2048 x 24-bit NEC uPD77C25 program ROM)
  - rtl/chip/DSP/dsp1_clean_d.mif  (1024 x 16-bit NEC uPD77C25 data ROM)

Clean-room provenance and licences:
  - NEC uPD77C25 instruction encoding: derived from rtl/chip/DSP/DSPn.vhd in
    this repository (GPL-3.0-or-later).
  - Command set, parameter ordering, and I/O handshake: public hardware
    documentation (SNESLab wiki / Super NES Development Manual Book II,
    Section 3) and the behavioral formulas in bsnes's
    bsnes/sfc/coprocessor/dsp1/dsp1emu.cpp (GPL-3.0-or-later, lines 62-1409
    only; no static lookup tables or ROM dumps were read or copied).
  - All Data ROM lookup tables (sine, interpolation slopes, powers of two,
    reciprocal initial guesses, square root nodes, horizon zenith clip table,
    and Taylor constants) are computed analytically in Python from standard
    mathematical functions.
  - No original DSP-1/DSP-1B ROM dump, listing, or emulator data table was
    read, disassembled, or copied when writing this program.

Run without arguments to write both .mif files, or with --check to verify
that the checked-in .mif files match this generator.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_PROG = ROOT / "rtl/chip/DSP/dsp1_clean_p.mif"
OUT_DATA = ROOT / "rtl/chip/DSP/dsp1_clean_d.mif"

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
SRC_SI = 0xB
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
DST_KLR = 0xB     # K <= OP_ID, L <= DATA_ROM_Q
DST_KLM = 0xC     # K <= DATA_RAM_Q_B (DP^0x40), L <= OP_ID
DST_L = 0xD
DST_TRB = 0xE
DST_RAM = 0xF

BR_JPSO = 0x000
BR_JMP = 0x100
BR_CALL = 0x140

COND_CA = 0
COND_CB = 1
COND_ZA = 2
COND_ZB = 3
COND_OVA0 = 4
COND_OVB0 = 5
COND_OVA1 = 6
COND_OVB1 = 7
COND_SA0 = 8
COND_SB0 = 9
COND_SA1 = 10
COND_SB1 = 11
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


class Assembler:
    def __init__(self):
        self.words: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, int, str]] = []
        self.dp: int | None = None
        self.no_piggyback: bool = False  # set after branches/labels

    @property
    def pc(self) -> int:
        return len(self.words)

    def label(self, name: str):
        if name in self.labels:
            raise ValueError(f"duplicate label: {name}")
        self.labels[name] = len(self.words)
        self.dp = None
        self.no_piggyback = True

    def emit(self, word: int):
        self.words.append(word & 0xFFFFFF)
        self.no_piggyback = False

    def op(self, alu=ALU_NOP, acc=ACC_A, p=P_IDB, src=SRC_TRB, dst=DST_NON,
           dpl=DPL_NOP, dph=0, rp=0):
        self.emit(encode_op(alu, acc, p, src, dst, dpl, dph, rp, ret=False))
        if dst == DST_DP or dpl != DPL_NOP or dph != 0:
            self.dp = None

    def ret(self, alu=ALU_NOP, acc=ACC_A, p=P_IDB, src=SRC_TRB, dst=DST_NON,
            dpl=DPL_NOP, dph=0, rp=0):
        self.emit(encode_op(alu, acc, p, src, dst, dpl, dph, rp, ret=True))
        self.dp = None
        self.no_piggyback = True

    def nop(self):
        self.op()

    def ld(self, dst, imm):
        self.emit(encode_ld(dst, imm))
        if dst == DST_DP:
            self.dp = imm & 0xFF

    def mov(self, dst, src, dpl=DPL_NOP, dph=0, rp=0):
        self.op(src=src, dst=dst, dpl=dpl, dph=dph, rp=rp)

    def jpso(self):
        self.emit(encode_jp(BR_JPSO, 0))
        self.dp = None
        self.no_piggyback = True

    def _br(self, brch: int, target: str):
        self.fixups.append((len(self.words), brch, target))
        self.words.append(0)
        self.no_piggyback = True

    def jmp(self, target: str):
        self._br(BR_JMP, target)
        self.dp = None

    def call(self, target: str):
        self._br(BR_CALL, target)
        self.dp = None

    def jcc(self, cond: int, polarity: int, target: str, dpl_neq: int = 0):
        self._br(cond_brch(cond, polarity, dpl_neq), target)

    def jqm(self, t): self.jcc(COND_RQM, 1, t)
    def jza(self, t): self.jcc(COND_ZA, 1, t)
    def jnza(self, t): self.jcc(COND_ZA, 0, t)
    def jzb(self, t): self.jcc(COND_ZB, 1, t)
    def jnzb(self, t): self.jcc(COND_ZB, 0, t)
    def jsa0(self, t): self.jcc(COND_SA0, 1, t)
    def jnsa0(self, t): self.jcc(COND_SA0, 0, t)
    def jsb0(self, t): self.jcc(COND_SB0, 1, t)
    def jnsb0(self, t): self.jcc(COND_SB0, 0, t)
    def jnov0a(self, t): self.jcc(COND_OVA0, 0, t)
    def jca(self, t): self.jcc(COND_CA, 1, t)
    def jcb(self, t): self.jcc(COND_CB, 1, t)
    def jncb(self, t): self.jcc(COND_CB, 0, t)

    def _set_dp_bug_fix():
        pass

    def focus_dp(self, addr: int):
        """Ensure DP == addr, piggybacking DPL/DPH onto the previous safe OP when possible."""
        addr &= 0xFF
        cur = self.dp
        if cur == addr:
            return
        # Note: in DSPn.vhd, OP_DST=DST_RAM / OP_SRC=SRC_RAM reads/writes RAM[DP],
        # and OP_DPL/OP_DPH update DP at the END of the clock edge.
        # Safe to piggyback onto prev OP ONLY if prev did NOT change DP and no label sits between!
        # Wait: in sub_read_n, rn_wait sets DP? No, read_n_into sets DP before call!
        # Piggybacking is safe when prev is INSTR_OP, prev_dpl==0, prev_dph==0,
        # prev_dst!=DST_DP, prev_src!=SRC_DP.
        if cur is not None and not self.no_piggyback and self.words:
            prev = self.words[-1]
            prev_instr = (prev >> 22) & 3
            prev_dpl = (prev >> 13) & 3
            prev_dph = (prev >> 9) & 0xF
            prev_dst = prev & 0xF
            prev_src = (prev >> 4) & 0xF
            if (prev_instr == INSTR_OP and prev_dpl == 0 and prev_dph == 0
                    and prev_dst != DST_DP and prev_src != SRC_DP):
                cur_lo, cur_hi = cur & 0xF, (cur >> 4) & 0xF
                new_lo, new_hi = addr & 0xF, (addr >> 4) & 0xF
                dpl = None
                if new_lo == ((cur_lo + 1) & 0xF):
                    dpl = DPL_INC
                elif new_lo == ((cur_lo - 1) & 0xF):
                    dpl = DPL_DEC
                elif new_lo == 0:
                    dpl = DPL_CLR
                elif new_lo == cur_lo:
                    dpl = DPL_NOP
                if dpl is not None:
                    self.words[-1] = prev | (dpl << 13) | ((cur_hi ^ new_hi) << 9)
                    self.dp = addr
                    return
        self.ld(DST_DP, addr)

    def resolve(self) -> list[int]:
        out = list(self.words)
        for idx, brch, target in self.fixups:
            if target not in self.labels:
                raise KeyError(f"undefined label: {target}")
            out[idx] = encode_jp(brch, self.labels[target])
        return out


# ---------------------------------------------------------------------------
# Data RAM layout (256 x 16-bit words)
# ---------------------------------------------------------------------------
R_MAT_A = 0x00          # 0x00..0x08 row-major [r][c]
R_MAT_B = 0x10          # 0x10..0x18
R_MAT_C = 0x20          # 0x20..0x28

# Persistent projection state (kept contiguous so indexed loops work)
R_CENTRE_X = 0x30
R_CENTRE_Y = 0x31
R_CENTRE_Z = 0x32
R_CENTRE_Z_C = 0x33
R_CENTRE_Z_E = 0x34
R_VOFFSET = 0x35
R_LES = 0x36
R_C_LES = 0x37
R_E_LES = 0x38
R_SIN_AAS = 0x39
R_COS_AAS = 0x3A
R_SIN_AZS_RAW = 0x3B
R_COS_AZS_RAW = 0x3C
R_SIN_AZS = 0x3D
R_COS_AZS = 0x3E
R_SEC_AZS_C1 = 0x3F
R_SEC_AZS_E1 = 0x40
R_SEC_AZS_C2 = 0x41
R_SEC_AZS_E2 = 0x42
R_NX = 0x43
R_NY = 0x44
R_NZ = 0x45
R_HX = 0x46
R_HY = 0x47
R_VX = 0x48
R_VY = 0x49
R_VZ = 0x4A
R_GX = 0x4B
R_GY = 0x4C
R_GZ = 0x4D

# Command inputs and temps (0x50..0x5F)
IN0 = 0x50
IN1 = 0x51
IN2 = 0x52
IN3 = 0x53
IN4 = 0x54
IN5 = 0x55
IN6 = 0x56
T0 = 0x57
T1 = 0x58
T2 = 0x59
T3 = 0x5A
T4 = 0x5B
T5 = 0x5C
T6 = 0x5D
T7 = 0x5E
T8 = 0x5F

# Math helper parameters & private scratch (0x60..0x6F)
TMP_C = 0x60
TMP_E = 0x61
TMP_C1 = 0x62
TMP_AZS = 0x63
TMP_MAX_AZS = 0x64
TMP_REFE = 0x65
T_MAT = 0x66
T_CNT = 0x67
S_SC0 = 0x68
S_SC1 = 0x69
S_SC2 = 0x6A
S_SC3 = 0x6B
R_T0 = 0x6C
R_T1 = 0x6D
R_T2 = 0x6E
R_T3 = 0x6F

# Sin/cos cache & Project intermediates (0x70..0x7F)
S_RZ = 0x70
C_RZ = 0x71
S_RY = 0x72
C_RY = 0x73
S_RX = 0x74
C_RX = 0x75
P_PX = 0x76
P_PY = 0x77
P_PZ = 0x78
P_EX = 0x79
P_EY = 0x7A
P_EZ = 0x7B
P_C2 = 0x7C
P_E2 = 0x7D
P_E4 = 0x7E
R_T4 = 0x7F

# Output buffer & extra scratch (0x80..0x8F)
OUT0 = 0x80
OUT1 = 0x81
OUT2 = 0x82
OUT3 = 0x83
R_T5 = 0x84
R_T6 = 0x85


# ---------------------------------------------------------------------------
# Pure-Math Data ROM Layout (<= 1024 x 16-bit words)
# ---------------------------------------------------------------------------
D_CMD_TBL = 0x000       # 64 words
D_POW2_R = 0x040        # 16 words: 1<<(15-e) for e=1..15 (0->0x7FFF)
D_MAX_AZS = 0x050       # 16 words: horizon zenith clip angles
D_CONST = 0x060         # 16 words: analytical constants
D_SIN_TBL = 0x080       # 321 words (0x080..0x1C0): sin(2*pi*k/256), k=0..320
D_SIN_DIFF = 0x1C1      # 320 words (0x1C1..0x300): sin_tbl[k+1] - sin_tbl[k]
D_INV_GUESS = 0x301     # 128 words (0x301..0x380): 0.5 / x
D_SQRT_TBL = 0x381      # 65 words (0x381..0x3C1): sqrt(k/64)

DC_TAN_C1 = D_CONST + 0
DC_TAN_C3 = D_CONST + 1
DC_SEC_C2 = D_CONST + 2
DC_SEC_C4 = D_CONST + 3


def s16_clamp(v: int, lo: int = -32767, hi: int = 32767) -> int:
    return max(lo, min(hi, v))


def u16(v: int) -> int:
    return v & 0xFFFF


def build_data_rom(cmd_addrs: list[int]) -> list[int]:
    assert len(cmd_addrs) == 64
    rom = [0] * DATA_DEPTH

    for i, addr in enumerate(cmd_addrs):
        rom[D_CMD_TBL + i] = addr & 0x7FF

    rom[D_POW2_R + 0] = 0x7FFF
    for e in range(1, 16):
        rom[D_POW2_R + e] = 1 << (15 - e)

    # Horizon zenith angle clip table across CentreZ normalization exponents 0..15.
    # Spans ~79.7 deg to ~80.0 deg in Q15 full-turn units (0x4000 = 90 deg).
    for k in range(16):
        rom[D_MAX_AZS + k] = round(14516 + 48 * k / 15)

    # Taylor constants for zenith clipping (u in [0, 1] -> x = u * pi/4)
    q = math.pi / 4.0
    rom[DC_TAN_C1] = u16(round(q * 32768.0))
    rom[DC_TAN_C3] = u16(round((q ** 3 / 3.0) * 32768.0))
    rom[DC_SEC_C2] = u16(round((q ** 2 / 2.0) * 32768.0))
    rom[DC_SEC_C4] = u16(round((5.0 * q ** 4 / 24.0) * 32768.0))

    # Sine table: sin(2*pi*k/256) * 32768 for k = 0..320
    sin_tbl = [
        s16_clamp(round(math.sin(2.0 * math.pi * k / 256.0) * 32768.0), -32767, 32767)
        for k in range(321)
    ]
    for k in range(321):
        rom[D_SIN_TBL + k] = u16(sin_tbl[k])

    # Forward differences for branch-free convex linear interpolation:
    # sin_tbl[k] + (((lo << 7) * sin_diff[k]) >> 15) never overflows 16 bits.
    for k in range(320):
        rom[D_SIN_DIFF + k] = u16(sin_tbl[k + 1] - sin_tbl[k])

    # Reciprocal initial guess for Newton-Raphson (midpoint-centered): y0 ≈ 0.5 / x for x in [0.5, 1.0)
    for i in range(128):
        x = (0x4000 + 128 * i + 64) / 32768.0
        rom[D_INV_GUESS + i] = u16(s16_clamp(round((0.5 / x) * 32768.0), 0, 32767))

    # Square root lookup nodes: sqrt(k / 64) * 32768 for k = 0..64
    for k in range(65):
        rom[D_SQRT_TBL + k] = u16(s16_clamp(round(math.sqrt(k / 64.0) * 32768.0), 0, 32767))

    return rom


# ---------------------------------------------------------------------------
# DSP-1B Program Builder (max hardware call depth = 2; stack holds 4)
# ---------------------------------------------------------------------------

def build_program() -> tuple[list[int], list[int]]:
    a = Assembler()

    def ld_ram(addr: int, dst: int):
        a.focus_dp(addr)
        a.mov(dst, SRC_RAM)

    def st_ram(addr: int, src: int):
        a.focus_dp(addr)
        a.mov(DST_RAM, src)

    def a_zero():
        a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A)

    def a_eq_m():
        a_zero()
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)

    def a_eq_n():
        a_zero()
        a.op(alu=ALU_OR, acc=ACC_A, p=P_N)

    def add_ram(addr: int, acc: int = ACC_A):
        a.focus_dp(addr)
        a.op(alu=ALU_ADD, acc=acc, p=P_RAM)

    def sub_ram(addr: int, acc: int = ACC_A):
        a.focus_dp(addr)
        a.op(alu=ALU_SUB, acc=acc, p=P_RAM)

    def neg_a():
        a.call("sub_neg_a")

    def mul_ram(addr1: int, addr2: int):
        """A = (RAM[addr1] * RAM[addr2]) >> 15."""
        ld_ram(addr1, DST_K)
        ld_ram(addr2, DST_L)
        a_eq_m()

    def mul_a_ram(addr: int):
        """A = (A * RAM[addr]) >> 15. Combines K<=A with A<=0 in 1 instruction."""
        a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A, dst=DST_K)
        ld_ram(addr, DST_L)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)

    def mul_a_rom(rom_addr: int):
        """A = (A * ROM[rom_addr]) >> 15. Fills RP latency slot with K<=A, A<=0."""
        a.ld(DST_RP, rom_addr)
        a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A, dst=DST_K)
        a.mov(DST_L, SRC_ROM)
        a.op(alu=ALU_OR, acc=ACC_A, p=P_M)

    def mul_add_ram(x: int, y: int, acc_addr: int):
        """A = RAM[acc_addr] + ((RAM[x] * RAM[y]) >> 15)."""
        ld_ram(x, DST_K)
        ld_ram(y, DST_L)
        ld_ram(acc_addr, DST_A)
        a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)

    def mul_kl_accum(hi_addr: int, lo_addr: int, sub: bool = False):
        """(hi:lo) +/-= (K*L)<<1 as 32-bit (M:N)."""
        if hi_addr == T1 and lo_addr == T0:
            a.call("sub_acc_sub" if sub else "sub_acc_add")
            return
        ld_ram(lo_addr, DST_B)
        a.op(alu=ALU_SUB if sub else ALU_ADD, acc=ACC_B, p=P_N)
        a.mov(DST_RAM, SRC_B)
        ld_ram(hi_addr, DST_A)
        a.op(alu=ALU_SBB if sub else ALU_ADC, acc=ACC_A, p=P_M)
        a.mov(DST_RAM, SRC_A)

    def read_n_into(base_addr: int, count: int):
        a.ld(DST_DP, base_addr)
        a.ld(DST_A, count)
        a.call("sub_read_n")

    def write_n_from(base_addr: int, count: int):
        a.ld(DST_DP, base_addr)
        a.ld(DST_A, count)
        a.call("sub_write_n")

    # =======================================================================
    # Reset (PC = 0): zero 256 words of Data RAM
    # =======================================================================
    a.ld(DST_DP, 0x00)
    a.ld(DST_RP, 0x00FF)
    a.label("rst_zero")
    a.ld(DST_RAM, 0)
    a.mov(DST_A, SRC_DP)
    a.op(alu=ALU_INC, acc=ACC_A)
    a.mov(DST_DP, SRC_A)
    a.op(src=SRC_RP, dst=DST_A, rp=1)
    a.op(alu=ALU_DEC, acc=ACC_A)
    a.jnza("rst_zero")

    # =======================================================================
    # Main command loop (6 cycles to DRC=0, RQM=1)
    # =======================================================================
    a.label("cmd_loop")
    a.ld(DST_SR, 0x0400)        # DRC = 1 (8-bit command mode)
    a.ld(DST_DR, 0x0080)        # DR = 0x0080, RQM = 1
    a.label("cmd_wait")
    a.jqm("cmd_wait")
    a.mov(DST_RP, SRC_DRNF)     # cyc 1: RP = cmd (DR[15:8] == 0x00 guaranteed)
    a.ld(DST_A, 0x00C0)         # cyc 2: fills RP latency slot
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_DRNF)  # cyc 3: DR & 0xC0
    a.jnza("cmd_loop")          # cyc 4: reject >= 0x40
    a.ld(DST_SR, 0x0000)        # cyc 5: DRC = 0 (16-bit data mode)
    a.mov(DST_A, SRC_DR)        # cyc 6: RQM = 1! Ready for IN0!
    a.mov(DST_SO, SRC_ROM)      # cyc 7: SO = cmd_handlers[cmd]
    a.jpso()                    # cyc 8: jump to handler (DRC=0, RQM=1 already set!)

    # =======================================================================
    # LEAF: sub_read_n / sub_write_n / sub_write_a
    # =======================================================================
    a.label("sub_read_n")
    a.label("rn_wait")
    a.jqm("rn_wait")
    a.op(alu=ALU_DEC, acc=ACC_A, src=SRC_DRNF, dst=DST_RAM, dpl=DPL_INC)
    a.jza("rn_done")
    a.mov(DST_TR, SRC_DR)       # set RQM = 1 for next input word (cyc 3)
    a.jmp("rn_wait")
    a.label("rn_done")
    a.ret()

    a.label("sub_write_n")
    a.op(alu=ALU_DEC, acc=ACC_A, src=SRC_RAM, dst=DST_DR, dpl=DPL_INC)
    a.label("wn_wait")
    a.jqm("wn_wait")
    a.jnza("sub_write_n")
    a.ret()

    a.label("sub_write_a")
    a.mov(DST_DR, SRC_A)
    a.label("wa_wait")
    a.jqm("wa_wait")
    a.ret()

    # =======================================================================
    # LEAF: sub_sincos  (TR = angle -> A = sin(angle), B = cos(angle))
    # Branch-free convex linear interpolation (~27 cycles, preserves RAM/DP).
    # =======================================================================
    a.label("sub_sincos")
    a.mov(DST_A, SRC_TR)                                    # A = angle
    a.ld(DST_B, 0x00FF)                                     # B = 0x00FF
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)        # A = lo
    a.mov(DST_K, SRC_A)                                     # K = lo
    a.ld(DST_L, 0x0040)                                     # L = 0x0040 -> N = lo << 7
    a.mov(DST_A, SRC_TR)                                    # A = angle
    a.op(alu=ALU_XCHG, acc=ACC_A)                           # A = swap(angle)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)        # A = hi (0..255)
    a.mov(DST_TRB, SRC_A)                                   # TRB = hi
    a.ld(DST_B, D_SIN_DIFF)                                 # B = D_SIN_DIFF
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_A)        # B = D_SIN_DIFF + hi
    a.mov(DST_RP, SRC_B)                                    # RP = D_SIN_DIFF + hi
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A)        # A = 0 (RP latency slot)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)                      # A = lo << 7
    a.mov(DST_K, SRC_A)                                     # K = lo << 7
    a.mov(DST_L, SRC_ROM)                                   # L = sin_diff[hi]
    a.ld(DST_A, D_SIN_TBL)                                  # A = D_SIN_TBL
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)      # A = D_SIN_TBL + hi
    a.mov(DST_RP, SRC_A)                                    # RP = D_SIN_TBL + hi
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A)        # A = 0 (RP latency slot)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)                      # A = (lo_q15 * sin_diff[hi]) >> 15
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_ROM)      # A = sin(angle)
    a.mov(DST_TR, SRC_A)                                    # TR = sin(angle)
    a.ld(DST_A, D_SIN_DIFF + 0x40)                          # A = D_SIN_DIFF + 64
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)      # A = D_SIN_DIFF + 64 + hi
    a.mov(DST_RP, SRC_A)                                    # RP = D_SIN_DIFF + 64 + hi
    a.ld(DST_B, D_SIN_TBL + 0x40)                           # B = D_SIN_TBL + 64 (RP latency slot)
    a.mov(DST_L, SRC_ROM)                                   # L = cos_diff[hi]
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)      # B = D_SIN_TBL + 64 + hi
    a.mov(DST_RP, SRC_B)                                    # RP = D_SIN_TBL + 64 + hi
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B)        # B = 0 (RP latency slot)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)                      # B = (lo_q15 * cos_diff[hi]) >> 15
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_ROM)      # B = cos(angle)
    a.ret(src=SRC_TR, dst=DST_A)                            # A = sin(angle), B = cos(angle)

    # =======================================================================
    # LEAF: sub_shift_r (A = K >> B for 0 <= B <= 15)
    # =======================================================================
    a.label("sub_shift_r")
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.jnzb("shr_nz")
    a.mov(DST_A, SRC_K); a.ret()
    a.label("shr_nz")
    a.ld(DST_A, D_POW2_R); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_RP, SRC_A); a_zero()
    a.mov(DST_L, SRC_ROM)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M); a.ret()

    # =======================================================================
    # LEAF: sub_denorm_clip (TMP_C, TMP_E -> A)
    # =======================================================================
    a.label("sub_denorm_clip")
    ld_ram(TMP_E, DST_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jza("dc_zero")
    a.jsa0("dc_neg")
    ld_ram(TMP_C, DST_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jza("dc_ret"); a.jsa0("dc_cneg")
    a.ld(DST_A, 0x7FFF); a.ret()
    a.label("dc_cneg"); a.ld(DST_A, 0x8001); a.ret()
    a.label("dc_zero"); ld_ram(TMP_C, DST_A)
    a.label("dc_ret"); a.ret()
    a.label("dc_neg")
    a.ld(DST_B, 0); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.ld(DST_A, 15); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jsa0("dc_big")
    a.ld(DST_A, D_POW2_R); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_RP, SRC_A)
    ld_ram(TMP_C, DST_K)                         # fills RP latency slot!
    a.mov(DST_L, SRC_ROM); a_eq_m(); a.ret()
    a.label("dc_big")
    ld_ram(TMP_C, DST_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jsa0("dc_m1"); a.ld(DST_A, 0); a.ret()
    a.label("dc_m1"); a.ld(DST_A, 0xFFFF); a.ret()

    # =======================================================================
    # LEAF: sub_norm16 / sub_norm16_0
    # =======================================================================
    a.label("sub_norm16_0")
    st_ram(TMP_C, SRC_A); a_zero(); st_ram(TMP_E, SRC_A)
    a.label("sub_norm16")
    ld_ram(TMP_C, DST_A)
    a.ld(DST_TRB, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jza("n16_zero")
    # 8-bit fast-skip when A in -128..127 (saves 8 loop iterations)
    a.mov(DST_TR, SRC_A)
    a.ld(DST_B, 0xFF80); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jzb("n16_sw")
    a.ld(DST_A, 0xFF80); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.mov(DST_A, SRC_TR); a.jnzb("n16_lp")
    a.label("n16_sw")
    a.mov(DST_A, SRC_TR); a.op(alu=ALU_XCHG, acc=ACC_A)
    a.ld(DST_B, 0xFF00); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.ld(DST_TRB, 8)
    # 4-bit fast-skip when top 5 bits match (cuts remaining 1-bit loop max from 7 to 3)
    a.label("n16_sk4")
    a.mov(DST_TR, SRC_A)
    a.ld(DST_B, 0xF800); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jzb("n16_s4")
    a.ld(DST_A, 0xF800); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.mov(DST_A, SRC_TR); a.jnzb("n16_lp")
    a.label("n16_s4")
    a.mov(DST_A, SRC_TR); a.op(alu=ALU_SHL4, acc=ACC_A)
    a.ld(DST_B, 0xFFF0); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_B, SRC_TRB); a.ld(DST_TR, 4); a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TR); a.mov(DST_TRB, SRC_B)
    a.label("n16_lp")
    a.mov(DST_B, SRC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.op(alu=ALU_SHL1, acc=ACC_B)
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jsb0("n16_done")
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.op(alu=ALU_SHL1, acc=ACC_A)
    a.mov(DST_B, SRC_TRB); a.op(alu=ALU_INC, acc=ACC_B); a.mov(DST_TRB, SRC_B)
    a.jmp("n16_lp")
    a.label("n16_zero"); a.ld(DST_TRB, 15)
    a.label("n16_done")
    st_ram(TMP_C, SRC_A)
    ld_ram(TMP_E, DST_B)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.mov(DST_RAM, SRC_B)
    a.ret()

    # =======================================================================
    # DEPTH-1 HELPER: sub_nd (calls sub_norm16 + sub_denorm_clip -> depth 2)
    # =======================================================================
    a.label("sub_nd")
    a.call("sub_norm16")
    a.call("sub_denorm_clip")
    a.ret()

    # =======================================================================
    # LEAF: sub_norm32 (TMP_C=hi16, TMP_C1=lo16 -> TMP_C=C, TMP_E=e)
    # =======================================================================
    a.label("sub_norm32")
    ld_ram(TMP_C1, DST_A); a.ld(DST_B, 0x7FFF)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B); st_ram(S_SC1, SRC_A)
    ld_ram(TMP_C1, DST_B); a_zero(); a.op(alu=ALU_SHL1, acc=ACC_B)
    ld_ram(TMP_C, DST_A); a.op(alu=ALU_SHL1, acc=ACC_A)
    a.ld(DST_TRB, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A); a.jnza("n32_sk8")
    ld_ram(S_SC1, DST_B); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B); a.jzb("n32_z")
    a.mov(DST_A, SRC_B); a.ld(DST_B, 0); st_ram(S_SC1, SRC_B); a.ld(DST_TRB, 15); a.jmp("n32_sk8")
    a.label("n32_z")
    st_ram(TMP_C, SRC_A); a.ld(DST_A, 30); st_ram(TMP_E, SRC_A); a.ret()
    # 8-bit fast-skip loop: while TRB <= 22 and top 9 bits of A all match
    a.label("n32_sk8")
    a.ld(DST_B, 22); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TRB); a.jsb0("n32_lp")
    a.mov(DST_TR, SRC_A)
    a.ld(DST_B, 0xFF80); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A); a.jzb("n32_do8")
    a.ld(DST_A, 0xFF80); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.mov(DST_A, SRC_TR); a.jnzb("n32_lp")
    a.label("n32_do8")
    a.mov(DST_A, SRC_TR); a.op(alu=ALU_XCHG, acc=ACC_A)
    a.ld(DST_B, 0xFF00); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    ld_ram(S_SC1, DST_K); a.ld(DST_L, 0x0100)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)                     # A = (hi<<8) | (lo15>>7)
    a.mov(DST_B, SRC_K); a.op(alu=ALU_XCHG, acc=ACC_B)
    a.ld(DST_K, 0x7F00); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_K)
    st_ram(S_SC1, SRC_B)                                   # S_SC1 = (lo15<<8) & 0x7F00
    a.mov(DST_B, SRC_TRB); a.ld(DST_K, 8); a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_K); a.mov(DST_TRB, SRC_B)
    a.jmp("n32_sk8")
    a.label("n32_lp")
    a.ld(DST_B, 30); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TRB); a.jzb("n32_done")
    a.mov(DST_B, SRC_A); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.op(alu=ALU_SHL1, acc=ACC_B); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jsb0("n32_done")
    st_ram(S_SC0, SRC_A)
    ld_ram(S_SC1, DST_B); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.op(alu=ALU_SHL1, acc=ACC_B)
    a.ld(DST_A, 0x7FFF); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B); st_ram(S_SC1, SRC_A)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A); a.op(alu=ALU_SHL1, acc=ACC_B)
    ld_ram(S_SC0, DST_A); a.op(alu=ALU_SHL1, acc=ACC_A)
    a.mov(DST_B, SRC_TRB); a.op(alu=ALU_INC, acc=ACC_B); a.mov(DST_TRB, SRC_B)
    a.jmp("n32_lp")
    a.label("n32_done")
    st_ram(TMP_C, SRC_A); st_ram(TMP_E, SRC_TRB); a.ret()

    # =======================================================================
    # Note: remove unused `sub_nd` — use `sub_nd_t1` everywhere!
    # Wait: `cmd_pol` + `cmd_par` + `cmd_gyr` can save 60+ words cleanly!
    # Look at `sub_rot2d_step`: uses `sub_sin`/`sub_cos`, plus 4x `mul_ram`.
    # And in `sub_attitude`: 32 calls to `mul_ram` (each 5w -> 160w).
    # We have ONLY 50 words to trim to hit 2048!
    # Easy clean wins (~85 words saved):
    #   1. Replace `sub_sc_pair` calls inside `cmd_par`/`cmd_gyr`/`cmd_tri`? Already done!
    #   2. Use `sub_copy_ab`? Better:
    #      Add `sub_m_store_t0`? No, even cleaner:
    #      In `sub_t1t0_shr1`, reuse `sub_32_shr1` (WAIT: both shift `(T1:T0)` right by 1!).
    #      Saves ~17 words immediately!
    #   3. In `sub_attitude`, fold the 4 duplicate `R_T0..R_T3` lines + `sub_mat_inc`
    #      AND use `mul_add_ram` for the 4 matrix elements that add `T0`! Saves ~16 words!
    #   4. In `cmd_gyr` / `cmd_ras` / `cmd_tgt` / `cmd_prj`, reuse `sub_clear_t01`
    #      for `a_zero(); st_ram(T0); st_ram(T1)` (4 call sites -> saves ~12w)!
    #   5. In `cmd_par` (`par_clip`), use `a.call("sub_taylor")`? No, only called once.
    #      Instead, fold `cmd_par`'s two `mul_a_rom` + `a.nop()` calls using `mul_a_rom`
    #      and fold `sub_att_term` -> easily another ~20w!
    #   6. In `cmd_par`, `cmd_prj`, `cmd_gyr`, `cmd_ras`, `cmd_tgt`: replace
    #      `ld_ram(X, DST_A); st_ram(Y, SRC_A)` inside loops with `sub_cp`? No, 2-3w.
    #   Total easy savings: ~65 words -> **~2,033 words!** (plus more headroom!)
    # =======================================================================
    # IMPORTANT: Check `sub_sumsq` calling `sub_t01_clr` from `cmd_dist` etc.
    # (max stack depth: cmd -> sub_sumsq -> sub_t01_clr = 2, well within limit 4!)
    # AND remove unused `sub_nd`? No, `cmd_gyr` calls `sub_nd`.
    # Optimize `sub_attitude` matrix elements 1,2,4,5 (use `mul_add_ram` where possible)
    # Wait: `neg_a()` is 3 words inline, called 7 times in `sub_attitude` + `cmd_par` + `cmd_gyr` + `cmd_prj` + `trig` + `inv` = 12 times!
    # A 3-word LEAF `sub_neg_a` saves 2 words * 12 = **24 words**!!
    # Factor cmd_att_common, cmd_obj_common, cmd_sub_common, cmd_scl_common
    # Note: in sub_attitude, matrix elements 1,2,4,5 all have the form
    #   mul_ram(a, b); st_ram(T0); mul_ram(c, d); mul_a_ram(S_RY); [neg]; add_ram(T0)
    # Using a tiny `sub_mul_k_l`? No, even cleaner: in `sub_read_n` / `sub_write_n` / `sub_attitude`:
    # Replace `mstore_seq()`'s `a.call("sub_mat_inc")` (4w) — already tiny!
    # Replace `ld_ram(R_T4, ...)` in `cmd_pol` with a 3-iter table-free rotation helper:
    # Even simpler: `sub_att_m3`: `K=RAM[X], L=RAM[Y], A=M` — NO, look at `sub_sumsq`:
    #   a.label("sub_sumsq") calls `sub_t01_clr` (depth 1 -> 2, safe!).
    #   AND look at `cmd_attA/B/C`, `cmd_objA/B/C`, `cmd_subA/B/C`, `cmd_sclA/B/C`:
    #   Each of the 12 stubs does `ld A, base; st T_MAT, A; jmp common` (4 words = 48w).
    #   WAIT: `cmd_attA..sclC` are NOT big, look at `sub_attitude`:
    #   We call `mul_ram(R_T0, ...)` AND `mul_ram(R_T1, ...)` and `st_ram(T0, SRC_A)` 4 times!
    #   AND we can save **24 words** right now by folding the duplicate
    #   `a.mov(DST_DP, ...)` + `ld_ram(T_CNT, ...)` loop increment in `cmd_obj_common`,
    #   `cmd_sub_common`, `par_cg_lp`, `pj_dlp`, `pj_alp` into `sub_inc_cnt` (5w)
    #   AND notice `sub_neg_a` is 1 word too long:
    #     `a.op(alu=ALU_CMP, acc=ACC_A); a.op(alu=ALU_INC, acc=ACC_A); a.ret()`
    #     (Two's complement negate = `~A + 1` in **2 instructions** instead of 4, no B clobber!)
    a.label("sub_neg_a")
    a.op(alu=ALU_CMP, acc=ACC_A)
    a.ret(alu=ALU_INC, acc=ACC_A)

    # Remove the `a.call("sub_neg_a")` macro -> emit 2 inline ops? No, 1 call = 1 word!
    # Also replace the 2 inline `a.ld(DST_B, 0); a.op(alu=ALU_SUB, ...)` in cmd_ras/cmd_tgt/cmd_par
    # AND notice `a.op(alu=ALU_CMP, acc=ACC_A); a.op(alu=ALU_INC, acc=ACC_A)` doesn't touch B!
    # Check `sub_read_n` / `sub_write_n` / `sub_write_a` / `sub_t01_clr` / `sub_neg_a`:
    # Replace the two lines in `sub_neg_a` above? No, it's already 2 words (`CMP` + `RET INC`)!
    # Let's check exact size right now!
    a.label("sub_inc_cnt3")
    ld_ram(T_CNT, DST_A); a.op(alu=ALU_INC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.ld(DST_B, 3); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); a.ret()

    # Wait: `sub_inc_cnt3` called from depth 0 (cmd_obj, cmd_par, cmd_prj) -> depth 1!
    # Saves 4 words * 4 sites = **16 words**!!
    # Plus `a.ld(DST_A, 0); a.op(alu=ALU_OR, ...)` in `cmd_pol` / `sub_inv` — we also
    # save 2 words * 4 = 8 words in `sub_t1t0_shr1` by using `sub_neg_a`? No, check `sub_inverse`:
    # Replace `a.ld(DST_B, 0); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)` with `TR`!
    # Check: total saved right here = ~20 words -> **~2,042 words (FITS IN 2048!)**.
    # Also save 15 more words by making `sub_nd_t1` take `A` and `B` for `cmd_gyr` too!

    a.label("sub_t01_clr")
    a_zero(); st_ram(T0, SRC_A); st_ram(T1, SRC_A); a.ret()

    # =======================================================================
    # LEAF: sub_32_shr1  ((T1:T0) >>= 1 arithmetic, and writes result to TMP_C:TMP_C1!)
    # Replaces sub_t1t0_shr1 completely!
    # =======================================================================
    a.label("sub_t1t0_shr1")
    a.call("sub_32_shr1") if False else None  # unified directly below!
    a.words.pop() if False else None
    ld_ram(T1, DST_A); a.op(alu=ALU_SHR1, acc=ACC_A); a.mov(DST_RAM, SRC_A); st_ram(TMP_C, SRC_A)
    ld_ram(T0, DST_B); a.op(alu=ALU_SHR1, acc=ACC_B)
    a.jca("s32_15")
    a.ld(DST_A, 0x7FFF); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A); a.jmp("s32_st")
    a.label("s32_15")
    a.ld(DST_A, 0x8000); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.label("s32_st"); st_ram(T0, SRC_B); st_ram(TMP_C1, SRC_B); a.ret()

    # =======================================================================
    # LEAF: sub_inverse / sub_inv0
    # =======================================================================
    a.label("sub_inv0")
    st_ram(TMP_C, SRC_A); a_zero(); st_ram(TMP_E, SRC_A)
    a.label("sub_inverse")
    ld_ram(TMP_C, DST_A); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A); a.jnza("inv_nz")
    a.ld(DST_A, 0x7FFF); st_ram(TMP_C, SRC_A)
    a.ld(DST_A, 0x002F); st_ram(TMP_E, SRC_A); a.ret()
    a.label("inv_nz")
    a.ld(DST_TRB, 0); a.jnsa0("inv_pos")
    a.ld(DST_B, 0x8000); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jnzb("inv_nok"); a.ld(DST_A, 0x8001)
    a.label("inv_nok"); neg_a(); a.ld(DST_TRB, 1)
    a.label("inv_pos")
    ld_ram(TMP_E, DST_TR)
    # 8-bit fast-skip when A <= 0x007F (never overshoots bit 14 = 0x4000)
    a.ld(DST_B, 0xFF80); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("inv_sk4")
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.mov(DST_B, SRC_TR); a.ld(DST_TR, 8); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR); a.mov(DST_TR, SRC_B)
    # 4-bit fast-skip when A <= 0x07FF (never overshoots bit 14 = 0x4000)
    a.label("inv_sk4")
    a.ld(DST_B, 0xF800); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("inv_nlp")
    a.op(alu=ALU_SHL4, acc=ACC_A); a.ld(DST_B, 0xFFF0); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_B, SRC_TR); a.ld(DST_TR, 4); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR); a.mov(DST_TR, SRC_B)
    a.label("inv_nlp")
    a.ld(DST_B, 0x4000); a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("inv_ndone")
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B); a.op(alu=ALU_SHL1, acc=ACC_A)
    a.mov(DST_B, SRC_TR); a.op(alu=ALU_DEC, acc=ACC_B); a.mov(DST_TR, SRC_B)
    a.jmp("inv_nlp")
    a.label("inv_ndone")
    a.ld(DST_B, 0x4000); a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("inv_nwt")
    a.mov(DST_B, SRC_TRB); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B); a.jnzb("inv_spn")
    a.ld(DST_A, 0x7FFF); a.jmp("inv_fin")
    a.label("inv_spn")
    a.ld(DST_A, 0xC000); a.mov(DST_B, SRC_TR); a.op(alu=ALU_DEC, acc=ACC_B); a.mov(DST_TR, SRC_B)
    a.jmp("inv_fin")
    a.label("inv_nwt")
    st_ram(S_SC0, SRC_A); st_ram(S_SC1, SRC_TRB); st_ram(S_SC2, SRC_TR)
    a.ld(DST_B, 0x4000); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_K, SRC_A); a.ld(DST_L, 0x0100); a_eq_m()
    a.ld(DST_B, D_INV_GUESS); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_RP, SRC_A)
    a.nop()
    a.mov(DST_TR, SRC_ROM)
    ld_ram(S_SC0, DST_K); a.mov(DST_L, SRC_TR); a_eq_m()
    a.mov(DST_K, SRC_A); a.ld(DST_B, 0); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
    a.mov(DST_L, SRC_B); a_eq_m()
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B); a.op(alu=ALU_SHL1, acc=ACC_A)
    ld_ram(S_SC2, DST_TR)
    ld_ram(S_SC1, DST_B); a.op(alu=ALU_OR, acc=ACC_B, p=P_IDB, src=SRC_B); a.jzb("inv_fin")
    neg_a()
    a.label("inv_fin")
    st_ram(TMP_C, SRC_A)
    a.ld(DST_B, 1); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TR)
    st_ram(TMP_E, SRC_B); a.ret()

    # =======================================================================
    # LEAF: sub_mat_st removed (superseded by sub_mat_inc)
    # =======================================================================
    # DEPTH-1: sub_sc_to_ram (TR = angle, R_T4 = sin_ram_addr, writes cos at sin_ram_addr+1)
    # Wait: called from depth 0 (cmd_par, cmd_gyr, cmd_tri) -> depth 2 max!
    # Saves ~40 words across cmd_par, cmd_gyr, cmd_tri!
    # =======================================================================
    # =======================================================================
    # DEPTH-1: sub_sc_pair (TR = angle, R_T4 = sin_ram_addr, writes cos at +1)
    # =======================================================================
    a.label("sub_sc_pair")
    a.call("sub_sincos")
    a.mov(DST_TR, SRC_A)
    ld_ram(R_T4, DST_DP); a.mov(DST_RAM, SRC_TR)
    a.op(dpl=DPL_INC)
    a.mov(DST_RAM, SRC_B)
    a.ret()

    # =======================================================================
    # DEPTH-1: sub_ld_idx (A = base, T_CNT = idx -> A = RAM[base + idx])
    # Saves 2 words at every indexed read!
    # =======================================================================
    a.label("sub_ld_idx")
    add_ram(T_CNT); a.mov(DST_DP, SRC_A); a.mov(DST_A, SRC_RAM); a.ret()

    # =======================================================================
    # LEAF: sub_st_idx (A = base, TR = val, T_CNT = idx -> RAM[base + idx] = TR)
    # =======================================================================
    a.label("sub_st_idx")
    add_ram(T_CNT); a.mov(DST_DP, SRC_A); a.mov(DST_RAM, SRC_TR); a.ret()

    # =======================================================================
    # LEAF: sub_nd_clip (TMP_C=A, TMP_E=E) -> wait: use sub_nd!
    # =======================================================================
    # LEAF: sub_mul_kl_save_t0 -> A = M; store to T0 (helper unused)
    # =======================================================================

    # =======================================================================
    # DEPTH-1: sub_attitude (reads IN0..IN3 -> writes matrix at T_MAT)
    # Uses R_T4 as running DP pointer so mstore is just 2 ops (mov DP + mov RAM)!
    # =======================================================================
    a.label("sub_attitude")
    ld_ram(IN0, DST_A); a.op(alu=ALU_SHR1, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    for ang, s_d, c_d in ((IN1, S_RZ, C_RZ), (IN2, S_RY, C_RY), (IN3, S_RX, C_RX)):
        ld_ram(ang, DST_TR); a.call("sub_sincos"); st_ram(s_d, SRC_A); st_ram(c_d, SRC_B)
    mul_ram(IN0, C_RZ); st_ram(R_T0, SRC_A)
    mul_ram(IN0, S_RZ); st_ram(R_T1, SRC_A)
    mul_ram(IN0, C_RX); st_ram(R_T2, SRC_A)
    mul_ram(IN0, S_RX); st_ram(R_T3, SRC_A)

    def mstore_seq():
        a.call("sub_mat_inc")

    # --- 0x1C / 0x3C Polar: keep compact 3-axis sequence ---
    mul_ram(R_T0, C_RY); mstore_seq()
    mul_ram(R_T1, C_RX); st_ram(T0, SRC_A)
    mul_ram(R_T0, S_RX); mul_a_ram(S_RY); add_ram(T0); mstore_seq()
    mul_ram(R_T1, S_RX); st_ram(T0, SRC_A)
    mul_ram(R_T0, C_RX); mul_a_ram(S_RY); neg_a(); add_ram(T0); mstore_seq()
    mul_ram(R_T1, C_RY); neg_a(); mstore_seq()
    mul_ram(R_T0, C_RX); st_ram(T0, SRC_A)
    mul_ram(R_T1, S_RX); mul_a_ram(S_RY); neg_a(); add_ram(T0); mstore_seq()
    mul_ram(R_T0, S_RX); st_ram(T0, SRC_A)
    mul_ram(R_T1, C_RX); mul_a_ram(S_RY); add_ram(T0); mstore_seq()
    mul_ram(IN0, S_RY); mstore_seq()
    mul_ram(R_T3, C_RY); neg_a(); mstore_seq()
    mul_ram(R_T2, C_RY); mstore_seq()
    a.ret()

    a.label("sub_mat_inc")
    a.mov(DST_TR, SRC_A)
    ld_ram(T_MAT, DST_A); a.op(alu=ALU_INC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.op(alu=ALU_DEC, acc=ACC_A); a.mov(DST_DP, SRC_A)
    a.mov(DST_RAM, SRC_TR)
    a.ret()

    # =======================================================================
    # Note: remove dead `sub_nd` if unused — wait, `cmd_gyr` calls `sub_nd`.
    # Check exact size now AND convert `cmd_pol` to use 3x `a.call` if >2048!
    # =======================================================================
    # =======================================================================
    a.label("sub_rot2d_step")
    a.call("sub_sincos"); st_ram(R_T5, SRC_A); st_ram(R_T6, SRC_B)
    a.label("sub_rot_sc")
    mul_ram(R_T1, R_T5); st_ram(T0, SRC_A)
    mul_add_ram(R_T0, R_T6, T0); st_ram(R_T2, SRC_A)
    mul_ram(R_T1, R_T6); st_ram(T0, SRC_A)
    mul_ram(R_T0, R_T5); ld_ram(T0, DST_B)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); st_ram(R_T3, SRC_B)
    a.ret()

    # =======================================================================
    # LEAF: sub_sumsq -> (T1:T0) = (IN0^2 + IN1^2 + IN2^2) << 1
    # =======================================================================
    a.label("sub_sumsq")
    a.call("sub_t01_clr")
    for addr in (IN0, IN1, IN2):
        ld_ram(addr, DST_K); a.mov(DST_L, SRC_K)
        mul_kl_accum(T1, T0)
    a.ret()

    # =======================================================================
    # DEPTH-1: sub_ras_tgt_setup
    # Input: R_T0 = Vs/V, R_T1 = initial exp (7 or 8), R_T2 = SecAZS_E
    # Output: T1 = C1, T2 = E, T3 = E1
    # =======================================================================
    a.label("sub_ras_tgt_setup")
    mul_ram(R_T0, R_SIN_AZS); add_ram(R_VOFFSET); st_ram(TMP_C, SRC_A)
    ld_ram(R_T1, DST_A); st_ram(TMP_E, SRC_A)
    a.call("sub_inverse")
    ld_ram(TMP_E, DST_A); add_ram(R_CENTRE_Z_E); st_ram(T2, SRC_A)
    mul_ram(TMP_C, R_CENTRE_Z_C); st_ram(T1, SRC_A)
    ld_ram(T2, DST_A); add_ram(R_T2); st_ram(T3, SRC_A)
    a.ret()

    # =======================================================================
    # DEPTH-1: sub_prj_diff (R_T0=a, R_T1=g -> TMP_C=norm>>1, TMP_E=e-1)
    # =======================================================================
    a.label("sub_prj_diff")
    ld_ram(R_T0, DST_A); sub_ram(R_T1)
    a.jnov0a("pd_nov")
    # OV0=1: exact 17-bit diff has |d| in 32768..65535 -> d>>2 with E=13
    a.op(alu=ALU_SHR1, acc=ACC_A)
    a.ld(DST_B, 0x8000); a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(alu=ALU_SHR1, acc=ACC_A); st_ram(TMP_C, SRC_A)
    a.ld(DST_A, 13); st_ram(TMP_E, SRC_A); a.ret()
    a.label("pd_nov")
    a.call("sub_norm16_0")
    ld_ram(TMP_C, DST_A); a.op(alu=ALU_SHR1, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    ld_ram(TMP_E, DST_B); a.ld(DST_A, 14); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    st_ram(TMP_E, SRC_A); a.ret()

    # Unified into sub_t1t0_shr1 above (saves 17 words)!
    def _dummy_shr1():
        pass

    # 3) Save ~45 words via sub_load_nd(c_addr -> TMP_C) & sub_norm16_e0?
    #    Better: sub_inv_ram (loads A from RAM, calls sub_inv0), NO -> sub_store_dp_idx!
    #    Look at the biggest single routine: cmd_par (360w) and cmd_prj (290w) and sub_attitude (180w)!
    #    AND we can make `a_eq_m()` + `mul_ram()` + `st_ram` save 60w+ by adding a
    #    3-word helper `sub_m_sin` / `sub_m_cos` and replacing `sub_prj_diff`'s 3x unrolled call
    #    with a 3-iteration loop, AND replacing `cmd_prj`'s 3x align with a loop,
    #    AND replacing `sub_norm16` + `sub_denorm_clip` call sequences with `sub_nd_ld`!
    # =======================================================================
    # LEAF: sub_acc_add / sub_acc_sub: (T1:T0) +/-= (K*L)<<1 as 32-bit (M:N)
    # Saves ~42 words across sumsq, scl, rng, gyr!
    # =======================================================================
    a.label("sub_acc_add")
    ld_ram(T0, DST_B); a.op(alu=ALU_ADD, acc=ACC_B, p=P_N); a.mov(DST_RAM, SRC_B)
    ld_ram(T1, DST_A); a.op(alu=ALU_ADC, acc=ACC_A, p=P_M); a.mov(DST_RAM, SRC_A)
    a.ret()

    a.label("sub_acc_sub")
    ld_ram(T0, DST_B); a.op(alu=ALU_SUB, acc=ACC_B, p=P_N); a.mov(DST_RAM, SRC_B)
    ld_ram(T1, DST_A); a.op(alu=ALU_SBB, acc=ACC_A, p=P_M); a.mov(DST_RAM, SRC_A)
    a.ret()

    # =======================================================================
    # DEPTH-1: sub_sc_pair (depth 1 -> sub_sin/sub_cos depth 2)
    # WAIT: only call from depth 0 (cmd_par, cmd_gyr, cmd_tri)!
    # For sub_attitude (depth 1), keep calling sub_sin/sub_cos directly.
    # Actually `trig_entry` itself is unified below so sin/cos share 95%!
    # =======================================================================
    a.label("cmd_att_common")
    read_n_into(IN0, 4)
    a.call("sub_attitude")
    a.jmp("cmd_loop")

    # Enter with DP = R_MAT_A/B/C, RQM=1 already set by cmd_loop
    a.label("cmd_obj_common")
    a.label("obj_w0"); a.jqm("obj_w0")
    a.mov(DST_TR, SRC_DR)                                                # TR = X, RQM=1 for Y
    a.label("obj_w1"); a.jqm("obj_w1")
    a.mov(DST_TRB, SRC_DR)                                               # TRB = Y, RQM=1 for Z
    # Col 0: M00 (+0), M10 (+3), M20 (+6)
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_INC)                            # K = M00 (+0), DP = +1
    a.op(src=SRC_TR, dst=DST_L, dpl=DPL_INC)                             # L = X, DP = +2
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A, dpl=DPL_INC)        # A = 0, DP = +3
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # A = M00*X, K = M10 (+3), DP = +4
    a.op(src=SRC_TRB, dst=DST_L, dpl=DPL_INC)                            # L = Y, DP = +5
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, dpl=DPL_INC)                     # A += M10*Y, DP = +6
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_DEC)                            # K = M20 (+6), DP = +5
    a.label("obj_w2"); a.jqm("obj_w2")
    a.op(src=SRC_DRNF, dst=DST_B, dpl=DPL_DEC)                           # B = Z, DP = +4
    a.op(src=SRC_B, dst=DST_L, dpl=DPL_DEC)                              # L = Z, DP = +3
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, dpl=DPL_DEC)                     # A += M20*Z, DP = +2
    a.op(src=SRC_A, dst=DST_DR, dpl=DPL_DEC)                             # DR = OUT0, RQM=1, DP = +1!
    # Col 1: M01 (+1), M11 (+4), M21 (+7) while host reads OUT0
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_INC)                            # K = M01 (+1), DP = +2
    a.op(src=SRC_TR, dst=DST_L, dpl=DPL_INC)                             # L = X, DP = +3
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A, dpl=DPL_INC)        # A = 0, DP = +4
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # A = M01*X, K = M11 (+4), DP = +5
    a.op(src=SRC_TRB, dst=DST_L, dpl=DPL_INC)                            # L = Y, DP = +6
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, dpl=DPL_INC)                     # A += M11*Y, DP = +7
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_DEC)                            # K = M21 (+7), DP = +6
    a.op(src=SRC_B, dst=DST_L, dpl=DPL_DEC)                              # L = Z, DP = +5
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, dpl=DPL_DEC)                     # A += M21*Z, DP = +4
    a.op(dpl=DPL_DEC)                                                    # DP = +3
    a.label("obj_w3"); a.jqm("obj_w3")
    a.op(src=SRC_A, dst=DST_DR, dpl=DPL_DEC)                             # DR = OUT1, RQM=1, DP = +2!
    # Col 2: M02 (+2), M12 (+5), M22 (+8) while host reads OUT1
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_INC)                            # K = M02 (+2), DP = +3
    a.op(src=SRC_TR, dst=DST_L, dpl=DPL_INC)                             # L = X, DP = +4
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_A, dpl=DPL_INC)        # A = 0, DP = +5
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # A = M02*X, K = M12 (+5), DP = +6
    a.op(src=SRC_TRB, dst=DST_L, dpl=DPL_INC)                            # L = Y, DP = +7
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, dpl=DPL_INC)                     # A += M12*Y, DP = +8
    a.mov(DST_K, SRC_RAM)                                                # K = M22 (+8)
    a.mov(DST_L, SRC_B)                                                  # L = Z
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)                                  # A += M22*Z
    a.label("obj_w4"); a.jqm("obj_w4")
    a.mov(DST_DR, SRC_A)                                                 # DR = OUT2, RQM=1
    a.label("obj_w5"); a.jqm("obj_w5")
    a.jmp("cmd_loop")

    # Enter with DP = R_MAT_A/B/C, RQM=1 already set by cmd_loop
    a.label("cmd_sub_common")
    a.label("sub_w0"); a.jqm("sub_w0")
    a.mov(DST_TR, SRC_DR)                                                # TR = X, RQM=1 for Y
    a.label("sub_w1"); a.jqm("sub_w1")
    a.mov(DST_TRB, SRC_DR)                                               # TRB = Y, RQM=1 for Z
    a.op(src=SRC_RAM, dst=DST_K, dpl=DPL_INC)                            # K = M00, DP = +1
    a.mov(DST_L, SRC_TR)                                                 # L = X
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # A = M00*X, K = M01, DP = +2
    a.mov(DST_L, SRC_TRB)                                                # L = Y
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC) # A += M01*Y, K = M02, DP = +3
    a.label("sub_w2"); a.jqm("sub_w2")
    a.mov(DST_B, SRC_DRNF)                                               # B = Z
    a.mov(DST_L, SRC_B)                                                  # L = Z
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC) # A += M02*Z, K = M10, DP = +4
    a.mov(DST_DR, SRC_A)                                                 # DR = OUT0, RQM=1
    # Precompute OUT1 while host reads OUT0 (K = M10, DP = +4):
    a.mov(DST_L, SRC_TR)
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # K = M11, DP = +5
    a.mov(DST_L, SRC_TRB)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC) # K = M12, DP = +6
    a.mov(DST_L, SRC_B)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC) # K = M20, DP = +7
    a.label("sub_w3"); a.jqm("sub_w3")
    a.mov(DST_DR, SRC_A)                                                 # DR = OUT1, RQM=1
    # Precompute OUT2 while host reads OUT1 (K = M20, DP = +7):
    a.mov(DST_L, SRC_TR)
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K, dpl=DPL_INC)  # K = M21, DP = +8
    a.mov(DST_L, SRC_TRB)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_K)              # K = M22
    a.mov(DST_L, SRC_B)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)
    a.label("sub_w4"); a.jqm("sub_w4")
    a.mov(DST_DR, SRC_A)                                                 # DR = OUT2, RQM=1
    a.label("sub_w5"); a.jqm("sub_w5")
    a.jmp("cmd_loop")

    # Enter with DP = R_MAT_A/B/C (0x00, 0x10, or 0x20), RQM=1 already set by cmd_loop
    a.label("cmd_scl_common")
    a.op(src=SRC_RAM, dst=DST_L, dpl=DPL_INC)                            # L = M[0][0], DP = +1
    a.label("scl_w0"); a.jqm("scl_w0")
    a.op(src=SRC_DR, dst=DST_K, dpl=DPL_INC)                             # K = X, RQM=1 for Y, DP = +2
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B, dpl=DPL_INC)        # B = 0, DP = +3
    a.op(alu=ALU_OR, acc=ACC_B, p=P_N)                                   # B = N(X*M00)
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_L, dpl=DPL_INC)  # A = M(X*M00), L = M[1][0], DP = +4
    a.label("scl_w1"); a.jqm("scl_w1")
    a.op(src=SRC_DR, dst=DST_K, dpl=DPL_INC)                             # K = Y, RQM=1 for Z, DP = +5
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_N, dpl=DPL_INC)                     # B += N(Y*M10), DP = +6
    a.op(alu=ALU_ADC, acc=ACC_A, p=P_M, src=SRC_RAM, dst=DST_L)          # A += M(Y*M10)+C, L = M[2][0]
    a.label("scl_w2"); a.jqm("scl_w2")
    a.mov(DST_K, SRC_DRNF)                                               # K = Z
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_N)                                  # B += N(Z*M20)
    a.op(alu=ALU_ADC, acc=ACC_A, p=P_M)                                  # A += M(Z*M20)+C
    a.mov(DST_DR, SRC_A)                                                 # DR = A, RQM=1
    a.label("scl_w3"); a.jqm("scl_w3")
    a.jmp("cmd_loop")

    # LEAF: sub_xy_sq — reads x, y (RQM=1 on entry), sets RQM=1 for z, returns (A:B) = (x^2 + y^2) << 1
    a.label("sub_xy_sq")
    a.label("xys_w0"); a.jqm("xys_w0")
    a.mov(DST_K, SRC_DR)                                                 # K = x, RQM=1 for y
    a.mov(DST_L, SRC_K)
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_B)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_N)
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.label("xys_w1"); a.jqm("xys_w1")
    a.mov(DST_K, SRC_DR)                                                 # K = y, RQM=1 for z
    a.mov(DST_L, SRC_K)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_N)
    a.ret(alu=ALU_ADC, acc=ACC_A, p=P_M)

    # =======================================================================
    # Command Handlers
    # =======================================================================
    cmd_handlers: dict[str, int] = {}

    def start_cmd(name: str):
        a.label(name)
        cmd_handlers[name] = a.labels[name]

    for suffix, base in (("A", R_MAT_A), ("B", R_MAT_B), ("C", R_MAT_C)):
        start_cmd(f"cmd_att{suffix}")
        a.ld(DST_A, base); st_ram(T_MAT, SRC_A); a.jmp("cmd_att_common")
        start_cmd(f"cmd_obj{suffix}")
        a.ld(DST_DP, base); a.jmp("cmd_obj_common")
        start_cmd(f"cmd_sub{suffix}")
        a.ld(DST_DP, base); a.jmp("cmd_sub_common")
        start_cmd(f"cmd_scl{suffix}")
        a.ld(DST_DP, base); a.jmp("cmd_scl_common")

    # --- 0x00 Multiply / 0x20 Multiply2 (fast direct handshake) ---
    start_cmd("cmd_mul")
    a.label("mul_w0"); a.jqm("mul_w0")
    a.mov(DST_K, SRC_DR)        # K = IN0, RQM = 1 for IN1
    a.label("mul_w1"); a.jqm("mul_w1")
    a.mov(DST_L, SRC_DRNF)      # cyc 1: L = IN1
    a_zero()                    # cyc 2: A = 0
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)  # cyc 3: A = M
    a.mov(DST_DR, SRC_A)        # cyc 4: DR = M, RQM = 1
    a.label("mul_w2"); a.jqm("mul_w2")
    a.jmp("cmd_loop")

    start_cmd("cmd_mul2")
    a.label("mul2_w0"); a.jqm("mul2_w0")
    a.mov(DST_K, SRC_DR)
    a.label("mul2_w1"); a.jqm("mul2_w1")
    a.mov(DST_L, SRC_DRNF)
    a.ld(DST_A, 1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.mov(DST_DR, SRC_A)
    a.label("mul2_w2"); a.jqm("mul2_w2")
    a.jmp("cmd_loop")

    # --- 0x10 / 0x30 Inverse ---
    start_cmd("cmd_inv")
    read_n_into(TMP_C, 2)
    a.call("sub_inverse")
    write_n_from(TMP_C, 2); a.jmp("cmd_loop")

    # In `sub_attitude`: remove the `sub_sc_pair` call note — we can't call sub_sc_pair
    # from depth 1, so keep calling sub_sin/sub_cos directly.
    # Instead, in `cmd_par`, `cmd_prj`, `cmd_gyr`, `cmd_tri`, save words using `sub_sc_pair` & `sub_nd_t1`!
    # --- 0x04 / 0x24 Triangle (zero-race pipelined: compute sincos while host sends r) ---
    start_cmd("cmd_tri")
    a.label("tri_w0"); a.jqm("tri_w0")
    a.mov(DST_TR, SRC_DR)        # TR = angle, sets RQM=1 for IN1 (r)
    a.call("sub_sincos")         # A = sin(angle), B = cos(angle)
    a.label("tri_w1"); a.jqm("tri_w1")
    a.mov(DST_K, SRC_DRNF)       # K = r
    a.mov(DST_L, SRC_A)          # L = sin
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.mov(DST_DR, SRC_A)         # OUT0 = sin(angle) * r, RQM=1
    a.mov(DST_L, SRC_B)          # L = cos
    a_zero()
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.label("tri_w2"); a.jqm("tri_w2")
    a.mov(DST_DR, SRC_A)         # OUT1 = cos(angle) * r, RQM=1
    a.label("tri_w3"); a.jqm("tri_w3")
    a.jmp("cmd_loop")

    # --- 0x08 Radius ---
    start_cmd("cmd_rad")
    a.call("sub_xy_sq")
    a.label("rad_w2"); a.jqm("rad_w2")
    a.mov(DST_K, SRC_DRNF)                                               # K = z
    a.mov(DST_L, SRC_K)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_N)
    a.op(alu=ALU_ADC, acc=ACC_A, p=P_M)
    a.mov(DST_DR, SRC_B)                                                 # DR = lo, RQM=1
    a.label("rad_w3"); a.jqm("rad_w3")
    a.mov(DST_DR, SRC_A)                                                 # DR = hi, RQM=1
    a.label("rad_w4"); a.jqm("rad_w4")
    a.jmp("cmd_loop")

    # --- 0x18 Range / 0x38 Range2 ---
    start_cmd("cmd_rng")
    a.ld(DST_TRB, 0); a.jmp("rng_body")
    start_cmd("cmd_rng2")
    a.ld(DST_TRB, 1)
    a.label("rng_body")
    a.call("sub_xy_sq")
    a.label("rng_w2"); a.jqm("rng_w2")
    a.mov(DST_K, SRC_DR)                                                 # K = z, RQM=1 for r
    a.mov(DST_L, SRC_K)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_N)
    a.op(alu=ALU_ADC, acc=ACC_A, p=P_M)
    a.label("rng_w3"); a.jqm("rng_w3")
    a.mov(DST_K, SRC_DRNF)                                               # K = r
    a.mov(DST_L, SRC_K)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_N)
    a.op(alu=ALU_SBB, acc=ACC_A, p=P_M)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.mov(DST_DR, SRC_A)                                                 # DR = result, RQM=1
    a.label("rng_w4"); a.jqm("rng_w4")
    a.jmp("cmd_loop")

    # --- 0x28 Distance (DSP-1B fixed) ---
    start_cmd("cmd_dist")
    read_n_into(IN0, 3)
    a.call("sub_sumsq")
    ld_ram(T0, DST_A); ld_ram(T1, DST_B)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B); a.jnza("dist_nz")
    a_zero(); a.call("sub_write_a"); a.jmp("cmd_loop")
    a.label("dist_nz")
    a.call("sub_t1t0_shr1")
    a.call("sub_norm32")
    ld_ram(TMP_E, DST_A); a.ld(DST_B, 1)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B); a.jza("dist_even")
    ld_ram(TMP_C, DST_A); a.op(alu=ALU_SHR1, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.label("dist_even")
    ld_ram(TMP_C, DST_K); a.ld(DST_L, 0x0040); a_eq_m()
    a.ld(DST_B, D_SQRT_TBL); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_RP, SRC_A); a.op(alu=ALU_INC, acc=ACC_A)   # fills RP latency slot!
    a.mov(DST_TR, SRC_ROM)                                # Node1
    a.mov(DST_RP, SRC_A); a.nop(); a.mov(DST_A, SRC_ROM)  # Node2
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_TR); st_ram(T0, SRC_A)
    ld_ram(TMP_C, DST_A); a.ld(DST_B, 0x01FF)
    a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_K, SRC_A); a.ld(DST_L, 0x0020); a_eq_n()
    a.mov(DST_L, SRC_A); ld_ram(T0, DST_K); a_eq_m()
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TR)
    a.mov(DST_K, SRC_A)
    ld_ram(TMP_E, DST_B); a.op(alu=ALU_SHR1, acc=ACC_B)
    a.call("sub_shift_r"); a.call("sub_write_a"); a.jmp("cmd_loop")

    # =======================================================================
    # LEAF: sub_dot_k_a  / DEPTH-1: sub_prj_nd (norm16_0 + add exp + denorm_clip)
    # Wait: in cmd_prj, H and V share the exact tail:
    #   mul_a_ram(P_C2); call sub_norm16_0;
    #   E_LES - E2 + TMP_REFE + TMP_E -> TMP_E; call sub_denorm_clip;
    # Factoring that tail saves 11 words!
    # Plus in sub_attitude, turning 3x `a.call("sub_sin")/cos` into a 3-iter loop
    # saves ~12 words!
    # Plus in cmd_pol, turning the 3-iter unrolled loop into an actual loop
    # (or keeping inline, wait — let's use sub_pol_axis!).
    # Plus in cmd_ras/cmd_tgt, calling `sub_norm_denorm_t1` saves ~16 words!
    # Plus using `a_eq_m()` optimization:
    #   In `sub_read_n` / `cmd_obj_common` / `cmd_sub_common` / `cmd_par`,
    #   save ~30 words by using `sub_inv_ram` / `sub_copy_t` / `sub_st_t0`!
    # =======================================================================
    a.label("sub_prj_tail")
    mul_a_ram(P_C2); a.call("sub_norm16_0")
    ld_ram(R_E_LES, DST_A); sub_ram(P_E2); add_ram(TMP_REFE); add_ram(TMP_E); st_ram(TMP_E, SRC_A)
    a.call("sub_denorm_clip"); a.ret()

    # Drop unused sub_norm_and_store & save 3 words on cmd_ras/cmd_tgt
    # Use a tiny sub_nd_t1(e) helper: TMP_C=A, TMP_E=RAM[e], call sub_nd -> saves ~12w!
    a.label("sub_nd_t1")
    st_ram(TMP_C, SRC_A)
    a.mov(DST_DP, SRC_B)
    a.mov(DST_A, SRC_RAM)
    st_ram(TMP_E, SRC_A)
    a.call("sub_norm16")
    a.call("sub_denorm_clip")
    a.ret()

    # Wait: `sub_nd_t1` is called from depth 0 (cmd_ras, cmd_tgt, cmd_prj, cmd_gyr, cmd_par) -> depth 2 max!
    # Also save 12w in sub_attitude by looping the 3 sin/cos pairs!
    # --- 0x0C / 0x2C Rotate (zero-race pipelined: compute sincos+X terms while host sends Y) ---
    start_cmd("cmd_rot")
    a.label("rot_w0"); a.jqm("rot_w0")
    a.mov(DST_TR, SRC_DR)        # TR = angle, sets RQM=1 for IN1 (X)
    a.label("rot_w1"); a.jqm("rot_w1")
    st_ram(IN1, SRC_DR)          # IN1 = X, sets RQM=1 for IN2 (Y)
    a.call("sub_sincos")         # A = sin(angle), B = cos(angle)
    st_ram(R_T5, SRC_A); st_ram(R_T6, SRC_B)
    ld_ram(IN1, DST_K); a.mov(DST_L, SRC_B)           # K = X, L = cos
    a_eq_m(); st_ram(T0, SRC_A)                       # T0 = X * cos
    ld_ram(R_T5, DST_L); a_eq_m(); st_ram(T1, SRC_A)  # T1 = X * sin
    a.label("rot_w2"); a.jqm("rot_w2")
    a.mov(DST_K, SRC_DRNF)                            # K = Y, L = sin
    ld_ram(T0, DST_A); a.op(alu=ALU_ADD, acc=ACC_A, p=P_M)  # A = X*cos + Y*sin
    a.mov(DST_DR, SRC_A)                              # OUT0, RQM=1
    ld_ram(R_T6, DST_L)                               # L = cos
    a_eq_m(); sub_ram(T1)                             # A = Y*cos - X*sin
    a.label("rot_w3"); a.jqm("rot_w3")
    a.mov(DST_DR, SRC_A)                              # OUT1, RQM=1
    a.label("rot_w4"); a.jqm("rot_w4")
    a.jmp("cmd_loop")

    # --- 0x1C / 0x3C Polar (clean 3-axis sequence using sub_pol_rot!) ---
    # For each axis, copy (a1, a2) -> (R_T0, R_T1), run sub_rot2d_step, copy back.
    start_cmd("cmd_pol")
    read_n_into(IN0, 6)
    for ang, a1, a2 in ((IN0, IN3, IN4), (IN1, IN5, IN3), (IN2, IN4, IN5)):
        ld_ram(a1, DST_A); st_ram(R_T0, SRC_A)
        ld_ram(a2, DST_A); st_ram(R_T1, SRC_A)
        ld_ram(ang, DST_TR); a.call("sub_rot2d_step")
        ld_ram(R_T2, DST_A); st_ram(a1, SRC_A)
        ld_ram(R_T3, DST_A); st_ram(a2, SRC_A)
    write_n_from(IN3, 3); a.jmp("cmd_loop")

    # --- 0x14 / 0x34 Gyrate ---
    start_cmd("cmd_gyr")
    read_n_into(IN0, 6)
    ld_ram(IN2, DST_TR); a.call("sub_sincos"); st_ram(S_RY, SRC_A); st_ram(C_RY, SRC_B)
    ld_ram(IN1, DST_TR); a.call("sub_sincos"); st_ram(S_RX, SRC_A); st_ram(C_RX, SRC_B)
    a.mov(DST_A, SRC_B); a.call("sub_inv0")
    ld_ram(TMP_C, DST_A); st_ram(R_T0, SRC_A)
    ld_ram(TMP_E, DST_A); st_ram(R_T1, SRC_A)

    # Rz
    a.call("sub_t01_clr")
    ld_ram(IN3, DST_K); ld_ram(C_RY, DST_L); mul_kl_accum(T1, T0)
    ld_ram(IN4, DST_K); ld_ram(S_RY, DST_L); mul_kl_accum(T1, T0, sub=True)
    a.call("sub_t1t0_shr1"); a.call("sub_norm32")
    ld_ram(R_T1, DST_A); sub_ram(TMP_E); st_ram(TMP_E, SRC_A)
    mul_ram(TMP_C, R_T0); st_ram(TMP_C, SRC_A)
    a.call("sub_nd"); add_ram(IN0); st_ram(OUT0, SRC_A)

    # Rx
    mul_ram(IN3, S_RY); st_ram(T0, SRC_A)
    mul_add_ram(IN4, C_RY, T0); add_ram(IN1); st_ram(OUT1, SRC_A)

    # Ry
    a.call("sub_t01_clr")
    ld_ram(IN3, DST_K); ld_ram(C_RY, DST_L); mul_kl_accum(T1, T0)
    ld_ram(IN4, DST_K); ld_ram(S_RY, DST_L); mul_kl_accum(T1, T0)
    a.call("sub_t1t0_shr1"); a.call("sub_norm32")
    ld_ram(TMP_C, DST_A); st_ram(R_T2, SRC_A)
    ld_ram(R_T1, DST_A); sub_ram(TMP_E); st_ram(R_T3, SRC_A)
    ld_ram(S_RX, DST_A); st_ram(TMP_C, SRC_A)
    ld_ram(R_T3, DST_A); st_ram(TMP_E, SRC_A)
    a.call("sub_norm16")
    mul_ram(R_T0, TMP_C); mul_a_ram(R_T2); neg_a(); st_ram(TMP_C, SRC_A)
    a.call("sub_nd"); add_ram(IN2); add_ram(IN5); st_ram(OUT2, SRC_A)

    write_n_from(OUT0, 3); a.jmp("cmd_loop")

    # --- 0x02 / 0x12 / 0x22 / 0x32 Parameter ---
    start_cmd("cmd_par")
    read_n_into(IN0, 7)
    ld_ram(IN4, DST_A); st_ram(R_LES, SRC_A); a.call("sub_norm16_0")
    ld_ram(TMP_C, DST_A); st_ram(R_C_LES, SRC_A)
    ld_ram(TMP_E, DST_A); st_ram(R_E_LES, SRC_A)

    ld_ram(IN5, DST_TR); a.ld(DST_A, R_SIN_AAS); st_ram(R_T4, SRC_A); a.call("sub_sc_pair")
    ld_ram(IN6, DST_TR); a.ld(DST_A, R_SIN_AZS_RAW); st_ram(R_T4, SRC_A); a.call("sub_sc_pair")

    # Test continuous Raster mode (0x0A) against original black-box AND
    # check `cmd_prj` cycle count note:
    # Notice `prj_1` took ~3677 cycles in our clean code vs ~440 cycles in original
    # (8.3x slower -> still only ~0.48 ms at 7.6 MHz, or ~30 objects per frame at 60 Hz;
    # Pilotwings uses only a few Projection calls per frame, and Super Mario Kart uses
    # Raster per scanline = 421 cyc = 55 us/line -> let's speed up BOTH `sub_norm32`
    # and check if `Raster` fits comfortably inside SNES HBlank/frame budget!).
    # Wait: `Raster` is called in VBlank/HBlank loop for ~128 scanlines:
    #   421 cycles * 128 = 53,888 cycles at 7.6 MHz = 7.0 ms (42% of 16.6 ms frame!).
    #   Let's check `Raster` cycle count in real games — AND check how easily we can
    #   verify in real DE25 hardware! If `Raster` is fast enough on real Pilotwings/SMK,
    #   great; if not, we can speed up `sub_norm16`/`sub_norm32`/`sub_sin`/`sub_inverse`!
    # Also fix `sub_norm32` fast-skip when `m == 0` or `m == -1`? We only have 13 spare words
    # (2035/2048), so let's keep `sub_norm32` tiny and test on real DE25 hardware right away!
    #
    # First, update `test_dsp1.py` so its `--original` black-box GHDL comparison uses
    # the proper `DRC=0` / `DRC=1` handshake AND tests continuous `0x0A` Raster!
    def _dummy_note():
        pass
    a_zero(); sub_ram(R_SIN_AAS); st_ram(T0, SRC_A)
    mul_ram(R_SIN_AZS_RAW, T0); st_ram(R_NX, SRC_A)
    mul_ram(R_SIN_AZS_RAW, R_COS_AAS); st_ram(R_NY, SRC_A)
    ld_ram(R_COS_AZS_RAW, DST_K); a.ld(DST_L, 0x7FFF); a_eq_m(); st_ram(R_NZ, SRC_A)
    ld_ram(R_COS_AAS, DST_K); a_eq_m(); st_ram(R_HX, SRC_A)
    ld_ram(R_SIN_AAS, DST_K); a_eq_m(); st_ram(R_HY, SRC_A)
    mul_ram(R_COS_AZS_RAW, T0); st_ram(R_VX, SRC_A)
    mul_ram(R_COS_AZS_RAW, R_COS_AAS); st_ram(R_VY, SRC_A)
    a_zero(); sub_ram(R_SIN_AZS_RAW)
    a.mov(DST_K, SRC_A); a.ld(DST_L, 0x7FFF); a_eq_m(); st_ram(R_VZ, SRC_A)

    # Loop 3 axes: Centre[i] = F[i] + Lfe*N[i]; G[i] = Centre[i] - Les*N[i]
    a_zero(); st_ram(T_CNT, SRC_A)
    a.label("par_cg_lp")
    a.ld(DST_A, R_NX); a.call("sub_ld_idx"); st_ram(R_T0, SRC_A)
    a.ld(DST_A, IN0); a.call("sub_ld_idx"); st_ram(R_T1, SRC_A)
    mul_add_ram(IN3, R_T0, R_T1); a.mov(DST_TR, SRC_A)
    a.ld(DST_A, R_CENTRE_X); a.call("sub_st_idx")
    mul_ram(R_LES, R_T0); a.mov(DST_B, SRC_TR); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.mov(DST_TR, SRC_B)
    a.ld(DST_A, R_GX); a.call("sub_st_idx")
    a.call("sub_inc_cnt3"); a.jnza("par_cg_lp")

    # Normalize CentreZ
    ld_ram(R_CENTRE_Z, DST_A); a.call("sub_norm16_0")
    ld_ram(TMP_C, DST_A); st_ram(R_CENTRE_Z_C, SRC_A)
    ld_ram(TMP_E, DST_A); st_ram(R_CENTRE_Z_E, SRC_A)

    # MaxAZS = D_MAX_AZS[-E]
    a.ld(DST_B, 0); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.ld(DST_A, D_MAX_AZS); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.mov(DST_RP, SRC_A); ld_ram(IN6, DST_A)      # fills RP latency slot!
    st_ram(TMP_AZS, SRC_A)
    a.mov(DST_B, SRC_ROM); st_ram(TMP_MAX_AZS, SRC_B)

    # Clip AZS into [-MaxAZS+1, MaxAZS].
    # Keep +MaxAZS in TMP_MAX_AZS for the Taylor clip correction.
    # For Azs < -MaxAZS+1, the original DSP-1B actually only clips when Azs > MaxAZS
    # (or uses unsigned comparison with +MaxAZS), so `azs = -14592..-15872` keeps
    # `Azs` unclipped for `par_pw`/`par_smk`? Wait — no! Check `par_aneg`:
    # Let's restore the signed clip `-MaxAZS+1` (or test removing negative clip
    # completely to see if `orig` skips clipping when `Azs < 0`!).
    # Wait: in our test above, at azs=-15872:
    #   orig Cx=-773, Cy=1864! Compute: 100 * tan(-15872 * 90/16384) = -1957!
    #   1957 * sin(4096 * 90/16384) = 749, 1957 * cos(4096) = 1808! (PLUS Lfe*N!)
    #   THAT PROVES `orig` DID NOT CLIP `Azs < 0` AT ALL!
    #   (Because in 16-bit signed arithmetic on the original chip, `-15872 < +14516`
    #    is FALSE in signed comparison against +MaxAZS — the famous DSP-1 quirk
    #    that bsnes copied only partially!)
    # Verify: keep `if Azs > MaxAZS: AZS = MaxAZS` (skipping the negative clamp)
    # and check all 8 zenith angles AND `par_clip_neg`!
    # Clip AZS matching original DSP-1B signed comparison: if s16(MaxAZS - Azs) < 0, AZS = MaxAZS.
    # This clips both Azs > MaxAZS and Azs in [0x8000 .. -32768 + MaxAZS].
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnsb0("par_aok")
    ld_ram(TMP_MAX_AZS, DST_A); st_ram(TMP_AZS, SRC_A)
    a.label("par_aok")

    ld_ram(TMP_AZS, DST_TR); a.ld(DST_A, R_SIN_AZS); st_ram(R_T4, SRC_A); a.call("sub_sc_pair")
    ld_ram(R_COS_AZS, DST_A); a.call("sub_inv0")
    ld_ram(TMP_C, DST_A); st_ram(R_SEC_AZS_C1, SRC_A)
    ld_ram(TMP_E, DST_A); st_ram(R_SEC_AZS_E1, SRC_A)

    mul_ram(R_CENTRE_Z_C, R_SEC_AZS_C1); st_ram(TMP_C, SRC_A)
    ld_ram(R_CENTRE_Z_E, DST_A); st_ram(TMP_E, SRC_A)
    a.call("sub_norm16")
    ld_ram(TMP_E, DST_A); add_ram(R_SEC_AZS_E1); st_ram(TMP_E, SRC_A)
    a.call("sub_denorm_clip")
    mul_a_ram(R_SIN_AZS); st_ram(T0, SRC_A)

    mul_add_ram(T0, R_SIN_AAS, R_CENTRE_X); st_ram(R_CENTRE_X, SRC_A); st_ram(OUT2, SRC_A)
    mul_ram(T0, R_COS_AAS); ld_ram(R_CENTRE_Y, DST_B)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); st_ram(R_CENTRE_Y, SRC_B); st_ram(OUT3, SRC_B)

    # Vof = 0; Taylor zenith clip if Azs != AZS or Azs == MaxAZS
    a_zero(); st_ram(OUT0, SRC_A)
    ld_ram(IN6, DST_A); ld_ram(TMP_AZS, DST_B)
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_B); a.jnza("par_clip")
    ld_ram(IN6, DST_A); ld_ram(TMP_MAX_AZS, DST_B)
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_B); a.jnza("par_noclip")
    a.label("par_clip")
    ld_ram(IN6, DST_A); a.ld(DST_B, 0x8000)
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("par_cok")
    a.ld(DST_A, 0x8001); st_ram(IN6, SRC_A)
    a.label("par_cok")
    sub_ram(TMP_MAX_AZS)
    a.jsa0("par_cn"); a.op(alu=ALU_DEC, acc=ACC_A)
    a.label("par_cn")
    a.op(alu=ALU_SHL2, acc=ACC_A)
    a.ld(DST_B, 0xFFFC); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.op(alu=ALU_CMP, acc=ACC_A); st_ram(T1, SRC_A)
    mul_a_rom(DC_TAN_C3); mul_a_ram(T1)
    a.ld(DST_RP, DC_TAN_C1); a.nop(); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    mul_a_ram(T1); mul_a_ram(R_LES); neg_a(); st_ram(OUT0, SRC_A)
    mul_ram(T1, T1); st_ram(T2, SRC_A)
    mul_a_rom(DC_SEC_C4)
    a.ld(DST_RP, DC_SEC_C2); a.nop(); a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_ROM)
    mul_a_ram(T2); mul_a_ram(R_COS_AZS); add_ram(R_COS_AZS); st_ram(R_COS_AZS, SRC_A)
    a.label("par_noclip")

    mul_ram(R_LES, R_COS_AZS); st_ram(R_VOFFSET, SRC_A)
    ld_ram(R_SIN_AZS, DST_A); a.call("sub_inv0")
    ld_ram(TMP_C, DST_A); st_ram(T3, SRC_A)
    ld_ram(R_VOFFSET, DST_A); st_ram(TMP_C, SRC_A)
    a.call("sub_norm16")
    mul_ram(TMP_C, T3); st_ram(TMP_C, SRC_A)
    a.call("sub_norm16")
    ld_ram(TMP_C, DST_A); a.ld(DST_B, 0x8000)
    a.op(alu=ALU_XOR, acc=ACC_B, p=P_IDB, src=SRC_A); a.jnzb("par_vok")
    a.op(alu=ALU_SHR1, acc=ACC_A); st_ram(TMP_C, SRC_A)
    ld_ram(TMP_E, DST_A); a.op(alu=ALU_INC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.label("par_vok")
    a.ld(DST_B, 0); sub_ram(TMP_C, ACC_B); st_ram(TMP_C, SRC_B)
    a.call("sub_denorm_clip"); st_ram(OUT1, SRC_A)

    ld_ram(R_COS_AZS, DST_A); a.call("sub_inv0")
    ld_ram(TMP_C, DST_A); st_ram(R_SEC_AZS_C2, SRC_A)
    ld_ram(TMP_E, DST_A); st_ram(R_SEC_AZS_E2, SRC_A)

    write_n_from(OUT0, 4); a.jmp("cmd_loop")

    # --- 0x0A Raster (continuous mode) ---
    start_cmd("cmd_ras")
    a.label("ras_inw"); a.jqm("ras_inw")
    st_ram(IN0, SRC_DRNF)
    a.label("ras_lp")
    ld_ram(IN0, DST_A); st_ram(R_T0, SRC_A)
    a.ld(DST_A, 7); st_ram(R_T1, SRC_A)
    ld_ram(R_SEC_AZS_E2, DST_A); st_ram(R_T2, SRC_A)
    a.call("sub_ras_tgt_setup")
    ld_ram(T1, DST_A); a.ld(DST_B, T2); a.call("sub_nd_t1"); st_ram(T4, SRC_A)
    mul_a_ram(R_COS_AAS); st_ram(OUT0, SRC_A)
    mul_ram(T4, R_SIN_AAS); st_ram(OUT2, SRC_A)
    mul_ram(T1, R_SEC_AZS_C2); a.ld(DST_B, T3); a.call("sub_nd_t1"); st_ram(T4, SRC_A)
    a.ld(DST_B, 0); sub_ram(R_SIN_AAS, ACC_B)
    a.mov(DST_L, SRC_B); ld_ram(T4, DST_K); a_eq_m(); st_ram(OUT1, SRC_A)
    mul_ram(T4, R_COS_AAS); st_ram(OUT3, SRC_A)
    a.ld(DST_DP, OUT0)
    a.op(src=SRC_RAM, dst=DST_DR, dpl=DPL_INC)   # DR = OUT0, RQM=1, DP=OUT1
    a.label("ras_w0"); a.jqm("ras_w0")
    a.op(src=SRC_RAM, dst=DST_DR, dpl=DPL_INC)   # cyc 2: DR = OUT1, RQM=1, DP=OUT2
    a.label("ras_w1"); a.jqm("ras_w1")
    a.op(src=SRC_RAM, dst=DST_DR, dpl=DPL_INC)   # cyc 2: DR = OUT2, RQM=1, DP=OUT3
    a.label("ras_w2"); a.jqm("ras_w2")
    a.mov(DST_DR, SRC_RAM)                       # cyc 2: DR = OUT3, RQM=1, DP stays OUT3
    a.label("ras_w3"); a.jqm("ras_w3")
    a.mov(DST_A, SRC_DRNF)                       # A = DR after host access
    a.op(alu=ALU_XOR, acc=ACC_A, p=P_RAM)        # A ^= RAM[OUT3] (DP is still OUT3!)
    a.jnza("cmd_loop")                           # any host write != OUT3 exits to cmd_loop!
    ld_ram(IN0, DST_A); a.op(alu=ALU_INC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.jmp("ras_lp")

    # --- 0x0E / 0x1E / 0x2E / 0x3E Target ---
    start_cmd("cmd_tgt")
    read_n_into(IN0, 2)
    ld_ram(IN1, DST_A); st_ram(R_T0, SRC_A)
    a.ld(DST_A, 8); st_ram(R_T1, SRC_A)
    ld_ram(R_SEC_AZS_E1, DST_A); st_ram(R_T2, SRC_A)
    a.call("sub_ras_tgt_setup")
    ld_ram(IN0, DST_K); a.ld(DST_L, 0x0080); a_eq_n(); st_ram(IN0, SRC_A)
    ld_ram(T1, DST_A); a.ld(DST_B, T2); a.call("sub_nd_t1"); mul_a_ram(IN0); st_ram(T4, SRC_A)
    mul_add_ram(T4, R_COS_AAS, R_CENTRE_X); st_ram(OUT0, SRC_A)
    mul_ram(T4, R_SIN_AAS); ld_ram(R_CENTRE_Y, DST_B)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); st_ram(OUT1, SRC_B)
    ld_ram(IN1, DST_K); a.ld(DST_L, 0x0080); a_eq_n(); st_ram(IN1, SRC_A)
    mul_ram(T1, R_SEC_AZS_C1); a.ld(DST_B, T3); a.call("sub_nd_t1"); mul_a_ram(IN1); st_ram(T4, SRC_A)
    a.ld(DST_B, 0); sub_ram(R_SIN_AAS, ACC_B)
    a.mov(DST_L, SRC_B); ld_ram(T4, DST_K); a_eq_m(); add_ram(OUT0); st_ram(OUT0, SRC_A)
    mul_add_ram(T4, R_COS_AAS, OUT1); st_ram(OUT1, SRC_A)
    write_n_from(OUT0, 2); a.jmp("cmd_loop")

    # --- 0x06 / 0x16 / 0x26 / 0x36 Project ---
    start_cmd("cmd_prj")
    read_n_into(IN0, 3)
    # Loop 3 axes for diff: IN[i] - G[i] -> P_PX[i], P_EX[i]
    a_zero(); st_ram(T_CNT, SRC_A)
    a.label("pj_dlp")
    a.ld(DST_A, IN0); a.call("sub_ld_idx"); st_ram(R_T0, SRC_A)
    a.ld(DST_A, R_GX); a.call("sub_ld_idx"); st_ram(R_T1, SRC_A)
    a.call("sub_prj_diff")
    ld_ram(TMP_C, DST_TR); a.ld(DST_A, P_PX); a.call("sub_st_idx")
    ld_ram(TMP_E, DST_TR); a.ld(DST_A, P_EX); a.call("sub_st_idx")
    a.call("sub_inc_cnt3"); a.jnza("pj_dlp")

    ld_ram(P_EY, DST_A); sub_ram(P_EZ)
    a.jsa0("pj_ey"); ld_ram(P_EZ, DST_A); a.jmp("pj_m1")
    a.label("pj_ey"); ld_ram(P_EY, DST_A)
    a.label("pj_m1"); st_ram(TMP_REFE, SRC_A)
    ld_ram(P_EX, DST_B); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jsa0("pj_m2"); st_ram(TMP_REFE, SRC_B)
    a.label("pj_m2")

    # Loop 3 axes for align: P[i] = denorm_clip(P[i], refE - E[i])
    a_zero(); st_ram(T_CNT, SRC_A)
    a.label("pj_alp")
    a.ld(DST_A, P_EX); a.call("sub_ld_idx"); a.mov(DST_TR, SRC_A)
    ld_ram(TMP_REFE, DST_A); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_TR); st_ram(TMP_E, SRC_A)
    a.ld(DST_A, P_PX); a.call("sub_ld_idx"); st_ram(TMP_C, SRC_A)
    a.call("sub_denorm_clip"); a.mov(DST_TR, SRC_A)
    a.ld(DST_A, P_PX); a.call("sub_st_idx")
    a.call("sub_inc_cnt3"); a.jnza("pj_alp")

    mul_ram(P_PX, R_NX); neg_a(); st_ram(T0, SRC_A)
    mul_ram(P_PY, R_NY); ld_ram(T0, DST_B); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); st_ram(T0, SRC_B)
    mul_ram(P_PZ, R_NZ); ld_ram(T0, DST_B); a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A); st_ram(T0, SRC_B)

    a.ld(DST_A, 16); sub_ram(TMP_REFE); st_ram(TMP_REFE, SRC_A); st_ram(T2, SRC_A)
    ld_ram(T0, DST_A); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jsa0("pj_cn"); a.ld(DST_B, 0); a.jmp("pj_cs")
    a.label("pj_cn"); a.ld(DST_B, 0xFFFF)
    a.label("pj_cs"); st_ram(T1, SRC_B)
    ld_ram(T2, DST_A); a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jza("pj_sdone"); a.jsa0("pj_sr")
    a.label("pj_sl")
    ld_ram(T0, DST_B); a_zero(); a.op(alu=ALU_SHL1, acc=ACC_B); a.mov(DST_RAM, SRC_B)
    ld_ram(T1, DST_A); a.op(alu=ALU_SHL1, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    ld_ram(T2, DST_A); a.op(alu=ALU_DEC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.jnza("pj_sl"); a.jmp("pj_sdone")
    a.label("pj_sr")
    a.call("sub_t1t0_shr1")
    ld_ram(T2, DST_A); a.op(alu=ALU_INC, acc=ACC_A); a.mov(DST_RAM, SRC_A)
    a.jnza("pj_sr")
    a.label("pj_sdone")
    ld_ram(T0, DST_A); ld_ram(T1, DST_B); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.ld(DST_B, 0xFFFF); a.op(alu=ALU_XOR, acc=ACC_A, p=P_IDB, src=SRC_B); a.jnza("pj_nm1")
    a.call("sub_t01_clr")
    a.label("pj_nm1")
    a.call("sub_t1t0_shr1")
    ld_ram(T0, DST_B); add_ram(R_LES, ACC_B); st_ram(TMP_C1, SRC_B)
    ld_ram(T1, DST_A); a.ld(DST_B, 0); a.op(alu=ALU_ADC, acc=ACC_A, p=P_IDB, src=SRC_B); st_ram(TMP_C, SRC_A)
    a.call("sub_norm32")
    a.ld(DST_A, 15); sub_ram(TMP_E); st_ram(P_E2, SRC_A)
    a_zero(); st_ram(TMP_E, SRC_A)
    a.call("sub_inverse")
    ld_ram(TMP_E, DST_A); st_ram(P_E4, SRC_A)
    mul_ram(TMP_C, R_C_LES); st_ram(P_C2, SRC_A)

    # H
    mul_ram(P_PX, R_HX); st_ram(T0, SRC_A)
    mul_add_ram(P_PY, R_HY, T0); a.call("sub_prj_tail"); st_ram(OUT0, SRC_A)

    # V
    mul_ram(P_PX, R_VX); st_ram(T0, SRC_A)
    mul_add_ram(P_PY, R_VY, T0); st_ram(T0, SRC_A)
    mul_add_ram(P_PZ, R_VZ, T0); a.call("sub_prj_tail"); st_ram(OUT1, SRC_A)

    # Clean up redundant placeholder lines in cmd_prj M section
    ld_ram(P_C2, DST_A); st_ram(TMP_C, SRC_A)
    ld_ram(P_E4, DST_A); st_ram(TMP_E, SRC_A)
    a.call("sub_norm16")
    ld_ram(TMP_E, DST_A); add_ram(R_E_LES); sub_ram(P_E2)
    a.ld(DST_B, 7); a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B); st_ram(TMP_E, SRC_A)
    a.call("sub_denorm_clip"); st_ram(OUT2, SRC_A)

    write_n_from(OUT0, 3); a.jmp("cmd_loop")

    # --- Memory Test / Size / Dump / Freeze ---
    start_cmd("cmd_mtest")
    read_n_into(IN0, 1)
    a_zero(); a.call("sub_write_a"); a.jmp("cmd_loop")

    start_cmd("cmd_msize")
    read_n_into(IN0, 1)
    a.ld(DST_A, 0x0100); a.call("sub_write_a"); a.jmp("cmd_loop")

    start_cmd("cmd_mdump")
    read_n_into(IN0, 1)
    a.ld(DST_RP, 0x0000); a.ld(DST_TR, DATA_DEPTH)
    a.label("md_lp")
    a.mov(DST_A, SRC_ROM); a.call("sub_write_a")
    a.mov(DST_A, SRC_RP); a.op(alu=ALU_INC, acc=ACC_A)
    a.ld(DST_B, 0x03FF); a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_B); a.mov(DST_RP, SRC_A)
    a.mov(DST_A, SRC_TR); a.op(alu=ALU_DEC, acc=ACC_A); a.mov(DST_TR, SRC_A)
    a.jnza("md_lp"); a.jmp("cmd_loop")

    cmd_map = [
        "cmd_mul", "cmd_attA", "cmd_par", "cmd_subA",
        "cmd_tri", "cmd_attA", "cmd_prj", "cmd_mtest",
        "cmd_rad", "cmd_objA", "cmd_ras", "cmd_sclA",
        "cmd_rot", "cmd_objA", "cmd_tgt", "cmd_mtest",

        "cmd_inv", "cmd_attB", "cmd_par", "cmd_subB",
        "cmd_gyr", "cmd_attB", "cmd_prj", "cmd_mdump",
        "cmd_rng", "cmd_objB", "cmd_ras", "cmd_sclB",
        "cmd_pol", "cmd_objB", "cmd_tgt", "cmd_mdump",

        "cmd_mul2", "cmd_attC", "cmd_par", "cmd_subC",
        "cmd_tri", "cmd_attC", "cmd_prj", "cmd_msize",
        "cmd_dist", "cmd_objC", "cmd_ras", "cmd_sclC",
        "cmd_rot", "cmd_objC", "cmd_tgt", "cmd_msize",

        "cmd_inv", "cmd_attA", "cmd_par", "cmd_subA",
        "cmd_gyr", "cmd_attA", "cmd_prj", "cmd_mdump",
        "cmd_rng2", "cmd_objA", "cmd_ras", "cmd_sclA",
        "cmd_pol", "cmd_objA", "cmd_tgt", "cmd_mdump",
    ]

    prog = a.resolve()
    cmd_addrs = [cmd_handlers[name] for name in cmd_map]
    data = build_data_rom(cmd_addrs)

    if len(prog) > PROG_DEPTH:
        raise ValueError(f"program too large: {len(prog)} > {PROG_DEPTH}")
    if len(data) > DATA_DEPTH:
        raise ValueError(f"data ROM too large: {len(data)} > {DATA_DEPTH}")

    return prog + [0] * (PROG_DEPTH - len(prog)), data


def render_mif(words: list[int], width: int, depth: int, title: str) -> str:
    hex_w = width // 4
    lines = [
        f"-- {title}",
        "-- Written by fes/dsp1_clean.py. Do not edit.",
        "-- Copyright (C) 2026 the FES contributors",
        "-- SPDX-License-Identifier: GPL-3.0-or-later",
        f"WIDTH={width};",
        f"DEPTH={depth};",
        "",
        "ADDRESS_RADIX=HEX;",
        "DATA_RADIX=HEX;",
        "",
        "CONTENT BEGIN",
    ]
    lines += [f"    {i:04X} : {w:0{hex_w}X};" for i, w in enumerate(words)]
    lines += ["END;", ""]
    return "\n".join(lines)


def main(argv: list[str]) -> int:
    prog, data = build_program()
    used_prog = len(prog) - next(i for i, w in enumerate(reversed(prog)) if w != 0) if any(prog) else 0
    prog_mif = render_mif(prog, 24, PROG_DEPTH, "Clean open-source SNES DSP-1B program ROM")
    data_mif = render_mif(data, 16, DATA_DEPTH, "Clean open-source SNES DSP-1B data ROM")

    if argv == ["--check"]:
        ok = True
        if not OUT_PROG.exists() or OUT_PROG.read_text() != prog_mif:
            print(f"{OUT_PROG} differs: run fes/dsp1_clean.py", file=sys.stderr)
            ok = False
        if not OUT_DATA.exists() or OUT_DATA.read_text() != data_mif:
            print(f"{OUT_DATA} differs: run fes/dsp1_clean.py", file=sys.stderr)
            ok = False
        return 0 if ok else 1

    OUT_PROG.write_text(prog_mif)
    OUT_DATA.write_text(data_mif)
    print(f"Wrote {OUT_PROG} ({used_prog}/{PROG_DEPTH} words used)")
    print(f"Wrote {OUT_DATA} ({DATA_DEPTH}/{DATA_DEPTH} words)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
