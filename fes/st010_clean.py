#!/usr/bin/env python3
# Copyright (C) 2026 the FES contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate the clean open-source SNES ST010 program and data ROMs.

This module produces:
  - rtl/chip/DSP/st010_clean_p.mif  (2048 x 24-bit NEC uPD96050 program ROM)
  - rtl/chip/DSP/st010_clean_d.mif  (2048 x 16-bit NEC uPD96050 data ROM)

All Data ROM entries are computed analytically in Python:
  - 0x000..0x0FF: SIN[k]   = round(32767 * sin(2*pi*k/256))
  - 0x100..0x1FF: (reserved)
  - 0x200..0x2AF: RSCALE[k]= int(7820 / (k + 8.72)) for k=0..175 (Mode 7)
  - 0x300..0x4FF: ATAN2D[(xx-16)*32 + yy] = round(atan(yy/xx) * 128/pi)
                  for xx in 16..31, yy in 0..31 (with yy=0 clamped to 1 at use)

Implemented ST010 commands (triggered by writing 0x8000|cmd to shared RAM
byte offset 0x0020..0x0021; cleared to 0x0000 upon completion):
  - 0x01: Atan2 angle ((0x00, 0x02) -> 0x10; 8-bit quantized << 8)
  - 0x02: Sort driver placements (count@0x24, desc unsigned keys@0x40, vals@0x80)
  - 0x03: 2D coordinate scale ((0x00, 0x02, 0x04) -> 0x10..0x13, 0x14..0x17)
  - 0x04: 2D hypot (alpha-max + beta-min: 0x7AF0, 0x32EC)
  - 0x05: Simulated driver coordinate calculation (AI waypoint/steer/move)
  - 0x06: Signed 16x16 multiply ((0x00, 0x02) -> 0x10, 0x12 = 2*a*b)
  - 0x07: Raster data calculation (ang@0x00 >> 8 -> 4x176 arrays @0x0F0..0x66F)
  - 0x08: 2D coordinate rotation ((0x00, 0x02, 0x04>>8) -> 0x10, 0x12)

Clean-room provenance and licences:
  - NEC uPD96050 instruction encoding: derived from rtl/chip/DSP/DSPn.vhd
    (VER="100") in this repository (GPL-3.0-or-later).
  - Command interface ($68:0020 trigger/busy flag) and command functions:
    derived solely from public documentation (superfamicom.org ST-0010 wiki)
    and black-box GHDL shared-RAM probing (logging only external RAM I/O
    and cycle counts).
  - No original ST010 ROM dump, listing, or non-GPL emulator code was read,
    disassembled, or copied when writing this program.

Run without arguments to write both .mif files, or with --check to verify
that the checked-in .mif files match this generator.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_PROG = ROOT / "rtl/chip/DSP/st010_clean_p.mif"
OUT_DATA = ROOT / "rtl/chip/DSP/st010_clean_d.mif"

PROG_DEPTH = 2048
DATA_DEPTH = 2048

# ---------------------------------------------------------------------------
# NEC uPD96050 instruction encoding (matching rtl/chip/DSP/DSPn.vhd, VER="100")
# ---------------------------------------------------------------------------
P_RAM, P_IDB, P_M, P_N = 0, 1, 2, 3

ALU_NOP  = 0x0
ALU_OR   = 0x1
ALU_AND  = 0x2
ALU_XOR  = 0x3
ALU_SUB  = 0x4
ALU_ADD  = 0x5
ALU_SBB  = 0x6
ALU_ADC  = 0x7
ALU_DEC  = 0x8
ALU_INC  = 0x9
ALU_CMP  = 0xA
ALU_SHR1 = 0xB
ALU_SHL1 = 0xC
ALU_SHL2 = 0xD
ALU_SHL4 = 0xE
ALU_XCHG = 0xF

ACC_A, ACC_B = 0, 1
DPL_NOP, DPL_INC, DPL_DEC, DPL_CLR = 0, 1, 2, 3

SRC_TRB, SRC_A, SRC_B, SRC_TR = 0, 1, 2, 3
SRC_DP, SRC_RP, SRC_ROM, SRC_SGN = 4, 5, 6, 7
SRC_DR, SRC_DRNF, SRC_SR, SRC_SIM = 8, 9, 10, 11
SRC_SI, SRC_K, SRC_L, SRC_RAM = 12, 13, 14, 15

DST_NON, DST_A, DST_B, DST_TR = 0, 1, 2, 3
DST_DP, DST_RP, DST_DR, DST_SR = 4, 5, 6, 7
DST_SOL, DST_SOM, DST_K, DST_KLR = 8, 9, 10, 11
DST_KLM, DST_L, DST_TRB, DST_RAM = 12, 13, 14, 15

COND_CA, COND_CB = 0, 1
COND_ZA, COND_ZB = 2, 3
COND_OV0A, COND_OV0B = 4, 5
COND_OV1A, COND_OV1B = 6, 7
COND_SA0, COND_SB0 = 8, 9
COND_SA1, COND_SB1 = 10, 11
COND_DPL = 12
COND_RQM = 15

# ---------------------------------------------------------------------------
# Shared RAM word addresses (byte_addr // 2; ST010 VER="100" has 2048 words)
# ---------------------------------------------------------------------------
W_CMD   = 0x0010  # byte 0x0020..0x0021
W_CNT   = 0x0012  # byte 0x0024..0x0025 (cmd 0x02 sort count)
W_KEYS  = 0x0020  # byte 0x0040.. (cmd 0x02 sort keys)
W_VALS  = 0x0040  # byte 0x0080.. (cmd 0x02 sort payloads)

# cmd 0x05 struct (bytes 0x00C0..0x00E0)
W_C0    = 0x0060  # target X
W_C2    = 0x0061  # target Y
W_C4    = 0x0062  # car X
W_C6    = 0x0063  # car X hi (unused)
W_C8    = 0x0064  # car Y frac
W_CA    = 0x0065  # car Y int (mod 0x2000)
W_CC    = 0x0066  # heading angle
W_CE    = 0x0067  # angle diff output
W_D0    = 0x0068  # dx output (C0 - C4)
W_D2    = 0x0069  # dy output (C2 - CA)
W_D4    = 0x006A  # speed
W_D6    = 0x006B  # accel
W_D8    = 0x006C  # max speed
W_DA    = 0x006D  # waypoint counter / cleared on arrive
W_DC    = 0x006E  # status flags (bit 3 set on arrive)
W_DE    = 0x006F  # next waypoint X
W_E0    = 0x0070  # next waypoint Y

# cmd 0x07 4x176-word output arrays (bytes 0x00F0..0x066F)
W_R_A1  = 0x0078  # +cos * scale (byte 0x00F0)
W_R_A2  = 0x0128  # +sin * scale (byte 0x0250)
W_R_A3  = 0x01D8  # -sin * scale (byte 0x03B0)
W_R_A4  = 0x0288  # +cos * scale (byte 0x0510)

# Scratch RAM at top of 2048-word shared RAM (byte 0x0FC0..0x0FFE)
R_T0    = 0x07E0
R_T1    = 0x07E1
R_T2    = 0x07E2
R_T3    = 0x07E3
R_T4    = 0x07E4
R_T5    = 0x07E5
R_T6    = 0x07E6
R_T7    = 0x07E7
R_COS   = 0x07E8
R_SIN   = 0x07E9
R_NSIN  = 0x07EA
R_CNT   = 0x07EB
R_I     = 0x07EC
R_J     = 0x07ED
R_NUM   = 0x07EE
R_DEN   = 0x07EF
R_QUOT  = 0x07F0
R_SX    = 0x07F1
R_SY    = 0x07F2
R_ANG   = 0x07F3
R_DIFF  = 0x07F4
R_SPD   = 0x07F5

# Data ROM layout (2048 words)
D_SIN    = 0x000  # 256 words: round(32767 * sin(2*pi*k/256))
D_RSCALE = 0x200  # 176 words: int(7820 / (k + 8.72))
D_ATAN2D = 0x300  # 512 words: round(atan(yy/xx)*128/pi), xx=16..31, yy=0..31

# Exact ST010 0x04 alpha-max + beta-min constants
HYPOT_ALPHA = 0x7AF0  # 31472
HYPOT_BETA  = 0x32EC  # 13036

# ST010 0x05 steering step and braking threshold (from black-box probing)
TURN_STEP   = 0x0280
BRAKE_DIFF  = 0x1000


class Asm:
    def __init__(self) -> None:
        self.ins: list[tuple] = []
        self.labels: dict[str, int] = {}

    def label(self, name: str) -> None:
        if name in self.labels:
            raise ValueError(f"duplicate label: {name}")
        self.labels[name] = len(self.ins)

    def op(self, p=P_RAM, alu=ALU_NOP, acc=ACC_A, dpl=DPL_NOP, dph=0, rp_dec=0,
           src=SRC_TRB, dst=DST_NON, ret=False) -> None:
        kind = 1 if ret else 0
        w = ((kind << 22) | (p << 20) | (alu << 16) | (acc << 15)
             | (dpl << 13) | (dph << 9) | (rp_dec << 8) | (src << 4) | dst)
        self.ins.append(("W", w))

    def ret(self) -> None:
        self.op(ret=True)

    def ld(self, dst: int, imm: int) -> None:
        w = (3 << 22) | ((imm & 0xFFFF) << 6) | dst
        self.ins.append(("W", w))

    def jp(self, target: str) -> None:
        self.ins.append(("J", 0x100, target))

    def call(self, target: str) -> None:
        self.ins.append(("J", 0x140, target))

    def jcond(self, cond: int, eq_one: int, target: str, dpl_neq: int = 0) -> None:
        brch = (0b010 << 6) | (cond << 2) | (eq_one << 1) | dpl_neq
        self.ins.append(("J", brch, target))

    def finalize(self) -> list[int]:
        out: list[int] = []
        for item in self.ins:
            if item[0] == "W":
                out.append(item[1])
            else:
                _, brch, target = item
                na = self.labels[target]
                out.append((2 << 22) | (brch << 13) | (na << 2))
        if len(out) > PROG_DEPTH:
            raise ValueError(f"program too large: {len(out)} > {PROG_DEPTH}")
        return out + [0] * (PROG_DEPTH - len(out))


def build_data() -> list[int]:
    tbl = [0] * DATA_DEPTH
    # 256-entry sine table scaled to 32767
    for k in range(256):
        v = int(round(32767.0 * math.sin(2.0 * math.pi * k / 256.0)))
        tbl[D_SIN + k] = v & 0xFFFF
    # 176-entry Mode 7 perspective scale curve: int(7820 / (k + 8.72))
    for k in range(176):
        v = int(7820.0 / (k + 8.72))
        tbl[D_RSCALE + k] = v & 0xFFFF
    # 16x32 octant atan2 table for normalized (xx in 16..31, yy in 0..31)
    for xx in range(16, 32):
        for yy in range(32):
            v = 32 if yy >= xx else int(round(math.atan(yy / xx) * 128.0 / math.pi))
            tbl[D_ATAN2D + ((xx - 16) << 5) + yy] = v & 0xFFFF
    return tbl


def build_program() -> list[int]:
    a = Asm()

    def load_a(addr: int) -> None:
        a.ld(DST_DP, addr)
        a.op(src=SRC_RAM, dst=DST_A)

    def load_b(addr: int) -> None:
        a.ld(DST_DP, addr)
        a.op(src=SRC_RAM, dst=DST_B)

    def store_a(addr: int) -> None:
        a.ld(DST_DP, addr)
        a.op(src=SRC_A, dst=DST_RAM)

    def store_b(addr: int) -> None:
        a.ld(DST_DP, addr)
        a.op(src=SRC_B, dst=DST_RAM)

    def mask_a(imm: int) -> None:
        a.ld(DST_TRB, imm)
        a.op(alu=ALU_AND, acc=ACC_A, p=P_IDB, src=SRC_TRB)

    def mask_b(imm: int) -> None:
        a.ld(DST_TRB, imm)
        a.op(alu=ALU_AND, acc=ACC_B, p=P_IDB, src=SRC_TRB)

    def shr_a(n: int) -> None:
        for _ in range(n):
            a.op(alu=ALU_SHR1, acc=ACC_A)

    def shl_a(n: int) -> None:
        for _ in range(n):
            clear_cb()
            a.op(alu=ALU_SHL1, acc=ACC_A)

    def clear_cb() -> None:
        a.ld(DST_B, 0)
        a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_B)

    # =========================================================================
    # Reset entry (PC = 0): set RQM=1, DRC=0 (16-bit mode), poll W_CMD bit 15
    # =========================================================================
    a.label("reset")
    a.ld(DST_SR, 0x0000)
    a.ld(DST_DR, 0x0000)

    a.label("cmd_wait")
    load_a(W_CMD)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "cmd_wait")  # wait until bit 15 (0x8000) is set

    mask_a(0x00FF)
    for opcode, target in [
        (0x01, "cmd_01"),
        (0x02, "cmd_02"),
        (0x03, "cmd_03"),
        (0x04, "cmd_04"),
        (0x05, "cmd_05"),
        (0x06, "cmd_06"),
        (0x07, "cmd_07"),
        (0x08, "cmd_08"),
    ]:
        a.ld(DST_B, opcode)
        a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
        a.jcond(COND_ZB, 1, target)
    a.jp("cmd_done")

    a.label("cmd_done")
    a.ld(DST_A, 0)
    store_a(W_CMD)
    a.jp("cmd_wait")

    # =========================================================================
    # Shared helper: sub_sincos
    # Input: A = 8-bit angle (0..255). Outputs R_SIN, R_COS, R_NSIN.
    # =========================================================================
    a.label("sub_sincos")
    mask_a(0x00FF)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_B)
    store_b(R_SIN)
    a.ld(DST_B, 0)
    a.ld(DST_DP, R_SIN)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_RAM)
    store_b(R_NSIN)
    a.ld(DST_B, 64)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    mask_a(0x00FF)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_B)
    store_b(R_COS)
    a.ret()

    # =========================================================================
    # Shared helper: sub_mul_asr15
    # Inputs: A = s16 x, B = s16 y. Output: A = (x * y) >> 15 (exact M reg).
    # Note: for 0x8000 * 0x8000 -> 0x4000 (hardware M quirk = 0x8000 -> handled).
    # =========================================================================
    a.label("sub_rotate")
    # Inputs: R_T0 = x, R_T1 = y, A = angle16 (uses top 8 bits ang>>8)
    # Outputs: R_T2 = m(x,cos) + m(y,sin), R_T3 = m(y,cos) - m(x,sin)
    # (Matches ST010 black-box rounding bit-for-bit.)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    a.call("sub_sincos")
    # rx = m(x, cos) + m(y, sin)
    load_a(R_T0)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_COS)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(R_T4)

    load_a(R_T1)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_SIN)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    a.ld(DST_DP, R_T4)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    store_a(R_T2)

    # ry = m(y, cos) - m(x, sin)
    load_a(R_T1)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_COS)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(R_T4)

    load_a(R_T0)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_SIN)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)
    load_a(R_T4)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(R_T3)
    a.ret()

    # =========================================================================
    # Shared helper: sub_atan2
    # Inputs: R_T0 = s16 x, R_T1 = s16 y.
    # Output: A = 8-bit quantized angle << 8 (0xC000=(+x,0), 0x8000=(0,+y),
    #             0x4000=(-x,0), 0x0000=(0,-y), (0,0)->0x8000).
    # =========================================================================
    a.label("sub_atan2")
    # Record signs and compute ax = |x|, ay = |y| (clamp -32768 -> 32767)
    a.ld(DST_A, 0)
    store_a(R_SX)
    store_a(R_SY)

    load_a(R_T0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "at_x_pos")
    a.ld(DST_B, 1)
    store_b(R_SX)
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 0, "at_x_ok")
    a.ld(DST_B, 0x7FFF)
    a.label("at_x_ok")
    a.op(src=SRC_B, dst=DST_A)
    a.label("at_x_pos")
    store_a(R_T2)  # ax

    load_a(R_T1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "at_y_pos")
    a.ld(DST_B, 1)
    store_b(R_SY)
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_SB0, 0, "at_y_ok")
    a.ld(DST_B, 0x7FFF)
    a.label("at_y_ok")
    a.op(src=SRC_B, dst=DST_A)
    a.label("at_y_pos")
    store_a(R_T3)  # ay

    # If ax == 0 and ay == 0 -> 0x8000
    load_b(R_T2)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZA, 0, "at_nz")
    a.ld(DST_A, 0x8000)
    a.ret()

    a.label("at_nz")
    # Compare ax vs ay: set R_T4 = 1 if ax >= ay else 0
    load_a(R_T2)
    load_b(R_T3)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 1, "at_y_dom")
    # ax >= ay: num = ay, den = ax
    a.ld(DST_A, 1)
    store_a(R_T4)
    load_a(R_T3)
    store_a(R_NUM)
    load_a(R_T2)
    store_a(R_DEN)
    a.jp("at_div")

    a.label("at_y_dom")
    a.ld(DST_A, 0)
    store_a(R_T4)
    load_a(R_T2)
    store_a(R_NUM)
    load_a(R_T3)
    store_a(R_DEN)

    a.label("at_div")
    # Match ST010 octant atan2 normalization:
    #   if num == 0 -> a = 0
    #   elif num == den -> a = 32
    #   else normalize (den, num) so den in [16, 31], clamp num=0->1,
    #        and lookup D_ATAN2D[(den-16)*32 + num]
    load_a(R_NUM)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_num_nz")
    a.ld(DST_A, 0)
    store_a(R_T5)
    a.jp("at_oct_comb")

    a.label("at_num_nz")
    load_a(R_NUM)
    load_b(R_DEN)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_ZA, 0, "at_norm_hi")
    a.ld(DST_A, 32)
    store_a(R_T5)
    a.jp("at_oct_comb")

    a.label("at_norm_hi")
    load_a(R_DEN)
    a.ld(DST_B, 32)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 1, "at_norm_lo")
    load_a(R_DEN)
    shr_a(1)
    store_a(R_DEN)
    load_a(R_NUM)
    shr_a(1)
    store_a(R_NUM)
    a.jp("at_norm_hi")

    a.label("at_norm_lo")
    load_a(R_DEN)
    a.ld(DST_B, 16)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 0, "at_norm_done")
    load_a(R_DEN)
    shl_a(1)
    store_a(R_DEN)
    load_a(R_NUM)
    shl_a(1)
    store_a(R_NUM)
    a.jp("at_norm_lo")

    a.label("at_norm_done")
    load_a(R_NUM)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_norm_num_ok")
    a.ld(DST_A, 1)
    store_a(R_NUM)
    a.label("at_norm_num_ok")
    # index = D_ATAN2D + ((R_DEN - 16) << 5) + R_NUM
    load_a(R_DEN)
    a.ld(DST_B, 16)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    shl_a(5)
    a.ld(DST_DP, R_NUM)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.ld(DST_TRB, D_ATAN2D)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_A)
    store_a(R_T5)

    a.label("at_oct_comb")

    # Combine octant (R_T4), sign_x (R_SX), sign_y (R_SY) into 8-bit angle
    load_a(R_T4)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "at_oct_y")

    # ax >= ay
    load_a(R_SX)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_xn")
    # x >= 0
    load_a(R_SY)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_xpyn")
    a.ld(DST_A, 0xC0)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jp("at_done")
    a.label("at_xpyn")
    a.ld(DST_A, 0xC0)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.jp("at_done")

    a.label("at_xn")
    load_a(R_SY)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_xnyn")
    a.ld(DST_A, 0x40)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.jp("at_done")
    a.label("at_xnyn")
    a.ld(DST_A, 0x40)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jp("at_done")

    a.label("at_oct_y")
    # ay > ax
    load_a(R_SY)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_yneg")
    # y >= 0
    load_a(R_SX)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_yp_xn")
    a.ld(DST_A, 0x80)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.jp("at_done")
    a.label("at_yp_xn")
    a.ld(DST_A, 0x80)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jp("at_done")

    a.label("at_yneg")
    load_a(R_SX)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 0, "at_yn_xn")
    a.ld(DST_A, 0x00)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    a.jp("at_done")
    a.label("at_yn_xn")
    a.ld(DST_A, 0x00)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)

    a.label("at_done")
    mask_a(0x00FF)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    a.ret()

    # =========================================================================
    # 0x01: Atan2 angle ((0x00, 0x02) -> 0x10)
    # =========================================================================
    a.label("cmd_01")
    load_a(0x0000)
    store_a(R_T0)
    load_a(0x0001)
    store_a(R_T1)
    a.call("sub_atan2")
    store_a(0x0008)  # byte 0x0010
    a.jp("cmd_done")

    # =========================================================================
    # 0x06: Signed 16x16 Multiply ((0x00, 0x02) -> 0x10=N, 0x12=M)
    # =========================================================================
    a.label("cmd_06")
    load_a(0x0000)
    a.op(src=SRC_A, dst=DST_K)
    load_b(0x0001)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_TRB, 0x8000)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.jcond(COND_ZA, 0, "c06_ok")
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.jcond(COND_ZB, 0, "c06_ok")
    a.ld(DST_A, 0)
    store_a(0x0008)
    store_a(0x0009)
    a.jp("cmd_done")
    a.label("c06_ok")
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(0x0008)  # byte 0x0010
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(0x0009)  # byte 0x0012
    a.jp("cmd_done")

    # =========================================================================
    # 0x03: 2D Coordinate Scale ((0x00, 0x02, 0x04) -> 0x10..0x13, 0x14..0x17)
    # =========================================================================
    a.label("cmd_03")
    load_b(0x0002)  # scale (byte 0x0004)
    a.op(src=SRC_B, dst=DST_L)
    load_a(0x0000)
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(0x0008)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(0x0009)

    load_a(0x0001)
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(0x000A)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(0x000B)
    a.jp("cmd_done")

    # =========================================================================
    # 0x04: 2D Hypot (alpha-max + beta-min: 0x7AF0, 0x32EC with rounding)
    # =========================================================================
    a.label("cmd_04")
    load_a(0x0000)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c04_xp")
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.op(src=SRC_B, dst=DST_A)
    a.label("c04_xp")
    store_a(R_T0)

    load_a(0x0001)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c04_yp")
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.op(src=SRC_B, dst=DST_A)
    a.label("c04_yp")
    store_a(R_T1)

    # Order: R_T2 = max(|x|,|y|), R_T3 = min(|x|,|y|)
    load_a(R_T0)
    load_b(R_T1)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 1, "c04_swap")
    load_a(R_T0)
    store_a(R_T2)
    store_b(R_T3)
    a.jp("c04_calc")
    a.label("c04_swap")
    load_a(R_T0)
    store_b(R_T2)
    store_a(R_T3)

    a.label("c04_calc")
    # Compute ((hi * 0x7AF0 + lo * 0x32EC) + 0x4000) >> 15 using M/N (which are 2*prod)
    # Note: N = (2*prod) & 0xFFFF, M = (2*prod) >> 16; adding 0x8000 to N gives +0x4000 before >>15!
    # Handle 0x8000 (+32768) explicitly because K is signed 16-bit.
    load_a(R_T2)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c04_hi_mul")
    a.ld(DST_A, 0)
    store_a(R_T4)
    a.ld(DST_A, HYPOT_ALPHA)
    store_a(R_T5)
    a.jp("c04_lo")
    a.label("c04_hi_mul")
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_L, HYPOT_ALPHA)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(R_T4)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(R_T5)

    a.label("c04_lo")
    load_a(R_T3)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c04_lo_mul")
    a.ld(DST_A, 0)
    a.ld(DST_B, HYPOT_BETA)
    a.jp("c04_sum")
    a.label("c04_lo_mul")
    a.op(src=SRC_A, dst=DST_K)
    a.ld(DST_L, HYPOT_BETA)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    a.ld(DST_B, 0)
    a.op(alu=ALU_OR, acc=ACC_B, p=P_M)
    a.label("c04_sum")
    a.ld(DST_DP, R_T4)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_RAM)
    a.ld(DST_DP, R_T5)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_RAM)
    # Add rounding bias 0x8000 to low word A -> carry into high word B!
    a.ld(DST_TRB, 0x8000)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.ld(DST_TRB, 0)
    a.op(alu=ALU_ADC, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    store_b(0x0008)  # byte 0x0010
    a.jp("cmd_done")

    # =========================================================================
    # 0x08: 2D Coordinate Rotation ((0x00, 0x02, 0x04>>8) -> 0x10, 0x12)
    # =========================================================================
    a.label("cmd_08")
    load_a(0x0000)
    store_a(R_T0)
    load_a(0x0001)
    store_a(R_T1)
    load_a(0x0002)
    a.call("sub_rotate")
    load_a(R_T2)
    store_a(0x0008)  # byte 0x0010
    load_a(R_T3)
    store_a(0x0009)  # byte 0x0012
    a.jp("cmd_done")

    # =========================================================================
    # 0x02: Sort Driver Placements (unsigned descending)
    # Input: count@W_CNT, keys@W_KEYS[0..count-1], vals@W_VALS[0..count-1]
    # =========================================================================
    a.label("cmd_02")
    load_a(W_CNT)
    store_a(R_CNT)
    a.ld(DST_B, 2)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 1, "cmd_done")  # count < 2

    a.ld(DST_A, 0)
    store_a(R_I)
    a.label("c02_outer")
    load_a(R_I)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_J)
    a.label("c02_inner")
    # Compare key[j] vs key[i]: swap if key[j] > key[i] (unsigned)
    load_a(R_I)
    a.ld(DST_TRB, W_KEYS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    store_a(R_T0)  # key[i]

    load_a(R_J)
    a.ld(DST_TRB, W_KEYS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_B)  # key[j]
    store_b(R_T1)

    load_a(R_T0)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)  # key[i] - key[j]; CA=1 if key[j] > key[i]
    a.jcond(COND_CA, 0, "c02_noswap")

    # Swap keys
    load_b(R_T1)
    load_a(R_I)
    a.ld(DST_TRB, W_KEYS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    load_b(R_T0)
    load_a(R_J)
    a.ld(DST_TRB, W_KEYS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    # Swap vals
    load_a(R_I)
    a.ld(DST_TRB, W_VALS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_A)
    store_a(R_T0)

    load_a(R_J)
    a.ld(DST_TRB, W_VALS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_RAM, dst=DST_B)
    store_b(R_T1)

    load_b(R_T1)
    load_a(R_I)
    a.ld(DST_TRB, W_VALS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    load_b(R_T0)
    load_a(R_J)
    a.ld(DST_TRB, W_VALS)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_DP)
    a.op(src=SRC_B, dst=DST_RAM)

    a.label("c02_noswap")
    load_a(R_J)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_J)
    load_b(R_CNT)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "c02_inner")

    load_a(R_I)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_I)
    load_b(R_CNT)
    a.op(alu=ALU_DEC, acc=ACC_B)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "c02_outer")
    a.jp("cmd_done")

    # =========================================================================
    # 0x07: Raster Data Calculation
    # Input: angle@0x0000 (uses top 8 bits ang>>8).
    # Outputs: 0x002 = sin, 0x004 = cos,
    #   4 x 176-word arrays at W_R_A1 (+cos*s), W_R_A2 (+sin*s),
    #                          W_R_A3 (-sin*s), W_R_A4 (+cos*s).
    # =========================================================================
    a.label("cmd_07")
    load_a(0x0000)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    a.call("sub_sincos")
    load_a(R_SIN)
    store_a(0x0001)  # byte 0x0002
    load_a(R_COS)
    store_a(0x0002)  # byte 0x0004

    a.ld(DST_A, 0)
    store_a(R_I)
    a.label("c07_lp")
    load_a(R_I)
    a.ld(DST_TRB, D_RSCALE)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_A, dst=DST_RP)
    a.op(src=SRC_ROM, dst=DST_K)

    # +cos * scale -> A1 and A4
    load_b(R_COS)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(R_T0)
    load_b(R_I)
    a.ld(DST_TRB, W_R_A1)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)
    load_b(R_I)
    a.ld(DST_TRB, W_R_A4)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)

    # +sin * scale -> A2
    load_b(R_SIN)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    load_b(R_I)
    a.ld(DST_TRB, W_R_A2)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)

    # -sin * scale -> A3
    load_b(R_NSIN)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    load_b(R_I)
    a.ld(DST_TRB, W_R_A3)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    a.op(src=SRC_B, dst=DST_DP)
    a.op(src=SRC_A, dst=DST_RAM)

    load_a(R_I)
    a.op(alu=ALU_INC, acc=ACC_A)
    store_a(R_I)
    a.ld(DST_B, 176)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZB, 0, "c07_lp")
    a.jp("cmd_done")

    # =========================================================================
    # 0x05: Simulated Driver Coordinate Calculation
    # Clean-room implementation matching black-box probing of F1 ROC II AI step:
    #   d0 = C0 - C6 -> D0
    #   d2 = C2 - CA -> D2
    #   if |d0| < 0x80 and |d2| < 0x08: C0 = DE, C2 = E0, DA = 0, DC |= 0x0008
    #   target = atan2(d0, d2) -> 0x10
    #   diff = s16(target - CC) -> CE
    #   CC += +0x0280 if diff > 0 else (-0x0280 if diff < 0 else 0)
    #   if |diff| >= 0x1000: D4 = 0, done
    #   new_spd = min(0xFFFF, min(D4 + D6, D8)) -> D4
    #   hi = new_spd >> 8 (unsigned 0..255)
    #   dx32 = 2 * hi * (sin(CC_new>>8) >> 5) -> 0x000..0x003
    #   dy32 = 2 * hi * (cos(CC_new>>8) >> 5) -> 0x004..0x007
    #   (C6:C4) -= dx32
    #   (CA:C8) -= dy32  (CA masked to 0x1FFF)
    # =========================================================================
    a.label("cmd_05")
    load_a(W_C0)
    load_b(W_C6)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(W_D0)
    store_a(R_T0)

    load_a(W_C2)
    load_b(W_CA)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    store_a(W_D2)
    store_a(R_T1)

    # Check waypoint arrival: |d0| < 0x80 and |d2| < 0x08
    load_a(R_T0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c05_ad0")
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.op(src=SRC_B, dst=DST_A)
    a.label("c05_ad0")
    a.ld(DST_B, 0x0080)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 0, "c05_no_wp")

    load_a(R_T1)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c05_ad2")
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.op(src=SRC_B, dst=DST_A)
    a.label("c05_ad2")
    a.ld(DST_B, 0x0008)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 0, "c05_no_wp")

    load_a(W_DE)
    store_a(W_C0)
    load_a(W_E0)
    store_a(W_C2)
    a.ld(DST_A, 0)
    store_a(W_DA)
    load_a(W_DC)
    a.ld(DST_TRB, 0x0008)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_TRB)
    store_a(W_DC)

    a.label("c05_no_wp")
    a.call("sub_atan2")  # R_T0=d0, R_T1=d2 -> A = target angle
    store_a(0x0008)      # byte 0x0010
    load_b(W_CC)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)  # diff = target - CC
    store_a(W_CE)
    store_a(R_DIFF)

    # Update heading CC by full +-0x0280 when diff != 0
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "c05_cc_done")
    a.jcond(COND_SA0, 1, "c05_cc_neg")
    a.ld(DST_TRB, TURN_STEP)
    a.op(alu=ALU_ADD, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    store_b(W_CC)
    a.jp("c05_cc_done")
    a.label("c05_cc_neg")
    a.ld(DST_TRB, TURN_STEP)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_TRB)
    store_b(W_CC)
    a.label("c05_cc_done")

    # Compute |diff| and compare with BRAKE_DIFF (0x1000)
    load_a(R_DIFF)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_SA0, 0, "c05_adiff")
    a.ld(DST_B, 0)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)
    a.op(src=SRC_B, dst=DST_A)
    a.label("c05_adiff")
    a.ld(DST_B, BRAKE_DIFF)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 1, "c05_move")
    a.ld(DST_A, 0)
    store_a(W_D4)
    a.jp("cmd_done")

    a.label("c05_move")
    # new_spd = min(0xFFFF, min(D4 + D6, D8)) (unsigned saturating add)
    load_a(W_D4)
    load_b(W_D6)
    a.op(alu=ALU_ADD, acc=ACC_A, p=P_IDB, src=SRC_B)
    a.jcond(COND_CA, 0, "c05_no_ovf")
    a.ld(DST_A, 0xFFFF)
    a.label("c05_no_ovf")
    load_b(W_D8)
    a.op(alu=ALU_SUB, acc=ACC_B, p=P_IDB, src=SRC_A)  # D8 - new_spd; CB=1 if new_spd > D8
    a.jcond(COND_CB, 0, "c05_spd_ok")
    load_a(W_D8)
    a.label("c05_spd_ok")
    store_a(W_D4)

    # hi = new_spd >> 8 (0..255); if 0, no movement
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    store_a(R_SPD)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_IDB, src=SRC_A)
    a.jcond(COND_ZA, 1, "cmd_done")

    load_a(W_CC)
    a.op(alu=ALU_XCHG, acc=ACC_A)
    mask_a(0x00FF)
    a.call("sub_sincos")

    # dx32 = 2 * hi * (sin >> 5)  [N = low 16, M = high 16]
    load_a(R_SIN)
    shr_a(5)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_SPD)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(0x0000)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(0x0001)

    # (C6:C4) -= dx32
    load_a(W_C4)
    a.ld(DST_DP, 0x0000)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(W_C4)
    load_b(W_C6)
    a.ld(DST_DP, 0x0001)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    store_b(W_C6)

    # dy32 = 2 * hi * (cos >> 5)
    load_a(R_COS)
    shr_a(5)
    a.op(src=SRC_A, dst=DST_K)
    load_b(R_SPD)
    a.op(src=SRC_B, dst=DST_L)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_N)
    store_a(0x0002)
    a.ld(DST_A, 0)
    a.op(alu=ALU_OR, acc=ACC_A, p=P_M)
    store_a(0x0003)

    # (CA:C8) -= dy32 (CA masked to 0x1FFF)
    load_a(W_C8)
    a.ld(DST_DP, 0x0002)
    a.op(alu=ALU_SUB, acc=ACC_A, p=P_RAM)
    store_a(W_C8)
    load_b(W_CA)
    a.ld(DST_DP, 0x0003)
    a.op(alu=ALU_SBB, acc=ACC_B, p=P_RAM)
    mask_b(0x1FFF)
    store_b(W_CA)

    a.jp("cmd_done")

    return a.finalize()


def write_mif(path: Path, words: list[int], width: int, desc: str) -> str:
    hex_w = (width + 3) // 4
    lines = [
        "-- Copyright (C) 2026 the FES contributors",
        "-- SPDX-License-Identifier: GPL-3.0-or-later",
        f"-- {desc}",
        "-- Generated by fes/st010_clean.py; do not edit by hand.",
        f"WIDTH={width};",
        f"DEPTH={len(words)};",
        "ADDRESS_RADIX=HEX;",
        "DATA_RADIX=HEX;",
        "CONTENT BEGIN",
    ]
    for i, w in enumerate(words):
        lines.append(f"  {i:03X} : {w:0{hex_w}X};")
    lines.append("END;")
    text = "\n".join(lines) + "\n"
    if path is not None:
        path.write_text(text, encoding="utf-8")
    return text


def main() -> int:
    check = "--check" in sys.argv[1:]
    prog = build_program()
    data = build_data()
    used = max((i + 1 for i, w in enumerate(prog) if w != 0), default=0)
    if check:
        p_txt = write_mif(None, prog, 24, "Clean open-source SNES ST010 program ROM")  # type: ignore[arg-type]
        d_txt = write_mif(None, data, 16, "Clean open-source SNES ST010 analytical lookup tables")  # type: ignore[arg-type]
        if not OUT_PROG.is_file() or OUT_PROG.read_text(encoding="utf-8") != p_txt:
            print("ERROR: st010_clean_p.mif is out of date; run python3 fes/st010_clean.py")
            return 1
        if not OUT_DATA.is_file() or OUT_DATA.read_text(encoding="utf-8") != d_txt:
            print("ERROR: st010_clean_d.mif is out of date; run python3 fes/st010_clean.py")
            return 1
        print(f"OK: st010_clean_p.mif ({used}/{PROG_DEPTH}) and st010_clean_d.mif ({DATA_DEPTH}) up to date")
        return 0
    write_mif(OUT_PROG, prog, 24, "Clean open-source SNES ST010 program ROM")
    write_mif(OUT_DATA, data, 16, "Clean open-source SNES ST010 analytical lookup tables")
    print(f"Wrote {OUT_PROG} ({used}/{PROG_DEPTH} prog words) and {OUT_DATA} ({DATA_DEPTH} data words)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
