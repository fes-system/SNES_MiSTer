# FES port

This repository builds SNES for the FES DE25 against the FES MiSTer shell
(fes-system/fes ADR 0011). Upstream: https://github.com/MiSTer-devel/SNES_MiSTer.
Port work is on `fes`. Port files live under `fes/`; every edit to
an upstream file is marked `FES:` with its reason.

## Not a plain fork

Upstream's history holds dumps of the NEC DSP programs, the CX4 table and the
sound CPU's start-up ROM, and builds that contain them. `master` here is
upstream's history without the DSP and CX4 files and without upstream's built
cores (`releases/*.rbf`), and with zeros for the start-up ROM in `SMP.vhd`. It
is rewritten by `fes/mirror.sh`: the same commits, authors and dates under new
ids, each ending with the id of the upstream commit it came from. Commits on
`fes` from before the rewrite end with their old id.

## Changes from upstream

- No savestates and no MSU-1 yet: upstream keeps both in DDRAM (savestates at
  $3F80.0000, MSU-1 audio and data streamed through it), which the FES MiSTer
  shell does not offer yet. `DDRAM_*` are tied off; `ddram`, `hps_ext` (MSU-1's
  HPS commands), `msu_audio`, `msu_data_store` and `savestate_ui` are not
  built, and the savestate menu entries, hotkeys, SaveState button and info
  strings are gone. The MSU-1 registers inside `main` stay, disabled.
- Video: FES scales and places the picture itself, so the core gives the
  shell its native picture (registered on its pixel enable, with the light
  gun's target drawn over it as before) and its aspect ratio, with no
  `video_mixer` or `video_freak`. Without the scandoubler a frame is 512
  pixels wide unless Force 256px is on, as upstream's HDMI path. The menu loses
  the options that only drove those helpers: scandoubler effects, vertical crop
  and offset, scale, and the ARC aspect ratios.
- PLL: `fes/pll_reconfig_profiles.json` gives the shell the NTSC and PAL
  clock sets for `pll_cfg`'s two K values. The shell retunes its HVIO IOPLL
  between them.
- `CLK_VIDEO` has no phase (`rtl/pll/pll_0002.v`; upstream asks for -4365 ps).
  A PLL the DE25 retunes lets all its outputs rise together, whatever phase was
  asked for, and the timing analysis does not know it. The picture reaches the
  shell in `CLK_VIDEO`'s own registers, so nothing needs the offset.
- Altera MegaWizard files: `rtl/chip/CX4/cx4cache.vhd` (altdpram),
  `rtl/chip/SA1/SA1MULT.vhd` (lpm_mult) and `rtl/chip/SPC7110/SPC7110_FIFO.vhd`
  (scfifo) were generated files under Altera's licence, and altdpram is not
  offered on Agilex 5. Each is rewritten in plain VHDL with the same ports
  and behaviour (GPL-3.0-or-later), as is `rtl/mlab.vhd`, upstream's altdpram
  wrapper.
- Block RAM on Agilex 5: `rtl/bram.vhd`'s true dual port runs both ports on
  one clock, because Agilex 5 has no two-clock true dual port. `dpram_dif`
  already clocked both alike. `dpram_difclk`'s port b now also runs on its
  port a clock (`not CLK` in the CX4 data RAM). The GSU code cache no longer
  uses it: on one clock the GSU's read met the cache fill's write on the same
  edge and Star Fox showed only black, and Agilex 5 has no old-data mode for a
  true dual port's other port. `rtl/chip/GSU/GSU.vhd` now keeps the cache as
  two inferred RAMs that both take the fill's writes on `CLK`, the GSU reading
  its copy on the falling edge and the SNES bus its copy on `CLK`, as
  upstream's two clocks did. The true dual port's read during write is
  `NEW_DATA_WITH_NBE_READ`, the same as upstream's `NO_NBE` without byte masks.
  `spram` reads `OLD_DATA` during a write, as Agilex 5's single port has no
  new-data mode: only the write's own clock sees the old word.
- Chip programs (`rtl/chip/DSP/DSPn.vhd`, `[[firmware.slots]]` in
  `fes/port.toml`): upstream builds dumps of the DSP-1, 1B, 2, 3, 4 and ST010
  into the core. They are not free, so they are not in this branch or in the
  core.
  - **DSP-1 and DSP-1B (built-in clean program):** `fes/dsp1_clean.py`
    (GPL-3.0-or-later) generates `rtl/chip/DSP/dsp1_clean_p.mif` and
    `rtl/chip/DSP/dsp1_clean_d.mif` from public command specifications and
    analytical formulas only (sneslab.net DSP-1 wiki pages and GPL-3.0 `bsnes`
    `dsp1emu.cpp` behavioral math, without any ROM dump bytes or static
    lookup tables). `DSPn.vhd` runs this built-in program by default when
    `VER = "000"` and `USE_USER_ROM = '0'`. The `snes_dsp1` and `snes_dsp1b`
    slots use `delivery = "mister-snes-chip-optional"`: if the user places a
    `dsp1.rom`/`dsp1b.rom` file in the library, FES sends it on download index
    `0x80` before the cartridge and `DSPn.vhd` switches to it for that game;
    otherwise the core runs the built-in program with no user file required.
    Run `python3 fes/dsp1_clean.py --check` to verify generated MIFs, and
    `python3 fes/test_dsp1.py` (optionally `--original /path/to/dsp1b.rom`)
    for Python/GHDL verification.
  - **DSP-2 (built-in clean program):** `fes/dsp2_clean.py`
    (GPL-3.0-or-later) generates `rtl/chip/DSP/dsp2_clean_p.mif` and
    `rtl/chip/DSP/dsp2_clean_d.mif` (analytical bitplane and nibble-swap
    tables) from public command descriptions and black-box SNES bus
    verification only. `DSPn.vhd` runs this built-in program by default when
    `VER = "001"` and `USE_USER_ROM = '0'`. The `snes_dsp2` slot uses
    `delivery = "mister-snes-chip-optional"`, so a user-supplied `dsp2.rom`
    still overrides it. Run `python3 fes/dsp2_clean.py --check` and
    `python3 fes/test_dsp2.py` (optionally `--original /path/to/dsp2.rom`)
    to verify.
  - **ST010 (built-in clean program):** `fes/st010_clean.py`
    (GPL-3.0-or-later) generates `rtl/chip/DSP/st010_clean_p.mif` and
    `rtl/chip/DSP/st010_clean_d.mif` (analytical sine, atan and Mode 7
    perspective scale tables) from public command descriptions and black-box
    shared-RAM probing only. `DSPn.vhd` runs this built-in program by default
    when `VER = "100"` and `USE_USER_ROM = '0'`. The `snes_st010` slot uses
    `delivery = "mister-snes-chip-optional"`, so a user-supplied `st010.rom`
    still overrides it. Run `python3 fes/st010_clean.py --check` and
    `python3 fes/test_st010.py` (optionally `--original /path/to/st010.rom`)
    to verify.
  - **DSP-4 (built-in clean program):** `fes/dsp4_clean.py`
    (GPL-3.0-or-later) generates `rtl/chip/DSP/dsp4_clean_p.mif` and
    `rtl/chip/DSP/dsp4_clean_d.mif` (analytical reciprocal table) from 65C816
    caller analysis of *Top Gear 3000* and black-box external bus probing
    only. `DSPn.vhd` runs this built-in program by default when `VER = "011"`
    and `USE_USER_ROM = '0'`. The `snes_dsp4` slot uses
    `delivery = "mister-snes-chip-optional"`, so a user-supplied `dsp4.rom`
    still overrides it. Run `python3 fes/dsp4_clean.py --check` and
    `python3 fes/test_dsp4.py` (optionally `--original /path/to/dsp4.rom`)
    to verify.
  - **DSP-3:** FES sends the user's own file of the chip a
    cartridge has, on download index `0x80`, before the cartridge; it refuses
    a game whose file is missing. No other game needs one.
- CX4 table (`rtl/chip/CX4/cx4_table.mif`): written by `fes/cx4_table.py` from
  its formulas in place of upstream's `drom.mif`, a dump of the chip's table.
- Sound CPU start-up program (`IPLROM` in `rtl/SMP.vhd`): upstream has a dump of
  the console's 64 bytes. Ours is written from the public description of the
  transfer protocol, with the same entry points and the same registers and
  memory when a game's program starts. `fes/test_sound_boot.sh` uploads
  programs to it in simulation, the ways games do.
- Cartridge RAM is 128 KiB, not upstream's 256 KiB: with
  upstream's DSP ROMs and the shell's frame store, 256 KiB needed 362 of the
  DE25's 358 M20K blocks. A
  cartridge whose header names 256 KiB wraps at 128 KiB.
- SDRAM row timing (`rtl/sdram.sv`): the DE25's chip wants 42 ns from ACTIVE
  to precharge and 12 ns between two ACTIVEs; upstream gives 34.9 ns on reads
  and 11.6 ns. A read now closes its bank with its own PRECHARGE four clocks
  after ACTIVE instead of auto precharge. A work RAM read that starts together
  with a cartridge read goes two clocks later and still arrives before the same
  `clk_sys` edge. A refresh that would meet a bank not yet precharged is left to
  the next. Start-up gives the chip its refreshes before the mode register.
- SDRAM: upstream's controller at CAS latency 2 and 86 MHz. A CAS 3 version that
  took each word a clock later lost SA-1 and DSP games, which need the word two
  `clk_sys` after the request. `rtl/sdram.sv` drives `SDRAM_DQ` from a registered
  word and enable (Quartus Pro drives no inout procedurally), and starts after
  the PLL locks, through a two-register synchroniser. Start-up loads the extended
  mode register too, because the DE25's chips are mobile SDRAM.
- SDRAM read: the DQ pins' own registers take the word (the shell's
  `fes_sdram_capture`) on a fourth PLL output, 8.9 ns after the controller's clock
  (`rtl/pll.v`, `fes/sdram.toml`). Upstream's register in the fabric left 0.05 ns
  of setup at best, and a build missed it now and then. The timing analysis also
  knows no board delay and no load on the pins: two of three DE25-Nano boards
  answer about 1 ns later than it says (2026-12-24, measured with the Mega Drive).
  The core sees each word at the same `clk_sys` edge as before. The core retunes
  the PLL, so the shell makes the clock from the output's high time, in whole VCO
  periods.
- Quartus Pro (the DE25's toolchain) is stricter than Quartus Standard: a net
  or variable is declared before its first use (the block at the top of
  `SNES.sv`), only variables are assigned procedurally (`USER_OUT`'s and the
  joypad inputs' always_comb), VHDL packages are analysed before the files that
  use them (`rtl/chip/chip.qip`), a direct entity instantiation names `entity`
  and comes after its entity, and `rtl/main.v` compiles as SystemVerilog.
  Quartus Pro also drops an initial value silently in two cases: an implicit
  net declared later (Warning 16746: `main.v`'s savestate nets now come first)
  and a register declared inside an always block (Warning 16754: those
  registers in `SNES.sv` and `rtl/sdram.sv` are now at module scope; it left
  the SDRAM uninitialised). It also does not pass a Verilog `1'b1` into a VHDL
  `std_logic` generic as `'1'`, so `main.v` no longer overrides
  `DSP_LHRomMap`'s `USE_DSPn` (it left the DSP out of the build).
- `SNES.sdc` keeps only the derives. SNES's own constraints are in
  `fes/port.sdc` and `fes/sdram.toml`.
- Pad: FES names a pad's buttons by place: A is the bottom one, B the right, X the
  left and Y the top. The `jn` line puts each SNES button where a
  real SNES pad has it: A right, B bottom, X top, Y left.
