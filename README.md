**This is the [FES](https://github.com/fes-system/fes) version, for the DE25-Nano.** It builds the Super Nintendo as `mister.snes`, from [MiSTer-devel/SNES_MiSTer](https://github.com/MiSTer-devel/SNES_MiSTer). The work is on the `fes` branch.

What FES changed:

- **Cleaned history.** Upstream's history holds dumps of the DSP and CX4 chips and of the sound CPU's start-up ROM. `master` here is the same history without them, so this is not a GitHub fork.
- Free programs, written for FES, stand in for the DSP-1, DSP-1B, DSP-2, DSP-4 and ST010 chips, so those games need no chip file. Your own dump still takes over if you add one. DSP-3 games need your own file.
- The CX4 table is computed, and the sound CPU's start-up program is our own.
- The pad's buttons are where the real console's pad has them.
- FES scales and places the picture itself, so the menu has no scaler, crop or scandoubler options.
- No save states and no MSU-1 yet. Cartridge RAM stops at 128 KiB.
- The SDRAM controller keeps the timing that the DE25's memory chips need.

Every change, with its reason, is in [fes/README.md](fes/README.md). Games tested on FES are listed at [fes-system.org](https://fes-system.org/cores/).

The rest of this page is upstream's and describes the MiSTer build. Its installation steps and some of its features don't apply to FES.

---

# [Super Nintendo Entertainment System](https://en.wikipedia.org/wiki/Super_Nintendo_Entertainment_System) for [MiSTer Platform](https://github.com/MiSTer-devel/Main_MiSTer/wiki)

Written by [srg320](https://github.com/srg320)

## Features
* Cycle accurate SNES replica.
* Supports LoROM, HiROM, ExHiROM.
* Supports additional chips: DSP-1/2/3/4, ST010, CX4, SDD1, SuperFX(GSU-1/2), SA1, OBC1, SPC7110, S-RTC, BSX, Sufami Turbo.
* MSU-1 Support (1GB max).
* Save states support incl chips SA1, DSP and SuperFX.
* Cheat engine.
* Save/Load Backup RAM.
* Supports mouse.
* Light gun support via Wiimote, mouse or analog stick.
* [SuperFX Turbo and CPU Turbo.](https://github.com/MiSTer-devel/SNES_MiSTer/blob/master/SNES_Turbo.md)

## Installation
* Copy \*.rbf to root of SD card. Put some ROMs (\*.SFC, \*.SMC, \*.BIN) into games\SNES folder.
* Save states: Place [boot1.rom](https://github.com/MiSTer-devel/SNES_MiSTer/raw/master/releases/boot1.rom) in games\SNES folder.
* BSX: Place bsx_bios.rom in games\SNES folder.
