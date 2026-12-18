-- FES: SNES for the FES DE25 MiSTer shell (fes-system/SNES_MiSTer, branch fes).
-- Copyright (C) 2026 the FES contributors
-- SPDX-License-Identifier: GPL-3.0-or-later
--
-- FES: upstream's SA1MULT is a MegaWizard lpm_mult under Altera's licence.
-- This is the same combinational signed 16 x 16 -> 32 multiply, inferred.

LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

ENTITY SA1MULT IS
	PORT
	(
		dataa		: IN STD_LOGIC_VECTOR (15 DOWNTO 0);
		datab		: IN STD_LOGIC_VECTOR (15 DOWNTO 0);
		result		: OUT STD_LOGIC_VECTOR (31 DOWNTO 0)
	);
END SA1MULT;

ARCHITECTURE SYN OF SA1MULT IS
BEGIN
	result <= std_logic_vector(signed(dataa) * signed(datab));
END SYN;
