-- FES: SNES for the FES DE25 MiSTer shell (fes-system/SNES_MiSTer, branch fes).
-- Copyright (C) 2026 the FES contributors
-- SPDX-License-Identifier: GPL-3.0-or-later
--
-- FES: upstream's cx4cache is a MegaWizard altdpram (MLAB) under Altera's
-- licence, and altdpram is not offered on Agilex 5. This is the same 512 x 8
-- memory written to be inferred: write address, data and enable registered
-- on clock, read combinational from rdaddress, as upstream's wizard settings
-- (indata/wraddress/wrcontrol registered on INCLOCK, rdaddress and q
-- unregistered, mixed-port read during write don't care).

LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

ENTITY cx4cache IS
	PORT
	(
		clock		: IN STD_LOGIC ;
		data		: IN STD_LOGIC_VECTOR (7 DOWNTO 0);
		rdaddress		: IN STD_LOGIC_VECTOR (8 DOWNTO 0);
		wraddress		: IN STD_LOGIC_VECTOR (8 DOWNTO 0);
		wren		: IN STD_LOGIC  := '0';
		q		: OUT STD_LOGIC_VECTOR (7 DOWNTO 0)
	);
END cx4cache;

ARCHITECTURE SYN OF cx4cache IS
	type mem_t is array (0 to 511) of std_logic_vector(7 downto 0);
	signal mem : mem_t;
	attribute ramstyle : string;
	attribute ramstyle of mem : signal is "MLAB, no_rw_check";
BEGIN
	process (clock)
	begin
		if rising_edge(clock) then
			if wren = '1' then
				mem(to_integer(unsigned(wraddress))) <= data;
			end if;
		end if;
	end process;

	q <= mem(to_integer(unsigned(rdaddress)));
END SYN;
