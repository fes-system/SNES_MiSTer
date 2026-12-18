-- FES: SNES for the FES DE25 MiSTer shell (fes-system/SNES_MiSTer, branch fes).
-- Copyright (C) 2026 the FES contributors
-- SPDX-License-Identifier: GPL-3.0-or-later
--
-- FES: upstream's SPC7110_FIFO is a MegaWizard scfifo under Altera's licence.
-- This is the same FIFO written in plain VHDL, with the wizard's settings: 32
-- words of 8 bits, show-ahead (q is the oldest word while not empty),
-- synchronous clear, and overflow and underflow checking (a write while full
-- and a read while empty are ignored). A read and a write in one clock both
-- happen. A word written to an empty FIFO shows on q, and empty falls, after
-- the clock edge that writes it, as the scfifo's do.

LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;

ENTITY SPC7110_FIFO IS
	PORT
	(
		clock		: IN STD_LOGIC ;
		data		: IN STD_LOGIC_VECTOR (7 DOWNTO 0);
		rdreq		: IN STD_LOGIC ;
		sclr		: IN STD_LOGIC ;
		wrreq		: IN STD_LOGIC ;
		empty		: OUT STD_LOGIC ;
		full		: OUT STD_LOGIC ;
		q		: OUT STD_LOGIC_VECTOR (7 DOWNTO 0)
	);
END SPC7110_FIFO;

ARCHITECTURE SYN OF SPC7110_FIFO IS
	type mem_t is array (0 to 31) of std_logic_vector(7 downto 0);
	signal mem   : mem_t;
	signal rdptr : unsigned(4 downto 0) := (others => '0');
	signal wrptr : unsigned(4 downto 0) := (others => '0');
	signal count : unsigned(5 downto 0) := (others => '0');
	signal do_rd, do_wr : std_logic;
BEGIN
	do_rd <= rdreq when count /= 0 else '0';
	do_wr <= wrreq when count /= 32 else '0';

	process (clock)
	begin
		if rising_edge(clock) then
			if do_wr = '1' then
				mem(to_integer(wrptr)) <= data;
			end if;
			if sclr = '1' then
				rdptr <= (others => '0');
				wrptr <= (others => '0');
				count <= (others => '0');
			else
				if do_wr = '1' then
					wrptr <= wrptr + 1;
				end if;
				if do_rd = '1' then
					rdptr <= rdptr + 1;
				end if;
				if do_wr = '1' and do_rd = '0' then
					count <= count + 1;
				elsif do_wr = '0' and do_rd = '1' then
					count <= count - 1;
				end if;
			end if;
		end if;
	end process;

	q     <= mem(to_integer(rdptr));
	empty <= '1' when count = 0 else '0';
	full  <= '1' when count = 32 else '0';
END SYN;
