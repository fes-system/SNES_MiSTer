-- SPDX-License-Identifier: GPL-3.0-or-later
-- Uploads blocks to the sound CPU's start-up program (rtl/SMP.vhd) the way games
-- do, starts a small program in them, goes back to the start-up program from it,
-- and checks memory, registers and handshakes. Run: fes/test_sound_boot.sh
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity sound_boot_tb is
	generic (GAP : natural := 8); -- master clocks between the two halves of a 16-bit write
end;

architecture sim of sound_boot_tb is
	type mem_t is array (0 to 65535) of std_logic_vector(7 downto 0);
	type bytes_t is array (natural range <>) of integer range 0 to 255;
	-- Stores a, x, y, sp and psw at $0F00-$0F04, answers $5A, waits for $77 and jumps to the address in $F6.
	constant PROGRAM : bytes_t := (
		16#C5#, 16#00#, 16#0F#,          -- mov !$0F00, a
		16#C9#, 16#01#, 16#0F#,          -- mov !$0F01, x
		16#CC#, 16#02#, 16#0F#,          -- mov !$0F02, y
		16#9D#, 16#C9#, 16#03#, 16#0F#,  -- mov x, sp ; mov !$0F03, x
		16#0D#, 16#AE#, 16#C5#, 16#04#, 16#0F#, -- push psw ; pop a ; mov !$0F04, a
		16#8F#, 16#5A#, 16#F4#,          -- mov $F4, #$5A
		16#78#, 16#77#, 16#F4#,          -- cmp $F4, #$77
		16#D0#, 16#FB#,                  -- bne *-3
		16#CD#, 16#05#,                  -- mov x, #5: goes back with x not 0
		16#1F#, 16#F1#, 16#00#);         -- jmp [!$00F1+x]

	signal clk : std_logic := '0';
	signal rst_n : std_logic := '0';
	signal phase : integer range 0 to 20 := 0;
	signal en_r, en_f, cs, cs_n, pawr_n : std_logic := '0';
	signal a : std_logic_vector(15 downto 0);
	signal di, do, cpu_di, cpu_do : std_logic_vector(7 downto 0) := (others => '0');
	signal we : std_logic;
	signal pa : std_logic_vector(1 downto 0) := "00";
	signal mem : mem_t := (others => x"A5");
	signal done : boolean := false;
begin
	clk <= not clk after 23 ns when not done else '0';
	cs <= '1'; cs_n <= '0';
	en_r <= '1' when phase = 10 else '0';
	en_f <= '1' when phase = 20 else '0';

	process (clk) begin
		if rising_edge(clk) then
			phase <= (phase + 1) mod 21;
			if phase = 5 then di <= mem(to_integer(unsigned(a))); end if;
			if en_f = '1' and we = '0' then mem(to_integer(unsigned(a))) <= do; end if;
		end if;
	end process;

	smp : entity work.SMP port map (
		CLK => clk, RST_N => rst_n, CE => '1', EN_R => en_r, EN_F => en_f, SYSCLKF_CE => '1',
		A => a, DI => di, DO => do, WE => we,
		PA => pa, PARD_N => '1', PAWR_N => pawr_n, CPU_DI => cpu_di, CPU_DO => cpu_do, CS => cs, CS_N => cs_n,
		SPC_S0 => open, IO_ADDR => (others => '0'), IO_DAT => (others => '0'), IO_WR => '0',
		SS_ADDR => (others => '0'), SS_WR => '0', SS_DI => (others => '0'), SS_DO => open);

	process
		variable cmd : natural;
		procedure clocks(n : natural) is begin
			for i in 1 to n loop wait until rising_edge(clk); end loop;
			wait for 1 ns;
		end;
		procedure put(port_n, value : natural) is begin
			pa <= std_logic_vector(to_unsigned(port_n, 2));
			cpu_di <= std_logic_vector(to_unsigned(value, 8));
			pawr_n <= '0'; clocks(1); pawr_n <= '1'; clocks(7);
		end;
		procedure await(port_n, value : natural) is
			variable n : natural := 0;
		begin
			pa <= std_logic_vector(to_unsigned(port_n, 2));
			clocks(2);
			while cpu_do /= std_logic_vector(to_unsigned(value, 8)) loop
				clocks(3); n := n + 1;
				assert n < 60000 report "no answer " & to_hstring(to_unsigned(value, 8)) & " on port " &
					integer'image(port_n) & ", got " & to_hstring(cpu_do) & ", pc near " & to_hstring(a) severity failure;
			end loop;
		end;
		function pattern(i, seed : natural) return natural is begin
			if seed = 0 and i < PROGRAM'length then return PROGRAM(i); end if;
			return (i * 7 + i / 256 + seed) mod 256;
		end;
		procedure command(address, kind, number : natural) is begin
			put(2, address mod 256); put(3, address / 256);
			put(1, kind); put(0, number);
			await(0, number);
		end;
		-- wide: port 0 and then port 1 of one 16-bit write, so the data may come after the index.
		procedure send(address, length, seed, number : natural; wide : boolean) is begin
			command(address, 1, number);
			for i in 0 to length - 1 loop
				if wide then
					put(0, i mod 256); clocks(GAP); put(1, pattern(i, seed));
				else
					put(1, pattern(i, seed)); put(0, i mod 256);
				end if;
				await(0, i mod 256);
			end loop;
			clocks(2000);
			for i in 0 to length - 1 loop
				assert mem(address + i) = std_logic_vector(to_unsigned(pattern(i, seed), 8))
					report "wrong byte " & integer'image(i) & " of block " & integer'image(address) severity failure;
			end loop;
			assert mem(address + length) = x"A5" report "byte after the block changed" severity failure;
		end;
		procedure ready is begin await(0, 16#AA#); await(1, 16#BB#); end;
		procedure check(address : natural; value : std_logic_vector(7 downto 0); name : string) is begin
			assert mem(address) = value report name & " is " & to_hstring(mem(address)) severity failure;
		end;
		procedure start(entry : natural) is begin
			await(0, 16#5A#);
			check(16#0F00#, x"00", "a"); check(16#0F01#, x"00", "x"); check(16#0F02#, x"00", "y");
			check(16#0F03#, x"EF", "sp");
			report "psw at start " & to_hstring(mem(16#0F04#));
			put(2, entry mod 256); put(3, entry / 256); put(0, 16#77#);
			ready;
		end;
	begin
		pawr_n <= '1'; clocks(100); rst_n <= '1';
		ready;
		for i in 1 to 16#EF# loop check(i, x"00", "zero page " & integer'image(i)); end loop;
		check(16#F0#, x"A5", "F0"); check(16#100#, x"A5", "0100");
		send(16#0200#, 700, 0, 16#CC#, false);            -- crosses pages
		send(16#1000#, 1, 11, (699 + 2) mod 256, false);  -- one byte
		send(16#1100#, 256, 22, 2, false);                -- ends on a page
		send(16#1300#, 5, 33, 1, false);
		send(16#1400#, 40, 44, 16#7F#, false);            -- far ahead
		command(16#0200#, 0, 16#7F#);
		start(16#FFC0#);
		send(16#2000#, 300, 55, 16#CC#, true);            -- 16-bit writes
		send(16#2200#, 129, 66, 47, true);
		command(16#0200#, 0, 130);
		start(16#FFC9#);
		send(16#2400#, 20, 77, 16#CC#, false);
		command(16#0200#, 0, 21);
		await(0, 16#5A#);
		report "sound start-up program: PASS at " & time'image(now);
		done <= true;
		stop;
	end process;
end;
