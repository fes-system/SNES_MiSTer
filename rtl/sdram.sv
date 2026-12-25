module sdram
(
	inout      [15:0] SDRAM_DQ,   // 16 bit bidirectional data bus (FES: a net driven from dq_out; Quartus Pro drives no inout procedurally)
	output reg [12:0] SDRAM_A,    // 13 bit multiplexed address bus
	output reg        SDRAM_DQML, // byte mask
	output reg        SDRAM_DQMH, // byte mask
	output reg  [1:0] SDRAM_BA,   // two banks
	output reg        SDRAM_nCS,  // a single chip select (FES: reg, Quartus Pro assigns only variables procedurally)
	output reg        SDRAM_nWE,  // write enable
	output reg        SDRAM_nRAS, // row address select
	output reg        SDRAM_nCAS, // columns address select
	output            SDRAM_CLK,
	output            SDRAM_CKE,

	// cpu/chipset interface
	input             init,			// init signal after FPGA config to initialize RAM
	input             clk,			// sdram is accessed at up to 128MHz
	input             clk_capture,	// FES: clk's rate, later: the DQ pins' registers take the read words on it

	input     [23: 0] addr0,
	input     [15: 0] din0,
	output    [15: 0] dout0,
	input             wr0,
	input             rd0,
	input             word0,
	
	input     [23: 0] addr1,
	input     [15: 0] din1,
	output    [15: 0] dout1,
	input             wr1,
	input             rd1,
	input             rfs1,
	input             word1,

	// Interface for reads/writes from a host PC via SNI.
	// SNI can access either bank, but must wait for the bank to be idle so
	// that SNI does not affect the behavior or timing of the core.
	input     [24: 0] sni_addr,
	input     [15: 0] sni_din,
	output wire [15:0] sni_dout,
	input             sni_wr_req,
	input             sni_rd_req,
	input             sni_word,
	output reg        sni_ready
`ifdef DEBUG
                     ,
	output [1:0] dbg_ctrl_bank,
	output [1:0] dbg_ctrl_cmd,
	output [3:0] dbg_ctrl_we,
	output       dbg_ctrl_rfs,
	
	output       dbg_data_read,
	output       dbg_out_read,
	output [1:0] dbg_out_bank,
	
	output reg [ 3:0] dbg_rfs2ras_time,
	output reg [23:0] dbg_numrfs_in_64ms
`endif
);

	// FES: the registered write word and its enable, as upstream's SDRAM_DQ <= 'Z / d.
	reg [15:0] dq_out;
	reg        dq_oe = 0;
	assign SDRAM_DQ = dq_oe ? dq_out : 16'hZZZZ;

	localparam RASCAS_DELAY   = 3'd1; // tRCD=20ns -> 2 cycles@85MHz
	localparam BURST          = 3'd0; // 0=1, 1=2, 2=4, 3=8, 7=full page
	localparam ACCESS_TYPE    = 1'd0; // 0=sequential, 1=interleaved
	localparam CAS_LATENCY    = 3'd2; // 2/3 allowed
	localparam OP_MODE        = 2'd0; // only 0 (standard operation) allowed
	localparam NO_WRITE_BURST = 1'd1; // 0=write burst enabled, 1=only single access write

	localparam bit [12:0] MODE = {3'b000, NO_WRITE_BURST, OP_MODE, CAS_LATENCY, ACCESS_TYPE, BURST}; 
	localparam bit [12:0] EXT_MODE = 13'd0; // FES: the DE25's chips' extended mode register: full drive strength, all banks refreshed
	
	localparam STATE_IDLE  = 3'd0;             // state to check the requests
	localparam STATE_START = STATE_IDLE+1'd1;  // state in which a new command is started
	localparam STATE_CONT  = STATE_START+RASCAS_DELAY;
	localparam STATE_READY = STATE_CONT+CAS_LATENCY+1'd1;
	localparam STATE_LAST  = 3'd7;             // last state in cycle (FES: 8 clocks, as a refresh at init takes the DE25's chip 80 ns)
	
	localparam MODE_NORMAL = 2'b00;
	localparam MODE_RESET  = 2'b01;
	localparam MODE_LDM    = 2'b10;
	localparam MODE_PRE    = 2'b11;

	// FES: init is the PLL's lock: two registers take it into clk before the
	// edge detect uses it. preserve: the FES shell's lock is already in clk, so
	// the fitter sees no synchroniser here and may take the first register away,
	// and fes/port.sdc looks for it by name.
	(* preserve *) reg [1:0] init_sync = 2'b11;
	always @(posedge clk) init_sync <= {init_sync[0], init};

	// initialization 
	reg [2:0] init_state = '0;
	reg [1:0] mode = MODE_RESET; // FES: no command before the precharge
	reg       init_done = 0;
	// FES: at module scope, where Quartus Pro keeps its initial value (Warning 16754).
	reg [4:0] reset = 5'h1f;
	reg init_old = 0;
	wire init_ext = (reset == 2); // FES: the second LOAD MODE goes to the extended mode register (BA = 2)
	always @(posedge clk) begin
		
		if(mode != MODE_NORMAL || init_state != STATE_IDLE || reset) begin
			init_state <= init_state + 1'd1;
			if (init_state == STATE_LAST) init_state <= STATE_IDLE;
		end

		init_old <= init_sync[1]; // FES
		if (init_old & ~init_sync[1]) begin
			reset <= 5'h1f; 
			mode <= MODE_RESET; // FES
			init_done <= 0;
		end
		else if (init_state == STATE_LAST) begin
			if(reset != 0) begin
				reset <= reset - 5'd1;
				if (reset == 15) begin mode <= MODE_PRE; end
				else if(reset == 4 || reset == 3) begin mode <= MODE_LDM; end // FES: twice, see init_ext
				else                mode <= MODE_RESET;
			end
			else begin
				mode <= MODE_NORMAL;
				init_done <= 1;
			end
		end
	end
	
	localparam CTRL_IDLE = 2'd0;
	localparam CTRL_RAS = 2'd1;
	localparam CTRL_CAS = 2'd2;
	
	typedef struct packed
	{
		bit [ 1:0] CMD;	//command
		bit [ 1:0] BANK;	//bank
		bit [22:0] ADDR;	//read/write address
		bit [15:0] DATA;	//write data
		bit        RD;		//read	
		bit        WE;		//write enable
		bit [ 1:0] BE;		//byte
		bit        RFS;	//refresh	
		bit        SNI; // is SNI request
	} state_t;
	state_t state[5];
	reg [ 3: 0] st_num;
	
	reg [23: 0] addr[2];
	reg [15: 0] din[2];
	reg         word[2];
	reg         read[2],write[2],is_sni[2],rfs;
	
	// FES: the DE25's chip wants 12 ns between two ACTIVEs, just over a clock, so
	// a channel 1 read that starts together with channel 0's goes two clocks
	// later. Its word still arrives before the third clk_sys edge.
	reg          late1 = 0;
	// FES: clocks since the last ACTIVE or refresh. A refresh wants every bank precharged:
	// 6 clocks after ACTIVE. One that would come sooner is left to the next.
	reg  [ 2: 0] act_age = '1;
	// FES: the precharge each read owes its bank, two clocks after the READ.
	reg  [ 2: 0] pre_next = '0, pre_due = '0;

	wire raw_req_test = (addr[0][23:1] != addr0[23:1]);

	reg sni_rd_pending_, sni_wr_pending_;
	wire sni_rd_pending = sni_rd_pending_ | (sni_rd_req && !old_sni_rd);
	wire sni_wr_pending = sni_wr_pending_ | (sni_wr_req && !old_sni_wr);

	wire can_start_sni =
		~rfs & ~rfs1 & (&act_age) & ( // FES: act_age, the last access's bank is precharged
			(~read[0] & ~read[1]) &
			(~write[0] & ~write[1]));

	wire sni_read_ch0 =                 // We can perform an SNI acces if:
		sni_rd_pending & ~is_sni[0] &   // A request is pending and not already in progress
		sni_addr[24] == 0 &             // ...for the channel the client interested in
		can_start_sni;                  // ...and we're currently in between requests from the CPU.

	wire sni_write_ch0 =
		sni_wr_pending & ~is_sni[0] &
		sni_addr[24] == 0 &
		can_start_sni;

	wire sni_read_ch1 =
		sni_rd_pending & ~is_sni[1] &
		sni_addr[24] == 1 &
		can_start_sni;

	wire sni_write_ch1 =
		sni_wr_pending & ~is_sni[1] &
		sni_addr[24] == 1 &
		can_start_sni;

	reg old_rd0, old_rd1, old_wr0, old_wr1, old_sni_rd, old_sni_wr;
	always @(posedge clk) begin
		if (!init_done) begin
			st_num <= 4'd8;
			read <= '{2{0}};
			write <= '{2{0}};
			is_sni <= '{2{0}};
			rfs <= 0;
			late1 <= 0; // FES
			sni_ready <= 0;
		end else begin
			if (st_num < 4'd8) st_num <= st_num + 4'd1;
			
			if (st_num == 4'd3) begin
				// We've completed a read.
				read[0] <= 0;
				is_sni[0] <= 0;
				if (!late1) begin // FES: a late channel 1 read ends at 5
					read[1] <= 0;
					is_sni[1] <= 0;
				end
				rfs <= 0;
			end
			if (st_num == 4'd5 && late1) begin // FES
				read[1] <= 0;
				is_sni[1] <= 0;
				late1 <= 0;
			end
			if (st_num == 4'd7) begin
				// We've completed a write.
				write <= '{2{0}};
				is_sni <= '{2{0}};
				// If we completed a SNI write, then set sni_ready.
				if (write[0] && is_sni[0] || write[1] && is_sni[1]) sni_ready <= 1;
			end

			if (out_read && out_sni) begin
				// If we've completed a SNI read, then set sini_ready.
				sni_ready <= 1;
			end

			if (sni_rd_pending || sni_wr_pending) begin
				sni_ready <= 0;
			end
			
			{old_rd0,old_rd1} <= {rd0,rd1};
			{old_wr0,old_wr1} <= {wr0,wr1};
			{old_sni_rd,old_sni_wr} <= {sni_rd_req,sni_wr_req};

			// If we've started an SNI request, clear the pending flag.
			if (is_sni[0] || is_sni[1]) begin
				sni_rd_pending_ <= 0;
				sni_wr_pending_ <= 0;
			end

			// If a SNI request was newly requested, set the pending flag.
			if (sni_wr_req && !old_sni_wr) begin
				sni_wr_pending_ <= 1;
				sni_rd_pending_ <= 0;
			end else if (sni_rd_req && !old_sni_rd) begin
				sni_rd_pending_ <= 1;
				sni_wr_pending_ <= 0;
			end

			// Try to start a pending SNI request.
			if (sni_write_ch0) begin
				addr[0] <= sni_addr[23:0];
				din[0] <= sni_din;
				word[0] <= sni_word;
				write[0] <= 1;
				is_sni[0] <= 1;
				st_num <= 5;
			end

			if (sni_write_ch1) begin
				addr[1] <= sni_addr[23:0];
				din[1] <= sni_din;
				word[1] <= sni_word;
				write[1] <= 1;
				is_sni[1] <= 1;
				st_num <= 5;
			end

			if (sni_read_ch0) begin
				addr[0] <= sni_addr[23:0];
				word[0] <= sni_word;
				read[0] <= 1;
				is_sni[0] <= 1;
				st_num <= 1;
			end

			if (sni_read_ch1) begin
				addr[1] <= sni_addr[23:0];
				word[1] <= sni_word;
				read[1] <= 1;
				is_sni[1] <= 1;
				st_num <= 1;
			end

			// Handle regular requests. If we started a conflicting SNI request, preempt it.
			if (wr0 && !old_wr0) begin
				if (sni_read_ch1) begin
					// A SNI read conflicts with a regular write (or vice versa)
					// because SNI cannot change the state machine timing.
					read[1] <= 0;
					is_sni[1] <= 0;
				end
				addr[0] <= addr0;
				din[0] <= din0;
				word[0] <= word0;
				read[0] <= 0;
				write[0] <= 1;
				is_sni[0] <= 0;
				st_num <= 5;
			end
			if (wr1 && !old_wr1) begin
				if (sni_read_ch0) begin
					read[0] <= 0;
					is_sni[0] <= 0;
				end
				addr[1] <= addr1;
				din[1] <= din1;
				word[1] <= word1;
				read[1] <= 0;
				write[1] <= 1;
				is_sni[1] <= 0;
				st_num <= 5;
			end
			
			if (rd0 && !old_rd0) begin
				// Make sure we don't accidentally preempt a regular write
				// that already preempted a SNI write.
				if (raw_req_test && sni_write_ch1 && !(wr1 && !old_wr1)) begin
					write[1] <= 0;
					is_sni[1] <= 0;
				end

				is_sni[0] <= 0;
				write[0] <= 0;
				addr[0] <= addr0;
				word[0] <= word0;
				read[0] <= raw_req_test;
				rfs <= ~raw_req_test & rfs1 & (act_age >= 3'd4); // FES: act_age

				if (raw_req_test || rfs1) st_num <= 1;
			end
			if (rd1 && !old_rd1) begin
				if (sni_write_ch0 && !(wr0 && !old_wr0)) begin
					write[0] <= 0;
					is_sni[0] <= 0;
				end
				addr[1] <= addr1;
				word[1] <= word1;
				read[1] <= 1;
				write[1] <= 0;
				is_sni[1] <= 0;
				late1 <= (state[0].CMD == CTRL_RAS); // FES
				st_num <= 1;
			end

			if ((wr0 && !old_wr0) || (wr1 && !old_wr1) || (rd1 && !old_rd1) || read[1] || write[0] || write[1]) begin
				rfs <= 0;
			end
		end
	end
	
	always_comb begin
		state[0] <= '0;
		if (!init_done) begin
			state[0].CMD <= init_state == STATE_START ? CTRL_RAS : 
			                init_state == STATE_CONT  ? CTRL_CAS : 
								                             CTRL_IDLE;
			state[0].RFS <= 1;
		end else begin
			// Directly test the channel 0 read/write conditions instead of
			// waiting for state 0 or 4. This reduces the latency of memory
			// access requests by one cycle since we don't have to wait for
			// the request to reach registers.
			if (rd0 && !old_rd0) begin
							state[0].CMD  <= raw_req_test ? CTRL_RAS : CTRL_IDLE;
								state[0].ADDR <= addr0[22:0];
								state[0].BANK <= {1'b0,addr0[23]};
			end else if (wr0 && !old_wr0 && !rd0) begin
							state[0].CMD  <= CTRL_RAS;
								state[0].ADDR <= addr0[22:0];
								state[0].BANK <= {1'b0,addr0[23]};
			end else if (sni_read_ch0 && !(wr1 && !old_wr1) || sni_write_ch0 && !(rd1 && !old_rd1)) begin
							// Handle SNI reads/writes on ch0 as well, because SNI should
							// not change the timing of the state machine to avoid impacting
							// regular requests.
							state[0].CMD  <= CTRL_RAS;
								state[0].ADDR <= sni_addr[22:0];
								state[0].BANK <= {1'b0,sni_addr[23]};
			end else
			case (st_num[2:0])
//				3'd0: begin state[0].CMD  <= read[0]     ? CTRL_RAS : CTRL_IDLE;
//								state[0].ADDR <= addr[0][22:0];
//								state[0].BANK <= {1'b0,addr[0][23]}; end
								
				3'd1: begin state[0].CMD  <= (read[1] && !late1) || rfs ? CTRL_RAS : CTRL_IDLE;
								state[0].ADDR <= addr[1][22:0];
								state[0].BANK <= {1'b1,addr[1][23]};
								state[0].RFS  <= rfs; end

				3'd2: begin state[0].CMD  <= read[0] && !rfs    ? CTRL_CAS : CTRL_IDLE;
								state[0].ADDR <= addr[0][22:0];
								state[0].RD   <= read[0] & ~rfs;
								state[0].SNI <= is_sni[0];
								state[0].BANK <= {1'b0,addr[0][23]}; end

				// FES: a late read activates here and reads at 5
				3'd3: begin state[0].CMD  <= read[1]           ? (late1 ? CTRL_RAS : CTRL_CAS) : CTRL_IDLE;
								state[0].ADDR <= addr[1][22:0];
								state[0].RD   <= read[1] & ~late1;
								state[0].SNI <= is_sni[1];
								state[0].BANK <= {1'b1,addr[1][23]}; end
								
				3'd4: begin state[0].CMD  <= write[0]           ? CTRL_RAS : CTRL_IDLE;
								state[0].ADDR <= addr[0][22:0];
								state[0].BANK <= {1'b0,addr[0][23]}; end
								
				3'd5: begin state[0].CMD  <= late1             ? CTRL_CAS :
								                 write[1]          ? CTRL_RAS : CTRL_IDLE;
								state[0].ADDR <= addr[1][22:0];
								state[0].RD   <= late1;
								state[0].SNI  <= late1 & is_sni[1];
								state[0].BANK <= {1'b1,addr[1][23]}; end

				3'd6: begin state[0].CMD  <= write[0]                  ? CTRL_CAS : CTRL_IDLE;
								state[0].ADDR <= addr[0][22:0];
								state[0].DATA <= word[0] ? din[0] : {2{din[0][7:0]}};
								state[0].WE   <= write[0];
								state[0].BE   <= word[0] ? 2'b11 : {addr[0][0],~addr[0][0]};
								state[0].BANK <= {1'b0,addr[0][23]}; end

				3'd7: begin state[0].CMD  <= write[1]                  ? CTRL_CAS : CTRL_IDLE;
								state[0].ADDR <= addr[1][22:0];
								state[0].DATA <= word[1] ? din[1] : {2{din[1][7:0]}};
								state[0].WE   <= write[1];
								state[0].BE   <= word[1] ? 2'b11 : {addr[1][0],~addr[1][0]};
								state[0].BANK <= {1'b1,addr[1][23]}; end
				default:;
			endcase
		end
	end
	
	always @(posedge clk) begin
		state[1] <= state[0];
		state[2] <= state[1];
		state[3] <= state[2];
		state[4] <= state[3];
	end
	
	wire [ 1:0] ctrl_cmd   = state[0].CMD;
	wire [22:1] ctrl_addr  = state[0].ADDR[22:1];
	wire [15:0] ctrl_data  = state[0].DATA;
//	wire        ctrl_rd    = state[0].RD;
	wire        ctrl_we    = state[0].WE;
	wire [ 1:0] ctrl_be    = state[0].BE;
	wire [ 1:0] ctrl_bank  = state[0].BANK;
	wire        ctrl_rfs   = state[0].RFS;
	
	wire       data_read = state[3].RD;
	wire       out_read  = state[4].RD;
//	wire       out_addr0  = state[4].ADDR[0];
	wire [1:0] out_bank  = state[4].BANK;
	wire       out_sni   = state[4].SNI;
	
	// FES: the read word comes through the shell's capture, whose registers sit
	// in the DQ pins, not from a register in the fabric. It is here from clk's
	// falling edge half a clock before out_read, and dout_buf takes it on the
	// same edge as upstream's. Upstream also showed channel 0's word one clock
	// before that, straight from the register. The clk_sys edge that uses it
	// comes a clock after dout_buf has it, so that way past dout_buf is gone.
	wire [15:0] rbuf;
	fes_sdram_capture #(.FALLING(1)) dq_capture
	(
		.capture_clock(clk_capture),
		.clock(clk),
		.SDRAM_DQ(SDRAM_DQ),
		.data(rbuf)
	);

	reg [15:0] dout_buf[2], sni_dout_buf;
	always @(posedge clk) begin
		if (out_read) begin
			if (out_sni) sni_dout_buf <= rbuf; 
			else dout_buf[out_bank[1]] <= rbuf;
		end
	end
	wire [15:0] dout_temp_0 = dout_buf[0];
	assign dout0 = addr0[0] && !word[0] ? {dout_temp_0[15:8],dout_temp_0[15:8]} : dout_temp_0;
	assign dout1 = addr1[0] && !word[1] ? {dout_buf[1][15:8],dout_buf[1][15:8]} : dout_buf[1];
	assign sni_dout = sni_addr[0] && !sni_word ? {sni_dout_buf[15:8],sni_dout_buf[15:8]} : sni_dout_buf;

	localparam CMD_NOP             = 3'b111;
	localparam CMD_ACTIVE          = 3'b011;
	localparam CMD_READ            = 3'b101;
	localparam CMD_WRITE           = 3'b100;
	localparam CMD_BURST_TERMINATE = 3'b110;
	localparam CMD_PRECHARGE       = 3'b010;
	localparam CMD_AUTO_REFRESH    = 3'b001;
	localparam CMD_LOAD_MODE       = 3'b000;
	
	// SDRAM state machines
	wire [22:1] a = ctrl_addr;
	wire [15:0] d = ctrl_data;
	wire        we = ctrl_we;
	wire  [1:0] dqm = ~ctrl_be;
	always @(posedge clk) begin
		if (ctrl_cmd == CTRL_RAS || ctrl_cmd == CTRL_CAS) SDRAM_BA <= (mode == MODE_NORMAL) ? ctrl_bank : (mode == MODE_LDM && init_ext) ? 2'b10 : 2'b00; // FES: init_ext

		// FES: a read's auto precharge would start 3 clocks (34.9 ns) after ACTIVE,
		// and the DE25's chip wants 42 ns. So a read leaves its bank open, and
		// PRECHARGE follows 4 clocks after ACTIVE. Requests are clk_sys pulses, so a
		// channel's next access is 8 clocks away and this slot is free.
		if (!(&act_age)) act_age <= act_age + 1'd1;
		if (ctrl_cmd == CTRL_RAS) act_age <= '0;
		pre_next <= {init_done && ctrl_cmd == CTRL_CAS && !we, ctrl_bank};
		if (!pre_due[2] || ctrl_cmd == CTRL_IDLE) pre_due <= pre_next;

		casex({init_done,ctrl_rfs,we,mode,ctrl_cmd})
			{3'bx0x, MODE_NORMAL, CTRL_RAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_ACTIVE,1'b0};
			{3'bx1x, MODE_NORMAL, CTRL_RAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_AUTO_REFRESH,1'b0};
			{3'b101, MODE_NORMAL, CTRL_CAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_WRITE,1'b0};
			{3'b100, MODE_NORMAL, CTRL_CAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_READ,1'b0};

			// init
			{3'bxxx,    MODE_LDM, CTRL_RAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_LOAD_MODE, 1'b0};
			{3'bxxx,    MODE_PRE, CTRL_RAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_PRECHARGE, 1'b0};
			{3'bxxx,  MODE_RESET, CTRL_RAS}: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {(reset < 14 && reset > 3) ? CMD_AUTO_REFRESH : CMD_NOP, 1'b0}; // FES: the chip wants two or more here

										   default: {SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_NOP,1'b0};
		endcase
		
		if (pre_due[2] && ctrl_cmd == CTRL_IDLE) begin // FES
			{SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE, SDRAM_nCS} <= {CMD_PRECHARGE, 1'b0};
			SDRAM_BA <= pre_due[1:0];
		end

		dq_oe <= 0; // FES
		casex({init_done,ctrl_rfs,we,mode,ctrl_cmd})
			{3'b101, MODE_NORMAL, CTRL_CAS}: begin dq_out <= d; dq_oe <= 1; end // FES
										   default: ;
		endcase

		if (mode == MODE_NORMAL) begin
			casex ({we,ctrl_cmd})
				{1'bx,CTRL_RAS}: SDRAM_A <= a[13:1];
				{1'b0,CTRL_CAS}: SDRAM_A <= {2'b00,2'b00,a[22:14]}; // FES: no auto precharge
				{1'b1,CTRL_CAS}: SDRAM_A <= {dqm  ,2'b10,a[22:14]};
				{1'bx,CTRL_IDLE}: if (pre_due[2]) SDRAM_A <= '0; // FES: PRECHARGE, one bank
			endcase;
		end
		else if (mode == MODE_LDM && ctrl_cmd == CTRL_RAS) SDRAM_A <= init_ext ? EXT_MODE : MODE; // FES
		else if (mode == MODE_PRE && ctrl_cmd == CTRL_RAS) SDRAM_A <= 13'b0010000000000;
		else SDRAM_A <= '0;
	end
	
	assign SDRAM_CKE = 1;
	assign {SDRAM_DQMH,SDRAM_DQML} = SDRAM_A[12:11];
		
`ifdef DEBUG
	assign dbg_ctrl_bank = ctrl_bank;
	assign dbg_ctrl_cmd = ctrl_cmd;
	assign dbg_ctrl_we = ctrl_we;
	assign dbg_ctrl_rfs = ctrl_rfs;
	assign dbg_data_read = data_read;
	assign dbg_out_read = out_read;
	assign dbg_out_bank = out_bank;
	
	// FES: module level, as Quartus Pro applies a block variable's initial value on every clock.
	reg [ 3: 0] cnt = '1;
	always @(posedge clk) begin
		
		if (cnt != 4'd15) cnt <= cnt + 1;
		if (ctrl_rfs) cnt <= '0;
		if (ctrl_cmd == CTRL_RAS && cnt != 4'd15) dbg_rfs2ras_time <= cnt;
	end
	
	always @(posedge clk) begin
		reg [31: 0] div_cnt;
		reg [23: 0] num_cnt;
		
		if (ctrl_rfs) num_cnt <= num_cnt + 32'd1;
		
		div_cnt <= div_cnt + 1;
		if (div_cnt == 5498180) begin
			div_cnt <= '0;
			dbg_numrfs_in_64ms <= num_cnt;
			num_cnt <= '0;
		end
	end
`endif

	altddio_out
	#(
		.extend_oe_disable("OFF"),
		.intended_device_family("Cyclone V"),
		.invert_output("OFF"),
		.lpm_hint("UNUSED"),
		.lpm_type("altddio_out"),
		.oe_reg("UNREGISTERED"),
		.power_up_high("OFF"),
		.width(1)
	)
	sdramclk_ddr
	(
		.datain_h(1'b0),
		.datain_l(1'b1),
		.outclock(clk),
		.dataout(SDRAM_CLK),
		.aclr(1'b0),
		.aset(1'b0),
		.oe(1'b1),
		.outclocken(1'b1),
		.sclr(1'b0),
		.sset(1'b0)
	);

endmodule
