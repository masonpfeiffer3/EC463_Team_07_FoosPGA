// =============================================================================
//  goalie_pcb_axi.v  --  TOP: goalie servo through the KV260 breakout PCB
// =============================================================================
//
//  Block design: Add Module -> goalie_pcb_axi.
//    s_axi        -> SmartConnect on M_AXI_HPM0_FPD
//    s_axi_aclk   -> pl_clk0 (100 MHz)    s_axi_aresetn -> peripheral_aresetn
//    ser_clk      -> pl_clk1 (200 MHz)
//    make the 8 Pmod pins external (names in constraints/goalie_pcb.xdc)
//
//  TWO CLOCK DOMAINS, AND HOW DATA CROSSES BETWEEN THEM
//
//     100 MHz (AXI, motion core)           200 MHz (serial chains)
//     -------------------------            -----------------------
//     out_word register  ---- 2-FF per bit ---->  pcb_chain_io
//     sdi_phase, test bit ---- 2-FF per bit ---->
//                         <---- frame_toggle (3-FF) + stable in_word ----
//
//  * 100 -> 200: every output bit is a slow LEVEL (a STEP edge at most every
//    ~4 us). Synchronising each bit with its own 2 flip-flops is safe; two
//    bits may cross one 200 MHz clock apart, which cannot matter because DIR
//    is set up 10 us before STEP.
//  * 200 -> 100: the 32-bit input word must arrive as ONE coherent frame, so
//    per-bit syncs are not enough. pcb_chain_io writes in_word, then flips
//    frame_toggle. The toggle crosses through 3 flip-flops; when the 100 MHz
//    side sees it flip, in_word has been stable for several clocks and will
//    stay stable for a whole frame (1.75 us), so it is safe to copy. This is
//    the standard "synchronised strobe + stable data bus" crossing.
//  ASYNC_REG marks the synchroniser flops so Vivado places them together and
//  the XDC excludes the crossing paths from normal timing.
//
//  REGISTER MAP (byte offsets, 32-bit, 128-byte window)
//    0x00 ID            RO  0x60A1_1E02
//    0x04 CONTROL       RW  0 SERVO_ON  1 DIR_INVERT  2 EN_INVERT  3 DO1_INVERT
//                           4 IGNORE_READY  5 ALM_CLR  6 LIMITS_EN
//                           7 LOOPBACK_TEST  8 REQUIRE_HOMED      reset 0x100
//    0x08 STATUS        RO  [15:0] axis (see goalie_axis_core)  16 E-stop OK now
//                           17 F_ESTOP (latched)  18 motor power present
//                           19 inputs valid  20 loopback OK  21 OUT_EN  22 global halt
//    0x0C TARGET        RW  signed steps; immediate; kicks the watchdog
//    0x10 VMAX  0x14 VMIN  0x18 ACCEL    RW  (Q0.32 steps/clk, per tick)
//    0x1C SOFT_MIN  0x20 SOFT_MAX        RW  signed steps
//    0x24 POSITION      RO  pulses sent
//    0x28 VELOCITY      RO
//    0x2C SET_POS       WO  "the carriage is here" (stopped only) -> HOMED
//    0x30 WDOG_TIMEOUT  RW  clocks, reset 10,000,000 (100 ms), 0 = off
//    0x34 WDOG_KICK     WO
//    0x38 FAULT_CLEAR   WO  axis faults + E-stop latch (if the loop is closed)
//    0x3C STOP          WO  ramp to a stop
//    0x40 HOME          WO  seek the home switch at HOME_VEL -> HOMED
//    0x44 HOME_VEL      RW
//    0x48 HOME_POS      RW  position assigned at the switch, signed steps
//    0x4C ACT_TARGET    RO  target being executed (after clamping)
//    0x50 INPUTS        RO  last raw input frame (interfaces.md §7)
//    0x54 OUTPUTS       RO  output word being sent (interfaces.md §6)
//    0x58 SDI_PHASE     RW  0..31 x 5 ns, reset 9
//    0x5C LOOPBACK_ERRS RO  frames whose loopback check failed (write = clear)
//    0x60 IO_SPARE      RW  0 CAM_TRIGGER  1 SPARE_OUT
//    0x64 FRAME_COUNT   RO  input frames received
// =============================================================================

module goalie_pcb_axi #(
    parameter AXIS               = 0,   // drive channel: 0 = goalie linear (interfaces.md §1.2)
    parameter PULSE_HIGH_CLKS    = 400,
    parameter PULSE_LOW_CLKS     = 400,
    parameter DIR_SETUP_CLKS     = 1000,
    parameter READY_TIMEOUT_CLKS = 100_000_000,
    parameter FIXED_DELAY_CLKS   = 20_000_000,
    parameter FILTER_DEPTH       = 3,   // input frames that must agree
    // SLOW_TEST = 1: bench build for a 24 MS/s USB logic analyser with no PCB.
    //   SCLK 20 MHz -> 2 MHz (frame ~16.5 us), and STEP/DIR timing scaled so
    //   every pulse still spans >= 2 frames: 40 us high, 40 us low, 100 us DIR
    //   setup -> max ~12.5 kHz steps. Never use it with the motor at speed.
    parameter SLOW_TEST          = 0
)(
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,
    input  wire [6:0]  s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [6:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    input  wire        ser_clk,         // 200 MHz

    // ---- Pmod J2 -> breakout PCB J1 ----
    output wire        pmod_sclk,
    output wire        pmod_sdo,
    input  wire        pmod_sdi,
    output wire        pmod_strobe,
    output wire        pmod_out_en,
    output wire        pmod_enc_clk,    // encoders not used in this version:
    output wire        pmod_enc_mosi,   //   held low (ENC_EN = 0 deselects all)
    input  wire        pmod_enc_miso
);

    wire clk = s_axi_aclk;
    wire rst = ~s_axi_aresetn;

    localparam SW_IDX = AXIS / 2;       // HOME n / LIM n belong to axis 2n

    localparam SCLK_HALF_E = (SLOW_TEST != 0) ? 50     : 5;
    localparam P_HIGH_E    = (SLOW_TEST != 0) ? 4000   : PULSE_HIGH_CLKS;
    localparam P_LOW_E     = (SLOW_TEST != 0) ? 4000   : PULSE_LOW_CLKS;
    localparam DIR_SETUP_E = (SLOW_TEST != 0) ? 10000  : DIR_SETUP_CLKS;

    // =========================================================================
    // AXI4-Lite handshake (one transfer at a time; WSTRB ignored)
    // =========================================================================
    wire wr_fire = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
    assign s_axi_awready = wr_fire;
    assign s_axi_wready  = wr_fire;
    assign s_axi_bresp   = 2'b00;
    always @(posedge clk)
        if (rst) s_axi_bvalid <= 1'b0; else if (wr_fire) s_axi_bvalid <= 1'b1;
        else if (s_axi_bready) s_axi_bvalid <= 1'b0;

    assign s_axi_arready = !s_axi_rvalid;
    assign s_axi_rresp   = 2'b00;
    wire rd_fire = s_axi_arvalid && s_axi_arready;
    always @(posedge clk)
        if (rst) s_axi_rvalid <= 1'b0; else if (rd_fire) s_axi_rvalid <= 1'b1;
        else if (s_axi_rready) s_axi_rvalid <= 1'b0;

    wire [4:0] wreg = s_axi_awaddr[6:2];
    wire [4:0] rreg = s_axi_araddr[6:2];

    // =========================================================================
    // Registers
    // =========================================================================
    // Initialisers = values at bitstream load, before any reset (FPGA flops
    // configure to them). Everything starts in its safe state.
    reg  [8:0]  control      = 9'h100;
    reg  [31:0] target       = 0, vmax = 0, vmin = 0, accel = 0;
    reg  [31:0] soft_min     = 32'h8000_0000, soft_max = 32'h7FFF_FFFF;
    reg  [31:0] wdog_timeout = 32'd10_000_000;
    reg  [31:0] set_pos_val  = 0, home_vel = 0, home_pos = 0;
    reg  [4:0]  sdi_phase    = 5'd9;
    reg  [1:0]  io_spare     = 2'b00;
    reg         target_wr, set_pos_wr, stop_wr, wdog_kick, fault_clear, home_wr, lb_clear;

    always @(posedge clk) begin
        {target_wr, set_pos_wr, stop_wr, wdog_kick, fault_clear, home_wr, lb_clear} <= 7'd0;
        if (rst) begin
            control <= 9'h100; target <= 0; vmax <= 0; vmin <= 0; accel <= 0;
            soft_min <= 32'h8000_0000; soft_max <= 32'h7FFF_FFFF;
            wdog_timeout <= 32'd10_000_000; set_pos_val <= 0;
            home_vel <= 0; home_pos <= 0; sdi_phase <= 5'd9; io_spare <= 2'b00;
        end else if (wr_fire) begin
            case (wreg)
            5'h01: control      <= s_axi_wdata[8:0];
            5'h03: begin target <= s_axi_wdata; target_wr <= 1'b1; end
            5'h04: vmax         <= s_axi_wdata;
            5'h05: vmin         <= s_axi_wdata;
            5'h06: accel        <= s_axi_wdata;
            5'h07: soft_min     <= s_axi_wdata;
            5'h08: soft_max     <= s_axi_wdata;
            5'h0B: begin set_pos_val <= s_axi_wdata; set_pos_wr <= 1'b1; end
            5'h0C: wdog_timeout <= s_axi_wdata;
            5'h0D: wdog_kick    <= 1'b1;
            5'h0E: fault_clear  <= 1'b1;
            5'h0F: stop_wr      <= 1'b1;
            5'h10: home_wr      <= 1'b1;
            5'h11: home_vel     <= s_axi_wdata;
            5'h12: home_pos     <= s_axi_wdata;
            5'h16: sdi_phase    <= s_axi_wdata[4:0];
            5'h17: lb_clear     <= 1'b1;
            5'h18: io_spare     <= s_axi_wdata[1:0];
            default: ;
            endcase
        end
    end

    wire c_servo_on  = control[0], c_dir_inv  = control[1], c_en_inv = control[2];
    wire c_do1_inv   = control[3], c_ign_rdy  = control[4], c_alm_clr = control[5];
    wire c_limits_en = control[6], c_lb_test  = control[7], c_req_homed = control[8];

    // =========================================================================
    // 200 MHz domain
    // =========================================================================
    // Reset: synchronise the AXI reset into ser_clk (async assert would be
    // fine too; sync keeps everything purely synchronous).
    (* ASYNC_REG = "TRUE" *) reg [1:0] srst_sync = 2'b11;
    always @(posedge ser_clk) srst_sync <= {srst_sync[0], rst};
    wire srst = srst_sync[1];

    reg  [31:0] out_word;                                   // 100 MHz, registered
    (* ASYNC_REG = "TRUE" *) reg [31:0] ow_s1 = 0, ow_s2 = 0;
    (* ASYNC_REG = "TRUE" *) reg [5:0]  cf_s1 = 0, cf_s2 = 0;   // phase + test bit
    always @(posedge ser_clk) begin
        ow_s1 <= out_word;            ow_s2 <= ow_s1;
        cf_s1 <= {c_lb_test, sdi_phase}; cf_s2 <= cf_s1;
    end

    wire [31:0] in_word_s;
    wire        lb_ok_s, ftog_s, out_en_s;

    pcb_chain_io #(.SCLK_HALF(SCLK_HALF_E)) u_chain (
        .clk(ser_clk), .rst(srst),
        .out_word(ow_s2), .sdi_phase(cf_s2[4:0]), .loopback_test(cf_s2[5]),
        .in_word(in_word_s), .loopback_ok(lb_ok_s), .frame_toggle(ftog_s),
        .out_en(out_en_s),
        .sclk(pmod_sclk), .sdo(pmod_sdo), .strobe(pmod_strobe), .sdi(pmod_sdi)
    );
    assign pmod_out_en   = out_en_s;
    assign pmod_enc_clk  = 1'b0;
    assign pmod_enc_mosi = 1'b0;

    // =========================================================================
    // Back to 100 MHz: frame strobe + stable bus
    // =========================================================================
    (* ASYNC_REG = "TRUE" *) reg [2:0] ft_sync = 0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] oe_sync = 0;
    always @(posedge clk) begin
        ft_sync <= {ft_sync[1:0], ftog_s};
        oe_sync <= {oe_sync[0], out_en_s};
    end
    wire frame_new = ft_sync[2] ^ ft_sync[1];               // one 100 MHz clock per frame

    reg  [31:0] in_raw = 0;
    reg         lb_ok  = 0;
    reg  [31:0] frame_cnt = 0, lb_errs = 0;
    always @(posedge clk) begin
        if (rst) begin
            in_raw <= 0; lb_ok <= 0; frame_cnt <= 0; lb_errs <= 0;
        end else begin
            if (frame_new) begin
                in_raw    <= in_word_s;                     // stable: safe to copy
                lb_ok     <= lb_ok_s;
                frame_cnt <= frame_cnt + 1;
            end
            if (lb_clear)                                   lb_errs <= 0;
            else if (frame_new && !lb_ok_s && c_lb_test)    lb_errs <= lb_errs + 1;
        end
    end

    // ---- glitch filter: a bit changes only when FILTER_DEPTH frames agree ----
    reg [31:0] hist [0:FILTER_DEPTH-1];
    reg [31:0] filt = 0;
    reg [3:0]  nframes = 0;
    reg        in_valid = 0;
    integer i;
    reg [31:0] all1, all0;
    always @(*) begin
        all1 = 32'hFFFF_FFFF; all0 = 32'hFFFF_FFFF;
        for (i = 0; i < FILTER_DEPTH; i = i + 1) begin
            all1 = all1 &  hist[i];
            all0 = all0 & ~hist[i];
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < FILTER_DEPTH; i = i + 1) hist[i] <= 0;
            filt <= 0; nframes <= 0; in_valid <= 0;
        end else if (frame_new) begin
            hist[0] <= in_word_s;
            for (i = 1; i < FILTER_DEPTH; i = i + 1) hist[i] <= hist[i-1];
            filt <= (filt | all1) & ~all0;
            if (nframes != FILTER_DEPTH + 1) nframes <= nframes + 1;
            in_valid <= (nframes >= FILTER_DEPTH);
        end
    end

    // ---- meaning of the input bits (interfaces.md §7) ----
    // Switches are wired normally-closed to GND: closed = 1 = normal, so
    // "carriage on the switch" (or a broken wire) reads 0.
    wire home_sw     = in_valid & ~filt[0 + SW_IDX];
    wire lim_sw      = in_valid & ~filt[4 + SW_IDX];
    wire drive_ready = in_valid & (filt[8 + AXIS] ^ c_do1_inv);   // DO1 conducting
    wire estop_ok    = filt[28];
    wire motor_pwr   = ~filt[29];                                  // MPWR_N

    // E-stop: latched, and only clears on FAULT_CLEAR once the loop is closed
    // again. Releasing the button must never restart motion by itself.
    reg f_estop = 0;
    always @(posedge clk)
        if (rst)                              f_estop <= 0;
        else if (in_valid && !estop_ok)       f_estop <= 1;
        else if (fault_clear)                 f_estop <= 0;
    // Until the inputs are valid we cannot know whether the E-stop is open,
    // so assume it is.
    wire global_halt = !in_valid || f_estop || !estop_ok;

    // =========================================================================
    // The axis
    // =========================================================================
    wire signed [31:0] position, act_target;
    wire        [23:0] velocity;
    wire        [15:0] ax_status;
    wire               ax_step, ax_dir, ax_en;

    goalie_axis_core #(
        .PULSE_HIGH_CLKS(P_HIGH_E), .PULSE_LOW_CLKS(P_LOW_E),
        .DIR_SETUP_CLKS(DIR_SETUP_E), .READY_TIMEOUT_CLKS(READY_TIMEOUT_CLKS),
        .FIXED_DELAY_CLKS(FIXED_DELAY_CLKS)
    ) u_axis (
        .clk(clk), .rst(rst),
        .servo_on_req(c_servo_on), .ignore_ready(c_ign_rdy),
        .limits_en(c_limits_en), .require_homed(c_req_homed),
        .target_in(target), .target_wr(target_wr),
        .vmax_in(vmax), .vmin_in(vmin), .accel_in(accel),
        .soft_min(soft_min), .soft_max(soft_max),
        .home_vel_in(home_vel), .home_pos(home_pos),
        .set_pos_val(set_pos_val), .set_pos_wr(set_pos_wr), .home_wr(home_wr),
        .stop_wr(stop_wr), .wdog_kick(wdog_kick), .wdog_timeout(wdog_timeout),
        .fault_clear(fault_clear),
        .global_halt(global_halt), .drive_ready(drive_ready),
        .home_sw(home_sw), .lim_sw(lim_sw),
        .step(ax_step), .dir(ax_dir), .en(ax_en),
        .position(position), .velocity(velocity), .act_target(act_target),
        .status(ax_status)
    );

    // =========================================================================
    // Output word (interfaces.md §6)
    // =========================================================================
    reg [25:0] hb = 0;                                     // ~1.5 Hz heartbeat LED
    always @(posedge clk) hb <= hb + 1;

    always @(posedge clk) begin
        out_word                <= 32'd0;                  // everything else: safe 0
        out_word[0  + AXIS]     <= ax_step;                // STEP: '595 high = opto on
        out_word[8  + AXIS]     <= ax_dir ^ c_dir_inv;     // DIR
        out_word[16 + AXIS]     <= ax_en  ^ c_en_inv;      // EN: 1 = servo on
        out_word[24]            <= io_spare[0];            // CAM_TRIGGER
        // 25..28 ENC_ADDR / ENC_EN = 0: all encoders deselected
        out_word[29]            <= c_alm_clr;              // ALM_CLR to all drives
        out_word[30]            <= io_spare[1];            // SPARE_OUT
        out_word[31]            <= hb[25];                 // STATUS_LED heartbeat
    end

    // =========================================================================
    // Read mux
    // =========================================================================
    wire [31:0] status = {8'd0, (SLOW_TEST != 0), global_halt, oe_sync[1], lb_ok, in_valid,
                          motor_pwr & in_valid, f_estop, estop_ok & in_valid, ax_status};
    always @(posedge clk) begin
        if (rd_fire) begin
            case (rreg)
            5'h00: s_axi_rdata <= 32'h60A1_1E02;
            5'h01: s_axi_rdata <= {23'd0, control};
            5'h02: s_axi_rdata <= status;
            5'h03: s_axi_rdata <= target;
            5'h04: s_axi_rdata <= vmax;
            5'h05: s_axi_rdata <= vmin;
            5'h06: s_axi_rdata <= accel;
            5'h07: s_axi_rdata <= soft_min;
            5'h08: s_axi_rdata <= soft_max;
            5'h09: s_axi_rdata <= position;
            5'h0A: s_axi_rdata <= {8'd0, velocity};
            5'h0C: s_axi_rdata <= wdog_timeout;
            5'h11: s_axi_rdata <= home_vel;
            5'h12: s_axi_rdata <= home_pos;
            5'h13: s_axi_rdata <= act_target;
            5'h14: s_axi_rdata <= in_raw;
            5'h15: s_axi_rdata <= out_word;
            5'h16: s_axi_rdata <= {27'd0, sdi_phase};
            5'h17: s_axi_rdata <= lb_errs;
            5'h18: s_axi_rdata <= {30'd0, io_spare};
            5'h19: s_axi_rdata <= frame_cnt;
            default: s_axi_rdata <= 32'd0;
            endcase
        end
    end

endmodule
