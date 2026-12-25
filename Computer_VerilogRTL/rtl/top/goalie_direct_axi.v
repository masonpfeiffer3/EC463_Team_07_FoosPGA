// =============================================================================
//  goalie_direct_axi.v  --  TOP (BACKUP): goalie servo driven straight from
//  the KV260 Pmod pins, no breakout PCB
// =============================================================================
//
//  Same motion core, same register map, same ID as goalie_pcb_axi, so
//  goalie.py / goalie_loop.py / Arducam_frames.py run unchanged. STATUS bit 24
//  = 1 marks this build. The '595/'165 serial chain is replaced by 8 direct
//  pins and a breadboard like the Pico 2 W bench test (BACKUP_DIRECT.md):
//
//     Pmod  KV260   pkg   dir  signal      breadboard                     pin level
//     1     J2.1    H12   out  STEP_N      BSS138 ch1 -> drive PULSE-     LOW  = opto on (pulse)
//     2     J2.3    E10   out  DIR_N       BSS138 ch2 -> drive SIGN-      LOW  = opto on
//     3     J2.5    D10   out  SRV_ON      1k -> 2N2222 -> drive DI1      HIGH = servo on
//     4     J2.7    C11   out  ALM_CLR     1k -> 2N2222 -> drive DI2      HIGH = alarm reset
//     7     J2.2    B10   in   DO1_N       drive DO1 (DO- to GND), pull-up LOW  = DO1 conducting
//     8     J2.4    E12   in   ESTOP_N     E-stop NC contact to GND        LOW  = loop closed = OK
//     9     J2.6    D11   in   HOME_N      home switch NC to GND           LOW  = clear
//     10    J2.8    B11   in   LIM_N       limit switch NC to GND          LOW  = clear
//
//  Inputs: open (pressed, unplugged, broken wire) reads HIGH through the
//  pull-up, which is the SAFE meaning for every one of them: E-stop open,
//  switch "on", drive not ready. They are mapped onto the same bit numbers as
//  the PCB's '165 input word (interfaces.md §7), so INPUTS / STATUS read
//  exactly as on the PCB.
//
//  What the PCB did in hardware and this build does in logic:
//    * OE_N interlock (E-stop cuts STEP/DIR/EN at once): here STEP, DIR and
//      SRV_ON are forced to their idle levels within 3 clocks of ESTOP_N
//      going high, before the filter, besides the latched F_ESTOP halt.
//      The E-stop's other NC contact must still cut the 48 V (goalie-mvp.md):
//      that is the real safety function; this one is the fast software side.
//    * '165 sampling + 3-frame glitch filter: here the pins go through a
//      2-FF synchroniser and are sampled every FRAME_CLKS clocks into the
//      same FILTER_DEPTH filter (default 10 us x 3 = 30 us).
//  Not available: motor-power sense (bit 29 reads "present"), loopback test
//  (always OK), SDI phase (register kept, ignored), encoder pins.
//
//  Block design: Add Module -> goalie_direct_axi. s_axi -> HPM0 FPD via
//  SmartConnect, s_axi_aclk = pl_clk0 (100 MHz). No 200 MHz clock needed.
//  Pins: constraints/goalie_direct.xdc (pull-ups on the four inputs).
//
//  REGISTER MAP: identical to goalie_pcb_axi.v (see there), plus
//    STATUS 24 = DIRECT build.  FRAME_COUNT counts input samples (10 MHz/FRAME_CLKS).
// =============================================================================

module goalie_direct_axi #(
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
    parameter SLOW_TEST          = 0,
    parameter FRAME_CLKS         = 1000   // input sample period (10 us)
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

    output reg         pmod_step_n  = 1'b1,   // idle HIGH = no current in the opto
    output reg         pmod_dir_n   = 1'b1,
    output reg         pmod_srv_on  = 1'b0,
    output reg         pmod_alm_clr = 1'b0,
    input  wire        pmod_do1_n,
    input  wire        pmod_estop_n,
    input  wire        pmod_home_n,
    input  wire        pmod_lim_n
);

    wire clk = s_axi_aclk;
    wire rst = ~s_axi_aresetn;

    localparam SW_IDX = AXIS / 2;       // HOME n / LIM n belong to axis 2n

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
    // Direct pins in: 2-FF synchroniser, then one "frame" every FRAME_CLKS
    // =========================================================================
    (* ASYNC_REG = "TRUE" *) reg [3:0] pin_s1 = 4'hF, pin_s2 = 4'hF;   // power-up = all open
    always @(posedge clk) begin
        pin_s1 <= {pmod_lim_n, pmod_home_n, pmod_estop_n, pmod_do1_n};
        pin_s2 <= pin_s1;
    end
    wire do1_on   = ~pin_s2[0];       // pin LOW = DO1 conducting
    wire estop_cl = ~pin_s2[1];       // pin LOW = E-stop loop closed = OK
    wire home_cl  = ~pin_s2[2];       // pin LOW = switch closed = clear
    wire lim_cl   = ~pin_s2[3];

    // Input word in the PCB's '165 layout (interfaces.md §7)
    reg [31:0] in_word_s;
    always @(*) begin
        in_word_s               = 32'd0;
        in_word_s[0  + SW_IDX]  = home_cl;
        in_word_s[4  + SW_IDX]  = lim_cl;
        in_word_s[8  + AXIS]    = do1_on;
        in_word_s[28]           = estop_cl;
        in_word_s[29]           = 1'b0;           // MPWR_N: no sense line, report "present"
        in_word_s[30]           = 1'b1;           // loopback: nothing to check
    end

    reg [15:0] fdiv = 0;
    reg        frame_new = 0;
    always @(posedge clk) begin
        frame_new <= 1'b0;
        if (rst) fdiv <= 0;
        else if (fdiv == FRAME_CLKS - 1) begin fdiv <= 0; frame_new <= 1'b1; end
        else fdiv <= fdiv + 1;
    end

    reg  [31:0] in_raw = 0;
    reg  [31:0] frame_cnt = 0;
    wire        lb_ok = 1'b1;
    wire [31:0] lb_errs = 32'd0;
    always @(posedge clk) begin
        if (rst) begin
            in_raw <= 0; frame_cnt <= 0;
        end else if (frame_new) begin
            in_raw    <= in_word_s;
            frame_cnt <= frame_cnt + 1;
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
    reg  [31:0] out_word = 32'd0;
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


    // ---- direct pins out ----
    // out_word keeps the PCB layout (OUTPUTS register); the pins are driven
    // from the same bits, inverted where the BSS138 stage is active-low, and
    // forced idle the moment the (synchronised, unfiltered) E-stop opens.
    wire out_en = in_valid & estop_cl;
    always @(posedge clk) begin
        pmod_step_n  <= ~(out_word[0  + AXIS] & out_en);
        pmod_dir_n   <= ~(out_word[8  + AXIS] & out_en);
        pmod_srv_on  <=   out_word[16 + AXIS] & out_en;
        pmod_alm_clr <=   out_word[29];
    end

    // =========================================================================
    // Read mux
    // =========================================================================
    wire [31:0] status = {7'd0, 1'b1, (SLOW_TEST != 0), global_halt, out_en, lb_ok, in_valid,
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
