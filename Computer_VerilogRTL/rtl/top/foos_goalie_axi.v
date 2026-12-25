// =============================================================================
//  foos_goalie_axi.v  --  TOP: the goalie, driven by the FPGA ball tracker
// =============================================================================
//
//  goalie_pcb_axi (motor block, bench-tested on the KV260) + goalie_strategy
//  (where the centre man should be), so the whole loop camera -> tracker ->
//  strategy -> motor runs in the FPGA. Linux only sets things up, arms it,
//  and reads status for the display.
//
//      vision_tracker_0 (vis_clk) --trk_*--> [CDC, once per frame]
//          --> goalie_strategy --target px x16--> calibration --> pulses
//          --> goalie_axis_core (same as before) --> pcb_chain_io --> Pmod
//
//  Two ways to command the motor (STRAT_CTRL bit 0, AUTO):
//    AUTO = 0  MANUAL: the TARGET register, exactly like goalie_pcb_axi, so
//              goalie.py / goalie_bringup.py (jog, cal, home) work unchanged.
//    AUTO = 1  the strategy writes the target once per camera frame. Each
//              write also kicks the watchdog: if the camera or tracker stops,
//              the watchdog stops the axis. TARGET writes are ignored.
//  ARM (STRAT_CTRL bit 1) lets the strategy play; without it the strategy
//  says HOLD (goal centre) but still runs, so the display shows what it would
//  do. ARM is a heartbeat: Linux must write STRAT_CTRL with ARM = 1, or
//  HEARTBEAT, at least every ARM_TIMEOUT clocks (reset 0.5 s), otherwise ARM
//  clears by itself and the goalie goes back to the centre. So if the Linux
//  program dies, the goalie stops playing.
//
//  Calibration (camera px -> drive pulses), written by Linux:
//    pulses = CAL_B + (CAL_A * (target - goal_y*16)) >>> 16
//      CAL_A = pulses per (px x 16), Q16.16 signed (sign = direction)
//      CAL_B = pulse position of the goal centre
//    position for the display, the other way round:
//    px x16 = goal_y*16 + (CAL_C * (POSITION - CAL_B)) >>> 16
//      CAL_C = (px x 16) per pulse, Q16.16 signed (= 2^32 / CAL_A)
//
//  Block design: Add Module -> foos_goalie_axi.
//    s_axi        -> SmartConnect on M_AXI_HPM0_FPD (0xA000_0000, 256 B)
//    s_axi_aclk   -> pl_clk0 (100 MHz)    s_axi_aresetn -> peripheral_aresetn
//    ser_clk      -> pl_clk1 (200 MHz)
//    vis_clk + trk_* -> vision_tracker_0 (its clk and its outputs; trk_k is
//                    a new vision_tracker output)
//    disp_*       -> display (optional: markers for the target and position)
//    make the 8 Pmod pins external (names in constraints/goalie_pcb.xdc)
//
//  THIRD CLOCK CROSSING (new): vision clock -> 100 MHz, once per frame.
//    On trk_valid the vision side copies the frame's result (49 bits) and
//    flips v_toggle. The toggle crosses through 3 flip-flops; when the
//    100 MHz side sees it flip, the copy has been stable for ns and stays
//    stable for a whole frame (~4.8 ms), so it is copied and handed to the
//    strategy. Same "synchronised strobe + stable data bus" as below.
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
//  REGISTER MAP (byte offsets, 32-bit, 256-byte window)
//    0x00 ID            RO  0x60A1_1E03  (goalie_pcb_axi was ...02)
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
//    ---- strategy (new) ----
//    0x68 STRAT_CTRL    RW  0 AUTO  1 ARM (heartbeat, see above)  2 USE_PRED
//                           3 USE_SHADOW                          reset 0x0C
//    0x6C GOAL          RW  [9:0] goal_y px, [25:16] goal_x px    reset 191, 585
//    0x70 ROD           RW  [9:0] rod_x px,  [25:16] clamp px     reset 555, 32
//    0x74 STRAT_OPT     RW  [7:0] lost_frames, [31:16] max_step (px x16/frame, 0 = off)
//                                                                 reset 30, 0
//    0x78 CAL_A         RW  signed Q16.16 pulses per px x16       reset 0 (no move)
//    0x7C CAL_B         RW  signed pulses at the goal centre      reset 0
//    0x80 CAL_C         RW  signed Q16.16 px x16 per pulse        reset 0
//    0x84 ARM_TIMEOUT   RW  clocks, 0 = never expires             reset 50,000,000 (0.5 s)
//    0x88 HEARTBEAT     WO  keeps ARM alive
//    0x8C STRAT_STATUS  RO  [13:0] target px x16, [18:16] mode (0 HOLD 1 CENTER
//                           2 LOST 3 SHADOW 4 INTERCEPT), 19 armed now, 20 AUTO
//    0x90 STRAT_PULSES  RO  the strategy's target in pulses (what AUTO sends)
//    0x94 POS_PX        RO  [13:0] POSITION in px x16 (via CAL_C), for the display
//    0x98 VIS_FRAMES    RO  tracker frames received
//    0x9C TRK_IN        RO  last tracker frame: [13:0] y, [15:14] state,
//                           16 pred_valid, [20:17] k, [31:21] 0
// =============================================================================

module foos_goalie_axi #(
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
    input  wire [7:0]  s_axi_awaddr,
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
    input  wire [7:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    input  wire        ser_clk,         // 200 MHz

    // ---- from vision_tracker_0, on ITS clock (once per camera frame) ----
    input  wire        vis_clk,         // vision_tracker_0/clk
    input  wire        trk_valid,       // 1-clock pulse per frame
    input  wire [1:0]  trk_state,
    input  wire [13:0] trk_x,
    input  wire [13:0] trk_y,
    input  wire        pred_valid,
    input  wire [13:0] pred_y,
    input  wire [3:0]  trk_k,

    // ---- to the display (this clock; slow-changing, sample with 2 flops) ----
    output reg  [13:0] disp_target,     // strategy target, px x 16
    output reg  [13:0] disp_pos,        // where the motor is, px x 16
    output reg  [2:0]  disp_mode,
    output reg         disp_armed,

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

    wire [5:0] wreg = s_axi_awaddr[7:2];
    wire [5:0] rreg = s_axi_araddr[7:2];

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
    // strategy registers
    wire        arm_expired;                       // ARM heartbeat missed (below)
    reg  [3:0]  s_ctrl       = 4'b1100;            // USE_SHADOW, USE_PRED on; AUTO, ARM off
    reg  [9:0]  goal_y       = 10'd191, goal_x = 10'd585;
    reg  [9:0]  rod_x        = 10'd555, clamp  = 10'd32;
    reg  [7:0]  lost_frames  = 8'd30;
    reg  [15:0] max_step     = 16'd0;
    reg  [31:0] cal_a        = 0, cal_b = 0, cal_c = 0;
    reg  [31:0] arm_timeout  = 32'd50_000_000;
    reg         arm_kick;

    always @(posedge clk) begin
        {target_wr, set_pos_wr, stop_wr, wdog_kick, fault_clear, home_wr, lb_clear} <= 7'd0;
        arm_kick <= 1'b0;
        if (rst) begin
            control <= 9'h100; target <= 0; vmax <= 0; vmin <= 0; accel <= 0;
            soft_min <= 32'h8000_0000; soft_max <= 32'h7FFF_FFFF;
            wdog_timeout <= 32'd10_000_000; set_pos_val <= 0;
            home_vel <= 0; home_pos <= 0; sdi_phase <= 5'd9; io_spare <= 2'b00;
            s_ctrl <= 4'b1100; goal_y <= 10'd191; goal_x <= 10'd585;
            rod_x <= 10'd555; clamp <= 10'd32; lost_frames <= 8'd30; max_step <= 16'd0;
            cal_a <= 0; cal_b <= 0; cal_c <= 0; arm_timeout <= 32'd50_000_000;
        end else if (arm_expired) begin
            s_ctrl[1] <= 1'b0;                     // heartbeat missed: disarm
        end else if (wr_fire) begin
            case (wreg)
            6'h01: control      <= s_axi_wdata[8:0];
            6'h03: begin target <= s_axi_wdata; target_wr <= 1'b1; end
            6'h04: vmax         <= s_axi_wdata;
            6'h05: vmin         <= s_axi_wdata;
            6'h06: accel        <= s_axi_wdata;
            6'h07: soft_min     <= s_axi_wdata;
            6'h08: soft_max     <= s_axi_wdata;
            6'h0B: begin set_pos_val <= s_axi_wdata; set_pos_wr <= 1'b1; end
            6'h0C: wdog_timeout <= s_axi_wdata;
            6'h0D: wdog_kick    <= 1'b1;
            6'h0E: fault_clear  <= 1'b1;
            6'h0F: stop_wr      <= 1'b1;
            6'h10: home_wr      <= 1'b1;
            6'h11: home_vel     <= s_axi_wdata;
            6'h12: home_pos     <= s_axi_wdata;
            6'h16: sdi_phase    <= s_axi_wdata[4:0];
            6'h17: lb_clear     <= 1'b1;
            6'h18: io_spare     <= s_axi_wdata[1:0];
            6'h1A: begin s_ctrl <= s_axi_wdata[3:0]; arm_kick <= 1'b1; end
            6'h1B: begin goal_y <= s_axi_wdata[9:0]; goal_x <= s_axi_wdata[25:16]; end
            6'h1C: begin rod_x  <= s_axi_wdata[9:0]; clamp  <= s_axi_wdata[25:16]; end
            6'h1D: begin lost_frames <= s_axi_wdata[7:0]; max_step <= s_axi_wdata[31:16]; end
            6'h1E: cal_a        <= s_axi_wdata;
            6'h1F: cal_b        <= s_axi_wdata;
            6'h20: cal_c        <= s_axi_wdata;
            6'h21: arm_timeout  <= s_axi_wdata;
            6'h22: arm_kick     <= 1'b1;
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
    // Strategy: tracker frame in (clock crossing), target out
    // =========================================================================
    wire s_auto = s_ctrl[0], s_arm = s_ctrl[1], s_use_pred = s_ctrl[2], s_use_shadow = s_ctrl[3];

    // ---- ARM heartbeat: count clocks since the last kick ----
    reg  [31:0] arm_cnt = 0;
    always @(posedge clk) begin
        if (rst || arm_kick || !s_arm) arm_cnt <= 0;
        else if (arm_cnt != 32'hFFFF_FFFF) arm_cnt <= arm_cnt + 1;
    end
    assign arm_expired = s_arm && (arm_timeout != 0) && (arm_cnt >= arm_timeout);

    // ---- vision clock side: copy the frame's result, then flip a toggle ----
    // The tracker holds its outputs for the whole frame (~4.8 ms), and we copy
    // them on trk_valid, so the copy is stable for milliseconds before the
    // 100 MHz side reads it.
    reg  [48:0] v_bundle = 0;
    reg         v_toggle = 0;
    always @(posedge vis_clk) begin
        if (trk_valid) begin
            v_bundle <= {trk_k, pred_y, pred_valid, trk_y, trk_x, trk_state};
            v_toggle <= ~v_toggle;
        end
    end

    // ---- 100 MHz side: synchronise the toggle, copy the bundle on a change ----
    (* ASYNC_REG = "TRUE" *) reg [2:0] v_sync = 0;
    reg  [48:0] t_bundle = 0;
    reg         t_new = 0;
    reg  [31:0] vis_frames = 0;
    always @(posedge clk) begin
        v_sync <= {v_sync[1:0], v_toggle};
        t_new  <= 1'b0;
        if (rst) begin
            vis_frames <= 0;
        end else if (v_sync[2] != v_sync[1]) begin
            t_bundle   <= v_bundle;                // stable for milliseconds
            t_new      <= 1'b1;
            vis_frames <= vis_frames + 1;
        end
    end
    wire [1:0]  t_state = t_bundle[1:0];
    wire [13:0] t_x     = t_bundle[15:2];
    wire [13:0] t_y     = t_bundle[29:16];
    wire        t_pv    = t_bundle[30];
    wire [13:0] t_py    = t_bundle[44:31];
    wire [3:0]  t_k     = t_bundle[48:45];

    wire [13:0] st_target;
    wire [2:0]  st_mode;
    wire        st_valid;
    goalie_strategy u_strategy (
        .clk(clk), .rst(rst),
        .frame_valid(t_new), .trk_state(t_state), .trk_x(t_x), .trk_y(t_y),
        .pred_valid(t_pv), .pred_y(t_py), .trk_k(t_k),
        .armed(s_arm), .goal_y(goal_y), .goal_x(goal_x), .rod_x(rod_x), .clamp(clamp),
        .lost_frames(lost_frames), .max_step(max_step),
        .use_pred(s_use_pred), .use_shadow(s_use_shadow),
        .target(st_target), .mode(st_mode), .target_valid(st_valid)
    );

    // ---- calibration: px x16 -> pulses (2 clocks) ----
    //   pulses = CAL_B + (CAL_A * (target - goal_y*16)) >>> 16
    wire signed [17:0] st_rel   = $signed({4'b0000, st_target}) - $signed({4'b0000, goal_y, 4'b0000});
    reg  signed [49:0] cal_prod = 0;
    reg                cal_v1 = 0, cal_v2 = 0;
    reg  signed [31:0] st_pulses = 0;
    always @(posedge clk) begin
        cal_v1 <= st_valid;
        cal_v2 <= cal_v1;
        if (st_valid) cal_prod  <= $signed(cal_a) * st_rel;
        if (cal_v1)   st_pulses <= $signed(cal_b) + $signed(cal_prod[47:16]);
    end
    // cal_v2: st_pulses is new this clock

    // ---- target to the axis: manual (TARGET register) or the strategy ----
    wire [31:0] core_target    = s_auto ? st_pulses : target;
    wire        core_target_wr = s_auto ? cal_v2    : target_wr;

    // ---- position -> px x16 for the display ----
    //   px16 = goal_y*16 + (CAL_C * (POSITION - CAL_B)) >>> 16
    reg  signed [31:0] pos_rel = 0;
    reg  signed [63:0] pos_prod = 0;
    reg  signed [31:0] pos_px  = 0;
    always @(posedge clk) begin
        pos_rel  <= position - $signed(cal_b);
        pos_prod <= $signed(cal_c) * pos_rel;
        pos_px   <= $signed({18'd0, goal_y, 4'b0000}) + $signed(pos_prod[47:16]);
    end
    wire [13:0] pos_px14 = pos_px[31] ? 14'd0 : (pos_px > 32'sd16383 ? 14'd16383 : pos_px[13:0]);

    always @(posedge clk) begin
        disp_target <= st_target;
        disp_pos    <= pos_px14;
        disp_mode   <= st_mode;
        disp_armed  <= s_arm;
    end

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
        .target_in(core_target), .target_wr(core_target_wr),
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
            6'h00: s_axi_rdata <= 32'h60A1_1E03;
            6'h01: s_axi_rdata <= {23'd0, control};
            6'h02: s_axi_rdata <= status;
            6'h03: s_axi_rdata <= target;
            6'h04: s_axi_rdata <= vmax;
            6'h05: s_axi_rdata <= vmin;
            6'h06: s_axi_rdata <= accel;
            6'h07: s_axi_rdata <= soft_min;
            6'h08: s_axi_rdata <= soft_max;
            6'h09: s_axi_rdata <= position;
            6'h0A: s_axi_rdata <= {8'd0, velocity};
            6'h0C: s_axi_rdata <= wdog_timeout;
            6'h11: s_axi_rdata <= home_vel;
            6'h12: s_axi_rdata <= home_pos;
            6'h13: s_axi_rdata <= act_target;
            6'h14: s_axi_rdata <= in_raw;
            6'h15: s_axi_rdata <= out_word;
            6'h16: s_axi_rdata <= {27'd0, sdi_phase};
            6'h17: s_axi_rdata <= lb_errs;
            6'h18: s_axi_rdata <= {30'd0, io_spare};
            6'h19: s_axi_rdata <= frame_cnt;
            6'h1A: s_axi_rdata <= {28'd0, s_ctrl};
            6'h1B: s_axi_rdata <= {6'd0, goal_x, 6'd0, goal_y};
            6'h1C: s_axi_rdata <= {6'd0, clamp, 6'd0, rod_x};
            6'h1D: s_axi_rdata <= {max_step, 8'd0, lost_frames};
            6'h1E: s_axi_rdata <= cal_a;
            6'h1F: s_axi_rdata <= cal_b;
            6'h20: s_axi_rdata <= cal_c;
            6'h21: s_axi_rdata <= arm_timeout;
            6'h23: s_axi_rdata <= {11'd0, s_auto, s_arm, st_mode, 2'b00, st_target};
            6'h24: s_axi_rdata <= st_pulses;
            6'h25: s_axi_rdata <= {18'd0, pos_px14};
            6'h26: s_axi_rdata <= vis_frames;
            6'h27: s_axi_rdata <= {11'd0, t_k, t_pv, t_state, t_y};
            default: s_axi_rdata <= 32'd0;
            endcase
        end
    end

endmodule
