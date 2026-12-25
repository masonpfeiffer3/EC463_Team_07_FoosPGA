// =============================================================================
//  tb_foos_goalie.v  --  foos_goalie_axi against a model of the Rev A1 PCB,
//                        fed tracker frames like vision_tracker_0
// =============================================================================
//  T1..T13: the same checks as tb_goalie_pcb.v (MANUAL mode must behave
//  exactly like goalie_pcb_axi). T14..T21: AUTO mode -- tracker frames in, on
//  a separate 190 MHz "vision" clock, the strategy moves the motor; ARM
//  heartbeat; watchdog when the frames stop; display outputs.
//  Board model (interfaces.md Rev F):
//    * 4 x '595: shift on SCLK rising, latch on STROBE rising,
//      OE_N = NAND(OUT_EN, ESTOP_OK); Hi-Z outputs read as 0 (pull-downs)
//    * 4 x '165: parallel load while STROBE low, shift on SCLK rising,
//      DS = 0, input bit 30 = QH' of the last '595
//    * SDI return path delay SDI_DELAY ns (sweepable)
//  Drive model (DSY-400RS on axis 0): counts a step on every STEP rising edge
//  at the '595 pin, DIR pin 1 = positive, DO1 conducts READY_DELAY after EN.
//  Machine: NC home switch opens at drv_pos <= HOME_AT, far limit at >= LIM_AT.
//
//  iverilog -g2005 -o sim rtl/foos_goalie_axi.v rtl/goalie_strategy.v rtl/goalie_axis_core.v \
//      rtl/goalie_profile.v rtl/goalie_step_gen.v rtl/pcb_chain_io.v tb/tb_foos_goalie.v && vvp sim
// =============================================================================
`timescale 1ns/1ps

module tb_foos_goalie;

    localparam ID=8'h00, CONTROL=8'h04, STATUS=8'h08, TARGET=8'h0C, VMAX=8'h10,
               VMIN=8'h14, ACCEL=8'h18, SOFT_MIN=8'h1C, SOFT_MAX=8'h20,
               POSITION=8'h24, SET_POS=8'h2C, WDOG_TIMEOUT=8'h30, WDOG_KICK=8'h34,
               FAULT_CLEAR=8'h38, STOP=8'h3C, HOME=8'h40, HOME_VEL=8'h44, HOME_POS=8'h48,
               ACT_TARGET=8'h4C, INPUTS=8'h50, OUTPUTS=8'h54, SDI_PHASE=8'h58,
               LB_ERRS=8'h5C, FRAMES=8'h64,
               STRAT_CTRL=8'h68, GOAL=8'h6C, ROD=8'h70, STRAT_OPT=8'h74, CAL_A=8'h78,
               CAL_B=8'h7C, CAL_C=8'h80, ARM_TIMEOUT=8'h84, HEARTBEAT=8'h88,
               STRAT_STATUS=8'h8C, STRAT_PULSES=8'h90, POS_PX=8'h94, VIS_FRAMES=8'h98, TRK_IN=8'h9C;
    // STRAT_CTRL bits
    localparam S_AUTO=1, S_ARM=2, S_PRED=4, S_SHADOW=8;
    // CONTROL bits
    localparam SERVO_ON=1, LIMITS_EN=64, LB_TEST=128, REQ_HOMED=256;

    localparam HOME_AT = -1200, LIM_AT = 2500, READY_DELAY_NS = 300_000;
    real       SDI_DELAY = 30.0;                 // ns, return-path delay

    // ---------------- clocks ----------------
    reg clk = 0, sclk200 = 0, vclk = 0;
    always #5    clk     = ~clk;                 // 100 MHz pl_clk0
    always #2.5  sclk200 = ~sclk200;             // 200 MHz pl_clk1
    always #2.63 vclk    = ~vclk;                // ~190 MHz "vision" clock (unrelated)

    // tracker outputs (vision_tracker_0), driven by task frame()
    reg         trk_valid = 0, pred_valid = 0;
    reg  [1:0]  trk_state = 0;
    reg  [13:0] trk_x = 0, trk_y = 0, pred_y = 0;
    reg  [3:0]  trk_k = 0;
    wire [13:0] disp_target, disp_pos;
    wire [2:0]  disp_mode;
    wire        disp_armed;
    reg aresetn = 0;

    reg  [7:0]  awaddr = 0, araddr = 0;
    reg         awvalid = 0, wvalid = 0, arvalid = 0;
    reg  [31:0] wdata = 0;
    wire        awready, wready, bvalid, arready, rvalid;
    wire [1:0]  bresp, rresp;
    wire [31:0] rdata;

    wire p_sclk, p_sdo, p_strobe, p_out_en, p_enc_clk, p_enc_mosi;
    reg  p_sdi = 0;

    foos_goalie_axi #(.READY_TIMEOUT_CLKS(200_000), .FIXED_DELAY_CLKS(20_000)) dut (
        .s_axi_aclk(clk), .s_axi_aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .ser_clk(sclk200),
        .vis_clk(vclk), .trk_valid(trk_valid), .trk_state(trk_state), .trk_x(trk_x), .trk_y(trk_y),
        .pred_valid(pred_valid), .pred_y(pred_y), .trk_k(trk_k),
        .disp_target(disp_target), .disp_pos(disp_pos), .disp_mode(disp_mode), .disp_armed(disp_armed),
        .pmod_sclk(p_sclk), .pmod_sdo(p_sdo), .pmod_sdi(p_sdi), .pmod_strobe(p_strobe),
        .pmod_out_en(p_out_en), .pmod_enc_clk(p_enc_clk), .pmod_enc_mosi(p_enc_mosi),
        .pmod_enc_miso(1'b0)
    );

    // ---------------- PCB model ----------------
    reg  [31:0] sr595 = 0, lat595 = 0, sr165 = 0;
    reg         estop_ok_sw = 1;                 // E-stop loop closed
    always @(posedge p_sclk)   sr595  <= {sr595[30:0], p_sdo};
    always @(posedge p_strobe) lat595 <= sr595;
    wire        oe_n = ~(p_out_en & estop_ok_sw);
    wire [31:0] pins = oe_n ? 32'd0 : lat595;    // Hi-Z -> pull-downs -> 0

    reg [31:0] field_in;                         // what the '165 inputs see
    always @(posedge p_sclk or negedge p_strobe)
        if (!p_strobe) sr165 <= field_in;
        else           sr165 <= {sr165[30:0], 1'b0};
    always @(sr165[31]) p_sdi <= #(SDI_DELAY) sr165[31];   // transport delay

    // ---------------- drive + machine model ----------------
    integer drv_pos = 0, steps_disabled = 0;
    reg     prev_step = 0, prev_dir = 0, prev_en = 0, drv_alarm = 0, home_unplugged = 0;
    real    t_rise = -1e9, t_fall = -1e9, t_dir = -1e9, t_en = 0;
    real    min_high = 1e9, min_low = 1e9, min_setup = 1e9;
    wire    drv_en    = pins[16];
    // Clocked, so it re-evaluates as time passes (a continuous assign on
    // $realtime only updates when drv_en/drv_alarm change, in some simulators).
    reg     drv_ready = 0;
    always @(posedge clk) drv_ready <= drv_en && !drv_alarm && ($realtime - t_en >= READY_DELAY_NS);

    always @(pins) begin
        if (pins[16] && !prev_en) t_en = $realtime;
        if (pins[8] != prev_dir) t_dir = $realtime;
        if (pins[0] && !prev_step) begin
            drv_pos = drv_pos + (pins[8] ? 1 : -1);
            if (!drv_en) steps_disabled = steps_disabled + 1;
            if ($realtime - t_fall < min_low)   min_low   = $realtime - t_fall;
            if ($realtime - t_dir  < min_setup) min_setup = $realtime - t_dir;
            t_rise = $realtime;
        end
        if (!pins[0] && prev_step) begin
            if ($realtime - t_rise < min_high) min_high = $realtime - t_rise;
            t_fall = $realtime;
        end
        prev_step = pins[0]; prev_dir = pins[8]; prev_en = pins[16];
    end

    always @(*) begin
        field_in      = 32'd0;
        field_in[0]   = !home_unplugged && (drv_pos > HOME_AT);  // NC: 1 = closed = clear
        field_in[4]   = (drv_pos < LIM_AT);
        field_in[8]   = drv_ready;                               // DO1 conducting
        field_in[28]  = estop_ok_sw;
        field_in[29]  = 1'b0;                                    // MPWR_N: 48 V present
        field_in[30]  = sr595[31];                               // QH' loopback
    end

    // ---------------- AXI tasks ----------------
    task axi_wr(input [7:0] a, input [31:0] d);
        begin
            @(negedge clk); awaddr = a; wdata = d; awvalid = 1; wvalid = 1;
            while (!awready) @(negedge clk);
            @(negedge clk); awvalid = 0; wvalid = 0;
        end
    endtask
    task axi_rd(input [7:0] a, output [31:0] d);
        begin
            @(negedge clk); araddr = a; arvalid = 1;
            while (!arready) @(negedge clk);
            @(negedge clk); arvalid = 0;
            while (!rvalid) @(negedge clk);
            d = rdata;
        end
    endtask

    integer errors = 0, passes = 0;
    task check(input cond, input [8*76-1:0] msg);
        begin
            if (cond) begin passes = passes + 1; $display("    PASS  %0s", msg); end
            else      begin errors = errors + 1; $display("    FAIL  %0s", msg); end
        end
    endtask

    function [31:0] vel(input real sps); vel = $rtoi(sps / 100.0e6 * 4294967296.0); endfunction
    function [31:0] acc(input real s2);  acc = $rtoi(s2 * 1024.0 / 1.0e16 * 4294967296.0); endfunction
    task wait_us(input integer us); begin #(us * 1000); end endtask

    task wait_settled(input integer max_ms, output ok);
        reg [31:0] st; integer k;
        begin
            ok = 0;
            for (k = 0; k < max_ms * 10 && !ok; k = k + 1) begin
                axi_wr(WDOG_KICK, 0); wait_us(100); axi_rd(STATUS, st);
                if (st[2] && !st[15]) ok = 1;
            end
        end
    endtask

    // one tracker frame, like vision_tracker_0: hold the outputs, pulse trk_valid
    task frame(input [1:0] s, input [13:0] x, input [13:0] y, input pv, input [13:0] py, input [3:0] kk);
        begin
            @(negedge vclk);
            trk_state = s; trk_x = x; trk_y = y; pred_valid = pv; pred_y = py; trk_k = kk;
            trk_valid = 1;
            @(negedge vclk);
            trk_valid = 0;
        end
    endtask
    // n frames, 200 us apart (faster than the real 4.8 ms, to keep the run short),
    // keeping the ARM heartbeat alive
    task frames(input integer n, input [1:0] s, input [13:0] x, input [13:0] y,
                input pv, input [13:0] py, input [3:0] kk);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                frame(s, x, y, pv, py, kk);
                axi_wr(HEARTBEAT, 0);
                wait_us(200);
            end
        end
    endtask

    // frames until the axis has arrived (at target, not moving), at most n frames
    task settle_frames(input integer n, input [1:0] s, input [13:0] x, input [13:0] y,
                       input pv, input [13:0] py, input [3:0] kk);
        integer i;
        reg [31:0] sst;
        reg done;
        begin
            done = 0;
            for (i = 0; i < n && !done; i = i + 1) begin
                frame(s, x, y, pv, py, kk);
                axi_wr(HEARTBEAT, 0);
                wait_us(200);
                axi_rd(STATUS, sst);
                if (i >= 3 && sst[2] && !sst[1]) done = 1;
            end
        end
    endtask

    // the calibration used below: goal centre = pulse 1000, 3.36 pulses per px x16
    localparam integer CA = 220201, CB = 1000, CC = 19504;
    function integer cal(input integer t16);          // px x16 -> pulses (same maths as the RTL)
        reg signed [49:0] pr;
        begin
            pr  = CA * (t16 - 191*16);
            cal = CB + (pr >>> 16);
        end
    endfunction
    integer exp_t, exp_p;

    reg [31:0] v, st;
    integer    p, p0, k, off, ph, nerr, good_lo, good_hi;
    reg        ok;

    // =========================================================================
    initial begin
        if ($test$plusargs("vcd")) begin $dumpfile("tb_foos_goalie.vcd"); $dumpvars(0, tb_foos_goalie); end
        #100; @(negedge clk) aresetn = 1;

        $display("\n[T1] Power-up and the serial link");
        check(p_out_en == 0 && pins == 0, "OUT_EN low and all '595 outputs off at start");
        axi_rd(ID, v); check(v == 32'h60A11E03, "ID register (foos_goalie_axi)");
        wait_us(20);
        axi_rd(STATUS, st);
        check(p_out_en && st[21], "OUT_EN asserted after the first frames");
        check(st[19] && st[16], "inputs valid, E-stop loop reads closed");
        axi_rd(INPUTS, v);
        check(v[0] && v[4] && v[28] && !v[29], "raw inputs: home + limit closed, E-stop OK, 48 V present");
        axi_rd(FRAMES, v); p0 = v; wait_us(175); axi_rd(FRAMES, v);
        $display("          frame rate: %0d frames in 175 us (~1.75 us/frame)", v - p0);
        check(v - p0 >= 97 && v - p0 <= 103, "~100 frames per 175 us");

        $display("\n[T2] SDI phase sweep with the loopback test (return delay %0.0f ns)", SDI_DELAY);
        axi_wr(CONTROL, REQ_HOMED | LB_TEST);
        good_lo = -1; good_hi = -1;
        for (ph = 0; ph < 24; ph = ph + 1) begin
            axi_wr(SDI_PHASE, ph); wait_us(10);
            axi_rd(FRAMES, v); p0 = v;
            axi_wr(LB_ERRS, 0);    wait_us(35);         // 20 frames
            axi_rd(LB_ERRS, v); nerr = v;
            axi_rd(FRAMES, v);
            if (v - p0 < 15) begin nerr = 99; $display("          (link stalled!)"); end
            axi_rd(INPUTS, v);
            // good = no loopback errors AND every fixed bit reads what the
            // board drives: home/limit/E-stop 1, MPWR_N/unused/SPARE_IN 0
            if (nerr == 0 && (v & 32'hBFFF_FFFF) == 32'h1000_0011) begin
                if (good_lo < 0) good_lo = ph; good_hi = ph;
            end
            $display("          phase %2d (%3d ns): %2d loopback errors, inputs %08h", ph, ph*5, nerr, v);
        end
        $display("          good window: phase %0d..%0d -> pick the middle", good_lo, good_hi);
        check(good_lo >= 0 && 9 >= good_lo && 9 <= good_hi, "default phase 9 is inside the good window");
        axi_wr(SDI_PHASE, 9); axi_wr(CONTROL, REQ_HOMED);
        wait_us(20);

        $display("\n[T3] E-stop open at start-up");
        estop_ok_sw = 0; wait_us(30);
        axi_rd(STATUS, st);
        check(st[17] && st[22] && !st[16], "F_ESTOP latched, global halt");
        axi_wr(CONTROL, REQ_HOMED | SERVO_ON); wait_us(50);
        check(pins == 0, "PCB interlock: '595 outputs Hi-Z (all off)");
        estop_ok_sw = 1; wait_us(30);
        axi_rd(STATUS, st);
        check(st[17] && !st[0], "loop closed again, but stays latched (no auto restart)");
        axi_wr(FAULT_CLEAR, 0);
        wait_us(400);
        axi_rd(STATUS, st);
        check(!st[17] && st[0] && pins[16], "FAULT_CLEAR -> EN pin high, DO1 ready, enabled");

        $display("\n[T4] Targets refused until homed");
        axi_wr(VMAX, vel(100e3)); axi_wr(VMIN, vel(2e3)); axi_wr(ACCEL, acc(2e7));
        axi_wr(TARGET, 500); wait_us(500);
        check(drv_pos == 0, "no motion");

        $display("\n[T5] Home on the switch (slow seek, 5 kHz)");
        axi_wr(HOME_VEL, vel(5e3)); axi_wr(HOME_POS, -800);
        axi_wr(HOME, 0);
        wait_settled(400, ok);
        axi_rd(STATUS, st); axi_rd(POSITION, v);
        check(ok && st[14], "HOMED");
        check($signed(v) == -800, "POSITION = HOME_POS (-800)");
        $display("          drive stopped at %0d, switch opens at <= %0d", drv_pos, HOME_AT);
        check(drv_pos <= HOME_AT && drv_pos >= HOME_AT - 1, "stopped within 1 step of the switch");
        off = drv_pos - (-800);                         // machine = DUT position + off

        $display("\n[T6] Move to 0, then 2000 (100 kHz max)");
        axi_wr(TARGET, 0);    wait_settled(100, ok);
        check(ok && drv_pos - off == 0, "at 0, drive agrees");
        axi_wr(TARGET, 2000); wait_settled(100, ok);
        axi_rd(POSITION, v);
        check(ok && $signed(v) == 2000 && drv_pos - off == 2000, "at 2000, drive received every step");

        $display("\n[T7] Tracking every 1 ms, then a reversal behind the moving goalie");
        for (k = 0; k < 20; k = k + 1) begin axi_wr(TARGET, 2000 - k*80); wait_us(1000); end
        axi_wr(TARGET, 2500); wait_us(6000);
        axi_wr(TARGET, -300); wait_settled(100, ok);
        axi_rd(POSITION, v);
        check(ok && $signed(v) == -300 && drv_pos - off == -300, "arrives exactly at -300");

        $display("\n[T8] Far limit switch with LIMITS_EN");
        axi_wr(CONTROL, REQ_HOMED | SERVO_ON | LIMITS_EN);
        axi_wr(TARGET, 9000); wait_settled(200, ok);
        axi_rd(STATUS, st);
        $display("          stopped at drive %0d, limit closes at >= %0d", drv_pos, LIM_AT);
        check(st[13], "F_LIMIT latched");
        check(drv_pos >= LIM_AT && drv_pos <= LIM_AT + 4, "stopped within a few steps of the switch");
        axi_wr(FAULT_CLEAR, 0);
        axi_wr(TARGET, 0); wait_settled(100, ok);
        check(ok && drv_pos - off == 0, "cleared, backed off the switch to 0");

        $display("\n[T9] Watchdog");
        axi_wr(WDOG_TIMEOUT, 50_000);
        axi_wr(TARGET, 1500); wait_us(3000);
        axi_rd(STATUS, st); check(st[11], "F_WDOG after 0.5 ms of silence");
        wait_us(6000); axi_rd(STATUS, st);
        check(!st[1], "ramped to a stop");
        axi_wr(FAULT_CLEAR, 0); axi_wr(WDOG_TIMEOUT, 10_000_000);

        $display("\n[T10] E-stop pressed mid-move");
        axi_wr(TARGET, -500); wait_us(2000);
        estop_ok_sw = 0; #500;
        check(pins == 0, "within 0.5 us: STEP/DIR/EN all off (hardware interlock)");
        p0 = drv_pos; wait_us(500);
        axi_rd(STATUS, st);
        check(st[17] && !st[14] && drv_pos == p0, "F_ESTOP, HOMED cleared (servo freewheeled), no steps");
        estop_ok_sw = 1; wait_us(30); axi_wr(FAULT_CLEAR, 0); wait_us(400);
        axi_wr(TARGET, 0); wait_us(500);
        check(drv_pos == p0, "after clear: targets refused until re-homed");
        axi_wr(HOME, 0); wait_settled(400, ok);
        axi_rd(STATUS, st);
        check(ok && st[14], "re-homed");
        off = drv_pos - (-800);

        $display("\n[T11] HOME with the switch unplugged (reads 'open')");
        axi_wr(TARGET, 0); wait_settled(100, ok);
        home_unplugged = 1; wait_us(20);
        p0 = drv_pos;
        axi_wr(HOME, 0); wait_us(2000);
        axi_rd(STATUS, st);
        check(st[13] && drv_pos == p0, "refused with F_LIMIT, carriage did not move");
        home_unplugged = 0; wait_us(20); axi_wr(FAULT_CLEAR, 0);

        $display("\n[T12] Drive alarm");
        wait_us(400);
        axi_wr(TARGET, 1500); wait_us(2000);
        drv_alarm = 1; wait_us(30); p0 = drv_pos; wait_us(300);
        axi_rd(STATUS, st);
        check(st[9] && !st[0] && !pins[16] && drv_pos == p0, "F_READY, EN dropped, no steps");
        drv_alarm = 0;

        $display("\n[T13] Pulse timing at the '595 pins");
        $display("          min high %0.2f us, min low %0.2f us, min DIR setup %0.2f us",
                 min_high/1000, min_low/1000, min_setup/1000);
        check(min_high  >= 3400, "STEP high >= 3.4 us (2 frames)");
        check(min_low   >= 3400, "STEP low  >= 3.4 us");
        check(min_setup >= 8000, "DIR setup >= 8 us");
        check(steps_disabled == 0, "never a step while EN was off");


        // =====================================================================
        //  AUTO mode
        // =====================================================================
        $display("\n[T14] Back to a ready, homed axis; strategy settings");
        axi_wr(FAULT_CLEAR, 0); wait_us(400);
        axi_wr(HOME, 0); wait_settled(400, ok);
        axi_rd(STATUS, st);
        check(ok && st[14] && st[0], "enabled and homed again");
        off = drv_pos - (-800);
        axi_wr(GOAL, (585 << 16) | 191); axi_wr(ROD, (32 << 16) | 555);
        axi_wr(CAL_A, CA); axi_wr(CAL_B, CB); axi_wr(CAL_C, CC);
        axi_rd(STRAT_CTRL, v);
        check(v == (S_PRED | S_SHADOW), "STRAT_CTRL resets to MANUAL, not armed, prediction + shadow on");

        $display("\n[T15] MANUAL: frames arrive, the strategy runs, the motor doesn't follow it");
        axi_wr(TARGET, 0); wait_settled(100, ok);
        axi_rd(VIS_FRAMES, v); p0 = v;
        frames(5, 1, 400*16, 150*16, 0, 0, 3);
        axi_rd(VIS_FRAMES, v);
        check(v - p0 == 5, "VIS_FRAMES counted 5 frames across the clock crossing");
        axi_rd(TRK_IN, v);
        check(v[13:0] == 150*16 && v[15:14] == 1 && v[20:17] == 3, "TRK_IN = the last frame (y, state, k)");
        axi_rd(STRAT_STATUS, v);
        check(v[18:16] == 0 && v[13:0] == 191*16, "not armed: mode HOLD, target = goal centre");
        axi_rd(POSITION, v);
        check($signed(v) == 0 && drv_pos - off == 0, "motor stayed at its MANUAL target (0)");

        $display("\n[T16] AUTO, not armed: the goalie goes to the goal centre (CAL_B)");
        axi_wr(STRAT_CTRL, S_AUTO | S_PRED | S_SHADOW);
        settle_frames(200, 1, 400*16, 150*16, 0, 0, 3);
        axi_rd(POSITION, v);
        check($signed(v) == CB && drv_pos - off == CB, "at the goal centre, 1000 pulses, drive agrees");
        axi_wr(TARGET, -400); wait_us(2000);
        axi_rd(POSITION, v);
        check($signed(v) == CB, "TARGET writes ignored in AUTO");

        $display("\n[T17] Armed, ball at (400, 150), no shot: SHADOW");
        axi_wr(STRAT_CTRL, S_AUTO | S_ARM | S_PRED | S_SHADOW);
        settle_frames(200, 1, 400*16, 150*16, 0, 0, 3);
        // shadow = goal_y + (ball_y - goal_y)(goal_x - rod_x)/(goal_x - ball_x), all x16
        exp_t = 191*16 - ((191*16 - 150*16) * (585*16 - 555*16)) / (585*16 - 400*16);
        exp_p = cal(exp_t);
        axi_rd(STRAT_STATUS, v);
        $display("          target %0d px x16 (expect %0d), mode %0d", v[13:0], exp_t, v[18:16]);
        check(v[18:16] == 3 && v[13:0] == exp_t && v[19] && v[20], "mode SHADOW, target as the formula, armed, AUTO");
        axi_rd(STRAT_PULSES, v);
        check($signed(v) == exp_p, "STRAT_PULSES = CAL_B + CAL_A * (target - centre) >>> 16");
        axi_rd(POSITION, v);
        check($signed(v) == exp_p && drv_pos - off == exp_p, "motor at the shadow point, drive agrees");

        $display("\n[T18] A shot: prediction y = 200 px, confidence k = 5 -> INTERCEPT");
        settle_frames(200, 1, 500*16, 180*16, 1, 200*16, 5);
        exp_p = cal(200*16);
        axi_rd(STRAT_STATUS, v);
        check(v[18:16] == 4 && v[13:0] == 200*16, "mode INTERCEPT, target = predicted crossing");
        axi_rd(POSITION, v);
        check($signed(v) == exp_p && drv_pos - off == exp_p, "motor at the crossing point");
        check(disp_mode == 4 && disp_target == 200*16 && disp_armed, "display outputs: mode, target, armed");
        $display("          display position %0d px x16 (target %0d)", disp_pos, 200*16);
        check(disp_pos >= 200*16 - 2 && disp_pos <= 200*16 + 2, "display position = target (CAL_C), within 2/16 px");

        $display("\n[T19] Prediction way outside the goal: clamped to centre + 32 px");
        settle_frames(200, 1, 500*16, 180*16, 1, 300*16, 6);
        axi_rd(STRAT_STATUS, v);
        check(v[13:0] == (191 + 32)*16, "target clamped to 223 px");
        axi_rd(POSITION, v);
        check($signed(v) == cal((191 + 32)*16) && drv_pos - off == cal((191 + 32)*16), "motor at the clamp");

        $display("\n[T20] Ball gone: LOST, then CENTER after lost_frames (set to 3)");
        axi_wr(STRAT_OPT, 3);
        frames(2, 0, 0, 0, 0, 0, 0);
        axi_rd(STRAT_STATUS, v);
        check(v[18:16] == 2 && v[13:0] == (191 + 32)*16, "2 frames: LOST, keeps the last target");
        settle_frames(200, 0, 0, 0, 0, 0, 0);
        axi_rd(STRAT_STATUS, v);
        axi_rd(POSITION, p);
        check(v[18:16] == 1 && $signed(p) == CB, "CENTER, motor back at the goal centre");

        $display("\n[T21] ARM heartbeat stops (Linux died): disarm, back to the centre");
        settle_frames(200, 1, 500*16, 180*16, 1, 210*16, 6);
        axi_rd(POSITION, v);
        check($signed(v) == cal(210*16), "playing: at the predicted 210 px");
        axi_wr(ARM_TIMEOUT, 100_000);                    // 1 ms
        axi_wr(HEARTBEAT, 0);
        for (k = 0; k < 120; k = k + 1) begin frame(1, 500*16, 180*16, 1, 210*16, 6); wait_us(200); end
        axi_rd(STRAT_CTRL, v); axi_rd(STRAT_STATUS, st); axi_rd(POSITION, p);
        check(!v[1] && st[18:16] == 0 && $signed(p) == CB, "ARM cleared itself, HOLD, goalie at the centre");
        axi_wr(ARM_TIMEOUT, 50_000_000);

        $display("\n[T22] Frames stop (camera dead) while AUTO: the watchdog stops the axis");
        axi_wr(STRAT_CTRL, S_AUTO | S_ARM | S_PRED | S_SHADOW);
        axi_wr(WDOG_TIMEOUT, 50_000);                    // 0.5 ms
        frames(5, 1, 500*16, 180*16, 1, 165*16, 6);       // start a move
        axi_rd(STATUS, st);
        check(!st[11], "no watchdog trip while frames arrive every 0.2 ms");
        for (k = 0; k < 5; k = k + 1) begin axi_wr(HEARTBEAT, 0); wait_us(200); end   // no frames
        axi_rd(STATUS, st);
        check(st[11], "F_WDOG 0.5 ms after the last frame");
        wait_us(8000); axi_rd(STATUS, st);
        check(!st[1], "axis ramped to a stop");
        axi_wr(FAULT_CLEAR, 0); axi_wr(WDOG_TIMEOUT, 10_000_000);
        axi_wr(STRAT_CTRL, S_PRED | S_SHADOW);           // back to MANUAL, disarmed

        $display("\n[T13b] Pulse timing over the whole run");
        check(min_high  >= 3400 && min_low >= 3400 && min_setup >= 8000 && steps_disabled == 0,
              "STEP >= 3.4 us high/low, DIR setup >= 8 us, no step while EN off");

        $display("\n  %0d passed, %0d failed  -> %0s\n", passes, errors,
                 errors == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED");
        $finish;
    end

    initial begin #4_000_000_000; $display("TIMEOUT"); $finish; end

endmodule
