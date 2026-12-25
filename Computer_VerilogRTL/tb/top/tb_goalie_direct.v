// =============================================================================
//  tb_goalie_direct.v  --  goalie_direct_axi (backup, no PCB) against a model
//  of the breadboard + drive
// =============================================================================
//  Breadboard model (BACKUP_DIRECT.md): STEP_N / DIR_N active-low into the
//  BSS138 stage (LOW = opto on), SRV_ON active-high into the 2N2222 on DI1.
//  Inputs are active-low through pull-ups: DO1_N LOW = DO1 conducting,
//  ESTOP_N / HOME_N / LIM_N LOW = NC contact closed.
//  Drive: counts a step on every STEP opto turn-on (STEP_N falling), DIR opto
//  on = positive, DO1 conducts READY_DELAY after SRV_ON.
//  Machine: NC home switch opens at drv_pos <= HOME_AT, far limit at >= LIM_AT.
//
//  iverilog -g2005 -o sim rtl/goalie_direct_axi.v rtl/goalie_axis_core.v \
//      rtl/goalie_profile.v rtl/goalie_step_gen.v tb/tb_goalie_direct.v && vvp sim
// =============================================================================
`timescale 1ns/1ps

module tb_goalie_direct;

    localparam ID=7'h00, CONTROL=7'h04, STATUS=7'h08, TARGET=7'h0C, VMAX=7'h10,
               VMIN=7'h14, ACCEL=7'h18, SOFT_MIN=7'h1C, SOFT_MAX=7'h20,
               POSITION=7'h24, SET_POS=7'h2C, WDOG_TIMEOUT=7'h30, WDOG_KICK=7'h34,
               FAULT_CLEAR=7'h38, STOP=7'h3C, HOME=7'h40, HOME_VEL=7'h44, HOME_POS=7'h48,
               ACT_TARGET=7'h4C, INPUTS=7'h50, OUTPUTS=7'h54, SDI_PHASE=7'h58,
               LB_ERRS=7'h5C, FRAMES=7'h64;
    // CONTROL bits
    localparam SERVO_ON=1, LIMITS_EN=64, LB_TEST=128, REQ_HOMED=256;

    localparam HOME_AT = -1200, LIM_AT = 2500, READY_DELAY_NS = 300_000;

    // ---------------- clocks ----------------
    reg clk = 0;
    always #5    clk     = ~clk;                 // 100 MHz pl_clk0
    reg aresetn = 0;

    reg  [6:0]  awaddr = 0, araddr = 0;
    reg         awvalid = 0, wvalid = 0, arvalid = 0;
    reg  [31:0] wdata = 0;
    wire        awready, wready, bvalid, arready, rvalid;
    wire [1:0]  bresp, rresp;
    wire [31:0] rdata;

    wire p_step_n, p_dir_n, p_srv_on, p_alm_clr;
    reg  estop_ok_sw = 1;                        // E-stop loop closed

    goalie_direct_axi #(.READY_TIMEOUT_CLKS(200_000), .FIXED_DELAY_CLKS(20_000)) dut (
        .s_axi_aclk(clk), .s_axi_aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .pmod_step_n(p_step_n), .pmod_dir_n(p_dir_n), .pmod_srv_on(p_srv_on), .pmod_alm_clr(p_alm_clr),
        .pmod_do1_n(!drv_ready), .pmod_estop_n(!estop_ok_sw),
        .pmod_home_n(!home_closed), .pmod_lim_n(!lim_closed)
    );

    // "pins" = what the drive's optos see, 1 = conducting, in the PCB tb's layout
    wire [31:0] pins = {15'd0, p_srv_on, 7'd0, !p_dir_n, 7'd0, !p_step_n};

    // ---------------- drive + machine model ----------------
    integer drv_pos = 0, steps_disabled = 0;
    reg     prev_step = 0, prev_dir = 0, prev_en = 0, drv_alarm = 0, home_unplugged = 0;
    real    t_rise = -1e9, t_fall = -1e9, t_dir = -1e9, t_en = 0;
    real    min_high = 1e9, min_low = 1e9, min_setup = 1e9;
    wire    drv_en    = pins[16];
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

    wire home_closed = !home_unplugged && (drv_pos > HOME_AT);
    wire lim_closed  = (drv_pos < LIM_AT);

    // ---------------- AXI tasks ----------------
    task axi_wr(input [6:0] a, input [31:0] d);
        begin
            @(negedge clk); awaddr = a; wdata = d; awvalid = 1; wvalid = 1;
            while (!awready) @(negedge clk);
            @(negedge clk); awvalid = 0; wvalid = 0;
        end
    endtask
    task axi_rd(input [6:0] a, output [31:0] d);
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

    reg [31:0] v, st;
    integer    p, p0, k, off;
    reg        ok;

    // =========================================================================
    initial begin
        if ($test$plusargs("vcd")) begin $dumpfile("tb_goalie_direct.vcd"); $dumpvars(0, tb_goalie_direct); end
        #100; @(negedge clk) aresetn = 1;

        $display("\n[T1] Power-up: pins idle, inputs sampled");
        check(p_step_n && p_dir_n && !p_srv_on && !p_alm_clr, "STEP_N/DIR_N high (optos off), SRV_ON low at start");
        axi_rd(ID, v); check(v == 32'h60A11E02, "ID register (same as the PCB build)");
        wait_us(40);
        axi_rd(STATUS, st);
        check(st[24] && st[21] && st[20], "STATUS: DIRECT build, outputs enabled, loopback reads OK");
        check(st[19] && st[16] && st[18], "inputs valid, E-stop loop closed, motor power reported");
        axi_rd(INPUTS, v);
        check(v[0] && v[4] && v[28] && !v[29] && !v[8], "INPUTS in the PCB layout: home + limit closed, E-stop OK, DO1 off");
        axi_rd(FRAMES, v); p0 = v; wait_us(100); axi_rd(FRAMES, v);
        check(v - p0 >= 9 && v - p0 <= 11, "one input sample per 10 us (FRAME_COUNT advances)");
        axi_wr(CONTROL, REQ_HOMED);

        $display("\n[T3] E-stop open at start-up");
        estop_ok_sw = 0; wait_us(60);
        axi_rd(STATUS, st);
        check(st[17] && st[22] && !st[16], "F_ESTOP latched, global halt");
        axi_wr(CONTROL, REQ_HOMED | SERVO_ON); wait_us(50);
        check(pins == 0, "E-stop open: STEP/DIR/SRV_ON pins held idle");
        estop_ok_sw = 1; wait_us(60);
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
        check(pins == 0, "within 0.5 us: STEP/DIR/SRV_ON idle (logic interlock)");
        p0 = drv_pos; wait_us(500);
        axi_rd(STATUS, st);
        check(st[17] && !st[14] && drv_pos == p0, "F_ESTOP, HOMED cleared (servo freewheeled), no steps");
        estop_ok_sw = 1; wait_us(60); axi_wr(FAULT_CLEAR, 0); wait_us(400);
        axi_wr(TARGET, 0); wait_us(500);
        check(drv_pos == p0, "after clear: targets refused until re-homed");
        axi_wr(HOME, 0); wait_settled(400, ok);
        axi_rd(STATUS, st);
        check(ok && st[14], "re-homed");
        off = drv_pos - (-800);

        $display("\n[T11] HOME with the switch unplugged (reads 'open')");
        axi_wr(TARGET, 0); wait_settled(100, ok);
        home_unplugged = 1; wait_us(60);
        p0 = drv_pos;
        axi_wr(HOME, 0); wait_us(2000);
        axi_rd(STATUS, st);
        check(st[13] && drv_pos == p0, "refused with F_LIMIT, carriage did not move");
        home_unplugged = 0; wait_us(60); axi_wr(FAULT_CLEAR, 0);

        $display("\n[T12] Drive alarm");
        wait_us(400);
        axi_wr(TARGET, 1500); wait_us(2000);
        drv_alarm = 1; wait_us(60); p0 = drv_pos; wait_us(300);
        axi_rd(STATUS, st);
        check(st[9] && !st[0] && !pins[16] && drv_pos == p0, "F_READY, EN dropped, no steps");
        drv_alarm = 0;

        $display("\n[T13] Pulse timing at the Pmod pins");
        $display("          min high %0.2f us, min low %0.2f us, min DIR setup %0.2f us",
                 min_high/1000, min_low/1000, min_setup/1000);
        check(min_high  >= 3990, "STEP pulse >= 4 us (no serializer: exact)");
        check(min_low   >= 3990, "STEP gap   >= 4 us");
        check(min_setup >= 9990, "DIR setup >= 10 us");
        check(steps_disabled == 0, "never a step while EN was off");

        $display("\n  %0d passed, %0d failed  -> %0s\n", passes, errors,
                 errors == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED");
        $finish;
    end

    initial begin #2_000_000_000; $display("TIMEOUT"); $finish; end

endmodule
