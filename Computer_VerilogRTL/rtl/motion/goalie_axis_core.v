// =============================================================================
//  goalie_axis_core.v  --  one servo axis: motion, homing, limits, faults
// =============================================================================
//
//  Follows a target that software may change at any time (every camera
//  frame) with a trapezoidal ramp, and produces LOGICAL step / dir / enable
//  bits. pcb_chain_io carries them to the drive through the breakout PCB.
//
//                target --> [clamp] --> act_target --+
//                                                    v
//          position <--+                   [ goalie_profile ] --> vel, dir
//                      |                             |
//              [ position counter ] <---- [ goalie_step_gen ] --> step, dir
//                                                    ^
//     not enabled / fault / limit / arrived -----> inhibit
//
//  SAFETY FEATURES IN HERE
//    * servo-on handshake: no pulses until the drive's DO1 says ready
//    * HOMED flag: targets are refused until the position means something
//      (set by the home-switch search or by SET_POS). Cleared whenever the
//      servo turns off, because a disabled servo freewheels (§6.2), so the
//      carriage can be pushed and the step count no longer matches reality.
//    * soft limits clamp every target; home / far-limit switches block motion
//      into them and latch a fault if hit outside a home search
//    * watchdog: no target for wdog_timeout clocks -> controlled stop
//    * global halt input (E-stop, inputs not valid yet) -> immediate stop
//
//  OPEN LOOP NOTE: `position` counts pulses SENT. The drive closes its own
//  loop on the motor encoder. Belt slip is invisible here (that is what the
//  linear encoders are for, later).
// =============================================================================

module goalie_axis_core #(
    parameter UPDATE_SHIFT       = 10,
    // Pulse timing at 100 MHz. Through the PCB every edge is quantised to a
    // ~1.75 us frame, so these must be well over one frame:
    //   4 us -> the drive sees 2-3 frames = 3.5-5.25 us. Max rate 125 kHz.
    parameter PULSE_HIGH_CLKS    = 400,
    parameter PULSE_LOW_CLKS     = 400,
    parameter DIR_SETUP_CLKS     = 1000,          // 10 us (>= 8 us at the pins)
    parameter READY_TIMEOUT_CLKS = 100_000_000,   // 1 s
    parameter FIXED_DELAY_CLKS   = 20_000_000     // 200 ms, when ignore_ready = 1
)(
    input  wire        clk,                       // 100 MHz
    input  wire        rst,

    // ---- configuration ----
    input  wire        servo_on_req,
    input  wire        ignore_ready,     // don't use DO1; wait FIXED_DELAY_CLKS
    input  wire        limits_en,        // honour the home / far-limit switches
    input  wire        require_homed,    // refuse targets until homed

    // ---- motion parameters ----
    input  wire signed [31:0] target_in,
    input  wire               target_wr,
    input  wire        [31:0] vmax_in,    // Q0.32 steps/clock
    input  wire        [31:0] vmin_in,
    input  wire        [31:0] accel_in,
    input  wire signed [31:0] soft_min,
    input  wire signed [31:0] soft_max,
    input  wire        [31:0] home_vel_in,
    input  wire signed [31:0] home_pos,   // position assigned at the home switch

    // ---- commands (1-clock pulses) ----
    input  wire signed [31:0] set_pos_val,
    input  wire               set_pos_wr,
    input  wire               home_wr,
    input  wire               stop_wr,
    input  wire               wdog_kick,
    input  wire        [31:0] wdog_timeout,
    input  wire               fault_clear,

    // ---- conditioned inputs (logical, 1 = active / healthy) ----
    input  wire        global_halt,      // E-stop latched, or inputs not valid
    input  wire        drive_ready,      // DO1 says ready
    input  wire        home_sw,          // carriage is ON the home switch
    input  wire        lim_sw,           // carriage is ON the far limit

    // ---- logical outputs ----
    output wire        step,
    output wire        dir,
    output wire        en,

    // ---- status ----
    output reg  signed [31:0] position,
    output wire        [23:0] velocity,
    output reg  signed [31:0] act_target,
    output wire        [15:0] status
);

    localparam signed [31:0] MOST_NEG = 32'sh8000_0000;

    // Fastest speed the step generator can make: 2^32 / (H + L + 1) in Q0.32.
    localparam [63:0] VEL_LIMIT_64 = 64'h1_0000_0000 / (PULSE_HIGH_CLKS + PULSE_LOW_CLKS + 1);
    localparam [23:0] VEL_LIMIT    = (VEL_LIMIT_64 > 64'h00FF_FFFF) ? 24'hFF_FFFF : VEL_LIMIT_64[23:0];

    // ---- update tick --------------------------------------------------------
    reg [UPDATE_SHIFT-1:0] tick_cnt;
    always @(posedge clk) tick_cnt <= rst ? {UPDATE_SHIFT{1'b0}} : tick_cnt + 1'b1;
    wire tick = &tick_cnt;

    // ---- clamp what software gave us ----------------------------------------
    function [23:0] clamp_v(input [31:0] v);
        clamp_v = (v > {8'd0, VEL_LIMIT}) ? VEL_LIMIT : v[23:0];
    endfunction
    wire [23:0] vmax_c   = clamp_v(vmax_in);
    wire [23:0] vmin_c   = clamp_v(vmin_in);
    wire [23:0] homev_c  = clamp_v(home_vel_in);
    wire [23:0] accel    = (|accel_in[31:24]) ? 24'hFF_FFFF : accel_in[23:0];

    wire signed [31:0] target_clamped = (target_in < soft_min) ? soft_min :
                                        (target_in > soft_max) ? soft_max : target_in;

    // =========================================================================
    // Servo-on handshake
    // =========================================================================
    reg        enabled;
    reg [31:0] on_cnt;
    reg        f_ready, f_timeout, f_wdog, f_overrun, f_limit;
    reg        homed;
    reg        stop_flag;            // STOP command in effect
    reg  [1:0] home_state;
    localparam [1:0] H_IDLE = 2'd0, H_SEEK = 2'd2;
    wire       homing = (home_state != H_IDLE);

    wire hard_fault = f_ready | f_timeout;
    assign en = servo_on_req & ~hard_fault & ~global_halt;   // logical servo-on

    always @(posedge clk) begin
        if (rst || !en) begin
            enabled <= 1'b0;
            on_cnt  <= 32'd0;
        end else if (!enabled) begin
            if (on_cnt != 32'hFFFF_FFFF) on_cnt <= on_cnt + 32'd1;
            if (ignore_ready ? (on_cnt >= FIXED_DELAY_CLKS) : drive_ready)
                enabled <= 1'b1;
        end else if (!ignore_ready && !drive_ready) begin
            enabled <= 1'b0;
        end
    end

    // =========================================================================
    // Profile / step generator wires
    // =========================================================================
    wire [23:0] prof_vel;
    wire        prof_dir, prof_slow;
    wire        sg_step, sg_dir, sg_event, sg_overrun;
    wire        stopped = (prof_vel == 24'd0);

    // A switch counts only when limits are enabled -- except the home switch
    // during a home search, which is the whole point of the search.
    wire min_active = home_sw && (limits_en || homing);
    wire max_active = lim_sw  &&  limits_en;

    // Block a step that would go further INTO an active switch (steps away
    // from it are fine, so the carriage can always back off).
    wire limit_block = sg_dir ? max_active : min_active;
    // The profile is trying to drive into an active switch.
    wire into_limit  = !stopped && (prof_dir ? max_active : (min_active && !homing));

    wire home_found  = (home_state == H_SEEK) && home_sw;

    // =========================================================================
    // Watchdog
    // =========================================================================
    reg [31:0] wd_cnt;
    wire kick = target_wr | wdog_kick | fault_clear | home_wr;
    always @(posedge clk) begin
        if (rst || kick || !enabled || homing) wd_cnt <= 32'd0;   // no kicks needed while homing
        else if (wd_cnt != 32'hFFFF_FFFF)      wd_cnt <= wd_cnt + 32'd1;
    end

    // =========================================================================
    // Latched faults
    // =========================================================================
    always @(posedge clk) begin
        if (rst || fault_clear) begin
            f_ready <= 1'b0; f_timeout <= 1'b0; f_wdog <= 1'b0;
            f_overrun <= 1'b0; f_limit <= 1'b0;
        end else begin
            if (enabled && !ignore_ready && !drive_ready)                f_ready   <= 1'b1;
            if (en && !enabled && !ignore_ready && on_cnt >= READY_TIMEOUT_CLKS) f_timeout <= 1'b1;
            if (enabled && wdog_timeout != 32'd0 && wd_cnt >= wdog_timeout)      f_wdog    <= 1'b1;
            if (sg_overrun)                                              f_overrun <= 1'b1;
            if (enabled && into_limit)                                   f_limit   <= 1'b1;
            if (home_state == H_SEEK && lim_sw && limits_en)             f_limit   <= 1'b1;
            if (enabled && home_wr && home_sw)                           f_limit   <= 1'b1;  // refused HOME
        end
    end

    // An axis fault halts this axis immediately (it is not a reason to
    // freeze anything else, so it does not touch global_halt).
    wire halt     = !enabled || f_limit;
    wire stopping = homing ? 1'b0 : (f_wdog | stop_flag);

    // =========================================================================
    // Commands, homing, targets
    // =========================================================================
    wire target_ok = target_wr && !f_wdog && !homing && (homed || !require_homed);

    always @(posedge clk) begin
        if (rst) begin
            act_target <= 32'sd0;
            stop_flag  <= 1'b0;
            home_state <= H_IDLE;
            homed      <= 1'b0;
        end else if (halt) begin
            // Not driving: target follows position so re-enabling never jumps.
            act_target <= position;
            stop_flag  <= 1'b0;
            home_state <= H_IDLE;
            // Servo off = freewheeling carriage: the position is now a guess.
            if (!enabled) homed <= 1'b0;
        end else if (home_found) begin
            act_target <= home_pos;          // position is reset below, same clock
            home_state <= H_IDLE;
            homed      <= 1'b1;
        end else if (home_wr && !home_sw) begin
            // Seek toward negative infinity at HOME_VEL until the switch opens.
            // (home_wr while already "on the switch" is refused below: an
            // unplugged NC switch reads exactly like that, and blindly
            // backing off would drive the carriage into the far end.)
            act_target <= MOST_NEG;
            home_state <= H_SEEK;
            homed      <= 1'b0;
            stop_flag  <= 1'b0;
        end else if (set_pos_wr && stopped && !homing) begin
            act_target <= set_pos_val;
            homed      <= 1'b1;              // "manual homing"
        end else if (target_ok) begin
            act_target <= target_clamped;    // the normal case, every camera frame
            stop_flag  <= 1'b0;
        end else if (stop_wr) begin
            stop_flag  <= 1'b1;
            home_state <= H_IDLE;
        end else if (stopping && stopped) begin
            act_target <= position;          // stopped: hold here, forget the target
        end
    end

    // ---- position counter ----
    always @(posedge clk) begin
        if (rst)                                     position <= 32'sd0;
        else if (home_found && !halt)                position <= home_pos;
        else if (set_pos_wr && stopped && !homing && !halt) position <= set_pos_val;
        else if (sg_event)                           position <= sg_dir ? position + 32'sd1
                                                                        : position - 32'sd1;
    end

    // =========================================================================
    // Sub-blocks
    // =========================================================================
    wire at_target = (position == act_target);
    // home_found halts the step generator in the same clock as the switch is
    // seen. The search runs slowly, so stopping dead on the switch is fine and
    // makes the zero point repeatable.
    wire inhibit   = halt || limit_block || home_found || (at_target && prof_slow);

    goalie_profile #(.UPDATE_SHIFT(UPDATE_SHIFT)) u_profile (
        .clk(clk), .rst(rst), .tick(tick),
        .target(act_target), .position(position),
        .vmax(homing ? homev_c : vmax_c), .vmin(vmin_c), .accel(accel),
        .run(enabled), .stop_req(stopping), .halt(halt || home_found),
        .vel(prof_vel), .dir_pos(prof_dir), .slow_enough(prof_slow)
    );

    goalie_step_gen #(
        .PULSE_HIGH_CLKS(PULSE_HIGH_CLKS),
        .PULSE_LOW_CLKS (PULSE_LOW_CLKS),
        .DIR_SETUP_CLKS (DIR_SETUP_CLKS)
    ) u_stepgen (
        .clk(clk), .rst(rst),
        .rate({8'd0, prof_vel}), .dir_req(prof_dir), .inhibit(inhibit),
        .step(sg_step), .dir(sg_dir), .step_event(sg_event), .overrun(sg_overrun)
    );

    assign step     = sg_step;
    assign dir      = sg_dir;
    assign velocity = prof_vel;

    assign status = {
        homing,                //  15
        homed,                 //  14
        f_limit,               //  13
        f_overrun,             //  12
        f_wdog,                //  11
        f_timeout,             //  10
        f_ready,               //   9
        stop_flag,             //   8
        lim_sw,                //   7
        home_sw,               //   6
        drive_ready,           //   5
        en,                    //   4
        prof_dir,              //   3
        at_target && stopped,  //   2
        !stopped,              //   1
        enabled                //   0
    };

endmodule
