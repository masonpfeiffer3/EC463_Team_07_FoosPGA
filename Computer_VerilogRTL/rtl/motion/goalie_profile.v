// =============================================================================
//  goalie_profile.v  --  decides how fast the goalie should be moving
// =============================================================================
//
//  JOB
//    From the current position, the target and the speed/acceleration limits,
//    produce a speed and a direction that reach the target as fast as allowed
//    without overshooting. goalie_step_gen turns the speed into pulses.
//
//  CONCEPT 1 -- trapezoidal motion, re-decided every tick
//    A point-to-point move ramps up at `accel`, cruises at `vmax`, and ramps
//    down to arrive at zero speed (a trapezoid; short moves become triangles).
//    We do NOT plan the whole move in advance. The goalie's target changes on
//    every camera frame, so every update tick (every 1024 clocks, ~98 kHz)
//    we simply ask:
//
//        remaining distance <= distance needed to stop ?  -> slow down
//        else, below vmax ?                               -> speed up
//        else                                             -> cruise
//
//    Physics: stopping from speed v at deceleration a takes v^2 / (2a).
//    Because the question is re-asked continuously, a new target written at
//    ANY moment is followed correctly. If it is behind the goalie, the profile
//    decelerates, reverses at zero speed and comes back.
//
//  CONCEPT 2 -- integer units, no floating point in hardware
//    vel    Q0.32 steps per clock         (same units as the step generator)
//    accel  change in vel per update tick (also Q0.32 steps/clock)
//    One tick = 2^UPDATE_SHIFT clocks. The Python driver does the conversions:
//        vel_raw   = steps_per_s   / f_clk * 2^32
//        accel_raw = steps_per_s^2 * 2^UPDATE_SHIFT / f_clk^2 * 2^32
//    Braking test in these units (cross-multiplied so there is no divider):
//        brake when  remaining * accel <= vel^2 >> (33 - UPDATE_SHIFT)
//    Two 24x24 multiplies, which map onto the FPGA's DSP slices.
//
//  CONCEPT 3 -- start/stop speed (vmin)
//    Servos can jump from rest to a few kHz of pulses instantly. Starting at,
//    and never braking below, vmin keeps the last few steps of each move
//    from crawling.
//
//  CONCEPT 4 -- pipelining
//    The multiplies take 3 register stages (30 ns). The decision is only used
//    once per 1024 clocks, so the lag is free timing margin.
// =============================================================================

module goalie_profile #(
    parameter UPDATE_SHIFT = 10
)(
    input  wire               clk,
    input  wire               rst,
    input  wire               tick,        // 1-clock strobe every 2^UPDATE_SHIFT clocks
    input  wire signed [31:0] target,
    input  wire signed [31:0] position,
    input  wire        [23:0] vmax,        // already clamped by the caller
    input  wire        [23:0] vmin,
    input  wire        [23:0] accel,
    input  wire               run,         // 1 = follow the target
    input  wire               stop_req,    // 1 = ramp down to zero and stay
    input  wire               halt,        // 1 = speed := 0 now (faults)
    output reg         [23:0] vel,         // speed magnitude
    output reg                dir_pos,     // 1 = moving toward +position
    output wire               slow_enough  // vel <= start/stop speed
);

    localparam BRAKE_SHIFT = 33 - UPDATE_SHIFT;

    // ---- stage 1: position error --------------------------------------------
    // 33 bits so (target - position) can never overflow. {x[31], x} = sign extend.
    wire signed [32:0] err     = {target[31], target} - {position[31], position};
    wire        [32:0] err_abs = err[32] ? (~err + 33'd1) : err;      // |err|
    // Saturate to 24 bits; anything that far is simply "far".
    wire        [23:0] rem_sat = (|err_abs[32:24]) ? 24'hFF_FFFF : err_abs[23:0];
    // The decel happens in discrete ticks, which travels ~N*v/2 steps more
    // than the continuous formula. That margin is vel >> BRAKE_SHIFT steps.
    wire        [23:0] v_half_tick = vel >> BRAKE_SHIFT;
    wire        [23:0] rem_eff     = (rem_sat > v_half_tick) ? (rem_sat - v_half_tick) : 24'd0;

    reg        err_zero_q, err_pos_q;
    reg [23:0] rem_eff_q;
    always @(posedge clk) begin
        err_zero_q <= (err == 33'sd0);
        err_pos_q  <= !err[32] && (err != 33'sd0);
        rem_eff_q  <= rem_eff;
    end

    // ---- stage 2: the two multiplies ----------------------------------------
    wire [47:0] vsq = vel * vel;            // 48-bit context, operands zero-extended
    reg  [47:0] lhs_q, rhs_q;
    always @(posedge clk) begin
        lhs_q <= rem_eff_q * accel;         // remaining * accel
        rhs_q <= vsq >> BRAKE_SHIFT;        // vel^2 / 2^BRAKE_SHIFT
    end

    // ---- stage 3: compare ---------------------------------------------------
    reg brake_q;
    always @(posedge clk) brake_q <= (lhs_q <= rhs_q);

    // ---- helper speeds ------------------------------------------------------
    // Start speed: vmin, but at least one tick of accel (so vmin = 0 can't
    // stall), and never more than vmax.
    wire [23:0] start_vel = (vmin > accel)     ? vmin : accel;
    wire [23:0] floor_vel = (start_vel > vmax) ? vmax : start_vel;
    // accel = 0 would make "slow down" never finish: treat it as "stop now".
    wire [23:0] dec_step  = (accel == 24'd0)   ? vel  : accel;
    wire [24:0] vel_up    = {1'b0, vel} + {1'b0, accel};   // no wrap-around

    wire target_behind = !err_zero_q && (err_pos_q != dir_pos);
    assign slow_enough = (vel <= floor_vel);
    // Reached the target, but too fast to stop dead (the target jumped to a
    // spot just ahead of a fast-moving goalie). Never slam to a halt from
    // speed: decelerate, reverse at zero, come back.
    wire overshoot = err_zero_q && !slow_enough;

    // ---- the decision, once per tick -----------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            vel     <= 24'd0;
            dir_pos <= 1'b1;
        end else if (halt) begin
            vel <= 24'd0;                 // on ANY clock: faults must not wait
        end else if (tick) begin
            if (vel == 24'd0) begin
                // Standing still: the ONLY place direction may change.
                if (run && !stop_req && !err_zero_q && (floor_vel != 24'd0)) begin
                    dir_pos <= err_pos_q;      // face the target
                    vel     <= floor_vel;      // jump to the start speed
                end
            end else begin
                if (stop_req || !run || target_behind || overshoot) begin
                    vel <= (vel > dec_step) ? (vel - dec_step) : 24'd0;   // ramp to zero
                end else if (err_zero_q) begin
                    vel <= 24'd0;              // arrived at low speed
                end else if (brake_q) begin
                    // close to target: slow down, but not below the start speed
                    if ({1'b0, vel} > {1'b0, floor_vel} + {1'b0, dec_step})
                        vel <= vel - dec_step;
                    else
                        vel <= floor_vel;
                end else if (vel < vmax) begin
                    vel <= (vel_up > {1'b0, vmax}) ? vmax : vel_up[23:0];  // speed up
                end else if (vel > vmax) begin
                    // vmax lowered mid-move: come down to the new limit
                    vel <= ({1'b0, vel} > {1'b0, vmax} + {1'b0, dec_step})
                           ? (vel - dec_step) : vmax;
                end
                // else vel == vmax: cruise
            end
        end
    end

endmodule
