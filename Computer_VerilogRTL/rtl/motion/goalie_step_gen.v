// =============================================================================
//  goalie_step_gen.v  --  turns a speed number into clean STEP / DIR pulses
// =============================================================================
//
//  JOB
//    Input : `rate` = how many steps per clock (a fraction), and a requested
//            direction.
//    Output: STEP pulses with a guaranteed minimum high time and low time,
//            and DIR changed only while STEP is idle, a set time before the
//            next pulse.
//
//  CONCEPT 1 -- the phase accumulator (NCO)
//    We may want 37,500 steps/s from a 100 MHz clock: 2666.67 clocks per step,
//    which no integer "count to N" divider can hit. Instead, every clock:
//
//        phase <= phase + rate;        // 32-bit, wraps at 2^32
//
//    Every carry out of bit 31 means "one step is now owed". The average step
//    rate is exactly  f_step = rate / 2^32 * f_clk , so `rate` is "steps per
//    clock x 2^32" (Q0.32 fixed point). Resolution: 100e6 / 2^32 = 0.023
//    steps/s. The error in any single step period is at most one clock and it
//    never accumulates, so the average speed and the position are exact.
//
//  CONCEPT 2 -- requesting a step vs emitting it
//    The carry only REQUESTS a step (`pending`). A small state machine EMITS
//    it as a real pulse while enforcing the drive's timing rules. Position is
//    counted from EMITTED pulses (`step_event`), so the position register
//    always equals what the drive actually received.
//
//  CONCEPT 3 -- the timing rules (from the drive's point of view)
//    * STEP held active  >= PULSE_HIGH_CLKS
//    * STEP held idle    >= PULSE_LOW_CLKS before the next pulse
//    * DIR stable        >= DIR_SETUP_CLKS before the next pulse
//    The DSY-400RS manual does not state its minimum pulse width, so the
//    defaults (2.5 us / 2.5 us / 5 us) are conservative. Shorten them only
//    after measuring.
//
//  Fastest possible rate: one step per (PULSE_HIGH + PULSE_LOW + 1) clocks.
//  goalie_axis_core clamps every speed below that.
// =============================================================================

module goalie_step_gen #(
    parameter PULSE_HIGH_CLKS = 250,     // 2.5 us at 100 MHz
    parameter PULSE_LOW_CLKS  = 250,     // 2.5 us
    parameter DIR_SETUP_CLKS  = 500      // 5.0 us
)(
    input  wire        clk,
    input  wire        rst,           // synchronous, active high
    input  wire [31:0] rate,          // Q0.32 steps per clock, 0 = stopped
    input  wire        dir_req,       // requested direction, 1 = positive
    input  wire        inhibit,       // 1 = emit nothing right now
    output reg         step,          // logical STEP (1 = pulse active)
    output reg         dir,           // logical DIR actually presented
    output reg         step_event,    // 1-clock pulse: a step was emitted
    output reg         overrun        // 1-clock pulse: a request was dropped
);

    // State encoding. Verilog-2001 has no enum, so use named localparams.
    localparam [1:0] S_IDLE  = 2'd0,   // ready for a step or a DIR change
                     S_HIGH  = 2'd1,   // STEP active, timing the high time
                     S_LOW   = 2'd2,   // STEP idle, timing the low time
                     S_SETUP = 2'd3;   // DIR just changed, timing the setup

    reg  [1:0]  state;
    reg  [15:0] timer;                 // counts down; 16 bits = up to 655 us
    reg  [31:0] phase;
    reg         pending;

    // ---- 1. phase accumulator ----------------------------------------------
    // 33-bit sum so the carry lands in bit 32.
    wire [32:0] phase_sum = {1'b0, phase} + {1'b0, rate};
    wire        carry     = phase_sum[32];

    always @(posedge clk) begin
        if (rst) phase <= 32'd0;
        else     phase <= phase_sum[31:0];   // keep the fraction, spend the carry
    end

    // ---- 2. when may things happen -----------------------------------------
    // DIR may only change in IDLE: STEP is idle and its low time has elapsed.
    wire dir_change = (state == S_IDLE) && (dir_req != dir);

    // Emit a step only in IDLE, with one pending, nothing inhibiting us, and
    // DIR already pointing the right way.
    wire emit = (state == S_IDLE) && pending && !inhibit && !dir_change;

    // `pending` is a one-deep request buffer.
    // Decision: on a direction change, throw the pending request away. We
    // cannot tell whether it belongs to the old direction or the new one, and
    // sending it the wrong way would be a real error. It costs at most one
    // step period, and the motion profile only reverses at zero speed anyway.
    always @(posedge clk) begin
        if (rst || inhibit || dir_change) begin
            // While inhibited, discard requests; otherwise a stale request
            // would fire the instant the inhibit lifts (one step too many).
            pending <= 1'b0;
            overrun <= 1'b0;
        end else begin
            pending <= carry | (pending & ~emit);
            // A new carry while one is still waiting = requested speed is
            // too high for the pulse timing. Dropped, but flagged.
            overrun <= carry & pending & ~emit;
        end
    end

    // ---- 3. pulse-shaping state machine -------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state      <= S_IDLE;
            timer      <= 16'd0;
            step       <= 1'b0;
            dir        <= 1'b1;
            step_event <= 1'b0;
        end else begin
            step_event <= 1'b0;                      // default: no event

            case (state)
            S_IDLE: begin
                if (emit) begin
                    step       <= 1'b1;               // pulse starts
                    step_event <= 1'b1;               // tell the position counter
                    timer      <= PULSE_HIGH_CLKS - 1; // -1: this clock counts
                    state      <= S_HIGH;
                end else if (dir_change) begin
                    dir   <= dir_req;
                    timer <= DIR_SETUP_CLKS - 1;
                    state <= S_SETUP;
                end
            end
            S_HIGH: begin
                if (timer == 16'd0) begin
                    step  <= 1'b0;                    // pulse ends
                    timer <= PULSE_LOW_CLKS - 1;
                    state <= S_LOW;
                end else timer <= timer - 16'd1;
            end
            S_LOW: begin
                if (timer == 16'd0) state <= S_IDLE;
                else                timer <= timer - 16'd1;
            end
            S_SETUP: begin
                if (timer == 16'd0) state <= S_IDLE;
                else                timer <= timer - 16'd1;
            end
            default: state <= S_IDLE;
            endcase
        end
    end

endmodule
