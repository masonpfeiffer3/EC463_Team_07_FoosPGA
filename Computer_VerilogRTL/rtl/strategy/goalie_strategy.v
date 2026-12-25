// =============================================================================
//  goalie_strategy.v  --  where should the goalie's centre man be?
// =============================================================================
//
//  Runs once per camera frame. When the tracker has a new result
//  (frame_valid, a 1-clock pulse), this module works out a new target y for
//  the goalie's CENTRE man and pulses target_valid when it is ready
//  (about 35 clocks later: most of that is the divider).
//
//  All positions are in the tracker's own units: camera pixels x 16
//  (trk_y = 3056 means y = 191.0 px). The settings (goal_y, goal_x, rod_x,
//  clamp) are in whole pixels, like the vision registers; they are
//  multiplied by 16 inside (a shift left by 4).
//
//  The modes, highest priority first:
//
//    HOLD       armed = 0: target = goal centre. Everything below still
//               runs, so the display can show what the goalie WOULD do.
//    CENTER     no ball (trk_state = SEARCHING) for lost_frames frames:
//               target = goal centre.
//    LOST       no ball, but not for long yet: keep the last target.
//    INTERCEPT  a shot is coming (pred_valid) and the tracker has seen the
//               ball at least twice since the last hit (trk_k >= 2):
//               move from the SHADOW point toward the predicted crossing.
//               How far depends on how sure the tracker is (trk_k):
//                   k = 2 -> 1/4 of the way, 3 -> 1/2, 4 -> 3/4, 5+ -> all
//               (early predictions are rough; see the tracker test report).
//    SHADOW     a ball, but no shot: stand on the straight line from the
//               ball to the middle of the goal, where it crosses the rod:
//
//                   shadow = goal_y + (ball_y - goal_y) * (goal_x - rod_x)
//                                                       / (goal_x - ball_x)
//
//               If the ball is level with or behind the rod: shadow = ball_y.
//
//  Then the target is clamped to goal_y +/- clamp, and (if max_step is not 0)
//  it may move at most max_step (px x 16) per frame.
//
//  goalie_model.py is the same thing in Python, number for number;
//  tb_goalie_strategy.v checks this module against it.
//
//  Mode codes (output 'mode'):  0 HOLD, 1 CENTER, 2 LOST, 3 SHADOW, 4 INTERCEPT
// =============================================================================

module goalie_strategy (
    input             clk,
    input             rst,              // synchronous, active high

    // ---- the tracker's result for this frame (held steady while we work) ----
    input             frame_valid,      // 1-clock pulse: new frame result
    input       [1:0] trk_state,        // 0 searching, 1 locked, 2 coasting
    input      [13:0] trk_x,            // ball x, px x 16
    input      [13:0] trk_y,            // ball y, px x 16
    input             pred_valid,       // a crossing prediction exists
    input      [13:0] pred_y,           // where it crosses the rod, px x 16
    input       [3:0] trk_k,            // sightings since the last hit (confidence)

    // ---- settings (from registers) ----
    input             armed,            // 0 = HOLD at the goal centre
    input       [9:0] goal_y,           // px: middle of the goal
    input       [9:0] goal_x,           // px: goal line (where the goal mouth is)
    input       [9:0] rod_x,            // px: the goalie rod
    input       [9:0] clamp,            // px: centre man may go goal_y +/- clamp
    input       [7:0] lost_frames,      // frames without a ball before CENTER
    input      [15:0] max_step,         // px x 16 per frame, 0 = no limit
    input             use_pred,         // 0 = never INTERCEPT (testing)
    input             use_shadow,       // 0 = goal centre instead of shadow (testing)

    // ---- result ----
    output reg [13:0] target,           // centre man target, px x 16
    output reg  [2:0] mode,             // see the table above
    output reg        target_valid      // 1-clock pulse: target/mode updated
);

    localparam M_HOLD = 3'd0, M_CENTER = 3'd1, M_LOST = 3'd2, M_SHADOW = 3'd3, M_INTERCEPT = 3'd4;

    // state machine steps
    localparam S_IDLE   = 3'd0,
               S_START  = 3'd1,   // latch inputs, decide what to compute
               S_DIVIDE = 3'd2,   // shadow point: one bit of the division per clock
               S_BLEND  = 3'd3,   // shadow -> prediction, by the k weight
               S_CLAMP  = 3'd4,   // goal_y +/- clamp
               S_LIMIT  = 3'd5,   // max_step per frame
               S_DONE   = 3'd6;

    reg  [2:0] step;

    // Settings in px x 16, as signed 17-bit numbers (room for negative
    // differences; the largest value, 1023 x 16, still fits).
    wire signed [16:0] gy16 = {3'b000, goal_y, 4'b0000};
    wire signed [16:0] gx16 = {3'b000, goal_x, 4'b0000};
    wire signed [16:0] rx16 = {3'b000, rod_x,  4'b0000};
    wire signed [16:0] cl16 = {3'b000, clamp,  4'b0000};

    // copies of the inputs for this frame
    reg  signed [16:0] bx, by, py;      // ball x, ball y, predicted crossing
    reg                pv, ball;        // prediction valid, ball present
    reg         [3:0]  k;

    reg  [7:0]  lost;                   // frames without a ball (stops at 255)
    reg  [2:0]  new_mode;
    reg  signed [16:0] shadow;          // shadow point
    reg  signed [16:0] want;            // target being worked out

    // ---- the divider: |num| / den, one quotient bit per clock -----------------
    //   num = (ball_y - goal_y) * (goal_x - rod_x): up to 28 bits + sign
    //   den = goal_x - ball_x (always > 0 when we get here)
    reg         [27:0] div_num;         // dividend bits still to bring down
    reg         [16:0] div_den;
    reg         [17:0] div_rem;         // running remainder
    reg         [27:0] div_q;           // quotient so far
    reg         [4:0]  div_n;           // bits left
    reg                div_neg;         // the answer is negative

    // next remainder: shift in the next dividend bit, try to subtract
    wire        [17:0] rem_shift = {div_rem[16:0], div_num[27]};
    wire               rem_fits  = (rem_shift >= {1'b0, div_den});

    // k -> weight in quarters (0 = no prediction trusted yet)
    reg  [2:0] w;
    always @(*) begin
        if (k <= 4'd1)      w = 3'd0;
        else if (k == 4'd2) w = 3'd1;
        else if (k == 4'd3) w = 3'd2;
        else if (k == 4'd4) w = 3'd3;
        else                w = 3'd4;
    end

    // helpers for S_START (combinational, from the registered copies)
    wire signed [16:0] dy    = by - gy16;                  // ball y relative to the goal centre
    wire signed [16:0] dxr   = gx16 - rx16;                // rod to goal line
    wire signed [16:0] dxb   = gx16 - bx;                  // ball to goal line
    wire signed [33:0] prod  = dy * dxr;                   // numerator of the shadow formula
    wire        [33:0] prod_abs = prod[33] ? -prod : prod;

    // helpers for S_BLEND: shadow + (pred - shadow) * w / 4  (floor, like >>> 2)
    //   (every operand is declared signed, so >>> keeps the sign)
    wire signed [16:0] diff     = py - shadow;
    wire signed [19:0] diffw    = diff * $signed({1'b0, w});
    wire signed [19:0] diffw_q  = diffw >>> 2;
    wire signed [19:0] shadow20 = {{3{shadow[16]}}, shadow};
    wire signed [19:0] blend    = shadow20 + diffw_q;

    always @(posedge clk) begin
        target_valid <= 1'b0;

        if (rst) begin
            step   <= S_IDLE;
            target <= gy16[13:0];                 // start at the goal centre
            mode   <= M_HOLD;
            lost   <= 8'd0;
            want   <= 17'sd0;
            shadow <= 17'sd0;
        end else begin
            case (step)

            // ---------------------------------------------------------------
            S_IDLE: begin
                if (frame_valid) begin
                    bx   <= {3'b000, trk_x};
                    by   <= {3'b000, trk_y};
                    py   <= {3'b000, pred_y};
                    pv   <= pred_valid;
                    k    <= trk_k;
                    ball <= (trk_state != 2'd0);
                    // count frames without a ball
                    if (trk_state == 2'd0) begin
                        if (lost != 8'd255) lost <= lost + 8'd1;
                    end else begin
                        lost <= 8'd0;
                    end
                    step <= S_START;
                end
            end

            // ---------------------------------------------------------------
            S_START: begin
                if (!ball) begin
                    // no ball: centre after a while, otherwise keep the last target
                    if (lost >= lost_frames) begin
                        new_mode <= M_CENTER;
                        want     <= gy16;
                    end else begin
                        new_mode <= M_LOST;
                        want     <= {3'b000, target};
                    end
                    step <= S_CLAMP;
                end else if (!use_shadow) begin
                    shadow <= gy16;                        // testing: no shadowing
                    step   <= S_BLEND;
                end else if (bx >= rx16 || dxr <= 0) begin
                    shadow <= by;                          // ball at/behind the rod
                    step   <= S_BLEND;
                end else begin
                    // start the division |dy * dxr| / dxb
                    div_num <= prod_abs[27:0];
                    div_den <= dxb;
                    div_rem <= 18'd0;
                    div_q   <= 28'd0;
                    div_n   <= 5'd28;
                    div_neg <= prod[33];
                    step    <= S_DIVIDE;
                end
            end

            // ---------------------------------------------------------------
            S_DIVIDE: begin
                // restoring division: one quotient bit per clock, MSB first
                if (rem_fits) div_rem <= rem_shift - {1'b0, div_den};
                else          div_rem <= rem_shift;
                div_q   <= {div_q[26:0], rem_fits};
                div_num <= {div_num[26:0], 1'b0};
                div_n   <= div_n - 5'd1;
                if (div_n == 5'd1) begin
                    // last bit: the quotient is {div_q, rem_fits}. It is at most
                    // |dy| < 2^14 (the ball is farther from the goal than the
                    // rod), so its low 15 bits are all of it.
                    if (div_neg) shadow <= gy16 - $signed({2'b00, div_q[13:0], rem_fits});
                    else         shadow <= gy16 + $signed({2'b00, div_q[13:0], rem_fits});
                    step <= S_BLEND;
                end
            end

            // ---------------------------------------------------------------
            S_BLEND: begin
                if (use_pred && pv && w != 3'd0) begin
                    new_mode <= M_INTERCEPT;
                    want     <= blend[16:0];
                end else begin
                    new_mode <= M_SHADOW;
                    want     <= shadow;
                end
                step <= S_CLAMP;
            end

            // ---------------------------------------------------------------
            S_CLAMP: begin
                if (!armed) begin
                    new_mode <= M_HOLD;
                    want     <= gy16;                      // centre is inside the clamp
                end else if (want < gy16 - cl16) begin
                    want <= gy16 - cl16;
                end else if (want > gy16 + cl16) begin
                    want <= gy16 + cl16;
                end
                step <= S_LIMIT;
            end

            // ---------------------------------------------------------------
            S_LIMIT: begin
                // at most max_step per frame (0 = no limit)
                if (max_step != 16'd0 && want - $signed({3'b000, target}) > $signed({1'b0, max_step}))
                    want <= $signed({3'b000, target}) + $signed({1'b0, max_step});
                else if (max_step != 16'd0 && $signed({3'b000, target}) - want > $signed({1'b0, max_step}))
                    want <= $signed({3'b000, target}) - $signed({1'b0, max_step});
                step <= S_DONE;
            end

            // ---------------------------------------------------------------
            S_DONE: begin
                // a target below 0 can only come from bad settings: stop at 0
                target       <= want[16] ? 14'd0 : want[13:0];
                mode         <= new_mode;
                target_valid <= 1'b1;
                step         <= S_IDLE;
            end

            default: step <= S_IDLE;
            endcase
        end
    end

endmodule
