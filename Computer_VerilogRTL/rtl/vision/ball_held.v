// =============================================================================
// ball_held.v  --  "a player has the ball" when the camera can't see it
// =============================================================================
//
// WHY
//   When a player stands on the ball (a pin, or a stop on the goalie rod), the
//   ball is completely covered. ball_track then coasts and gives up, which
//   looks the same as "there's no ball". But a ball that disappears next to a
//   rod and shows up nowhere else is still there. This block says so.
//
// HOW IT WORKS
//   It remembers where the ball was last seen. When ball_track gives up
//   (LOCKED or COASTING -> SEARCHING):
//     - goal:  last seen in a goal mouth, past the goalie rod or still rolling
//              towards the goal -> goal = 1
//     - held:  otherwise, a rod within HOLD_REACH of that spot -> held = 1,
//              with the rod's number and the likely position: on the side it
//              came from, at most HOLD_OFFSET from the rod
//     - neither: it was lost in the open
//   Both go back to 0 as soon as the ball is seen again.
//
//   The rods come from the MASK registers, also the ones that are switched off
//   (see cut_fix in ball_detect.v). One rod is checked per clock.
//
//   Positions are px x 16, speed is px/frame x 256, like everywhere else.
// =============================================================================

`timescale 1ns / 1ps

module ball_held #(
    parameter HOLD_REACH  = 26,     // a rod this close to the last sighting can hide the ball (px)
    parameter HOLD_OFFSET = 10,     // a held ball's center is at most this far from the rod (px)
    parameter GOAL_PAST   = 8,      // this far past the goalie rod = in the goal (px)
    parameter GOAL_SPEED  = 256     // rolling towards the goal at least this fast (px/frame x 256)
) (
    input             clk,
    input             resetn,           // active-LOW

    input             trk_valid,        // ball_track finished a frame
    input       [1:0] trk_state,        // 0 SEARCHING, 1 LOCKED, 2 COASTING
    input signed [15:0] trk_vx,
    input             meas_found,       // the detector saw the ball this frame
    input      [13:0] meas_x,
    input      [13:0] meas_y,

    input     [255:0] masks,            // rods, left to right: middle of [9:0] and [25:16]
    input      [63:0] mask_slopes,
    input       [9:0] goal_y0,          // goal mouth, top and bottom (px)
    input       [9:0] goal_y1,

    output reg        held,
    output reg        goal,
    output reg  [2:0] held_rod,         // 0..7, left to right
    output reg [13:0] held_x,
    output reg [13:0] held_y
);
    reg  [1:0] old_state;
    reg [13:0] last_x, last_y;          // last sighting
    reg signed [15:0] last_vx;          // speed while it was still seen

    // ---- one rod per clock: where is it at the ball's height? ----
    reg         busy;
    reg   [3:0] n;                      // rod being read (8, 9 = finishing)
    wire [31:0] m = masks[32*n[2:0] +: 32];
    wire  [7:0] s = mask_slopes[8*n[2:0] +: 8];

    reg  [10:0] mid2;                   // x0 + x1 = rod's middle x 2, at row 0
    reg signed [18:0] lean;             // slope * y (y in px)
    reg         ok;
    // px x 16:  middle x 2 x 8  +  (slope * y / 256) x 16
    wire signed [15:0] rod_x = $signed({2'b00, mid2, 3'b000}) + $signed(lean[18:4]);
    wire signed [15:0] diff  = $signed({2'b00, last_x}) - rod_x;     // + = ball right of the rod
    wire signed [15:0] gap   = diff[15] ? -diff : diff;

    reg signed [15:0] near_diff, near_dist, near_x;
    reg         [2:0] near_rod;

    // ---- the decision, once the nearest rod is known ----
    wire in_mouth = (last_y[13:4] >= goal_y0) && (last_y[13:4] <= goal_y1);
    wire goal_r   = (near_rod == 3'd7) && (near_diff >  GOAL_PAST * 16 || last_vx >  GOAL_SPEED);
    wire goal_l   = (near_rod == 3'd0) && (near_diff < -GOAL_PAST * 16 || last_vx < -GOAL_SPEED);
    wire signed [15:0] off = (near_diff >  HOLD_OFFSET * 16) ?  HOLD_OFFSET * 16 :
                             (near_diff < -HOLD_OFFSET * 16) ? -HOLD_OFFSET * 16 : near_diff;
    wire signed [15:0] hx  = near_x + off;

    always @(posedge clk) begin
        mid2 <= m[9:0] + m[25:16];
        lean <= $signed(s) * $signed({1'b0, last_y[13:4]});
        ok   <= (m[25:16] != 0) && !n[3];

        if (!resetn) begin
            old_state <= 0;  busy <= 0;  n <= 0;
            held <= 0;  goal <= 0;  held_rod <= 0;  held_x <= 0;  held_y <= 0;
            last_x <= 0;  last_y <= 0;  last_vx <= 0;
            near_dist <= 16'sh7FFF;  near_diff <= 0;  near_x <= 0;  near_rod <= 0;
        end
        else begin
            if (trk_valid) begin
                old_state <= trk_state;
                if (meas_found) begin
                    last_x <= meas_x;
                    last_y <= meas_y;
                end
                if (trk_state == 2'd1)
                    last_vx <= trk_vx;
                if (trk_state != 2'd0) begin            // the tracker has it
                    held <= 0;
                    goal <= 0;
                end
                else if (old_state != 2'd0) begin       // it just gave up: look for the rod
                    busy      <= 1;
                    n         <= 0;
                    near_dist <= 16'sh7FFF;
                end
            end
            else if (busy) begin
                n <= n + 4'd1;
                if (n != 0 && ok && gap < near_dist) begin   // (rod n - 1)
                    near_dist <= gap;
                    near_diff <= diff;
                    near_x    <= rod_x;
                    near_rod  <= n[2:0] - 3'd1;
                end
                if (n == 4'd9) begin
                    busy <= 0;
                    if (near_dist <= HOLD_REACH * 16) begin
                        if (in_mouth && (goal_r || goal_l))
                            goal <= 1;
                        else begin
                            held     <= 1;
                            held_rod <= near_rod;
                            held_x   <= hx[13:0];
                            held_y   <= last_y;
                        end
                    end
                end
            end
        end
    end
endmodule
