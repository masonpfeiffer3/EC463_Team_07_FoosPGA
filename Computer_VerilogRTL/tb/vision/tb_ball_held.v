// =============================================================================
// tb_ball_held.v  --  test the "a player has the ball" block
// =============================================================================
//
// No pictures here: the test plays ball_track's outputs by hand. Each case
// shows a ball somewhere, then loses it (LOCKED -> COASTING -> SEARCHING), and
// checks what ball_held says.
//
// RODS: 8, every 60 px from x = 127 (centers 127, 187 ... 547). Rod 5 leans
// 13 px to the left per 256 rows, to test the slope.
//
// RUN (from Computer_VerilogRTL/)
//   iverilog -g2005 -o build/tb_bh tb/vision/tb_ball_held.v rtl/vision/ball_held.v
//   vvp build/tb_bh
// =============================================================================

`timescale 1ns / 1ps

module tb_ball_held;
    reg clk = 0;
    always #5 clk = ~clk;

    reg                resetn = 0, trk_valid = 0, meas_found = 0;
    reg          [1:0] trk_state = 0;
    reg  signed [15:0] trk_vx = 0;
    reg         [13:0] meas_x = 0, meas_y = 0;
    reg        [255:0] masks;
    reg         [63:0] slopes;
    wire               held, goal;
    wire         [2:0] held_rod;
    wire        [13:0] held_x, held_y;

    ball_held dut (
        .clk(clk), .resetn(resetn), .trk_valid(trk_valid), .trk_state(trk_state), .trk_vx(trk_vx),
        .meas_found(meas_found), .meas_x(meas_x), .meas_y(meas_y),
        .masks(masks), .mask_slopes(slopes), .goal_y0(10'd150), .goal_y1(10'd232),
        .held(held), .goal(goal), .held_rod(held_rod), .held_x(held_x), .held_y(held_y));

    integer errors = 0;
    task frame(input [1:0] st, input found);
    begin
        @(negedge clk);  trk_state = st;  meas_found = found;  trk_valid = 1;
        @(negedge clk);  trk_valid = 0;
        repeat (20) @(negedge clk);
    end
    endtask

    // show the ball at (x, y) moving at vx (px/frame x 256), then lose it
    task lose(input integer x, input integer y, input integer vx);
    begin
        meas_x = x * 16;  meas_y = y * 16;  trk_vx = vx;
        repeat (3) frame(2'd1, 1'b1);
        if (held || goal) begin $display("  FAIL: held or goal while the ball is seen"); errors = errors + 1; end
        repeat (3) frame(2'd2, 1'b0);
        repeat (2) frame(2'd0, 1'b0);
    end
    endtask

    // ex = expected held_x in px (checked within 1 px)
    task expect_out(input eh, input eg, input integer rod, input integer ex, input [8*40-1:0] what);
        integer d;
    begin
        d = held_x - ex * 16;
        if (held === eh && goal === eg && (!eh || (held_rod == rod && d <= 16 && d >= -16)))
            $display("  ok:   %0s", what);
        else begin
            $display("  FAIL: %0s (held %b goal %b rod %0d x %0d/16)", what, held, goal, held_rod, held_x);
            errors = errors + 1;
        end
    end
    endtask

    integer i;
    initial begin
        slopes = 0;
        slopes[8*4 +: 8] = -8'sd13;                      // rod 5 leans
        for (i = 0; i < 8; i = i + 1)                    // switched off ([31] = 0), but filled in
            masks[32*i +: 32] = {6'd0, 10'd138 + 10'd60 * i[9:0], 6'd0, 10'd116 + 10'd60 * i[9:0]};
        repeat (4) @(negedge clk);
        resetn = 1;

        lose(300, 100, 0);     expect_out(1, 0, 3, 300, "stopped next to rod 4");
        lose(230, 100, 2000);  expect_out(1, 0, 2, 237, "a shot stopped by rod 3");
        lose(340, 256, 0);     expect_out(1, 0, 4, 344, "leaning rod 5, at row 256");
        lose(217, 100, 0);     expect_out(0, 0, 0, 0,   "lost in the open, between rods");
        lose(545, 190, 0);     expect_out(1, 0, 7, 545, "stopped under the goalie");
        lose(545, 190, 1500);  expect_out(0, 1, 0, 0,   "shot into the right goal");
        lose(560, 190, 0);     expect_out(0, 1, 0, 0,   "last seen past the goalie: goal");
        lose(545, 100, 1500);  expect_out(1, 0, 7, 545, "same shot, but not at the goal mouth");
        lose(127, 190, -1500); expect_out(0, 1, 0, 0,   "shot into the left goal");
        lose(300, 100, 0);
        frame(2'd1, 1'b1);     expect_out(0, 0, 0, 0,   "cleared when the ball is seen again");

        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d TESTS FAILED", errors);
        $finish;
    end
endmodule
