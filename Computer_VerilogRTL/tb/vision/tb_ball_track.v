`timescale 1ns / 1ps
// =============================================================================
// tb_ball_track.v -- directed tests for ball_track.v (v5)
//
//   Feeds made-up measurements, one per "frame", straight into ball_track
//   (no camera, no detector) and checks what it does. Each test prints
//   PASS or FAIL; the last line says how many failed.
//
//   Run (from hw/):
//     iverilog -g2005 -o build/tb_bt tb/vision/tb_ball_track.v rtl/vision/ball_track.v
//     vvp build/tb_bt
//
//   The table used here: side walls y = 70 and 312, end walls x = 106 and
//   578, goalie rod at x = 555 (like the real table in the photos).
// =============================================================================
module tb_ball_track;

    reg clk = 0;
    always #2.5 clk = ~clk;          // 200 MHz
    reg rst = 1;

    // ---- measurement in (I2) ----
    reg         meas_valid = 0, meas_found = 0, meas_partial = 0;
    reg  [13:0] meas_x = 0, meas_y = 0;
    reg  [11:0] meas_n = 0;
    reg  [15:0] meas_frame = 0;

    // ---- settings ----
    reg   [7:0] alpha = 128, beta = 32, win_half = 24, coast_max = 15, hit = 12;
    reg   [9:0] rod_x = 555, wall_top = 70, wall_bot = 312, wall_l = 106, wall_r = 578;
    reg   [9:0] ball_area = 160;

    // ---- outputs ----
    wire  [9:0] win_x0, win_x1, win_y0, win_y1;
    wire        win_all, trk_valid, pred_valid, evt_bounce, evt_hit;
    wire  [1:0] trk_state;
    wire [13:0] trk_x, trk_y, pred_y;
    wire signed [15:0] trk_vx, trk_vy;
    wire [11:0] pred_frames;
    wire [15:0] trk_frame;
    wire  [3:0] trk_k;
    wire  [4:0] trk_gap;

    ball_track dut (
        .pix_clk(clk), .rst(rst),
        .meas_valid(meas_valid), .meas_found(meas_found), .meas_x(meas_x), .meas_y(meas_y),
        .meas_n(meas_n), .meas_partial(meas_partial), .meas_frame(meas_frame),
        .trk_alpha(alpha), .trk_beta(beta), .trk_rod_x(rod_x),
        .trk_wall_top(wall_top), .trk_wall_bot(wall_bot),
        .trk_wall_left(wall_l), .trk_wall_right(wall_r),
        .trk_win_half(win_half), .trk_coast_max(coast_max), .trk_hit_thresh(hit),
        .ball_area(ball_area),
        .win_x0(win_x0), .win_x1(win_x1), .win_y0(win_y0), .win_y1(win_y1), .win_all(win_all),
        .trk_valid(trk_valid), .trk_state(trk_state), .trk_x(trk_x), .trk_y(trk_y),
        .trk_vx(trk_vx), .trk_vy(trk_vy), .pred_valid(pred_valid), .pred_y(pred_y),
        .pred_frames(pred_frames), .evt_bounce(evt_bounce), .evt_hit(evt_hit),
        .trk_frame(trk_frame), .trk_k(trk_k), .trk_gap(trk_gap)
    );

    // ---- helpers ----
    integer fails = 0;
    integer clocks, max_clocks = 0;

    // values as plain numbers (px, px/frame)
    real tx, ty, tvx, tvy, py;
    always @(*) begin
        tx  = trk_x / 16.0;
        ty  = trk_y / 16.0;
        tvx = trk_vx / 256.0;
        tvy = trk_vy / 256.0;
        py  = pred_y / 16.0;
    end

    // One frame: send a measurement (found = 0: ball not seen), wait for the answer
    task frame;
        input       found;
        input real  x, y;
        input [11:0] n;
        input       partial;
        begin
            @(posedge clk);
            meas_valid   <= 1;
            meas_found   <= found;
            meas_x       <= found ? $rtoi(x * 16.0 + 0.5) : 14'd0;
            meas_y       <= found ? $rtoi(y * 16.0 + 0.5) : 14'd0;
            meas_n       <= found ? n : 12'd0;
            meas_partial <= partial;
            meas_frame   <= meas_frame + 1;
            @(posedge clk);
            meas_valid <= 0;
            clocks = 1;
            while (!trk_valid) begin
                @(posedge clk);
                clocks = clocks + 1;
            end
            if (clocks > max_clocks) max_clocks = clocks;
            @(posedge clk);
        end
    endtask

    task check;
        input        ok;
        input [8*60-1:0] what;
        begin
            if (ok) $display("  PASS  %0s", what);
            else begin
                $display("  FAIL  %0s", what);
                fails = fails + 1;
            end
        end
    endtask

    function real fabs;
        input real v;
        fabs = (v < 0) ? -v : v;
    endfunction

    // Reset the tracker (back to SEARCHING) between tests
    task restart;
        begin
            rst = 1;
            repeat (3) @(posedge clk);
            rst = 0;
            repeat (2) @(posedge clk);
        end
    endtask

    // Where a ball at (x, y) moving (vx, vy) crosses x = rod, folded off the
    // side walls -- the answer the tracker should give
    function real cross_y;
        input real x, y, vx, vy;
        real t, yy, span;
        begin
            t    = (rod_x - x) / vx;
            yy   = y + vy * t - wall_top;
            span = wall_bot - wall_top;
            while (yy < 0 || yy >= 2 * span) yy = (yy < 0) ? yy + 2 * span : yy - 2 * span;
            if (yy > span) yy = 2 * span - yy;
            cross_y = yy + wall_top;
        end
    endfunction

    integer i;
    real x, y, vx, vy, e;

    initial begin
        $display("tb_ball_track: directed tests for ball_track.v");
        restart;

        // -----------------------------------------------------------------
        $display("1. steady ball, seen every frame");
        x = 150; y = 120; vx = 5.0; vy = 2.0;
        for (i = 0; i < 12; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx; y = y + vy;
        end
        check(trk_state == 1, "locked");
        check(fabs(tvx - 5.0) < 0.05 && fabs(tvy - 2.0) < 0.05, "speed = (5, 2) px/frame");
        check(trk_k == 8, "sighting count reached 8");
        e = cross_y(x - vx, y - vy, vx, vy);
        check(pred_valid && fabs(py - e) < 1.0, "prediction at the rod within 1 px (bounces off a wall)");
        $display("        predicted y %0.2f, true %0.2f, in %0d frames", py, e, pred_frames);

        // -----------------------------------------------------------------
        $display("2. fast ball, only seen every 3rd frame (hides under rods)");
        restart;
        x = 130; y = 100; vx = 21.0; vy = 7.0;
        frame(1, x, y, 200, 0);
        frame(0, 0, 0, 0, 0);
        frame(0, 0, 0, 0, 0);
        x = x + 3 * vx; y = y + 3 * vy;
        frame(1, x, y, 200, 0);
        check(fabs(tvx - 21.0) < 0.2 && fabs(tvy - 7.0) < 0.2,
              "speed from 2 sightings 3 frames apart = (21, 7)");
        $display("        speed (%0.2f, %0.2f)   (Kevin's v4: needed 2 sightings in a row)", tvx, tvy);
        check(pred_valid, "predicting already");

        // -----------------------------------------------------------------
        $display("3. a player hits the ball: the old speed is thrown away");
        restart;
        x = 200; y = 150; vx = 6.0; vy = 0.0;
        for (i = 0; i < 8; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx;
        end
        // hidden for a frame, then coming back the other way
        x = x - vx; vx = -8.0; vy = 3.0;
        frame(0, 0, 0, 0, 0);
        x = x + vx; y = y + vy;
        frame(1, x, y, 160, 0);
        check(evt_hit && trk_k == 1, "hit seen, sighting count back to 1");
        check(trk_vx == 0 && trk_vy == 0, "old speed thrown away (v4 could keep it)");
        check(trk_state != 0 && !pred_valid, "no prediction until the new speed is known");
        x = x + vx; y = y + vy;
        frame(1, x, y, 160, 0);
        check(fabs(tvx + 8.0) < 0.2 && fabs(tvy - 3.0) < 0.2, "new speed (-8, 3) from the next sighting");

        // -----------------------------------------------------------------
        $display("4. end-wall bounce while hidden");
        restart;
        x = 520; y = 200; vx = 10.0; vy = 0.0;
        for (i = 0; i < 4; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx;
        end
        // unseen at 560 and 570, then 580 -> bounced off the wall at 578 = 576
        frame(0, 0, 0, 0, 0);
        frame(0, 0, 0, 0, 0);
        frame(1, 576, 200, 160, 0);
        check(!evt_hit && trk_vx < 0, "no hit: the bounce was predicted, now moving left");
        $display("        x %0.2f speed %0.2f", tx, tvx);

        // -----------------------------------------------------------------
        $display("5. behind the goalie rod coming back: not a shot");
        check(!pred_valid, "no prediction for a ball behind the rod");
        restart;
        x = 300; y = 150; vx = 8.0; vy = 0.0;
        for (i = 0; i < 4; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx;
        end
        check(pred_valid && fabs(py - 150) < 1.0, "in front of the rod coming at it: predicted y = 150");

        // -----------------------------------------------------------------
        $display("6. side-wall bounce while coasting");
        restart;
        x = 200; y = 270; vx = 4.0; vy = 8.0;
        for (i = 0; i < 4; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx; y = y + vy;
        end
        // unseen at y = 302 and 310, then 318 -> bounced off the wall at 312 = 306
        frame(0, 0, 0, 0, 0);
        frame(0, 0, 0, 0, 0);
        frame(1, x + 2 * vx, 306, 160, 0);
        check(!evt_hit && tvy < -7.0, "bounce predicted, moving up now");

        // -----------------------------------------------------------------
        $display("7. lost: coasts coast_max frames, then searches");
        for (i = 0; i < 15; i = i + 1) frame(0, 0, 0, 0, 0);
        check(trk_state == 2, "still coasting after 15 frames");
        frame(0, 0, 0, 0, 0);
        check(trk_state == 0 && win_all, "searching after 16");

        // -----------------------------------------------------------------
        $display("8. second sighting impossibly far away: start over there");
        frame(1, 150, 100, 160, 0);
        frame(1, 450, 280, 160, 0);
        check(trk_k == 1 && evt_hit && fabs(tx - 450) < 0.1, "new track at the far sighting");

        // -----------------------------------------------------------------
        $display("9. search window while the speed is unknown");
        check(win_x1 - win_x0 >= 2 * (24 + 24) && win_x1 - win_x0 <= 2 * (24 + 24) + 2,
              "window is +/- (24 + 24) after a first sighting");
        frame(1, 455, 280, 160, 0);
        check(win_x1 - win_x0 <= 2 * 24 + 2, "back to +/- 24 once the speed is known");

        // -----------------------------------------------------------------
        $display("10. half-hidden sighting (partly under a mask)");
        restart;
        x = 200; y = 150; vx = 6.0; vy = 0.0;
        for (i = 0; i < 10; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx;
        end
        frame(1, x + 4.0, y, 90, 1);      // centre pulled 4 px by the mask
        check(tvx > 6.2 && tvx < 6.3, "speed moved by only half the usual amount (0.25, not 0.5)");
        $display("        speed %0.3f", tvx);

        // -----------------------------------------------------------------
        $display("11. defending the LEFT goal (rod x = 122)");
        restart;
        rod_x = 122;
        x = 400; y = 200; vx = -9.0; vy = -3.0;
        for (i = 0; i < 6; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx; y = y + vy;
        end
        e = cross_y(x - vx, y - vy, vx, vy);
        check(pred_valid && fabs(py - e) < 1.0, "ball coming left: predicted at the left rod");
        $display("        predicted y %0.2f, true %0.2f", py, e);
        restart;
        x = 300; y = 200; vx = 9.0; vy = 0.0;
        for (i = 0; i < 6; i = i + 1) begin
            frame(1, x, y, 160, 0);
            x = x + vx;
        end
        check(!pred_valid, "ball going right: no prediction");
        rod_x = 555;

        // -----------------------------------------------------------------
        $display("12. timing");
        check(max_clocks < 500, "every frame answered in < 500 clocks");
        $display("        longest frame: %0d clocks", max_clocks);

        $display("");
        if (fails == 0) $display("ALL PASS");
        else            $display("%0d FAILED", fails);
        $finish;
    end
endmodule
