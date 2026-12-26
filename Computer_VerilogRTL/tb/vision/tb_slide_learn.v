// =============================================================================
// tb_slide_learn.v  --  test "slide" background learning (and cut_fix) in ball_detect
// =============================================================================
//
// THE PROBLEM IT TESTS
//   Normal learning copies the players into the background. When a dark player
//   later slides away, the bright rod it was hiding shows up. That's "brighter
//   than the background" and about ball sized, so it can be taken for the ball.
//   Slide learning (slide_mode = 1) keeps the brightest value of each pixel
//   while the rods slide, so the players aren't in the background at all.
//
// THE FAKE TABLE (640 x 400)
//   grey floor (80), a bright rod (x 300..313, value 160) and one dark player
//   (value 30, 26 wide x 20 tall) on it. Every pixel gets +/-3 of noise.
//
// WHAT HAPPENS, twice: first with normal learning, then with slide learning
//   1. learn. In the slide run the player moves 6 rows per frame while learning
//   2. the player stops somewhere else, there is NO ball for 8 frames
//   3. a ball (radius 7, value 200) appears for 8 frames, next to the rod
//   4. (slide run only) the player covers half of the ball, with cut_fix off
//      and then on
//   5. (slide run only) the whole table gets brighter for 10 frames: that's
//      what makes auto re-learn start, and in slide mode it must NOT
//
// CHECKS
//   - normal learning: the uncovered rod IS reported as a ball (this shows the
//     test really makes the problem)
//   - slide learning: nothing is reported without a ball
//   - slide learning: the ball is found, within 0.5 px of the true center
//   - half hidden ball: the centroid is over 2.5 px off, cut_fix gets within 1 px
//   - slide learning takes SLIDE_FRAMES frames, normal learning LEARN_FRAMES
//   - auto re-learn doesn't start in slide mode
//
// RUN (from Computer_VerilogRTL/)
//   $ verilator --binary --Mdir build/slide --timing -Wno-fatal -Wno-lint -Wno-style --top-module tb_slide_learn \
//             tb/vision/tb_slide_learn.v rtl/vision/ball_detect.v
//   $ build/slide/Vtb_slide_learn
//   (also works with iverilog -g2005, but slower)
// =============================================================================

`timescale 1ns / 1ps

module tb_slide_learn;

    localparam W = 640, H = 400;
    localparam LEARN_FRAMES = 16, SLIDE_FRAMES = 64;
    integer    ball_x = 325;             // (moved under the player for the cut_fix test)
    localparam BALL_Y = 200, BALL_R = 7;
    localparam PLAYER_LEARN = 150;      // the player's top row while learning normally
    localparam PLAYER_PLAY  = 250;      // ...and during play

    reg clk = 0;
    always #5 clk = ~clk;

    reg         resetn = 0;
    reg         pix_valid = 0, pix_sof = 0, pix_eof = 0;
    reg   [7:0] pix_data = 0;
    reg  [10:0] pix_x = 0, pix_y = 0;
    reg         learn_start = 0, slide_mode = 0, cut_fix = 0;

    wire        meas_valid, meas_found, bg_ready, learning;
    wire [13:0] meas_x, meas_y;

    ball_detect #(.LEARN_FRAMES(LEARN_FRAMES), .SLIDE_FRAMES(SLIDE_FRAMES)) dut (
        .clk(clk), .resetn(resetn),
        .pix_valid(pix_valid), .pix_data(pix_data), .pix_x(pix_x), .pix_y(pix_y),
        .pix_sof(pix_sof), .pix_eof(pix_eof),
        .threshold(8'd25), .bright_mode(1'b0), .bright_only(1'b1), .auto_relearn(1'b1),
        .rescue_on(1'b0), .learn_start(learn_start), .slide_mode(slide_mode), .cut_fix(cut_fix),
        .crop_x0(10'd98), .crop_x1(10'd585), .crop_y0(10'd60), .crop_y1(10'd320),
        .min_count(10'd40), .max_count(10'd600), .ball_area(10'd160),
        .masks({224'd0, 6'd0, 10'd313, 6'd0, 10'd300}), .mask_slopes(64'd0),
        .win_x0(10'd0), .win_x1(10'd639), .win_y0(10'd0), .win_y1(10'd399), .win_all(1'b1),
        .meas_valid(meas_valid), .meas_found(meas_found), .meas_x(meas_x), .meas_y(meas_y),
        .meas_n(), .meas_frame(), .meas_partial(),
        .bg_ready(bg_ready), .learning(learning), .look_src(), .seed_valid(), .best_count()
    );

    // ---------------- count what the detector reports ----------------
    integer n_found = 0;            // detections since the last clear
    reg [13:0] last_x = 0, last_y = 0;
    always @(posedge clk)
        if (meas_valid && meas_found) begin
            n_found = n_found + 1;
            last_x  = meas_x;
            last_y  = meas_y;
        end

    // ---------------- send one frame ----------------
    integer x, y, v, seed = 1;
    task send_frame(input integer player_y, input ball_on, input integer brighter);
    begin
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                v = 80;
                if (x >= 300 && x < 314) v = 160;
                if (ball_on && (x-ball_x)*(x-ball_x) + (y-BALL_Y)*(y-BALL_Y) <= BALL_R*BALL_R) v = 200;
                if (x >= 294 && x < 320 && y >= player_y && y < player_y + 20) v = 30;
                v = v + brighter + ($random(seed) % 4);
                @(negedge clk);
                pix_valid = 1;  pix_data = v;  pix_x = x;  pix_y = y;
                pix_sof = (x == 0 && y == 0);  pix_eof = (x == W-1 && y == H-1);
            end
            @(negedge clk);  pix_valid = 0;  pix_sof = 0;  pix_eof = 0;
            repeat (8) @(negedge clk);
        end
        repeat (300) @(negedge clk);        // time for the answer to come out
    end
    endtask

    // ---------------- checks ----------------
    integer errors = 0;
    task check(input ok, input [8*60-1:0] what);
    begin
        if (ok) $display("  ok:   %0s", what);
        else begin
            $display("  FAIL: %0s", what);
            errors = errors + 1;
        end
    end
    endtask

    integer f, n_learn;
    task learn(input slide);
    begin
        slide_mode = slide;
        @(negedge clk);  learn_start = 1;
        @(negedge clk);  learn_start = 0;
        n_learn = 0;
        while (n_learn < 200 && (learning || n_learn == 0)) begin
            // sliding: rows 100..274, wrapping around
            send_frame(slide ? 100 + (n_learn * 6) % 175 : PLAYER_LEARN, 1'b0, 0);
            n_learn = n_learn + 1;
        end
    end
    endtask

    initial begin
        repeat (10) @(negedge clk);
        resetn = 1;

        $display("normal learning");
        learn(1'b0);
        check(bg_ready && n_learn == LEARN_FRAMES + 1, "learned in LEARN_FRAMES frames");
        n_found = 0;
        for (f = 0; f < 8; f = f + 1) send_frame(PLAYER_PLAY, 1'b0, 0);
        check(n_found > 0, "the uncovered rod is taken for a ball (the problem)");

        $display("slide learning");
        learn(1'b1);
        check(bg_ready && n_learn == SLIDE_FRAMES + 1, "learned in SLIDE_FRAMES frames");
        n_found = 0;
        for (f = 0; f < 8; f = f + 1) send_frame(PLAYER_PLAY, 1'b0, 0);
        check(n_found == 0, "nothing reported without a ball");
        for (f = 0; f < 8; f = f + 1) send_frame(PLAYER_PLAY, 1'b1, 0);
        // with win_all = 1 every sighting takes two frames: search, then check the seed
        $display("  (%0d sightings in 8 frames)", n_found);
        check(n_found >= 3, "the ball is found");
        // meas_x and meas_y are in 1/16 px
        check(last_x > 16*ball_x - 8 && last_x < 16*ball_x + 8 &&
              last_y > 16*BALL_Y - 8 && last_y < 16*BALL_Y + 8, "its center is within 0.5 px");

        // the player stands over the left half of the ball: columns up to 319
        ball_x = 320;
        n_found = 0;
        for (f = 0; f < 4; f = f + 1) send_frame(BALL_Y - 10, 1'b1, 0);
        check(n_found > 0 && last_x > 16*ball_x + 40, "half hidden: the plain centroid is over 2.5 px off");
        cut_fix = 1;
        n_found = 0;
        for (f = 0; f < 4; f = f + 1) send_frame(BALL_Y - 10, 1'b1, 0);
        $display("  (x = %0d/16, should be %0d/16)", last_x, 16*ball_x);
        check(n_found > 0 && last_x >= 16*ball_x - 16 && last_x <= 16*ball_x + 16, "cut_fix: within 1 px");
        for (f = 0; f < 10; f = f + 1) send_frame(PLAYER_PLAY, 1'b0, 40);
        check(bg_ready && !learning, "a lighting change doesn't re-learn in slide mode");

        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d TESTS FAILED", errors);
        $finish;
    end
endmodule
