// =============================================================================
// tb_vision_tracker.v  --  test the whole tracker on a fake foosball table
// =============================================================================
//
// THE FAKE TABLE (640 x 400, like the camera)
//   - floor: grey, a little brighter to the right
//   - white field lines (as bright as the ball)
//   - 3 shiny rods (vertical strips, brighter than the ball)
//   - players on the rods: white ones on rods 1 and 3, dark ones on rod 2
//   - a REAL-camera-like mess: noise on every pixel (+/-6), random speckle
//     (0.5% of pixels jump by 60 each frame), flickering 1-pixel glints along
//     the white line's edges, and the whole picture flickering by a few levels
//     from frame to frame (LED lighting)
//
// WHAT HAPPENS
//   1. Settings are written over AXI, like vision.py does (rod masks, crop...)
//   2. Learn the background (16 frames, 4 samples, empty table)
//   3. From frame BALL_START a ball (radius 7) rolls from left to right at
//      (9.25, 2.75) px/frame. It goes UNDER rod 1 and rod 2 (hidden there).
//   4. From just before the ball appears, the players on rod 3 "kick"
//      (their feet stick out past the rod mask): changed blobs that are NOT
//      the ball, right when the tracker is searching for it.
//
// CHECKS
//   - background learned
//   - the ball is found within 3 frames of appearing
//   - while the ball is fully visible and tracked, the measurement is within
//     0.5 px of the true center
//   - after the hidden stretches, the tracker gets the ball back
//   - the predicted crossing at the rod (x = 600) is within 3 px of the truth
//   - registers read back over AXI (ID, positions)
//
// RUN
//   (from hw/)
//   iverilog -g2005 -o tb_vt sim/vision/tb_vision_tracker.v rtl/vision/tracker/vision_tracker.v \
//            rtl/vision/tracker/vision_regs.v rtl/vision/tracker/ball_detect.v \
//            rtl/vision/tracker/ball_track.v rtl/vision/tracker/track_log.v
//   vvp tb_vt          (takes ~10 minutes: it simulates every pixel)
// =============================================================================

`timescale 1ns / 1ps

module tb_vision_tracker;

    // ---------------- test settings ----------------
    localparam W          = 640;
    localparam H          = 400;
    localparam N_FRAMES   = 70;
    localparam BALL_START = 20;       // first frame with the ball
    localparam BALL_R     = 7;
    // ball center in pixels x 16 (so it can sit between pixels)
    localparam BX0 = 40 * 16,  BY0 = 120 * 16;   // start (40, 120)
    localparam BVX = 148,      BVY = 44;         // 9.25 and 2.75 px/frame
    localparam ROD1 = 120, ROD2 = 280, ROD3 = 440;
    localparam KICK_FIRST = 17, KICK_LAST = 38;  // frames rod 3's players kick: they
                                                 // start BEFORE the ball appears, so the
                                                 // search has to find the ball among them

    integer errors = 0;
    reg     settings_done = 0;
    reg  [31:0] rd;

    // ---------------- clock and reset ----------------
    reg clk = 0;
    always #2.5 clk = ~clk;           // 200 MHz
    reg resetn = 0;

    // ---------------- DUT ----------------
    reg         pix_valid = 0, pix_sof = 0, pix_eof = 0;
    reg   [7:0] pix_data  = 0;
    reg  [10:0] pix_x = 0, pix_y = 0;

    reg  [15:0] awaddr = 0, araddr = 0;
    reg  [31:0] wdata = 0;
    reg         awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    wire        awready, wready, bvalid, arready, rvalid;
    wire  [1:0] bresp, rresp;
    wire [31:0] rdata;

    wire        trk_valid, pred_valid, evt_bounce, evt_hit, win_all;
    wire  [1:0] trk_state;
    wire [13:0] trk_x, trk_y, pred_y;
    wire [15:0] trk_vx, trk_vy, trk_frame;
    wire [11:0] pred_frames;
    wire  [9:0] win_x0, win_x1, win_y0, win_y1, rod_x;

`ifdef OLD_DETECTOR
    vision_tracker dut (                        // version 2 (no speckle filter)
`else
    vision_tracker #(.LEARN_FRAMES(16)) dut (   // short learning to keep the sim quick
`endif
        .clk(clk), .resetn(resetn),
        .pix_valid(pix_valid), .pix_data(pix_data), .pix_x(pix_x), .pix_y(pix_y),
        .pix_sof(pix_sof), .pix_eof(pix_eof),
        .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .trk_valid(trk_valid), .trk_state(trk_state), .trk_x(trk_x), .trk_y(trk_y),
        .trk_vx(trk_vx), .trk_vy(trk_vy), .pred_valid(pred_valid), .pred_y(pred_y),
        .pred_frames(pred_frames), .evt_bounce(evt_bounce), .evt_hit(evt_hit),
        .trk_frame(trk_frame), .win_x0(win_x0), .win_x1(win_x1), .win_y0(win_y0),
        .win_y1(win_y1), .win_all(win_all), .rod_x(rod_x)
`ifndef OLD_DETECTOR
        , .mask_lines(), .show_masks()
`endif
    );

    // =========================================================================
    // AXI helpers (what Linux does through /dev/mem)
    // Inputs change on the falling edge so they're stable at the rising edge.
    // =========================================================================
    task axi_write(input [15:0] addr, input [31:0] data);
        begin
            @(negedge clk);
            awaddr = addr;  awvalid = 1;  wdata = data;  wvalid = 1;  bready = 1;
            @(negedge clk);
            while (!awready) @(negedge clk);
            @(negedge clk);                    // the rising edge in between took it
            awvalid = 0;  wvalid = 0;
            while (!bvalid) @(negedge clk);
            @(negedge clk);                    // ...and the response
            bready = 0;
        end
    endtask

    task axi_read(input [15:0] addr, output [31:0] data);
        begin
            @(negedge clk);
            araddr = addr;  arvalid = 1;  rready = 1;
            @(negedge clk);
            while (!arready) @(negedge clk);
            @(negedge clk);
            arvalid = 0;
            while (!rvalid) @(negedge clk);
            data = rdata;
            @(negedge clk);
            rready = 0;
        end
    endtask

    // =========================================================================
    // The fake table
    // =========================================================================
    // Is (x, y) on a player of a rod at column rod_c? Players are 14 x 20,
    // at y = 90, 200, 310. kick shifts them sideways (feet swinging out).
    function on_player(input integer x, input integer y, input integer rod_c, input integer kick);
        integer k, py;
        begin
            on_player = 0;
            for (k = 0; k < 3; k = k + 1) begin
                py = 90 + 110 * k;
                if (x >= rod_c - 7 + kick && x <= rod_c + 6 + kick && y >= py - 10 && y <= py + 9)
                    on_player = 1;
            end
        end
    endfunction

    // The picture without the ball
    function integer table_pix(input integer x, input integer y, input integer kick3);
        integer v;
        begin
            v = 90 + x / 16;                                   // floor
            if ((x >= 318 && x <= 321) || (y >= 40 && y <= 42) || (y >= 357 && y <= 359))
                v = 225;                                       // white lines
            if (x >= ROD1 - 3 && x <= ROD1 + 2) v = 240;       // shiny rods
            if (x >= ROD2 - 3 && x <= ROD2 + 2) v = 240;
            if (x >= ROD3 - 3 && x <= ROD3 + 2) v = 240;
            if (on_player(x, y, ROD1, 0))     v = 235;         // white team
            if (on_player(x, y, ROD2, 0))     v = 40;          // dark team
            if (on_player(x, y, ROD3, kick3)) v = 235;         // white team (can kick)
            table_pix = v;
        end
    endfunction

    // Is (x, y) covered by a rod or a player? (the ball is hidden there)
    function covered(input integer x, input integer y, input integer kick3);
        begin
            covered = (x >= ROD1 - 3 && x <= ROD1 + 2) || (x >= ROD2 - 3 && x <= ROD2 + 2) ||
                      (x >= ROD3 - 3 && x <= ROD3 + 2) || on_player(x, y, ROD1, 0) ||
                      on_player(x, y, ROD2, 0) || on_player(x, y, ROD3, kick3);
        end
    endfunction

    // True ball center for each frame (pixels x 16); -1 = no ball
    integer truth_x [0:N_FRAMES-1];
    integer truth_y [0:N_FRAMES-1];
    integer f;
    initial begin
        for (f = 0; f < N_FRAMES; f = f + 1) begin
            if (f >= BALL_START) begin
                truth_x[f] = BX0 + BVX * (f - BALL_START);
                truth_y[f] = BY0 + BVY * (f - BALL_START);
            end
            else begin
                truth_x[f] = -1;
                truth_y[f] = -1;
            end
        end
    end

    // The table pictures are worked out once, up front (it makes the
    // simulation much faster): [0] players still, [1] rod 3 kicking
    reg [7:0] pic   [0:2*W*H-1];
    reg       cover [0:2*W*H-1];
    integer   pk, px, py;
    initial begin
        for (pk = 0; pk < 2; pk = pk + 1)
            for (py = 0; py < H; py = py + 1)
                for (px = 0; px < W; px = px + 1) begin
                    pic  [pk*W*H + py*W + px] = table_pix(px, py, pk ? 10 : 0);
                    cover[pk*W*H + py*W + px] = covered (px, py, pk ? 10 : 0);
                end
    end

    // =========================================================================
    // Pixel stream: N_FRAMES frames, 16 idle clocks after each line, a long
    // gap between frames (vertical blanking)
    // =========================================================================
    integer fr, x, y, v, dx, dy, kick, bright_cnt, ball_cnt, noise, idx, flicker;
    initial begin
        repeat (20) @(negedge clk);
        resetn = 1;
        wait (settings_done);

        for (fr = 0; fr < N_FRAMES; fr = fr + 1) begin
            kick = (fr >= KICK_FIRST && fr <= KICK_LAST) ? 1 : 0;
            bright_cnt = 0;  ball_cnt = 0;
            flicker = $random % 4;                         // whole frame -3 .. +3
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    idx = kick*W*H + y*W + x;
                    v = pic[idx];
                    // the ball, unless a rod or player is on top of it
                    if (truth_x[fr] >= 0) begin
                        dx = 16 * x - truth_x[fr];
                        dy = 16 * y - truth_y[fr];
                        if (dx * dx + dy * dy <= 16 * 16 * BALL_R * BALL_R && !cover[idx]) begin
                            v = 200;
                            ball_cnt = ball_cnt + 1;
                        end
                    end
                    noise = $random % 4 + $random % 4;         // -6 .. +6
                    v = v + noise + flicker;
                    if ($random % 200 == 0)                    // speckle: 0.5% of pixels
                        v = v + (($random & 1) ? 60 : -60);
                    if ((x == 317 || x == 322) && ($random & 1))   // glints on the line edges
                        v = v + 50;
                    if (v > 190) bright_cnt = bright_cnt + 1;  // what version 1 would count

                    @(negedge clk);
                    pix_valid = 1;
                    pix_data  = (v < 0) ? 0 : (v > 255) ? 255 : v;
                    pix_x     = x;
                    pix_y     = y;
                    pix_sof   = (x == 0 && y == 0);
                    pix_eof   = (x == W - 1 && y == H - 1);
                end
                @(negedge clk);
                pix_valid = 0;  pix_sof = 0;  pix_eof = 0;
                repeat (15) @(negedge clk);
            end
            if (fr == BALL_START + 2)
                $display("    (frame %0d: %0d pixels are brighter than 190, the ball is only %0d of them)",
                         fr, bright_cnt, ball_cnt);
            repeat (3000) @(negedge clk);
        end
        repeat (2000) @(negedge clk);
        finish_test;
    end

    // =========================================================================
    // Settings over AXI (offsets: see vision_regs.v)
    // =========================================================================
    // a rod mask register value: strip x0..x1, switched on
    function [31:0] mask_word(input integer x0, input integer x1);
        mask_word = {1'b1, 5'd0, x1[9:0], 6'd0, x0[9:0]};
    endfunction

    initial begin
        wait (resetn);
        repeat (5) @(negedge clk);
        axi_read(16'h98, rd);
        if (rd !== 32'h5649_5336) begin $display("FAIL: ID register reads %h", rd); errors = errors + 1; end
        axi_write(16'h04, {6'd0, 10'd631, 6'd0, 10'd8});      // crop x 8..631
        axi_write(16'h08, {6'd0, 10'd391, 6'd0, 10'd8});      // crop y 8..391
        axi_write(16'h10, 32'd154);                           // ball area (pi * 7 * 7)
        axi_write(16'h40, mask_word(ROD1 - 10, ROD1 + 10));   // rod masks, 21 px wide
        axi_write(16'h44, mask_word(ROD2 - 10, ROD2 + 10));
        axi_write(16'h48, mask_word(ROD3 - 10, ROD3 + 10));
        axi_read(16'h44, rd);
        if (rd !== mask_word(ROD2 - 10, ROD2 + 10)) begin
            $display("FAIL: MASK1 reads back %h", rd);  errors = errors + 1;
        end
        axi_write(16'h00, 32'h0001_001E);                     // threshold 30 + LEARN
        settings_done = 1;
    end

    // =========================================================================
    // Watch the results
    // =========================================================================
    integer first_found = -1;
    integer locked_good = 0, close_checks = 0;
    integer m_found, m_x, m_y, m_n, m_look, err_x, err_y, fi, last_pred_y, last_pred_ok;
    integer lost_after_hidden, back_after_hidden;
    reg     seen_hidden;

    initial begin
        last_pred_ok = 0;  lost_after_hidden = 0;  back_after_hidden = 0;  seen_hidden = 0;
    end

    // the measurement (one per frame)
    always @(posedge clk) begin
        if (dut.meas_valid) begin
            m_found = dut.meas_found;
            m_x     = dut.meas_x;
            m_y     = dut.meas_y;
            m_n     = dut.meas_n;
            m_look  = dut.detect.look_src;
        end
    end

    // the tracker's answer for the same frame
    always @(posedge clk) begin
        if (trk_valid) begin
            fi = trk_frame - 1;                       // frame index (counter starts at 1)
            $write("frame %2d  look %-6s", fi,
                   m_look == 0 ? "search" : m_look == 1 ? "seed" : "window");
            if (truth_x[fi] >= 0) $write(" true(%6.2f,%6.2f)", truth_x[fi] / 16.0, truth_y[fi] / 16.0);
            else                  $write(" true(  none,  none)");
            if (m_found) $write("  meas(%6.2f,%6.2f) n=%3d", m_x / 16.0, m_y / 16.0, m_n);
            else         $write("  meas(  ----,  ----) n=%3d", m_n);
            $write("  trk %-6s (%6.2f,%6.2f) v(%5.2f,%5.2f)",
                   trk_state == 0 ? "SEARCH" : trk_state == 1 ? "LOCKED" : "COAST",
                   trk_x / 16.0, trk_y / 16.0, $signed(trk_vx) / 256.0, $signed(trk_vy) / 256.0);
            if (pred_valid) $write("  pred y@rod %6.2f in %0d", pred_y / 16.0, pred_frames);
            $write("\n");

            // ---- checks ----
            if (truth_x[fi] >= 0 && m_found && first_found < 0)
                first_found = fi;

            if (m_found && truth_x[fi] < 0) begin
                $display("FAIL: frame %0d reported a ball, but there is none", fi);
                errors = errors + 1;
            end

            // a fully visible ball, measured in the tracker's window: must be accurate
            if (truth_x[fi] >= 0 && m_found && m_look == 2 && m_n >= 140) begin
                err_x = m_x - truth_x[fi];  if (err_x < 0) err_x = -err_x;
                err_y = m_y - truth_y[fi];  if (err_y < 0) err_y = -err_y;
                close_checks = close_checks + 1;
                if (err_x > 8 || err_y > 8) begin     // 8 = 0.5 px x 16
                    $display("FAIL: frame %0d measurement is %0.2f, %0.2f px off",
                             fi, err_x / 16.0, err_y / 16.0);
                    errors = errors + 1;
                end
            end

            if (truth_x[fi] >= 0 && trk_state == 1) locked_good = locked_good + 1;

            // after the ball was hidden under a rod: does the tracker get it back?
            if (truth_x[fi] >= 0 && fi > first_found && first_found >= 0 && !m_found) seen_hidden = 1;
            if (seen_hidden && m_found && m_look == 2) back_after_hidden = back_after_hidden + 1;

            if (pred_valid && trk_state == 1) begin
                last_pred_y  = pred_y;
                last_pred_ok = 1;
            end
        end
    end

    // =========================================================================
    // Final report
    // =========================================================================
    task finish_test;
        real true_pred;
        begin
            $display("");
            if (!dut.detect.bg_ready) begin
                $display("FAIL: background never learned");  errors = errors + 1;
            end
            if (first_found < 0 || first_found > BALL_START + 2) begin
                $display("FAIL: ball first found at frame %0d (appeared at %0d)", first_found, BALL_START);
                errors = errors + 1;
            end
            else $display("ball appeared at frame %0d, first found at frame %0d", BALL_START, first_found);
            $display("accurate-position checks: %0d", close_checks);
            if (close_checks < 15) begin $display("FAIL: too few accurate measurements");  errors = errors + 1; end
            $display("frames LOCKED while the ball was on the table: %0d of %0d",
                     locked_good, N_FRAMES - BALL_START);
            if (back_after_hidden < 5) begin
                $display("FAIL: tracker didn't get the ball back after it was hidden");  errors = errors + 1;
            end
            // straight line from the start to x = 600
            true_pred = BY0 / 16.0 + (BVY / 16.0) * ((600.0 - BX0 / 16.0) / (BVX / 16.0));
            if (!last_pred_ok) begin
                $display("FAIL: no prediction at the rod");  errors = errors + 1;
            end
            else begin
                $display("last prediction at the rod: y = %0.2f (true crossing %0.2f)",
                         last_pred_y / 16.0, true_pred);
                if (last_pred_y / 16.0 - true_pred > 3.0 || true_pred - last_pred_y / 16.0 > 3.0) begin
                    $display("FAIL: prediction more than 3 px off");  errors = errors + 1;
                end
            end
            axi_read(16'h88, rd);
            if (rd[13:0] !== trk_x || rd[29:16] !== trk_y || rd[31:30] !== trk_state) begin
                $display("FAIL: TRK_POS register %h doesn't match the tracker outputs", rd);
                errors = errors + 1;
            end
            if (errors == 0) $display("\nPASS");
            else             $display("\n%0d FAILURE(S)", errors);
            $finish;
        end
    endtask

endmodule
