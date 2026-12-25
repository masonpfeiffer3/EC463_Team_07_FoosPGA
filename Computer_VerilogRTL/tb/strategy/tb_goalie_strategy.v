// =============================================================================
//  tb_goalie_strategy.v  --  goalie_strategy.v against goalie_model.py
// =============================================================================
//
//  Reads vectors.txt (made by gen_vectors.py from the Python model):
//    P ...   new settings, then a reset
//    F ...   one camera frame: drive the tracker inputs, pulse frame_valid,
//            wait for target_valid, compare target and mode with Python's
//
//  Prints PASS/FAIL per check, a summary at the end, and the first few
//  mismatches in full.
//
//  iverilog -g2005 -o sim rtl/goalie_strategy.v tb/tb_goalie_strategy.v
//  vvp sim +vec=vectors.txt
// =============================================================================
`timescale 1ns/1ps

module tb_goalie_strategy;

    reg clk = 0;
    always #5 clk = ~clk;                  // 100 MHz

    reg         rst = 1;
    reg         frame_valid = 0;
    reg  [1:0]  trk_state = 0;
    reg  [13:0] trk_x = 0, trk_y = 0, pred_y = 0;
    reg         pred_valid = 0;
    reg  [3:0]  trk_k = 0;
    reg         armed = 0;
    reg  [9:0]  goal_y = 191, goal_x = 585, rod_x = 555, clamp = 32;
    reg  [7:0]  lost_frames = 30;
    reg  [15:0] max_step = 0;
    reg         use_pred = 1, use_shadow = 1;

    wire [13:0] target;
    wire [2:0]  mode;
    wire        target_valid;

    goalie_strategy dut (
        .clk(clk), .rst(rst),
        .frame_valid(frame_valid), .trk_state(trk_state), .trk_x(trk_x), .trk_y(trk_y),
        .pred_valid(pred_valid), .pred_y(pred_y), .trk_k(trk_k),
        .armed(armed), .goal_y(goal_y), .goal_x(goal_x), .rod_x(rod_x), .clamp(clamp),
        .lost_frames(lost_frames), .max_step(max_step), .use_pred(use_pred), .use_shadow(use_shadow),
        .target(target), .mode(mode), .target_valid(target_valid)
    );

    integer fd, r, nfr, nbad, nset, lat, max_lat;
    integer a, st, x, y, pv, py, k, et, em;
    integer p1, p2, p3, p4, p5, p6, p7, p8;
    reg [8*2-1:0] tag;

    initial begin
        if (!$value$plusargs("vec=%s", tag)) ;
        fd = $fopen("vectors.txt", "r");
        if (fd == 0) begin
            $display("FAIL  cannot open vectors.txt");
            $finish;
        end
        nfr = 0; nbad = 0; nset = 0; max_lat = 0;
        repeat (3) @(posedge clk);

        while (!$feof(fd)) begin
            r = $fscanf(fd, "%s", tag);
            if (r == 1 && tag == "P") begin
                r = $fscanf(fd, "%d %d %d %d %d %d %d %d\n", p1, p2, p3, p4, p5, p6, p7, p8);
                @(negedge clk);
                goal_y = p1; goal_x = p2; rod_x = p3; clamp = p4;
                lost_frames = p5; max_step = p6; use_pred = p7; use_shadow = p8;
                rst = 1;
                @(negedge clk); @(negedge clk);
                rst = 0;
                nset = nset + 1;
            end else if (r == 1 && tag == "F") begin
                r = $fscanf(fd, "%d %d %d %d %d %d %d %d %d\n", a, st, x, y, pv, py, k, et, em);
                @(negedge clk);
                armed = a; trk_state = st; trk_x = x; trk_y = y;
                pred_valid = pv; pred_y = py; trk_k = k;
                frame_valid = 1;
                @(negedge clk);
                frame_valid = 0;
                lat = 1;
                while (!target_valid) begin
                    @(negedge clk);
                    lat = lat + 1;
                end
                if (lat > max_lat) max_lat = lat;
                nfr = nfr + 1;
                if (target !== et || mode !== em) begin
                    nbad = nbad + 1;
                    if (nbad <= 10)
                        $display("  mismatch frame %0d: in a=%0d st=%0d x=%0d y=%0d pv=%0d py=%0d k=%0d  got %0d/%0d  want %0d/%0d",
                                 nfr, a, st, x, y, pv, py, k, target, mode, et, em);
                end
            end
        end
        $fclose(fd);

        $display("");
        if (nfr > 1000) $display("PASS  ran %0d frames from %0d settings blocks", nfr, nset);
        else            $display("FAIL  only %0d frames read", nfr);
        if (nbad == 0)  $display("PASS  target + mode identical to goalie_model.py on every frame");
        else            $display("FAIL  %0d of %0d frames differ from goalie_model.py", nbad, nfr);
        if (max_lat <= 40) $display("PASS  result within %0d clocks of frame_valid (0.4 us at 100 MHz)", max_lat);
        else               $display("FAIL  slowest result took %0d clocks", max_lat);
        $display("%s", (nbad == 0 && nfr > 1000 && max_lat <= 40) ? "ALL CHECKS PASSED" : "SOME CHECKS FAILED");
        $finish;
    end

endmodule
