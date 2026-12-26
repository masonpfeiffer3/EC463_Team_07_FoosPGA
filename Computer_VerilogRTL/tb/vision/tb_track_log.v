// tb_track_log.v -- the track log ring: 10,000 records written (more than its
// 8192), then the newest 8192 read back across the wrap-around.
//   (from hw/sim/vision)
//   iverilog -g2005 -o build/tb_tl tb/vision/tb_track_log.v rtl/vision/track_log.v && vvp build/tb_tl
`timescale 1ns / 1ps
module tb_track_log;
    reg clk = 0;
    always #2.5 clk = ~clk;
    reg rst = 1, wr_en = 0, freeze = 0;
    reg [127:0] wr_data = 0;
    reg  [12:0] rd_addr = 0;
    wire [127:0] rd_data;
    wire [12:0] head;
    wire [31:0] count;
    track_log dut (.clk(clk), .rst(rst), .wr_en(wr_en), .wr_data(wr_data), .freeze(freeze),
                   .rd_addr(rd_addr), .rd_data(rd_data), .head(head), .count(count));
    integer i, errors = 0;
    reg [31:0] want;
    initial begin
        repeat (3) @(negedge clk);
        rst = 0;
        for (i = 0; i < 10000; i = i + 1) begin        // record i holds i in every word
            @(negedge clk);
            wr_en = 1; wr_data = {4{i[31:0]}};
            @(negedge clk);
            wr_en = 0;
        end
        @(negedge clk);
        freeze = 1;                                     // frozen: these don't go in
        for (i = 0; i < 5; i = i + 1) begin
            @(negedge clk); wr_en = 1; wr_data = 128'hDEAD;
            @(negedge clk); wr_en = 0;
        end
        $display("count %0d (want 10000), head %0d (want %0d)", count, head, 10000 % 8192);
        if (count != 10000 || head != 10000 % 8192) errors = errors + 1;
        for (i = 0; i < 8192; i = i + 1) begin          // oldest first, from head - 8192
            @(negedge clk);
            rd_addr = head + i[12:0];                   // head - 8192 = head (13 bits)
            repeat (2) @(negedge clk);
            want = 10000 - 8192 + i;
            if (rd_data !== {4{want}}) begin
                if (errors < 5) $display("record %0d: %h", i, rd_data[31:0]);
                errors = errors + 1;
            end
        end
        if (errors == 0) $display("PASS: newest 8192 records read back in order across the wrap");
        else             $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
