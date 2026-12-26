// =============================================================================
// track_log.v  --  the last 8192 tracker frames (~39 s at 210 fps), for Linux
// =============================================================================
//
// Every time ball_track finishes a frame (trk_valid), one 128-bit RECORD is
// written here: what the detector measured, what the tracker thinks, and its
// prediction. Linux reads the records over AXI (vision_regs, LOG_* registers)
// to work out the live stats (speeds, shots, prediction errors) and, later,
// to replay the last ~30 seconds.
//
// It's a ring: after record 8191 it starts again at 0, overwriting the oldest.
// head = where the NEXT record goes; count = records written since reset
// (so Linux can tell how many it missed). freeze = 1 stops writing (to read a
// replay without it changing underneath).
//
// RECORD (4 x 32 bits; positions are px x 16, speeds px/frame x 256, like I4)
//   word 0  [13:0] tracker x  [27:14] tracker y  [29:28] state (0 search,
//           1 locked, 2 coasting)  [30] prediction valid  [31] ball found
//   word 1  [15:0] vx  [31:16] vy  (signed)
//   word 2  [13:0] predicted y at the rod  [25:14] frames to the rod
//           [26] hit  [27] wall bounce  [31:28] k (sightings in this track)
//   word 3  [13:0] measured x  [27:14] measured y  [28] partly hidden
//           [29] learning the background  [31:30] where the detector looked
//           (0 search, 1 seed, 2 window)
//
// Memory: 8192 x 128 bits in UltraRAM (4 of the K26's 64; block RAM is
// nearly full). Read latency 2 clocks: rd_data follows rd_addr 2 clocks later.
// =============================================================================

`timescale 1ns / 1ps

module track_log (
    input              clk,
    input              rst,

    input              wr_en,        // one clock per tracker frame (trk_valid)
    input      [127:0] wr_data,      // the record
    input              freeze,       // 1 = don't write

    input       [12:0] rd_addr,      // record to read (0..8191)
    output reg [127:0] rd_data,      // that record, 2 clocks later

    output reg  [12:0] head,         // where the next record goes
    output reg  [31:0] count         // records written since reset
);

    (* ram_style = "ultra" *)
    reg [127:0] mem [0:8191];

    // write side
    always @(posedge clk) begin
        if (rst) begin
            head  <= 13'd0;
            count <= 32'd0;
        end
        else if (wr_en && !freeze) begin
            head  <= head + 13'd1;       // wraps from 8191 to 0 by itself
            count <= count + 32'd1;
        end
    end

    always @(posedge clk) begin
        if (wr_en && !freeze)
            mem[head] <= wr_data;
    end

    // read side: 2 registers (UltraRAM likes an output register)
    reg [127:0] rd_q;
    always @(posedge clk) begin
        rd_q    <= mem[rd_addr];
        rd_data <= rd_q;
    end

endmodule
