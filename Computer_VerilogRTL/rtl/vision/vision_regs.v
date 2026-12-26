// =============================================================================
// vision_regs.v  --  registers Linux uses to set up and read the ball tracker
// =============================================================================
//
// WHAT IT IS
//   A small AXI4-Lite slave: Linux reads and writes 32-bit words at
//   0xB003_0000 + offset (through /dev/mem, see vision.py). Settings go out
//   to ball_detect and ball_track; status comes back in.
//
//   This block runs on the PIXEL clock, like everything else in
//   vision_tracker. The AXI SmartConnect does the clock crossing from the
//   100 MHz AXI side, so there is no clock-crossing logic in here.
//
// REGISTER MAP (byte offsets)          reset value in ( )
//   settings, read/write:
//   0x00 CTRL      [7:0] threshold (25)  [8] bright_mode (0)
//                  [9] show rod masks on the display (1)
//                  [10] brighter-only: count only pixels brighter than the background (1)
//                  [11] auto re-learn after a big lighting change (1)
//                  [12] rescue: when the tracker coasts, try the best search box (0)
//                  [13] freeze the track log (0)
//                  [14] slide learning: learn while the rods slide, dark players only (0)
//                  [15] cut fix: work out the center of a partly hidden ball (0)
//                  [16] learn: write 1 to learn a new background. Reads 0.
//   0x04 CROP_X    [9:0] x0 (0)          [25:16] x1 (639)
//   0x08 CROP_Y    [9:0] y0 (0)          [25:16] y1 (399)
//   0x0C BLOB      [9:0] min_count (100) [25:16] max_count (600)
//   0x10 BALL      [9:0] ball_area (160)   expected ball size in pixels
//   0x20 TRK_GAIN  [7:0] alpha (128)     [15:8] beta (32)        (gain x 256)
//   0x24 TRK_ROD   [9:0] rod_x (600)     [23:16] hit_thresh (12)
//   0x28 TRK_WALL  [9:0] wall_top (7)    [25:16] wall_bot (392)
//   0x2C TRK_WIN   [7:0] win_half (24)   [15:8] coast_max (15)
//   0x30 TRK_XWALL [9:0] wall_left (0)   [25:16] wall_right (639)   end walls:
//                  where the ball CENTRE is when it touches the end wall
//   0x34 TRK_GOAL  [9:0] goal mouth top (150)  [25:16] bottom (232)
//   0x40..0x5C     MASK0..MASK7: [9:0] x0  [25:16] x1  [31] on (all off)
//                  x0 / x1 are the strip's edges at row 0 (the top of the picture)
//   0x60..0x7C     MASK0..MASK7 slope: [7:0] signed, pixels the edges move right
//                  per 256 rows (0 = straight up and down; -13 = leans left 13 px
//                  over 256 rows)
//
//   status, read only:
//   0x80 DET_POS   [13:0] meas_x  [29:16] meas_y  (px x 16)  [30] found  [31] bg_ready
//   0x84 DET_INFO  [11:0] pixels counted  [13:12] look (0 search, 1 seed, 2 window)
//                  [14] learning  [15] seed_valid  [26:16] best search box count
//                  [27] partly hidden (part of the ball is under a rod mask)
//   0x88 TRK_POS   [13:0] trk_x  [29:16] trk_y  (px x 16)
//                  [31:30] state (0 SEARCHING, 1 LOCKED, 2 COASTING)
//   0x8C TRK_VEL   [15:0] vx  [31:16] vy  (signed, px/frame x 256)
//   0x90 TRK_PRED  [13:0] pred_y (px x 16)  [15] pred_valid  [27:16] frames to rod
//                  [28] bounce  [29] hit
//   0x94 FRAME     [15:0] detector frame count  [31:16] tracker frame count
//   0x98 ID        0x5649_5336  ("VIS6": checks you loaded the right bitstream)
//   0x9C TRK_INFO  [3:0] sightings in this track (1 = speed not known yet, max 8)
//                  [8:4] frames since the last sighting
//
//   ---- v6: track log (the last 8192 frames, see track_log.v) ----
//   0xA0 LOG_RADDR [12:0] record to read (read/write)
//   0xA4 LOG_DATA0 .. 0xB0 LOG_DATA3   that record's 4 words (read only).
//                  Read them in order: reading LOG_DATA0 takes a copy of the
//                  record and moves LOG_RADDR on to the next one
//   0xB4 LOG_HEAD  [12:0] where the next record will be written  [31] frozen
//   0xB8 LOG_COUNT records written since reset
//   ---- v6: display ----
//   0xBC DISP_CTRL [0] draw the predicted path (1)  [1] draw the text (1)
//                  [2] blend the path with the picture instead of covering it (1)
//   0xC0 HUD_ADDR  [11:0] next text cell to write: row x 120 + column
//                  (120 columns x 33 rows of 16 x 32-pixel characters on 1920 x 1080)
//   0xC4 HUD_DATA  (write) [7:0] character  [11:8] colour  [12] dark box behind it;
//                  writes the cell at HUD_ADDR, then HUD_ADDR moves on by 1
//   ---- a player has the ball (see ball_held.v), read only ----
//   0xC8 HELD_POS  [13:0] x  [29:16] y  (px x 16): where the covered ball should be
//   0xCC HELD_INFO [0] held  [1] went into a goal  [6:4] which rod (0..7, left to right)
//
// HOW THE AXI HANDSHAKE WORKS HERE (the simplest correct way)
//   Write: wait until the address AND the data are both valid, then raise
//          awready and wready for one clock (that accepts both), store the
//          data, and then hold bvalid ("done") until the master takes it.
//   Read:  when the address is valid, raise arready for one clock, look the
//          register up, and hold rvalid with the data until the master takes it.
//   Only 32-bit writes are supported (wstrb is ignored).
// =============================================================================

`timescale 1ns / 1ps

module vision_regs (
    input             clk,
    input             resetn,

    // ---- AXI4-Lite slave ----
    input      [15:0] s_axi_awaddr,
    input             s_axi_awvalid,
    output reg        s_axi_awready,
    input      [31:0] s_axi_wdata,
    input       [3:0] s_axi_wstrb,
    input             s_axi_wvalid,
    output reg        s_axi_wready,
    output      [1:0] s_axi_bresp,
    output reg        s_axi_bvalid,
    input             s_axi_bready,
    input      [15:0] s_axi_araddr,
    input             s_axi_arvalid,
    output reg        s_axi_arready,
    output reg [31:0] s_axi_rdata,
    output      [1:0] s_axi_rresp,
    output reg        s_axi_rvalid,
    input             s_axi_rready,

    // ---- settings out ----
    output reg [31:0] ctrl,
    output reg [31:0] crop_x,
    output reg [31:0] crop_y,
    output reg [31:0] blob,
    output reg [31:0] ball,
    output reg [31:0] trk_gain,
    output reg [31:0] trk_rod,
    output reg [31:0] trk_wall,
    output reg [31:0] trk_win,
    output reg [31:0] trk_xwall,
    output reg [31:0] trk_goal,       // goal mouth (TRK_GOAL)
    output    [255:0] masks,          // MASK7 .. MASK0
    output     [63:0] mask_slopes,    // slope7 .. slope0
    output reg        learn_start,    // 1-clock pulse when CTRL[16] is written as 1

    // ---- status in ----
    input      [31:0] st_det_pos,
    input      [31:0] st_det_info,
    input      [31:0] st_trk_pos,
    input      [31:0] st_trk_vel,
    input      [31:0] st_trk_pred,
    input      [31:0] st_frame,
    input      [31:0] st_trk_info,
    input      [31:0] st_held_pos,
    input      [31:0] st_held_info,

    // ---- track log (track_log.v) ----
    input     [127:0] log_data,       // the record at log_raddr
    input      [12:0] log_head,       // where the next record goes
    input      [31:0] log_count,      // records written since reset
    output reg [12:0] log_raddr,      // record Linux is reading

    // ---- to the display ----
    output reg [31:0] disp_ctrl,      // display switches (DISP_CTRL)
    output reg        hud_we,         // write one text cell (1 clock)
    output reg [11:0] hud_waddr,      //   which cell (row x 120 + column)
    output reg [15:0] hud_wdata       //   [7:0] character [11:8] colour [12] dark box
);

    reg [31:0] mask0, mask1, mask2, mask3, mask4, mask5, mask6, mask7;
    reg [11:0] hud_addr;              // next text cell HUD_DATA writes
    reg        log_step;              // 1 clock after LOG_DATA0 is read
    reg [127:0] log_copy;             // the record being read
    assign masks = {mask7, mask6, mask5, mask4, mask3, mask2, mask1, mask0};

    reg  [7:0] slope0, slope1, slope2, slope3, slope4, slope5, slope6, slope7;
    assign mask_slopes = {slope7, slope6, slope5, slope4, slope3, slope2, slope1, slope0};

    assign s_axi_bresp = 2'b00;      // always "OK"
    assign s_axi_rresp = 2'b00;

    // =========================================================================
    // Writes
    // =========================================================================
    wire       do_write = s_axi_awvalid && s_axi_wvalid && !s_axi_awready && !s_axi_bvalid;
    wire [5:0] wr_reg   = s_axi_awaddr[7:2];         // register number = offset / 4

    always @(posedge clk) begin
        if (!resetn) begin
            s_axi_awready <= 0;
            s_axi_wready  <= 0;
            s_axi_bvalid  <= 0;
            learn_start   <= 0;
            // power-up settings
            ctrl     <= 32'h0000_0E19;                 // threshold 25, show masks,
                                                       // brighter-only, auto re-learn
            crop_x   <= {6'd0, 10'd639, 6'd0, 10'd0};  // x 0..639
            crop_y   <= {6'd0, 10'd399, 6'd0, 10'd0};  // y 0..399
            blob     <= {6'd0, 10'd600, 6'd0, 10'd100}; // 100..600 pixels (a cut-off half ball
                                                        //  is rejected: it would spoil the speed)
            ball     <= 32'd160;                       // ball area 160 px (14.5 px ball, measured)
            trk_gain <= {16'd0, 8'd32, 8'd128};        // beta 32, alpha 128
            trk_rod  <= {8'd0, 8'd12, 6'd0, 10'd600};  // hit 12, rod x 600
            trk_wall <= {6'd0, 10'd392, 6'd0, 10'd7};  // walls 7 and 392
            trk_win  <= {16'd0, 8'd15, 8'd24};         // coast 15 frames, window +/- 24
            trk_xwall <= {6'd0, 10'd639, 6'd0, 10'd0}; // end walls 0 and 639 (= off)
            trk_goal  <= {6'd0, 10'd232, 6'd0, 10'd150};
            log_raddr <= 13'd0;
            disp_ctrl <= 32'h0000_0007;                // path, text, path blended: all on
            hud_we    <= 0;
            hud_waddr <= 0;
            hud_wdata <= 0;
            hud_addr  <= 0;
            mask0 <= 0;  mask1 <= 0;  mask2 <= 0;  mask3 <= 0;
            mask4 <= 0;  mask5 <= 0;  mask6 <= 0;  mask7 <= 0;
            slope0 <= 0; slope1 <= 0; slope2 <= 0; slope3 <= 0;
            slope4 <= 0; slope5 <= 0; slope6 <= 0; slope7 <= 0;
        end
        else begin
            s_axi_awready <= do_write;   // high for one clock = "accepted"
            s_axi_wready  <= do_write;
            learn_start   <= 0;
            hud_we        <= 0;

            // reading word 0 of a log record moves on to the next record
            if (log_step)
                log_raddr <= log_raddr + 13'd1;

            if (do_write) begin
                case (wr_reg)
                    6'd0: begin
                        ctrl        <= s_axi_wdata & 32'hFFFE_FFFF;   // learn bit isn't stored
                        learn_start <= s_axi_wdata[16];
                    end
                    6'd1:  crop_x   <= s_axi_wdata;   // 0x04
                    6'd2:  crop_y   <= s_axi_wdata;   // 0x08
                    6'd3:  blob     <= s_axi_wdata;   // 0x0C
                    6'd4:  ball     <= s_axi_wdata;   // 0x10
                    6'd8:  trk_gain <= s_axi_wdata;   // 0x20
                    6'd9:  trk_rod  <= s_axi_wdata;   // 0x24
                    6'd10: trk_wall <= s_axi_wdata;   // 0x28
                    6'd11: trk_win  <= s_axi_wdata;   // 0x2C
                    6'd12: trk_xwall <= s_axi_wdata;  // 0x30
                    6'd13: trk_goal  <= s_axi_wdata;  // 0x34
                    6'd16: mask0    <= s_axi_wdata;   // 0x40
                    6'd17: mask1    <= s_axi_wdata;
                    6'd18: mask2    <= s_axi_wdata;
                    6'd19: mask3    <= s_axi_wdata;
                    6'd20: mask4    <= s_axi_wdata;
                    6'd21: mask5    <= s_axi_wdata;
                    6'd22: mask6    <= s_axi_wdata;
                    6'd23: mask7    <= s_axi_wdata;   // 0x5C
                    6'd24: slope0   <= s_axi_wdata[7:0];   // 0x60
                    6'd25: slope1   <= s_axi_wdata[7:0];
                    6'd26: slope2   <= s_axi_wdata[7:0];
                    6'd27: slope3   <= s_axi_wdata[7:0];
                    6'd28: slope4   <= s_axi_wdata[7:0];
                    6'd29: slope5   <= s_axi_wdata[7:0];
                    6'd30: slope6   <= s_axi_wdata[7:0];
                    6'd31: slope7   <= s_axi_wdata[7:0];   // 0x7C
                    6'd40: log_raddr <= s_axi_wdata[12:0]; // 0xA0
                    6'd47: disp_ctrl <= s_axi_wdata;       // 0xBC
                    6'd48: hud_addr  <= s_axi_wdata[11:0]; // 0xC0
                    6'd49: begin                           // 0xC4: write a text cell,
                        hud_we    <= 1;                    //   then move to the next
                        hud_waddr <= hud_addr;
                        hud_wdata <= s_axi_wdata[15:0];
                        hud_addr  <= hud_addr + 12'd1;
                    end
                    default: ;                         // read-only or unused: ignore
                endcase
            end

            // "done" response: raised on the clock the address/data are taken
            if (s_axi_awready)
                s_axi_bvalid <= 1;
            else if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 0;
        end
    end

    // =========================================================================
    // Reads
    // =========================================================================
    wire       do_read = s_axi_arvalid && !s_axi_arready && !s_axi_rvalid;
    wire [5:0] rd_reg  = s_axi_araddr[7:2];

    reg [31:0] rd_word;                     // the register being read
    always @(*) begin
        case (rd_reg)
            6'd0:  rd_word = ctrl;             // 0x00
            6'd1:  rd_word = crop_x;           // 0x04
            6'd2:  rd_word = crop_y;           // 0x08
            6'd3:  rd_word = blob;             // 0x0C
            6'd4:  rd_word = ball;             // 0x10
            6'd8:  rd_word = trk_gain;         // 0x20
            6'd9:  rd_word = trk_rod;          // 0x24
            6'd10: rd_word = trk_wall;         // 0x28
            6'd11: rd_word = trk_win;          // 0x2C
            6'd12: rd_word = trk_xwall;        // 0x30
            6'd13: rd_word = trk_goal;         // 0x34
            6'd16: rd_word = mask0;            // 0x40
            6'd17: rd_word = mask1;
            6'd18: rd_word = mask2;
            6'd19: rd_word = mask3;
            6'd20: rd_word = mask4;
            6'd21: rd_word = mask5;
            6'd22: rd_word = mask6;
            6'd23: rd_word = mask7;            // 0x5C
            6'd24: rd_word = {{24{slope0[7]}}, slope0};   // 0x60 (sign-extended)
            6'd25: rd_word = {{24{slope1[7]}}, slope1};
            6'd26: rd_word = {{24{slope2[7]}}, slope2};
            6'd27: rd_word = {{24{slope3[7]}}, slope3};
            6'd28: rd_word = {{24{slope4[7]}}, slope4};
            6'd29: rd_word = {{24{slope5[7]}}, slope5};
            6'd30: rd_word = {{24{slope6[7]}}, slope6};
            6'd31: rd_word = {{24{slope7[7]}}, slope7};   // 0x7C
            6'd32: rd_word = st_det_pos;       // 0x80
            6'd33: rd_word = st_det_info;      // 0x84
            6'd34: rd_word = st_trk_pos;       // 0x88
            6'd35: rd_word = st_trk_vel;       // 0x8C
            6'd36: rd_word = st_trk_pred;      // 0x90
            6'd37: rd_word = st_frame;         // 0x94
            6'd38: rd_word = 32'h5649_5336;    // 0x98 "VIS6"
            6'd39: rd_word = st_trk_info;      // 0x9C
            6'd40: rd_word = {19'd0, log_raddr};       // 0xA0
            6'd41: rd_word = log_data[31:0];           // 0xA4  record word 0 (takes a copy)
            6'd42: rd_word = log_copy[63:32];          // 0xA8  word 1  (from the copy)
            6'd43: rd_word = log_copy[95:64];          // 0xAC  word 2
            6'd44: rd_word = log_copy[127:96];         // 0xB0  word 3
            6'd45: rd_word = {ctrl[13], 18'd0, log_head};  // 0xB4
            6'd46: rd_word = log_count;                // 0xB8
            6'd47: rd_word = disp_ctrl;                // 0xBC
            6'd48: rd_word = {20'd0, hud_addr};        // 0xC0
            6'd50: rd_word = st_held_pos;              // 0xC8
            6'd51: rd_word = st_held_info;             // 0xCC
            default: rd_word = 32'd0;
        endcase
    end

    // Reading LOG_DATA0 (0xA4) copies the whole record (words 1..3 are read
    // from the copy) and steps LOG_RADDR to the next record, so Linux can read
    // a run of records with just 4 reads each, in the order DATA0..DATA3.
    // The next record then has 3 AXI reads' time to come out of the memory.
    always @(posedge clk) begin
        if (do_read && rd_reg == 6'd41)
            log_copy <= log_data;
    end

    always @(posedge clk) begin
        if (!resetn) begin
            s_axi_arready <= 0;
            s_axi_rvalid  <= 0;
            s_axi_rdata   <= 0;
            log_step      <= 0;
        end
        else begin
            s_axi_arready <= do_read;
            log_step      <= do_read && (rd_reg == 6'd41);
            if (do_read)
                s_axi_rdata <= rd_word;

            if (s_axi_arready)
                s_axi_rvalid <= 1;
            else if (s_axi_rvalid && s_axi_rready)
                s_axi_rvalid <= 0;
        end
    end

endmodule
