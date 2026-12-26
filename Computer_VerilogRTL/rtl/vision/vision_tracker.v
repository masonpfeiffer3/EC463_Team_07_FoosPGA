// =============================================================================
// vision_tracker.v  --  the whole ball tracker as ONE block for the block design
// =============================================================================
//
//   capture_top pixels ──► ball_detect ──measurement (I2)──► ball_track ──► display
//                              ▲                                 │          (I4 + I3)
//                              └──────── search window (I3) ─────┘
//                              ▲                                 ▲
//                              └──────── vision_regs (AXI) ──────┘ ◄── Linux
//
//   ball_detect  : finds the ball by background subtraction (ours, ported
//                  from the Python tracker in goalie_test/tracker.py)
//   ball_track   : Kevin's tracker, UNCHANGED (tracking/rtl/track/ball_track.v):
//                  smoothing filter, coasting, wall bounces, prediction at the
//                  rod, and the search window for the next frame
//   ball_held    : v7: says when a player covers the ball, or it went into a goal
//   vision_regs  : settings and status for Linux (AXI4-Lite, see vision_regs.v)
//
// Everything runs on the pixel clock (pl_clk1, 200 MHz). The AXI port is on
// the same clock; the SmartConnect crosses from the 100 MHz AXI side.
//
// The outputs on the right are exactly what tracking_display_cdc expects.
// rod_x goes to the display so the drawn rod line matches the tracker's, and
// mask_lines / show_masks let the display draw the rod masks.
// v6: track_log keeps the last 8192 tracker frames for Linux (stats, replay),
// and the display gets the walls (to draw the predicted path), DISP_CTRL and
// the text writes (hud_*) for the on-screen stats.
// (These three change only when Linux writes a register, so they go to the
//  display clock directly; at worst one display frame draws them half-updated.)
// =============================================================================

`timescale 1ns / 1ps

module vision_tracker #(
    parameter LEARN_FRAMES = 64,         // background learning length (frames)
    parameter SLIDE_FRAMES = 2048        // the same for slide learning (CTRL[14])
) (
    // These two lines tell Vivado that s_axi runs on clk and resets with resetn.
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET resetn" *)
    input             clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 resetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input             resetn,

    // ---- pixel stream (from capture_top) ----
    input             pix_valid,
    input       [7:0] pix_data,
    input      [10:0] pix_x,
    input      [10:0] pix_y,
    input             pix_sof,
    input             pix_eof,

    // ---- AXI4-Lite from Linux (via the SmartConnect) ----
    input      [15:0] s_axi_awaddr,
    input             s_axi_awvalid,
    output            s_axi_awready,
    input      [31:0] s_axi_wdata,
    input       [3:0] s_axi_wstrb,
    input             s_axi_wvalid,
    output            s_axi_wready,
    output      [1:0] s_axi_bresp,
    output            s_axi_bvalid,
    input             s_axi_bready,
    input      [15:0] s_axi_araddr,
    input             s_axi_arvalid,
    output            s_axi_arready,
    output     [31:0] s_axi_rdata,
    output      [1:0] s_axi_rresp,
    output            s_axi_rvalid,
    input             s_axi_rready,

    // ---- to the display (tracking_display_cdc), Kevin's I4 + I3 ----
    output            trk_valid,
    output      [1:0] trk_state,
    output     [13:0] trk_x,
    output     [13:0] trk_y,
    output     [15:0] trk_vx,
    output     [15:0] trk_vy,
    output            pred_valid,
    output     [13:0] pred_y,
    output     [11:0] pred_frames,
    output            evt_bounce,
    output            evt_hit,
    output     [15:0] trk_frame,
    output      [9:0] win_x0,
    output      [9:0] win_x1,
    output      [9:0] win_y0,
    output      [9:0] win_y1,
    output            win_all,
    output      [9:0] rod_x,
    output    [255:0] mask_lines,        // the 8 rod masks (MASK0..7 registers)
    output     [63:0] mask_slopes,       // their slopes (0x60..0x7C registers)
    output            show_masks,        // CTRL[9]

    // ---- v6: to the display (all change only when Linux writes a register) ----
    output     [31:0] wall_lines,        // TRK_WALL: [9:0] top, [25:16] bottom (for the path)
    output     [31:0] disp_ctrl,         // DISP_CTRL: which extras to draw
    output            hud_we,            // text cell write (in THIS clock domain: the
    output     [11:0] hud_waddr,         //   display's text memory has a separate
    output     [15:0] hud_wdata,         //   write clock, connect it to clk)

    // goalie (foos_goalie_axi): the tracker's confidence, same as TRK_INFO[3:0]
    output      [3:0] trk_conf           // trk_k: sightings since the last hit or new track
);

    // =========================================================================
    // Registers (settings + status)
    // =========================================================================
    wire [31:0] ctrl, crop_x, crop_y, blob, ball, trk_gain, trk_rod, trk_wall, trk_win, trk_xwall;
    wire [255:0] masks;
    wire  [63:0] slopes;
    wire        learn_start;

    // detector outputs
    wire        meas_valid, meas_found;
    wire [13:0] meas_x, meas_y;
    wire [11:0] meas_n;
    wire        meas_partial;
    wire [15:0] meas_frame;
    wire        bg_ready, learning, seed_valid;
    wire  [1:0] look_src;
    wire [10:0] best_count;

    // status words for Linux (bit layout: see vision_regs.v)
    wire [31:0] st_det_pos  = {bg_ready, meas_found, meas_y, 2'b00, meas_x};
    wire [31:0] st_det_info = {4'd0, meas_partial, best_count, seed_valid, learning, look_src, meas_n};
    wire [31:0] st_trk_pos  = {trk_state, trk_y, 2'b00, trk_x};
    wire [31:0] st_trk_vel  = {trk_vy, trk_vx};
    wire [31:0] st_trk_pred = {2'b00, evt_hit, evt_bounce, pred_frames,
                               pred_valid, 1'b0, pred_y};
    wire [31:0] st_frame    = {trk_frame, meas_frame};
    wire  [3:0] trk_k;
    wire  [4:0] trk_gap;
    wire [31:0] st_trk_info = {23'd0, trk_gap, trk_k};

    wire        held, goal;                 // ball_held: a player covers the ball / it's in a goal
    wire  [2:0] held_rod;
    wire [13:0] held_x, held_y;
    wire [31:0] trk_goal;
    wire [31:0] st_held_pos  = {2'd0, held_y, 2'd0, held_x};
    wire [31:0] st_held_info = {25'd0, held_rod, 2'd0, goal, held};

    vision_regs regs (
        .clk(clk), .resetn(resetn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata),   .s_axi_wstrb(s_axi_wstrb),
        .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready),
        .s_axi_bresp(s_axi_bresp),   .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready),
        .s_axi_rdata(s_axi_rdata),   .s_axi_rresp(s_axi_rresp),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        .ctrl(ctrl), .crop_x(crop_x), .crop_y(crop_y), .blob(blob), .ball(ball),
        .trk_gain(trk_gain), .trk_rod(trk_rod), .trk_wall(trk_wall), .trk_win(trk_win),
        .trk_xwall(trk_xwall), .trk_goal(trk_goal),
        .masks(masks), .mask_slopes(slopes), .learn_start(learn_start),
        .st_det_pos(st_det_pos), .st_det_info(st_det_info), .st_trk_pos(st_trk_pos),
        .st_trk_vel(st_trk_vel), .st_trk_pred(st_trk_pred), .st_frame(st_frame),
        .st_trk_info(st_trk_info), .st_held_pos(st_held_pos), .st_held_info(st_held_info),
        .log_data(log_rd_data), .log_head(log_head), .log_count(log_count),
        .log_raddr(log_raddr),
        .disp_ctrl(disp_ctrl), .hud_we(hud_we), .hud_waddr(hud_waddr), .hud_wdata(hud_wdata)
    );

    // =========================================================================
    // Track log (v6): one record per tracker frame, for Linux (stats, replay)
    // =========================================================================
    wire [127:0] log_rd_data;
    wire  [12:0] log_head, log_raddr;
    wire  [31:0] log_count;

    // the record (layout: see track_log.v). The detector's meas_* outputs hold
    // their values until the next frame, so they still belong to this frame
    // when ball_track finishes it.
    wire [127:0] log_record = {
        look_src, learning, meas_partial, meas_y, meas_x,                    // word 3
        trk_k, evt_bounce, evt_hit, pred_frames, pred_y,                     // word 2
        trk_vy, trk_vx,                                                      // word 1
        meas_found, pred_valid, trk_state, trk_y, trk_x                      // word 0
    };

    track_log log (
        .clk(clk), .rst(!resetn),
        .wr_en(trk_valid), .wr_data(log_record), .freeze(ctrl[13]),
        .rd_addr(log_raddr), .rd_data(log_rd_data),
        .head(log_head), .count(log_count)
    );

    assign wall_lines = trk_wall;

    assign rod_x      = trk_rod[9:0];
    assign mask_lines = masks;
    assign mask_slopes = slopes;
    assign show_masks = ctrl[9];

    // =========================================================================
    // Detection
    // =========================================================================
    ball_detect #(.LEARN_FRAMES(LEARN_FRAMES), .SLIDE_FRAMES(SLIDE_FRAMES)) detect (
        .clk(clk), .resetn(resetn),
        .pix_valid(pix_valid), .pix_data(pix_data), .pix_x(pix_x), .pix_y(pix_y),
        .pix_sof(pix_sof), .pix_eof(pix_eof),
        // settings
        .threshold   (ctrl[7:0]),
        .bright_mode (ctrl[8]),
        .bright_only (ctrl[10]),
        .auto_relearn(ctrl[11]),
        .rescue_on(ctrl[12]),
        .learn_start (learn_start),
        .slide_mode  (ctrl[14]),
        .cut_fix     (ctrl[15]),
        .crop_x0(crop_x[9:0]), .crop_x1(crop_x[25:16]),
        .crop_y0(crop_y[9:0]), .crop_y1(crop_y[25:16]),
        .min_count(blob[9:0]), .max_count(blob[25:16]), .ball_area(ball[9:0]),
        .masks(masks), .mask_slopes(slopes),
        // search window from the tracker
        .win_x0(win_x0), .win_x1(win_x1), .win_y0(win_y0), .win_y1(win_y1), .win_all(win_all),
        // measurement to the tracker
        .meas_valid(meas_valid), .meas_found(meas_found),
        .meas_x(meas_x), .meas_y(meas_y), .meas_n(meas_n), .meas_frame(meas_frame),
        .meas_partial(meas_partial),
        // status
        .bg_ready(bg_ready), .learning(learning), .look_src(look_src),
        .seed_valid(seed_valid), .best_count(best_count)
    );

    // =========================================================================
    // Tracking and prediction (Kevin's block; its reset is active-HIGH)
    // =========================================================================
    ball_track #(.IMG_W(640), .IMG_H(400)) track (
        .pix_clk(clk), .rst(!resetn),
        .meas_valid(meas_valid), .meas_found(meas_found),
        .meas_x(meas_x), .meas_y(meas_y), .meas_n(meas_n), .meas_frame(meas_frame),
        .meas_partial(meas_partial),
        .trk_alpha(trk_gain[7:0]),     .trk_beta(trk_gain[15:8]),
        .trk_rod_x(trk_rod[9:0]),      .trk_hit_thresh(trk_rod[23:16]),
        .trk_wall_top(trk_wall[9:0]),  .trk_wall_bot(trk_wall[25:16]),
        .trk_wall_left(trk_xwall[9:0]), .trk_wall_right(trk_xwall[25:16]),
        .ball_area(ball[9:0]),
        .trk_win_half(trk_win[7:0]),   .trk_coast_max(trk_win[15:8]),
        .win_x0(win_x0), .win_x1(win_x1), .win_y0(win_y0), .win_y1(win_y1), .win_all(win_all),
        .trk_valid(trk_valid), .trk_state(trk_state), .trk_x(trk_x), .trk_y(trk_y),
        .trk_vx(trk_vx), .trk_vy(trk_vy),
        .pred_valid(pred_valid), .pred_y(pred_y), .pred_frames(pred_frames),
        .evt_bounce(evt_bounce), .evt_hit(evt_hit), .trk_frame(trk_frame),
        .trk_k(trk_k), .trk_gap(trk_gap)
    );

    // =========================================================================
    // Covered by a player? (the ball vanished next to a rod)
    // =========================================================================
    ball_held covered (
        .clk(clk), .resetn(resetn),
        .trk_valid(trk_valid), .trk_state(trk_state), .trk_vx(trk_vx),
        .meas_found(meas_found), .meas_x(meas_x), .meas_y(meas_y),
        .masks(masks), .mask_slopes(slopes),
        .goal_y0(trk_goal[9:0]), .goal_y1(trk_goal[25:16]),
        .held(held), .goal(goal), .held_rod(held_rod), .held_x(held_x), .held_y(held_y)
    );

    // confidence out to the goalie strategy (foos_goalie_axi)
    assign trk_conf = trk_k;

endmodule
