`timescale 1ns / 1ps
// =============================================================================
// ball_track.v - FoosPGA block 3: ball tracking and prediction
//   (Kevin Zhang's tracker, reworked in v5 after the real-table tests)
// =============================================================================
//
// Takes one I2 ball measurement per frame and produces the I4 track state
// plus the I3 search window for the next frame. Ports are the same as
// Kevin's version, plus the end walls (trk_wall_left / trk_wall_right) and
// the expected ball size (ball_area).
//
// Number formats (same as Kevin's): positions inside are px x 256 (19-bit
// signed), velocity is px/frame x 256 (16-bit signed). Ports use px x 16.
//
// WHAT IT DOES EACH FRAME
//   1. Predict where the ball is now: last position + velocity, mirrored off
//      any of the 4 walls it would have hit (side walls AND end walls).
//   2. Ball not seen: coast on the prediction. Give up after coast_max frames.
//   3. Ball seen: compare with the prediction ("residual"), then either
//        - update position and speed with an alpha-beta filter, or
//        - decide the ball was HIT (residual too big) and start over there.
//   4. Predict where the ball crosses the goalie rod (folding off the side
//      walls), and choose the search window for the next frame.
//
// WHAT CHANGED FROM KEVIN'S VERSION (and why -- found with the real-table tests)
//   a) Speed from ANY two sightings, not just two in a row. "gap" counts the
//      frames since the last sighting, and the speed update is divided by it.
//      Before: a fast ball that was only seen every 2nd or 3rd frame (it hides
//      under the rods) never got a speed, so the tracker never predicted.
//   b) Fast start-up ("sighting count" k): after the first sighting the filter
//      gains start at 1 and come down to the alpha/beta registers over 6
//      sightings (an "expanding memory" filter: each early estimate is the
//      best straight-line fit to the sightings so far). Before: the 2nd
//      sighting set the speed, then the small beta took ~10 frames to settle.
//   c) After a hit the old speed is THROWN AWAY (Kevin's kept it when the
//      sighting before the hit was missed, so the tracker coasted the wrong
//      way, sometimes for 15 frames).
//   d) End-wall bounces (trk_wall_left/right), like the side walls. Before:
//      after bouncing off an end wall the tracker coasted through the wall.
//   e) While the speed is unknown (k = 1) the next window is UNK_GROW px
//      bigger, because the ball can be going anywhere.
//   f) A WEAK sighting -- partly under a rod mask (meas_partial from the
//      detector) or fewer than 3/4 of ball_area pixels -- has a biased centre.
//      It still moves the position, but it can't START a speed estimate,
//      and it updates the speed with half the gain.
//   g) A measurement that is impossibly far from a fresh sighting
//      (more than VMAX px per frame) starts a new track instead of making a
//      crazy speed.
//
// One frame takes about 50-80 clocks (the contract allows 500). A
// meas_valid that arrives while busy is ignored.
// =============================================================================

module ball_track #(
    parameter IMG_W           = 640,  // image width, pixels
    parameter IMG_H           = 400,  // image height, pixels
    parameter COAST_GROW      = 4,    // window grows this many px per coasted frame
    parameter UNK_GROW        = 24,   // extra window while the speed is unknown, px
    parameter VMAX            = 40,   // fastest believable ball, px per frame
    parameter WIN_GROW_MAX    = 40,   // the window never grows more than this, px
    parameter PRED_MIN_K      = 2,    // sightings needed before predicting (2 = as soon
                                      // as there is a speed)
    parameter WEAK_MODE       = 1,    // weak sightings: 0 ignore, 1 half speed gain once
                                      // the speed is known, 2 also can't start a speed
    parameter PRED_MAX_FRAMES = 255   // no prediction if the crossing is further away (max 4095)
) (
    input  wire               pix_clk,
    input  wire               rst,

    // I2: ball measurement from detection
    input  wire               meas_valid,
    input  wire               meas_found,
    input  wire        [13:0] meas_x,
    input  wire        [13:0] meas_y,
    input  wire        [11:0] meas_n,       // pixels in the blob (used for "mostly hidden")
    input  wire               meas_partial, // detector: part of the ball is under a rod mask
    input  wire        [15:0] meas_frame,

    // I6: settings from the register bank
    input  wire         [7:0] trk_alpha,
    input  wire         [7:0] trk_beta,
    input  wire         [9:0] trk_rod_x,
    input  wire         [9:0] trk_wall_top,
    input  wire         [9:0] trk_wall_bot,
    input  wire         [9:0] trk_wall_left,   // end walls (ball centre limits)
    input  wire         [9:0] trk_wall_right,
    input  wire         [7:0] trk_win_half,
    input  wire         [7:0] trk_coast_max,
    input  wire         [7:0] trk_hit_thresh,
    input  wire         [9:0] ball_area,       // pixels in a fully visible ball

    // I3: search window for the next frame
    output reg          [9:0] win_x0,
    output reg          [9:0] win_x1,
    output reg          [9:0] win_y0,
    output reg          [9:0] win_y1,
    output reg                win_all,

    // I4: track state
    output reg                trk_valid,
    output reg          [1:0] trk_state,
    output reg         [13:0] trk_x,
    output reg         [13:0] trk_y,
    output reg  signed [15:0] trk_vx,
    output reg  signed [15:0] trk_vy,
    output reg                pred_valid,
    output reg         [13:0] pred_y,
    output reg         [11:0] pred_frames,
    output reg                evt_bounce,
    output reg                evt_hit,
    output reg         [15:0] trk_frame,
    output reg          [3:0] trk_k,       // sightings in this track (1 = speed not known yet)
    output reg          [4:0] trk_gap      // frames since the last sighting
);

    // ------------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------------
    localparam [1:0] SEARCHING = 2'd0, LOCKED = 2'd1, COASTING = 2'd2;

    localparam FOLD_ITERS = 16;   // fold loop limit, one iteration per clock
    localparam DIV_BITS   = 24;   // divider numerator width
    localparam GAP_MAX    = 16;   // longest gap the speed update can use (reciprocal table size)

    // State machine states, in the order a frame walks through them
    localparam [4:0]
        S_IDLE    = 5'd0,   // wait for meas_valid, latch inputs and settings
        S_PREDICT = 5'd1,   // predict one frame ahead (or start a track)
        S_BOUNCE  = 5'd2,   // mirror the prediction off the walls
        S_RESID   = 5'd3,   // residual if found, coast if not
        S_ABS     = 5'd4,   // |residual|, look up the gains
        S_GAIN    = 5'd5,   // pick the gains for this update
        S_GAIN2   = 5'd6,   // speed gain / gap
        S_GAIN3   = 5'd7,   // half the speed gain for a weak sighting
        S_MUL     = 5'd8,   // gain x residual products
        S_DECIDE  = 5'd9,   // new track, hit, or alpha-beta update
        S_CLAMP   = 5'd10,  // keep the position inside the walls
        S_PRED0   = 5'd11,  // distance to the rod
        S_PRED1   = 5'd12,  // coming at the rod? start the divider
        S_DIV     = 5'd13,  // t = rod_dist / vx, one quotient bit per clock
        S_PMUL    = 5'd14,  // vy x t
        S_PUNF    = 5'd15,  // straight-line y at the rod
        S_FOLD0   = 5'd16,  // start folding between the walls
        S_FOLD    = 5'd17,  // add/subtract the period until in range
        S_FLIP    = 5'd18,  // mirror if in a reflected copy
        S_WIN     = 5'd19,  // next window center and half-size
        S_WIN2    = 5'd20,  // window edges, clamped to the image
        S_OUT     = 5'd21;  // drive I3/I4 and pulse trk_valid

    // ------------------------------------------------------------------
    // Saturation helpers
    // ------------------------------------------------------------------
    // Saturate to the 19-bit signed position range
    function signed [18:0] sat_pos;
        input signed [35:0] v;
        begin
            if (v > 36'sd262143)       sat_pos = {1'b0, {18{1'b1}}};
            else if (v < -36'sd262144) sat_pos = {1'b1, {18{1'b0}}};
            else                       sat_pos = v[18:0];
        end
    endfunction

    // Saturate to the 16-bit signed velocity range
    function signed [15:0] sat_vel;
        input signed [35:0] v;
        begin
            if (v > 36'sd32767)       sat_vel = {1'b0, {15{1'b1}}};
            else if (v < -36'sd32768) sat_vel = {1'b1, {15{1'b0}}};
            else                      sat_vel = v[15:0];
        end
    endfunction

    // Start-up gains (x 256) for the k-th sighting of a track. These are the
    // "expanding memory" alpha-beta gains: alpha = 2(2k-1)/(k(k+1)),
    // beta = 6/(k(k+1)). k = 2 gives alpha = beta = 1: position = this
    // sighting, speed = (this - last) / gap. They come down toward the alpha /
    // beta registers, and the larger of the two is used.
    function [8:0] alpha_k;
        input [3:0] k;
        begin
            case (k)
                4'd2:    alpha_k = 9'd256;
                4'd3:    alpha_k = 9'd213;
                4'd4:    alpha_k = 9'd179;
                4'd5:    alpha_k = 9'd154;
                4'd6:    alpha_k = 9'd134;
                4'd7:    alpha_k = 9'd119;
                default: alpha_k = 9'd0;     // k >= 8: just the register
            endcase
        end
    endfunction

    function [8:0] beta_k;
        input [3:0] k;
        begin
            case (k)
                4'd2:    beta_k = 9'd256;
                4'd3:    beta_k = 9'd128;
                4'd4:    beta_k = 9'd77;
                4'd5:    beta_k = 9'd51;
                4'd6:    beta_k = 9'd37;
                4'd7:    beta_k = 9'd27;
                default: beta_k = 9'd0;
            endcase
        end
    endfunction

    // 256 / gap, for dividing the speed correction by the frames since the
    // last sighting (gap 1..16)
    function [8:0] recip;
        input [4:0] g;
        begin
            case (g)
                5'd1:  recip = 9'd256;
                5'd2:  recip = 9'd128;
                5'd3:  recip = 9'd85;
                5'd4:  recip = 9'd64;
                5'd5:  recip = 9'd51;
                5'd6:  recip = 9'd43;
                5'd7:  recip = 9'd37;
                5'd8:  recip = 9'd32;
                5'd9:  recip = 9'd28;
                5'd10: recip = 9'd26;
                5'd11: recip = 9'd23;
                5'd12: recip = 9'd21;
                5'd13: recip = 9'd20;
                5'd14: recip = 9'd18;
                5'd15: recip = 9'd17;
                default: recip = 9'd16;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------
    reg         [4:0] fsm;

    // Inputs and settings latched on meas_valid, held for the whole frame
    reg               found_r;
    reg               weak_r;            // measurement mostly hidden (see f above)
    reg signed [18:0] mx, my;            // measurement, px x 256
    reg        [15:0] frame_r;
    reg         [8:0] alpha_reg, beta_reg;
    reg signed [18:0] top, bot, rod;     // walls and rod, px x 256
    reg signed [18:0] left, right;       // end walls, px x 256
    reg signed [19:0] span, period;      // bot - top, 2 x span
    reg        [15:0] hit_thr;           // hit threshold, px x 256
    reg         [7:0] win_half_r, coast_max_r;

    // Tracker state, kept from frame to frame
    reg         [1:0] state;
    reg signed [18:0] x, y;
    reg signed [15:0] vx, vy;
    reg         [3:0] k;                 // sightings in this track (1 = speed unknown), max 8
    reg         [4:0] gap;               // frames from the last sighting to the next frame

    // Per-frame working registers
    reg signed [18:0] xp, yp;            // one-frame prediction
    reg signed [15:0] vxp, vyp;          // speed after any wall bounce
    reg signed [19:0] rx, ry;            // residual = measurement - prediction
    reg        [19:0] arx, ary;          // |rx|, |ry|
    reg         [8:0] a_tab, b_tab;      // start-up gains for this sighting
    reg         [8:0] a_use;             // alpha used, x 256
    reg         [8:0] b_big;             // beta used (before dividing by the gap), x 256
    reg         [8:0] rcp;               // 256 / gap
    reg        [17:0] b_div;             // b_big x rcp
    reg         [8:0] b_use;             // beta / gap used, x 256
    reg        [19:0] hit_lim;           // hit threshold grown by the gap, px x 256
    reg        [19:0] jump_lim;          // VMAX x gap, px x 256
    reg signed [29:0] p_ax, p_ay;        // alpha x residual
    reg signed [29:0] p_bx, p_by;        // beta x residual
    reg               ev_bounce, ev_hit;
    reg signed [20:0] rod_dist;          // rod - x ("dist" is a SystemVerilog keyword)
    reg        [16:0] div_rem;
    reg        [23:0] div_quo;           // numerator in, quotient out (frames x 16)
    reg        [15:0] div_den;
    reg         [4:0] div_cnt;
    reg        [11:0] pf;                // whole frames to the rod
    reg signed [33:0] p_vt;              // vy x t
    reg signed [29:0] y_unf;             // straight-line y at the rod
    reg signed [30:0] fu;                // fold working value, relative to top
    reg         [4:0] fold_it;
    reg               pred_ok;
    reg        [13:0] pred_y_n;
    reg        [11:0] pred_f_n;
    reg signed [19:0] cx;                // next window center x, px x 256
    reg signed [18:0] cy;                // next window center y, px x 256
    reg        [15:0] half;              // window half-size, px
    reg         [9:0] wx0, wx1, wy0, wy1;

    // ------------------------------------------------------------------
    // Arithmetic on the registered values (all wide enough not to overflow)
    // ------------------------------------------------------------------
    wire signed [35:0] x_plus_vx  = x + vx;
    wire signed [35:0] y_plus_vy  = y + vy;
    wire signed [35:0] yp_mir_top = top + top - yp;
    wire signed [35:0] yp_mir_bot = bot + bot - yp;
    wire signed [35:0] xp_mir_lft = left + left - xp;
    wire signed [35:0] xp_mir_rgt = right + right - xp;
    wire signed [35:0] neg_vx     = -vx;
    wire signed [35:0] neg_vy     = -vy;
    wire signed [35:0] filt_x     = xp + (p_ax >>> 8);
    wire signed [35:0] filt_y     = yp + (p_ay >>> 8);
    wire signed [35:0] filt_vx    = vxp + (p_bx >>> 8);
    wire signed [35:0] filt_vy    = vyp + (p_by >>> 8);
    wire       [19:0] miss       = (arx > ary) ? arx : ary;   // Chebyshev distance

    // "Mostly hidden" test: 4 x n < 3 x ball_area
    wire       [13:0] n_x4       = {meas_n, 2'b00};
    wire       [13:0] area_x3    = {3'd0, ball_area, 1'b0} + {4'd0, ball_area};

    // How much bigger than win_half the next window is: COAST_GROW per frame
    // unseen, plus UNK_GROW while the speed is unknown (capped at WIN_GROW_MAX)
    wire        [9:0] grow = COAST_GROW * (gap - 5'd1) + ((k == 4'd1) ? UNK_GROW : 0);

    // Is the defended rod on the right half of the table? (then shots come from the left)
    wire signed [19:0] lr_sum    = left + right;
    wire               rod_right = ({rod, 1'b0} > lr_sum);

    // Next sighting number (stops at 8)
    wire        [3:0] k_next     = (k == 4'd8) ? 4'd8 : k + 4'd1;
    // gap used for the speed update (the table stops at 16)
    wire        [4:0] gap_c      = (gap > GAP_MAX) ? GAP_MAX : gap;

    // Position clamped to the walls: min with the far wall, then max with the near wall
    wire signed [18:0] y_min_bot  = (y > bot) ? bot : y;
    wire signed [18:0] y_clamped  = (y_min_bot < top) ? top : y_min_bot;
    wire signed [18:0] x_min_rgt  = (x > right) ? right : x;
    wire signed [18:0] x_clamped  = (x_min_rgt < left) ? left : x_min_rgt;

    // Divider inputs
    wire        [20:0] abs_dist   = rod_dist[20] ? -rod_dist : rod_dist;
    wire        [15:0] avx        = vx[15] ? (~vx + 16'd1) : vx;
    // One restoring-divider step
    wire        [16:0] rem_sh     = {div_rem[15:0], div_quo[23]};
    wire               rem_ge     = rem_sh >= {1'b0, div_den};
    wire        [16:0] rem_sub    = rem_sh - {1'b0, div_den};

    // Fold result
    wire signed [30:0] fu_flip    = (fu > span) ? (period - fu) : fu;
    wire signed [30:0] y_fold     = top + fu_flip;

    // Window center, mirrored off a wall at most once
    wire signed [35:0] cy_mir_top = top + top - y_plus_vy;
    wire signed [35:0] cy_mir_bot = bot + bot - y_plus_vy;
    wire signed [35:0] cx_mir_lft = left + left - x_plus_vx;
    wire signed [35:0] cx_mir_rgt = right + right - x_plus_vx;

    // Window edges in whole pixels: floor(c) - half .. ceil(c) + half
    wire signed [35:0] half_s     = $signed({1'b0, half});
    wire signed [35:0] ex0        = (cx >>> 8) - half_s;
    wire signed [35:0] ex1        = ((cx + 255) >>> 8) + half_s;
    wire signed [35:0] ey0        = (cy >>> 8) - half_s;
    wire signed [35:0] ey1        = ((cy + 255) >>> 8) + half_s;

    // I4 position outputs: px x 256 -> px x 16, clamped to the image
    wire signed [18:0] x_q4       = x >>> 4;
    wire signed [18:0] y_q4       = y >>> 4;

    // Clamp a value to [0, max]
    function [13:0] clamp_u;
        input signed [35:0] v;
        input        [13:0] max;
        begin
            if (v < 0)                          clamp_u = 14'd0;
            else if (v > $signed({22'd0, max})) clamp_u = max;
            else                                clamp_u = v[13:0];
        end
    endfunction

    // ------------------------------------------------------------------
    // State machine
    // ------------------------------------------------------------------
    always @(posedge pix_clk) begin
        if (rst) begin
            fsm         <= S_IDLE;
            state       <= SEARCHING;
            x           <= 19'sd0;
            y           <= 19'sd0;
            vx          <= 16'sd0;
            vy          <= 16'sd0;
            k           <= 4'd0;
            gap         <= 5'd1;
            // Outputs: no ball, search the whole frame
            trk_valid   <= 1'b0;
            trk_state   <= SEARCHING;
            trk_x       <= 14'd0;
            trk_y       <= 14'd0;
            trk_vx      <= 16'sd0;
            trk_vy      <= 16'sd0;
            pred_valid  <= 1'b0;
            pred_y      <= 14'd0;
            pred_frames <= 12'd0;
            evt_bounce  <= 1'b0;
            evt_hit     <= 1'b0;
            trk_frame   <= 16'd0;
            trk_k       <= 4'd0;
            trk_gap     <= 5'd0;
            win_all     <= 1'b1;
            win_x0      <= 10'd0;
            win_x1      <= IMG_W - 1;
            win_y0      <= 10'd0;
            win_y1      <= IMG_H - 1;
        end else begin
            trk_valid <= 1'b0;

            case (fsm)
            // Wait for a measurement; latch it and the settings for this frame
            S_IDLE: if (meas_valid) begin
                found_r     <= meas_found;
                // weak sighting: partly under a mask, or n < 3/4 of the ball
                weak_r      <= meas_partial || (n_x4 < area_x3);
                mx          <= $signed({1'b0, meas_x, 4'b0});
                my          <= $signed({1'b0, meas_y, 4'b0});
                frame_r     <= meas_frame;
                alpha_reg   <= {1'b0, trk_alpha};
                beta_reg    <= {1'b0, trk_beta};
                top         <= $signed({1'b0, trk_wall_top, 8'b0});
                bot         <= $signed({1'b0, trk_wall_bot, 8'b0});
                left        <= $signed({1'b0, trk_wall_left, 8'b0});
                right       <= $signed({1'b0, trk_wall_right, 8'b0});
                rod         <= $signed({1'b0, trk_rod_x, 8'b0});
                span        <= $signed({2'b0, trk_wall_bot, 8'b0}) - $signed({2'b0, trk_wall_top, 8'b0});
                period      <= $signed({1'b0, trk_wall_bot, 9'b0}) - $signed({1'b0, trk_wall_top, 9'b0});
                hit_thr     <= {trk_hit_thresh, 8'b0};
                win_half_r  <= trk_win_half;
                coast_max_r <= trk_coast_max;
                ev_bounce   <= 1'b0;
                ev_hit      <= 1'b0;
                pred_ok     <= 1'b0;
                fsm         <= S_PREDICT;
            end

            // Predict one frame ahead. While SEARCHING, a found ball is a
            // first sighting: start a track there, speed unknown (k = 1).
            S_PREDICT: begin
                if (state == SEARCHING) begin
                    if (found_r) begin
                        x     <= mx;
                        y     <= my;
                        vx    <= 16'sd0;
                        vy    <= 16'sd0;
                        k     <= 4'd1;
                        gap   <= 5'd1;
                        state <= LOCKED;
                    end
                    fsm <= S_PRED0;
                end else begin
                    xp  <= sat_pos(x_plus_vx);
                    yp  <= sat_pos(y_plus_vy);
                    vxp <= vx;
                    vyp <= vy;
                    fsm <= S_BOUNCE;
                end
            end

            // Wall bounces on the prediction, so the residual compares like
            // with like. Side walls flip vy, end walls flip vx.
            S_BOUNCE: begin
                if (yp < top) begin
                    yp        <= sat_pos(yp_mir_top);
                    vyp       <= sat_vel(neg_vy);
                    ev_bounce <= 1'b1;
                end else if (yp > bot) begin
                    yp        <= sat_pos(yp_mir_bot);
                    vyp       <= sat_vel(neg_vy);
                    ev_bounce <= 1'b1;
                end
                if (xp < left) begin
                    xp        <= sat_pos(xp_mir_lft);
                    vxp       <= sat_vel(neg_vx);
                    ev_bounce <= 1'b1;
                end else if (xp > right) begin
                    xp        <= sat_pos(xp_mir_rgt);
                    vxp       <= sat_vel(neg_vx);
                    ev_bounce <= 1'b1;
                end
                fsm <= S_RESID;
            end

            // Found: residual. Not found: coast on the prediction, and give
            // up after coast_max frames without a sighting.
            S_RESID: begin
                if (found_r) begin
                    rx  <= mx - xp;
                    ry  <= my - yp;
                    fsm <= S_ABS;
                end else begin
                    x     <= xp;
                    y     <= yp;
                    state <= COASTING;
                    vx    <= vxp;
                    vy    <= vyp;
                    if ({3'd0, gap} > coast_max_r || gap == 5'd31) begin
                        // lost it: back to searching the whole frame
                        state <= SEARCHING;
                        x     <= 19'sd0;
                        y     <= 19'sd0;
                        vx    <= 16'sd0;
                        vy    <= 16'sd0;
                        k     <= 4'd0;
                        gap   <= 5'd1;
                    end else begin
                        gap   <= gap + 5'd1;
                    end
                    fsm <= S_PRED0;
                end
            end

            // Residual magnitudes, and the start-up gains for this sighting
            S_ABS: begin
                arx      <= rx[19] ? -rx : rx;
                ary      <= ry[19] ? -ry : ry;
                a_tab    <= alpha_k(k_next);
                b_tab    <= beta_k(k_next);
                rcp      <= recip(gap_c);
                // the hit threshold grows with the gap like the window does
                hit_lim  <= {4'd0, hit_thr} + ((gap - 5'd1) * COAST_GROW * 256);
                jump_lim <= gap * VMAX * 256;
                fsm      <= S_GAIN;
            end

            // Gains: the larger of the start-up gain and the register
            S_GAIN: begin
                a_use <= (a_tab > alpha_reg) ? a_tab : alpha_reg;
                b_big <= (b_tab > beta_reg)  ? b_tab : beta_reg;
                fsm   <= S_GAIN2;
            end

            // The speed gain is divided by the gap. A weak sighting gets half
            // of it once the speed is known.
            S_GAIN2: begin
                b_div <= b_big * rcp;
                fsm   <= S_GAIN3;
            end

            // weak sighting? (only matters once the speed is known)
            S_GAIN3: begin
                if (weak_r && WEAK_MODE != 0 && k != 4'd1)
                    b_use <= b_div[16:9];           // (beta / gap) / 2
                else
                    b_use <= b_div[16:8];           //  beta / gap
                fsm   <= S_MUL;
            end

            // gain x residual (mapped to DSP blocks)
            S_MUL: begin
                p_ax <= $signed({1'b0, a_use}) * rx;
                p_ay <= $signed({1'b0, a_use}) * ry;
                p_bx <= $signed({1'b0, b_use}) * rx;
                p_by <= $signed({1'b0, b_use}) * ry;
                fsm  <= S_DECIDE;
            end

            // New track, hit, or alpha-beta update
            S_DECIDE: begin
                if (k == 4'd1 && ((weak_r && WEAK_MODE == 2) || miss > jump_lim)) begin
                    // Speed still unknown and this sighting can't give it
                    // (mostly hidden, or impossibly far): restart here.
                    // A far jump is reported as a hit.
                    if (miss > jump_lim) ev_hit <= 1'b1;
                    x   <= mx;
                    y   <= my;
                    vx  <= 16'sd0;
                    vy  <= 16'sd0;
                    k   <= 4'd1;
                end else if (k != 4'd1 && miss > hit_lim) begin
                    // Hit: jump to the measurement, the old speed is wrong now
                    ev_hit <= 1'b1;
                    x      <= mx;
                    y      <= my;
                    vx     <= 16'sd0;
                    vy     <= 16'sd0;
                    k      <= 4'd1;
                end else begin
                    // Alpha-beta filter (gains are x 256, so shift right by 8)
                    x  <= sat_pos(filt_x);
                    y  <= sat_pos(filt_y);
                    vx <= sat_vel(filt_vx);
                    vy <= sat_vel(filt_vy);
                    k  <= k_next;
                end
                gap   <= 5'd1;
                state <= LOCKED;
                fsm   <= S_CLAMP;
            end

            // Keep the position inside the walls
            S_CLAMP: begin
                y   <= y_clamped;
                x   <= x_clamped;
                fsm <= S_PRED0;
            end

            // Prediction at the defending rod
            S_PRED0: begin
                rod_dist <= rod - x;
                fsm      <= S_PRED1;
            end

            // Only if tracking, speed known (k >= PRED_MIN_K), and coming at the rod
            // from the FRONT (the playfield side: the side the table's middle
            // is on). A ball behind the goalie is not a shot.
            S_PRED1: begin
                if (state != SEARCHING && k >= PRED_MIN_K && vx != 0 && rod_dist != 0 &&
                    ((rod_dist > 0) == (vx > 0)) && ((rod_dist > 0) == rod_right)) begin
                    div_rem <= 17'd0;
                    div_quo <= {abs_dist[19:0], 4'b0};   // |rod_dist| x 16 -> t in frames x 16
                    div_den <= avx;
                    div_cnt <= DIV_BITS;
                    fsm     <= S_DIV;
                end else begin
                    fsm <= S_WIN;
                end
            end

            // Unsigned restoring divider: one quotient bit per clock
            S_DIV: begin
                if (rem_ge) begin
                    div_rem <= rem_sub;
                    div_quo <= {div_quo[22:0], 1'b1};
                end else begin
                    div_rem <= rem_sh;
                    div_quo <= {div_quo[22:0], 1'b0};
                end
                div_cnt <= div_cnt - 5'd1;
                if (div_cnt == 5'd1) fsm <= S_PMUL;
            end

            // Crossing too far away -> no prediction; else vy x t
            S_PMUL: begin
                if (div_quo[23:4] <= PRED_MAX_FRAMES) begin
                    pf   <= div_quo[15:4];
                    p_vt <= vy * $signed({1'b0, div_quo[15:0]});
                    fsm  <= S_PUNF;
                end else begin
                    fsm <= S_WIN;
                end
            end

            // Straight-line y where the ball reaches the rod (t has 4 fraction bits)
            S_PUNF: begin
                y_unf <= y + (p_vt >>> 4);
                fsm   <= S_FOLD0;
            end

            S_FOLD0: begin
                fu      <= y_unf - top;
                fold_it <= 5'd0;
                fsm     <= S_FOLD;
            end

            // Fold back between the walls: add or subtract the period until
            // 0 <= fu < period, at most FOLD_ITERS times
            S_FOLD: begin
                if (span <= 0) begin
                    // Walls set wrong (bot <= top): crossing at the top wall
                    pred_ok  <= 1'b1;
                    pred_y_n <= top[17:4];
                    pred_f_n <= pf;
                    fsm      <= S_WIN;
                end else if (fu >= 0 && fu < period) begin
                    fsm <= S_FLIP;
                end else if (fold_it == FOLD_ITERS) begin
                    fsm <= S_WIN;                       // too many bounces: no prediction
                end else begin
                    fu      <= (fu < 0) ? fu + period : fu - period;
                    fold_it <= fold_it + 5'd1;
                end
            end

            // In a mirrored copy of the table: reflect back
            S_FLIP: begin
                pred_ok  <= 1'b1;
                pred_y_n <= y_fold[17:4];
                pred_f_n <= pf;
                fsm      <= S_WIN;
            end

            // Next window, centered on next frame's prediction (mirrored off
            // a wall). It grows while coasting, and more while the speed is unknown.
            S_WIN: begin
                if (x_plus_vx < left)       cx <= cx_mir_lft[19:0];
                else if (x_plus_vx > right) cx <= cx_mir_rgt[19:0];
                else                        cx <= x_plus_vx[19:0];
                if (y_plus_vy < top)        cy <= sat_pos(cy_mir_top);
                else if (y_plus_vy > bot)   cy <= sat_pos(cy_mir_bot);
                else                        cy <= y_plus_vy[18:0];
                if (grow > WIN_GROW_MAX)
                    half <= win_half_r + WIN_GROW_MAX;
                else
                    half <= win_half_r + grow;
                fsm  <= S_WIN2;
            end

            S_WIN2: begin
                wx0 <= clamp_u(ex0, IMG_W - 1);
                wx1 <= clamp_u(ex1, IMG_W - 1);
                wy0 <= clamp_u(ey0, IMG_H - 1);
                wy1 <= clamp_u(ey1, IMG_H - 1);
                fsm <= S_OUT;
            end

            // Drive I3 and I4 together and pulse trk_valid
            S_OUT: begin
                trk_valid   <= 1'b1;
                trk_state   <= state;
                trk_x       <= clamp_u(x_q4, (IMG_W - 1) * 16);
                trk_y       <= clamp_u(y_q4, (IMG_H - 1) * 16);
                trk_vx      <= vx;
                trk_vy      <= vy;
                pred_valid  <= pred_ok;
                pred_y      <= pred_ok ? pred_y_n : 14'd0;
                pred_frames <= pred_ok ? pred_f_n : 12'd0;
                evt_bounce  <= ev_bounce;
                evt_hit     <= ev_hit;
                trk_frame   <= frame_r;
                trk_k       <= k;
                trk_gap     <= gap - 5'd1;
                win_all     <= (state == SEARCHING);
                if (state == SEARCHING) begin
                    win_x0 <= 10'd0;
                    win_x1 <= IMG_W - 1;
                    win_y0 <= 10'd0;
                    win_y1 <= IMG_H - 1;
                end else begin
                    win_x0 <= wx0;
                    win_x1 <= wx1;
                    win_y0 <= wy0;
                    win_y1 <= wy1;
                end
                fsm <= S_IDLE;
            end

            default: fsm <= S_IDLE;
            endcase
        end
    end

endmodule
