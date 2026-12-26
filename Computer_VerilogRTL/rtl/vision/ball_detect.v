// =============================================================================
// ball_detect.v  --  ball finder (version 5): background subtraction
// =============================================================================
//
// VERSION 5 CHANGES (tested with game-like play: hits at the rods, pinned
// balls, kicking players, all rods sliding)
//   - BEST BOX IN THE WINDOW: the window test adds up every counted pixel in
//     the window as one blob. With a kicking foot in the window too, that
//     blob failed the checks and the ball was missed. Now, if it fails, the
//     32 x 32 search box INSIDE the window that looks most like the ball is
//     measured instead (PART 5 keeps the x/y sums per tile for this).
//   - BOX SHAPE: search boxes get the same shape checks as blobs (fill, long
//     side <= 3 x short side), so a seed can't land on a line or an edge.
//   - PARTLY HIDDEN flag (meas_partial): the ball is touching a rod mask, so
//     its centre is pulled away from the mask. ball_track trusts it less.
//   - RESCUE is now OFF by default (CTRL bit 12). With the v5 ball_track
//     (end-wall bounces, speed after a hit) it isn't needed, and it was the
//     main cause of locking onto kicking feet and moved wires.
//   - Box adder pipelined (3 clocks) so the 200 MHz timing stays easy.
//
// VERSION 4 CHANGES (tested on sequences built from photos of the real table)
//   - BRIGHTER-ONLY: a pixel counts only if it got BRIGHTER than the background
//     (the ball is white). Shadows, dark wires and black players moving into
//     view are ignored. (CTRL bit 10, on by default.)
//   - RESCUE: if the tracker is coasting (no ball in its window for 2 frames),
//     look at the best search candidate instead, so a ball that bounced or got
//     hit somewhere unexpected is found again right away. (v5: CTRL bit 12,
//     off by default.)
//   - SLANTED ROD MASKS: each mask has a slope, so it follows a leaning rod
//     and can be much narrower.
//   - AUTO RE-LEARN: if a big part of the table changes for several frames
//     (lights switched on/off), learn the background again by itself.
//     (CTRL bit 11, on by default.)
//   - Blobs may be up to 3 x longer than wide (fast balls are smeared streaks).
//   - NEW SIGHTING: the frame after the ball is found somewhere new, the
//     tracker doesn't know its speed yet, so look ACQ_GROW px wider than its
//     window (otherwise a fast ball is never seen twice in a row).
//
// WHY A VERSION 2
//   Version 1 called every pixel brighter than a threshold "ball". On the real
//   table the white players, white lines and shiny rods are as bright as the
//   ball, so that can't work. Version 2 uses the method from our Python tracker
//   (goalie_test/tracker.py, "diff" mode), which works well on the real table:
//
//     1. LEARN a picture of the table WITHOUT the ball (the "background").
//     2. A pixel is "changed" if  |pixel - background| > threshold.
//        Things that never move (lines, rods, players at rest) cancel out.
//     3. Ignore changed pixels inside the ROD MASKS (strips over the rods,
//        where moving players would show up) and outside the CROP window.
//        Then remove speckle: keep a pixel only if most of its 3 x 3
//        neighbourhood changed too (tracker.py's 3 x 3 "opening").
//     4. Ball position = CENTROID (average x, average y) of the changed pixels
//        in the area we're looking at, but only if they look like ONE ball
//        (the same blob checks as tracker.py):
//          - number of pixels between min_count and max_count
//          - they fill at least 3/8 of the box around them (a disc fills ~0.79)
//          - that box is no more than 2.5 times longer than it is wide
//
// WHERE IT LOOKS (one of three, chosen at the start of each frame)
//   WINDOW  Kevin's ball_track is following the ball: look only inside the
//           search window it sends us (win_x0..win_y1). Things changing
//           elsewhere on the table can't confuse us.
//   SEARCH  ball_track has no ball (win_all = 1): look at the whole crop
//           window, but don't report a ball yet. Instead, count changed
//           pixels in 32 x 32 boxes and remember the box whose count is
//           closest to the ball's area (the "seed"). See PART 5.
//   SEED    The frame after a search: look only in a small area around the
//           seed. If what's there passes the blob checks, report it.
//   So a new ball needs two frames in a row to be accepted: the hardware
//   version of tracker.py's "TENTATIVE" step. A player's foot flashing past
//   usually fails the blob checks and is never reported.
//
// OUTPUT  (once per frame, to Kevin's ball_track = its "I2" measurement input)
//   meas_valid   1 for one clock at the end of every frame, ball or not
//   meas_found   1 = a ball was found this frame
//   meas_x/y     centroid in pixels x 16 (4 fraction bits: 160 = 10.0 px)
//   meas_n       number of changed pixels in the area we looked at
//   meas_frame   frame counter
//
// MEMORY
//   The background is 640 x 400 bytes. Block RAM is nearly full (display
//   framebuffer + frame_to_bram), so this uses UltraRAM: 8 of the K26's 64.
//   Pixels are stored 8 per 64-bit word.
//
// TIMING
//   A pixel needs 4 clocks to get its background value out of the memory, so
//   the pixel stream is delayed by 4 clocks to stay lined up with it. The
//   speckle filter adds 2 clocks (and works one row behind the stream). meas_valid comes ~30 clocks
//   after the last pixel (the divider needs 24 clocks).
//
// KNOWN WEAKNESSES (ideas for later)
//   - If something ball-sized that is NOT the ball stays changed (a player
//     moved after learning), the search can keep picking it. Fix: re-learn
//     the background, or widen the rod masks.
//   - A white player's foot kicking out past its mask looks a lot like a
//     ball. The blob checks and the tracker's window usually keep it out.
//   - Only ONE blob is measured per frame. If the ball touches another
//     changed thing (a kicking foot), the blob checks usually fail and
//     ball_track coasts on its prediction for that frame.
//   - Where the ball is under a rod (masked), only its visible part counts,
//     so the centroid moves a little. ball_track coasts through short gaps.
//   - If the lighting changes, re-learn the background (automatic if
//     auto_relearn is on and the change is big).
// =============================================================================

`timescale 1ns / 1ps    // time units for simulation; ignored when building hardware

module ball_detect #(
    parameter LEARN_FRAMES = 64,  // learning lasts this many frames (every 4th is used)
    parameter SLIDE_FRAMES = 2048, // "slide" learning lasts this long (~10 s at 211 fps)
    parameter SEED_HALF    = 32,  // the SEED area is the seed box center +/- this
    parameter RESCUE_AFTER = 2,   // coasting frames before trying the search candidate
    parameter ACQ_GROW     = 32,  // after a NEW sighting, look this much wider next frame
    parameter RELEARN_PIX  = 20000, // auto re-learn: this many changed pixels...
    parameter RELEARN_RUN  = 6,     // ...for this many frames in a row
    parameter EDGE_MIN     = 4,     // blob pixels next to a mask that make it "partly hidden"
    parameter CUT_WIDTH    = 11,    // a blob this narrow or less is a partly hidden ball (px)
    parameter CUT_REACH    = 20,    // ...if a rod is at most this far from its middle (px)
    parameter CUT_RADIUS   = 7      // from the ball's outermost pixel to its center (px)
) (
    input             clk,
    input             resetn,       // active-LOW reset

    // ---- pixel stream (from capture_top) ----
    input             pix_valid,
    input       [7:0] pix_data,
    input      [10:0] pix_x,
    input      [10:0] pix_y,
    input             pix_sof,      // first pixel of a frame
    input             pix_eof,      // last pixel of a frame

    // ---- settings (from vision_regs) ----
    input       [7:0] threshold,    // how much a pixel must change (try 30)
    input             bright_mode,  // 0 = background subtraction, 1 = old v1 brightness test
    input             bright_only,  // 1 = only pixels BRIGHTER than the background count
    input             auto_relearn, // 1 = re-learn by itself after a big lighting change
    input             rescue_on,    // 1 = "rescue" a coasting tracker (see the top; v5: off)
    input             learn_start,  // 1-clock pulse: learn a new background
    input             slide_mode,   // 1 = learn while the rods slide (keep the brightest
                                    //     value of each pixel, so dark players disappear)
    input             cut_fix,      // 1 = work out the center of a partly hidden ball
    input       [9:0] crop_x0,      // crop window (inclusive): the playfield
    input       [9:0] crop_x1,
    input       [9:0] crop_y0,
    input       [9:0] crop_y1,
    input       [9:0] min_count,    // blob size limits, in pixels
    input       [9:0] max_count,
    input       [9:0] ball_area,    // expected ball size in pixels (pi * r^2, ~150)
    input     [255:0] masks,        // 8 rod masks, 32 bits each:
                                    //   [9:0] x0, [25:16] x1, [31] on  (edges at row 0)
    input      [63:0] mask_slopes,  // 8 x signed 8 bits: how far each mask's edges move
                                    //   right per 256 rows (negative = to the left)

    // ---- search window from ball_track ("I3") ----
    input       [9:0] win_x0,
    input       [9:0] win_x1,
    input       [9:0] win_y0,
    input       [9:0] win_y1,
    input             win_all,      // 1 = ball_track has no ball: search everywhere

    // ---- measurement to ball_track ("I2") ----
    output reg        meas_valid,
    output reg        meas_found,
    output reg [13:0] meas_x,
    output reg [13:0] meas_y,
    output reg [11:0] meas_n,
    output reg [15:0] meas_frame,
    output reg        meas_partial, // part of the ball is under a rod mask: its centre is off

    // ---- status for Linux ----
    output reg        bg_ready,     // a background has been learned
    output            learning,     // learning is in progress
    output reg  [1:0] look_src,     // where this frame looks: 0 SEARCH, 1 SEED, 2 WINDOW
    output reg        seed_valid,   // a seed is waiting to be checked
    output reg [10:0] best_count    // changed pixels in the best box (last search)
);

    localparam LOOK_SEARCH = 2'd0, LOOK_SEED = 2'd1, LOOK_WINDOW = 2'd2;

    // =========================================================================
    // PART 1: decisions made when a frame STARTS
    //   - is this a learning frame?
    //   - where do we look this frame?
    //   These registers are set when the first pixel ENTERS this block. That
    //   pixel needs 4 more clocks to reach PART 3, so they're ready in time.
    // =========================================================================
    // Learning takes LEARN_FRAMES frames and uses every 4th one (16 samples
    // over ~0.3 s by default), like tracker.py which takes every 4th of 30.
    // Spreading the samples out averages away noise and light flicker.
    //
    // SLIDE learning (slide_mode = 1): somebody slides every rod back and forth
    // while we learn, with no ball and no hands over the table. Each pixel keeps
    // the BRIGHTEST value it sees. A dark player only covers a spot for part of
    // the time, so what stays is the table and rod behind it: a background with
    // no players in it. Then a player that moves later never uncovers something
    // "brighter than the background", which is what used to look like a ball.
    //   - needs DARK players: a white player would be kept instead of removed
    //   - lasts SLIDE_FRAMES, so there's time to slide every rod
    //   - auto re-learn is off in this mode: a re-learn during a game would
    //     keep the moving ball's trail in the background
    reg [11:0] learn_count;     // frames since learning started
    reg        slide_on;        // this learning run is a slide run
    wire [11:0] learn_last = slide_on ? SLIDE_FRAMES : LEARN_FRAMES;
    reg        learn_pending;   // learning was asked for, waiting for a frame start
    reg        learning_on;     // learning is in progress during this frame
    reg        frame_learn;     // this frame is written into the background
    reg        frame_first;     // ...and it's the first sample (copy instead of average)
    reg [10:0] look_x0, look_x1, look_y0, look_y1;   // the area we look at
    reg  [9:0] seed_x0, seed_x1, seed_y0, seed_y1;   // seed area, set by PART 6

    wire frame_start = pix_valid && pix_sof;

    // set by PART 6 (declared here because PART 1 uses them)
    reg  [3:0] miss_count;      // frames in a row the tracker's window had no ball
    wire       rescue = rescue_on && (miss_count >= RESCUE_AFTER);
    reg        relearn_now;     // 1-clock pulse: big lighting change, learn again
    reg        new_sighting;    // last frame found the ball in a SEED area: the
                                //   tracker doesn't know its speed yet

    assign learning = learn_pending || learning_on;

    always @(posedge clk) begin
        if (!resetn) begin
            learn_pending <= 0;
            learn_count   <= 0;
            learning_on   <= 0;
            frame_learn   <= 0;
            frame_first   <= 0;
            slide_on      <= 0;
            bg_ready      <= 0;
            look_src      <= LOOK_SEARCH;
            look_x0 <= 0;  look_x1 <= 2047;  look_y0 <= 0;  look_y1 <= 2047;
        end
        else begin
            if (frame_start) begin
                // ---- learning ----
                if (learn_pending) begin              // start: first sample
                    learn_pending <= 0;
                    learning_on   <= 1;
                    learn_count   <= 1;
                    frame_learn   <= 1;
                    frame_first   <= 1;
                    slide_on      <= slide_mode;
                    bg_ready      <= 0;               // old background is being replaced
                end
                else if (learning_on) begin
                    frame_first <= 0;
                    if (learn_count == learn_last) begin
                        learning_on <= 0;             // done
                        frame_learn <= 0;
                        bg_ready    <= 1;
                    end
                    else begin
                        frame_learn <= (learn_count[1:0] == 2'd0);   // every 4th frame
                        learn_count <= learn_count + 1;
                    end
                end
                else
                    frame_learn <= 0;

                // ---- where to look ----
                if (!win_all && !(rescue && seed_valid)) begin   // ball_track has the ball
                    if (new_sighting) begin
                        // The tracker has only seen the ball once, so it guesses
                        // "not moving" and its window is centered on the old spot.
                        // A fast ball is already outside it: look wider this frame.
                        look_x0 <= (win_x0 > ACQ_GROW) ? win_x0 - ACQ_GROW : 11'd0;
                        look_x1 <= win_x1 + ACQ_GROW;
                        look_y0 <= (win_y0 > ACQ_GROW) ? win_y0 - ACQ_GROW : 11'd0;
                        look_y1 <= win_y1 + ACQ_GROW;
                    end
                    else begin
                        look_x0 <= win_x0;   look_x1 <= win_x1;
                        look_y0 <= win_y0;   look_y1 <= win_y1;
                    end
                    look_src <= LOOK_WINDOW;
                end
                else if (seed_valid) begin            // check last frame's seed
                                                      // (also when rescuing a coasting tracker)
                    look_x0 <= seed_x0;  look_x1 <= seed_x1;
                    look_y0 <= seed_y0;  look_y1 <= seed_y1;
                    look_src <= LOOK_SEED;
                end
                else begin                            // search everywhere
                    look_x0 <= 0;        look_x1 <= 2047;
                    look_y0 <= 0;        look_y1 <= 2047;
                    look_src <= LOOK_SEARCH;
                end
            end

            // written last so a request on a frame-start clock isn't lost
            if (learn_start || (relearn_now && !slide_mode))
                learn_pending <= 1;
        end
    end

    // =========================================================================
    // PART 2: the background memory (UltraRAM), 8 pixels per 64-bit word
    //   word number = (y * 640 + x) / 8 = y * 80 + x / 8
    //   pixel x sits in byte (x mod 8) of its word: bits [8*(x mod 8) +: 8]
    // =========================================================================
    localparam WORDS = 640 * 400 / 8;                  // 32,000 words

    (* ram_style = "ultra" *)
    reg [63:0] bg_mem [0:WORDS-1];

    // ---- reading: every clock, for the pixel arriving now (4 clocks) ----
    reg [14:0] rd_addr;
    reg [63:0] rd1, rd2, rd3;
    always @(posedge clk)
        rd_addr <= pix_y * 80 + pix_x[10:3];          // clock 1: which word

    always @(posedge clk)
        rd1 <= bg_mem[rd_addr];                       // clock 2: read it (on its own,
                                                      //   which is how Vivado likes it)
    always @(posedge clk) begin
        rd2 <= rd1;                                   // clocks 3 and 4: extra registers
        rd3 <= rd2;                                   //   (UltraRAM is faster with them)
    end

    // ---- delay the pixel by the same 4 clocks ----
    // Everything about one pixel is packed into one 33-bit bus and passed
    // down a chain of 4 registers.
    reg  [32:0] dline0, dline1, dline2, dline3;
    always @(posedge clk) begin
        dline0 <= {pix_valid, pix_valid && pix_sof, pix_valid && pix_eof,
                   pix_data, pix_x, pix_y};
        dline1 <= dline0;
        dline2 <= dline1;
        dline3 <= dline2;
    end

    // The delayed pixel ("p_") and its background value
    wire        p_valid, p_sof, p_eof;
    wire  [7:0] p_data;
    wire [10:0] p_x, p_y;
    assign {p_valid, p_sof, p_eof, p_data, p_x, p_y} = dline3;

    wire  [7:0] bg = rd3[p_x[2:0]*8 +: 8];            // this pixel's byte of the word

    // ---- writing (learning frames only) ----
    // First sample: store the pixel. Later ones: move the stored value a
    // quarter of the way towards the new pixel, (3 x old + new) / 4. That's a
    // running average over the last few samples, which smooths out noise.
    wire  [9:0] avg_sum    = bg + bg + bg + p_data + 2;   // +2 rounds the /4

    // Slide learning: only ever go UP, half of the way each time. Going half way
    // instead of jumping means one noisy sample can't set the value by itself.
    wire  [8:0] half_sum   = bg + p_data;
    wire  [7:0] slide_byte = (p_data > bg) ? half_sum[8:1] : bg;

    wire  [7:0] learn_byte = frame_first ? p_data
                           : slide_on    ? slide_byte
                                         : avg_sum[9:2];

    // Collect 8 bytes, then write them as one word. Each new byte goes in at
    // the top and pushes the others down, so pixel 0 ends up in bits 7:0.
    reg  [63:0] pack;
    wire [63:0] pack_next = {learn_byte, pack[63:8]};

    reg         wr_en;
    reg  [14:0] wr_addr;
    reg  [63:0] wr_data;
    always @(posedge clk) begin
        wr_en <= 0;
        if (p_valid && frame_learn) begin
            pack <= pack_next;
            if (p_x[2:0] == 3'd7) begin               // 8th pixel of the word
                wr_en   <= 1;
                wr_addr <= p_y * 80 + p_x[10:3];
                wr_data <= pack_next;
            end
        end
    end

    always @(posedge clk) begin                       // the memory write on its own,
        if (wr_en)                                    // which is how Vivado likes it
            bg_mem[wr_addr] <= wr_data;
    end

    // =========================================================================
    // PART 3: decide about each pixel
    //   changed? inside the crop window? inside a rod mask?
    // =========================================================================
    wire [7:0] change = (p_data > bg) ? (p_data - bg) : (bg - p_data);   // |pixel - background|

    wire brighter = (p_data > bg);

    wire changed = bright_mode ? (p_data > threshold)              // old v1 test
                 : bright_only ? (bg_ready && brighter && change > threshold)
                               : (bg_ready && change > threshold); // either direction

    wire in_crop = (p_x >= crop_x0) && (p_x <= crop_x1) &&
                   (p_y >= crop_y0) && (p_y <= crop_y1);

    // Rod masks. Each mask is a strip x0..x1 that leans: at row y its edges
    // are x0 + offset and x1 + offset, with offset = slope * y / 256.
    // The offsets only change once per row, so they're worked out at the end
    // of each row (by adding the slope again) and kept in registers.
    // (The loops just write out the same thing 8 times; they're not loops in
    //  hardware.)
    reg signed [17:0] m_off   [0:7];    // slope * row, with 8 fraction bits
    reg signed [17:0] nxt_off [0:7];    // the same for the NEXT row
    reg signed [11:0] m_e0    [0:7];    // this row's left edge
    reg signed [11:0] m_e1    [0:7];    // this row's right edge
    integer i, j, k;

    // next row's offset: one more slope, or back to 0 for the next frame
    always @(*) begin
        for (j = 0; j < 8; j = j + 1) begin
            if (p_y == 11'd399)
                nxt_off[j] = 18'sd0;
            else
                nxt_off[j] = m_off[j] + $signed(mask_slopes[8*j +: 8]);
        end
    end

    // at the end of each row, step to the next row's edges
    // ({{2{..}}, off[17:8]} is the whole-pixel part of the offset, sign-extended)
    always @(posedge clk) begin
        if (p_valid && p_x == 11'd639) begin
            for (k = 0; k < 8; k = k + 1) begin
                m_off[k] <= nxt_off[k];
                m_e0[k]  <= $signed({2'b00, masks[32*k      +: 10]}) + $signed({{2{nxt_off[k][17]}}, nxt_off[k][17:8]});
                m_e1[k]  <= $signed({2'b00, masks[32*k + 16 +: 10]}) + $signed({{2{nxt_off[k][17]}}, nxt_off[k][17:8]});
            end
        end
    end

    // Is this pixel inside any switched-on mask?
    wire signed [11:0] p_xs = {1'b0, p_x};
    reg     in_mask;
    always @(*) begin
        in_mask = 0;
        for (i = 0; i < 8; i = i + 1) begin
            if (masks[32*i + 31] && p_xs >= m_e0[i] && p_xs <= m_e1[i])
                in_mask = 1;
        end
    end

    wire counts = p_valid && changed && in_crop && !in_mask;

    // "Partly hidden" check: is the blob touching a rod mask?
    //   If the ball is half under a mask, we only count its visible half, so
    //   its centre is pulled away from the mask. ball_track then won't use it
    //   to measure the speed. Test: count the counted pixels in the area we
    //   look at that have a mask 2 pixels to their left or right.
    //   To see 2 pixels to the RIGHT we look at the pixel 2 places back in
    //   the stream: pixel x-2 is an edge pixel if it counts and x-4 or x is
    //   in a mask. (At the start of a row this looks at the end of the last
    //   row -- harmless.)
    reg [3:0] msk_hist;       // in_mask of pixels x-1 .. x-4
    reg [1:0] cnt_hist;       // "counts, inside the look area" of pixels x-1, x-2
    wire in_look_p = (p_x >= look_x0) && (p_x <= look_x1) &&
                     (p_y >= look_y0) && (p_y <= look_y1);
    wire edge_px   = p_valid && cnt_hist[1] && (msk_hist[3] || in_mask);
    reg [7:0] edge_count;
    always @(posedge clk) begin
        if (p_valid) begin
            msk_hist <= {msk_hist[2:0], in_mask};
            cnt_hist <= {cnt_hist[0], counts && in_look_p};
            if (p_sof)
                edge_count <= 8'd0;                          // new frame
            else if (edge_px && edge_count != 8'd255)
                edge_count <= edge_count + 8'd1;
        end
    end

    // =========================================================================
    // PART 3b: speckle filter (tracker.py does a 3 x 3 "opening" here)
    //   Noise makes single changed pixels all over the picture, and rod edges
    //   make 1-pixel-wide lines. Without this, one stray pixel near the ball
    //   stretches its box and the fill check fails.
    //
    //   Rule: keep a pixel only if at least 5 of the 9 pixels in its 3 x 3
    //   neighbourhood changed. A lone pixel has 1, a thin line has at most 3,
    //   the inside of the ball has 9 and its edge about 5 or 6. So speckle
    //   and lines disappear, and the ball keeps its size and center.
    //
    //   To see the rows above, we keep the last two rows of "counts" bits in
    //   two small line memories (640 bits each). The 3 x 3 window is complete
    //   when the pixel at its bottom-right corner arrives, so the filtered
    //   answer is for the pixel ONE ROW UP and ONE COLUMN LEFT.
    // =========================================================================
    reg line1 [0:639];        // "counts" of the row above, one bit per column
    reg line2 [0:639];        // ...and of two rows above

    wire up1 = line1[p_x[9:0]];    // (x, y-1)
    wire up2 = line2[p_x[9:0]];    // (x, y-2)

    always @(posedge clk) begin
        if (p_valid) begin
            line2[p_x[9:0]] <= up1;                   // each row moves up one
            line1[p_x[9:0]] <= counts;
        end
    end

    // The window: 3 columns of 3 bits {y-2, y-1, y}, for columns x, x-1, x-2
    reg  [2:0] col0, col1, col2;
    reg        f_valid, f_sof, f_eof;
    reg [10:0] f_x, f_y;
    always @(posedge clk) begin
        f_valid <= p_valid;
        f_sof   <= p_sof;
        f_eof   <= p_eof;
        if (p_valid) begin
            col2 <= col1;
            col1 <= col0;
            col0 <= {up2, up1, counts};
            f_x  <= p_x;
            f_y  <= p_y;
        end
    end

    wire [3:0] votes = col0[0] + col0[1] + col0[2]
                     + col1[0] + col1[1] + col1[2]
                     + col2[0] + col2[1] + col2[2];

    wire [10:0] c_x = f_x - 1;                        // center of the window
    wire [10:0] c_y = f_y - 1;
    wire        c_ok = (f_x >= 2) && (f_y >= 2);      // window inside the picture
    wire        keep = f_valid && c_ok && (votes >= 5);

    wire in_look = (c_x >= look_x0) && (c_x <= look_x1) &&
                   (c_y >= look_y0) && (c_y <= look_y1);

    // Register the results (the "q_" stage, used by PARTs 4-6)
    reg        q_valid, q_sof, q_eof;
    reg [10:0] q_x, q_y;      // the kept pixel's position (window center)
    reg [10:0] q_tx, q_ty;    // the stream position (for the tile counting)
    reg        q_any;         // a kept pixel anywhere (for the search, PART 5)
    reg        q_win;         // a kept pixel inside the area we look at
    always @(posedge clk) begin
        q_valid <= f_valid;
        q_sof   <= f_sof;
        q_eof   <= f_eof;
        q_x     <= c_x;
        q_y     <= c_y;
        q_tx    <= f_x;
        q_ty    <= f_y;
        q_any   <= keep;
        q_win   <= keep && in_look;
    end

    // =========================================================================
    // PART 4: add up the counted pixels in the area we look at
    //   sum_x, sum_y, count -> centroid      min/max -> box for the blob checks
    // =========================================================================
    reg [27:0] sum_x, sum_y;
    reg [17:0] count;
    reg [10:0] min_x, max_x, min_y, max_y;

    // Starting values: empty on the first pixel of a frame
    wire [27:0] s_sum_x = q_sof ? 28'd0    : sum_x;
    wire [27:0] s_sum_y = q_sof ? 28'd0    : sum_y;
    wire [17:0] s_count = q_sof ? 18'd0    : count;
    wire [10:0] s_min_x = q_sof ? 11'd2047 : min_x;
    wire [10:0] s_max_x = q_sof ? 11'd0    : max_x;
    wire [10:0] s_min_y = q_sof ? 11'd2047 : min_y;
    wire [10:0] s_max_y = q_sof ? 11'd0    : max_y;

    always @(posedge clk) begin
        if (q_valid) begin
            sum_x <= q_win ? s_sum_x + q_x : s_sum_x;
            sum_y <= q_win ? s_sum_y + q_y : s_sum_y;
            count <= q_win ? s_count + 1   : s_count;
            min_x <= (q_win && q_x < s_min_x) ? q_x : s_min_x;
            max_x <= (q_win && q_x > s_max_x) ? q_x : s_max_x;
            min_y <= (q_win && q_y < s_min_y) ? q_y : s_min_y;
            max_y <= (q_win && q_y > s_max_y) ? q_y : s_max_y;
        end
    end

    // =========================================================================
    // PART 5: the search (used by SEARCH frames)
    //   1. Split the picture into 40 x 25 TILES of 16 x 16 pixels and count
    //      the changed pixels in each tile.
    //   2. Add up 2 x 2 tiles = a 32 x 32 "BOX". The ball (< 16 px across)
    //      always fits completely inside at least one box.
    //   3. Pick the box whose count is CLOSEST TO THE BALL'S AREA (ball_area).
    //      That's what tracker.py does with its blobs: a kicking foot or a
    //      big moved player has the wrong size, the ball has the right one.
    //      (v5: the box's pixels must also have a ball SHAPE: the same fill
    //      and long/short checks as a blob, see "box shape" below.)
    //
    //   Counting tiles: one counter per tile COLUMN is enough, because a row
    //   of tiles is finished before the next row starts. When a new row of
    //   tiles starts, each column's finished count moves to prev_cnt, so the
    //   row above is still there when we add up a box.
    //
    //   A box is added up when the last pixel of its bottom-right tile goes by:
    //       prev_cnt[c-1] | prev_cnt[c]      <- row above
    //       tile_cnt[c-1] | this tile        <- this row
    // =========================================================================
    reg  [8:0] tile_cnt [0:39];       // this row of tiles: 0..256 changed pixels each
    reg  [8:0] prev_cnt [0:39];       // the row of tiles above

    // (tiles follow the stream position; the kept pixel is 1 px up-left of
    //  it, which doesn't matter for counting)
    wire [5:0] t_col   = q_tx[9:4];                   // tile column (x / 16)
    wire [4:0] t_row   = q_ty[8:4];                   // tile row    (y / 16)
    wire       t_first = (q_tx[3:0] == 4'd0)  && (q_ty[3:0] == 4'd0);   // tile's first pixel
    wire       t_last  = (q_tx[3:0] == 4'd15) && (q_ty[3:0] == 4'd15);  // tile's last pixel
    wire [8:0] t_start = t_first ? 9'd0 : tile_cnt[t_col];
    wire [8:0] t_new   = t_start + q_any;

    always @(posedge clk) begin
        if (q_valid) begin
            tile_cnt[t_col] <= t_new;
            if (t_first)
                prev_cnt[t_col] <= tile_cnt[t_col];   // finished tile moves up a row
        end
    end

    // Each tile also remembers the box around its pixels (x and y within the
    // tile, 0..15), so each 32 x 32 box can get the same shape checks as a
    // blob (see "box shape" below). Only meaningful if the tile's count isn't 0.
    reg  [3:0] tile_x0 [0:39], tile_x1 [0:39], tile_y0 [0:39], tile_y1 [0:39];
    reg  [3:0] prev_x0 [0:39], prev_x1 [0:39], prev_y0 [0:39], prev_y1 [0:39];
    wire [3:0] lx = q_tx[3:0];                        // position within the tile
    wire [3:0] ly = q_ty[3:0];
    wire       t_empty = (t_start == 9'd0);           // no pixel in this tile yet
    always @(posedge clk) begin
        if (q_valid) begin
            if (q_any && (t_empty || lx < tile_x0[t_col])) tile_x0[t_col] <= lx;
            if (q_any && (t_empty || lx > tile_x1[t_col])) tile_x1[t_col] <= lx;
            if (q_any && (t_empty || ly < tile_y0[t_col])) tile_y0[t_col] <= ly;
            if (q_any && (t_empty || ly > tile_y1[t_col])) tile_y1[t_col] <= ly;
            if (t_first) begin
                prev_x0[t_col] <= tile_x0[t_col];
                prev_x1[t_col] <= tile_x1[t_col];
                prev_y0[t_col] <= tile_y0[t_col];
                prev_y1[t_col] <= tile_y1[t_col];
            end
        end
    end

    // ---- add up the box, in 3 clocks to keep the clock fast ----
    //   clock 1 ("ba_"):  read the 4 tiles out of the tile memories
    //   clock 2 ("bb_"):  add them up
    //   clock 3 ("box_"): shape checks
    reg        ba_valid;
    reg  [8:0] ba_c0, ba_c1, ba_c2, ba_c3;            // top-left, top-right, bottom-left, bottom-right
    reg  [5:0] ba_col;
    reg  [4:0] ba_row;
    always @(posedge clk) begin
        ba_valid <= q_valid && t_last && (t_col != 0) && (t_row != 0);
        ba_c0    <= prev_cnt[t_col - 1];
        ba_c1    <= prev_cnt[t_col];
        ba_c2    <= tile_cnt[t_col - 1];
        ba_c3    <= t_new;
        ba_col   <= t_col;
        ba_row   <= t_row;
    end

    // the 4 tiles' little boxes, read out with the counts. In box coordinates
    // (0..31): the right-hand tiles are 16 further right, the bottom ones 16
    // further down. An empty tile mustn't count, so it gives "31" for a
    // smallest value and "0" for a largest.
    reg  [4:0] ba_mnx0, ba_mnx1, ba_mnx2, ba_mnx3, ba_mxx0, ba_mxx1, ba_mxx2, ba_mxx3;
    reg  [4:0] ba_mny0, ba_mny1, ba_mny2, ba_mny3, ba_mxy0, ba_mxy1, ba_mxy2, ba_mxy3;
    // (the bottom-right tile is the one being finished right now: its last
    //  pixel isn't in tile_x0.. yet, so include it here)
    wire [3:0] t3_x0 = (t_empty || (q_any && lx < tile_x0[t_col])) ? lx : tile_x0[t_col];
    wire [3:0] t3_x1 = (t_empty || (q_any && lx > tile_x1[t_col])) ? lx : tile_x1[t_col];
    wire [3:0] t3_y0 = (t_empty || (q_any && ly < tile_y0[t_col])) ? ly : tile_y0[t_col];
    wire [3:0] t3_y1 = (t_empty || (q_any && ly > tile_y1[t_col])) ? ly : tile_y1[t_col];
    always @(posedge clk) begin
        // top-left tile (row above, column c-1)
        ba_mnx0 <= (prev_cnt[t_col - 1] != 0) ? {1'b0, prev_x0[t_col - 1]} : 5'd31;
        ba_mxx0 <= (prev_cnt[t_col - 1] != 0) ? {1'b0, prev_x1[t_col - 1]} : 5'd0;
        ba_mny0 <= (prev_cnt[t_col - 1] != 0) ? {1'b0, prev_y0[t_col - 1]} : 5'd31;
        ba_mxy0 <= (prev_cnt[t_col - 1] != 0) ? {1'b0, prev_y1[t_col - 1]} : 5'd0;
        // top-right tile (row above, column c): x + 16
        ba_mnx1 <= (prev_cnt[t_col] != 0) ? {1'b1, prev_x0[t_col]} : 5'd31;
        ba_mxx1 <= (prev_cnt[t_col] != 0) ? {1'b1, prev_x1[t_col]} : 5'd0;
        ba_mny1 <= (prev_cnt[t_col] != 0) ? {1'b0, prev_y0[t_col]} : 5'd31;
        ba_mxy1 <= (prev_cnt[t_col] != 0) ? {1'b0, prev_y1[t_col]} : 5'd0;
        // bottom-left tile (this row, column c-1): y + 16
        ba_mnx2 <= (tile_cnt[t_col - 1] != 0) ? {1'b0, tile_x0[t_col - 1]} : 5'd31;
        ba_mxx2 <= (tile_cnt[t_col - 1] != 0) ? {1'b0, tile_x1[t_col - 1]} : 5'd0;
        ba_mny2 <= (tile_cnt[t_col - 1] != 0) ? {1'b1, tile_y0[t_col - 1]} : 5'd31;
        ba_mxy2 <= (tile_cnt[t_col - 1] != 0) ? {1'b1, tile_y1[t_col - 1]} : 5'd0;
        // bottom-right tile (this one): x + 16, y + 16
        ba_mnx3 <= (t_new != 0) ? {1'b1, t3_x0} : 5'd31;
        ba_mxx3 <= (t_new != 0) ? {1'b1, t3_x1} : 5'd0;
        ba_mny3 <= (t_new != 0) ? {1'b1, t3_y0} : 5'd31;
        ba_mxy3 <= (t_new != 0) ? {1'b1, t3_y1} : 5'd0;
    end

    // smallest / largest of 4 (5-bit)
    function [4:0] min4;
        input [4:0] a, b, c, d;
        reg   [4:0] m1, m2;
        begin
            m1   = (a < b) ? a : b;
            m2   = (c < d) ? c : d;
            min4 = (m1 < m2) ? m1 : m2;
        end
    endfunction
    function [4:0] max4;
        input [4:0] a, b, c, d;
        reg   [4:0] m1, m2;
        begin
            m1   = (a > b) ? a : b;
            m2   = (c > d) ? c : d;
            max4 = (m1 > m2) ? m1 : m2;
        end
    endfunction

    // clock 2 ("bb_"): add up the count, find the box around the pixels
    reg        bb_valid;
    reg [10:0] bb_sum;
    reg  [5:0] bb_col;
    reg  [4:0] bb_row;
    reg  [5:0] bb_w, bb_h;                            // size of the box around the pixels
    always @(posedge clk) begin
        bb_valid <= ba_valid;
        bb_sum   <= ba_c0 + ba_c1 + ba_c2 + ba_c3;
        bb_col   <= ba_col;
        bb_row   <= ba_row;
        bb_w     <= max4(ba_mxx0, ba_mxx1, ba_mxx2, ba_mxx3) - min4(ba_mnx0, ba_mnx1, ba_mnx2, ba_mnx3) + 6'd1;
        bb_h     <= max4(ba_mxy0, ba_mxy1, ba_mxy2, ba_mxy3) - min4(ba_mny0, ba_mny1, ba_mny2, ba_mny3) + 6'd1;
    end

    // clock 3 ("box_"): the shape checks, the same as for a blob in PART 6:
    // fills >= 3/8 of the box around it, long side <= 3 x short side
    reg        box_valid;
    reg [10:0] box_sum;                               // 0..1024
    reg  [5:0] box_col;                               // the box's center is the corner
    reg  [4:0] box_row;                               //   (box_col*16, box_row*16)
    reg        box_shape_ok;
    always @(posedge clk) begin
        box_valid    <= bb_valid;
        box_sum      <= bb_sum;
        box_col      <= bb_col;
        box_row      <= bb_row;
        box_shape_ok <= (bb_sum * 8 >= bb_w * bb_h * 3) &&
                        (bb_w <= bb_h * 3) && (bb_h <= bb_w * 3);
    end

    // ---- keep the best box ----
    wire [10:0] box_err = (box_sum > ball_area) ? (box_sum - ball_area)    // |count - ball area|
                                                : (ball_area - box_sum);
    reg  [10:0] best_err;
    reg   [5:0] best_col;
    reg   [4:0] best_row;
    always @(posedge clk) begin
        if (q_valid && q_sof) begin
            best_count <= 0;                          // new frame: no box yet
            best_err   <= 11'd2047;
        end
        else if (box_valid && box_shape_ok && box_sum != 0 && box_sum >= min_count &&
                 box_err < best_err) begin
            best_count <= box_sum;
            best_err   <= box_err;
            best_col   <= box_col;
            best_row   <= box_row;
        end
    end

    // ---- the best box INSIDE the area we look at (v5) ----
    //   The window test in PART 4 adds up EVERY counted pixel in the window
    //   as one blob. If a kicking foot or a player is in the window too, that
    //   blob fails the checks and the ball is missed, even though it's right
    //   there. So we also keep the best box whose center is inside the window,
    //   with the sums needed for its centroid. PART 6 uses it when the window
    //   blob fails.
    //
    //   For the centroid each tile also adds up the x and y of its pixels
    //   WITHIN the tile (0..15), so the sums stay small (12 bits). A box's
    //   sums are then measured from the box's top-left corner: the right-hand
    //   tiles are 16 px further right, the bottom tiles 16 px further down.
    reg [11:0] tile_sx [0:39];        // this row of tiles: sum of x within the tile
    reg [11:0] tile_sy [0:39];        //                    sum of y within the tile
    reg [11:0] prev_sx [0:39];        // the row of tiles above
    reg [11:0] prev_sy [0:39];

    wire [11:0] t_start_sx = t_first ? 12'd0 : tile_sx[t_col];
    wire [11:0] t_start_sy = t_first ? 12'd0 : tile_sy[t_col];
    wire [11:0] t_new_sx   = t_start_sx + (q_any ? q_tx[3:0] : 4'd0);
    wire [11:0] t_new_sy   = t_start_sy + (q_any ? q_ty[3:0] : 4'd0);

    always @(posedge clk) begin
        if (q_valid) begin
            tile_sx[t_col] <= t_new_sx;
            tile_sy[t_col] <= t_new_sy;
            if (t_first) begin
                prev_sx[t_col] <= tile_sx[t_col];
                prev_sy[t_col] <= tile_sy[t_col];
            end
        end
    end

    // box sums, from the box's top-left corner (same 2 clocks as box_sum)
    reg [11:0] ba_x0, ba_x1, ba_x2, ba_x3;            // the 4 tiles' x sums
    reg [11:0] ba_y0, ba_y1, ba_y2, ba_y3;            //   and y sums
    always @(posedge clk) begin
        ba_x0 <= prev_sx[t_col - 1];   ba_y0 <= prev_sy[t_col - 1];
        ba_x1 <= prev_sx[t_col];       ba_y1 <= prev_sy[t_col];
        ba_x2 <= tile_sx[t_col - 1];   ba_y2 <= tile_sy[t_col - 1];
        ba_x3 <= t_new_sx;             ba_y3 <= t_new_sy;
    end

    reg [15:0] bb_sx, bb_sy, box_sx, box_sy;
    always @(posedge clk) begin
        bb_sx  <= ba_x0 + ba_x1 + ba_x2 + ba_x3
                + {ba_c1, 4'd0} + {ba_c3, 4'd0};      // right-hand tiles are 16 px further right
        bb_sy  <= ba_y0 + ba_y1 + ba_y2 + ba_y3
                + {ba_c2, 4'd0} + {ba_c3, 4'd0};      // bottom tiles are 16 px further down
        box_sx <= bb_sx;                              // (in step with box_sum)
        box_sy <= bb_sy;
    end

    // keep the best box whose center is inside the look area
    wire [10:0] box_cx = {box_col, 4'd0};
    wire [10:0] box_cy = {1'b0, box_row, 4'd0};
    wire        box_in_look = (box_cx >= look_x0) && (box_cx <= look_x1) &&
                              (box_cy >= look_y0) && (box_cy <= look_y1);
    reg  [10:0] wb_count, wb_err;
    reg  [15:0] wb_sx, wb_sy;
    reg   [5:0] wb_col;
    reg   [4:0] wb_row;
    always @(posedge clk) begin
        if (q_valid && q_sof) begin
            wb_count <= 0;                            // new frame: no box yet
            wb_err   <= 11'd2047;
        end
        else if (box_valid && box_shape_ok && box_in_look && box_sum >= min_count &&
                 box_sum <= max_count && box_err < wb_err) begin
            wb_count <= box_sum;
            wb_err   <= box_err;
            wb_sx    <= box_sx;
            wb_sy    <= box_sy;
            wb_col   <= box_col;
            wb_row   <= box_row;
        end
    end

    // =========================================================================
    // PART 5b: auto re-learn
    //   Count the pixels in the crop window (outside the masks) that changed
    //   by more than the threshold in EITHER direction -- lights going off
    //   make things darker, which brighter-only would ignore. The ball is at
    //   most a few hundred pixels, a hand reaching in a few thousand; switching
    //   the LED strip changes ~40 % of the table. If RELEARN_PIX or more
    //   changed for RELEARN_RUN frames in a row, learn the background again.
    // =========================================================================
    wire big_pix = p_valid && bg_ready && in_crop && !in_mask && (change > threshold);

    reg [18:0] frame_changed;          // such pixels so far this frame
    reg  [3:0] big_run;                // frames in a row with a big change
    always @(posedge clk) begin
        relearn_now <= 0;
        if (!resetn) begin
            frame_changed <= 0;
            big_run       <= 0;
        end
        else if (p_valid) begin
            if (p_sof)
                frame_changed <= big_pix;
            else if (frame_changed != 19'h7FFFF)
                frame_changed <= frame_changed + big_pix;

            if (p_eof) begin                           // frame done: was it a big change?
                if (frame_changed >= RELEARN_PIX && !learning_on) begin
                    if (big_run == RELEARN_RUN - 1) begin
                        big_run     <= 0;
                        relearn_now <= auto_relearn;
                    end
                    else
                        big_run <= big_run + 1;
                end
                else
                    big_run <= 0;
            end
        end
    end

    // =========================================================================
    // PART 6: end of frame -> blob checks -> centroid -> send to ball_track
    //   A small state machine, because the divider takes 24 clocks.
    // =========================================================================
    localparam S_IDLE   = 3'd0,   // wait for the last pixel
               S_WAIT   = 3'd6,   // 2 clocks for the last search box to be added up
               S_SIZE   = 3'd1,   // box width and height
               S_AREA   = 3'd2,   // box area
               S_CHECK  = 3'd3,   // decide what this frame means
               S_DIVIDE = 3'd4,   // wait for centroid = sum / count
               S_ROD    = 3'd7,   // partly hidden ball: which side is the rod on?
               S_SEND   = 3'd5;   // pulse meas_valid
    reg  [2:0] state;
    reg  [1:0] wait_cnt;

    reg [10:0] f_w, f_h;                              // box around the counted pixels
    reg [21:0] f_area;

    // The blob checks (same ideas as tracker.py: area, fill, aspect)
    wire size_ok   = (count != 0) && (count >= min_count) && (count <= max_count);
    wire fill_ok   = (count * 8 >= f_area * 3);                     // fills >= 3/8 of its box
    wire aspect_ok = (f_w <= f_h * 3) && (f_h <= f_w * 3);          // long side <= 3 x short
                                                                    // (fast balls are streaks)
    wire blob_ok   = size_ok && fill_ok && aspect_ok;

    // Center of the best box, in pixels
    wire [9:0] seed_cx = best_col * 16;
    wire [9:0] seed_cy = best_row * 16;

    // Centroid dividers: (sum x 16) / count gives pixels x 16.
    // We only divide when count <= max_count (<= 1023), so sum fits in 20 bits.
    reg         div_start;
    wire        div_done;
    wire [23:0] quo_x, quo_y;
    // use_box = 1: measure the best box in the window instead (see PART 5)
    reg         use_box;
    wire [23:0] num_x = use_box ? {4'd0, wb_sx, 4'b0000} : {sum_x[19:0], 4'b0000};
    wire [23:0] num_y = use_box ? {4'd0, wb_sy, 4'b0000} : {sum_y[19:0], 4'b0000};
    wire  [9:0] den   = use_box ? wb_count[9:0] : count[9:0];
    ball_div div_x (.clk(clk), .start(div_start), .num(num_x),
                    .den(den), .done(div_done), .quo(quo_x));
    ball_div div_y (.clk(clk), .start(div_start), .num(num_y),
                    .den(den), .done(),         .quo(quo_y));

    // The box's centroid is measured from its top-left corner, (col-1, row-1)
    // tiles, and from the stream position, which is 1 px right of and below
    // the kept pixel. In px x 16: corner x 256 + quotient - 16.
    wire [13:0] box_x16 = {wb_col - 6'd1, 8'd0} + quo_x[13:0] - 14'd16;
    wire [13:0] box_y16 = {1'b0, wb_row - 5'd1, 8'd0} + quo_y[13:0] - 14'd16;

    // ---- partly hidden ball (cut_fix) ----
    // When a player or rod covers part of the ball, the centroid is the center
    // of the part we SEE, 4 px or more off. But the ball's outer edge on the
    // open side is still there, and the real center is one radius from it.
    //   - partly hidden? the blob is narrower than a whole ball
    //   - on which side? players are always on a rod, so it's the side where
    //                    the nearest rod is
    // Example: narrow blob, rod to its right -> center x = left edge + radius.
    // y keeps the centroid: a player on a rod covers the ball from the side.
    //
    // The rods come from the mask registers, also from masks that are switched
    // off ([31] = 0): middle of x0..x1, leaning with the slope. S_ROD looks at
    // one rod per clock.
    reg   [3:0] rod_n;                                           // rod being looked at (8 = done)
    wire [31:0] rod_m    = masks[32*rod_n[2:0] +: 32];
    wire  [7:0] rod_s    = mask_slopes[8*rod_n[2:0] +: 8];
    wire [10:0] blob_2y  = min_y[9:0] + max_y[9:0];              // blob's middle, x 2
    wire [10:0] blob_2x  = min_x[9:0] + max_x[9:0];
    reg signed [19:0] rod_lean;                                  // slope * y, clock 1
    reg        [10:0] rod_2x0;                                   // x0 + x1,   clock 1
    reg               rod_ok;
    wire signed [12:0] rod_2x   = $signed({2'b00, rod_2x0}) + $signed(rod_lean[19:8]);   // clock 2
    wire signed [12:0] rod_diff = rod_2x - $signed({2'b00, blob_2x});                    // + = to the right
    wire        [12:0] rod_dist = rod_diff[12] ? -rod_diff : rod_diff;
    reg        [12:0] near_dist;                                 // nearest rod so far, x 2
    reg               near_right;

    always @(posedge clk) begin
        rod_lean <= $signed(rod_s) * $signed({1'b0, blob_2y});
        rod_2x0  <= rod_m[9:0] + rod_m[25:16];
        rod_ok   <= (rod_m[25:16] != 0) && (rod_n < 8);          // register is filled in
    end

    always @(posedge clk) begin
        if (!resetn) begin
            state      <= S_IDLE;
            rod_n      <= 0;
            near_dist  <= 13'd4095;
            near_right <= 0;
            div_start  <= 0;
            meas_valid <= 0;
            meas_found <= 0;
            meas_x     <= 0;
            meas_y     <= 0;
            meas_n     <= 0;
            meas_frame <= 0;
            meas_partial <= 0;
            use_box    <= 0;
            seed_valid <= 0;
            miss_count <= 0;
            new_sighting <= 0;
        end
        else begin
            div_start  <= 0;
            meas_valid <= 0;

            case (state)
                // ---- wait for the last pixel of a frame ----
                S_IDLE: if (q_valid && q_eof) begin
                    state    <= S_WAIT;       // (the sums include it from the next clock)
                    wait_cnt <= 2'd0;
                end

                S_WAIT: begin                 // the box adder is 3 clocks behind
                    wait_cnt <= wait_cnt + 2'd1;
                    if (wait_cnt == 2'd2) state <= S_SIZE;
                end

                // ---- box size ----
                S_SIZE: begin
                    f_w   <= max_x - min_x + 1;
                    f_h   <= max_y - min_y + 1;
                    state <= S_AREA;
                end

                S_AREA: begin
                    f_area <= f_w * f_h;
                    state  <= S_CHECK;
                end

                // ---- what does this frame mean? ----
                S_CHECK: begin
                    meas_n       <= (count > 4095) ? 12'd4095 : count[11:0];
                    meas_partial <= (edge_count >= EDGE_MIN);
                    meas_found   <= 0;
                    new_sighting <= 0;          // (set again below if this is one)
                    state      <= S_SEND;     // (unless we divide, below)

                    // The search ran over the whole table this frame too:
                    // remember its best box as the seed for next frame.
                    // (Used if the tracker is searching, or if it's coasting:
                    //  see "rescue" in PART 1.)
                    seed_valid <= (best_count != 0);
                    seed_x0    <= (seed_cx > SEED_HALF) ? seed_cx - SEED_HALF : 10'd0;
                    seed_x1    <= seed_cx + SEED_HALF;
                    seed_y0    <= (seed_cy > SEED_HALF) ? seed_cy - SEED_HALF : 10'd0;
                    seed_y1    <= seed_cy + SEED_HALF;

                    if (learning_on) begin
                        // learning: nothing to report
                        seed_valid <= 0;
                        miss_count <= 0;
                    end
                    else if (look_src == LOOK_SEARCH) begin
                        // searching: report nothing yet (the seed is checked next frame)
                    end
                    else if (blob_ok || (wb_count != 0 && look_src == LOOK_WINDOW)) begin
                        // SEED box or ball_track's WINDOW holds one ball: measure it.
                        // If everything in ball_track's window together doesn't
                        // look like one ball (a foot or player is in there too),
                        // measure the box in the window that looks most like the
                        // ball. (Not for a SEED: a new candidate must pass the
                        // blob checks on its own, or a kicking foot could start
                        // a track when there's no ball.)
                        use_box      <= !blob_ok;
                        if (!blob_ok)
                            meas_n   <= {1'b0, wb_count};
                        seed_valid   <= 0;
                        miss_count   <= 0;
                        new_sighting <= (look_src == LOOK_SEED);
                        div_start    <= 1;
                        state        <= S_DIVIDE;
                    end
                    else if (miss_count != 4'd15)
                        miss_count <= miss_count + 1;     // no ball where we looked
                end

                // ---- centroid = sum / count ----
                S_DIVIDE: if (div_done) begin
                    meas_x     <= use_box ? box_x16 : quo_x[13:0];
                    meas_y     <= use_box ? box_y16 : quo_y[13:0];
                    meas_found <= 1;
                    rod_n      <= 0;
                    near_dist  <= 13'd4095;
                    state      <= (cut_fix && !use_box && f_w <= CUT_WIDTH) ? S_ROD : S_SEND;
                end

                // ---- partly hidden: one radius from the edge we can see ----
                S_ROD: begin
                    rod_n <= rod_n + 4'd1;
                    // (rod_2x is for the rod of the clock before)
                    if (rod_n != 0 && rod_ok && rod_dist < near_dist) begin
                        near_dist  <= rod_dist;
                        near_right <= !rod_diff[12];
                    end
                    if (rod_n == 4'd9) begin
                        if (near_dist <= 2 * CUT_REACH) begin
                            meas_x       <= near_right ? {min_x[9:0] + CUT_RADIUS, 4'd0}
                                                       : {max_x[9:0] - CUT_RADIUS, 4'd0};
                            meas_partial <= 1;       // still less exact than a whole ball
                        end
                        state <= S_SEND;
                    end
                end

                // ---- tell ball_track ----
                S_SEND: begin
                    meas_valid <= 1;
                    meas_frame <= meas_frame + 1;
                    state      <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule


// =============================================================================
// ball_div  --  unsigned divider, one bit per clock (24 clocks)
//
//   quo = num / den  (rounded down). Pulse start for one clock; done pulses
//   when quo is ready. This is long division in binary: bring down one bit
//   of num at a time, and subtract den whenever it fits.
// =============================================================================
module ball_div (
    input             clk,
    input             start,
    input      [23:0] num,
    input       [9:0] den,
    output reg        done,
    output     [23:0] quo
);
    reg [23:0] q;          // starts as num, fills up with quotient bits
    reg [10:0] r;          // remainder (one bit wider than den)
    reg  [4:0] steps;      // bits left to do
    reg        busy = 0;   // (= 0 is its value at power-up)

    wire [10:0] r_shift = {r[9:0], q[23]};          // bring down the next bit
    wire        fits    = (r_shift >= {1'b0, den});

    assign quo = q;

    always @(posedge clk) begin
        done <= 0;
        if (start) begin
            q     <= num;
            r     <= 0;
            steps <= 24;
            busy  <= 1;
        end
        else if (busy) begin
            r     <= fits ? (r_shift - den) : r_shift;
            q     <= {q[22:0], fits};
            steps <= steps - 1;
            if (steps == 1) begin
                busy <= 0;
                done <= 1;
            end
        end
    end
endmodule
