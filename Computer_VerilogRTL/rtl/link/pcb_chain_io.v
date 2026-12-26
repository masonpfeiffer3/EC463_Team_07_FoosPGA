// =============================================================================
//  pcb_chain_io.v  --  drives the breakout PCB's '595 / '165 shift chains
// =============================================================================
//  Runs in the 200 MHz domain (pl_clk1), as interfaces.md §5.3 specifies.
//
//  ONE FRAME (interfaces.md §5.2)                         ~350 clk = 1.75 us
//
//   STROBE  ~~~~\__________/~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//                 20 clk     ^ rising edge: '595s latch LAST frame's word,
//                 (100 ns)     '165s leave load mode
//   SCLK    __________________|~~~~|____|~~~~|____ ... _|~~~~|_______________
//                              32 cycles, 5 clk low + 5 clk high = 20 MHz
//   SDO               <b31 ><b30     ><b29    > ...    <b0  >
//                     (changes on SCLK falling edges, '595 samples on rising)
//   SDI     bit 31 valid after STROBE rises; bit k-1 valid after rising edge k
//
//  1. STROBE low >= 100 ns: '165s copy their parallel inputs (switches, DO1,
//     E-stop...). The '595 sees a falling RCLK edge, which does nothing.
//  2. STROBE high: the rising edge copies the 32 bits shifted in during the
//     PREVIOUS frame to the '595 output pins, all at once. So outputs reach
//     the pins one frame after they are shifted (a 1-frame pipeline).
//  3. 32 SCLK cycles shift the new output word out and the input word in.
//
//  SDI SAMPLING PHASE (the interesting part)
//    SDI comes back through SCLK -> cable -> '165 clock-to-output (~15-30 ns
//    for HCT) -> U301 buffer -> cable. That can be most of a 50 ns bit, so a
//    fixed sample point might land on the edge where the bit changes. Instead:
//    every event that exposes a new bit (STROBE rising for bit 31, SCLK
//    rising edges 1..31 for bits 30..0) launches a 1-clock "sample token"
//    down a delay line. SDI is sampled when the token comes out,
//    `sdi_phase` clocks (x 5 ns) later. Software sweeps sdi_phase at bring-up
//    and picks the middle of the range where the loopback check passes.
//    The frame waits for the last token before pulling STROBE low again,
//    because the '165 parallel load would change SDI under it.
//
//  OUT_LOOPBACK CHECK (interfaces.md §7)
//    At STROBE low the '165 captures QH' of the last '595: bit 31 of the word
//    shifted in the previous frame. So input bit 30 of frame n must equal
//    output bit 31 of frame n-1. That proves SDO -> 4 x '595 -> '165 -> SDI
//    end to end. With output bit 31 toggled every frame (loopback test mode),
//    any bit-slip or wrong sdi_phase shows up immediately.
// =============================================================================

module pcb_chain_io #(
    // Clocks per SCLK half period. 5 -> 20 MHz SCLK (normal, interfaces.md §5.3).
    // 50 -> 2 MHz: slow enough for a 24 MS/s USB logic analyser (SLOW_TEST).
    parameter SCLK_HALF = 5
)(
    input  wire        clk,            // 200 MHz
    input  wire        rst,            // synchronous to clk
    input  wire [31:0] out_word,       // already synchronised into this domain
    input  wire [4:0]  sdi_phase,      // sample delay, 5 ns steps (0..31)
    input  wire        loopback_test,  // 1 = toggle output bit 31 every frame

    output reg  [31:0] in_word,        // last complete input frame
    output reg         loopback_ok,    // check result for that frame
    output reg         frame_toggle,   // flips once per frame (for the CDC)
    output reg         out_en,         // high after 2 frames of safe data

    // ---- Pmod pins ----
    output reg         sclk,
    output reg         sdo,
    output reg         strobe,
    input  wire        sdi
);

    localparam STROBE_CLKS = (SCLK_HALF > 5) ? 4 * SCLK_HALF : 20;  // >= 100 ns low
    localparam HALF        = SCLK_HALF;

    localparam [1:0] S_STB_LOW = 2'd0,   // STROBE low: '165 load
                     S_SHIFT   = 2'd1,   // 32 SCLK cycles
                     S_DRAIN   = 2'd2,   // wait for the last delayed sample
                     S_PRE     = 2'd3;   // extra half bit after STROBE rises

    reg  [1:0]  state;
    reg  [11:0] cnt;          // clocks inside the current step (12 bits: slow builds)
    reg  [5:0]  bitn;         // SCLK cycle number 0..31
    reg  [31:0] shreg_out;
    reg  [31:0] shreg_in;
    reg  [5:0]  n_samples;    // samples taken this frame (0..32)
    reg         led_bit;      // output bit 31 as actually sent this frame
    reg         prev_bit31;   // output bit 31 sent in the previous frame
    reg  [1:0]  frames_done;
    reg  [4:0]  phase_q;      // sdi_phase, frozen for the whole frame

    // ---- sample-token delay line -------------------------------------------
    reg         token;        // 1 = a new SDI bit was just exposed
    reg  [31:0] dline;        // dline[k] = token delayed by k+1 clocks
    always @(posedge clk) dline <= rst ? 32'd0 : {dline[30:0], token};
    // phase 0 samples one clock after the exposing edge, phase p after p+1.
    // The tap is latched at the start of each frame. If software changed
    // sdi_phase mid-frame, tokens already past a new, smaller tap would never
    // come out, and the frame would wait forever for its last sample.
    wire sample_now = dline[phase_q];

    // SDI is asynchronous-ish (comes back through two cables and two chips),
    // so register it once before use. Its timing relative to our own SCLK is
    // what the phase sweep calibrates, so no 2-FF synchroniser: a 2-FF sync
    // would just add a fixed delay the sweep already absorbs.
    // NOT in the IOB: the KV260 Pmod pins are on an HD (high-density) bank,
    // whose IOB flip-flops are only rated to 125 MHz (8 ns minimum period).
    // At 200 MHz that fails Vivado's pulse-width check, so this is an
    // ordinary fabric flip-flop instead.
    reg sdi_q;
    always @(posedge clk) sdi_q <= sdi;

    always @(posedge clk) begin
        if (rst) begin
            state <= S_STB_LOW; cnt <= 12'd0; bitn <= 6'd0;
            sclk <= 1'b0; sdo <= 1'b0; strobe <= 1'b1;
            shreg_out <= 32'd0; shreg_in <= 32'd0; n_samples <= 6'd0;
            token <= 1'b0; led_bit <= 1'b0; prev_bit31 <= 1'b0; phase_q <= 5'd9;
            in_word <= 32'd0; loopback_ok <= 1'b0; frame_toggle <= 1'b0;
            frames_done <= 2'd0; out_en <= 1'b0;
        end else begin
            token <= 1'b0;

            // Sample SDI whenever a delayed token pops out (any state).
            if (sample_now && n_samples != 6'd32) begin
                shreg_in  <= {shreg_in[30:0], sdi_q};
                n_samples <= n_samples + 6'd1;
            end

            case (state)
            // -----------------------------------------------------------------
            S_STB_LOW: begin
                strobe <= 1'b0;
                sclk   <= 1'b0;
                phase_q <= sdi_phase;        // no tokens in flight here: safe to change
                if (cnt == STROBE_CLKS - 1) begin
                    cnt    <= 12'd0;
                    strobe <= 1'b1;          // rising edge: '595 latch, '165 shift mode
                    token  <= 1'b1;          // bit 31 is now on SDI
                    // Snapshot the outputs for this frame (one coherent word).
                    // In loopback-test mode bit 31 alternates every frame.
                    shreg_out <= loopback_test ? {~led_bit, out_word[30:0]} : out_word;
                    sdo       <= loopback_test ? ~led_bit : out_word[31];
                    led_bit   <= loopback_test ? ~led_bit : out_word[31];
                    prev_bit31 <= led_bit;    // what the '165 just captured from QH'
                    bitn      <= 6'd0;
                    n_samples <= 6'd0;
                    shreg_in  <= 32'd0;
                    state     <= S_PRE;
                end else cnt <= cnt + 12'd1;
            end
            // -----------------------------------------------------------------
            // Bit 31 is exposed by STROBE rising, the others by SCLK rising
            // edges 50 ns apart. Without this extra half bit, the first SCLK
            // edge would come only 25 ns after STROBE, giving bit 31 a shorter
            // valid window than every other bit (found in simulation: bit 31
            // read bit 30's value at large sdi_phase).
            S_PRE: begin
                if (cnt == HALF - 1) begin cnt <= 12'd0; state <= S_SHIFT; end
                else cnt <= cnt + 12'd1;
            end
            // -----------------------------------------------------------------
            S_SHIFT: begin
                if (cnt == HALF - 1) begin
                    sclk <= 1'b1;                       // rising edge
                    // Rising edges 1..31 expose input bits 30..0.
                    // Edge 32 exposes '165 DS = GND: not sampled.
                    if (bitn != 6'd31) token <= 1'b1;
                end
                if (cnt == 2*HALF - 1) begin
                    cnt  <= 12'd0;                       // (DRAIN counts from 0 too)
                    sclk <= 1'b0;                       // falling edge: next SDO bit
                    shreg_out <= {shreg_out[30:0], 1'b0};
                    sdo  <= shreg_out[30];
                    if (bitn == 6'd31) state <= S_DRAIN;
                    else               bitn  <= bitn + 6'd1;
                end else cnt <= cnt + 12'd1;
            end
            // -----------------------------------------------------------------
            S_DRAIN: begin
                sdo <= 1'b0;
                cnt <= cnt + 12'd1;
                // Normally the last token pops out within phase_q + 1 clocks.
                // The cnt == 31 escape is belt-and-braces: never hang the link.
                if (n_samples == 6'd32 || (sample_now && n_samples == 6'd31) || cnt == 12'd31) begin
                    // Whole input frame received: publish it at once.
                    in_word      <= sample_now ? {shreg_in[30:0], sdi_q} : shreg_in;
                    loopback_ok  <= ((sample_now ? shreg_in[29] : shreg_in[30]) == prev_bit31);
                    frame_toggle <= ~frame_toggle;
                    if (frames_done != 2'd3) frames_done <= frames_done + 2'd1;
                    // OUT_EN only after the '595s hold real data. Frame 1's
                    // word reaches the pins at frame 2's STROBE, so wait for 2.
                    if (frames_done >= 2'd1) out_en <= 1'b1;
                    cnt   <= 12'd0;
                    state <= S_STB_LOW;
                end
            end
            default: state <= S_STB_LOW;
            endcase
        end
    end

endmodule
