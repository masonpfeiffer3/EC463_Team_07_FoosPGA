// =============================================================================
//  wave_link.v  --  one frame on the serial link, written to a file for the figure
// =============================================================================
//  Runs the real pcb_chain_io against a small model of the '595 and '165 chips
//  with a 30 ns return delay.  link.csv has one line per change on the wires.
// =============================================================================
`timescale 1ns / 1ps

module wave_link;
    reg clk = 0;
    always #2.5 clk = ~clk;                     // 200 MHz
    reg rst = 1;

    localparam [31:0] OUT = 32'h8001_0101;      // LED, enable, direction and step of axis 0
    localparam [31:0] IN  = 32'h1000_0111;      // E-stop closed, drive ready, limit and home closed

    wire sclk, sdo, strobe, out_en, ok, tog;
    wire [31:0] in_word;
    reg  [31:0] sr165 = 0, sr595 = 0, pins = 0;
    wire #30 sdi = sr165[31];

    always @(posedge sclk) sr595 <= {sr595[30:0], sdo};
    always @(posedge strobe) pins <= sr595;
    always @(negedge strobe) sr165 <= {IN[31], sr595[31], IN[29:0]};
    always @(posedge sclk) if (strobe) sr165 <= {sr165[30:0], 1'b0};

    pcb_chain_io dut (.clk(clk), .rst(rst), .out_word(OUT), .sdi_phase(5'd11), .loopback_test(1'b0),
        .in_word(in_word), .loopback_ok(ok), .frame_toggle(tog), .out_en(out_en),
        .sclk(sclk), .sdo(sdo), .strobe(strobe), .sdi(sdi));

    integer f, frames = 0;
    real    t0 = 0, period = 0;
    always @(negedge strobe) begin
        frames = frames + 1;
        if (frames == 5) t0 = $realtime;
        if (frames == 6) period = $realtime - t0;
    end
    always @(strobe or sclk or sdo or sdi or pins)
        if (frames >= 4 && frames <= 6)
            $fwrite(f, "%0.1f,%0d,%0d,%0d,%0d\n", $realtime, strobe, sclk, sdo, sdi);

    initial begin
        f = $fopen("link.csv", "w"); $fwrite(f, "ns,strobe,sclk,sdo,sdi\n");
        #100 rst = 0;
        #14_000 $fclose(f);
        if (pins == OUT && in_word == {IN[31], OUT[31], IN[29:0]} && ok)
            $display("wave_link: done, both words correct, frame %0.0f ns", period);
        else $display("wave_link: WRONG, pins %h in %h ok %b", pins, in_word, ok);
        $finish;
    end
endmodule
