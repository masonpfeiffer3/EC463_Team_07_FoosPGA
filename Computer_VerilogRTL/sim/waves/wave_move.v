// =============================================================================
//  wave_move.v  --  one goalie move, written to a file for the figure
// =============================================================================
//  Runs the real goalie_axis_core with the settings of "goalie.sh fast"
//  (1.5 m/s, 40 m/s^2, 25 pulses per mm):
//    0 ms    go to +60 mm
//    90 ms   go to -30 mm
//    120 ms  change of mind, still moving: go to +20 mm
//  move.csv  one line per 16 ramp updates: time, target, position, speed
//  step.csv  every edge of STEP and DIR from 115 to 160 ms
// =============================================================================
`timescale 1ns / 1ps

module wave_move;
    reg clk = 0;
    always #5 clk = ~clk;                       // 100 MHz

    reg         rst = 1, on = 0, twr = 0, spw = 0;
    reg  signed [31:0] tgt = 0;
    wire        step, dir, en;
    wire signed [31:0] pos, act;
    wire [23:0] vel;
    wire [15:0] status;

    goalie_axis_core #(.FIXED_DELAY_CLKS(100)) dut (
        .clk(clk), .rst(rst),
        .servo_on_req(on), .ignore_ready(1'b1), .limits_en(1'b0), .require_homed(1'b0),
        .target_in(tgt), .target_wr(twr),
        .vmax_in(32'd1610613),                  // 37,500 pulses/s
        .vmin_in(32'd21475),                    // 500 pulses/s
        .accel_in(32'd440),                     // 1,000,000 pulses/s^2
        .soft_min(-32'sd5000), .soft_max(32'sd5000),
        .home_vel_in(32'd0), .home_pos(32'sd0),
        .set_pos_val(32'sd0), .set_pos_wr(spw), .home_wr(1'b0), .stop_wr(1'b0),
        .wdog_kick(1'b0), .wdog_timeout(32'd0), .fault_clear(1'b0),
        .global_halt(1'b0), .drive_ready(1'b1), .home_sw(1'b0), .lim_sw(1'b0),
        .step(step), .dir(dir), .en(en),
        .position(pos), .velocity(vel), .act_target(act), .status(status));

    integer fm, fs, n = 0;
    real    t0;

    task go(input signed [31:0] p);
        begin
            @(posedge clk); tgt <= p; twr <= 1;
            @(posedge clk); twr <= 0;
        end
    endtask

    always @(posedge clk) begin
        n <= n + 1;
        if (n % 16384 == 0 && on)
            $fwrite(fm, "%0.4f,%0d,%0d,%0d,%0d\n", ($realtime - t0) / 1e6, act, pos, vel, status[3]);
    end
    always @(step or dir)
        if (on && $realtime - t0 > 115e6 && $realtime - t0 < 160e6)
            $fwrite(fs, "%0.3f,%0d,%0d\n", ($realtime - t0) / 1e3, step, dir);

    initial begin
        fm = $fopen("move.csv", "w"); $fwrite(fm, "ms,target,position,speed,dir\n");
        fs = $fopen("step.csv", "w"); $fwrite(fs, "us,step,dir\n");
        repeat (10) @(posedge clk);
        rst = 0; t0 = $realtime; on = 1;
        repeat (200) @(posedge clk);
        go(1500);
        #90_000_000 go(-750);
        #30_000_000 go(500);
        #100_000_000;
        $fclose(fm); $fclose(fs);
        if (pos == 500) $display("wave_move: done, stopped exactly on the target");
        else            $display("wave_move: WRONG, stopped at %0d", pos);
        $finish;
    end
endmodule
