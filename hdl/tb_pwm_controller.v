// Self-checking testbench for pwm_controller. Releases reset after four
// cycles, then checks that pwm_hi and pwm_lo never overlap and that each
// is high for exactly DUTY - DEADTIME cycles per period. Run with:
//   iverilog -o tb.out hdl/tb_pwm_controller.v hdl/pwm_controller.v
//   vvp tb.out
`timescale 1ns / 1ps

module tb_pwm_controller;

    localparam PERIOD = 20;
    localparam DUTY = 5;
    localparam DEADTIME = 2;
    localparam CLK_HALF = 5;

    reg clk;
    reg rst_n;
    wire pwm_hi;
    wire pwm_lo;

    pwm_controller #(
        .CNT_W(8),
        .PERIOD(PERIOD),
        .DUTY(DUTY),
        .DEADTIME(DEADTIME)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .pwm_hi(pwm_hi),
        .pwm_lo(pwm_lo)
    );

    initial clk = 1'b0;
    always #(CLK_HALF) clk = ~clk;

    integer errors;
    integer hi_count;
    integer lo_count;
    integer cycle;

    initial begin
        $dumpfile("tb_pwm_controller.vcd");
        $dumpvars(0, tb_pwm_controller);
        errors = 0;
        hi_count = 0;
        lo_count = 0;
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        for (cycle = 0; cycle < PERIOD; cycle = cycle + 1) begin
            @(posedge clk);
            #1;
            if (pwm_hi === 1'b1 && pwm_lo === 1'b1) begin
                errors = errors + 1;
                $display("FAIL: overlap at time %0t", $time);
            end
            if (pwm_hi === 1'b1) begin
                hi_count = hi_count + 1;
            end
            if (pwm_lo === 1'b1) begin
                lo_count = lo_count + 1;
            end
        end
        if (hi_count !== DUTY - DEADTIME) begin
            errors = errors + 1;
            $display("FAIL: hi_count %0d expected %0d", hi_count, DUTY - DEADTIME);
        end
        if (lo_count !== DUTY - DEADTIME) begin
            errors = errors + 1;
            $display("FAIL: lo_count %0d expected %0d", lo_count, DUTY - DEADTIME);
        end
        if (errors == 0) begin
            $display("TB PASS");
        end else begin
            $display("TB FAIL: %0d errors", errors);
        end
        $finish;
    end

endmodule