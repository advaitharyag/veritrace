// Dead-time PWM generator. A free-running counter compares against the
// DUTY and DEADTIME thresholds to drive complementary outputs with a
// non-overlap dead band, so a half-bridge never sees both switches on.
// Constraints: DUTY > DEADTIME and PERIOD <= 2^CNT_W.
module pwm_controller #(
    parameter CNT_W = 8,
    parameter PERIOD = 100,
    parameter DUTY = 50,
    parameter DEADTIME = 4
) (
    input wire clk,
    input wire rst_n,
    output reg pwm_hi,
    output reg pwm_lo
);

    reg [CNT_W-1:0] counter;

    always @(posedge clk) begin
        if (!rst_n) begin
            counter <= 0;
        end else if (counter == PERIOD - 1) begin
            counter <= 0;
        end else begin
            counter <= counter + 1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_hi <= 0;
            pwm_lo <= 0;
        end else begin
            if (counter < DUTY - DEADTIME) begin
                pwm_hi <= 1;
                pwm_lo <= 0;
            end else if (counter >= PERIOD - DUTY + DEADTIME) begin
                pwm_hi <= 0;
                pwm_lo <= 1;
            end else begin
                pwm_hi <= 0;
                pwm_lo <= 0;
            end
        end
    end

endmodule